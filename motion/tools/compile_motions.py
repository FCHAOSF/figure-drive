#!/usr/bin/env python3
"""动作编译器：作者态预设（sine/pulse/keyframes，单位是『拍』）-> 固件可直读的等距表。

为什么分两层：
  作者态用『拍』和曲线类型表达音乐意图，改 BPM 不改谱；
  固件只需要一张 1/32 拍的定长表 + 线性插值，RAM/Flash 开销可算、可测。
  固件因此不需要懂 ease、不需要懂正弦，也不会因为浮点实现差异跑出不同轨迹。

编译做的事：
  1. 把每条通道的曲线在 beats*32+1 个点采样（末点 = 首点，便于无缝循环）；
  2. 套用手办增益 gain（1/10 压低俯仰）、再硬限位（min(轴行程, 手办限位)）；
  3. 以参考 BPM 计算 |速度| / |加速度|，超限就整段等比降幅（最多 3 次）；
  4. 算重力矩/惯性矩，核对舵机选型是否够；
  5. 输出 tables + metrics + 校验报告。

用法：
  python3 tools/compile_motions.py [--bpm 112]
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RATE = 32          # 每拍采样数
METRIC_RATE = 256  # 校验用采样率（每拍），远高于表分辨率


# ---------------------------------------------------------------- 缓动
def ease(name: str, u: float) -> float:
    u = min(1.0, max(0.0, u))
    if name == "linear":
        return u
    if name == "inOutSine":
        return 0.5 - 0.5 * math.cos(math.pi * u)
    if name == "inOutCubic":
        return 4 * u ** 3 if u < 0.5 else 1 - (-2 * u + 2) ** 3 / 2
    if name == "outCubic":
        return 1 - (1 - u) ** 3
    if name == "outQuad":
        return 1 - (1 - u) ** 2
    if name == "outExpo":
        return 1.0 if u >= 1 else 1 - 2 ** (-10 * u)
    if name == "smootherstep":
        return u * u * u * (u * (u * 6 - 15) + 10)
    if name == "step":
        return 0.0 if u < 1.0 else 1.0
    raise ValueError(f"未知 easing: {name}")


# ---------------------------------------------------------------- 通道求值
def eval_channel(ch: dict, b: np.ndarray, beats: int) -> np.ndarray:
    """b 为拍位置（可含小数），返回角度数组。"""
    kind = ch["type"]
    if kind == "sine":
        amp = float(ch.get("amp_deg", 0))
        period = float(ch.get("period_beats", beats))
        phase = float(ch.get("phase_beats", 0))
        off = float(ch.get("offset_deg", 0))
        return off + amp * np.sin(2 * np.pi * (b - phase) / period)

    if kind == "pulse":
        amp = float(ch.get("amp_deg", 0))
        attack = float(ch.get("attack_beats", 0.12))
        decay = float(ch.get("decay_beats", 0.3))
        pattern = ch.get("pattern", [1.0])
        off = float(ch.get("offset_deg", 0))
        # 包络 = (1-e^-(f/a)²)·e^-(f/d)²，在 f=0 处值与斜率均为 0（C∞），
        # 所以不会在拍点制造速度/加速度台阶；再归一化让 amp_deg 就是真实峰值。
        f = np.linspace(0, 8 * decay + attack, 4096)
        shape = (1.0 - np.exp(-(f / max(attack, 1e-4)) ** 2)) * np.exp(-(f / max(decay, 1e-4)) ** 2)
        shape = shape / (shape.max() + 1e-9)
        out = np.full_like(b, off, dtype=float)
        win = float(f[-1])
        for k in range(-2, beats + 2):
            frac = b - k
            m = (frac >= 0) & (frac < win)
            if not np.any(m):
                continue
            out[m] += amp * float(pattern[k % len(pattern)]) * np.interp(frac[m], f, shape)
        return out

    if kind == "keyframes":
        keys = ch["keys"]
        kb = np.array([float(k["b"]) for k in keys])
        kv = np.array([float(k["v"]) for k in keys])
        ke = [k.get("ease", "inOutSine") for k in keys]
        out = np.empty_like(b, dtype=float)
        for i, x in enumerate(b):
            if x <= kb[0]:
                out[i] = kv[0]
                continue
            if x >= kb[-1]:
                out[i] = kv[-1]
                continue
            j = int(np.searchsorted(kb, x, side="right") - 1)
            span = kb[j + 1] - kb[j]
            u = 0.0 if span <= 1e-9 else (x - kb[j]) / span
            out[i] = kv[j] + (kv[j + 1] - kv[j]) * ease(ke[j], u)
        return out

    raise ValueError(f"未知通道类型: {kind}")


def check_keyframes(preset: dict) -> list[str]:
    warn = []
    beats = preset["bars"] * preset.get("beats_per_bar", 4)
    for ch in preset["channels"]:
        if ch["type"] == "keyframes":
            keys = ch["keys"]
            if abs(keys[0]["b"]) > 1e-6:
                warn.append(f"{preset['id']}/{ch['axis']}: 首关键帧不在 0 拍")
            if abs(keys[-1]["b"] - beats) > 1e-6:
                warn.append(f"{preset['id']}/{ch['axis']}: 末关键帧 {keys[-1]['b']} != {beats} 拍")
            if preset.get("loop", True) and abs(keys[0]["v"] - keys[-1]["v"]) > 1e-6:
                warn.append(f"{preset['id']}/{ch['axis']}: 首末值不等（{keys[0]['v']} vs {keys[-1]['v']}），循环会跳变")
            for k in keys[:-1]:
                if k.get("ease", "inOutSine") not in ("inOutSine", "inOutCubic", "linear", "smootherstep", "step"):
                    warn.append(f"{preset['id']}/{ch['axis']}: 内部段用 {k['ease']} 会在关键帧处产生加速度台阶")
    return warn


# ---------------------------------------------------------------- 主编译
def suggest_attack(amp: float, decay: float, vel_lim: float, acc_lim: float, bpm: float) -> float:
    """给定脉冲幅度与衰减，反推满足限速/限加速度的最小攻击时间（拍）。

    关系是硬的：幅度 A 在 a 秒内建立，加速度量级 ≈ 2ηA/a²，速度量级 ≈ 2.5A/a。
    这条曲线决定了 05 的『打击语汇』上限——A 越大，能用的最短攻击时间越长。
    """
    beat_s = 60.0 / bpm
    lo, hi = 0.02, 1.5
    for _ in range(40):
        a = (lo + hi) / 2
        f = np.linspace(0, 8 * decay + a, 4096)
        shape = (1.0 - np.exp(-(f / a) ** 2)) * np.exp(-(f / decay) ** 2)
        shape = shape / (shape.max() + 1e-9)
        v = amp * shape
        tt = f * beat_s
        vel = np.gradient(v, tt)
        acc = np.gradient(vel, tt)
        if np.max(np.abs(vel)) <= vel_lim and np.max(np.abs(acc)) <= acc_lim:
            hi = a
        else:
            lo = a
    return float(hi)


def compile_one(preset: dict, profile: dict, axes: dict, bpm: float, design_bpm: float = 128.0) -> dict:
    beats = preset["bars"] * preset.get("beats_per_bar", 4)
    axis_map = {a["id"]: a for a in axes["axes"]}
    over = preset.get("figure_overrides", {}).get(profile["id"], {})
    ov_gain = over.get("gain", {})

    super_rate = METRIC_RATE
    b_fine = np.arange(0, beats + 1e-9, 1.0 / super_rate)
    b_tab = np.arange(0, beats + 1e-9, 1.0 / RATE)
    b_tab[-1] = beats

    raw = {}
    for ch in preset["channels"]:
        ax = ch["axis"]
        raw[ax] = eval_channel(ch, b_fine, beats)

    angles, tables, gain_applied, passed = {}, {}, {}, {}
    pulses = {c["axis"]: c for c in preset["channels"] if c["type"] == "pulse"}
    for ax, v in raw.items():
        axis = axis_map[ax]
        g = float(profile["gain"].get(ax, 1.0)) * float(ov_gain.get(ax, 1.0))
        lim = min(abs(profile["limits"][f"{ax}_deg"]), abs(axis["range_deg"][1]))
        lo = -min(abs(profile["limits"][f"{ax}_deg"]), abs(axis["range_deg"][0]))
        hi = lim
        vel_lim = float(axis["max_vel_deg_s"])
        acc_lim = float(axis["max_acc_deg_s2"])

        # 先按限位等比收缩幅度（保形），避免硬裁剪在限位处产生速度/加速度尖角
        vs = v * g                                # 先套手办增益，再判断是否越限
        up_dev = float(np.max(vs))
        dn_dev = float(np.min(vs))
        fit = 1.0
        if up_dev > 1e-9:
            fit = min(fit, hi / up_dev)
        if dn_dev < -1e-9:
            fit = min(fit, lo / dn_dev)
        fit = float(np.clip(fit, 0.0, 1.0))

        g_use = g * fit
        for it in range(3):
            vv = v_center(v, g_use)
            clipped = float(np.mean((vv < lo - 1e-9) | (vv > hi + 1e-9)))
            vv = np.clip(vv, lo, hi)
            tab = np.interp(b_tab, b_fine, vv)
            tt = b_fine / bpm * 60.0
            vel = np.gradient(vv, tt) if len(vv) > 2 else np.zeros_like(vv)
            acc = np.gradient(vel, tt) if len(vv) > 2 else np.zeros_like(vv)
            mv, ma = float(np.max(np.abs(vel))), float(np.max(np.abs(acc)))
            ok = (mv <= vel_lim) and (ma <= acc_lim)
            if ok or it == 2:
                break
            shrink = min(vel_lim / max(mv, 1e-6), acc_lim / max(ma, 1e-6)) * 0.97
            g_use *= shrink
            fit *= shrink

        angles[ax] = {"min": round(float(np.min(vv)), 3), "max": round(float(np.max(vv)), 3),
                      "limit": [round(lo, 2), round(hi, 2)]}
        tables[ax] = [round(float(x), 2) for x in tab]
        gain_applied[ax] = round(fit, 4)
        passed[ax] = {
            "max_vel_deg_s": round(mv, 1), "vel_limit": vel_lim,
            "max_acc_deg_s2": round(ma, 1), "acc_limit": acc_lim,
            "vel_margin": round(vel_lim / max(mv, 1e-6), 2),
            "acc_margin": round(acc_lim / max(ma, 1e-6), 2),
            "clipped_fraction": round(clipped, 5),
            "ok": bool(mv <= vel_lim and ma <= acc_lim),
            # 在不变形、不降幅的前提下还能提速到多少 BPM（速度线性、加速度平方）
            "bpm_max": round(bpm * min(vel_lim / max(mv, 1e-6), (acc_lim / max(ma, 1e-6)) ** 0.5), 1),
        }
        if ax in pulses:
            pc = pulses[ax]
            sug = suggest_attack(float(pc.get("amp_deg", 0)) * g, float(pc.get("decay_beats", 0.3)),
                                 vel_lim, acc_lim, design_bpm)
            passed[ax]["pulse_attack_beats"] = float(pc.get("attack_beats", 0.12))
            passed[ax]["suggested_attack_beats"] = round(sug, 3)
            passed[ax]["attack_feasible"] = bool(float(pc.get("attack_beats", 0.12)) >= sug * 0.98)

    torque = torque_check(profile, axes, angles)
    return {
        "key": f"{preset['id']}@{profile['id']}",
        "preset": preset["id"],
        "profile": profile["id"],
        "name": preset["name"],
        "name_en": preset.get("name_en", ""),
        "category": preset["category"],
        "energy": preset["energy"],
        "figure_pose": preset.get("figure_pose", "stand"),
        "intent": preset.get("intent", ""),
        "audition_note": preset.get("audition_note", ""),
        "beats": beats,
        "bars": preset["bars"],
        "loop": bool(preset.get("loop", True)),
        "rate_per_beat": RATE,
        "gain": {ax: round(float(profile["gain"].get(ax, 1.0)) * float(ov_gain.get(ax, 1.0)) * gain_applied[ax], 3)
                 for ax in tables},
        "fit_gain": gain_applied,
        "angles": angles,
        "metrics": {"bpm": bpm, "axes": passed, "torque": torque},
        "tables": tables,
    }


def v_center(v: np.ndarray, g: float) -> np.ndarray:
    """绕 0°（竖直位）缩放幅度：零点不漂移，姿势预设的『回正』始终回到直立。"""
    return v * g


def torque_check(profile: dict, axes: dict, angles: dict) -> dict:
    """静态重力矩 + 惯性矩，对比舵机额定/堵转扭矩。"""
    g = 9.80665
    m = profile["mass_g"] / 1000.0
    h = profile["com_height_mm"] / 1000.0
    axis_map = {a["id"]: a for a in axes["axes"]}

    pitch_max = max(abs(angles["pitch"]["min"]), abs(angles["pitch"]["max"]))
    tau_grav = m * g * h * math.sin(math.radians(pitch_max))
    tau_fric = 0.015                              # 轴承+线束，N·m
    alpha_p = math.radians(abs(angles["pitch"]["max"]) or 0)  # 占位，实算在 metrics 里
    inertia_p = m * (h / 2.0) ** 2                # 绕腰部水平轴近似
    # 用 300°/s² 作为设计加速度包络（表内实测值在 metrics 里）
    tau_dyn = inertia_p * math.radians(300.0)
    tau_req = tau_grav + tau_fric + tau_dyn

    r = 0.05                                       # 手办质心到转轴的水平偏移（保守取 50mm）
    inertia_y = m * r ** 2
    tau_y = inertia_y * math.radians(400.0) + tau_fric

    def to_kgcm(t):
        return t / 0.0980665

    out = {}
    for ax, tau in (("pitch", tau_req), ("yaw", tau_y)):
        sv = axis_map[ax]["servo"]
        cap = float(sv["rated_torque_kgcm"]) * float(sv.get("mech_ratio", 1.0))
        out[ax] = {
            "required_kgcm": round(to_kgcm(tau), 3),
            "gravity_kgcm": round(to_kgcm(tau_grav if ax == "pitch" else 0.0), 3),
            "servo_rated_kgcm": round(cap, 2),
            "servo_stall_kgcm": round(float(sv["stall_torque_kgcm"]) * float(sv.get("mech_ratio", 1.0)), 2),
            "margin_x": round(cap / max(to_kgcm(tau), 1e-6), 2),
            "ok": bool(cap / max(to_kgcm(tau), 1e-6) >= 1.5),
        }
    out["assumptions"] = {
        "pitch_gravity": "τ=m·g·h·sin(θmax)，h=质心高，θmax 取表内最大俯仰角",
        "pitch_dynamics": "τ=I·α，I≈m·(h/2)²，α 取 300°/s² 设计包络",
        "yaw": "绕竖轴的重力矩为 0，只需惯性矩 + 摩擦；r 取 50mm 保守值",
        "friction_nm": tau_fric,
    }
    return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--bpm", type=float, default=None, help="校验用 BPM，缺省读 build/beatmap.json")
    ap.add_argument("--out", default=os.path.join(HERE, "build", "motions_compiled.json"))
    args = ap.parse_args()

    axes = json.load(open(os.path.join(HERE, "config", "axes.json"), encoding="utf-8"))
    profs = json.load(open(os.path.join(HERE, "config", "figure_profiles.json"), encoding="utf-8"))
    bpm = args.bpm
    if bpm is None:
        bm_path = os.path.join(HERE, "build", "beatmap.json")
        bpm = json.load(open(bm_path, encoding="utf-8"))["bpm"] if os.path.exists(bm_path) else 120.0

    design_bpm = float(axes["control_loop"].get("design_bpm_max", 128))
    profiles = {p["id"]: p for p in profs["profiles"]}
    presets, warns = [], []
    for path in sorted(glob.glob(os.path.join(HERE, "presets", "*.json"))):
        p = json.load(open(path, encoding="utf-8"))
        presets.append(p)
        warns += check_keyframes(p)

    motions, report = [], []
    for p in presets:
        for pid in p.get("figures", [profs["default_profile"]]):
            m = compile_one(p, profiles[pid], axes, bpm, design_bpm)
            motions.append(m)
            report.append({
                "key": m["key"], "category": m["category"], "bars": m["bars"],
                "yaw": {**m["metrics"]["axes"]["yaw"], **m["angles"]["yaw"]},
                "pitch": {**m["metrics"]["axes"]["pitch"], **m["angles"]["pitch"]},
                "fit_gain": m["fit_gain"],
                "angles": m["angles"],
                "torque_pitch_margin": m["metrics"]["torque"]["pitch"]["margin_x"],
                "torque_pitch_ok": m["metrics"]["torque"]["pitch"]["ok"],
            })

    payload = {
        "version": "05.1",
        "generated_by": "tools/compile_motions.py",
        "axes": [a["id"] for a in axes["axes"]],
        "axis_units": "deg",
        "rate_per_beat": RATE,
        "metrics_bpm": bpm,
        "design_bpm_max": design_bpm,
        "profiles": [p["id"] for p in profs["profiles"]],
        "notes": {
            "table": "tables[axis] 长度 = beats*rate_per_beat + 1，末点 = 首点，直接循环",
            "interp": "固件在 50Hz 循环里对表做线性插值，位置 = beat*rate_per_beat",
            "crossfade": "切换预设时用 0.5 拍 smootherstep 混合两表",
            "fit_gain": "1.0 表示原样可执行；<1.0 表示该预设在该手办上触到限位/限速/限加速度，整段等比缩放到 fit_gain 倍（保形降幅）",
        },
        "motions": motions,
    }
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(payload, f, ensure_ascii=False)

    with open(os.path.join(HERE, "build", "validation_report.json"), "w", encoding="utf-8") as f:
        json.dump({"bpm": bpm, "warnings": warns, "items": report}, f, ensure_ascii=False, indent=1)

    # 文本报告
    lines = [f"编译 {len(presets)} 个预设 x {len(set(m['profile'] for m in motions))} 个手办 = {len(motions)} 条轨迹",
             f"校验 BPM = {bpm}, 表分辨率 1/{RATE} 拍", ""]
    hdr = f"{'key':28s} {'bars':>4s} {'yaw°':>14s} {'vyaw':>7s} {'ayaw':>7s} {'pitch°':>14s} {'vp':>6s} {'ap':>7s} {'sg':>5s} {'τp':>5s}"
    lines.append(hdr)
    lines.append("-" * len(hdr))
    for r in report:
        y, pt = r["yaw"], r["pitch"]
        lines.append(
            f"{r['key']:28s} {r['bars']:4d} "
            f"{y['min']:6.1f}..{y['max']:6.1f} {y['max_vel_deg_s']:7.0f} {y['max_acc_deg_s2']:7.0f} "
            f"{pt['min']:6.1f}..{pt['max']:6.1f} {pt['max_vel_deg_s']:6.0f} {pt['max_acc_deg_s2']:7.0f} "
            f"{min(r['fit_gain'].values()):5.2f} {r['torque_pitch_margin']:5.1f}"
        )
    if warns:
        lines += ["", "关键帧问题:"] + ["  - " + w for w in warns]
    bad = [r["key"] for r in report if not (r["yaw"]["ok"] and r["pitch"]["ok"])]
    lines += ["", f"超限项: {bad if bad else '无'}"]
    txt = "\n".join(lines)
    with open(os.path.join(HERE, "build", "validation_report.txt"), "w", encoding="utf-8") as f:
        f.write(txt + "\n")
    print(txt)


if __name__ == "__main__":
    main()
