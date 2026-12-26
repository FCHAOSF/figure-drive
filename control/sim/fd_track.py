#!/usr/bin/env python3
"""任务 3：100 Hz 控制环的轨迹跟踪误差 + 单关节受阻/丢包/断连的安全降级。

模型（可解释优先，每个参数都有物理含义）：
  指令  →[1 帧传输延迟 + 电子响应]→ 舵机位置环（一阶，τ 由"60° 阶跃 90% 到位 44ms"反推）
        → 速度饱和 vmax → 死区 0.3° + 回差 0.4° → 12 bit 量化 0.0879°
  固件  →软限位 / F-02 限速插值 / 断流保持 / 失联回 home / SAFE_HOLD

输出
  data/tracking-error.csv     每关节跟踪误差统计（滞后补偿前后）
  data/failsafe-events.json   三个降级剧本的时间线、事件与判定
  figs/tracking.png           跟踪误差时间曲线 + 分布
  figs/quantization.png       50 Hz vs 100 Hz 写的量化抖动
  figs/failsafe.png           受阻 / 丢包 / 断连 三段
"""
import csv
import json
import math
import os
import sys
from collections import deque

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fd_core import Rig, clamp, data_dir, fig_dir, use_cjk

use_cjk()
DT = 0.01
TAU = 0.019          # 一阶时间常数：t90 = 2.3τ ≈ 44 ms（对应 60° 阶跃 45 ms 量级）
DEADBAND = 0.3       # 舵机死区
BACKLASH = 0.4       # 机械回差（R-PERF-08 ≤1.2°，取 0.4 为实测前的保守值）
QRES = 360.0 / 4096  # 0.0879°


class Servo:
    """单关节位置伺服 + 传动非线性。"""

    def __init__(self, rig, name):
        j = rig.joints[name]
        self.name = name
        self.vmax = j["vmax"]
        self.q = j["home"]
        self.q_out = j["home"]          # 含回差的实际输出
        self.prev_cmd = j["home"]
        # 传输+电子响应：1 帧（10 ms）纯延迟，用队列实现（不能用超前代替，
        # 否则"误差"会被前瞻抵消掉，得到虚假的 0 滞后）
        self.buf = deque([j["home"]] * 1)

    def step(self, cmd, blocked=False):
        self.buf.append(cmd)
        c = self.buf.popleft()
        # 回差 + 死区：小误差不动，超过回差半宽才咬合
        e = c - self.q
        if blocked:
            v = 0.0
        elif abs(e) <= DEADBAND * 0.5:
            v = 0.0
        else:
            ee = e - math.copysign(BACKLASH * 0.5, e)
            v = ee / TAU
            v = clamp(v, -self.vmax, self.vmax)
        self.q += v * DT
        # 量化只在回读/显示时出现，不影响内部状态
        self.q_out = round(self.q / QRES) * QRES
        self.prev_cmd = cmd
        return self.q

    def current_ma(self, cmd):
        """母线电流近似：基流 + 与位置误差相关的负载电流（8° 误差≈1 A）。"""
        e = abs(cmd - self.q)
        return 120.0 + 900.0 * min(1.0, e / 8.0)


class Loop:
    """100 Hz 控制环：目标 → 固件（限位/限速/失联）→ 舵机。"""

    def __init__(self, rig, names=None, ff_ms=0.0):
        self.rig = rig
        self.names = names or rig.order
        self.servos = {n: Servo(rig, n) for n in self.names}
        self.cmd = {n: rig.joints[n]["home"] for n in self.names}
        self.ff = ff_ms / 1000.0
        self.state = "PLAY"
        self.t_since_rx = 0.0
        self.t_since_150 = None
        self.t_since_500 = None
        self.home = rig.home()
        self.log = []
        self.events = []
        self.ramp_speed = rig.failsafe["ramp_speed_deg_s"]

    def _rate_limit(self, n, want):
        """F-02：禁止可见突跳（>5°/帧）。注意这里用"突跳上限"而不是 vmax·dt——
        若按 vmax·dt 限速，目标一旦贴着 vmax，丢帧造成的滞后就永远追不回来
        （实测最大滞后 55°，见 report 第 2 轮问题 P-3）。"""
        d = want - self.cmd[n]
        cap = self.rig.failsafe["max_step_deg_per_frame"]
        if abs(d) > cap:
            d = math.copysign(cap, d)
        return self.cmd[n] + d

    def step(self, t, target, rx_ok=True, blocked=(), speed_scale=1.0):
        ev = []
        # --- 失联计时
        if rx_ok:
            self.t_since_rx = 0.0
            if self.state in ("STALL", "RAMP_HOME", "SAFE_HOLD"):
                self.state = "PLAY"
                ev.append(("recover", t, "收到新帧，回到 PLAY"))
        else:
            self.t_since_rx += DT

        if self.state == "PLAY" and not rx_ok:
            if self.t_since_rx >= 0.150:
                self.state = "STREAM_STALL"
                ev.append(("STREAM_STALL", t, "实时帧断流 150ms，保持最后目标"))
            want = {n: self.cmd[n] for n in self.names}
        elif self.state == "STREAM_STALL":
            if self.t_since_rx >= 0.5:
                self.state = "RAMP_HOME"
                ev.append(("RAMP_HOME", t, "断流 500ms，600ms 内线性回 home（≤60°/s）"))
            want = {n: self.cmd[n] for n in self.names}
        elif self.state == "RAMP_HOME":
            want = {}
            for n in self.names:
                d = self.home[n] - self.cmd[n]
                step = self.ramp_speed * DT
                want[n] = self.cmd[n] + clamp(d, -step, step)
            if all(abs(want[n] - self.home[n]) < 0.05 for n in self.names):
                self.state = "SAFE_HOLD"
                ev.append(("SAFE_HOLD", t, "已回 home，进入 SAFE_HOLD"))
        elif self.state == "SAFE_HOLD":
            want = {n: self.home[n] for n in self.names}
        else:
            want = {n: target.get(n, self.cmd[n]) for n in self.names}

        if self.state == "PLAY" and rx_ok:
            # 二值回读：目标经软限位后再限速
            for n in self.names:
                w = clamp(target.get(n, self.cmd[n]), self.rig.lo(n), self.rig.hi(n))
                self.cmd[n] = self._rate_limit(n, w)
        else:
            for n in self.names:
                self.cmd[n] = self._rate_limit(n, want[n])

        # --- 舵机
        for n in self.names:
            self.servos[n].vmax = self.rig.joints[n]["vmax"] * speed_scale
            self.servos[n].step(self.cmd[n], blocked=(n in blocked))

        self.log.append({
            "t": round(t, 3), "state": self.state,
            "cmd": {n: round(self.cmd[n], 2) for n in self.names},
            "q": {n: round(self.servos[n].q, 2) for n in self.names},
            "i_ma": {n: round(self.servos[n].current_ma(self.cmd[n]), 1) for n in self.names},
        })
        for e in ev:
            self.events.append(e)
        return ev


def load_dance():
    with open(os.path.join(data_dir(), "dance_30s.json"), encoding="utf-8") as fh:
        d = json.load(fh)
    return d


def stats(xs):
    a = np.asarray(xs, dtype=float)
    return {"rms": float(np.sqrt(np.mean(a ** 2))), "p50": float(np.percentile(a, 50)),
            "p95": float(np.percentile(a, 95)), "max": float(np.max(a)),
            "mean": float(np.mean(a))}


def run_tracking(rig, dance, ff_ms=0.0):
    """把 30 s 舞蹈目标喂进 100 Hz 环，统计跟踪误差。"""
    names = rig.order
    tracks = {n: np.array(dance["tracks"][n], dtype=float) for n in names}
    nf = len(tracks[names[0]])
    loop = Loop(rig, names, ff_ms=ff_ms)
    for n in names:
        loop.servos[n].q = tracks[n][0]
        loop.cmd[n] = tracks[n][0]
    err = {n: [] for n in names}
    adv = int(round(ff_ms / 1000.0 / DT))   # 前馈 = 目标提前 adv 帧
    for i in range(nf):
        t = i * DT
        j = min(i + adv, nf - 1)
        target = {n: tracks[n][j] for n in names}
        loop.step(t, target)
        for n in names:
            err[n].append(loop.servos[n].q - tracks[n][i])
    return err, loop, tracks


def run_stall(rig, dance, t_block=2.0, dur=6.0, mode="both"):
    """单关节被外力按住：对比"电流阈值"与"位置误差阈值"两种堵转判定。"""
    names = rig.order
    tracks = {n: np.array(dance["tracks"][n], dtype=float) for n in names}
    nf = int(dur / DT)
    i0 = int(3.0 / DT)
    joint = "elbow_R"
    loop = Loop(rig, names)
    for i in range(0, i0):
        loop.step(i * DT, {n: tracks[n][i] for n in names})
    loop.log, loop.events = [], []
    err, i_bus, states, cmds, qs, tg = [], [], [], [], [], []
    det_i = det_e = None
    cur_start = err_start = None
    degraded = False
    hold_val = None
    max_before = 0.0
    for k in range(nf):
        i = min(i0 + k, len(tracks[joint]) - 1)
        t = k * DT
        target = {n: tracks[n][i] for n in names}
        if degraded:
            # 判定后：该关节停止追目标，停在当前位置再退 2°，等外力移除
            hold_val = hold_val if hold_val is not None else loop.servos[joint].q - 2.0
            target[joint] = hold_val
        blocked = (joint,) if t >= t_block else ()
        loop.step(t, target, rx_ok=True, blocked=blocked,
                  speed_scale=0.5 if degraded else 1.0)
        cur = loop.log[-1]["i_ma"][joint]
        e = loop.servos[joint].q - target[joint]
        err.append(e)
        i_bus.append(cur)
        states.append("DEGRADED" if degraded else loop.state)
        cmds.append(loop.log[-1]["cmd"][joint])
        qs.append(loop.log[-1]["q"][joint])
        tg.append(target[joint])
        if not degraded:
            max_before = max(max_before, abs(e))
        # 判定 A：母线电流 >900mA 持续 120ms
        if mode in ("both", "current") and det_i is None and cur > 900 and t >= t_block:
            cur_start = t if cur_start is None else cur_start
            if t - cur_start >= 0.120 - 1e-9:
                det_i = t
        elif cur <= 900:
            cur_start = None
        # 判定 B：位置误差 >5° 持续 80ms（快通道）
        if mode in ("both", "error") and det_e is None and abs(e) > 5.0 and t >= t_block:
            err_start = t if err_start is None else err_start
            if t - err_start >= 0.080 - 1e-9:
                det_e = t
                degraded = True
        elif abs(e) <= 5.0:
            err_start = None
    return {"err": err, "i": i_bus, "states": states, "joint": joint,
            "t_block": t_block, "detect_t": det_i, "detect_err_t": det_e,
            "max_before": max_before,
            "cmd": cmds, "q": qs, "target": tg}


def with_headroom(rig, dance, ratio=0.85):
    """给目标留追帧余量：把每个关节轨迹绕其中位值缩幅，使 p99.5 的 |dq/dt| ≤ ratio·vmax。

    为什么需要：目标一旦被限速器削平到恰好 vmax，舵机没有任何超速余量，
    任何丢帧造成的滞后都无法追回（实测 max 误差 54.9°）。
    """
    out = {n: list(dance["tracks"][n]) for n in rig.order}
    scale_info = {}
    for n in rig.order:
        a = np.array(out[n], dtype=float)
        dv = np.abs(np.diff(a)) / DT
        p = float(np.percentile(dv, 99.5))
        lim = ratio * rig.joints[n]["vmax"]
        if p > lim and p > 0:
            k = lim / p
            mid = float(np.median(a))
            out[n] = list(mid + k * (a - mid))
            scale_info[n] = round(k, 3)
    return {"tracks": out, "scaled": scale_info}


def run_packet_loss(rig, dance, dur=6.0, seed=7):
    rng = np.random.default_rng(seed)
    names = rig.order
    tracks = {n: np.array(dance["tracks"][n], dtype=float) for n in names}
    nf = int(dur / DT)
    i0 = int(9.0 / DT)
    loop = Loop(rig, names)
    for i in range(0, i0):
        loop.step(i * DT, {n: tracks[n][i] for n in names})
    loop.log, loop.events = [], []
    loss = rng.random(nf) < 0.12
    loss[int(3.0 / DT):int(3.0 / DT) + 6] = True   # 60ms 突发丢包
    err = {n: [] for n in names}
    max_step = 0.0
    prev_q = {n: loop.servos[n].q for n in names}
    for k in range(nf):
        i = min(i0 + k, len(tracks[names[0]]) - 1)
        target = {n: tracks[n][i] for n in names}
        loop.step(k * DT, target, rx_ok=not loss[k])
        for n in names:
            err[n].append(loop.servos[n].q - tracks[n][i])
            s = abs(loop.servos[n].q - prev_q[n])
            max_step = max(max_step, s)
            prev_q[n] = loop.servos[n].q
    worst = max(names, key=lambda n: np.max(np.abs(err[n])))
    return {"err": err, "loss": loss, "max_step": max_step, "worst": worst,
            "loss_rate": float(loss.mean())}


def run_link_lost(rig, dance, dur=12.0):
    names = rig.order
    tracks = {n: np.array(dance["tracks"][n], dtype=float) for n in names}
    nf = int(dur / DT)
    i0 = int(12.0 / DT)
    loop = Loop(rig, names)
    for i in range(0, i0):
        loop.step(i * DT, {n: tracks[n][i] for n in names})
    loop.log, loop.events = [], []
    t_cut = 2.0
    err = {n: [] for n in names}
    max_step = 0.0
    prev_q = {n: loop.servos[n].q for n in names}
    for k in range(nf):
        i = min(i0 + k, len(tracks[names[0]]) - 1)
        target = {n: tracks[n][i] for n in names}
        loop.step(k * DT, target, rx_ok=(k * DT < t_cut))
        for n in names:
            err[n].append(loop.servos[n].q - tracks[n][i])
            s = abs(loop.servos[n].q - prev_q[n])
            max_step = max(max_step, s)
            prev_q[n] = loop.servos[n].q
    return {"err": err, "max_step": max_step, "events": loop.events,
            "states": [r["state"] for r in loop.log], "t_cut": t_cut,
            "q": {n: [r["q"][n] for r in loop.log] for n in names}}


def sync_check(rig, dance):
    """F-01 的单帧 vs 两帧下发：转身时腰/台的 20ms 错位等效角差。"""
    wa = np.array(dance["tracks"]["spine_yaw"])
    ba = np.array(dance["tracks"]["base_yaw"])
    v_w = np.abs(np.diff(wa)) / DT
    v_b = np.abs(np.diff(ba)) / DT
    v_tot = v_w + v_b
    mis_2frame = float(np.max(v_tot) * 0.020)
    p95 = float(np.percentile(v_tot, 95) * 0.020)
    return {"max_v_total": float(np.max(v_tot)), "p95_v_total": float(np.percentile(v_tot, 95)),
            "misalign_2frame_max_deg": mis_2frame, "misalign_2frame_p95_deg": p95,
            "single_frame_deg": 0.0, "limit_deg": 2.0}


def quant_check(rig, dance):
    """50 Hz vs 100 Hz 写的量化抖动：vmax×Δt/2 的锯齿幅度。"""
    out = {}
    for name, hz in (("50Hz", 50), ("100Hz", 100)):
        d = 1.0 / hz
        out[name] = {n: round(rig.joints[n]["vmax"] * d / 2, 2) for n in rig.order}
    return out


def main():
    rig = Rig(os.path.join(data_dir(), "rig_FD-G2-A.json"))
    dance = load_dance()

    err_a, loop_a, tracks = run_tracking(rig, dance, ff_ms=0.0)
    err_b, loop_b, _ = run_tracking(rig, dance, ff_ms=(TAU + DT) * 1000)

    rows = []
    for n in rig.order:
        sa = stats(np.abs(err_a[n]))
        sb = stats(np.abs(err_b[n]))
        rows.append({"joint": n, "vmax": rig.joints[n]["vmax"],
                     "rms_noFF": round(sa["rms"], 3), "p95_noFF": round(sa["p95"], 3),
                     "max_noFF": round(sa["max"], 3),
                     "rms_FF": round(sb["rms"], 3), "p95_FF": round(sb["p95"], 3),
                     "max_FF": round(sb["max"], 3),
                     "spec_1deg": int(sa["p95"] <= 1.0), "spec_1deg_FF": int(sb["p95"] <= 1.0)})
    with open(os.path.join(data_dir(), "tracking-error.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    stall_cur = run_stall(rig, dance, mode="current")
    stall_err = run_stall(rig, dance, mode="error")
    stall = run_stall(rig, dance, mode="both")
    ploss = run_packet_loss(rig, dance)
    hr = with_headroom(rig, dance, 0.85)
    ploss_hr = run_packet_loss(rig, hr, dur=6.0, seed=7)
    lost = run_link_lost(rig, dance)
    sync = sync_check(rig, dance)
    quant = quant_check(rig, dance)

    all_a = np.concatenate([np.abs(err_a[n]) for n in rig.order])
    all_b = np.concatenate([np.abs(err_b[n]) for n in rig.order])
    summary = {
        "no_ff": {k: round(v, 3) for k, v in stats(all_a).items()},
        "with_ff": {k: round(v, 3) for k, v in stats(all_b).items()},
        "tau_ms": TAU * 1000, "deadband_deg": DEADBAND, "backlash_deg": BACKLASH,
        "stall": {"detect_current_t": stall_cur["detect_t"],
                  "detect_error_t": stall_err["detect_err_t"],
                  "max_err_current_detector": round(stall_cur["max_before"], 2),
                  "max_err_error_detector": round(stall_err["max_before"], 2),
                  "t_block": stall["t_block"],
                  "max_err_before_detect_deg": round(stall["max_before"], 2),
                  "max_err_deg": round(float(np.max(np.abs(stall["err"]))), 2),
                  "max_current_ma": round(float(np.max(stall["i"])), 0)},
        "packet_loss": {"loss_rate": ploss["loss_rate"], "max_step_deg": round(ploss["max_step"], 3),
                        "worst_joint": ploss["worst"],
                        "p95_deg": round(float(np.percentile(np.abs(ploss["err"][ploss["worst"]]), 95)), 2),
                        "max_deg": round(float(np.max(np.abs(ploss["err"][ploss["worst"]]))), 2),
                        "with_headroom_p95_deg": round(float(np.percentile(
                            np.abs(ploss_hr["err"][ploss["worst"]]), 95)), 2),
                        "with_headroom_max_deg": round(float(np.max(
                            np.abs(ploss_hr["err"][ploss["worst"]]))), 2),
                        "headroom_scale": hr["scaled"]},
        "link_lost": {"max_step_deg": round(lost["max_step"], 3),
                      "events": [{"name": e[0], "t": round(e[1], 3), "note": e[2]} for e in lost["events"]]},
        "sync": {k: round(v, 3) if isinstance(v, float) else v for k, v in sync.items()},
        "quantization": quant,
        "frame_step_limit_deg": rig.failsafe["max_step_deg_per_frame"],
    }
    with open(os.path.join(data_dir(), "failsafe-events.json"), "w", encoding="utf-8") as fh:
        json.dump({"stall": {"detect_current_t": stall["detect_t"],
                             "detect_error_t": stall["detect_err_t"],
                             "t_block": stall["t_block"],
                             "err": [round(v, 2) for v in stall["err"]],
                             "i_ma": [round(v, 1) for v in stall["i"]],
                             "cmd": [round(v, 1) for v in stall["cmd"]],
                             "q": [round(v, 1) for v in stall["q"]],
                             "target": [round(v, 1) for v in stall["target"]],
                             "states": stall["states"]},
                   "packet_loss": {"loss": [int(x) for x in ploss["loss"]],
                                   "err": {n: [round(v, 2) for v in ploss["err"][n]]
                                           for n in (ploss["worst"], "spine_yaw", "base_yaw")},
                                   "worst": ploss["worst"]},
                   "link_lost": {"t_cut": lost["t_cut"],
                                 "states": lost["states"],
                                 "q": {n: [round(v, 1) for v in lost["q"][n]]
                                       for n in ("elbow_R", "spine_yaw", "base_yaw")},
                                 "events": [{"name": e[0], "t": round(e[1], 3), "note": e[2]}
                                            for e in lost["events"]]},
                   "summary": summary}, fh, ensure_ascii=False)

    # ---------- 图：跟踪误差
    tt = np.arange(len(err_a["sh_L_pitch"])) * DT
    fig, ax = plt.subplots(2, 2, figsize=(11, 5.6))
    for n, c in (("sh_L_pitch", "#0b5c8a"), ("spine_yaw", "#d99a1a"), ("elbow_R", "#1c6b3c")):
        ax[0][0].plot(tt, err_a[n], lw=0.7, color=c, label=n)
        ax[0][1].plot(tt, err_b[n], lw=0.7, color=c, label=n)
    ax[0][0].set_title("跟踪误差（纯位置环，无前馈）RMS=%.2f° p95=%.2f°"
                       % (stats(all_a)["rms"], stats(all_a)["p95"]), fontsize=9)
    ax[0][1].set_title("跟踪误差（前馈 29ms = 1帧传输+τ）RMS=%.2f° p95=%.2f°"
                       % (stats(all_b)["rms"], stats(all_b)["p95"]), fontsize=9)
    for a in ax[0]:
        a.set_ylabel("q_actual − q_target (°)")
        a.set_xlabel("t (s)")
        a.legend(fontsize=7, ncol=3)
        a.grid(alpha=.25)
    bins = np.arange(0, 4.2, 0.1)
    ax[1][0].hist(np.abs(all_a), bins=bins, color="#c0392b", alpha=.75, label="无前馈")
    ax[1][0].hist(np.abs(all_b), bins=bins, color="#1c6b3c", alpha=.75, label="前馈 19ms")
    ax[1][0].axvline(1.0, color="#333", ls="--", lw=1)
    ax[1][0].text(1.03, 1, "±1.0° 重复定位线", fontsize=7)
    ax[1][0].set_title("误差分布（30 s × 13 关节 × 100 Hz）", fontsize=9)
    ax[1][0].legend(fontsize=7.5)
    names = rig.order
    y = np.arange(len(names))
    ax[1][1].barh(y - 0.2, [stats(np.abs(err_a[n]))["p95"] for n in names], 0.4,
                  color="#c0392b", label="无前馈")
    ax[1][1].barh(y + 0.2, [stats(np.abs(err_b[n]))["p95"] for n in names], 0.4,
                  color="#1c6b3c", label="前馈")
    ax[1][1].set_yticks(y)
    ax[1][1].set_yticklabels(names, fontsize=7)
    ax[1][1].axvline(1.0, color="#333", ls="--", lw=1)
    ax[1][1].set_xlabel("p95 误差 (°)")
    ax[1][1].set_title("逐关节 p95", fontsize=9)
    ax[1][1].legend(fontsize=7.5)
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir(), "tracking.png"), dpi=170)
    plt.close(fig)

    # ---------- 图：量化
    fig, ax = plt.subplots(figsize=(7.6, 3.2))
    names = [n for n in rig.order]
    w = 0.38
    x = np.arange(len(names))
    ax.bar(x - w / 2, [quant["50Hz"][n] for n in names], w, label="50 Hz 写（Δ=20ms）", color="#c0392b")
    ax.bar(x + w / 2, [quant["100Hz"][n] for n in names], w, label="100 Hz 写（Δ=10ms）", color="#1c6b3c")
    ax.axhline(1.0, color="#333", ls="--", lw=1)
    ax.text(0, 1.03, "±1.0° 指标", fontsize=7)
    ax.set_xticks(x)
    ax.set_xticklabels(names, rotation=55, fontsize=6.6)
    ax.set_ylabel("量化锯齿半幅 (°)")
    ax.set_title("写频率与量化抖动：vmax×Δt/2（180–240 °/s 关节在 50 Hz 下已超 ±1.0°）", fontsize=8.5)
    ax.legend(fontsize=7.5)
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir(), "quantization.png"), dpi=170)
    plt.close(fig)

    # ---------- 图：三段降级
    fig, ax = plt.subplots(3, 1, figsize=(10.6, 7.2))
    ts = np.arange(len(stall_err["err"])) * DT
    ax[0].plot(ts, stall_err["err"], lw=1.0, color="#c0392b", label="elbow_R 位置误差（误差判定路径）")
    ax[0].plot(ts, np.array(stall_err["i"]) / 200.0, lw=0.8, color="#0b5c8a",
               label="母线电流 (×200 mA)")
    ax[0].axvline(stall["t_block"], color="#333", ls=":", lw=1)
    if stall_cur["detect_t"]:
        ax[0].axvline(stall_cur["detect_t"], color="#c0392b", ls="--", lw=1.1)
        ax[0].text(stall_cur["detect_t"] + 0.06, 9.2, "电流判定 +%.0fms"
                   % ((stall_cur["detect_t"] - stall["t_block"]) * 1000), fontsize=7, color="#c0392b")
    if stall_err["detect_err_t"]:
        ax[0].axvline(stall_err["detect_err_t"], color="#1c6b3c", ls="--", lw=1.1)
        ax[0].text(stall_err["detect_err_t"] + 0.06, 7.4, "误差判定 +%.0fms"
                   % ((stall_err["detect_err_t"] - stall["t_block"]) * 1000), fontsize=7, color="#1c6b3c")
    ax[0].text(stall["t_block"] - 0.42, 6.0, "外力阻挡", fontsize=7, color="#555")
    ax[0].set_title("① 单关节受阻（elbow_R 被按住）：电流阈值 vs 位置误差快通道", fontsize=9)
    ax[0].set_ylabel("° / ×200mA")
    ax[0].legend(fontsize=7)

    tsl = np.arange(len(ploss["loss"])) * DT
    ax[1].plot(tsl, ploss["err"][ploss["worst"]], lw=0.8, color="#0b5c8a",
               label="%s 误差" % ploss["worst"])
    lostf = np.where(ploss["loss"])[0]
    ax[1].plot(tsl[lostf], np.full(len(lostf), -3.2), "|", ms=4, color="#c0392b", label="丢帧")
    ax[1].set_title("② 丢包（12%% 随机 + 3.0s 处 60ms 突发）：保持最后目标，F-02 限速插值", fontsize=9)
    ax[1].set_ylabel("°")
    ax[1].legend(fontsize=7, ncol=2)

    tsi = np.arange(len(lost["states"])) * DT
    ax[2].plot(tsi, lost["q"]["base_yaw"], lw=0.9, color="#8e44ad", label="base_yaw")
    ax[2].plot(tsi, lost["q"]["elbow_R"], lw=0.9, color="#1c6b3c", label="elbow_R")
    ax[2].plot(tsi, lost["q"]["spine_yaw"], lw=0.9, color="#d99a1a", label="spine_yaw")
    for e in lost["events"]:
        ax[2].axvline(e[1], color="#333", ls="--", lw=0.9)
        ax[2].text(e[1] + 0.05, 60, e[0], fontsize=6.6, rotation=90)
    ax[2].axvline(lost["t_cut"], color="#c0392b", ls=":", lw=1.2)
    ax[2].set_title("③ 断连（2.0s 起完全断流）：150ms 保持 → 500ms 回 home → 10s SAFE_HOLD", fontsize=9)
    ax[2].set_xlabel("t (s)")
    ax[2].set_ylabel("°")
    ax[2].legend(fontsize=7, ncol=3)
    for a in ax:
        a.grid(alpha=.2)
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir(), "failsafe.png"), dpi=170)
    plt.close(fig)

    print(json.dumps(summary, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
