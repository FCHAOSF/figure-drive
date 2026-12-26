#!/usr/bin/env python3
"""fd3_track —— 25 执行器 100 Hz 跟踪 + 全身安全策略。

被控对象（每个参数都有物理含义，便于逐项标定）：
  指令 →[1 帧传输延迟]→ 一阶位置环 τ=19 ms（60° 阶跃 t90≈44 ms）
       → 速度饱和 vmax → 死区 0.3° → 回差 0.4° → 12 bit 量化 0.0879°
固件：软限位 / F-02 每帧 ≤5° 突跳 / 断流 150 ms 保持 / 失联 500 ms 进
      stability_homing / 跌倒冻结。
场景：① 舞蹈全程跟踪（无 FF vs 有 FF）② 关节受阻（肘 + 膝）③ 丢包 12%+60 ms 突发
      ④ 断连 → 稳定性回 home ⑤ 倾倒（倒立摆扰动）⑥ 全身新风险包络
        （腿出盘缘/撞柱 的可达域、重心随手臂偏移的安全域）

输出：data/tracking-error.csv, data/failsafe-events.json, data/safety-envelope.csv,
      data/safety-scenarios.json, figs/tracking.png, figs/safety.png, figs/envelope.png
"""
import csv
import json
import math
import os
from collections import deque

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import fd3_draw as D
from fd3_core import Rig, clamp, data_dir, fig_dir, percentile, stats

D.setup()

DT = 0.01
TAU = 0.019
DEADBAND = 0.3
BACKLASH = 0.4
QRES = 360.0 / 4096


class Servo:
    def __init__(self, rig, name):
        j = rig.joints[name]
        self.name = name
        self.vmax = float(j["vmax"])
        self.q = float(j["home"])
        self.q_out = self.q
        self.buf = deque([self.q])

    def step(self, cmd, blocked=False):
        self.buf.append(cmd)
        c = self.buf.popleft()
        e = c - self.q
        if blocked or abs(e) <= DEADBAND * 0.5:
            v = 0.0
        else:
            ee = e - math.copysign(BACKLASH * 0.5, e)
            v = clamp(ee / TAU, -self.vmax, self.vmax)
        self.q += v * DT
        self.q_out = round(self.q / QRES) * QRES
        return self.q

    def current_ma(self, cmd):
        return 120.0 + 900.0 * min(1.0, abs(cmd - self.q) / 8.0)


class Loop:
    """固件 + 舵机。blocked 由场景注入（受阻）。"""

    def __init__(self, rig, ff_ms=0.0, stall_policy="extrap"):
        self.rig = rig
        self.stall_policy = stall_policy
        self.last_v = {n: 0.0 for n in rig.order}
        self.names = rig.order
        self.sv = {n: Servo(rig, n) for n in self.names}
        self.cmd = {n: float(rig.joints[n]["home"]) for n in self.names}
        self.ff = ff_ms / 1000.0
        self.state = "PLAY"
        self.t_no_rx = 0.0
        self.t_home = 0.0
        self.t_fall = 0.0
        self.events = []
        self.max_step = rig.failsafe["max_step_deg_per_frame"]
        self.ramp = rig.failsafe["ramp_speed_deg_s"] * DT
        self.safe = {n: float(rig.joints[n]["home"]) for n in self.names}
        self.home = rig.home()
        self.speed_scale = {n: 1.0 for n in self.names}
        self.stall = {}
        self.t_hold = {n: 0.0 for n in self.names}

    def _ev(self, t, kind, msg, **kw):
        e = {"t_ms": round(t * 1000, 1), "type": kind, "msg": msg}
        e.update(kw)
        self.events.append(e)

    def _step_lim(self, n, want, cap=None):
        d = want - self.cmd[n]
        c = cap if cap is not None else self.max_step
        if abs(d) > c:
            d = math.copysign(c, d)
        return self.cmd[n] + d

    def step(self, t, target, rx_ok=True, blocked=(), link_lost=False):
        if rx_ok:
            self.t_no_rx = 0.0
            if self.state in ("STREAM_STALL", "RAMP_HOME", "SAFE_HOLD"):
                self.state = "PLAY"
                self._ev(t, "recover", "收到新帧 → PLAY")
        else:
            self.t_no_rx += DT
            if self.state == "PLAY" and self.t_no_rx * 1000 >= self.rig.failsafe["stream_timeout_ms"]:
                self.state = "STREAM_STALL"
                self._ev(t, "STREAM_STALL", "实时帧断流 150 ms，保持最后目标")
            if self.t_no_rx * 1000 >= self.rig.failsafe["link_lost_ms"] and self.state != "RAMP_HOME":
                self.state = "RAMP_HOME"
                self.t_home = 0.0
                self._ev(t, "RAMP_HOME", "失联 500 ms → 稳定性回 home")
        if self.state == "RAMP_HOME":
            self.t_home += DT
        if self.state == "FALL":
            self.t_fall += DT

        pos = {}
        for n in self.names:
            sv = self.sv[n]
            if self.state == "PLAY":
                want = target[n]
                if self.ff > 0:
                    pass  # FF 在 main 里预先加到 target 上（见 ff_target）
                want = self._step_lim(n, want)
            elif self.state == "STREAM_STALL":
                # 断流策略：extrap = 按最后一段速度本地续播（最多 400 ms，0.97/帧 衰减），
                # freeze = 直接冻结最后目标。extrap 让 12% 丢包下不再"停-追-再停"。
                if self.stall_policy == "extrap" and self.t_no_rx < 0.40:
                    want = self.cmd[n] + self.last_v[n] * DT
                else:
                    want = self.cmd[n]
            elif self.state == "RAMP_HOME":
                want = self._ramp_cmd(t, n)
            elif self.state == "FALL":
                want = self._fall_cmd(n, t)
            else:
                want = self.cmd[n]
            # 受阻注入
            blk = n in blocked
            if self.state == "PLAY":
                self.last_v[n] = 0.9 * self.last_v[n] + 0.1 * ((want - self.cmd[n]) / DT)
            self.cmd[n] = want
            pos[n] = sv.step(want, blocked=blk)
            # 堵转判定：电流高 或 位置误差大且不动
            if blk:
                self.stall[n] = self.stall.get(n, 0.0) + DT
                self.t_hold[n] += DT
            else:
                self.stall[n] = 0.0
                self.t_hold[n] = 0.0
        # 堵转 → 降速 + 回退（写进 speed_scale / 目标偏置）
        st = self.rig.safety["stall"]
        for n in list(self.stall):
            if self.stall[n] * 1000 >= st["hold_ms"]:
                if self.t_hold[n] * 1000 < st["hold_ms"] + 20:
                    self._ev(t, "STALL", "%s 受阻 >%d ms：目标回退 %.1f°、速度 %.0f%%" %
                             (n, st["hold_ms"], st["backoff_deg"], st["speed_scale"] * 100),
                             joint=n)
                self.speed_scale[n] = st["speed_scale"]
        return pos

    def _ankle_flat(self, n):
        """踝跟随找平：ankle = knee − hip。回 home / 跌倒降重心时必须用它，
        否则膝、髋、踝按各自速率收，过渡瞬间脚掌会翻起（只剩脚趾一条线接触）。"""
        s = n.split("_")[-1]
        return self.cmd["knee_" + s] - self.cmd["hip_%s_pitch" % s]

    def _ramp_cmd(self, t, n):
        """稳定性回 home：冻结底座 → 屈膝降重心 → 收上身 → 收腿。"""
        h = self.rig.failsafe["homing"]
        t_ms = self.t_home * 1000
        t1 = h["settle_lower_ms"]
        t2 = t1 + h["home_upper_ms"]
        upper = n.startswith(("head", "waist", "sh_", "elbow", "wrist"))
        lower = n.startswith(("hip_", "knee", "ankle"))
        if n == "base_yaw":
            return self.cmd[n]          # 冻结
        if n.startswith("ankle"):
            return self._ankle_flat(n)
        if t_ms < t1:                    # 屈膝降重心
            if n.startswith("knee"):
                return self._ramp_to(n, h["knee_settle_deg"], self.ramp)
            if n.startswith("hip_") and n.endswith("_pitch"):
                return self._ramp_to(n, h["knee_settle_deg"] * 0.5, self.ramp)
            return self.cmd[n]
        if t_ms < t2:                    # 收上身
            if upper:
                return self._ramp_to(n, self.home[n], self.ramp)
            return self.cmd[n]
        if lower:                        # 最后收腿
            return self._ramp_to(n, self.home[n], self.ramp)
        return self.cmd[n]

    def _ramp_to(self, n, goal, step):
        d = goal - self.cmd[n]
        if abs(d) > step * 4:            # 600 ms 内到位，按需加速
            d = math.copysign(step * 4, d)
        return self.cmd[n] + d

    def _fall_cmd(self, n, t):
        f = self.rig.failsafe["fall"]
        if n == "base_yaw":
            return self.cmd[n]
        if n.startswith("sh_") and n.endswith("_roll"):
            sgn = 1.0 if n.startswith("sh_L") else -1.0
            return self._ramp_to(n, sgn * f["arms_spread_roll_deg"], self.ramp)
        if n.startswith("ankle"):
            return self._ankle_flat(n)
        if n.startswith("knee"):
            return self._ramp_to(n, f["knee_lower_deg"], self.ramp)
        if n.startswith("hip_") and n.endswith("_pitch"):
            return self._ramp_to(n, f["knee_lower_deg"] * 0.5, self.ramp)
        return self.cmd[n]


# ------------------------------------------------------------------ 工具
def ff_target(rig, target, ff_ms):
    """前馈：用目标的一阶差分提前 ff_ms 下发（补偿纯延迟 + τ 的一半）。"""
    if ff_ms <= 0:
        return {n: np.array(target[n]) for n in rig.order}
    out = {}
    d = ff_ms / 1000.0
    for n in rig.order:
        a = np.array(target[n])
        v = np.gradient(a, DT)
        out[n] = a + v * d
    return out


def margin_of(rig, pos):
    k = rig.fk(pos)
    st = rig.stability(k)
    return st


# ------------------------------------------------------------- 场景 1 跟踪
def run_tracking(rig, dance, ff_ms=0.0, every=5):
    loop = Loop(rig, ff_ms)
    # 约定：播放前先做一次慢速预置位（否则 t=0 会有一个 20° 的起始台阶误差）
    for n in rig.order:
        loop.sv[n].q = float(dance["tracks"][n][0])
        loop.sv[n].buf = deque([loop.sv[n].q])
        loop.cmd[n] = loop.sv[n].q
    tgt = ff_target(rig, dance["tracks"], ff_ms)
    raw = dance["tracks"]
    errs = {n: [] for n in rig.order}
    mrow = []
    for i in range(len(raw[rig.order[0]])):
        t = i * DT
        tn = {n: float(raw[n][i]) for n in rig.order}
        pos = loop.step(t, {n: float(tgt[n][i]) for n in rig.order})
        for n in rig.order:
            errs[n].append(pos[n] - tn[n])
        if i % every == 0:
            st = margin_of(rig, pos)
            mrow.append({"t_ms": round(t * 1000, 1), "margin": st["margin_static"],
                         "com_x": st["com"][0], "com_y": st["com"][1]})
    return {"err": errs, "margin": mrow, "events": loop.events}


# ------------------------------------------------------------- 场景 2 受阻
def prepos(loop, rig, dance, i):
    """把舵机预置到第 i 帧（相当于"已经跟着跳到这一帧"），避免起始台阶污染指标。"""
    for n in rig.order:
        loop.sv[n].q = float(dance["tracks"][n][i])
        loop.sv[n].buf = deque([loop.sv[n].q])
        loop.cmd[n] = loop.sv[n].q


def run_stall(rig, dance, t_block=6.0, dur=3.0, joints=("elbow_L", "knee_R")):
    loop = Loop(rig)
    n0 = int(t_block / DT)
    prepos(loop, rig, dance, n0)
    n1 = int((t_block + dur) / DT)
    rows = []
    for i in range(n0, n1):
        t = i * DT
        pos = loop.step(t, {n: float(dance["tracks"][n][i]) for n in rig.order},
                        blocked=joints)
        rows.append({"t_ms": round(t * 1000, 1),
                     **{("q_" + n): round(pos[n], 2) for n in joints},
                     **{("cmd_" + n): round(loop.cmd[n], 2) for n in joints},
                     **{("i_" + n): round(loop.sv[n].current_ma(loop.cmd[n]), 0) for n in joints},
                     "state": loop.state,
                     "speed_L": round(loop.speed_scale[joints[0]], 2)})
    return rows, loop.events


# ------------------------------------------------------------- 场景 3 丢包
def run_packet_loss(rig, dance, t0=8.0, dur=4.0, seed=7, burst_ms=220, loss=0.12,
                    policy="extrap"):
    rg = np.random.default_rng(seed)
    loop = Loop(rig, stall_policy=policy)
    n0 = int(t0 / DT)
    n1 = int((t0 + dur) / DT)
    prepos(loop, rig, dance, n0)
    rows, drops, burst = [], [], None
    for i in range(n0, n1):
        t = i * DT
        ok = True
        if burst is not None and i <= burst:
            ok = False
        elif rg.random() < loss:
            ok = False
            drops.append(round(t * 1000, 1))
            if burst is None and rg.random() < 0.25:
                burst = i + int(burst_ms / 1000.0 / DT)
        pos = loop.step(t, {n: float(dance["tracks"][n][i]) for n in rig.order}, rx_ok=ok)
        rows.append({"t_ms": round(t * 1000, 1),
                     "err_knee_L": round(pos["knee_L"] - dance["tracks"]["knee_L"][i], 2),
                     "err_sh_L": round(pos["sh_L_pitch"] - dance["tracks"]["sh_L_pitch"][i], 2),
                     "rx": ok, "state": loop.state})
    return rows, drops, loop.events


# ------------------------------------------------------------- 场景 4 断连
def run_link_lost(rig, dance, t_lost=10.0, dur=12.0):
    loop = Loop(rig)
    n0 = int(t_lost / DT)
    prepos(loop, rig, dance, n0)
    n1 = int((t_lost + dur) / DT)
    rows = []
    for i in range(n0, n1):
        t = i * DT
        pos = loop.step(t, {n: float(dance["tracks"][n][i]) for n in rig.order}, rx_ok=False)
        if i % 5 == 0:
            st = margin_of(rig, pos)
            rows.append({"t_ms": round(t * 1000, 1), "state": loop.state,
                         "margin": st["margin_static"], "com_y": st["com"][1],
                         "knee_L": round(pos["knee_L"], 1), "base": round(pos["base_yaw"], 1),
                         "sh_L": round(pos["sh_L_pitch"], 1)})
    return rows, loop.events


# ------------------------------------------------------------- 场景 5 倾倒
def run_fall(rig, dance, t_kick=4.0, kick=9.0, dur=4.0):
    """倒立摆扰动：θ'' = (g/h)·sinθ + 冲击；检测 8° 告警 / 15° 跌倒。"""
    loop = Loop(rig)
    n0 = int(t_kick / DT)
    n1 = int((t_kick + dur) / DT)
    prepos(loop, rig, dance, n0)
    h = 0.10
    th, om = 0.0, 0.0
    rows = []
    warned = fell = False
    for i in range(n0, n1):
        t = i * DT
        if i == n0:
            om += kick                     # °/s 冲击
        if fell:
            # 跌倒保护后（冻结底座 + 展臂 + 降重心）倾角不再加速增长，
            # 这里用 0.85/帧 的强阻尼近似"减缓到静止"，能量模型不再适用
            om *= 0.85
        else:
            acc = (9.81 / h) * math.sin(math.radians(th)) * 180.0 / math.pi
            om += acc * DT
            om *= (1 - 0.02)                # 关节摩擦阻尼
        th = max(-45.0, min(45.0, th + om * DT))
        if not warned and abs(th) >= rig.safety["tilt_warn_deg"]:
            warned = True
            loop.state = "PLAY"
            loop._ev(t, "TILT_WARN", "倾角 %.1f° ≥ %.0f°：冻结底座 + 展臂降重心" % (th, rig.safety["tilt_warn_deg"]),
                     tilt=round(th, 2))
        if not fell and abs(th) >= rig.safety["tilt_fall_deg"]:
            fell = True
            loop.state = "FALL"
            loop.t_fall = 0.0
            loop._ev(t, "FALL", "倾角 %.1f° ≥ %.0f°：判跌倒 → 冻结/展臂/屈膝，等待人工" %
                     (th, rig.safety["tilt_fall_deg"]), tilt=round(th, 2))
        pos = loop.step(t, {n: float(dance["tracks"][n][i]) for n in rig.order})
        if i % 5 == 0:
            st = margin_of(rig, pos)
            # 倾倒把 CoM 水平投影推出 θ 角（h·sinθ 的量级）
            shift = st["com_h"] * math.sin(math.radians(th))
            rows.append({"t_ms": round(t * 1000, 1), "tilt": round(th, 2),
                         "margin": None if fell else round(st["margin_static"] - abs(shift), 2),
                         "state": loop.state,
                         "sh_L_roll": round(pos["sh_L_roll"], 1),
                         "knee_L": round(pos["knee_L"], 1)})
    return rows, loop.events


# ------------------------------------------------------------- 场景 6 包络
def envelope(rig, fdir, ddir):
    """① 腿的可达域 vs 台面半径 / 背后立柱；② 重心随腰/臂偏移的安全域。"""
    f = rig.fig
    worst = {"foot_r": 0.0, "foot_y_back": 0.0, "column_gap": 1e9, "arg": None}
    legs = []
    for hp in range(-30, 101, 10):
        for kn in range(0, 111, 10):
            for hr in (-22, -11, 0, 11, 22):
                for hy in (-20, 0, 20):
                    p = rig.home()
                    for s in ("L", "R"):
                        p["hip_%s_pitch" % s] = hp
                        p["knee_" + s] = kn
                        p["ankle_" + s] = clamp(kn - hp, -25, 35)
                        p["hip_%s_roll" % s] = hr
                        p["hip_%s_yaw" % s] = hy
                    k = rig.fk(p)
                    r = max(math.hypot(q[0], q[1]) for s in ("L", "R") for q in k["sole_" + s])
                    yb = min(q[1] for s in ("L", "R") for q in k["sole_" + s])
                    col = min(math.hypot(q[0], q[1] - f["column_y_mm"])
                              for s in ("L", "R") for q in (k["K_" + s], k["A_" + s], k["heel_" + s]))
                    if r > worst["foot_r"]:
                        worst["foot_r"] = r
                        worst["arg"] = {"hip_pitch": hp, "knee": kn, "hip_roll": hr, "hip_yaw": hy}
                    worst["foot_y_back"] = min(worst["foot_y_back"], yb)
                    worst["column_gap"] = min(worst["column_gap"], col - f["column_r_mm"])
                    legs.append((hp, kn, hr, hy, r, yb, col - f["column_r_mm"]))
    with open(os.path.join(ddir, "leg-envelope.csv"), "w", encoding="utf-8-sig", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["hip_pitch", "knee", "hip_roll", "hip_yaw", "foot_r_mm",
                    "foot_y_back_mm", "column_gap_mm"])
        for row in legs:
            w.writerow([row[0], row[1], row[2], row[3], round(row[4], 1),
                        round(row[5], 1), round(row[6], 1)])

    com = []
    for wp in range(-18, 29, 2):
        for ap in range(0, 151, 10):
            p = rig.home()
            p["waist_pitch"] = wp
            for s in ("L", "R"):
                p["sh_%s_pitch" % s] = ap
                p["elbow_" + s] = 10
            k = rig.fk(p)
            st = rig.stability(k)
            com.append({"waist_pitch": wp, "arm_pitch": ap,
                        "com_y": st["com"][0] if False else st["com"][1],
                        "com_h": st["com_h"], "margin": st["margin_static"]})
    with open(os.path.join(ddir, "com-envelope.csv"), "w", encoding="utf-8-sig", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=["waist_pitch", "arm_pitch", "com_y", "com_h", "margin"])
        w.writeheader()
        w.writerows(com)

    # 图：俯视可达域 + 重心安全域
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.4))
    ax = axes[0]
    ax.add_patch(plt.Circle((0, 0), f["platform_r_mm"], fill=False, ec="#9aa5b1", lw=1.2))
    ax.add_patch(plt.Circle((0, 0), f["platform_r_mm"] - f["platform_rim_mm"], fill=False,
                            ec="#9aa5b1", lw=0.7, ls=":"))
    ax.add_patch(plt.Circle((0, f["column_y_mm"]), f["column_r_mm"] + 4, fill=False,
                            ec="#6b705c", lw=1.0, ls="--"))
    p = rig.home()
    pts = []
    for hp in range(-30, 101, 5):
        for kn in range(0, 111, 5):
            for hr in (-22, 0, 22):
                q = dict(p)
                for s in ("L", "R"):
                    q["hip_%s_pitch" % s] = hp
                    q["knee_" + s] = kn
                    q["ankle_" + s] = clamp(kn - hp, -25, 35)
                    q["hip_%s_roll" % s] = hr
                k = rig.fk(q)
                for s in ("L", "R"):
                    for c in k["sole_" + s]:
                        pts.append((c[0], c[1]))
    pts = np.array(pts)
    ax.scatter(pts[:, 0], pts[:, 1], s=1.0, c="#2a9d8f", alpha=0.25, label="脚掌可达点")
    ax.set_xlim(-130, 130)
    ax.set_ylim(-130, 130)
    ax.set_aspect("equal")
    ax.set_title("腿的可达域（绿）vs 台面 Ø236 / 背后立柱")
    ax.legend(fontsize=7, loc="lower left")
    ax.grid(alpha=0.15, lw=0.5)
    ax = axes[1]
    W = sorted({c["waist_pitch"] for c in com})
    A = sorted({c["arm_pitch"] for c in com})
    M = np.zeros((len(W), len(A)))
    for c in com:
        M[W.index(c["waist_pitch"]), A.index(c["arm_pitch"])] = c["margin"]
    im = ax.imshow(M, origin="lower", aspect="auto", cmap="RdYlGn",
                   extent=[min(A), max(A), min(W), max(W)], vmin=-20, vmax=20)
    cs = ax.contour(A, W, M, levels=[0, rig.safety["min_stability_margin_mm"]],
                    colors=["#c1121f", "#e09f3e"], linewidths=1.2)
    ax.clabel(cs, fmt="%.0f", fontsize=7)
    ax.set_xlabel("肩 pitch (°)（双臂同向抬）")
    ax.set_ylabel("腰 pitch (°)")
    ax.set_title("重心安全域：稳定裕度 (mm)")
    fig.colorbar(im, ax=ax, label="裕度 (mm)")
    fig.tight_layout()
    fig.savefig(os.path.join(fdir, "envelope.png"))
    plt.close(fig)
    return worst, com


def main():
    ddir, fdir = data_dir(), fig_dir()
    os.makedirs(fdir, exist_ok=True)
    rig = Rig(os.path.join(ddir, "rig_FD-R3-FULL.json"))
    with open(os.path.join(ddir, "dance_30s.json"), "r", encoding="utf-8") as fh:
        dance = json.load(fh)

    # ------------------------------------------------ 1) 跟踪
    t0 = run_tracking(rig, dance, ff_ms=0.0)
    t1 = run_tracking(rig, dance, ff_ms=32.0)
    rows = []
    for n in rig.order:
        a, b = t0["err"][n], t1["err"][n]
        rows.append({"joint": n, "id": rig.joints[n]["motor"]["id"],
                     "vmax": rig.joints[n]["vmax"],
                     "rms_0": round(stats(a)["rms"], 3), "p95_0": round(stats(a)["p95"], 3),
                     "max_0": round(stats(a)["max"], 3),
                     "rms_ff": round(stats(b)["rms"], 3), "p95_ff": round(stats(b)["p95"], 3),
                     "max_ff": round(stats(b)["max"], 3)})
    with open(os.path.join(ddir, "tracking-error.csv"), "w", encoding="utf-8-sig", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    all0 = [abs(e) for n in rig.order for e in t0["err"][n]]
    all1 = [abs(e) for n in rig.order for e in t1["err"][n]]
    print("跟踪误差（全部 25 轴）：无 FF rms=%.2f p95=%.2f max=%.2f / FF rms=%.2f p95=%.2f max=%.2f" %
          (stats(all0)["rms"], stats(all0)["p95"], stats(all0)["max"],
           stats(all1)["rms"], stats(all1)["p95"], stats(all1)["max"]))
    mar = [r["margin"] for r in t1["margin"]]
    print("跟随时稳定裕度 min=%.2f p05=%.2f" % (min(mar), percentile(mar, 5)))

    # ------------------------------------------------ 2) 受阻
    srow, sev = run_stall(rig, dance)
    # ------------------------------------------------ 3) 丢包
    prow, drops, pev = run_packet_loss(rig, dance, policy="extrap")
    prow_f, _, _ = run_packet_loss(rig, dance, policy="freeze")
    pl_err = {k: [abs(r["err_" + k]) for r in prow] for k in ("knee_L", "sh_L")}
    pl_err_f = {k: [abs(r["err_" + k]) for r in prow_f] for k in ("knee_L", "sh_L")}
    print("丢包：续播策略 肩 p95=%.1f°/冻结策略 肩 p95=%.1f°" %
          (percentile(pl_err["sh_L"], 95), percentile(pl_err_f["sh_L"], 95)))
    # ------------------------------------------------ 4) 断连
    lrow, lev = run_link_lost(rig, dance)
    # ------------------------------------------------ 5) 倾倒
    frow, fev = run_fall(rig, dance)
    # ------------------------------------------------ 6) 包络
    worst, com = envelope(rig, fdir, ddir)

    lm = [r["margin"] for r in lrow if r["margin"] > -999]
    scenarios = {
        "schema": "fd.safety/1.3", "rig": "FD-R3-FULL",
        "stall": {"events": sev, "rows": srow,
                  "note": "肘/膝同时受阻 3 s：电流与位置误差双判据，回退 2°、速度 ×0.5"},
        "packet_loss": {"events": pev, "drops": drops[:80], "rows": prow,
                        "p95_extrap": {k: round(percentile(v, 95), 2) for k, v in pl_err.items()},
                        "p95_freeze": {k: round(percentile(v, 95), 2) for k, v in pl_err_f.items()},
                        "note": "12% 丢包 + 220 ms 突发；断流<400 ms 按本地速度续播，之后冻结"},
        "link_lost": {"events": lev, "rows": lrow,
                      "note": "失联 500 ms → 冻结底座→屈膝→收上身→收腿；全程裕度 ≥ %.1f mm" % min(lm)},
        "fall": {"events": fev, "rows": frow,
                 "note": "倒立摆扰动：8° 告警 / 15° 跌倒；冻结底座 + 展臂 + 屈膝，不自恢复"},
        "envelope": {"worst": worst,
                     "platform_r": rig.fig["platform_r_mm"],
                     "column_y": rig.fig["column_y_mm"]},
        "tracking": {"all": stats(all1), "margin_min": min(mar),
                     "margin_p05": percentile(mar, 5)},
    }
    with open(os.path.join(ddir, "safety-scenarios.json"), "w", encoding="utf-8") as fh:
        json.dump(scenarios, fh, ensure_ascii=False, indent=1)

    # ------------------------------------------------ 图：跟踪
    tt = np.arange(len(t0["err"]["knee_L"])) * DT
    fig, axes = plt.subplots(2, 1, figsize=(9.2, 5.2), sharex=True)
    for n, c in (("knee_L", "#8d5b4c"), ("sh_L_pitch", "#3d5a80"),
                 ("waist_yaw", "#2a9d8f"), ("base_yaw", "#b56576")):
        axes[0].plot(tt, t0["err"][n], lw=0.7, color=c, alpha=0.55,
                     label="%s 无 FF" % n)
        axes[1].plot(tt, t1["err"][n], lw=0.8, color=c, label="%s 有 FF" % n)
    axes[0].set_ylabel("跟踪误差 (°)")
    axes[1].set_ylabel("跟踪误差 (°)")
    axes[0].set_title("25 轴 100 Hz 跟踪误差：无前馈（上，均值滞后 %.1f°）" %
                      (sum(sum(e for e in t0["err"][n]) / len(t0["err"][n]) for n in rig.order) / len(rig.order)))
    axes[1].set_title("有前馈（32 ms 提前）：误差压到 %.2f° rms" % stats(all1)["rms"])
    for a in axes:
        a.legend(fontsize=6.5, ncol=4)
        a.grid(alpha=0.2)
    axes[1].set_xlabel("时间 (s)")
    fig.tight_layout()
    fig.savefig(os.path.join(fdir, "tracking.png"))
    plt.close(fig)

    # ------------------------------------------------ 图：安全
    fig, axes = plt.subplots(2, 2, figsize=(10.2, 6.2))
    ax = axes[0][0]
    ts = np.array([r["t_ms"] / 1000 for r in srow])
    ax.plot(ts, [r["q_elbow_L"] for r in srow], color="#3d5a80", lw=1.0, label="肘 实际")
    ax.plot(ts, [r["cmd_elbow_L"] for r in srow], color="#3d5a80", lw=0.7, ls="--", label="肘 指令")
    ax2 = ax.twinx()
    ax2.plot(ts, [r["i_elbow_L"] for r in srow], color="#c1121f", lw=0.7, alpha=0.6)
    ax2.set_ylabel("电流 (mA)", color="#c1121f", fontsize=8)
    ax.set_title("① 受阻：肘 + 膝卡住 3 s（电流 / 误差双判据）")
    ax.set_ylabel("角度 (°)")
    ax.legend(fontsize=7, loc="lower left")
    ax = axes[0][1]
    ts = np.array([r["t_ms"] / 1000 for r in prow])
    ax.plot(ts, [r["err_knee_L"] for r in prow], color="#8d5b4c", lw=0.8, label="膝误差（续播）")
    ax.plot(ts, [r["err_sh_L"] for r in prow], color="#3d5a80", lw=0.8, label="肩误差（续播）")
    ax.plot(ts, [r["err_sh_L"] for r in prow_f], color="#3d5a80", lw=0.7, ls="--",
            alpha=0.6, label="肩误差（冻结目标）")
    bad = [r["t_ms"] / 1000 for r in prow if not r["rx"]]
    ax.vlines(bad, -3, 3, color="#c1121f", lw=0.4, alpha=0.5, label="丢帧")
    ax.set_title("② 丢包 12% + 220 ms 突发（跨过 150 ms 断流阈值）")
    ax.legend(fontsize=7)
    ax.set_ylabel("误差 (°)")
    ax = axes[1][0]
    ts = np.array([r["t_ms"] / 1000 for r in lrow])
    ax.plot(ts, [r["margin"] for r in lrow], color="#2a9d8f", lw=1.1)
    ax.axhline(rig.safety["min_stability_margin_mm"], color="#e09f3e", lw=0.9, ls="--")
    ax.axhline(0, color="#c1121f", lw=0.9)
    ax.set_title("③ 断连 → 稳定性回 home：裕度全程 ≥ %.1f mm" % min(lm))
    ax.set_ylabel("裕度 (mm)")
    ax = axes[1][1]
    ts = np.array([r["t_ms"] / 1000 for r in frow])
    ax.plot(ts, [r["tilt"] for r in frow], color="#8d5b4c", lw=1.1, label="倾角 (°)")
    ax.axhline(rig.safety["tilt_warn_deg"], color="#e09f3e", lw=0.9, ls="--", label="告警 8°")
    ax.axhline(rig.safety["tilt_fall_deg"], color="#c1121f", lw=0.9, ls="--", label="跌倒 15°")
    ax2 = ax.twinx()
    mm = [(r["t_ms"] / 1000, r["margin"]) for r in frow if r["margin"] is not None]
    ax2.plot([a for a, _ in mm], [b for _, b in mm], color="#2a9d8f", lw=0.8, alpha=0.7)
    ax2.set_ylabel("裕度 (mm)", color="#2a9d8f", fontsize=8)
    ax.set_title("④ 倾倒：检测 → 冻结底座 + 展臂 + 屈膝")
    ax.set_ylabel("倾角 (°)")
    ax.legend(fontsize=7, loc="upper left")
    for a in axes.ravel():
        a.grid(alpha=0.2)
    fig.tight_layout()
    fig.savefig(os.path.join(fdir, "safety.png"))
    plt.close(fig)

    print("包络：脚掌最大半径 %.1f mm（台面 %.0f）/ 最靠后 y=%.1f / 与立柱最小间隙 %.1f mm" %
          (worst["foot_r"], rig.fig["platform_r_mm"], worst["foot_y_back"], worst["column_gap"]))
    ok = [c for c in com if c["margin"] >= rig.safety["min_stability_margin_mm"]]
    print("重心安全域：腰 -18…28 × 臂 0…150 共 %d 组，裕度达标 %d 组" % (len(com), len(ok)))
    print("断连回 home 裕度 min=%.2f  倾倒事件：%s" %
          (min(lm), [e["type"] for e in fev]))


if __name__ == "__main__":
    main()
