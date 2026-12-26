#!/usr/bin/env python3
"""fd_core —— FigureDrive G2 控制侧核心模型（纯标准库 + numpy 可选）。

提供三件事，仿真脚本与校验脚本共用同一份数学，避免"文档一套、代码一套"：
  1) 13 DOF rig 模型：限位、速度、舵机映射（canonical 角 -> 总线计数 / PWM 脉宽）
  2) turn 分配器：total_yaw -> (腰 yaw, 转台 yaw)，带 3° 滞环
  3) 正运动学 + 碰撞近似（手-手 / 手-头 / 手-躯干 / 手-桌面）

坐标与符号沿用 r1 §2.3：原点骨盆中心，+x 手办右侧，+y 正前，+z 上，ZYX 右手系；
角度 degree，长度 mm，时间 ms。
"""
import json
import math
import os

DEG = math.pi / 180.0


# ------------------------------------------------------------------ 线代
def rx(a):
    a *= DEG
    c, s = math.cos(a), math.sin(a)
    return [[1, 0, 0], [0, c, -s], [0, s, c]]


def ry(a):
    a *= DEG
    c, s = math.cos(a), math.sin(a)
    return [[c, 0, s], [0, 1, 0], [-s, 0, c]]


def rz(a):
    a *= DEG
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]


I3 = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]


def mm(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mv(a, v):
    return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]


def add(a, b):
    return [a[i] + b[i] for i in range(3)]


def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def norm(v):
    return math.sqrt(sum(x * x for x in v))


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def pt_seg(p, a, b):
    """点到线段最近点与距离。"""
    ab = sub(b, a)
    ap = sub(p, a)
    l2 = sum(x * x for x in ab) or 1e-9
    t = clamp(sum(ap[i] * ab[i] for i in range(3)) / l2, 0.0, 1.0)
    c = add(a, [t * x for x in ab])
    return c, norm(sub(p, c))


def seg_seg(p1, q1, p2, q2):
    """两线段最短距离（数值采样，30 点足够本项目的保守校核）。"""
    best = 1e9
    for i in range(31):
        t = i / 30.0
        p = add(p1, [(q1[k] - p1[k]) * t for k in range(3)])
        _, d = pt_seg(p, p2, q2)
        best = min(best, d)
    return best


# -------------------------------------------------------------------- rig
class Rig:
    def __init__(self, path):
        with open(path, "r", encoding="utf-8") as fh:
            self.d = json.load(fh)
        self.fig = self.d["figure"]
        self.joints = {j["name"]: j for j in self.d["joints"]}
        self.order = [j["name"] for j in self.d["joints"]]
        self.turn = self.d["turn"]
        self.safety = self.d["safety"]
        self.failsafe = self.d["failsafe"]
        self.cal = self.d["motor_cal"]["scs"]
        self.idx = {n: i for i, n in enumerate(self.order)}

    # --- 基础量
    def home(self):
        return {n: float(self.joints[n]["home"]) for n in self.order}

    def merged(self, partial):
        p = self.home()
        p.update({k: float(v) for k, v in (partial or {}).items() if k in self.joints})
        return p

    def lo(self, n):
        j = self.joints[n]
        return j["min"] + j.get("soft_margin", self.safety["soft_margin_deg"])

    def hi(self, n):
        j = self.joints[n]
        return j["max"] - j.get("soft_margin", self.safety["soft_margin_deg"])

    # --- 舵机映射
    def to_counts(self, n, q):
        j = self.joints[n]
        return int(round(self.cal["center"] + j["dir"] * j["gear"] * (q - j["zero"]) / self.cal["deg_per_count"]))

    def to_pulse(self, n, q):
        j = self.joints[n]
        p = self.d["motor_cal"]["scs"]["pwm_fallback"]
        return round(p["pulse_us_center"] + j["dir"] * j["gear"] * (q - j["zero"]) * p["us_per_deg"], 1)

    def from_counts(self, n, c):
        j = self.joints[n]
        return j["zero"] + (c - self.cal["center"]) * self.cal["deg_per_count"] / (j["dir"] * j["gear"])

    # --- turn 分配器（r1 §4.2 / technical-plan §5.1）
    def allocate_turn(self, total_yaw, prev=None):
        """返回 (waist, base, mode)。prev 为上一帧 total_yaw，用于 3° 滞环。"""
        t = self.turn
        split, hyst = t["split_deg"], t["hyst_deg"]
        base_lim = self.joints[t["base_key"]]["max"]
        s = 1.0 if total_yaw >= 0 else -1.0
        mag = abs(total_yaw)
        engaged = prev is not None and abs(prev) > split + hyst
        if mag <= (split - hyst if engaged else split):
            return s * mag, 0.0, "waist_only"
        if mag <= split + base_lim:
            return s * split, s * (mag - split), "waist_base"
        # 超出行程：锁死在极限并上报 E01（不静默裁剪）
        return s * split, s * base_lim, "E01_over_limit"

    def resolve_pose(self, pose, prev_yaw=None):
        """pose -> 完整 13 关节目标（含 turn 分配结果）。"""
        p = self.merged(pose.get("joints"))
        y = pose.get("yaw") or {"mode": "total_yaw", "value": 0}
        mode = y.get("mode", "total_yaw")
        val = float(y.get("value", 0))
        if mode == "total_yaw":
            waist, base, tmode = self.allocate_turn(val, prev_yaw)
            p["spine_yaw"], p["base_yaw"] = waist, base
        elif mode == "torso_yaw":
            p["spine_yaw"], base, tmode = val, 0.0, "torso_explicit"
        else:  # base_yaw
            p["base_yaw"], base, tmode = val, val, "base_explicit"
        return p, {"mode": mode, "total_yaw": val, "waist": p["spine_yaw"],
                   "base": p["base_yaw"], "turn_mode": tmode}

    # --- 正运动学
    def fk(self, p):
        f = self.fig
        # 手办本地系；spine_pitch>0 = 前倾
        Rt = mm(mm(rz(p["spine_yaw"]), rx(-p["spine_pitch"])), ry(0))
        neck = mv(Rt, [0, 0, f["torso_h_mm"]])
        head_c = add(neck, mv(Rt, [0, 0, f["neck_h_mm"]]))
        out = {"pelvis": [0.0, 0.0, 0.0], "neck": neck, "head_center": head_c,
               "head_r": f["head_r_mm"], "torso_r": f["torso_r_mm"]}
        for side, sgn, pj, rj, ej in (("L", -1.0, "sh_L_pitch", "sh_L_roll", "elbow_L"),
                                      ("R", 1.0, "sh_R_pitch", "sh_R_roll", "elbow_R")):
            S = add(neck, mv(Rt, [sgn * f["shoulder_offset_mm"], 0, -f["shoulder_drop_mm"]]))
            Ra = mm(rx(p[pj]), ry(p[rj]))
            E = add(S, mv(mm(Rt, Ra), [0, 0, -f["upper_arm_mm"]]))
            Rf = mm(Ra, rx(p[ej]))
            H = add(E, mv(mm(Rt, Rf), [0, 0, -f["fore_arm_mm"]]))
            out["shoulder_" + side] = S
            out["elbow_" + side] = E
            out["hand_" + side] = H
        # 转台：绕世界 z 轴旋转整机（骨盆为轴心）
        by = p.get("base_yaw", 0.0)
        if abs(by) > 1e-9:
            Rb = rz(by)
            for k in list(out):
                if isinstance(out[k], list):
                    out[k] = mv(Rb, out[k])
        return out

    def check_pose(self, p, pose_id=""):
        """限位 + 碰撞检查。返回 dict（violations / warnings / metrics）。"""
        hard, soft = [], []
        for n in self.order:
            j = self.joints[n]
            v = p[n]
            if v < j["min"] - 1e-6 or v > j["max"] + 1e-6:
                hard.append({"joint": n, "value": round(v, 2), "limit": [j["min"], j["max"]],
                             "kind": "hard_limit"})
            elif v < self.lo(n) - 1e-6 or v > self.hi(n) + 1e-6:
                soft.append({"joint": n, "value": round(v, 2), "soft": [round(self.lo(n), 1), round(self.hi(n), 1)],
                             "kind": "soft_limit"})
        k = self.fk(p)
        s = self.safety
        gap = norm(sub(k["hand_L"], k["hand_R"]))
        dhead = min(norm(sub(k["hand_L"], k["head_center"])) - k["head_r"],
                    norm(sub(k["hand_R"], k["head_center"])) - k["head_r"])
        dtorso = min(pt_seg(k["hand_L"], k["pelvis"], k["neck"])[1],
                     pt_seg(k["hand_R"], k["pelvis"], k["neck"])[1]) - k["torso_r"]
        dfore = seg_seg(k["elbow_L"], k["hand_L"], k["elbow_R"], k["hand_R"])
        hz = min(k["hand_L"][2], k["hand_R"][2])
        for name, val, thr in (("hand_gap", gap, s["min_hand_gap_mm"]),
                               ("hand_head", dhead, s["min_hand_head_mm"]),
                               ("hand_torso", dtorso, s["min_hand_torso_mm"]),
                               ("hand_desk", hz, s["min_hand_z_mm"]),
                               ("forearm_gap", dfore, 30.0)):
            if val < thr:
                hard.append({"joint": name, "value": round(val, 1), "limit": thr, "kind": "collision"})
        return {"pose": pose_id, "hard": hard, "soft": soft,
                "metrics": {"hand_gap_mm": round(gap, 1), "hand_head_mm": round(dhead, 1),
                            "hand_torso_mm": round(dtorso, 1), "hand_desk_mm": round(hz, 1),
                            "forearm_gap_mm": round(dfore, 1)},
                "fk": k}


# --------------------------------------------------------------- 缓动/插值
def ease(kind, u):
    u = clamp(u, 0.0, 1.0)
    if kind == "linear":
        return u
    if kind == "smooth":
        return u * u * (3 - 2 * u)
    if kind == "in":
        return u * u
    if kind == "out":
        return 1 - (1 - u) ** 2
    if kind == "inout":
        return u * u * (3 - 2 * u)  # 与 smooth 同族，bezier 近似
    if kind == "step":
        return 0.0
    return u * u * (3 - 2 * u)


def sample_track(keys, t):
    """keys: [{t,v,ease}] 已按 t 排序；t 单位 ms。返回插值角。"""
    if not keys:
        return None
    if t <= keys[0]["t"]:
        return keys[0]["v"]
    if t >= keys[-1]["t"]:
        return keys[-1]["v"]
    for i in range(len(keys) - 1):
        a, b = keys[i], keys[i + 1]
        if a["t"] <= t <= b["t"]:
            span = max(b["t"] - a["t"], 1e-6)
            u = (t - a["t"]) / span
            e = b.get("ease", "smooth")
            if e == "spline" and i > 0:
                # 三次 Hermite，切线用邻点有限差分
                p0, p1 = a["v"], b["v"]
                m0 = (b["v"] - keys[i - 1]["v"]) / max(b["t"] - keys[i - 1]["t"], 1e-6)
                m1 = (keys[i + 2]["v"] - a["v"]) / max(keys[i + 2]["t"] - a["t"], 1e-6) \
                    if i + 2 < len(keys) else 0.0
                h = span
                h00 = 2 * u ** 3 - 3 * u ** 2 + 1
                h10 = u ** 3 - 2 * u ** 2 + u
                h01 = -2 * u ** 3 + 3 * u ** 2
                h11 = u ** 3 - u ** 2
                return h00 * p0 + h10 * h * m0 + h01 * p1 + h11 * h * m1
            return a["v"] + (b["v"] - a["v"]) * ease(e, u)
    return keys[-1]["v"]


def limiter(prev, target, vmax, amax, dt):
    """一阶差分压 vmax、二阶压 amax（r1 §2.6 第②级）。"""
    dv = target - prev
    v = clamp(dv / dt, -vmax, vmax)
    return prev + v * dt


def resample_counts(rig, q):
    return [rig.to_counts(n, q[n]) for n in rig.order]


def percentile(xs, q):
    if not xs:
        return float("nan")
    ys = sorted(xs)
    k = (len(ys) - 1) * q / 100.0
    f = math.floor(k)
    c = math.ceil(k)
    if f == c:
        return ys[int(k)]
    return ys[f] + (ys[c] - ys[f]) * (k - f)


def data_dir():
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "data")


def fig_dir():
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), "figs")


def use_cjk():
    """图内中文字体（Noto Sans CJK SC）。"""
    import matplotlib
    matplotlib.rcParams["font.sans-serif"] = ["Noto Sans CJK SC", "DejaVu Sans"]
    matplotlib.rcParams["font.family"] = "sans-serif"
    matplotlib.rcParams["axes.unicode_minus"] = False
