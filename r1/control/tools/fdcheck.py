#!/usr/bin/env python3
"""fdcheck —— FigureDrive 姿态 / 动作片段静态校验器（仅标准库）。

用途：在把 pose 或 clip 下发给装置之前，用同一套运动学模型做三件事：
  1) 限位检查：硬限位报错、软限位报警；
  2) 碰撞检查：用正运动学算双手/手-头/手-桌面距离；
  3) 速度/加速度检查：以实机采样率重采样，比较 vmax / amax，给出运行期需要的时间拉伸系数。

用法：
  python3 fdcheck.py pose  <rig.json> <poses.json>
  python3 fdcheck.py clip  <rig.json> <clips.json>
退出码：0 = 全部通过（或仅 WARN），1 = 存在 ERROR。
"""
import json
import math
import sys

# ---------------------------------------------------------------- 3x3 旋转
def rx(a):
    a = math.radians(a)
    c, s = math.cos(a), math.sin(a)
    return [[1, 0, 0], [0, c, -s], [0, s, c]]


def ry(a):
    a = math.radians(a)
    c, s = math.cos(a), math.sin(a)
    return [[c, 0, s], [0, 1, 0], [-s, 0, c]]


def rz(a):
    a = math.radians(a)
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]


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


I3 = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]


# ------------------------------------------------------------------- 模型
class Rig:
    def __init__(self, d):
        self.d = d
        self.fig = d["figure"]
        self.joints = {j["name"]: j for j in d["joints"]}
        self.order = [j["name"] for j in d["joints"]]
        self.safety = d["safety"]

    def home(self):
        return {n: j["home"] for n, j in self.joints.items()}

    def merged(self, partial):
        p = self.home()
        p.update(partial)
        return p

    # 躯干 + 双臂正运动学（位置级；wrist 为绕 x 自转，不影响手尖位置，故省略）
    def fk(self, p):
        f = self.fig
        # 约定：spine_pitch > 0 = 前倾（躯干指向 +z，故取负号）；spine_roll > 0 = 向 +x 侧倾
        R = mm(mm(rz(p["spine_yaw"]), rx(-p["spine_pitch"])), ry(p["spine_roll"]))
        neck = mv(R, [0, 0, f["torso_h_mm"]])
        head_c = add(neck, mv(R, [0, 0, f["neck_h_mm"]]))

        out = {"head_center": head_c, "neck_base": neck}
        for side, sgn, pj, rj, yj, ej in (
            ("L", -1.0, "sh_L_pitch", "sh_L_roll", "sh_L_yaw", "elbow_L"),
            ("R", +1.0, "sh_R_pitch", "sh_R_roll", "sh_R_yaw", "elbow_R"),
        ):
            S = add(neck, mv(R, [sgn * f["shoulder_offset_mm"], 0, -f["shoulder_drop_mm"]]))
            Ra = mm(mm(rz(p[yj]), rx(p[pj])), ry(p[rj]))
            E = add(S, mv(Ra, [0, 0, -f["upper_arm_mm"]]))
            Rf = mm(Ra, rx(p[ej]))
            H = add(E, mv(Rf, [0, 0, -f["fore_arm_mm"]]))
            out["shoulder_" + side] = S
            out["elbow_" + side] = E
            out["hand_" + side] = H
        return out


def r3(v):
    return "(%.1f, %.1f, %.1f)" % (v[0], v[1], v[2])


def pt_seg_dist(p, a, b):
    ab = sub(b, a)
    ap = sub(p, a)
    L2 = sum(x * x for x in ab) or 1e-9
    t = max(0.0, min(1.0, sum(ap[i] * ab[i] for i in range(3)) / L2))
    c = add(a, [t * x for x in ab])
    return norm(sub(p, c)), t


def seg_cross_xy(p1, p2, p3, p4):
    """XY 平面线段相交；返回 (t, u, dz) 或 None。t/u 为各自参数位置，dz 为交点处高度差。"""
    d1 = (p2[0] - p1[0], p2[1] - p1[1])
    d2 = (p4[0] - p3[0], p4[1] - p3[1])
    den = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(den) < 1e-9:
        return None
    dx, dy = p3[0] - p1[0], p3[1] - p1[1]
    t = (dx * d2[1] - dy * d2[0]) / den
    u = (dx * d1[1] - dy * d1[0]) / den
    if not (0.08 < t < 0.92 and 0.08 < u < 0.92):
        return None
    z1 = p1[2] + t * (p2[2] - p1[2])
    z2 = p3[2] + u * (p4[2] - p3[2])
    return t, u, z1 - z2


# ------------------------------------------------------------- pose 校验
def check_pose(rig, pose):
    errs, warns = [], []
    name = pose.get("id", "?")
    given = pose.get("joints") or {}
    for k in given:
        if k not in rig.joints:
            errs.append("未知关节 '%s'（rig %s 无此 DoF）" % (k, rig.d["id"]))
    for jn, j in rig.joints.items():
        v = given.get(jn, j["home"])
        lo, hi = j["min"], j["max"]
        m = rig.safety["soft_margin_deg"]
        if v < lo or v > hi:
            errs.append("%-12s %7.1f° 超硬限位 [%g, %g]" % (jn, v, lo, hi))
        elif lo < v < lo + m or hi - m < v < hi:
            warns.append("%-12s %7.1f° 在软限位带内（硬限位 %g..%g，已留裕度 %.0f°）" % (jn, v, lo, hi, m))

    p = rig.merged(given)
    k = rig.fk(p)
    Hl, Hr = k["hand_L"], k["hand_R"]
    Hc = k["head_center"]
    gap = norm(sub(Hl, Hr))
    if gap < rig.safety["min_hand_gap_mm"]:
        errs.append("双手间距 %.1fmm < 阈值 %gmm  → 手-手碰撞" % (gap, rig.safety["min_hand_gap_mm"]))
    for tag, h in (("L", Hl), ("R", Hr)):
        dh = norm(sub(h, Hc))
        need = rig.fig["head_r_mm"] + rig.safety["min_hand_head_mm"]
        if dh < need:
            errs.append("手%s 到头部中心 %.1fmm < 阈值 %.0fmm → 手-头碰撞" % (tag, dh, need))
        if h[2] < rig.safety["min_hand_z_mm"]:
            errs.append("手%s z=%.1fmm 低于阈值 %gmm → 可能压到台面" % (tag, h[2], rig.safety["min_hand_z_mm"]))

    # 前臂相交（保守 2D 判定 + 交点高度差过滤）
    cr = seg_cross_xy(k["shoulder_L"], Hl, k["shoulder_R"], Hr)
    if cr and abs(cr[2]) < 18:
        errs.append("左右前臂在 (t=%.2f,u=%.2f) 处相交，高度差 %.1fmm → 手臂互穿"
                    % (cr[0], cr[1], cr[2]))
    # 肘/手到躯干中轴的间隙
    torso_r = rig.fig.get("torso_r_mm", 15)
    for tag, pt in (("肘L", k["elbow_L"]), ("肘R", k["elbow_R"]), ("手L", Hl), ("手R", Hr)):
        d, t = pt_seg_dist(pt, [0, 0, 0], k["neck_base"])
        lim = torso_r + rig.safety.get("min_torso_clear_mm", 9)
        if t > 0.02 and d < lim:
            errs.append("%s 距躯干中轴 %.1fmm < %.0fmm（torso_r+间隙）→ 穿身" % (tag, d, lim))
            break
    return name, errs, warns, {"hand_L": Hl, "hand_R": Hr, "head": Hc, "gap": gap}


# ------------------------------------------------- 曲线（与运行期同一实现）
def cubic_bezier(x1, y1, x2, y2):
    def bx(t):
        return 3 * (1 - t) ** 2 * t * x1 + 3 * (1 - t) * t ** 2 * x2 + t ** 3

    def by(t):
        return 3 * (1 - t) ** 2 * t * y1 + 3 * (1 - t) * t ** 2 * y2 + t ** 3

    def f(u):
        if u <= 0 or u >= 1:
            return u
        lo, hi = 0.0, 1.0
        for _ in range(24):
            mid = (lo + hi) / 2
            if bx(mid) < u:
                lo = mid
            else:
                hi = mid
        return by((lo + hi) / 2)
    return f


EASE = {
    "linear": lambda u: u,
    "smooth": lambda u: u * u * (3 - 2 * u),          # smoothstep
    "in": lambda u: u * u,
    "out": lambda u: 1 - (1 - u) ** 2,
    "inout": cubic_bezier(0.42, 0, 0.58, 1),
    "step": lambda u: 0.0,
    "spline": None,                                    # Catmull-Rom / 三次 Hermite
    "cubic": cubic_bezier(0.33, 0, 0.67, 1),
}
VALID_EASE = set(EASE) | {"bezier"}


def sample_track(keys, t, total_ms):
    ks = sorted(keys, key=lambda k: k["t"])
    if t <= ks[0]["t"]:
        return ks[0]["v"]
    if t >= ks[-1]["t"]:
        return ks[-1]["v"]
    i = 0
    while i < len(ks) - 2 and ks[i + 1]["t"] <= t:
        i += 1
    k0, k1 = ks[i], ks[i + 1]
    span = max(1e-9, k1["t"] - k0["t"])
    u = (t - k0["t"]) / span
    e = k0.get("ease", "smooth")
    if isinstance(e, dict):
        f = cubic_bezier(e.get("x1", 0.42), e.get("y1", 0), e.get("x2", 0.58), e.get("y2", 1))
    elif e == "spline":
        pm = ks[i - 1]["v"] if i > 0 else k0["v"]
        pp = ks[i + 2]["v"] if i + 2 < len(ks) else k1["v"]
        # 有限差分切线（Catmull-Rom 风格），按时间加权
        m0 = (k1["v"] - pm) / max(1e-9, k1["t"] - (ks[i - 1]["t"] if i > 0 else k0["t"]))
        m1 = (pp - k0["v"]) / max(1e-9, (ks[i + 2]["t"] if i + 2 < len(ks) else k1["t"]) - k0["t"])
        h00 = 2 * u ** 3 - 3 * u ** 2 + 1
        h10 = u ** 3 - 2 * u ** 2 + u
        h01 = -2 * u ** 3 + 3 * u ** 2
        h11 = u ** 3 - u ** 2
        return h00 * k0["v"] + h10 * span * m0 + h01 * k1["v"] + h11 * span * m1
    else:
        f = EASE.get(e, EASE["smooth"])
    return k0["v"] + (k1["v"] - k0["v"]) * f(u)


def check_clip(rig, clip):
    errs, warns = [], []
    name = clip.get("id", "?")
    fps = clip.get("fps", 100)
    dur = clip["duration_ms"]
    dt = 1000.0 / fps
    n = int(dur / dt) + 1
    series = {}
    for jn, keys in clip["tracks"].items():
        if jn not in rig.joints:
            errs.append("轨道 '%s' 不是本 rig 的关节" % jn)
            continue
        for k in keys:
            f = k.get("ease", "smooth")
            if not (isinstance(f, dict) or f in VALID_EASE):
                errs.append("轨道 %s t=%d 的 easing '%s' 非法" % (jn, k["t"], f))
            j = rig.joints[jn]
            if k["v"] < j["min"] or k["v"] > j["max"]:
                errs.append("关键帧 %s t=%d v=%g 超限位 [%g,%g]" % (jn, k["t"], k["v"], j["min"], j["max"]))
        ts = [k["t"] for k in keys]
        if ts != sorted(ts):
            errs.append("轨道 %s 关键帧未按时间排序" % jn)
        series[jn] = [sample_track(keys, i * dt, dur) for i in range(n)]

    worst_v, worst_a, scale_v, scale_a = 0.0, 0.0, 1.0, 1.0
    for jn, s in series.items():
        j = rig.joints[jn]
        mv_, ma_ = 0.0, 0.0
        for i in range(1, len(s)):
            mv_ = max(mv_, abs(s[i] - s[i - 1]) / (dt / 1000.0))
        for i in range(1, len(s) - 1):
            ma_ = max(ma_, abs(s[i + 1] - 2 * s[i] + s[i - 1]) / (dt / 1000.0) ** 2)
        if mv_ > j["vmax"]:
            errs.append("%-12s 峰值 %.0f°/s > vmax %g°/s（需时间拉伸 ×%.2f）" % (jn, mv_, j["vmax"], mv_ / j["vmax"]))
        if ma_ > j["amax"]:
            warns.append("%-12s 峰值 %.0f°/s² > amax %g°/s²（需时间拉伸 ×%.2f）" % (jn, ma_, j["amax"], math.sqrt(ma_ / j["amax"])))
        worst_v = max(worst_v, mv_ / j["vmax"])
        worst_a = max(worst_a, math.sqrt(ma_ / j["amax"]))
    scale = max(worst_v, worst_a, 1.0)
    info = {"fps": fps, "samples": n, "tracks": len(series), "tscale": scale,
            "play_ms": dur * scale}
    return name, errs, warns, info


# ------------------------------------------------------------------- main
def main(argv):
    if len(argv) != 4 or argv[1] not in ("pose", "clip"):
        print(__doc__)
        return 2
    rig = Rig(json.load(open(argv[2], encoding="utf-8")))
    data = json.load(open(argv[3], encoding="utf-8"))
    mode = argv[1]
    print("rig = %s (%d DoF)  mode = %s" % (rig.d["id"], len(rig.order), mode))
    print("-" * 78)
    bad = 0
    if mode == "pose":
        for pose in data["poses"]:
            name, errs, warns, k = check_pose(rig, pose)
            bad += 1 if errs else 0
            flag = "FAIL" if errs else ("WARN" if warns else "  OK")
            print("[%s] %-18s hand_L%s hand_R%s gap=%.1fmm"
                  % (flag, name, r3(k["hand_L"]), r3(k["hand_R"]), k["gap"]))
            for e in errs:
                print("        ERROR " + e)
            for w in warns:
                print("        WARN  " + w)
    else:
        for clip in data["clips"]:
            name, errs, warns, info = check_clip(rig, clip)
            bad += 1 if errs else 0
            flag = "FAIL" if errs else ("WARN" if warns else "  OK")
            print("[%s] %-22s %d 帧@%dHz %d 轨  需时间缩放 ×%.2f → 实际时长 %.0fms"
                  % (flag, name, info["samples"], info["fps"], info["tracks"],
                     info["tscale"], info["play_ms"]))
            for e in errs:
                print("        ERROR " + e)
            for w in warns:
                print("        WARN  " + w)
    print("-" * 78)
    print("结果：%d 项未通过 / %d 项被检查" % (bad, len(data.get("poses", data.get("clips", [])))))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
