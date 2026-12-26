#!/usr/bin/env python3
"""fdm_check —— 干涉 / 包络 / 姿态库 / 舞蹈抽样。"""
import math
import numpy as np

import fdm_params as P
import fdm_model as M
import fdm_dyn as D
from fdm_geom import OBB, Sphere, obb_obb_dist, pt_obb_dist, sphere_obb_dist, \
    sphere_sphere_dist

# 设计接触件（适配件本体：本来就夹在手办上），不参与"必须 ≥3 mm"判据
CLAMP_IDS = {"HD-C", "NK", "WA-B", "WA-B2", "FTL", "FTR", "HDL", "HDR", "R16L", "R16R", "HCL", "HCR"}
# 螺接/焊接一体的件对：结构上本来就贴合，不算干涉
BOLTED = {("HD-B", "HD-P"), ("SHB", "SHL"), ("SHB", "SHR"), ("SHB", "SA"),
          ("SHB", "BF-L"), ("SHB", "BF-R"), ("SHB", "BF-U"), ("SHB", "BF-D")}


def _bolted(a, b):
    pa = a.pid[:3] if a.pid.startswith("SHB") else a.pid
    pb = b.pid[:3] if b.pid.startswith("SHB") else b.pid
    return (pa, pb) in BOLTED or (pb, pa) in BOLTED


def _aabb(o):
    if isinstance(o, OBB):
        C = o.corners()
        return C.min(0), C.max(0)
    return o.c - o.r, o.c + o.r


def shape_dist(a, b):
    if isinstance(a, OBB) and isinstance(b, OBB):
        return obb_obb_dist(a, b)
    if isinstance(a, Sphere) and isinstance(b, Sphere):
        return sphere_sphere_dist(a, b)
    if isinstance(a, Sphere):
        return sphere_obb_dist(a, b)
    return sphere_obb_dist(b, a)


def scene(q, mask, fig=None, base_yaw=None):
    """base_yaw=None 表示"相对旋转体"求间隙：整机绕 z 刚体转动不改变相对距离，
    故默认把 base_yaw 置 0，避免 platform 帧零件（立柱/转台/电控舱）漏转。"""
    f = fig or M.F
    by = 0.0 if base_yaw is None else float(base_yaw)
    frames, pts = M.fk(q, fig=f, platform_z=0.0, base_yaw=by)
    parts = M.world_parts(M.build_parts(mask, f), frames, base_yaw=by)
    figs = M.figure_shapes(f, pts)
    for o in parts:
        o.grp = "exo"
    for s in figs:
        s.grp = "fig"
    return parts, figs, frames, pts


def clearances(q, mask, fig=None, margin=12.0, include_fig=True, base_yaw=None):
    """返回 [(d, nameA, nameB, grp)]，只保留 d < margin 的对。"""
    parts, figs, frames, pts = scene(q, mask, fig, base_yaw)
    objs = parts + (figs if include_fig else [])
    boxes = [_aabb(o) for o in objs]
    out = []
    n = len(objs)
    for i in range(n):
        a = objs[i]
        ai0, ai1 = boxes[i]
        for j in range(i + 1, n):
            b = objs[j]
            if a.grp == b.grp == "fig":
                continue
            if a.pid == "R4" and b.pid in ("FTL", "FTR", "R16L", "R16R"):
                continue
            if a.pid == "R4" and b.grp == "fig" and ("foot" in b.name or "shank" in b.name):
                continue
            if (a.name in CLAMP_IDS) != (b.name in CLAMP_IDS) or \
                    (a.name in CLAMP_IDS and b.name in CLAMP_IDS):
                pass
            if a.grp == b.grp == "exo":
                if abs(len(a.path) - len(b.path)) <= 2 and _prefix_near(a.path, b.path):
                    continue
                if _bolted(a, b):
                    continue
                if a.pid in CLAMP_IDS or b.pid in CLAMP_IDS:
                    continue
                if a.pid[:2] == b.pid[:2] and a.pid[:2] in ("R1", "R2", "R4"):
                    continue
            bj0, bj1 = boxes[j]
            if a.grp == "fig" and b.pid in CLAMP_IDS:
                continue
            if b.grp == "fig" and a.pid in CLAMP_IDS:
                continue
            gap = max(float(np.max(ai0 - bj1)), float(np.max(bj0 - ai1)))
            if gap > margin:
                continue
            d = shape_dist(a, b)
            if d < margin:
                out.append((d, a.name, b.name, a.grp + "-" + b.grp))
    out.sort(key=lambda x: x[0])
    return out


def _prefix_near(pa, pb):
    n = min(len(pa), len(pb))
    return pa[:n] == pb[:n]


def envelope(q, mask, fig=None):
    parts, figs, frames, pts = scene(q, mask, fig, base_yaw=q.get(25, 0.0))
    rmax, zmax, who = 0.0, -1e9, ""
    for o in parts + figs:
        if getattr(o, "name", "") == "底板":
            rmax = max(rmax, math.hypot(o.h[0] - 30, o.h[1] - 30) + 30)
            zmax = max(zmax, float(o.c[2] + o.h[2]))
            continue
        if isinstance(o, OBB):
            C = o.corners()
        else:
            C = np.array([o.c + np.array(d, float) * o.r for d in
                          ([1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1])])
        r = np.hypot(C[:, 0], C[:, 1]).max()
        z = C[:, 2].max()
        if r > rmax:
            rmax, who = r, getattr(o, "name", "?")
        zmax = max(zmax, z)
    # 包络里还要算上固定侧（底座四角 R30 倒角，配重/急停在内）
    for o in M.static_world_parts(q.get(25, 0.0)):
        if o.name == "底板":
            rmax = max(rmax, math.hypot(o.h[0] - 30, o.h[1] - 30) + 30)
            continue
        C = o.corners()
        rmax = max(rmax, float(np.hypot(C[:, 0], C[:, 1]).max()))
    return float(rmax), float(zmax), who


# ------------------------------------------------------------------ 姿态库
# 8 个基准姿态（沿用 control 的 P01–P08 语义，机械侧复核）
POSES = {
    "P01 静止站立": {},
    "P02 举手打招呼": {"sh_R_pitch": 142, "sh_R_roll": -30, "elbow_R": 45, "sh_R_yaw": 10,
                  "head_yaw": -12, "head_pitch": -8},
    "P03 托腮思考": {"sh_L_pitch": 95, "sh_L_roll": 38, "elbow_L": 118, "wrist_L": 20,
                 "head_pitch": 12, "waist_pitch": 6},
    "P04 鞠躬": {"waist_pitch": 24, "head_pitch": 10, "sh_L_pitch": -18, "sh_R_pitch": -18},
    "P05 回头看": {"waist_yaw": 30, "head_yaw": 40, "base_yaw": 48},
    "P06 转身展示": {"waist_yaw": 30, "base_yaw": 110, "sh_L_pitch": 60, "sh_R_pitch": 40,
                 "elbow_L": 40},
    "P07 屈膝下沉": {"hip_L_pitch": 30, "knee_L": 50, "ankle_L": 25, "hip_R_pitch": 30,
                 "knee_R": 50, "ankle_R": 25, "waist_pitch": 12},
    "P08 前后错步": {"hip_L_pitch": 22, "knee_L": 34, "ankle_L": 16, "hip_R_pitch": -8,
                 "knee_R": 6, "ankle_R": 6},
}
# 3 个越界/风险姿态（用于验证"限位与结构挡块"确实挡住）
RISK_POSES = {
    "X01 单腿后抬": {"hip_L_pitch": -30, "knee_L": 90, "ankle_L": 30, "hip_R_pitch": 10},
    "X02 踮脚": {"ankle_L": -25, "ankle_R": -25, "knee_L": 10, "knee_R": 10},
    "X03 后仰失衡": {"hip_L_pitch": -25, "hip_R_pitch": -25, "waist_pitch": -18,
                 "knee_L": 20, "knee_R": 20},
}


def clamp_mech(q):
    """按结构限位把姿态投影回可达域（顺序：abduct → 肩 pitch 查耦合表 → 肘）。
    说明：25 槽位满配时肩部三轴在同一 20 mm 空间内串接，abduct 越大，
    上臂/肘/腕越靠近肩 pod，故 pitch 上限必须随 abduct 下降（见报告 §5.3 表）。"""
    q = dict(q)
    for a_slot, p_slot, e_slot, sgn in ((6, 5, 8, 1.0), (11, 10, 13, -1.0)):
        a = float(q.get(a_slot, 0.0))
        a = min(max(a, 6.0), 30.0) * sgn
        q[a_slot] = a
        p_hi = P.MECH_LIMITS[p_slot][1]
        for a_max, p_max in P.SHOULDER_COUPLING:
            if abs(a) <= a_max + 1e-9:
                p_hi = min(p_hi, p_max)
                break
        p = float(q.get(p_slot, 0.0))
        q[p_slot] = min(max(p, P.MECH_LIMITS[p_slot][0]), p_hi)
        e = float(q.get(e_slot, 0.0))
        if q[p_slot] < P.ELBOW_LO_PITCH[0]:
            e = min(e, P.ELBOW_LO_PITCH[1])
        q[e_slot] = min(max(e, 0.0), 135.0)
    return q


def _gap(q, target):
    cl = [c for c in clearances(q, 25, margin=target + 0.3) if c[3] != "fig-fig"]
    return (cl[0][0] if cl else 9.0), cl


def safe_q(q, target=3.0, min_scale=0.20):
    """结构安全投影：机械限位 → 局部修复（抬/压肩 pitch）→ 整体幅度缩放。

    局部修复解决"非单调"干涉：垂臂时前臂正对髋舱，把肩 pitch 抬高反而让开；
    整体缩放是兜底（s→0 必回到已被验证 ≥4 mm 的 home）。返回 (q_safe, s, mode)。
    """
    q0 = clamp_mech(q)
    g, _ = _gap(q0, target)
    if g >= target:
        return q0, 1.0, "direct"
    for d in (10.0, 20.0, 30.0, 40.0, -10.0):
        for slot in (5, 10):
            qq = dict(q0)
            qq[slot] = min(max(q0[slot] + d, P.MECH_LIMITS[slot][0]), P.MECH_LIMITS[slot][1])
            g2, _ = _gap(qq, target)
            if g2 >= target:
                return qq, 1.0, "pitch%+d" % d
    for d in (8.0, 14.0):
        for slot, sgn in ((6, 1.0), (11, -1.0)):
            qq = dict(q0)
            a = abs(float(q0.get(slot, 6.0))) + d
            qq[slot] = min(a, 30.0) * sgn
            g2, _ = _gap(qq, target)
            if g2 >= target:
                return qq, 1.0, "abduct%+d" % d
    for k_ in (0.75, 0.55):
        qq = dict(q0)
        qq[3] = float(q0.get(3, 0.0)) * k_
        g2, _ = _gap(qq, target)
        if g2 >= target:
            return qq, 1.0, "waistyaw*%.2f" % k_
    base = clamp_mech(home_q())

    def at(s):
        return {k: base[k] + s * (q0.get(k, base[k]) - base[k]) for k in base}

    for s in (0.96, 0.92, 0.88, 0.84, 0.80, 0.76, 0.72, 0.68, 0.64, 0.60,
              0.55, 0.50, 0.45, 0.40, 0.35, 0.30, 0.25, 0.20):
        qq = at(s)
        g3, _ = _gap(qq, target)
        if g3 >= target:
            return qq, s, "scale"
    return at(min_scale), min_scale, "min"


def home_q():
    return {s[0]: s[5] for s in P.SLOTS}


def merge(d):
    q = home_q()
    for k, v in d.items():
        slot = P.CTRL2SLOT[k] if k in P.CTRL2SLOT else int(k)
        q[slot] = v
    return q
