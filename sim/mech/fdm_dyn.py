#!/usr/bin/env python3
"""fdm_dyn —— 质量模型 / 质心 / 支撑 / 关节力矩（雅可比转置）/ 结构载荷。"""
import math
import numpy as np

import fdm_params as P
import fdm_model as M
from fdm_geom import convex_hull2, poly_area, point_poly_margin, apply

GRAV = np.array([0.0, 0.0, -P.G])          # mm/s^2
G_ACC = 9.81

# 关节 -> (父框架, 局部轴, 子框架)
JOINT_FRAME = {
    1: ("torso", "z", "head_y"), 2: ("head_y", "x", "head"),
    3: ("pelvis", "z", "wyaw"), 4: ("wyaw", "x", "torso"),
    5: ("sh_yaw_L", "x", "sh_L"), 6: ("sh_pitch_L", "y", "sh_L"),
    7: ("torso", "z", "sh_yaw_L"),
    8: ("sh_L", "x", "el_L"), 9: ("el_L", "x", "wr_L"),
    10: ("sh_yaw_R", "x", "sh_R"), 11: ("sh_pitch_R", "y", "sh_R"),
    12: ("torso", "z", "sh_yaw_R"),
    13: ("sh_R", "x", "el_R"), 14: ("el_R", "x", "wr_R"),
    15: ("hip_L", "x", "hipp_L"), 16: ("hipp_L", "y", "hipa_L"), 17: ("pelvis", "z", "hip_L"),
    18: ("hipa_L", "x", "knee_L"), 19: ("knee_L", "x", "ank_L"),
    20: ("hip_R", "x", "hipp_R"), 21: ("hipp_R", "y", "hipa_R"), 22: ("pelvis", "z", "hip_R"),
    23: ("hipa_R", "x", "knee_R"), 24: ("knee_R", "x", "ank_R"),
    25: ("platform", "z", None),
}
AXV = {"x": np.array([1.0, 0, 0]), "y": np.array([0, 1.0, 0]), "z": np.array([0, 0, 1.0])}


def _frames_extra(frames, q):
    """补出 FK 需要的中间帧（head_y / sh_yaw / sh_pitch）。"""
    out = dict(frames)
    g = lambda s: float(q.get(s, 0.0))
    Rw = frames["torso"][:3, :3]
    neck = frames["neck"][:3, 3]
    out["head_y"] = M.T(Rw @ M._rb("z", g(1)), neck)
    for s, sgn in (("L", -1), ("R", 1)):
        S = frames["sh_" + s][:3, 3]
        R = Rw @ M._rb("z", g(7 if s == "L" else 12))
        out["sh_yaw_" + s] = M.T(R, S)
        out["sh_pitch_" + s] = M.T(R @ M._rb("x", g(5 if s == "L" else 10)), S)
    return out


def mass_items(q, mask, fig=None):
    """返回 [(id, p, m_g, path)]：手办分段 + 舵机 + 结构件 + 适配件。"""
    f = fig or M.F
    frames, pts = M.fk(q, fig=f, platform_z=0.0)
    fr = _frames_extra(frames, q)
    items = []
    mf = P.FIG_MASS_FRAC

    def put(i, p, mg, path):
        items.append((i, np.asarray(p, float), float(mg), list(path)))

    # --- 手办本体（Dempster，M=320 g 最重工况）
    MFIG = 320.0
    put("fig.head", pts["head_c"], MFIG * mf["head"], [3, 4, 1, 2])
    put("fig.torso", 0.5 * (pts["pelvis"] + pts["neck"]), MFIG * mf["torso"], [3, 4])
    put("fig.pelvis", pts["pelvis"], MFIG * mf["pelvis"], [])
    for s in ("L", "R"):
        base = [3, 4, 5 if s == "L" else 10, 6 if s == "L" else 11, 7 if s == "L" else 12]
        put("fig.uarm" + s, 0.5 * (pts["S_" + s] + pts["E_" + s]), MFIG * mf["upper_arm"], base)
        put("fig.farm" + s, 0.5 * (pts["E_" + s] + pts["W_" + s]), MFIG * mf["fore_arm"], base + [8 if s == "L" else 13])
        put("fig.hand" + s, pts["H_" + s], MFIG * mf["hand"],
            base + [8 if s == "L" else 13, 9 if s == "L" else 14])
        lz = [17 if s == "L" else 22, 15 if s == "L" else 20, 16 if s == "L" else 21]
        put("fig.thigh" + s, 0.5 * (pts["hip_" + s] + pts["K_" + s]), MFIG * mf["thigh"], lz)
        put("fig.shank" + s, 0.5 * (pts["K_" + s] + pts["A_" + s]), MFIG * mf["shank"], lz + [18 if s == "L" else 23])
        put("fig.foot" + s, 0.5 * (pts["heel_" + s] + pts["toe_" + s]), MFIG * mf["foot"],
            lz + [18 if s == "L" else 23, 19 if s == "L" else 24])

    # --- 舵机（件中心）+ 适配件（关节处）
    Rb = M._rb("z", float(q.get(25, 0.0)))
    for p in M.build_parts(mask, f):
        if p["frame"] == "world":
            put(p["id"], p["c"], p["mass"], [])
            continue
        if p["frame"] == "platform":
            put(p["id"], Rb @ np.asarray(p["c"], float), p["mass"], [25])
            continue
        if p["frame"] not in frames:
            continue
        c = apply(frames[p["frame"]], p["c"])
        put(p["id"], c, p["mass"], p["path"])
    on = set(P.MASKS[25] if mask is None else P.MASKS[mask])
    for s in P.SLOTS:
        if s[0] not in on or s[0] == 25:
            continue
        parent = JOINT_FRAME[s[0]][0]
        if parent in ("sh_yaw_L", "sh_pitch_L"):
            parent = "sh_yaw_L" if parent == "sh_yaw_L" else "sh_pitch_L"
        if parent in ("head_y",):
            parent = "head_y"
        if parent not in fr:
            continue
        put("fdj.%d" % s[0], fr[parent][:3, 3], s[13], _path_of(s[0]))
    items += lump_items(fr, float(q.get(25, 0.0)))
    return items


def _path_of(slot):
    up = {1: [3, 4], 2: [3, 4, 1], 3: [], 4: [3],
          5: [3, 4, 7], 6: [3, 4, 7, 5], 7: [3, 4], 8: [3, 4, 7, 5, 6], 9: [3, 4, 7, 5, 6, 8],
          10: [3, 4, 12], 11: [3, 4, 12, 10], 12: [3, 4], 13: [3, 4, 12, 10, 11],
          14: [3, 4, 12, 10, 11, 13],
          15: [], 16: [17, 15], 17: [], 18: [17, 15, 16], 19: [17, 15, 16, 18],
          20: [], 21: [22, 20], 22: [], 23: [22, 20, 21], 24: [22, 20, 21, 23], 25: []}
    return up.get(slot, [])


def com(items):
    ms = sum(i[2] for i in items)
    c = np.zeros(3)
    for _, p, m, _ in items:
        c += p * m
    return c / ms, ms


def inertia_z(items, axis_xy=(0.0, 0.0)):
    I = 0.0
    for _, p, m, _ in items:
        dx, dy = p[0] - axis_xy[0], p[1] - axis_xy[1]
        I += (m / 1000.0) * (dx * dx + dy * dy) * 1e-6   # kg·m^2
    return I


def static_unbalance(items):
    """绕 z 轴的倾覆矩（重力对竖直轴不产生 yaw 扭矩，只产生倾覆）：Σ m·g·r_horiz。"""
    c, ms = com(items)
    r = math.hypot(c[0], c[1])
    return r, (ms / 1000.0) * G_ACC * r * 1e-3    # N·m


def support_and_margin(pts, com_xy):
    poly = []
    for s in ("L", "R"):
        for p in pts["sole_" + s]:
            poly.append((p[0], p[1]))
    hull = convex_hull2(poly)
    return hull, point_poly_margin(com_xy, hull), poly_area(hull)


def joint_torque(items, frames_q, slot, qd=None, qa=None):
    """单帧力矩（重力 + 惯性）。返回 N·m（未含摩擦）。"""
    fr = _frames_extra(*frames_q)
    parent, ax, child = JOINT_FRAME[slot]
    if slot == 25:
        o = np.zeros(3)
        a = np.array([0, 0, 1.0])
    else:
        o = fr[child][:3, 3]
        a = fr[parent][:3, :3] @ AXV[ax]
    tau = 0.0
    for _, p, m, path in items:
        if slot not in path:
            continue
        F = (m / 1000.0) * (GRAV - (qa if qa is not None else np.zeros(3)))
        tau += np.dot(np.cross(p - o, F), a)
    return tau / 1.0e6     # kg·mm^2/s^2 -> N·m


LUMP = [  # (id, frame, pos, mass_g, path)
    ("S3", "platform", [0, 0, -150], 260, [25]), ("S4", "platform", [0, 26, -152], 145, [25]),
    ("S5", "platform", [0, -30, -152], 85, [25]), ("S6", "platform", [0, 0, -145], 18, [25]),
    ("R7", "pelvis", [0, -58, 0], 34, []), ("R8", "pelvis", [0, -50, -10], 12, []),
    ("R9", "pelvis", [0, -44, 6], 8, []), ("R12", "wyaw", [0, -20, 10], 24, [3]),
    ("R13", "torso", [0, -12, 52], 42, [3, 4]), ("R15", "hipa_L", [0, 0, -22], 34, [17, 15, 16]),
    ("R15b", "hipa_R", [0, 0, -22], 34, [22, 20, 21]),
    ("R17a", "torso", [0, 0, 50], 18, [3, 4]), ("R17b", "pelvis", [0, 0, -10], 18, []),
    ("R18a", "pelvis", [0, -40, -30], 44, []), ("R18b", "torso", [0, -10, 30], 44, [3, 4]),
    ("R18c", "hipa_L", [0, 14, -20], 22, [17, 15, 16]),
    ("R18d", "hipa_R", [0, 14, -20], 22, [22, 20, 21]),
    ("R19a", "pelvis", [0, -46, 20], 52, []), ("R19b", "torso", [0, -14, 40], 51, [3, 4]),
    ("R20", "pelvis", [0, 0, 0], 30, []),
]


def lump_items(frames, base_yaw=0.0):
    out = []
    Rb = M._rb("z", base_yaw)
    for pid, fname, p, mg, path in LUMP:
        if fname == "platform":
            out.append((pid, Rb @ np.array(p, float), mg, list(path)))
            continue
        if fname not in frames:
            continue
        Mx = frames[fname]
        out.append((pid, Mx[:3, :3] @ np.array(p, float) + Mx[:3, 3], mg, list(path)))
    return out


def support_force_report(items, pts):
    """足底接触力分配（把"谁承重"算清楚）：夹持件 vs 双脚。"""
    _, ms = com(items)
    W = (ms / 1000.0) * G_ACC
    return ms, W
