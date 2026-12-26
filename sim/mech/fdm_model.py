#!/usr/bin/env python3
"""fdm_model —— 25 槽位正运动学 + 外骨骼零部件 + 质量/力矩。

FK 与 control/sim/fd3_core.py::fk 逐点同构（run_all 里有一致性断言），
保证机械侧与已冻结的控制基线说的是同一只人。
"""
import math
import numpy as np

from fdm_geom import OBB, Sphere, rot, T, apply
import fdm_params as P

F = P.figure(200.0)


# ------------------------------------------------------------------ 布局
# 外骨骼布局参数（D-xx 决策见报告 §3）。单位 mm，均为"件在父链局部系"的值。
LAYOUT = {
    # 骨盆盒（抱手办骨盆 + 内置 2 只髋 rotation 舵机 + 背部接滑台夹持臂）
    "pelv_hx": 22.0, "pelv_y0": -45.0, "pelv_y1": 22.0, "pelv_z0": -14.0, "pelv_z1": 18.0,
    "pelv_wall": 2.5,
    # 腰：yaw 偏置带传动（轴被手办脊柱占住）；pitch 侧置
    "wyaw_y": -34.0, "wyaw_z": 6.0, "wyaw_belt": 34.0,
    "wpitch_x": -31.0, "wpitch_z": 12.0,
    # 肩：pitch 外侧直驱 + abduct 前挂 + twist 沿上臂
    "sh_pivot_dx": 7.0,          # 相对手办肩点再外移
    "sh_pitch_x": 20.0,          # pitch 体中心相对转轴的 |x| 偏移
    "sh_abd_y": 16.0,            # abduct 体相对转轴的前移
    "sh_twist_z": -34.0,         # twist 沿上臂下移
    # 肘 / 腕
    "el_x": 20.0, "wr_x": 17.0,
    # 髋：pitch 外侧直驱、abduct 前挂、rotation 偏置带回骨盆盒
    "hip_pitch_x": 33.0, "hip_abd_y": 16.0, "hip_rot_y": -30.0,
    "knee_x": 27.0, "ank_x": 23.0,
    # 立柱 / 滑台
    "col_y": -66.0, "col_top": 140.0,
    # 结构约束（干涉反推）：肩 abduct 机械下限 14°（低于此肘/腕模块与髋模块重叠 11.6 mm）
    "sh_abd_mech_lo": 6.0,
    "plat_r": 118.0, "plat_t": 4.0,
}
L = LAYOUT

# 颜色
C = {
    "fix": "#4a5568", "rot": "#2c3e50", "servo": "#e67e22", "link": "#95a5a6",
    "ada": "#1abc9c", "col": "#7f8c8d", "plat": "#bdc3c7", "elt": "#6b5b7b", "clamp": "#16a085",
}


def _rb(axis, deg):
    return rot(axis, deg)


# ------------------------------------------------------------------ FK
def fk(q, fig=None, base_yaw=None, platform_z=0.0):
    """返回 (frames, pts)。q: {槽位号: 角度}。坐标系：旋转体局部（骨盆中心原点）。"""
    f = fig or F
    g = lambda s: float(q.get(s, 0.0))
    if base_yaw is None:
        base_yaw = g(25)
    out = {}
    out["pelvis"] = np.eye(4)
    out["wyaw"] = T(_rb("z", g(3)), [0, 0, 0])
    Rw = _rb("z", g(3)) @ _rb("x", -g(4))
    out["torso"] = T(Rw, [0, 0, 0])
    out["neck"] = T(Rw, Rw @ np.array([0, 0, f["torso_h_mm"]]))
    Rh = Rw @ _rb("z", g(1)) @ _rb("x", -g(2))
    out["head"] = T(Rh, apply(out["neck"], [0, 0, 0]) + Rh @ np.array([0, 0, f["neck_h_mm"]]))
    pts = {}
    pts["pelvis"] = np.zeros(3)
    pts["neck"] = apply(out["neck"], [0, 0, 0])
    pts["head_c"] = apply(out["head"], [0, 0, 0])
    pts["head_top"] = apply(out["head"], [0, 0, f["head_r_mm"]])
    out["head_y"] = T(Rw @ _rb("z", g(1)), pts["neck"])
    for s, sg in (("L", -1.0), ("R", 1.0)):
        sgn = -1.0 if s == "L" else 1.0
        Rsh = Rw @ _rb("z", g(7 if s == "L" else 12)) @ _rb("x", g(5 if s == "L" else 10)) \
            @ _rb("y", g(6 if s == "L" else 11))
        S = pts["neck"] + Rw @ np.array([sgn * f["shoulder_offset_mm"], 0, -f["shoulder_drop_mm"]])
        out["sh_yaw_" + s] = T(Rw @ _rb("z", g(7 if s == "L" else 12)), S)
        out["sh_pitch_" + s] = T(Rw @ _rb("z", g(7 if s == "L" else 12)) @ _rb("x", g(5 if s == "L" else 10)), S)
        out["sh_" + s] = T(Rsh, S)
        E = S + Rsh @ np.array([0, 0, -f["upper_arm_mm"]])
        Rel = Rsh @ _rb("x", g(8 if s == "L" else 13))
        out["el_" + s] = T(Rel, E)
        W = E + Rel @ np.array([0, 0, -f["fore_arm_mm"]])
        Rwr = Rel @ _rb("x", g(9 if s == "L" else 14))
        out["wr_" + s] = T(Rwr, W)
        pts["S_" + s], pts["E_" + s], pts["W_" + s] = S, E, W
        pts["H_" + s] = W + Rwr @ np.array([0, 0, -f["hand_len_mm"]])
        # 腿
        hip = np.array([sgn * f["hip_offset_x_mm"], 0.0, f["hip_z_mm"]])
        Ryaw = _rb("z", g(17 if s == "L" else 22))
        out["hip_" + s] = T(Ryaw, hip)
        Rp = Ryaw @ _rb("x", g(15 if s == "L" else 20))
        out["hipp_" + s] = T(Rp, hip)
        Ra = Rp @ _rb("y", g(16 if s == "L" else 21))
        out["hipa_" + s] = T(Ra, hip)
        K = hip + Ra @ np.array([0, 0, -f["thigh_mm"]])
        Rk = Ra @ _rb("x", -g(18 if s == "L" else 23))
        out["knee_" + s] = T(Rk, K)
        A = K + Rk @ np.array([0, 0, -f["shank_mm"]])
        Ran = Rk @ _rb("x", g(19 if s == "L" else 24))
        out["ank_" + s] = T(Ran, A)
        pts["hip_" + s], pts["K_" + s], pts["A_" + s] = hip, K, A
        pts["toe_" + s] = A + Ran @ np.array([0, f["foot_len_mm"], -f["ankle_h_mm"]])
        pts["heel_" + s] = A + Ran @ np.array([0, -f["heel_back_mm"], -f["ankle_h_mm"]])
        sole = []
        for hw in (-f["foot_w_mm"] / 2, f["foot_w_mm"] / 2):
            for yy in (-f["heel_back_mm"], f["foot_len_mm"]):
                sole.append(A + Ran @ np.array([hw, yy, -f["ankle_h_mm"]]))
        pts["sole_" + s] = sole
    # 脚踩台面：按最低脚底反解骨盆高度（与 control 同口径）
    allsole = pts["sole_L"] + pts["sole_R"]
    minz = min(p[2] for p in allsole)
    dz = platform_z - minz
    out = {k: (T(np.eye(3), [0, 0, dz]) @ v) for k, v in out.items()}
    for k, v in list(pts.items()):
        if isinstance(v, np.ndarray):
            pts[k] = v + np.array([0, 0, dz])
        elif isinstance(v, list) and v and isinstance(v[0], np.ndarray):
            pts[k] = [p + np.array([0, 0, dz]) for p in v]
    pts["pelvis_dz"] = dz
    # 底座自转（整机连平台一起转）
    if abs(base_yaw) > 1e-9:
        Rb = _rb("z", base_yaw)
        out = {k: T(Rb, [0, 0, 0]) @ v for k, v in out.items()}
        for k, v in list(pts.items()):
            if isinstance(v, np.ndarray):
                pts[k] = Rb @ v
            elif isinstance(v, list) and v and isinstance(v[0], np.ndarray):
                pts[k] = [Rb @ p for p in v]
    return out, pts


# ------------------------------------------------------------------ 零件
def _box(pid, name, frame, c, h, mass, color, path):
    return {"id": pid, "name": name, "kind": "box", "frame": frame,
            "c": np.array(c, float), "R": np.eye(3), "h": np.array(h, float),
            "mass": mass, "color": color, "path": path}


def _boxR(pid, name, frame, c, R, h, mass, color, path):
    d = _box(pid, name, frame, c, h, mass, color, path)
    d["R"] = R
    return d


def _sph(pid, name, frame, c, r, mass, color, path):
    return {"id": pid, "name": name, "kind": "sph", "frame": frame,
            "c": np.array(c, float), "r": r, "mass": mass, "color": color, "path": path}


def build_parts(mask=None, fig=None):
    """外骨骼零件表（父链局部系）。布局规则（D-09）：
    肢体舵机一律挂在肢体的"外侧(+|x|) / 前侧(+y)"象限，与手办留 ≥3 mm；
    件的 path 直接由所在帧决定（保证力矩"远端质量"判定正确）。"""
    f = fig or F
    on = set(P.MASKS[25] if mask is None else P.MASKS[mask])
    ps = []
    A = ps.append
    shx = f["shoulder_offset_mm"]
    hipx = f["hip_offset_x_mm"]
    FR = {"pelvis": [], "torso": [3, 4], "head_y": [3, 4, 1], "head": [3, 4, 1, 2],
          "wyaw": [3], "platform": [], "world": []}
    for _s in ("L", "R"):
        _t = 7 if _s == "L" else 12
        _p = 5 if _s == "L" else 10
        _a = 6 if _s == "L" else 11
        _e = 8 if _s == "L" else 13
        _w = 9 if _s == "L" else 14
        _y = 17 if _s == "L" else 22
        FR["sh_" + _s] = [3, 4, _t, _p, _a]
        FR["el_" + _s] = FR["sh_" + _s] + [_e]
        FR["wr_" + _s] = FR["el_" + _s] + [_w]
        FR["hip_" + _s] = [_y]
        FR["hipp_" + _s] = [_y] + [15 if _s == "L" else 20]
        FR["hipa_" + _s] = FR["hipp_" + _s] + [16 if _s == "L" else 21]
        FR["knee_" + _s] = FR["hipa_" + _s] + [18 if _s == "L" else 23]
        FR["ank_" + _s] = FR["knee_" + _s] + [19 if _s == "L" else 24]

    def add(pid, name, frame, c, h, mass, col, path=None):
        A(_box(pid, name, frame, c, h, mass, col, FR.get(frame, []) if path is None else path))

    # ---------- 固定侧
    add("S1", "底板", "world", [0, 0, -175], [140, 140, 5], 210, C["fix"])
    add("S2", "轴承座圈", "world", [0, 0, -157], [80, 80, 14], 120, C["fix"])
    add("S7", "配重块", "world", [0, -92, -175], [92, 40, 5], 510, C["fix"])
    add("S8", "急停面板", "world", [112, 62, -170], [20, 30, 8], 22, C["fix"])
    # ---------- 旋转体
    add("R1", "转台盘", "platform", [0, 0, -147], [100, 100, 3], 200, C["rot"])
    add("R2", "电控舱", "platform", [0, -6, -108], [120, 90, 39], 380, C["elt"])
    add("R3", "立筒", "platform", [0, 0, -40], [55, 55, 30], 110, C["rot"])
    add("R4", "平台盘", "platform", [0, 0, -2], [L["plat_r"], L["plat_r"], 2], 95, C["plat"])
    add("R5", "背立柱", "platform", [0, L["col_y"], 70], [10, 10, 70], 70, C["col"])
    add("R11", "斜拉杆", "platform", [0, L["col_y"] / 2 - 12, 66], [3, 22, 3], 18, C["col"])
    for s, sgn in (("L", -1), ("R", 1)):
        add("R16" + s, "FSR 垫", "platform", [sgn * hipx, 2, 1.5], [11, 18, 1.5], 4, C["ada"])

    # ---------- 背架（躯干根：4 只近端舵机 + 滑台夹持 + 走线主腔）
    for pid, c, h in (("BF-L", [-25, -43, -3], [2, 15, 58]), ("BF-R", [25, -43, -3], [2, 15, 58]),
                      ("BF-B", [0, -59, -3], [25, 2, 58]), ("BF-U", [0, -43, 54], [20, 15, 2]),
                      ("BF-D", [0, -43, -61], [25, 15, 2])):
        add(pid, "背架", "pelvis", c, h, 9, "#6b7f8c")
    if 3 in on:
        add("WA-Y", "腰 yaw 舵机", "pelvis", [0, -40, 8], [10, 15, 10], 45, C["servo"])
        add("WA-B", "腰环/同步带", "wyaw", [0, 0, 10], [17, 17, 3], 24, C["clamp"])
    if 4 in on:
        add("WA-P", "腰 pitch 舵机", "pelvis", [0, -44, 34], [10, 18, 20.25], 45, C["servo"])
        add("WA-B2", "腰俯仰带轮", "wyaw", [0, 0, 6], [12, 12, 8], 12, C["ada"])

    # ---------- 颈/头
    if 1 in on:
        add("HD-Y", "头 yaw 舵机", "torso", [0, -32, f["torso_h_mm"] - 8], [10, 10, 15], 20, C["servo"])
    if 2 in on:
        add("HD-P", "头 pitch 舵机", "head", [0.0, -6, f["r_head"] + 19], [10, 10, 15], 20, C["servo"])
        add("HD-B", "头 pitch 座", "head", [0.0, -6, f["r_head"] + 10], [7, 7, 6], 4, C["link"])
    add("HD-C", "头夹环", "head", [0, 0, 2], [f["head_r_mm"] + 3, f["head_r_mm"] + 3, 4], 22, C["clamp"])
    add("NK", "颈夹环", "head_y", [0, 0, -8], [10, 10, 3], 12, C["clamp"])

    # ---------- 双臂
    for s, sgn in (("L", -1), ("R", 1)):
        p_, a_, t_ = (5, 6, 7) if s == "L" else (10, 11, 12)
        e_, w_ = (8, 9) if s == "L" else (13, 14)
        if p_ in on:
            add("SH" + s, "肩 pitch 舵机", "torso",
                [sgn * (shx + 52), -22,
                 f["torso_h_mm"] - f["shoulder_drop_mm"] + 20.25], [10, 20, 20.25], 45, C["servo"])
            add("SHB" + s, "肩 pod 支架", "torso",
                [sgn * 44, -20, f["torso_h_mm"] - f["shoulder_drop_mm"] + 18],
                [26, 14, 4], 6, C["link"])
        if a_ in on:
            add("SA" + s, "肩 abduct 舵机", "sh_" + s,
                [sgn * (f["r_upper_arm"] + 18), 0, -20], [10, 10, 15], 20, C["servo"])
        if t_ in on:
            add("ST" + s, "肩 twist 舵机", "sh_" + s,
                [sgn * (f["r_upper_arm"] + 18), 14, -(f["upper_arm_mm"] - 10)],
                [10, 10, 15], 20, C["servo"])
        if e_ in on:
            add("EL" + s, "肘舵机", "sh_" + s,
                [sgn * (f["r_fore_arm"] + 21), 14, -f["upper_arm_mm"]], [10, 10, 15], 20, C["servo"])
        if w_ in on:
            add("WR" + s, "腕舵机", "el_" + s,
                [sgn * (f["r_fore_arm"] + 21), 20, -f["fore_arm_mm"]], [10, 10, 15], 20, C["servo"])
        add("HD" + s, "手夹", "wr_" + s, [0, 0, -f["hand_len_mm"]], [5, 5, 3], 5, C["clamp"])

    # ---------- 双腿
    for s, sgn in (("L", -1), ("R", 1)):
        y_, p_, a_ = (17, 15, 16) if s == "L" else (22, 20, 21)
        k_, an_ = (18, 19) if s == "L" else (23, 24)
        if y_ in on:
            add("HY" + s, "髋 rotation 舵机", "pelvis", [sgn * hipx, -40, -50],
                [10, 15, 10], 20, C["servo"])
        if p_ in on:
            add("HP" + s, "髋 pitch 舵机", "pelvis",
                [sgn * hipx, -40, -22], [10, 20, 20.25], 45, C["servo"])
        if a_ in on:
            add("HA" + s, "髋 abduct 模块舱", "hipp_" + s,
                [sgn * 6, -26, -10], [10, 10, 15], 20, C["servo"])
        add("HC" + s, "髋带轮/叉架", "hip_" + s, [0, 0, 0], [7, 12, 12], 12, C["clamp"])
        if k_ in on:
            add("KN" + s, "膝舵机", "hipa_" + s,
                [sgn * (f["r_shank"] + 18), 0, -f["thigh_mm"]], [10, 10, 15], 20, C["servo"])
        if an_ in on:
            add("AN" + s, "踝舵机", "ank_" + s,
                [sgn * (f["r_shank"] + 18), 24, 16], [10, 10, 15], 20, C["servo"])
        add("FT" + s, "足夹", "ank_" + s, [0, 3, 3], [9, 11, 3], 6, C["clamp"])
    return ps


def _figbox(pid, name, c, h, path):
    d = {"id": pid, "name": name, "kind": "box", "frame": "F", "c": np.array(c, float),
         "R": np.eye(3), "h": np.array(h, float), "mass": 0.0, "color": "#ccc", "path": path}
    return d


# ------------------------------------------------------------------ 世界几何
def static_world_parts(base_yaw=0.0):
    """固定侧 + 旋转体（随 base_yaw 转）两类。"""
    Rb = _rb("z", base_yaw)
    out = []
    for p in build_parts(None):
        if p["frame"] == "world":
            q = OBB(p["c"], np.eye(3), p["h"], p["name"])
        else:  # platform 帧在 z=0、随 base_yaw 转
            q = OBB(Rb @ p["c"], Rb, p["h"], p["name"])
        q.mass = p["mass"]
        out.append(q)
    return out


def world_parts(parts, frames, base_yaw=0.0):
    Rb = _rb("z", base_yaw)
    out = []
    for p in parts:
        if p["frame"] == "world":
            R = np.eye(3)
            c = p["c"]
        elif p["frame"] == "platform":
            R = Rb
            c = Rb @ p["c"]
        else:
            M = frames[p["frame"]]
            R = M[:3, :3]
            c = apply(M, p["c"])
        if p["kind"] == "box":
            o = OBB(c, R, p["h"], p["name"])
        else:
            o = Sphere(c, p["r"], p["name"])
        o.mass = p["mass"]
        o.pid = p["id"]
        o.path = p["path"]
        o.color = p["color"]
        out.append(o)
    return out


def figure_shapes(fig, pts, nseg=5):
    """手办本体（胶囊离散成小球），用于干涉与渲染。"""
    f = fig
    sh = []

    def cap(p0, p1, r, name):
        for i in range(nseg):
            t = i / float(nseg - 1)
            sh.append(Sphere(np.asarray(p0) + (np.asarray(p1) - np.asarray(p0)) * t, r, name))

    cap(pts["pelvis"] + np.array([0, 0, 10]), pts["neck"] - np.array([0, 0, 2]),
        f["r_torso_lo"] * 1.12, "fig_torso")
    sh.append(Sphere(pts["pelvis"], f["pelvis_r_mm"], "fig_pelvis"))
    sh.append(Sphere(pts["head_c"], f["r_head"], "fig_head"))
    for s in ("L", "R"):
        cap(pts["S_" + s], pts["E_" + s], f["r_upper_arm"], "fig_arm" + s)
        cap(pts["E_" + s], pts["W_" + s], f["r_fore_arm"], "fig_fore" + s)
        cap(pts["W_" + s], pts["H_" + s], f["r_hand"], "fig_hand" + s)
        cap(pts["hip_" + s], pts["K_" + s], f["r_thigh"], "fig_thigh" + s)
        cap(pts["K_" + s], pts["A_" + s], f["r_shank"], "fig_shank" + s)
        cap(pts["heel_" + s] + np.array([0, 0, 4.6]), pts["toe_" + s] + np.array([0, 0, 4.6]),
            4.2, "fig_foot" + s)
    return sh
