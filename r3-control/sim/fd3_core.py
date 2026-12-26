#!/usr/bin/env python3
"""fd3_core —— FigureDrive R3 控制侧核心模型（N-DOF，全身）。

与 r2 的 fd_core 相比有四件事变了，其余沿用：
  1) 关节表来自 rig JSON（25 个执行器），不再把 13 个名字写死在代码里；
  2) 正运动学加腿链（髋 3 / 膝 1 / 踝 1 ×2），并按"脚踩台面"反解骨盆高度；
  3) 新增 CoM / 支撑多边形 / 稳定裕度 / 台面与立柱包络检查；
  4) turn 分配器升级为 total_yaw → 腰 + 台，hip yaw 走独立 stance 通道，
     公转 base_orbit 只做接口预留（E04）。

坐标：骨盆中心为原点，+x 手办右侧，+y 正前，+z 上，ZYX 右手系；deg / mm / ms。
"""
import json
import math
import os

DEG = math.pi / 180.0
G = 9810.0  # mm/s^2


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


def mul(a, s):
    return [x * s for x in a]


def norm(v):
    return math.sqrt(sum(x * x for x in v))


def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def pt_seg(p, a, b):
    ab = sub(b, a)
    ap = sub(p, a)
    l2 = sum(x * x for x in ab) or 1e-9
    t = clamp(sum(ap[i] * ab[i] for i in range(3)) / l2, 0.0, 1.0)
    c = add(a, [t * x for x in ab])
    return c, norm(sub(p, c))


def seg_seg(p1, q1, p2, q2, n=24):
    best = 1e9
    for i in range(n + 1):
        t = i / float(n)
        p = add(p1, [(q1[k] - p1[k]) * t for k in range(3)])
        _, d = pt_seg(p, p2, q2)
        best = min(best, d)
    return best


def convex_hull(pts):
    """Andrew monotone chain，输入 [(x,y)]，返回逆时针凸包。"""
    ps = sorted(set((round(p[0], 4), round(p[1], 4)) for p in pts))
    if len(ps) < 3:
        return ps

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lo = []
    for p in ps:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    up = []
    for p in reversed(ps):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


def point_poly_dist(p, poly):
    """点到凸多边形的有符号距离：内部为正（到最近边的距离），外部为负。"""
    if len(poly) < 3:
        return -9999.0
    inside = True
    best = 1e9
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        # 凸包为逆时针：内部点在每条边的左侧
        cr = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if cr < 0:
            inside = False
        _, d = pt_seg([p[0], p[1], 0], [a[0], a[1], 0], [b[0], b[1], 0])
        best = min(best, d)
    return best if inside else -best


def poly_area(poly):
    if len(poly) < 3:
        return 0.0
    s = 0.0
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        s += a[0] * b[1] - b[0] * a[1]
    return abs(s) * 0.5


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
        self.platform_z = -float(self.fig["pelvis_to_platform_mm"])

    # --- 基础
    def has(self, n):
        return n in self.joints

    def home(self):
        return {n: float(self.joints[n]["home"]) for n in self.order}

    def merged(self, partial):
        p = self.home()
        for k, v in (partial or {}).items():
            if k in self.joints:
                p[k] = float(v)
        return p

    def lo(self, n):
        j = self.joints[n]
        return j["min"] + j.get("soft_margin", self.safety["soft_margin_deg"])

    def hi(self, n):
        j = self.joints[n]
        return j["max"] - j.get("soft_margin", self.safety["soft_margin_deg"])

    def has_legs(self):
        return all(self.has(n) for n in ("hip_L_pitch", "knee_L", "ankle_L"))

    # --- 舵机映射
    def to_counts(self, n, q):
        j = self.joints[n]
        return int(round(self.cal["center"] + j["dir"] * j["gear"] * (q - j["zero"]) / self.cal["deg_per_count"]))

    def to_pulse(self, n, q):
        j = self.joints[n]
        p = self.cal["pwm_fallback"]
        return round(p["pulse_us_center"] + j["dir"] * j["gear"] * (q - j["zero"]) * p["us_per_deg"], 1)

    def from_counts(self, n, c):
        j = self.joints[n]
        return j["zero"] + (c - self.cal["center"]) * self.cal["deg_per_count"] / (j["dir"] * j["gear"])

    # --- turn 分配器 v2
    def allocate_turn(self, total_yaw, prev=None, hip_yaw=0.0, both_feet=True):
        """total_yaw（胸/上身世界朝向）→ 腰 + 底座；hip yaw 走独立 stance 通道。

        规则（policy，无状态）：|total| ≤ split 全给腰；split…split+台行程 腰锁
        split、余量给台；超出报 E01。这里只给"理想分工"，底座的一阶平滑
        （τ=60 ms，见 fd3_dance）由控制环做，差值回填给腰——所以本函数不做柔化。
        新增：hip yaw 不参与 total_yaw（否则同一段转身会被腰/台/髋做三遍），
        只作为"脚下站位"通道，双脚着地时限 ±5°、抬脚时限 ±20°。
        """
        t = self.turn
        split = t["split_deg"]
        hyst = t["hyst_deg"]
        wk, bk = t.get("waist_key"), t.get("base_key")
        waist_lim = 0.0
        if wk and wk in self.joints:
            waist_lim = min(self.joints[wk]["max"], abs(self.joints[wk]["min"]))
            split = min(split, waist_lim)
        base_lim = 0.0
        if bk and bk in self.joints:
            base_lim = min(self.joints[bk]["max"], abs(self.joints[bk]["min"]))
        s = 1.0 if total_yaw >= 0 else -1.0
        mag = abs(total_yaw)
        engaged = prev is not None and abs(prev) > split + hyst
        if wk is None:
            waist, base = 0.0, s * min(mag, base_lim)
            mode = "base_only" if mag <= base_lim else "E01_over_limit"
        elif bk is None:
            waist, base = s * min(mag, waist_lim), 0.0
            mode = "waist_only" if mag <= waist_lim else "E01_over_limit"
        elif mag <= (split - hyst if engaged else split):
            waist, base, mode = s * mag, 0.0, "waist_only"
        elif mag <= split + base_lim:
            waist, base, mode = s * split, s * (mag - split), "waist_base"
        else:
            waist, base, mode = s * split, s * base_lim, "E01_over_limit"
        # 髋 stance：不改变 total_yaw，只扭腿；上限按是否双脚着地
        hip_lim = t["hip_lifted_max_deg"] if not both_feet else t["hip_grounded_max_deg"]
        hip = clamp(hip_yaw, -hip_lim, hip_lim)
        warn = []
        if hip_yaw != hip:
            warn.append("E05_HIP_STANCE_CLAMP")
        return waist, base, mode, hip, warn

    def resolve_pose(self, pose, prev_yaw=None):
        p = self.merged(pose.get("joints"))
        y = pose.get("yaw") or {"mode": "total_yaw", "value": 0}
        mode = y.get("mode", "total_yaw")
        val = float(y.get("value", 0))
        hip_req = float(pose.get("hip_stance_yaw", y.get("hip_yaw", 0.0)))
        both = bool(pose.get("both_feet_grounded", True))
        tinfo = {"mode": mode, "total_yaw": val, "hip_request": hip_req,
                 "both_feet_grounded": both, "warnings": []}
        waist, base, tm, hip, warn = self.allocate_turn(val, prev_yaw, hip_req, both)
        if mode == "total_yaw":
            if self.has("waist_yaw"):
                p["waist_yaw"] = waist
            if self.has("base_yaw"):
                p["base_yaw"] = base
            tinfo["turn_mode"] = tm
        elif mode == "torso_yaw":
            if self.has("waist_yaw"):
                p["waist_yaw"] = clamp(val, self.joints["waist_yaw"]["min"], self.joints["waist_yaw"]["max"])
            if self.has("base_yaw"):
                p["base_yaw"] = 0.0
            tinfo["turn_mode"] = "torso_explicit"
        else:  # base_yaw
            if self.has("base_yaw"):
                p["base_yaw"] = clamp(val, self.joints["base_yaw"]["min"], self.joints["base_yaw"]["max"])
            if self.has("waist_yaw"):
                p["waist_yaw"] = 0.0
            tinfo["turn_mode"] = "base_explicit"
        for n in ("hip_L_yaw", "hip_R_yaw"):
            if self.has(n):
                p[n] = hip
        tinfo["hip"] = hip
        tinfo["warnings"] += warn
        if pose.get("base_orbit") is not None:
            tinfo["orbit"] = "E04_UNSUPPORTED"
            tinfo["warnings"].append("E04_UNSUPPORTED")
        tinfo["waist"] = p.get("waist_yaw", 0.0)
        tinfo["base"] = p.get("base_yaw", 0.0)
        return p, tinfo

    # --- 正运动学（全身）
    def fk(self, p):
        f = self.fig
        g = lambda n: float(p.get(n, self.joints[n]["home"] if n in self.joints else 0.0))
        Rw = mm(rz(g("waist_yaw")), rx(-g("waist_pitch")))
        neck = mv(Rw, [0, 0, f["torso_h_mm"]])
        Rh = mm(mm(Rw, rz(g("head_yaw"))), rx(-g("head_pitch")))
        head_c = add(neck, mv(Rh, [0, 0, f["neck_h_mm"]]))
        head_top = add(head_c, mv(Rh, [0, 0, f["head_r_mm"]]))
        out = {"pelvis": [0.0, 0.0, 0.0], "neck": neck, "head_c": head_c,
               "head_top": head_top, "head_r": f["head_r_mm"], "torso_r": f["torso_r_mm"]}
        # 手臂
        for side, sgn in (("L", -1.0), ("R", 1.0)):
            pre = "sh_" + side
            S = add(neck, mv(Rw, [sgn * f["shoulder_offset_mm"], 0, -f["shoulder_drop_mm"]]))
            Rsh = mm(mm(mm(Rw, rz(g(pre + "_yaw"))), rx(g(pre + "_pitch"))), ry(g(pre + "_roll")))
            E = add(S, mv(Rsh, [0, 0, -f["upper_arm_mm"]]))
            Rf = mm(Rsh, rx(g("elbow_" + side)))
            W = add(E, mv(Rf, [0, 0, -f["fore_arm_mm"]]))
            Rh2 = mm(Rf, rx(g("wrist_" + side)))
            H = add(W, mv(Rh2, [0, 0, -f["hand_len_mm"]]))
            out["S_" + side], out["E_" + side], out["W_" + side], out["H_" + side] = S, E, W, H
        # 腿
        fz = f["hip_z_mm"]
        for side, sgn in (("L", -1.0), ("R", 1.0)):
            hip = [sgn * f["hip_offset_x_mm"], 0.0, fz]
            Rleg = mm(mm(rz(g("hip_%s_yaw" % side)), rx(g("hip_%s_pitch" % side))),
                      ry(g("hip_%s_roll" % side)))
            K = add(hip, mv(Rleg, [0, 0, -f["thigh_mm"]]))
            Rshin = mm(Rleg, rx(-g("knee_" + side)))
            A = add(K, mv(Rshin, [0, 0, -f["shank_mm"]]))
            Rfoot = mm(Rshin, rx(g("ankle_" + side)))
            toe = add(A, mv(Rfoot, [0, f["foot_len_mm"], -f["ankle_h_mm"]]))
            heel = add(A, mv(Rfoot, [0, -f["heel_back_mm"], -f["ankle_h_mm"]]))
            sole = []
            for hw in (-f["foot_w_mm"] / 2.0, f["foot_w_mm"] / 2.0):
                for yy in (-f["heel_back_mm"], f["foot_len_mm"]):
                    sole.append(add(A, mv(Rfoot, [hw, yy, -f["ankle_h_mm"]])))
            out["hip_" + side], out["K_" + side], out["A_" + side] = hip, K, A
            out["toe_" + side], out["heel_" + side], out["sole_" + side] = toe, heel, sole
            out["mid_thigh_" + side] = mul(add(hip, K), 0.5)
            out["mid_shank_" + side] = mul(add(K, A), 0.5)
        # 脚踩台面：按最低脚底反解骨盆高度（不是把脚抬起来）
        sole_all = [q for s in ("L", "R") for q in out["sole_" + s]]
        minz = min(q[2] for q in sole_all)
        dz = self.platform_z - minz
        out["pelvis_dz"] = dz
        if abs(dz) > 1e-9:
            for k, v in out.items():
                if isinstance(v, list) and len(v) == 3 and all(isinstance(x, float) for x in v):
                    out[k] = [v[0], v[1], v[2] + dz]
                elif isinstance(v, list) and v and isinstance(v[0], list):
                    out[k] = [[q[0], q[1], q[2] + dz] for q in v]
        # 底座自转（绕世界 z 轴；脚随台转）
        by = g("base_yaw")
        out["base_yaw"] = by
        if abs(by) > 1e-9:
            Rb = rz(by)
            for k, v in list(out.items()):
                if isinstance(v, list) and len(v) == 3 and all(isinstance(x, float) for x in v):
                    out[k] = mv(Rb, v)
                elif isinstance(v, list) and v and isinstance(v[0], list):
                    out[k] = [mv(Rb, q) for q in v]
        out["torso_tilt_deg"] = abs(g("waist_pitch"))
        return out

    # --- CoM（质量按 300 g 素体的段质量比）
    def com(self, k):
        f = self.fig
        pts, ws = [], []

        def put(pt, w):
            pts.append(pt)
            ws.append(w)

        put(k["head_c"], 0.080)
        put(mul(add(k["pelvis"], k["neck"]), 0.5), 0.364)
        put(k["pelvis"], 0.100)
        for s in ("L", "R"):
            put(mul(add(k["S_" + s], k["E_" + s]), 0.5), 0.028)
            put(mul(add(k["E_" + s], k["W_" + s]), 0.5), 0.022)
            put(k["H_" + s], 0.006)
            put(mul(add(k["hip_" + s], k["K_" + s]), 0.5), 0.095)
            put(mul(add(k["K_" + s], k["A_" + s]), 0.5), 0.060)
            put(mul(add(k["A_" + s], k["toe_" + s]), 0.5), 0.017)
        s = sum(ws)
        c = [sum(pts[i][j] * ws[i] for i in range(len(pts))) / s for j in range(3)]
        return c

    # --- 支撑多边形与稳定裕度
    def support(self, k):
        f = self.fig
        z0 = self.platform_z
        contact = []
        feet = {}
        for s in ("L", "R"):
            sole = k["sole_" + s]
            touch = [q for q in sole if q[2] <= z0 + 2.0]
            # 后跟离地：后侧两个角点中较低者的抬起高度（负=压进台面模型误差）
            heel = min(sole[0][2], sole[2][2]) - z0
            feet[s] = {"touch": len(touch), "lift": round(min(q[2] for q in sole) - z0, 2),
                       "heel_lift": round(heel, 2),
                       "max_r": round(max(math.hypot(q[0], q[1]) for q in sole), 1)}
            contact += touch
        hull = convex_hull([(q[0], q[1]) for q in contact])
        return {"contact": contact, "hull": hull, "area_mm2": poly_area(hull),
                "feet": feet, "n_contact": len(contact)}

    def stability(self, k, alpha_deg_s2=0.0, omega_deg_s=0.0):
        com = self.com(k)
        sup = self.support(k)
        margin = point_poly_dist((com[0], com[1]), sup["hull"]) if len(sup["hull"]) >= 3 else -9999.0
        h = com[2] - self.platform_z
        r = math.hypot(com[0], com[1])
        # 底座转动在 CoM 处产生的水平加速度（切向 + 离心）
        a = [0.0, 0.0]
        if abs(alpha_deg_s2) > 0 or abs(omega_deg_s) > 0:
            al = alpha_deg_s2 * DEG
            om = omega_deg_s * DEG
            a = [-al * com[1] - om * om * com[0], al * com[0] - om * om * com[1]]
        shift = [-a[0] * h / G, -a[1] * h / G]
        com_eff = (com[0] + shift[0], com[1] + shift[1])
        margin_dyn = point_poly_dist(com_eff, sup["hull"]) if len(sup["hull"]) >= 3 else -9999.0
        heel_lifts = [sup["feet"][s]["heel_lift"] for s in ("L", "R")]
        return {
            "com": [round(v, 2) for v in com], "com_h": round(h, 2), "com_r": round(r, 2),
            "com_eff": [round(v, 2) for v in com_eff],
            "margin_static": round(margin, 2), "margin_dynamic": round(margin_dyn, 2),
            "shift_mm": round(math.hypot(shift[0], shift[1]), 2),
            "support_area": round(sup["area_mm2"], 1), "hull": sup["hull"],
            "n_contact": sup["n_contact"], "feet": sup["feet"],
            "heel_lift_max": round(max(heel_lifts), 2),
            "accel": [round(a[0], 1), round(a[1], 1)],
        }

    # --- 检查
    def check_pose(self, p, pose_id="", alpha=0.0, omega=0.0):
        hard, soft = [], []
        for n in self.order:
            j = self.joints[n]
            v = float(p.get(n, j["home"]))
            if v < j["min"] - 1e-6 or v > j["max"] + 1e-6:
                hard.append({"joint": n, "value": round(v, 2), "limit": [j["min"], j["max"]],
                             "kind": "hard_limit"})
            elif v < self.lo(n) - 1e-6 or v > self.hi(n) + 1e-6:
                soft.append({"joint": n, "value": round(v, 2),
                             "soft": [round(self.lo(n), 1), round(self.hi(n), 1)],
                             "kind": "soft_limit"})
        k = self.fk(p)
        s = self.safety
        gap = norm(sub(k["H_L"], k["H_R"]))
        dhead = min(norm(sub(k["H_L"], k["head_c"])) - k["head_r"],
                    norm(sub(k["H_R"], k["head_c"])) - k["head_r"])
        dtorso = min(pt_seg(k["H_" + q], k["pelvis"], k["neck"])[1] for q in ("L", "R")) - k["torso_r"]
        dhand_foot = min(norm(sub(k["H_" + a], seg[1])) for a in ("L", "R")
                         for seg in (("x", k["K_L"]), ("x", k["K_R"]), ("x", k["A_L"]), ("x", k["A_R"])))
        # 脚-脚
        dff = min(norm(sub(q1, q2)) for q1 in k["sole_L"] for q2 in k["sole_R"])
        hand_z = min(k["H_L"][2], k["H_R"][2]) - self.platform_z
        checks = [
            ("hand_gap", gap, s["min_hand_gap_mm"], "collision"),
            ("hand_head", dhead, s["min_hand_head_mm"], "collision"),
            ("hand_torso", dtorso, s["min_hand_torso_mm"], "collision"),
            ("hand_foot", dhand_foot, s["min_hand_foot_mm"], "collision"),
            ("foot_gap", dff, s["min_foot_foot_mm"], "collision"),
            ("hand_platform", hand_z, 5.0, "collision"),
        ]
        for name, val, thr, kind in checks:
            if val < thr:
                hard.append({"joint": name, "value": round(val, 1), "limit": thr, "kind": kind})
        # 台面 / 立柱包络（腿的新风险）
        f = self.fig
        for side in ("L", "R"):
            sole = k["sole_" + side]
            rmax = max(math.hypot(q[0], q[1]) for q in sole)
            if rmax > f["platform_r_mm"]:
                hard.append({"joint": "foot_%s_platform" % side, "value": round(rmax, 1),
                             "limit": f["platform_r_mm"], "kind": "foot_off_platform"})
            elif rmax > f["platform_r_mm"] - s["min_foot_platform_margin_mm"]:
                soft.append({"joint": "foot_%s_platform" % side, "value": round(rmax, 1),
                             "soft": f["platform_r_mm"] - s["min_foot_platform_margin_mm"],
                             "kind": "foot_edge"})
            # 盘缘台阶：半径进到盘缘带内且高度低于台阶顶
            for q in sole:
                rr = math.hypot(q[0], q[1])
                if rr > f["platform_r_mm"] - 8 and q[2] < self.platform_z + f["platform_rim_mm"] + 0.5:
                    hard.append({"joint": "foot_%s_rim" % side, "value": round(rr, 1),
                                 "limit": f["platform_r_mm"] - 8, "kind": "platform_rim"})
                    break
        # 背后立柱：腿链采样点与圆柱面
        coly, colr = f["column_y_mm"], f["column_r_mm"]
        pts = []
        for side in ("L", "R"):
            pts += [k["hip_" + side], k["K_" + side], k["A_" + side],
                    k["toe_" + side], k["heel_" + side]]
        for q in pts:
            if q[2] > self.platform_z and math.hypot(q[0], q[1] - coly) < colr + 4:
                hard.append({"joint": "leg_rear_column", "value": round(math.hypot(q[0], q[1] - coly), 1),
                             "limit": colr + 4, "kind": "rear_column"})
                break
        st = self.stability(k, alpha, omega)
        if self.has_legs():
            if st["margin_static"] < s["fall_margin_mm"]:
                hard.append({"joint": "stability", "value": st["margin_static"],
                             "limit": s["fall_margin_mm"], "kind": "stability"})
            elif st["margin_static"] < s["min_stability_margin_mm"]:
                soft.append({"joint": "stability", "value": st["margin_static"],
                             "soft": s["min_stability_margin_mm"], "kind": "stability"})
            if st["heel_lift_max"] > 8.0:
                soft.append({"joint": "heel_lift", "value": st["heel_lift_max"],
                             "soft": 8.0, "kind": "heel_lift"})
        metrics = {
            "hand_gap_mm": round(gap, 1), "hand_head_mm": round(dhead, 1),
            "hand_torso_mm": round(dtorso, 1), "hand_foot_mm": round(dhand_foot, 1),
            "foot_gap_mm": round(dff, 1), "hand_platform_mm": round(hand_z, 1),
            "com_x_mm": st["com"][0], "com_y_mm": st["com"][1], "com_h_mm": st["com_h"],
            "stability_margin_mm": st["margin_static"],
            "support_area_mm2": st["support_area"], "heel_lift_mm": st["heel_lift_max"],
            "n_contact": st["n_contact"],
            "torso_tilt_deg": k["torso_tilt_deg"],
        }
        return {"pose": pose_id, "hard": hard, "soft": soft, "metrics": metrics,
                "fk": k, "stability": st}


# --------------------------------------------------------------- 缓动/插值
def ease(kind, u):
    u = clamp(u, 0.0, 1.0)
    if kind == "linear":
        return u
    if kind == "in":
        return u * u
    if kind == "out":
        return 1 - (1 - u) ** 2
    if kind == "step":
        return 0.0
    return u * u * (3 - 2 * u)


def sample_track(keys, t):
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


def stats(xs):
    a = [abs(float(x)) for x in xs]
    if not a:
        return {"rms": 0.0, "p50": 0.0, "p95": 0.0, "max": 0.0, "mean": 0.0}
    return {"rms": math.sqrt(sum(x * x for x in a) / len(a)),
            "p50": percentile(a, 50), "p95": percentile(a, 95),
            "max": max(a), "mean": sum(a) / len(a)}


def data_dir():
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "data")


def fig_dir():
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), "figs")


def use_cjk():
    import matplotlib
    matplotlib.rcParams["font.sans-serif"] = ["Noto Sans CJK SC", "DejaVu Sans"]
    matplotlib.rcParams["font.family"] = "sans-serif"
    matplotlib.rcParams["axes.unicode_minus"] = False
