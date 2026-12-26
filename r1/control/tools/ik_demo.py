#!/usr/bin/env python3
"""ik_demo —— 机械臂路线（M3：双臂持手）的简易 IK 与手办关节映射演示（仅标准库）。

两段式：
  ① 手办 FK：由统一姿态（canonical 关节角）算出「手办右手腕」在世界系的位置 —— 这就是持手末端的目标点。
  ② 持手臂 IK：4 DoF（基座偏转 t1、肩 θ2、肘 θ3、腕 θ4）解析求解；
     解析解失效（不可达/奇异/超限）时用阻尼最小二乘（DLS）数值兜底，并报告夹紧后的残差。

用法：python3 ik_demo.py [--rig path]
"""
import json
import math
import sys

D2R = math.pi / 180.0


# ------------------------------------------------------------------ 工具
def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def add(a, b):
    return [a[i] + b[i] for i in range(3)]


def mul(a, s):
    return [x * s for x in a]


def norm(v):
    return math.sqrt(sum(x * x for x in v))


def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def fmt3(v):
    return "(%7.1f,%7.1f,%7.1f)" % (v[0], v[1], v[2])


def solve4(A, b):
    """高斯消元解 4x4 线性方程组。"""
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for c in range(4):
        p = max(range(c, 4), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < 1e-12:
            return None
        M[c], M[p] = M[p], M[c]
        pv = M[c][c]
        for j in range(c, 5):
            M[c][j] /= pv
        for r in range(4):
            if r != c and M[r][c] != 0.0:
                k = M[r][c]
                for j in range(c, 5):
                    M[r][j] -= k * M[c][j]
    return [M[i][4] for i in range(4)]


# -------------------------------------------------------------- 持手臂模型
class HolderArm:
    """4 DoF 串联臂：基座 z 轴偏转 + 竖直平面内 2R + 工具角。
    t2 为连杆 1 与 +z 轴夹角（0=竖直向上），t3 为肘部相对弯曲角，t4 为工具（夹爪）相对腕的姿态角。
    """

    def __init__(self, base, l1, l2, l3):
        self.base = list(base)
        self.l1, self.l2, self.l3 = l1, l2, l3
        self.lim = [(-135, 135), (-40, 165), (0, 160), (-95, 95)]

    def fk(self, q):
        t1, t2, t3, t4 = q
        l2t = self.l2 + self.l3          # 腕到夹持点共线，折进连杆 2
        a2 = t2 * D2R
        a3 = (t2 + t3) * D2R
        r = self.l1 * math.sin(a2) + l2t * math.sin(a3)
        z = self.l1 * math.cos(a2) + l2t * math.cos(a3)
        x, y = r * math.cos(t1 * D2R), r * math.sin(t1 * D2R)
        pose = t2 + t3 + t4
        return add(self.base, [x, y, z]), pose

    def ik_analytic(self, p, approach=None, elbow_up=True):
        """返回 (q, info)。info.flag ∈ {ok, clamped_reach, clamped_limit, singular}"""
        d = sub(p, self.base)
        r = math.hypot(d[0], d[1])
        z = d[2]
        rho = math.hypot(r, z)
        l2t = self.l2 + self.l3
        flag = "ok"
        if rho < 1e-6:
            return [0.0, 0.0, 0.0, 0.0], {"flag": "singular", "residual": rho, "rho": rho}
        rho_min, rho_max = abs(self.l1 - l2t) + 1e-6, self.l1 + l2t
        if rho > rho_max or rho < rho_min:
            flag = "clamped_reach"
            rho_c = clamp(rho, rho_min, rho_max)
            r, z = r * rho_c / rho, z * rho_c / rho
        c3 = (rho ** 2 - self.l1 ** 2 - l2t ** 2) / (2 * self.l1 * l2t)
        c3 = clamp(c3, -1.0, 1.0)
        t3 = math.acos(c3) if elbow_up else -math.acos(c3)
        t2 = math.atan2(r, z) - math.atan2(l2t * math.sin(t3),
                                           self.l1 + l2t * math.cos(t3))
        t1 = math.atan2(d[1], d[0])
        t4 = 0.0
        if approach is not None:
            t4 = approach * D2R - (t2 + t3)
        q = [t1 / D2R, t2 / D2R, t3 / D2R, t4 / D2R]
        # 关节限位投影。t1/t2/t3 影响位置；t4 只影响夹爪姿态，单独统计
        t4_trunc = False
        for i, (lo, hi) in enumerate(self.lim):
            if q[i] < lo or q[i] > hi:
                if i == 3:
                    t4_trunc = True
                elif flag == "ok":
                    flag = "clamped_limit"
                q[i] = clamp(q[i], lo, hi)
        got, gp = self.fk(q)
        return q, {"flag": flag, "residual": norm(sub(got, p)), "rho": rho,
                   "t4_trunc": t4_trunc,
                   "pitch_err": None if approach is None else gp - approach}

    def ik_dls(self, p, seed=None, approach=None, iters=40, lam=2.0):
        q = list(seed) if seed else [0.0, 20.0, 40.0, 0.0]
        target = list(p)
        for it in range(iters):
            got, gp = self.fk(q)
            e = [target[i] - got[i] for i in range(3)]
            if approach is not None:
                e.append(approach - gp)
            if norm(e[:3]) < 0.05:
                break
            J = [[0.0] * 4 for _ in range(4)]
            for j in range(4):
                dq = [0.0] * 4
                dq[j] = 0.05
                g2, gp2 = self.fk([q[k] + dq[k] for k in range(4)])
                e2 = [g2[i] - got[i] for i in range(3)]
                if approach is not None:
                    e2.append(gp2 - gp)
                for i in range(len(e2)):
                    J[i][j] = e2[i] / 0.05
            JTJ = [[sum(J[k][i] * J[k][j] for k in range(len(e))) + (lam if i == j else 0.0)
                    for j in range(4)] for i in range(4)]
            JTe = [sum(J[k][i] * e[k] for k in range(len(e))) for i in range(4)]
            step = solve4(JTJ, JTe)
            if step is None:
                break
            for i, (lo, hi) in enumerate(self.lim):
                q[i] = clamp(q[i] + step[i], lo, hi)
        got, gp = self.fk(q)
        return q, {"iters": it + 1, "residual": norm(sub(got, target)),
                   "pitch_err": None if approach is None else gp - approach}


# --------------------------------------------------------- 手办 FK（复用逻辑）
def figure_hand_world(rig, pose_joints, pelvis_world):
    f = rig["figure"]
    p = {j["name"]: j["home"] for j in rig["joints"]}
    p.update(pose_joints)

    def rx(a):
        a *= D2R
        c, s = math.cos(a), math.sin(a)
        return [[1, 0, 0], [0, c, -s], [0, s, c]]

    def ry(a):
        a *= D2R
        c, s = math.cos(a), math.sin(a)
        return [[c, 0, s], [0, 1, 0], [-s, 0, c]]

    def rz(a):
        a *= D2R
        c, s = math.cos(a), math.sin(a)
        return [[c, -s, 0], [s, c, 0], [0, 0, 1]]

    def mm(a, b):
        return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]

    def mv(a, v):
        return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]

    R = mm(mm(rz(p["spine_yaw"]), rx(-p["spine_pitch"])), ry(p["spine_roll"]))
    neck = mv(R, [0, 0, f["torso_h_mm"]])
    out = {}
    for side, sgn, pj, rj, yj, ej in (("L", -1, "sh_L_pitch", "sh_L_roll", "sh_L_yaw", "elbow_L"),
                                      ("R", 1, "sh_R_pitch", "sh_R_roll", "sh_R_yaw", "elbow_R")):
        S = add(neck, mv(R, [sgn * f["shoulder_offset_mm"], 0, -f["shoulder_drop_mm"]]))
        Ra = mm(mm(rz(p[yj]), rx(p[pj])), ry(p[rj]))
        E = add(S, mv(Ra, [0, 0, -f["upper_arm_mm"]]))
        H = add(E, mv(mm(Ra, rx(p[ej])), [0, 0, -f["fore_arm_mm"]]))
        out[side] = add(pelvis_world, H)
    return out


# ------------------------------------------------------------------- demo
def main():
    rigp = "examples/rig_FD-R1-A.json"
    if "--rig" in sys.argv:
        rigp = sys.argv[sys.argv.index("--rig") + 1]
    rig = json.load(open(rigp, encoding="utf-8"))

    arm = HolderArm(base=[0, -160, 40], l1=140, l2=115, l3=25)
    print("持手臂几何：base=%s L1=%g L2=%g L3(腕-夹持点)=%g  最大伸展=%.0fmm"
          % (arm.base, arm.l1, arm.l2, arm.l3, arm.l1 + arm.l2 + arm.l3))

    # ① 手办姿态 → 目标点
    poses = json.load(open("examples/poses.json", encoding="utf-8"))["poses"]
    wave = [x for x in poses if x["id"] == "greet_wave"][0]
    hands = figure_hand_world(rig, wave["joints"], [0, 0, 80])
    print("\n[1] 手办 FK：greet_wave 姿态下右手腕世界坐标 = %s" % fmt3(hands["R"]))

    cases = [
        ("可达-正常抓右手", hands["R"], -30.0),
        ("太远-超出最大伸展", [arm.base[0], arm.base[1] + 400, 60], None),
        ("太近-落进连杆死区", [arm.base[0], arm.base[1] + 2, 38], None),
        ("基座正上方-基座奇异", [arm.base[0], arm.base[1], arm.base[2] + 150], None),
        ("基座转向超限-背后", [arm.base[0] - 300, arm.base[1] - 120, 100], None),
    ]
    print("\n[2] 解析 IK 与边界条件（pitch_err = 夹爪姿态角与期望值之差，>5° 表示被 t4 限位截断）")
    for name, p, ap in cases:
        q, info = arm.ik_analytic(p, ap)
        pe = "" if info["pitch_err"] is None else " pitch_err=%+6.1f°%s" % (info["pitch_err"], "（t4截断）" if info["t4_trunc"] else "")
        print("  %-20s → t1=%7.1f t2=%7.1f t3=%7.1f t4=%7.1f | %-13s 残差 %6.1fmm (ρ=%.0f)%s"
              % (name, q[0], q[1], q[2], q[3], info["flag"], info["residual"], info["rho"], pe))

    print("\n[3] DLS 数值兜底（不可达目标，观察夹紧后的最小残差）")
    for name, p, ap in cases[1:4]:
        seed, _ = arm.ik_analytic(p)
        q, info = arm.ik_dls(p, seed)
        print("  %-20s → %d 次迭代 残差 %6.1fmm  q=(%.1f, %.1f, %.1f, %.1f)"
              % (name, info["iters"], info["residual"], q[0], q[1], q[2], q[3]))

    print("\n[4] 全链路：姿态 → 目标点 → IK → 手办手部误差")
    pelvis = [0, 0, 80]
    for pose in poses[:4]:
        h = figure_hand_world(rig, pose["joints"], pelvis)
        q, info = arm.ik_analytic(h["R"], -30.0)
        got, _ = arm.fk(q)
        pe = "" if info["pitch_err"] is None else " pitch_err=%+5.1f°%s" % (info["pitch_err"], "（t4截断）" if info["t4_trunc"] else "")
        print("  %-14s 目标%s → 末端%s 误差 %5.1fmm  [%s]%s"
              % (pose["id"], fmt3(h["R"]), fmt3(got), info["residual"], info["flag"], pe))


if __name__ == "__main__":
    main()
