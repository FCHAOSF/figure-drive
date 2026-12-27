#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""FD-DEVPLAN 夹具复算入口（顺位 1 · figma 早濑优香 F15）

一条命令重算 fixture-f15.md 里的全部数字，并写出 fixture-checks.csv。
所有输入集中在 §1 的 IN / G 两个字典，正文不出现第二份手抄数字。

口径：mm / N / N·mm / MPa / g。证据等级 L1 实测 / L2 计算 / L3 规格书 / L4 估算。
用法：python3 calc-fixture.py
"""

import csv
import math
import os

# ---------------------------------------------------------------- §1 输入
IN = {
    # 手办（市场报告 F15，置信度 A；重量为 L4 推断 60–90 g，取中值）
    "H": 145.0,            # 全高 mm（官方）
    "m": 75.0,             # 质量 g
    "g": 9.81,
    "kd": 2.0,             # 动态系数（舞蹈/自转工况，L4）
    # 背孔（figma 标准 3 mm 支架孔；孔径公差与孔深为假设 H-1/H-2，必须实测）
    "D_hole": 3.00,
    "tol_hole": 0.05,
    "d_hole": 5.00,        # 孔深 mm（假设 H-2）
    # 插头
    "D_core": 2.55,        # 芯外径（自由态）
    "delta_lock": 0.10,    # 锁定位径向过盈（直径方向，设计点 B 档）
    "t_sleeve": 0.225,     # 硅胶套壁厚
    "L_contact": 4.60,     # 孔内有效接触长度（孔深 5.0 − 0.4 导角）
    "w_lobe": 2.50,        # 单瓣弧宽
    "n_lobe": 3,
    "mu_lo": 0.40, "mu_nom": 0.60, "mu_hi": 1.00,
    "F_ret_lo": 8.0, "F_ret_hi": 15.0,
    # 贴合面
    "D_pad_o": 18.0, "D_pad_i": 8.0,
    "t_pad": 1.0,
    "E_sil": 2.2,          # Shore A50 硅胶弹性模量 MPa
    "E_sil_c": 1.8,        # 薄层受压约束模量修正系数
    # 材料与判据
    "E_petg": 2000.0,      # 打印件弹性模量 MPa
    "sb_petg": 45.0,       # 打印件抗弯强度 MPa
    "tau_abs": 20.0,       # ABS 剪切强度 MPa
    "tau_petg": 25.0,      # PETG 剪切强度 MPa
    "p_paint": 1.0,        # 涂装面无压痕限值 MPa（沿用 FD-R3 stress.csv）
    "p_bare": 3.0,         # 无漆孔壁局部承压限值 MPa
}

# 几何与工况（假设均带编号，实测后回写）
G = {
    "y_com": 18.0,         # CoM 距背板外表面 mm（假设 H-3）
    "z_peg": 0.62,         # 背孔中心高 / 全高（假设 H-4）
    "z_com": 0.55,         # CoM 高 / 全高（假设 H-3）
    "l_eff": 2.0,          # 插头根部有效悬臂 mm（保守）
    "t_back": 1.2,         # 背板壁厚 mm（假设 H-5）
    "x_arm": 7.0,          # 腰托垫 x 向力臂 mm
    "F_cradle": 4.0,       # 腰托单点接触力设计值 N（S1 上限 5 N）
    "M_roll_req": 10.0,    # 抗滚转需求 N·mm（L4）
    "m_mount": 15.7,       # 夹具三件套实重 g（bom-fixture-f15.csv 累加）
    "F_flange": 24.5,      # FD-M1 1.2 实测拉脱 N
    "F_tether": 90.0,      # Ø0.8 Dyneema 破断 N
    "creep": 0.02,         # 8 h 硅胶压缩蠕变 mm（2% × 1 mm）
    "arm_drift": 10.0,     # 蠕变换算力臂 mm
    "gate_drift": 0.30,    # 8 h 头部漂移判据 mm
}


def main():
    H, m, g, kd = IN["H"], IN["m"], IN["g"], IN["kd"]
    W = m / 1000.0 * g
    z_peg = G["z_peg"] * H
    z_com = G["z_com"] * H

    # 1 载荷
    Mc = W * G["y_com"]
    Md = Mc * kd
    V_peg = W * kd

    # 2 贴合面压力
    A_pad = math.pi / 4 * (IN["D_pad_o"] ** 2 - IN["D_pad_i"] ** 2)
    I_pad = math.pi / 64 * (IN["D_pad_o"] ** 4 - IN["D_pad_i"] ** 4)
    Wp = I_pad / (IN["D_pad_o"] / 2)
    F_ret_nom = 0.5 * (IN["F_ret_lo"] + IN["F_ret_hi"])
    p_pre = F_ret_nom / A_pad
    p_M = Md / Wp
    p_max, p_min = p_pre + p_M, p_pre - p_M

    # 3 刚度分配 → 插头根部弯矩
    k_pad = IN["E_sil"] / IN["t_pad"] * I_pad
    I_peg = math.pi * IN["D_core"] ** 4 / 64 * 0.70      # 三瓣开槽折减 30%
    k_peg = 3 * IN["E_petg"] * I_peg / G["l_eff"]
    share = k_pad / (k_pad + k_peg)
    M_peg = Md * (1 - share)
    sig_peg = M_peg * (IN["D_core"] / 2) / I_peg

    # 4 保持力（过盈 → 径向合力 → 摩擦）
    A_c = IN["n_lobe"] * IN["w_lobe"] * IN["L_contact"]
    strain = IN["delta_lock"] / 2 / IN["t_sleeve"]
    N_b = IN["E_sil"] * strain * A_c
    N_hi = N_b * IN["E_sil_c"]
    N_mid = 0.5 * (N_b + N_hi)
    F_model = (N_b * IN["mu_nom"], N_hi * IN["mu_hi"])
    # 可标定范围：凸轮 3 刻度 0.05/0.10/0.15 mm × μ 0.4~1.0
    tunable = []
    for dl in (0.05, 0.10, 0.15):
        n1 = IN["E_sil"] * (dl / 2 / IN["t_sleeve"]) * A_c
        n2 = n1 * IN["E_sil_c"]
        tunable.append((n1 * IN["mu_lo"], n2 * IN["mu_hi"]))
    t_lo = min(t[0] for t in tunable)
    t_hi = max(t[1] for t in tunable)
    od_lock = IN["D_core"] + 2 * IN["t_sleeve"] + IN["delta_lock"]
    od_rel = IN["D_core"] + 2 * IN["t_sleeve"]

    # 5 强度能力
    p_hole = N_mid / A_c
    A_tear = math.pi * IN["D_hole"] * G["t_back"]
    F_tear = IN["tau_abs"] * A_tear
    F_shear_peg = IN["tau_petg"] * math.pi / 4 * IN["D_core"] ** 2

    # 6 腰托 / 法兰 / 保险绳 / 漂移
    M_roll_cap = 2 * G["F_cradle"] * G["x_arm"]
    F_flange = (m + G["m_mount"]) / 1000 * g * kd
    drift_ang = math.degrees(G["creep"] / G["arm_drift"])
    drift_mm = math.radians(drift_ang) * (H - z_peg)

    rows = [
        ["C1", "贴合面峰值压力", p_max, IN["p_paint"], "MPa", "涂装面 ≤1 MPa"],
        ["C2", "贴合面谷值压力", p_min, 0.0, "MPa", ">0 → 8 h 全程贴合不脱开"],
        ["C3", "插头根部弯曲应力", sig_peg, IN["sb_petg"], "MPa", "PETG 打印件 45 MPa"],
        ["C4", "孔壁局部承压", p_hole, IN["p_bare"], "MPa", "无漆孔壁 ≤3 MPa"],
        ["C5a", "背板抗撕（满环）", IN["F_ret_hi"], F_tear, "N", "15 N 上限 vs Ø3×1.2 环"],
        ["C5b", "背板抗撕（折减 1/3）", IN["F_ret_hi"], F_tear / 3, "N", "空心壳保守值，R-SAF-09 ≥5×"],
        ["C6", "插头抗剪", V_peg, F_shear_peg, "N", "动态竖向剪切"],
        ["C7", "腰托抗滚转", G["M_roll_req"], M_roll_cap, "N·mm", "2 垫 × 4 N × 7 mm"],
        ["C8", "FD-M1 快换法兰拉脱", F_flange, G["F_flange"], "N", "v3 实测 24.5 N"],
        ["C9", "二次保险绳", F_flange, G["F_tether"], "N", "R-SAF-09 兜底"],
        ["C10", "8 h 头部漂移", drift_mm, G["gate_drift"], "mm", "蠕变 0.02 mm 换算"],
    ]

    print("=" * 80)
    print("FD-DEVPLAN · 顺位 1  figma 早濑优香（F15）夹具复算")
    print("=" * 80)
    print(f"全高 {H:.0f} mm / 质量 {m:.0f} g / W = {W:.3f} N / 动态系数 {kd:.1f}")
    print(f"背孔中心高 {z_peg:.1f} mm（假设 H-4）/ CoM 高 {z_com:.1f} mm（假设 H-3）")
    print(f"静态倾覆矩 {Mc:.2f} N·mm → 动态 {Md:.2f} N·mm；插头竖向剪切 {V_peg:.2f} N")
    print("-" * 80)
    print(f"贴合面 Ø{IN['D_pad_o']:.0f}/Ø{IN['D_pad_i']:.0f}：面积 {A_pad:.1f} mm²，"
          f"截面模量 {Wp:.1f} mm³")
    print(f"  预紧项 {p_pre:.3f} + 弯矩项 {p_M:.3f} = 峰值 {p_max:.3f} MPa，"
          f"谷值 {p_min:.3f} MPa（>0 全程贴合）")
    print(f"  刚度分配：贴合面承担 {100*share:.1f}%，插头根部 {M_peg:.2f} N·mm → "
          f"σ {sig_peg:.2f} MPa")
    print("-" * 80)
    print(f"插头：自由外径 {od_rel:.2f}，锁位 {od_lock:.2f}，孔 Ø{IN['D_hole']:.2f}"
          f"±{IN['tol_hole']:.2f}，过盈 {IN['delta_lock']:.2f}")
    print(f"  硅胶压缩应变 {100*strain:.1f}%，接触面积 {A_c:.1f} mm²")
    print(f"  径向合力 N = {N_b:.1f} ~ {N_hi:.1f} N（{N_mid:.1f} N 中值），"
          f"孔壁压力 {p_hole:.2f} MPa")
    print(f"  拔出力模型 F = {F_model[0]:.1f} ~ {F_model[1]:.1f} N（μ {IN['mu_nom']}~{IN['mu_hi']}）")
    print(f"  可标定范围（凸轮 0.05/0.10/0.15 × μ {IN['mu_lo']}~{IN['mu_hi']}）= "
          f"{t_lo:.1f} ~ {t_hi:.1f} N，覆盖目标 8~15 N")
    for i, (a, b) in enumerate(tunable, 1):
        print(f"    刻度 {i}：{a:.1f} ~ {b:.1f} N")
    print("-" * 80)
    print(f"背板抗撕 {F_tear:.1f} N（满环）/ {F_tear/3:.1f} N（折减）→ 对 15 N = "
          f"{F_tear/IN['F_ret_hi']:.1f}× / {F_tear/3/IN['F_ret_hi']:.1f}×")
    print(f"插头抗剪 {F_shear_peg:.1f} N → {F_shear_peg/V_peg:.1f}×")
    print(f"腰托抗滚转 {M_roll_cap:.0f} N·mm → {M_roll_cap/G['M_roll_req']:.1f}×")
    print(f"快换法兰 {G['F_flange']} N / {F_flange:.2f} N = {G['F_flange']/F_flange:.1f}×")
    print(f"保险绳 {G['F_tether']} N / {F_flange:.2f} N = {G['F_tether']/F_flange:.1f}×")
    print(f"8 h 蠕变 {G['creep']:.2f} mm → 头部漂移 {drift_mm:.2f} mm（判据 {G['gate_drift']}）")
    print("-" * 80)
    print(f"{'代号':<5}{'校核项':<18}{'需求':>9}{'能力':>9}{'单位':>6}{'SF':>7}  判据")
    for c, n, req, cap, u, note in rows:
        sf = f"{cap/req:.1f}" if (req and cap) else "—"
        print(f"{c:<5}{n:<18}{req:>9.3f}{cap:>9.3f}{u:>6}{sf:>7}  {note}")

    outp = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fixture-checks.csv")
    with open(outp, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["代号", "校核项", "需求_载荷", "能力_上限", "单位", "安全系数", "判据"])
        for c, n, req, cap, u, note in rows:
            sf = f"{cap/req:.2f}" if (req and cap) else "—"
            w.writerow([c, n, f"{req:.3f}", f"{cap:.3f}", u, sf, note])
    print(f"\n→ {outp}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
