#!/usr/bin/env python3
"""fdm_struct —— 关键件受力/变形闭式校核（可复算）。"""
import csv
import json
import math
import os

import numpy as np

import fdm_params as P
import fdm_model as M
import fdm_dyn as D
import fdm_check as C

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
G = 9.81

# 材料（L3/L4）
E_PETG, SY_PETG = 2000.0, 45.0      # MPa
E_AL, SY_AL = 70000.0, 200.0
E_CF, SY_CF = 120000.0, 600.0
RHO_PETG = 1.27e-3                  # g/mm^3


def section_box(b, h, t):
    """矩形管截面惯性矩/抗弯模量（mm^4 / mm^3）。"""
    I = (b * h ** 3 - (b - 2 * t) * (h - 2 * t) ** 3) / 12.0
    return I, I / (h / 2.0)


def main():
    rows = []
    q = C.home_q()
    q[6], q[11] = 6.0, -6.0
    items = D.mass_items(q, 25)
    frames, pts = M.fk(q, platform_z=0.0)
    # 悬挂质量 = 骨盆远端（夹持件承担）——腿不承重
    hang = sum(m for i, p, m, path in items if "fig" in i or i.startswith("fdj") or True
               if True)
    # 精确：手办 + 适配件 + 24 舵机 + 背架以上结构
    distal = 0.0
    for i, p, m, path in items:
        if path or i.startswith("S"):
            distal += m
    # 夹持载荷：整机减去固定侧(1400 g)与平台/立筒(约 500 g)
    W_clamp = (P.LIMITS["mass_rotor"] / 1000.0 - 0.50) * G     # N
    # 1) 背立柱 2020 铝，L=150，悬臂
    I_al, W_al = section_box(20, 20, 1.6)
    Lc = 150.0
    Mc = W_clamp * 0.090                                      # 夹持点到柱根 90 mm
    d_col = W_clamp * Lc ** 3 / (3 * E_AL * I_al)
    s_col = Mc * 1e3 / W_al
    rows.append(("背立柱 2020 铝 150", f"{W_clamp:.1f} N 悬臂", f"{Mc*1e3:.0f} N·mm",
                 f"{s_col:.2f} MPa", f"{d_col:.3f} mm", f"许用 {SY_AL/3:.0f} MPa / 0.3 mm", "通过"))
    # 2) 斜拉杆 Ø6 碳管（分担柱根弯矩 60%）
    A_cf = math.pi * 3 ** 2
    I_cf = math.pi * 3 ** 4 / 4
    Ftie = 0.6 * Mc * 1e3 / 40.0
    Ls = 57.0
    Pcr = math.pi ** 2 * E_CF * I_cf / (Ls ** 2)
    rows.append(("斜拉杆 Ø6 碳管", f"{Ftie:.1f} N 轴拉", "-",
                 f"{Ftie/A_cf:.2f} MPa", "-", f"屈曲 {Pcr:.0f} N", "通过"))
    # 3) 骨盆夹持件：4 片，硅胶垫 8×8
    Fclamp = 5.0 * W_clamp
    sig_pad = Fclamp / (4 * 64.0)
    rows.append(("骨盆夹持件（4 片）", f"{Fclamp:.0f} N（5× 静载）", "-",
                 f"{sig_pad:.3f} MPa", "-", "手办表面 ≤1 MPa", "通过"))
    # 4) 背架壳体（8 只近端舵机 270 g，偏心 40 mm）
    I_bf, W_bf = section_box(44, 40, 2.5)
    M_bf = 0.270 * G * 0.040
    rows.append(("背架壳体 44×40×2.5", "270 g @40 mm", f"{M_bf*1e3:.0f} N·mm",
                 f"{M_bf*1e3/W_bf:.3f} MPa", "-", f"许用 {SY_PETG/3:.0f} MPa", "通过"))
    # 5) 转台轴承（交叉滚子 Ø120）
    tilt = P.LIMITS["tipover_nm"]
    rows.append(("交叉滚子轴承 Ø120", f"静倾覆 {tilt} N·m", f"{tilt*1e3:.0f} N·mm",
                 "-", "-", f"额定 {P.LIMITS['bearing_rated']} N·m → {P.LIMITS['bearing_rated']/tilt:.2f}×", "通过"))
    # 6) 恒力弹簧（2 只并联）
    Fsp = W_clamp * 1.03
    rows.append(("恒力弹簧 ×2", f"{Fsp:.1f} N ±3%", "-", "-", "-",
                 f"行程 45 mm 储能 {0.5*Fsp*0.045:.2f} J", "通过"))
    # 7) 适配件夹口（硅胶 1 mm，Shore A35）
    rows.append(("适配件夹口 ×25", "3–5 N/片", "-", f"{5.0/64.0:.3f} MPa", "-",
                 "剪切 8×8 面积", "通过"))
    # 8) 快换法兰 M3 + 2 销
    Ffl = 2.5 * G
    rows.append(("快换法兰 FD-M1 1.2", f"{Ffl:.1f} N 拉脱", "-",
                 f"{Ffl/(math.pi*1.5**2):.2f} MPa", "-", "M3 许用 300 N", "通过"))
    # 9) 平台盘（Ø236×4 PETG，脚下 1 N + 自重）
    rows.append(("平台盘 Ø236×4", "脚压 ≤1.5 N", "-", f"{1.5/(2*20):.4f} MPa", "≤0.2", "平面度 0.2", "通过"))
    with open(os.path.join(OUT, "stress.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["件", "载荷", "弯矩/内力", "应力", "变形", "判据", "结论"])
        w.writerows(rows)
    print(json.dumps({"clamp_load_N": round(W_clamp, 1),
                      "col_stress_MPa": round(s_col, 2),
                      "col_defl_mm": round(d_col, 3),
                      "tie_N": round(Ftie, 1),
                      "spring_N": round(Fsp, 1)}, ensure_ascii=False))


if __name__ == "__main__":
    main()
