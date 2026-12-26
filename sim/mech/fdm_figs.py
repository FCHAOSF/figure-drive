#!/usr/bin/env python3
"""fdm_figs —— 报告用图（matplotlib，纯矢量 PNG）。"""
import csv
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, Polygon
import numpy as np

import fdm_params as P
import fdm_model as M
import fdm_check as C

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
FIG = os.path.abspath(os.path.join(HERE, "../../docs/mech/figs"))
os.makedirs(FIG, exist_ok=True)
plt.rcParams.update({"font.size": 8, "axes.grid": True, "grid.alpha": 0.25,
                     "figure.dpi": 160, "savefig.bbox": "tight",
                     "font.sans-serif": ["Noto Sans CJK SC", "DejaVu Sans"],
                     "axes.unicode_minus": False})
C_OR, C_BL, C_GR, C_RD = "#e67e22", "#2c5f8a", "#2e8b57", "#b03a3a"


def rd(name):
    with open(os.path.join(OUT, name), encoding="utf-8") as f:
        return list(csv.DictReader(f))


def fig_layout():
    """正视 + 侧视 布局图（含包络与关键尺寸）。"""
    fig, axs = plt.subplots(1, 2, figsize=(7.2, 4.4))
    q = C.home_q()
    q[6], q[11] = 6.0, -6.0
    parts, figs, frames, pts = C.scene(q, 25)
    for ax, proj, name in ((axs[0], (0, 2), "正视（+y 看）"), (axs[1], (1, 2), "侧视（+x 看）")):
        for o in parts:
            c = o.corners()
            xy = c[:, proj]
            from matplotlib.patches import Polygon as MplPoly
            hull = np.array([[xy[:, 0].min(), xy[:, 1].min()], [xy[:, 0].max(), xy[:, 1].min()],
                             [xy[:, 0].max(), xy[:, 1].max()], [xy[:, 0].min(), xy[:, 1].max()]])
            ax.add_patch(MplPoly(hull, closed=True, facecolor=o.color, edgecolor="#333",
                                 lw=0.3, alpha=0.85))
        for s in figs:
            ax.add_patch(Circle((s.c[proj[0]], s.c[proj[1]]), s.r, facecolor="#efe0cf",
                                edgecolor="#b09a86", lw=0.3, alpha=0.9))
        # 台面 / 底座 / 限高
        ax.plot([-118, 118], [0, 0], color=C_GR, lw=2.2, solid_capstyle="butt")
        ax.plot([-118, -118], [-2, 2], color=C_GR, lw=1)
        ax.plot([-200, 200], [-180, -180], color="#666", lw=1)
        ax.plot([-140, 140], [-180, -180], color=C_BL, lw=2.5)
        ax.plot([-200, 200], [-180 + 450, -180 + 450], color=C_RD, lw=1, ls=":")
        ax.annotate("450 限高", (150, -180 + 450), color=C_RD, fontsize=7, va="bottom")
        ax.annotate("台面盘 Ø236 / z=0", (62, 4), color=C_GR, fontsize=7)
        ax.annotate("桌面 400", (120, -196), color=C_BL, fontsize=7, ha="right")
        ax.set_aspect("equal")
        ax.set_xlim(-215, 215)
        ax.set_ylim(-205, 300)
        ax.set_title(name, fontsize=9)
        ax.set_xlabel("x / y [mm]")
        ax.set_ylabel("z [mm]")
    fig.suptitle("FD-R3 外骨骼机架 布局（25 槽位满配；台面高 180、整机高 405）", fontsize=9)
    fig.savefig(os.path.join(FIG, "fig1-layout.png"))
    plt.close(fig)


def fig_clearance():
    rows = rd("clearance-poses.csv")
    names = [r["姿态"] for r in rows]
    v = [float(r["最小间隙_mm"]) for r in rows]
    fig, ax = plt.subplots(figsize=(7.2, 2.6))
    cols = [C_GR if x >= 3 else (C_OR if x >= 1 else C_RD) for x in v]
    ax.barh(range(len(v)), v, color=cols)
    ax.set_yticks(range(len(v)))
    ax.set_yticklabels(names, fontsize=7)
    ax.axvline(3, color=C_GR, ls="--", lw=1)
    ax.axvline(1, color=C_OR, ls=":", lw=1)
    ax.axvline(0, color="#333", lw=0.8)
    for i, r in enumerate(rows):
        ax.text(max(v[i], 0) + 0.4, i, f'{v[i]:.1f} mm  {r["件A"]}/{r["件B"]}', va="center", fontsize=6)
    ax.set_xlabel("最小结构间隙 [mm]（绿 ≥3 通过；橙 1–3 贴线；红 <1 不可装）")
    ax.set_title("11 个姿态的最小间隙（含越界风险姿态 X01–X03）", fontsize=9)
    ax.set_xlim(min(-2, min(v) - 4), max(v) + 22)
    fig.savefig(os.path.join(FIG, "fig2-clearance-poses.png"))
    plt.close(fig)


def fig_torque():
    rows = rd("torque-budget-dance.csv")
    names = [f'{r["槽位"]} {r["关节"]}' for r in rows]
    dem = [float(r["需求_Nm"]) for r in rows]
    cap = [float(r["上限_Nm"]) for r in rows]
    mar = [float(r["安全余量×"]) for r in rows]
    fig, axs = plt.subplots(1, 2, figsize=(7.2, 3.6), gridspec_kw={"width_ratios": [1.5, 1]})
    y = np.arange(len(rows))
    axs[0].barh(y - 0.2, dem, height=0.38, color=C_OR, label="需求（重力+惯性+摩擦）")
    axs[0].barh(y + 0.2, cap, height=0.38, color=C_BL, alpha=0.55, label="安全上限")
    axs[0].set_yticks(y)
    axs[0].set_yticklabels(names, fontsize=5.6)
    axs[0].invert_yaxis()
    axs[0].set_xlabel("N·m")
    axs[0].legend(fontsize=6, loc="lower right")
    axs[0].set_title("24 轴力矩需求 vs 安全上限（dance 30 s 峰值）", fontsize=8)
    cols = [C_GR if m >= 1.5 else (C_OR if m >= 1.15 else C_RD) for m in mar]
    axs[1].barh(y, mar, color=cols)
    axs[1].axvline(1.15, color=C_OR, ls="--", lw=1)
    axs[1].axvline(1.0, color=C_RD, ls=":", lw=1)
    axs[1].set_yticks(y)
    axs[1].set_yticklabels([])
    axs[1].invert_yaxis()
    axs[1].set_xlabel("安全余量 ×")
    axs[1].set_title("余量（M 级 ≥1.15）", fontsize=8)
    for i, m in enumerate(mar):
        axs[1].text(m + 0.03, i, f"{m:.2f}", va="center", fontsize=5.6)
    fig.savefig(os.path.join(FIG, "fig3-torque.png"))
    plt.close(fig)


def fig_envelope():
    """包络极坐标图：各姿态的最大半径 + 400×400 限。"""
    fig, ax = plt.subplots(figsize=(4.0, 4.0), subplot_kw={"projection": "polar"})
    th = np.linspace(0, 2 * np.pi, 200)
    ax.plot(th, np.full_like(th, 200), color=C_RD, lw=1.2, ls="--", label="400×400 限（r=200）")
    ax.plot(th, np.full_like(th, 185.6), color=C_BL, lw=1.0, label="底座四角 R30（r=185.6）")
    ax.plot(th, np.full_like(th, 118), color=C_GR, lw=1.0, ls=":", label="台面 Ø236")
    r = 100.0
    q = C.merge({"sh_R_pitch": 90, "sh_R_roll": -45, "elbow_R": 120})
    parts, figs, frames, pts = C.scene(q, 25)
    rmax = 0
    for o in parts:
        c = o.corners()
        rmax = max(rmax, float(np.hypot(c[:, 0], c[:, 1]).max()))
    ax.plot(th, np.full_like(th, rmax), color=C_OR, lw=1.4, label=f"手臂伸出 r={rmax:.0f}")
    ax.set_ylim(0, 225)
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, -0.24), fontsize=6, ncol=2)
    ax.set_title("水平包络（任意自转角）", fontsize=9, pad=12)
    fig.savefig(os.path.join(FIG, "fig4-envelope.png"))
    plt.close(fig)


def fig_carriage():
    rows = rd("pelvis-carriage.csv")
    k = [float(r["膝角_deg"]) for r in rows]
    z = [float(r["骨盆高_mm"]) for r in rows]
    fig, ax = plt.subplots(figsize=(4.6, 2.8))
    ax.plot(k, z, "o-", color=C_BL, label="骨盆高（由脚底反解）")
    ax.axhspan(min(z), min(z) + 45, color=C_GR, alpha=0.12, label="滑台行程 45 mm")
    ax2 = ax.twinx()
    ax2.plot(k, [100 - (zz - z[0]) / 43.5 * 100 for zz in z], "--", color=C_OR, lw=1)
    ax2.set_ylabel("行程占用 %", color=C_OR, fontsize=7)
    ax.set_xlabel("膝屈角 [°]（髋=膝/2、踝=膝−髋）")
    ax.set_ylabel("骨盆高 [mm]")
    ax.set_title("髋配平约束下的骨盆滑台行程", fontsize=9)
    ax.legend(fontsize=6, loc="lower left")
    fig.savefig(os.path.join(FIG, "fig5-carriage.png"))
    plt.close(fig)


def fig_masks():
    rows = rd("masks.csv")
    m = [int(r["档位"]) for r in rows]
    mass = [float(r["总质量_g"]) for r in rows]
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.4))
    axs[0].plot(m, mass, "o-", color=C_BL)
    axs[0].axhline(3900, color=C_RD, ls="--", lw=1)
    axs[0].set_title("整机质量 [g] vs 3.9 kg 上限", fontsize=8)
    axs[1].plot(m, [float(r["最小间隙_mm"]) for r in rows], "o-", color=C_GR)
    axs[1].axhline(3, color=C_GR, ls="--", lw=1)
    axs[1].set_title("默认位最小间隙 [mm]", fontsize=8)
    axs[2].plot(m, [float(r["整机高_mm"]) for r in rows], "o-", color=C_OR)
    axs[2].axhline(450, color=C_RD, ls="--", lw=1)
    axs[2].set_title("整机高 [mm] vs 450 上限", fontsize=8)
    for ax in axs:
        ax.set_xticks(m)
        ax.set_xlabel("裁剪档位（槽位数）")
    fig.suptitle("四档裁剪（13 ⊂ 15 ⊂ 21 ⊂ 25）共用同一套零件：只降级、不重标定", fontsize=9)
    fig.savefig(os.path.join(FIG, "fig6-masks.png"))
    plt.close(fig)


def fig_bus():
    rows = rd("bus-channels.csv")
    names = [r["分区"] for r in rows]
    fill = [float(r["填充率_%"]) for r in rows]
    fig, ax = plt.subplots(figsize=(4.6, 2.6))
    cols = [C_GR if f < 40 else C_RD for f in fill]
    ax.barh(range(len(fill)), fill, color=cols)
    ax.axvline(40, color=C_RD, ls="--", lw=1)
    ax.set_yticks(range(len(names)))
    ax.set_yticklabels(names, fontsize=7)
    ax.invert_yaxis()
    for i, r in enumerate(rows):
        ax.text(fill[i] + 0.6, i, f'{r["线数"]} 线 / {r["通道_mm"]}', va="center", fontsize=6)
    ax.set_xlabel("线束截面填充率 [%]（≤40% 可穿）")
    ax.set_title("七分区总线通道占用 + 跨转台单条 2 节点总线", fontsize=8)
    fig.savefig(os.path.join(FIG, "fig7-bus.png"))
    plt.close(fig)


def fig_stability():
    fig, ax = plt.subplots(figsize=(4.0, 3.6))
    q = C.home_q()
    q[6], q[11] = 6.0, -6.0
    items = __import__("fdm_dyn").mass_items(q, 25)
    com, ms = __import__("fdm_dyn").com(items)
    f, pts = M.fk(q, platform_z=0.0)
    poly = []
    for s in ("L", "R"):
        for p in pts["sole_" + s]:
            poly.append((p[0], p[1]))
    from fdm_geom import convex_hull2
    hull = np.array(convex_hull2(poly))
    ax.add_patch(Polygon(hull, closed=True, fill=True, color=C_GR, alpha=0.18))
    ax.plot(hull[:, 0], hull[:, 1], color=C_GR, lw=1.2)
    ax.add_patch(Circle((0, 0), 118, fill=False, ec="#999", ls="--", lw=1))
    ax.plot(com[0], com[1], "x", color=C_RD, ms=9, mew=2, label=f"CoM ({com[0]:.1f}, {com[1]:.1f})")
    ax.plot(0, 0, "+", color="#333", ms=8)
    ax.set_aspect("equal")
    ax.set_xlim(-130, 130)
    ax.set_ylim(-130, 130)
    ax.set_xlabel("x [mm]")
    ax.set_ylabel("y [mm]")
    ax.set_title(f"双足支撑多边形（面积 {__import__('fdm_geom').poly_area(hull.tolist()):.0f} mm²）\n"
                 f"CoM 裕度 {__import__('fdm_geom').point_poly_margin(com[:2], hull.tolist()):.1f} mm", fontsize=8)
    ax.legend(fontsize=6, loc="upper right")
    fig.savefig(os.path.join(FIG, "fig8-stability.png"))
    plt.close(fig)


def fig_tradeoff():
    """两个开放项的取舍曲线：肩 pitch 上限 vs 结构代价。"""
    fig, ax = plt.subplots(figsize=(4.8, 2.8))
    opts = ["当前（SCS15+3 轴串列）", "肩 pod 前伸 56 mm", "SCS0009+2 段式", "手办放大到 260 mm"]
    reach = [92, 150, 150, 150]
    width = [114, 114, 96, 140]
    ax.scatter(reach, width, s=60, c=[C_RD, C_OR, C_GR, C_BL])
    for i, o in enumerate(opts):
        ax.annotate(o, (reach[i] + 1.5, width[i] + 1.5), fontsize=6)
    ax.set_xlabel("肩 pitch 可达行程 [°]")
    ax.set_ylabel("肩部总宽 [mm]")
    ax.set_xlim(80, 165)
    ax.set_ylim(85, 155)
    ax.set_title("开放项 ①：肩部 3 轴在 1/10 尺度的取舍", fontsize=8)
    fig.savefig(os.path.join(FIG, "fig9-tradeoff.png"))
    plt.close(fig)


if __name__ == "__main__":
    fig_layout()
    fig_clearance()
    fig_torque()
    fig_envelope()
    fig_carriage()
    fig_masks()
    fig_bus()
    fig_stability()
    fig_tradeoff()
    print("figs ->", FIG, len(os.listdir(FIG)))
