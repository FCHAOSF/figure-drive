#!/usr/bin/env python3
"""fd3_draw —— R3 图元：3D 火柴人 / 转台 / 立柱 / 支撑多边形 / 俯视图。

只做绘制，不含模型；被 fd3_pose / fd3_dance / fd3_track 共用。
"""
import math

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon

from fd3_core import use_cjk

C_TORSO = "#2b3a55"
C_ARM = "#3d5a80"
C_LEG = "#8d5b4c"
C_HEAD = "#c9a227"
C_COM = "#d1495b"
C_HULL = "#66a182"
C_PLAT = "#9aa5b1"


def setup():
    use_cjk()
    matplotlib.rcParams["figure.dpi"] = 110
    matplotlib.rcParams["savefig.bbox"] = "tight"


def fig3d(nrows=1, ncols=1, size=(4.2, 4.6)):
    fig = plt.figure(figsize=(size[0] * ncols, size[1] * nrows))
    axes = []
    for i in range(nrows * ncols):
        ax = fig.add_subplot(nrows, ncols, i + 1, projection="3d")
        axes.append(ax)
    return fig, axes


def _seg(ax, a, b, color, lw=2.0, alpha=1.0, ls="-"):
    ax.plot([a[0], b[0]], [a[1], b[1]], [a[2], b[2]], color=color, lw=lw,
            alpha=alpha, linestyle=ls, solid_capstyle="round")


def _ring(ax, c, r, axis="z", n=28, color=C_PLAT, lw=1.0, alpha=1.0, ls="-"):
    xs, ys, zs = [], [], []
    for i in range(n + 1):
        t = 2 * math.pi * i / n
        if axis == "z":
            xs.append(c[0] + r * math.cos(t)); ys.append(c[1] + r * math.sin(t)); zs.append(c[2])
        elif axis == "x":
            xs.append(c[0]); ys.append(c[1] + r * math.cos(t)); zs.append(c[2] + r * math.sin(t))
        else:
            xs.append(c[0] + r * math.cos(t)); ys.append(c[1]); zs.append(c[2] + r * math.sin(t))
    ax.plot(xs, ys, zs, color=color, lw=lw, alpha=alpha, linestyle=ls)


def draw_platform(ax, fig, alpha=0.55):
    z = fig["pelvis_to_platform_mm"] * -1.0
    _ring(ax, [0, 0, z], fig["platform_r_mm"], color=C_PLAT, lw=1.1, alpha=alpha)
    _ring(ax, [0, 0, z], fig["platform_r_mm"] - 8, color=C_PLAT, lw=0.7, alpha=alpha * 0.7, ls="--")
    _ring(ax, [0, 0, z + fig["platform_rim_mm"]],
          fig["platform_r_mm"] - fig["platform_rim_mm"], color=C_PLAT, lw=0.8, alpha=alpha * 0.8)


def draw_column(ax, fig, alpha=0.5):
    z = fig["pelvis_to_platform_mm"] * -1.0
    c = [0.0, fig["column_y_mm"], 0.0]
    r = fig["column_r_mm"]
    _ring(ax, [c[0], c[1], z], r, color="#6b705c", lw=0.8, alpha=alpha)
    _ring(ax, [c[0], c[1], z + 70], r, color="#6b705c", lw=0.8, alpha=alpha)
    for i in range(6):
        t = 2 * math.pi * i / 6
        ax.plot([c[0] + r * math.cos(t)] * 2, [c[1] + r * math.sin(t)] * 2, [z, z + 70],
                color="#6b705c", lw=0.6, alpha=alpha * 0.8)


def draw_figure(ax, k, show_com=True, lw=2.4, alpha=1.0, head_alpha=0.28):
    _seg(ax, k["pelvis"], k["neck"], C_TORSO, lw=3.4, alpha=alpha)
    _seg(ax, k["neck"], k["head_c"], C_HEAD, lw=2.0, alpha=alpha)
    r = k["head_r"]
    _ring(ax, k["head_c"], r, axis="x", color=C_HEAD, lw=1.0, alpha=alpha)
    _ring(ax, k["head_c"], r, axis="y", color=C_HEAD, lw=1.0, alpha=alpha)
    _ring(ax, k["head_c"], r, axis="z", color=C_HEAD, lw=0.8, alpha=alpha, ls=":")
    for s in ("L", "R"):
        _seg(ax, k["neck"], k["S_" + s], C_ARM, lw=2.2, alpha=alpha)
        _seg(ax, k["S_" + s], k["E_" + s], C_ARM, lw=2.6, alpha=alpha)
        _seg(ax, k["E_" + s], k["W_" + s], C_ARM, lw=2.2, alpha=alpha)
        _seg(ax, k["W_" + s], k["H_" + s], C_ARM, lw=1.6, alpha=alpha)
        ax.scatter([k["H_" + s][0]], [k["H_" + s][1]], [k["H_" + s][2]], s=14,
                   color=C_ARM, alpha=alpha, depthshade=False)
        _seg(ax, k["hip_" + s], k["K_" + s], C_LEG, lw=2.8, alpha=alpha)
        _seg(ax, k["K_" + s], k["A_" + s], C_LEG, lw=2.4, alpha=alpha)
        _seg(ax, k["A_" + s], k["toe_" + s], C_LEG, lw=2.0, alpha=alpha)
        _seg(ax, k["heel_" + s], k["toe_" + s], C_LEG, lw=2.6, alpha=alpha)
        ax.scatter([k["A_" + s][0]], [k["A_" + s][1]], [k["A_" + s][2]], s=10,
                   color=C_LEG, alpha=alpha, depthshade=False)
    # 骨盆小方块
    p = k["pelvis"]
    ax.scatter([p[0]], [p[1]], [p[2]], s=42, marker="s", color=C_TORSO, alpha=alpha, depthshade=False)
    if show_com and "com" in k:
        c = k["com"]
        ax.scatter([c[0]], [c[1]], [c[2]], s=46, color=C_COM, marker="o", alpha=0.95, depthshade=False)
        ax.plot([c[0], c[0]], [c[1], c[1]], [c[2], k["pelvis_dz"] - 100.0], color=C_COM,
                lw=0.9, ls="--", alpha=0.8)


def draw_hull(ax, st, fig, color=C_HULL, alpha=0.35):
    z = fig["pelvis_to_platform_mm"] * -1.0 + 0.6
    hull = st.get("hull") or []
    if len(hull) < 3:
        return
    xs = [p[0] for p in hull] + [hull[0][0]]
    ys = [p[1] for p in hull] + [hull[0][1]]
    ax.plot(xs, ys, [z] * len(xs), color=color, lw=1.4, alpha=0.9)
    # 用半透明三角形扇填充
    for i in range(1, len(hull) - 1):
        tri = [hull[0], hull[i], hull[i + 1]]
        ax.plot([p[0] for p in tri] + [hull[0][0]], [p[1] for p in tri] + [hull[0][1]],
                [z] * 4, color=color, lw=0.5, alpha=alpha)


def style3d(ax, fig, title="", zoom=1.0, elev=16, azim=-58):
    r = fig["platform_r_mm"] / zoom
    ax.set_xlim(-r, r)
    ax.set_ylim(-r, r)
    ax.set_zlim(-fig["pelvis_to_platform_mm"] - 10, 130)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    if title:
        ax.set_title(title, fontsize=9, pad=-4)


def topdown(ax, k, st, fig, title="", show_com=True):
    z = fig["pelvis_to_platform_mm"] * -1.0
    ax.add_patch(Circle((0, 0), fig["platform_r_mm"], fill=False, ec=C_PLAT, lw=1.0))
    ax.add_patch(Circle((0, fig["column_y_mm"]), fig["column_r_mm"], fill=False,
                        ec="#6b705c", lw=1.0, ls="--"))
    for s, c in (("L", "#c97b63"), ("R", "#7b9cc9")):
        sole = k["sole_" + s]
        pts = [(sole[0][0], sole[0][1]), (sole[1][0], sole[1][1]),
               (sole[3][0], sole[3][1]), (sole[2][0], sole[2][1])]
        ax.add_patch(Polygon(pts, closed=True, fc=c, ec=c, alpha=0.35, lw=1.2))
        ax.text(sum(p[0] for p in pts) / 4, sum(p[1] for p in pts) / 4, s,
                fontsize=7, ha="center", va="center", color="#333")
    hull = st.get("hull") or []
    if len(hull) >= 3:
        ax.add_patch(Polygon(hull, closed=True, fc=C_HULL, ec=C_HULL, alpha=0.30, lw=1.2))
    if show_com:
        c = st["com"]
        ax.plot([c[0]], [c[1]], "o", color=C_COM, ms=6)
        ax.plot([st["com_eff"][0]], [st["com_eff"][1]], "+", color=C_COM, ms=8, mew=1.2)
        ax.plot([c[0], st["com_eff"][0]], [c[1], st["com_eff"][1]], "-", color=C_COM, lw=0.8, alpha=0.6)
    ax.set_xlim(-130, 130)
    ax.set_ylim(-130, 130)
    ax.set_aspect("equal")
    ax.grid(alpha=0.15, lw=0.5)
    ax.axhline(0, color="#bbb", lw=0.5)
    ax.axvline(0, color="#bbb", lw=0.5)
    ax.set_xlabel("x (右+)", fontsize=7)
    ax.set_ylabel("y (前+)", fontsize=7)
    ax.tick_params(labelsize=6)
    if title:
        ax.set_title(title, fontsize=9)
    del z
