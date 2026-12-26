"""生成接线/拓扑图（diagrams/*.png + *.svg）"""
import json, os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle, Circle, FancyArrowPatch
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DG = os.path.join(ROOT, "diagrams")
os.makedirs(DG, exist_ok=True)

plt.rcParams.update({
    "font.sans-serif": ["Noto Sans CJK SC"], "axes.unicode_minus": False,
    "font.size": 8.5, "figure.facecolor": "white",
})
C = dict(bus="#2F6FB5", ok="#2E9E5B", warn="#D98E04", bad="#C0392B",
         gray="#8A8F98", dark="#1F2933", light="#DCE4EC", acc="#7B4FA8",
         teal="#0F8B8D", pwr="#C0392B", sig="#2F6FB5")


def save(fig, name):
    fig.savefig(os.path.join(DG, name + ".png"), bbox_inches="tight")
    fig.savefig(os.path.join(DG, name + ".svg"), bbox_inches="tight")
    plt.close(fig)
    print("  diagrams/" + name)


def box(ax, x, y, w, h, text, fc="#FFFFFF", ec=None, fs=7.5, tc=None, lw=1.0, r=0.012):
    ec = ec or C["gray"]
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0.002,rounding_size={r}",
                                fc=fc, ec=ec, lw=lw))
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=fs,
            color=tc or C["dark"], linespacing=1.35)


# ------------------------------------------------------------------ 01 系统拓扑
def d01():
    fig, ax = plt.subplots(figsize=(10.2, 6.6))
    ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis("off")

    def wire(pts, color, lw=1.5, ls="-"):
        xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
        ax.plot(xs, ys, color=color, lw=lw, ls=ls, solid_capstyle="round", zorder=2)

    # 定子 / 转台 / 控制盒 / 枢纽 / 关节
    box(ax, 0.24, 0.05, 0.52, 0.085,
        "定子底盘 280×280 + 配重 1.4 kg   ·   第二转台（公转）机械+电气接口预留",
        fc="#F7F2E7", ec=C["warn"], fs=8)
    box(ax, 0.34, 0.185, 0.32, 0.075,
        "自转转台 J.BASE.YAW（STS3215）· Ø10 中空轴",
        fc="#FDECEC", ec=C["bad"], fs=7.6)
    box(ax, 0.355, 0.335, 0.29, 0.095,
        "控制盒 240×180×80\nESP32-S3 + RP2040（7 路 PIO 总线）\n配电板 7×eFuse + 储能 60 J",
        fc="#E8F0F8", ec=C["bus"], fs=7.2)
    box(ax, 0.365, 0.475, 0.27, 0.075,
        "躯干配线枢纽 TDB（7 路收发/终端 + 7 路 eFuse）", fc="#EAE4F2", ec=C["acc"], fs=7.2)

    box(ax, 0.395, 0.60, 0.21, 0.075,
        "躯干 3 轴（trunk）\nYAW / PITCH / ROLL  SCS15×3\n17 B / 170 µs", fc="#EEF6EE",
        ec=C["ok"], fs=7.0)
    box(ax, 0.40, 0.71, 0.20, 0.07, "头部 3 轴（head）\nSCS0009×3 · 17 B / 170 µs",
        fc="#EEF6EE", ec=C["ok"], fs=7.0)
    box(ax, 0.06, 0.60, 0.25, 0.155,
        "左臂 armL  6 轴\n肩 pitch/roll/yaw · 肘 · 腕 pitch/yaw\nSCS15×1 + SCS0009×5\n26 B / 260 µs",
        fc="#EEF6EE", ec=C["ok"], fs=7.0)
    box(ax, 0.69, 0.60, 0.25, 0.155,
        "右臂 armR  6 轴\n肩 pitch/roll/yaw · 肘 · 腕 pitch/yaw\nSCS15×1 + SCS0009×5\n26 B / 260 µs",
        fc="#EEF6EE", ec=C["ok"], fs=7.0)
    box(ax, 0.09, 0.355, 0.22, 0.095, "左腿 legL  3 轴\n髋/膝 SCS15 · 踝 SCS0009\n17 B / 170 µs",
        fc="#F2F8EE", ec=C["ok"], fs=7.0)
    box(ax, 0.69, 0.355, 0.22, 0.095, "右腿 legR  3 轴\n髋/膝 SCS15 · 踝 SCS0009\n17 B / 170 µs",
        fc="#F2F8EE", ec=C["ok"], fs=7.0)

    # 总线 A：控制盒 → TDB
    wire([(0.50, 0.43), (0.50, 0.475)], C["sig"], 2.0)
    ax.text(0.513, 0.452, "总线 A 主干 + 12 V 16 AWG", fontsize=6.6, color=C["sig"])

    # TDB → 躯干 / 头（左侧绕行）/ 双臂 / 双腿
    wire([(0.50, 0.55), (0.50, 0.60)], C["sig"], 1.6)
    wire([(0.375, 0.548), (0.34, 0.548), (0.34, 0.745), (0.40, 0.745)], C["sig"], 1.4)
    wire([(0.375, 0.52), (0.31, 0.52), (0.31, 0.68), (0.31, 0.68)], C["sig"], 1.4)
    wire([(0.185, 0.677), (0.185, 0.52), (0.365, 0.52)], C["sig"], 1.4)
    wire([(0.625, 0.52), (0.815, 0.52), (0.815, 0.60)], C["sig"], 1.4)
    wire([(0.385, 0.50), (0.20, 0.50), (0.20, 0.45)], C["sig"], 1.4)
    wire([(0.615, 0.50), (0.80, 0.50), (0.80, 0.45)], C["sig"], 1.4)

    # 总线 B：控制盒 → 转台（跨转台）
    wire([(0.355, 0.38), (0.30, 0.38), (0.30, 0.26), (0.36, 0.26)], C["bad"], 1.6, "--")
    ax.text(0.145, 0.245, "总线 B（2 节点）+ 12V/GND/SIG\n经 Ø10 中空轴回环（8 线）",
            fontsize=6.4, color=C["bad"], ha="left")
    ax.text(0.685, 0.245, "唯一跨转台的分区", fontsize=7, color=C["bad"], ha="left",
            bbox=dict(fc="#FDECEC", ec=C["bad"], lw=0.6))

    ax.text(0.375, 0.165, "14 B / 140 µs", fontsize=6.2, color=C["gray"])

    ax.text(0.02, 0.965, "FigureDrive 25 轴 · 七分区总线拓扑（1 Mbps / 100 Hz / 单 tick 并行下发）",
            fontsize=11.5, fontweight="bold", color=C["dark"])
    ax.text(0.02, 0.925,
            "24 个手办关节 + 1 个底座自转；第 26 槽（公转）在定子侧预留总线槽位与 3 线支路",
            fontsize=8, color=C["gray"])
    ax.add_patch(Rectangle((0.02, 0.015), 0.014, 0.012, fc=C["sig"], ec="none"))
    ax.text(0.042, 0.021, "总线（分区，互不干扰）", fontsize=7, color=C["gray"])
    ax.add_patch(Rectangle((0.20, 0.015), 0.014, 0.012, fc=C["bad"], ec="none"))
    ax.text(0.222, 0.021, "跨转台分区 / 功率", fontsize=7, color=C["gray"])
    save(fig, "01-topology-25axis")


# ------------------------------------------------------------------ 02 供电树
def d02():
    fig, ax = plt.subplots(figsize=(9.6, 5.6))
    ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis("off")
    box(ax, 0.03, 0.74, 0.20, 0.10, "DC 入口 12 V/12.5 A\n150 W 外置砖", fc="#F5F0E6",
        ec=C["warn"], fs=7.6)
    box(ax, 0.27, 0.74, 0.20, 0.10, "10 A 慢熔 I²t 400\nPMOS 防反接 + TVS\n急停（切电机域）",
        fc="#FDECEC", ec=C["bad"], fs=7.2)
    box(ax, 0.51, 0.74, 0.20, 0.10, "预充 / 限流\n恒流 4 A 至 11.5 V\n后放开到 7 A", fc="#E8F0F8",
        ec=C["bus"], fs=7.2)
    box(ax, 0.75, 0.74, 0.21, 0.10, "母线 12 V\n4×2200 µF\n5S×6.5 F 储能 60 J",
        fc="#EAE4F2", ec=C["acc"], fs=7.2)

    # 母线
    ax.plot([0.855, 0.855], [0.74, 0.60], color=C["pwr"], lw=2.2)
    ax.plot([0.10, 0.855], [0.60, 0.60], color=C["pwr"], lw=2.2)
    ax.text(0.11, 0.615, "12 V 母线（16 AWG，星型分配）", fontsize=7.5, color=C["pwr"])

    zones = [("trunk 躯干 3 轴", 8.0, "16 AWG 0.40 m", 1.75),
             ("head 头 3 轴", 1.5, "22 AWG 0.40 m", 0.75),
             ("armL 左臂 6 轴", 2.0, "22 AWG 0.70 m", 1.75),
             ("armR 右臂 6 轴", 2.0, "22 AWG 0.70 m", 1.75),
             ("legL 左腿 3 轴", 3.0, "20 AWG 0.75 m", 1.75),
             ("legR 右腿 3 轴", 3.0, "20 AWG 0.75 m", 1.75),
             ("base 底座 2 轴", 4.0, "20 AWG 0.85 m（跨转台）", 1.30)]
    x0 = 0.06
    for i, (name, fuse, w, cur) in enumerate(zones):
        x = x0 + i * 0.132
        ax.plot([x + 0.05, x + 0.05], [0.60, 0.50], color=C["pwr"], lw=1.8)
        col = C["bad"] if name.startswith("base") else C["bus"]
        box(ax, x, 0.40, 0.115, 0.095, f"{fuse:.1f} A\neFuse\n+ INA", fc="#FFFFFF",
            ec=col, fs=6.8)
        ax.text(x + 0.058, 0.512, f"{cur:.2f} A", fontsize=6.4, ha="center", color=col)
        box(ax, x, 0.26, 0.115, 0.10, name.replace(" ", "\n", 1), fc="#EEF6EE", ec=C["ok"],
            fs=6.5)
        ax.plot([x + 0.058, x + 0.058], [0.40, 0.36], color=C["pwr"], lw=1.4)
        ax.text(x + 0.058, 0.225, f"{w}", fontsize=5.6, ha="center", color=C["gray"])

    ax.text(0.02, 0.965, "25 轴供电树：星型分配 + 7 路 eFuse 分组使能", fontsize=11,
            fontweight="bold")
    ax.text(0.02, 0.925,
            "上电顺序：预充（舵机卸力，恒流 4 A）→ 分组使能 5 只/40 ms → 运动环接管；"
            "峰值 9.4 A，最大压降 178 mV",
            fontsize=7.8, color=C["gray"])
    ax.text(0.02, 0.10,
            "判据：25 台稳态保持 4.67 A / 全堵转 36.3 A（10 A 慢熔 I²t 裕量 18×）/ "
            "运动预算 12.5 A 适配器下 24 个关节可同时启动",
            fontsize=7.4, color=C["dark"],
            bbox=dict(fc="#F4F7FA", ec=C["light"], lw=0.8))
    save(fig, "02-power-tree")


# ------------------------------------------------------------------ 03 控制盒布局
def d03():
    fig, ax = plt.subplots(figsize=(8.4, 5.4))
    ax.set_xlim(0, 240); ax.set_ylim(0, 180); ax.set_aspect("equal")
    ax.add_patch(Rectangle((0, 0), 240, 180, fc="#FAFBFC", ec=C["dark"], lw=1.6))
    ax.add_patch(Rectangle((6, 6), 228, 168, fc="none", ec=C["gray"], lw=0.8, ls="--"))

    parts = [
        (12, 108, 96, 52, "ESP32-S3 N16R8\n（网络/应用域）", "#E8F0F8"),
        (112, 108, 72, 52, "RP2040\n7 路 PIO 总线", "#EAE4F2"),
        (188, 108, 40, 52, "总线收发\n7×1T45+TVS", "#DCE9F6"),
        (12, 56, 96, 46, "配电板 7× eFuse\n+ INA226×2 + 分流", "#FDECEC"),
        (112, 56, 72, 46, "12→5 V / 5→3.3 V\nDC-DC（η 0.90）", "#F5F0E6"),
        (188, 56, 40, 46, "NTC×6\n接口", "#F0F4F8"),
        (12, 12, 130, 36, "储能组 5S×6.5 F（60 J，约 42×28×18 mm）", "#EAE4F2"),
        (146, 12, 42, 36, "风扇\n40×40", "#EEF6EE"),
        (192, 12, 36, 36, "急停\n端子", "#FDECEC"),
    ]
    for x, y, w, h, t, fc in parts:
        ax.add_patch(Rectangle((x, y), w, h, fc=fc, ec=C["gray"], lw=0.9))
        ax.text(x + w / 2, y + h / 2, t, ha="center", va="center", fontsize=6.6)

    ax.annotate("25 路输出\n（7 组连接器沿盒壁上缘）", xy=(120, 160), xytext=(120, 172),
                ha="center", fontsize=6.8, color=C["bus"],
                arrowprops=dict(arrowstyle="->", color=C["bus"], lw=1))
    ax.annotate("", xy=(230, 96), xytext=(246, 96), arrowprops=dict(arrowstyle="->",
                                                                   color=C["gray"], lw=1))
    ax.text(247, 96, "进气格栅\n（侧面）", fontsize=6.2, va="center", color=C["gray"])
    ax.annotate("热源 3.2 W（跳舞）\n盒内 33 °C，自然对流足够；\n风扇仅 DANCE 态允许启动",
                xy=(160, 34), xytext=(20, -18), fontsize=6.8, color=C["dark"],
                bbox=dict(fc="#F4F7FA", ec=C["light"], lw=0.7),
                arrowprops=dict(arrowstyle="->", color=C["gray"], lw=0.8))
    ax.set_title("控制盒 240×180×80 mm（3.46 L）· 俯视布置", fontsize=10.5, fontweight="bold")
    ax.set_xticks([]); ax.set_yticks([]); ax.grid(False)
    for sp in ax.spines.values():
        sp.set_visible(False)
    save(fig, "03-control-box")


# ------------------------------------------------------------------ 04 走线
def d04():
    fig, ax = plt.subplots(figsize=(9.0, 5.8))
    ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis("off")

    # 人体轮廓（简化）
    ax.add_patch(Circle((0.30, 0.855), 0.035, fc="#F0F4F8", ec=C["gray"]))
    ax.add_patch(Circle((0.30, 0.79), 0.022, fc="#FFFFFF", ec=C["dark"], lw=1))
    ax.plot([0.30, 0.30], [0.768, 0.47], color=C["dark"], lw=6, solid_capstyle="round",
            alpha=0.25)
    ax.plot([0.30, 0.19, 0.14], [0.70, 0.60, 0.46], color=C["dark"], lw=5,
            solid_capstyle="round", alpha=0.25)
    ax.plot([0.30, 0.41, 0.46], [0.70, 0.60, 0.46], color=C["dark"], lw=5,
            solid_capstyle="round", alpha=0.25)
    ax.plot([0.30, 0.24, 0.24], [0.47, 0.28, 0.12], color=C["dark"], lw=5,
            solid_capstyle="round", alpha=0.25)
    ax.plot([0.30, 0.36, 0.36], [0.47, 0.28, 0.12], color=C["dark"], lw=5,
            solid_capstyle="round", alpha=0.25)

    # 分段线束
    segs = [
        ((0.36, 0.62), (0.42, 0.66), "armR 6 段", C["ok"]),
        ((0.24, 0.62), (0.18, 0.66), "armL 6 段", C["ok"]),
        ((0.30, 0.735), (0.30, 0.75), "head 3 段", C["ok"]),
        ((0.30, 0.50), (0.22, 0.36), "legL 3 段", C["ok"]),
        ((0.30, 0.50), (0.38, 0.36), "legR 3 段", C["ok"]),
    ]
    for (x0, y0), (x1, y1), lab, col in segs:
        ax.annotate("", xy=(x1, y1), xytext=(x0, y0),
                    arrowprops=dict(arrowstyle="-", color=col, lw=2.2))
        ax.text((x0 + x1) / 2 + 0.02, (y0 + y1) / 2 + 0.03, lab, fontsize=6.6, color=col)

    # 枢纽与控制盒
    ax.add_patch(Rectangle((0.255, 0.52), 0.09, 0.05, fc="#EAE4F2", ec=C["acc"], lw=1.1))
    ax.text(0.30, 0.545, "TDB 枢纽", ha="center", va="center", fontsize=6.8)
    ax.add_patch(Rectangle((0.44, 0.60), 0.10, 0.07, fc="#E8F0F8", ec=C["bus"], lw=1.1))
    ax.text(0.49, 0.635, "控制盒", ha="center", va="center", fontsize=6.8)

    # 右侧：回环与转台
    ax.add_patch(Rectangle((0.62, 0.10), 0.34, 0.05, fc="#F5F0E6", ec=C["warn"], lw=1.1))
    ax.text(0.79, 0.125, "定子 / 底座", ha="center", va="center", fontsize=7)
    ax.add_patch(Rectangle((0.66, 0.19), 0.26, 0.05, fc="#FDECEC", ec=C["bad"], lw=1.1))
    ax.text(0.79, 0.215, "自转转台（J.BASE.YAW）", ha="center", va="center", fontsize=7)
    ax.plot([0.79, 0.79], [0.15, 0.19], color=C["bad"], lw=2.4, ls="-")
    ax.annotate("中空轴 Ø10：8 线回环\n主馈 2 + 底座总线 3 + 公转预留 3\n束外径 5.47 mm，填充 48%",
                xy=(0.79, 0.17), xytext=(0.60, 0.27), fontsize=6.8, color=C["bad"],
                arrowprops=dict(arrowstyle="->", color=C["bad"], lw=1))
    ax.plot([0.49, 0.49, 0.66], [0.60, 0.37, 0.37], color=C["bad"], lw=1.6, ls="--")
    ax.annotate("底座总线 B（2 节点）\n经回环下行", xy=(0.60, 0.37), xytext=(0.50, 0.45),
                fontsize=6.6, color=C["bad"])
    ax.annotate("", xy=(0.30, 0.57), xytext=(0.42, 0.625),
                arrowprops=dict(arrowstyle="-", color=C["pwr"], lw=2.6))

    ax.text(0.02, 0.965, "25 路走线分布：躯干枢纽扇出 6 段 + 1 条跨转台回环", fontsize=11,
            fontweight="bold")
    ax.text(0.02, 0.925,
            "信号线总长 4.80 m / 供电 4.75 m / 铜重 103 g / 接插件 54 组；"
            "每段 3 芯（22-22-26 AWG），线束 Ø1.6 mm",
            fontsize=7.8, color=C["gray"])
    ax.text(0.02, 0.05,
            "约束：分区总线不得与功率线同束（间距 ≥8 mm）；跨转台 8 线必须硅胶绝缘 + 独立导向，"
            "否则 ±150° 扭转寿命 1.9e4 次 < 10 万次判据",
            fontsize=7.2, color=C["dark"],
            bbox=dict(fc="#F4F7FA", ec=C["light"], lw=0.8))
    save(fig, "04-harness-routing")


if __name__ == "__main__":
    print("生成拓扑图：")
    d01(); d02(); d03(); d04()
