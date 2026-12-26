"""生成全部图表（plots/*.png）"""
import json, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
PL = os.path.join(ROOT, "plots")
os.makedirs(PL, exist_ok=True)

plt.rcParams.update({
    "font.sans-serif": ["Noto Sans CJK SC"], "axes.unicode_minus": False,
    "figure.dpi": 130, "savefig.dpi": 130, "font.size": 9,
    "axes.grid": True, "grid.alpha": 0.25, "grid.linewidth": 0.6,
    "axes.edgecolor": "#666", "axes.linewidth": 0.8,
    "axes.titlesize": 10.5, "axes.titleweight": "bold", "figure.facecolor": "white",
})
C = dict(bus="#2F6FB5", ok="#2E9E5B", warn="#D98E04", bad="#C0392B",
         gray="#8A8F98", dark="#1F2933", light="#B8C4D0", acc="#7B4FA8",
         teal="#0F8B8D")


def L(name):
    with open(os.path.join(OUT, name), encoding="utf-8") as f:
        head = f.readline().strip().split(",")
        rows = [l.rstrip("\n").split(",") for l in f if l.strip()]
    d = {}
    for i, k in enumerate(head):
        col = []
        for r in rows:
            v = r[i] if i < len(r) else ""
            try:
                col.append(float(v))
            except ValueError:
                col.append(v)
        d[k] = col
    return d


def J(name):
    return json.load(open(os.path.join(OUT, name), encoding="utf-8"))


def save(fig, name):
    fig.savefig(os.path.join(PL, name), bbox_inches="tight")
    plt.close(fig)
    print("  plots/" + name)


# ------------------------------------------------------------------ 01 分区帧
def p01():
    d = L("bus-zones.csv")
    zones = d["zone"]
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.6, 3.5),
                                 gridspec_kw=dict(width_ratios=[1.35, 1]))
    y = np.arange(len(zones))[::-1]
    cols = [C["bad"] if z == "base" else C["bus"] for z in zones]
    ax.barh(y, d["frame_bytes"], color=cols, height=0.6)
    for i, yy in enumerate(y):
        ax.text(d["frame_bytes"][i] + 0.5, yy,
                f"{int(d['frame_bytes'][i])} B / {d['frame_us'][i]:.0f} µs",
                va="center", fontsize=7.8)
    ax.set_yticks(y)
    ax.set_yticklabels([f"{z}（{int(n)}）" for z, n in zip(zones, d["nodes"])], fontsize=8)
    ax.set_xlabel("SYNC_WRITE 帧长（字节）")
    ax.set_xlim(0, max(d["frame_bytes"]) * 1.55)
    ax.set_title("25 轴拆成 7 条分区总线：单帧最长 26 B / 260 µs")
    ax.text(0.99, 0.93, "红色 = 底座总线（唯一跨转台的分区）", transform=ax.transAxes,
            ha="right", fontsize=7.5, color=C["bad"],
            bbox=dict(fc="white", ec=C["bad"], lw=0.6, alpha=0.9))

    s = J("bus-summary.json")
    names = ["T1 单链\n25 节点", "T2 双总线\n24+2", "T3 七分区\n基线", "T3 七分区\n传感优化"]
    wr = [s["frame_report"]["topo"]["T1"]["util_pct"],
          s["frame_report"]["topo"]["T2"]["util_pct"],
          s["frame_report"]["topo"]["T3"]["util_pct"],
          s["frame_report"]["topo"]["T3"]["util_pct"]]
    cyc = [s["t1_cycle_total_pct"], 39.5, s["cycle_total_pct"], s["cycle_opt_pct"]]
    x = np.arange(4)
    bx.bar(x - 0.19, wr, 0.36, color=C["bus"], label="写帧占用（单周期）")
    bx.bar(x + 0.19, cyc, 0.36, color=C["acc"], label="整周期关键路径")
    bx.axhline(25, color=C["bad"], ls="--", lw=1.2)
    bx.text(3.42, 25.6, "25% 判据", color=C["bad"], fontsize=7.5, ha="right")
    for i in range(4):
        bx.text(i - 0.19, wr[i] + 0.7, f"{wr[i]:.1f}%", ha="center", fontsize=7.5)
        bx.text(i + 0.19, cyc[i] + 0.7, f"{cyc[i]:.0f}%", ha="center", fontsize=7.5)
    bx.set_xticks(x); bx.set_xticklabels(names, fontsize=7.4)
    bx.set_ylabel("占 10 ms 周期 (%)"); bx.set_ylim(0, 48)
    bx.set_title("三种拓扑的周期占用")
    bx.legend(fontsize=7.5, loc="upper right")
    save(fig, "01-bus-zones.png")


# ------------------------------------------------------------------ 02 带宽扫描
def p02():
    d = L("bus-sweep.csv")
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.4, 3.5))
    for tag, col, mk in [("T1 单链 25", C["bad"], "o"), ("T2 双总线 24", C["warn"], "s"),
                         ("T3 分区 6", C["ok"], "^")]:
        for wr, ls in [(100, "-"), (200, "--")]:
            xs, ys = [], []
            for i in range(len(d["topo"])):
                if d["topo"][i] == tag and d["write_hz"][i] == wr:
                    xs.append(d["baud_mbps"][i]); ys.append(d["util_pct"][i])
            ax.plot(xs, ys, ls, marker=mk, ms=3.5, lw=1.4, color=col,
                    label=f"{tag} · {wr} Hz")
    ax.axhline(25, color=C["bad"], ls="--", lw=1.2)
    ax.axvline(1.0, color=C["dark"], ls=":", lw=1)
    ax.text(1.06, 60, "1 Mbps", fontsize=8, color=C["dark"])
    ax.set_xlabel("波特率 (Mbps)"); ax.set_ylabel("写帧占用 (%)")
    ax.set_xlim(0.4, 6.2); ax.set_ylim(0, 70)
    ax.set_title("带宽从来不是瓶颈：1 Mbps/100 Hz 全部拓扑 <25%")
    ax.legend(fontsize=6.8, ncol=2)

    p = L("bus-phy.csv")
    for tag, col in [("T1 单链 25 节点 / 3.2 m", C["bad"]),
                     ("T2 体总线 24 节点 / 3.0 m", C["warn"]),
                     ("T3 单分区 ≤6 节点 / 0.70 m", C["ok"])]:
        xs, ys = [], []
        for i in range(len(p["topology"])):
            if p["topology"][i] == tag:
                xs.append(p["baud_mbps"][i]); ys.append(p["tr_ratio_pct"][i])
        bx.plot(xs, ys, "o-", ms=4, lw=1.6, color=col, label=tag)
    bx.axhline(10, color=C["ok"], ls="--", lw=1)
    bx.axhline(20, color=C["bad"], ls="--", lw=1.2)
    bx.text(6.1, 10.7, "10% 位宽（良好）", fontsize=7.2, color=C["ok"], ha="right")
    bx.text(6.1, 21.2, "20% 位宽（临界）", fontsize=7.2, color=C["bad"], ha="right")
    bx.axvline(1.0, color=C["dark"], ls=":", lw=1)
    bx.set_xlabel("波特率 (Mbps)"); bx.set_ylabel("上升时间 / 位宽 (%)")
    bx.set_xlim(0.4, 6.2); bx.set_ylim(0, 75)
    bx.set_title("真正的天花板是物理层：25 节点 910 pF")
    bx.legend(fontsize=7, loc="upper left")
    save(fig, "02-bus-bandwidth-phy.png")


# ------------------------------------------------------------------ 03 物理层
def p03():
    p = L("bus-phy.csv")
    mb = L("bus-maxbaud.csv")
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.4, 3.4),
                                 gridspec_kw=dict(width_ratios=[1.25, 1]))
    tags = ["T1 单链 25 节点 / 3.2 m", "T2 体总线 24 节点 / 3.0 m",
            "T3 单分区 ≤6 节点 / 0.70 m", "T3 底座总线 2 节点 / 0.85 m"]
    cols = [C["bad"], C["warn"], C["ok"], C["teal"]]
    for tag, col in zip(tags, cols):
        xs = [c for t, c in zip(p["topology"], p["c_pf"]) if t == tag][0]
        tr = [t for tt, t in zip(p["topology"], p["tr_ns"]) if tt == tag][0]
        ax.scatter(xs, tr, s=70, color=col, zorder=3)
        ax.annotate(f"{tag.split(' / ')[0]}\n{tr:.0f} ns", (xs, tr),
                    textcoords="offset points", xytext=(8, -6), fontsize=7, color=col)
    ax.set_xlabel("总线容性负载 (pF)"); ax.set_ylabel("10–90% 上升时间 (ns) @1 Mbps")
    ax.set_title("容性负载 → 上升时间（双端 120 Ω，tr = 2.2·R·C）")
    ax.set_xlim(0, 1100); ax.set_ylim(0, 160)
    ax.axhline(100, color=C["bad"], ls="--", lw=1)
    ax.text(20, 104, "100 ns = 1 Mbps 的 10% 位宽", fontsize=7.5, color=C["bad"])

    x = np.arange(len(mb["topology"]))
    bx.bar(x - 0.18, mb["baud_10pct_mbps"], 0.34, color=C["ok"], label="tr ≤10% 位宽")
    bx.bar(x + 0.18, mb["baud_20pct_mbps"], 0.34, color=C["warn"], label="tr ≤20% 位宽")
    bx.axhline(1.0, color=C["dark"], ls=":", lw=1.2)
    bx.text(2.45, 1.06, "需求 1 Mbps", fontsize=7.5, ha="right", color=C["dark"])
    for i in range(len(x)):
        bx.text(i - 0.18, mb["baud_10pct_mbps"][i] + 0.06, f"{mb['baud_10pct_mbps'][i]:.1f}",
                ha="center", fontsize=7.2)
    bx.set_xticks(x)
    bx.set_xticklabels([t.split(" / ")[0].replace(" ", "\n", 1) for t in mb["topology"]],
                       fontsize=7.5)
    bx.set_ylabel("该拓扑能跑的最高波特率 (Mbps)")
    bx.set_title("为什么 3/6 Mbps 不可行：25 节点单链只到 0.83 Mbps")
    bx.legend(fontsize=7.5, loc="upper left")
    save(fig, "03-bus-phy-limit.png")


# ------------------------------------------------------------------ 04 回读
def p04():
    d = L("bus-readback.csv")
    scopes = ["底座 2 节点", "分区 6 节点（臂/腿）", "单链 25 节点"]
    schemes = ["分块 SYNC_READ（≤5 节点/块）", "SYNC_READ 全量", "逐节点轮询"]
    fig, ax = plt.subplots(figsize=(9.4, 3.4))
    n = len(scopes) * len(schemes)
    x = np.arange(n)
    vals, cols, labs = [], [], []
    for sc in scopes:
        for s in schemes:
            for i in range(len(d["scope"])):
                if d["scope"][i] == sc and d["scheme"][i] == s and d["refresh_hz"][i] == 20:
                    vals.append(d["per_cycle_us"][i])
                    cols.append(C["ok"] if s.startswith("分块") else
                                C["bus"] if s.startswith("SYNC") else C["bad"])
                    labs.append(f"{sc}\n{s.replace('（≤5 节点/块）','')}")
    ax.bar(x, vals, color=cols, width=0.68)
    ax.axhline(2500, color=C["bad"], ls="--", lw=1.2)
    ax.text(n - 0.4, 2620, "单周期 2.5 ms 上限", fontsize=7.5, ha="right", color=C["bad"])
    for i, v in enumerate(vals):
        ax.text(i, v + 40, f"{v:.0f}", ha="center", fontsize=7.2)
    ax.set_xticks(x); ax.set_xticklabels(labs, fontsize=6.4)
    ax.set_ylabel("每周期回读摊薄 (µs，20 Hz 刷新)")
    ax.set_title("回读是 25 轴唯一会吃掉周期预算的动作：单链全量 4.8 ms > 半个周期")
    ax.set_ylim(0, 3400)
    save(fig, "04-bus-readback.png")


# ------------------------------------------------------------------ 05 时序预算
def p05():
    d = L("bus-timing.csv")
    variants = []
    for v in d["口径"]:
        if v not in variants:
            variants.append(v)
    fig, ax = plt.subplots(figsize=(9.6, 3.7))
    palette = [C["gray"], C["bus"], C["light"], "#DCD6E8", C["ok"], C["warn"], "#9CC3E8"]
    for k, vname in enumerate(variants):
        segs = [(r["段"], r["耗时_us"]) for r in
                [dict(段=a, 耗时_us=b) for a, b in zip(d["段"], d["耗时_us"])]
                if False]
        segs = [(a, b) for a, b, vv in zip(d["段"], d["耗时_us"], d["口径"])
                if vv == vname and a != "单周期合计"]
        left = 0.0
        for i, (name, us) in enumerate(segs):
            ax.barh(k, us, left=left, height=0.55, color=palette[i % len(palette)],
                    edgecolor="white", lw=0.6)
            if us > 260:
                ax.text(left + us / 2, k, f"{us:.0f}", ha="center", va="center",
                        fontsize=6.6, color="white" if i in (1, 4) else C["dark"])
            left += us
        tot = sum(u for _, u in segs)
        ax.text(left + 60, k, f"合计 {tot:.0f} µs / {tot/100:.1f}%", va="center", fontsize=8,
                color=C["bad"] if tot / 100 > 25 else C["ok"])
    ax.axvline(2500, color=C["bad"], ls="--", lw=1.2)
    ax.text(2540, 2.42, "25% 判据", fontsize=7.5, color=C["bad"])
    ax.axvline(10000, color=C["dark"], ls=":", lw=1)
    ax.annotate("周期 10 ms", (10000, -0.62), xytext=(10000, -0.72), fontsize=7.5,
                ha="right", color=C["dark"], annotation_clip=False)
    ax.set_yticks(range(len(variants)))
    ax.set_yticklabels([v.replace("（", "\n（") for v in variants], fontsize=7.6)
    ax.set_xlabel("单周期耗时 (µs)")
    ax.set_xlim(0, 10500); ax.set_ylim(-0.75, len(variants) - 0.35)
    ax.set_title("100 Hz 单周期预算：25 轴的瓶颈是传感轮询，不是总线")
    handles = [Rectangle((0, 0), 1, 1, color=palette[i]) for i in range(7)]
    ax.legend(handles, ["传感采样", "状态机+安全", "分配+映射", "帧打包", "总线写帧",
                        "舵机解码", "回读摊薄"], fontsize=7, ncol=2, loc="center right")
    save(fig, "05-bus-timing.png")


# ------------------------------------------------------------------ 06 关节三档电流
def p06():
    d = L("power-joints.csv")
    names = [n.replace("J.", "").replace("ARM.", "").replace("LEG.", "").replace("SHOULDER", "SHO")
             .replace("PITCH", "P").replace("ROLL", "R").replace("YAW", "Y") for n in d["joint"]]
    x = np.arange(len(names))
    w = 0.27
    fig, ax = plt.subplots(figsize=(10.4, 3.7))
    ax.bar(x - w, d["i_hold"], w, label="保持（静力矩 100%）", color=C["ok"])
    ax.bar(x, d["i_start"], w, label="启动（力矩上限 60%）", color=C["bus"])
    ax.bar(x + w, d["i_stall"], w, label="堵转（规格书）", color=C["bad"])
    ax.set_xticks(x); ax.set_xticklabels(names, rotation=38, ha="right", fontsize=6.8)
    ax.set_ylabel("单关节电流 (A)")
    ax.set_title("25 关节的保持 / 启动 / 堵转电流（12 V）")
    ax.legend(fontsize=7.5, ncol=3)
    ax.text(0.01, 0.95, f"合计：保持 {sum(d['i_hold']):.2f} A / 启动 {sum(d['i_start']):.2f} A / "
                        f"全堵转 {sum(d['i_stall']):.1f} A",
            transform=ax.transAxes, fontsize=8,
            bbox=dict(fc="#FFF8E1", ec=C["warn"], lw=0.7))
    save(fig, "06-power-joints.png")


# ------------------------------------------------------------------ 07 保持模式
def p07():
    d = L("power-hold.csv")
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.6, 3.4),
                                 gridspec_kw=dict(width_ratios=[1.15, 1]))
    modes = d["mode"]
    x = np.arange(len(modes))
    cols = [C["ok"], C["warn"], C["bad"], C["gray"]]
    ax.bar(x, d["power_w"], color=cols[:len(modes)], width=0.6)
    for i, v in enumerate(d["power_w"]):
        ax.text(i, v + 1.2, f"{v:.1f} W\n{d['total_a'][i]:.2f} A", ha="center", fontsize=7.5)
    ax.axhline(10, color=C["bad"], ls="--", lw=1.2)
    ax.text(len(modes) - 0.45, 11.5, "r2 的 R-PERF-22「保持 ≤10 W」", fontsize=7.2,
            color=C["bad"], ha="right")
    ax.set_xticks(x)
    ax.set_xticklabels([m.replace("（", "\n（") for m in modes], fontsize=7.4)
    ax.set_ylabel("母线功率 (W)"); ax.set_ylim(0, 68)
    ax.set_title("25 轴随便通电就是 33 W：保持 56 W，是 13 轴的 2 倍")

    s = L("power-hold-sensitivity.csv")
    bx.plot(s["静摩擦承担比例"], s["25台合计_A"], "o-", color=C["bus"], lw=1.6, ms=5)
    for xx, yy in zip(s["静摩擦承担比例"], s["25台合计_A"]):
        bx.annotate(f"{yy:.2f}", (xx, yy), textcoords="offset points", xytext=(0, 7),
                    fontsize=7.5, ha="center")
    bx.axhline(2.76, color=C["gray"], ls=":", lw=1.2)
    bx.text(0.303, 2.83, "空载下限 2.76 A（25 只 i_nl 之和）", fontsize=7, color=C["gray"])
    bx.set_xlabel("齿轮/输出静摩擦承担比例"); bx.set_ylabel("25 台保持电流 (A)")
    bx.set_title("保持电流的敏感项（区间 4.3–5.2 A）")
    bx.set_ylim(2.5, 5.6)
    save(fig, "07-power-hold.png")


# ------------------------------------------------------------------ 08 运动预算
def p08():
    d = L("power-motion-budget.csv")
    fig, ax = plt.subplots(figsize=(9.2, 3.6))
    ax.plot(d["move"], d["peak_a"], "o-", color=C["bus"], lw=1.8, ms=4)
    ax.axhline(12.5, color=C["bad"], lw=1.2, ls="-")
    ax.axhline(10.0, color=C["warn"], lw=1.2, ls="--")
    ax.axhline(8.0, color=C["gray"], lw=1.2, ls=":")
    ax.text(0.6, 12.8, "12V/12.5 A 适配器（25 轴必需）", fontsize=7.6, color=C["bad"])
    ax.text(0.6, 10.3, "12V/10 A 适配器", fontsize=7.6, color=C["warn"])
    ax.text(0.6, 8.3, "r2 的 12V/8 A", fontsize=7.6, color=C["gray"])
    for th, col in [(12.5, C["bad"]), (10.0, C["warn"]), (8.0, C["gray"])]:
        k = max([kk for kk, pp in zip(d["move"], d["peak_a"]) if pp <= th] or [0])
        ax.plot([k], [th], "o", ms=8, mfc="none", mec=col, mew=1.6)
        ax.annotate(f"{k} 关节", (k, th), textcoords="offset points", xytext=(9, -3),
                    fontsize=7.5, ha="left", color=col)
    ax.set_xlabel("同时动作的关节数（其余关节保持）"); ax.set_ylabel("母线峰值电流 (A)")
    ax.set_title("运动预算：适配器容量直接决定能同时动几个关节")
    ax.set_xlim(0, 26); ax.set_ylim(0, 14)
    save(fig, "08-power-motion-budget.png")


# ------------------------------------------------------------------ 09 上电
def p09():
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.4, 3.5))
    cases = [("power-profile-none.csv", "无软启动", C["bad"], "--"),
             ("power-profile-cc.csv", "恒流 4 A 预充 + 一次使能", C["warn"], "-"),
             ("power-profile-group.csv", "恒流预充 + 分组 5 只/40 ms", C["ok"], "-"),
             ("power-profile-group3.csv", "恒流预充 + 分组 3 只/30 ms", C["bus"], "-")]
    for f, lab, col, ls in cases:
        d = L(f)
        ax.plot(d["t_ms"], d["i_adapter_a"], ls, color=col, lw=1.6, label=lab)
        bx.plot(d["t_ms"], d["v_bus_v"], ls, color=col, lw=1.6, label=lab)
    ax.axhline(12.5, color=C["dark"], lw=1.2)
    ax.text(600, 12.7, "适配器 CC 12.5 A", fontsize=7.4, ha="right")
    ax.axhline(4.67, color=C["ok"], ls=":", lw=1)
    ax.text(600, 4.8, "25 台稳态保持 4.67 A", fontsize=7.2, ha="right", color=C["ok"])
    ax.set_xlim(0, 620); ax.set_ylim(0, 14)
    ax.set_xlabel("时间 (ms)"); ax.set_ylabel("母线电流 (A)")
    ax.set_title("25 只舵机上电：无软启动直接撞 12.5 A CC 点")
    ax.legend(fontsize=6.8, loc="center right")
    bx.axhline(11, color=C["gray"], ls=":", lw=1)
    bx.set_xlim(0, 620); bx.set_ylim(0, 12.8)
    bx.set_xlabel("时间 (ms)"); bx.set_ylabel("母线电压 (V)")
    bx.set_title("三种软启动的母线电压")
    bx.legend(fontsize=6.8, loc="lower right")
    save(fig, "09-power-inrush.png")


# ------------------------------------------------------------------ 10 压降
def p10():
    d = L("power-droop.csv")
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.6, 3.4))
    ax.plot(d["节点顺序"], d["星型电压_V"], "o-", color=C["ok"], ms=3.6, lw=1.6,
            label="星型（分区供电）")
    ax.plot(d["节点顺序"], d["菊花链电压_V"], "s--", color=C["bad"], ms=3.2, lw=1.4,
            label="单链 25 节点")
    ax.axhline(11.4, color=C["warn"], ls="--", lw=1)
    ax.text(1, 11.43, "11.4 V（-5%）", fontsize=7.2, color=C["warn"])
    ax.set_xlabel("节点序号"); ax.set_ylabel("节点电压 (V)")
    ax.set_title("9.4 A 峰值下的链上压降")
    ax.legend(fontsize=7.5, loc="lower left")
    ax.set_ylim(10.3, 12.05)

    b = L("power-branches.csv")
    zones = b["zone"]
    x = np.arange(len(zones))
    bx.bar(x - 0.19, b["sum_a"], 0.36, color=C["bus"], label="支路电流 (A)")
    bx.bar(x + 0.19, b["efuse_a"], 0.36, color=C["light"], label="eFuse 额定 (A)")
    for i in range(len(x)):
        bx.text(i, max(b["sum_a"][i], b["efuse_a"][i]) + 0.25,
                f"{b['headroom'][i]:.1f}×", ha="center", fontsize=7.2,
                color=C["ok"] if b["headroom"][i] > 1.5 else C["warn"])
    bx.set_xticks(x); bx.set_xticklabels(zones, fontsize=7.6)
    bx.set_ylabel("电流 (A)")
    bx.set_title("7 条支路的电流与 eFuse 余量（数字=裕量倍数）")
    bx.legend(fontsize=7.5)
    bx.set_ylim(0, 9)
    save(fig, "10-power-droop.png")


# ------------------------------------------------------------------ 11 延迟瀑布
def p11():
    d = L("latency-budget-wifi100.csv")
    segs = d["段"][:-2]
    p50, p95 = d["p50_ms"][:-2], d["p95_ms"][:-2]
    y = np.arange(len(segs))[::-1]
    fig, ax = plt.subplots(figsize=(9.4, 4.5))
    ax.barh(y, p50, color=C["bus"], height=0.55, label="p50")
    ax.barh(y, np.array(p95) - np.array(p50), left=p50, color="#9CC3E8", height=0.55,
            label="p50→p95 增量")
    for i, yy in enumerate(y):
        ax.text(max(p95[i], p50[i]) + 0.22, yy, f"{p50[i]:.2f} / {p95[i]:.2f}", va="center",
                fontsize=7.4)
    ax.set_yticks(y); ax.set_yticklabels(segs, fontsize=7.8)
    ax.set_xlabel("单段延迟 (ms)")
    tot = d["p95_ms"][-2] if len(d["p95_ms"]) > 2 else 32.5
    ax.set_title("端到端延迟分解（Wi-Fi 2.4G · 100 Hz · 七分区）：p95 32.5 ms")
    ax.legend(fontsize=8, loc="lower right")
    ax.set_xlim(0, max(p95) * 1.3)
    ax.text(0.5, -0.22, "瓶颈仍是 Wi-Fi 往返与 100 Hz 环相位量化；总线只占 0.26 ms，"
                        "25 个节点对延迟没有实质影响",
            transform=ax.transAxes, ha="center", fontsize=8,
            bbox=dict(fc="#F4F7FA", ec=C["light"], lw=0.8, pad=5))
    save(fig, "11-latency-waterfall.png")


# ------------------------------------------------------------------ 12 延迟分布
def p12():
    fig, ax = plt.subplots(figsize=(9.2, 3.6))
    for tag, lab, col in [("wifi100", "Wi-Fi 100 Hz · 七分区", C["bus"]),
                          ("wifi100_t1", "Wi-Fi 100 Hz · 单链 25 节点", C["gray"]),
                          ("wifi200", "Wi-Fi 200 Hz · 七分区", C["acc"]),
                          ("wifi50", "Wi-Fi 50 Hz（降级）", C["warn"]),
                          ("usb", "USB CDC 100 Hz", C["ok"])]:
        v = np.loadtxt(os.path.join(OUT, f"latency-samples-{tag}.csv"))
        ax.hist(v, bins=130, range=(0, 70), histtype="step", lw=1.5, color=col, density=True,
                label=f"{lab}  p95={np.percentile(v,95):.1f}")
    for x, lab, col in [(50, "姿势 ≤50 ms", C["warn"]), (100, "舞蹈 ≤100 ms", C["bad"])]:
        ax.axvline(x, color=col, ls="--", lw=1.2)
        ax.text(x + 0.5, ax.get_ylim()[1] * 0.8, lab, fontsize=7.8, color=col)
    ax.set_xlabel("端到端延迟 (ms)"); ax.set_ylabel("概率密度")
    ax.set_title("25 轴端到端延迟分布（各 20 万次蒙特卡洛）")
    ax.legend(fontsize=7.2, loc="upper right")
    ax.set_xlim(0, 70)
    save(fig, "12-latency-hist.png")


# ------------------------------------------------------------------ 13 包络温度
def p13():
    d = L("thermal-figure.csv")
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.6, 3.6))
    ax.plot(d["move"], d["frame_c"], "-", color=C["bus"], lw=1.8, label="外骨骼骨架")
    ax.plot(d["move"], d["contact_c"], "-", color=C["warn"], lw=1.8, label="硅胶接触面")
    ax.plot(d["move"], d["case_max_c"], "-", color=C["bad"], lw=1.8, label="舵机壳（最热一只）")
    ax.plot(d["move"], d["case_max_d50"], "--", color=C["bad"], lw=1.2, alpha=0.6,
            label="舵机壳（50% 占空比）")
    ax.axhline(55, color=C["bad"], ls=":", lw=1.2)
    ax.axhline(45, color=C["warn"], ls=":", lw=1.2)
    ax.text(13.5, 56.5, "壳 ≤55 °C", fontsize=7.4, color=C["bad"])
    ax.text(1.2, 47.8, "接触 ≤45 °C", fontsize=7.4, color=C["warn"])
    ax.set_xlabel("同时动作的关节数（其余卸力）"); ax.set_ylabel("温度 (°C)")
    ax.set_title("裸机自然对流：连 2 个关节都撑不住")
    ax.legend(fontsize=6.9, loc="lower right")
    ax.set_ylim(24, 125); ax.set_xlim(0, 25)

    c = L("thermal-cooling.csv")
    x = np.arange(len(c["cooling"]))
    bx.bar(x - 0.19, c["max_move_d100"], 0.36, color=C["bus"], label="连续（100% 占空比）")
    bx.bar(x + 0.19, c["max_move_d50"], 0.36, color=C["ok"], label="50% 占空比")
    for i in range(len(x)):
        bx.text(x[i] - 0.19, c["max_move_d100"][i] + 0.4, f"{int(c['max_move_d100'][i])}",
                ha="center", fontsize=8)
        bx.text(x[i] + 0.19, c["max_move_d50"][i] + 0.4, f"{int(c['max_move_d50'][i])}",
                ha="center", fontsize=8)
    bx.set_xticks(x)
    bx.set_xticklabels(["裸机自然对流\nR=1.00 K/W", "骨架兼散热器\nR=0.57 K/W",
                        "底座轴流风扇\nR=0.35 K/W"], fontsize=7.4)
    bx.set_ylabel("可同时动作的关节数上限")
    bx.set_title("散热配置 → 动作预算（壳 ≤55 °C 且接触 ≤45 °C）")
    bx.set_ylim(0, 23); bx.legend(fontsize=7.2, loc="upper left")
    save(fig, "13-thermal-figure.png")


# ------------------------------------------------------------------ 14 保持策略
def p14():
    d = L("thermal-hold.csv")
    fig, ax = plt.subplots(figsize=(9.2, 3.4))
    x = np.arange(len(d["strategy"]))
    cols = [C["bad"] if v == "超" else C["ok"] for v in d["contact_ok"]]
    ax.bar(x, d["case_c"], color=cols, width=0.55)
    for i, v in enumerate(d["case_c"]):
        ax.text(i, v + 1.4, f"{v:.0f} °C\n{d['p_avg_w'][i]:.2f} W", ha="center", fontsize=7.4)
    ax.axhline(55, color=C["bad"], ls="--", lw=1.2)
    ax.text(len(x) - 0.45, 56.5, "壳温上限 55 °C", fontsize=7.5, ha="right", color=C["bad"])
    ax.set_xticks(x)
    ax.set_xticklabels([s.replace("（", "\n（") for s in d["strategy"]], fontsize=7.2)
    ax.set_ylabel("舵机壳温 (°C)"); ax.set_ylim(0, 110)
    ax.set_title("保持策略决定生死：连续保持 76–96 °C，点动保持 25 °C")
    save(fig, "14-thermal-hold.png")


# ------------------------------------------------------------------ 15 温升曲线
def p15():
    d = L("thermal-curve.csv")
    s = J("thermal-summary.json")
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.6, 3.5),
                                 gridspec_kw=dict(width_ratios=[1.25, 1]))
    ax.plot(d["t_min"], d["fig_free_c"], color=C["bad"], lw=1.8, label="18 关节连续（裸机）")
    ax.plot(d["t_min"], d["fig_gov_c"], color=C["bus"], lw=1.8, label="18 关节 + 热预算调度")
    ax.plot(d["t_min"], d["fig_fan_c"], color=C["ok"], lw=1.8, label="18 关节 + 底座风扇")
    ax.axhline(45, color=C["warn"], ls="--", lw=1.2)
    ax.text(2, 46, "硅胶接触面 45 °C", fontsize=7.5, color=C["warn"])
    ax.set_xlabel("时间 (min)"); ax.set_ylabel("包络温度 (°C)")
    ax.set_title(f"4 h 连续舞蹈（25 °C 环境，τ={s['tau_fig_min']:.0f} min）")
    ax.legend(fontsize=7.4, loc="center right")
    ax.set_ylim(24, 75); ax.set_xlim(0, 240)

    b = L("thermal-box.csv")
    modes = ["待机（卸力 0.9 A）", "保持 25 台（3.3 A）", "舞蹈（峰值 9.4 A）"]
    x = np.arange(len(modes))
    nf = [v for m, v in zip(b["mode"], b["t_air_c"]) if True and m in modes]
    vals_nf = [b["t_air_c"][i] for i in range(len(b["mode"]))
               if b["cooling"][i] == "自然对流"]
    vals_fan = [b["t_air_c"][i] for i in range(len(b["mode"]))
                if b["cooling"][i] == "40 mm 风扇"]
    bx.bar(x - 0.18, vals_nf, 0.34, color=C["bus"], label="自然对流")
    bx.bar(x + 0.18, vals_fan, 0.34, color=C["ok"], label="40 mm 风扇")
    for i in range(len(x)):
        bx.text(i - 0.18, vals_nf[i] + 0.5, f"{vals_nf[i]:.1f}", ha="center", fontsize=7.4)
        bx.text(i + 0.18, vals_fan[i] + 0.5, f"{vals_fan[i]:.1f}", ha="center", fontsize=7.4)
    bx.axhline(45, color=C["bad"], ls="--", lw=1.2)
    bx.set_xticks(x); bx.set_xticklabels(modes, rotation=18, fontsize=7.2)
    bx.set_ylabel("盒内空气温度 (°C)"); bx.set_ylim(24, 48)
    bx.set_title("控制盒反而很凉（热都在盒外）")
    bx.legend(fontsize=7.4)
    save(fig, "15-thermal-curve.png")


# ------------------------------------------------------------------ 16 回环寿命
def p16():
    d = L("harness-loop.csv")
    fig, ax = plt.subplots(figsize=(9.2, 3.5))
    for cfg, ls, col in [("r2：", "-", C["bus"]), ("R3：", "-", C["bad"])]:
        for ins, mk in [("PVC", "o"), ("硅胶", "s")]:
            xs, ys = [], []
            for i in range(len(d["cfg"])):
                if d["cfg"][i].startswith(cfg) and d["insulation"][i] == ins \
                        and d["layout"][i] == "捆成一束" and d["bore_mm"][i] == 8.0:
                    xs.append(5 if cfg.startswith("r2") else 8)
                    ys.append(float(d["cycles"][i]))
            ax.scatter(xs, ys, marker=mk, s=90, color=col, zorder=3,
                       label=f"{'5 线' if cfg.startswith('r2') else '8 线'} · {ins}")
    ax.axhline(1e5, color=C["dark"], ls=":", lw=1.3)
    ax.text(8.3, 1.12e5, "判据 10 万次", fontsize=7.6)
    ax.set_yscale("log")
    ax.set_xlabel("跨转台线数"); ax.set_ylabel("扭转疲劳寿命（次）")
    ax.set_xticks([5, 8]); ax.set_xlim(4, 9)
    ax.set_title("25 轴把回环从 5 线扩到 8 线：PVC 寿命 3.0e4 → 1.9e4，必须换硅胶")
    ax.legend(fontsize=7.5, ncol=2)
    ax.set_ylim(1e3, 1e7)
    save(fig, "16-harness-loop.png")


# ------------------------------------------------------------------ 17 成本
def p17():
    d = L("cost-compare.csv")
    items = d["item"][:-1]
    c13, c25 = d["cost_13"][:-1], d["cost_25"][:-1]
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.8, 3.6),
                                 gridspec_kw=dict(width_ratios=[1.2, 1]))
    y = np.arange(len(items))[::-1]
    ax.barh(y + 0.19, c13, 0.36, color=C["light"], label="13 轴（r2）")
    ax.barh(y - 0.19, c25, 0.36, color=C["bus"], label="25 轴（R3）")
    for i, yy in enumerate(y):
        ax.text(max(c13[i], c25[i]) + 18, yy, f"+{d['delta'][i]:.0f}", va="center",
                fontsize=7.2, color=C["bad"])
    ax.set_yticks(y); ax.set_yticklabels(items, fontsize=8)
    ax.set_xlabel("BOM（元）")
    ax.set_title(f"BOM 逐项对照：¥{sum(c13):.0f} → ¥{sum(c25):.0f}（+82%）")
    ax.legend(fontsize=7.5, loc="lower right")
    ax.set_xlim(0, 2100)

    p = L("cost-down.csv")
    x = np.arange(len(p["step"]))
    ax2 = bx
    ax2.plot(x, p["total"], "o-", color=C["bus"], lw=1.8, ms=5)
    for th, col, lab in [(1800, C["bad"], "B 档上限 1800"), (3500, C["gray"], "C 档上限 3500")]:
        ax2.axhline(th, color=col, ls="--", lw=1.1)
        ax2.text(len(x) - 1, th + 45, lab, fontsize=7.2, ha="right", color=col)
    for i, v in enumerate(p["total"]):
        ax2.annotate(f"{v:.0f}", (x[i], v), textcoords="offset points", xytext=(0, 7),
                     fontsize=7, ha="center")
    ax2.set_xticks(x)
    ax2.set_xticklabels([s[:14] for s in p["step"]], rotation=32, ha="right", fontsize=6.8)
    ax2.set_ylabel("BOM 合计（元）")
    ax2.set_title("六项降本全部压上，仍停在 C 档（¥2,101）")
    ax2.set_ylim(1500, 3200)
    save(fig, "17-cost.png")


# ------------------------------------------------------------------ 18 力矩余量
def p18():
    d = L("power-joints.csv")
    names = [n.replace("J.", "").replace("ARM.", "").replace("LEG.", "").replace("SHOULDER", "SHO")
             .replace("PITCH", "P").replace("ROLL", "R").replace("YAW", "Y") for n in d["joint"]]
    x = np.arange(len(names))
    fig, ax = plt.subplots(figsize=(10.2, 3.4))
    cols = [C["bad"] if m < 1.3 else C["warn"] if m < 1.5 else C["ok"] for m in d["margin"]]
    ax.bar(x, d["margin"], color=cols, width=0.62)
    ax.axhline(1.5, color=C["dark"], ls="--", lw=1.1)
    ax.text(len(x) - 0.4, 1.56, "选型判据 ≥1.5×", fontsize=7.5, ha="right")
    for i, m in enumerate(d["margin"]):
        if m < 1.5:
            ax.text(i, m + 0.06, f"{m:.2f}", ha="center", fontsize=6.8, color=C["bad"])
    ax.set_xticks(x); ax.set_xticklabels(names, rotation=38, ha="right", fontsize=6.6)
    ax.set_ylabel("力矩余量（60% 力矩上限 ÷ 静力矩需求）")
    ax.set_title("25 轴的力矩余量：最低 1.29×（肩 roll），肘 1.61×，其余 ≥2.0×")
    ax.set_ylim(0, 6.2)
    save(fig, "18-joint-margin.png")


if __name__ == "__main__":
    print("生成图表：")
    for f in [p01, p02, p03, p04, p05, p06, p07, p08, p09, p10, p11, p12, p13, p14, p15,
              p16, p17, p18]:
        f()
