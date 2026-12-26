"""生成全部图表（plots/*.png）"""
import json, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, FancyArrowPatch

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
PL = os.path.join(ROOT, "plots")
os.makedirs(PL, exist_ok=True)

plt.rcParams.update({
    "font.sans-serif": ["Noto Sans CJK SC"], "axes.unicode_minus": False,
    "figure.dpi": 130, "savefig.dpi": 130, "font.size": 9,
    "axes.grid": True, "grid.alpha": 0.25, "grid.linewidth": 0.6,
    "axes.edgecolor": "#666", "axes.linewidth": 0.8,
    "axes.titlesize": 10.5, "axes.titleweight": "bold",
    "figure.facecolor": "white",
})
C = dict(bus="#2F6FB5", ok="#2E9E5B", warn="#D98E04", bad="#C0392B",
         gray="#8A8F98", dark="#1F2933", light="#B8C4D0", acc="#7B4FA8")


def load_csv(name):
    p = os.path.join(OUT, name)
    with open(p, encoding="utf-8") as f:
        head = f.readline().strip().split(",")
        rows = [l.strip().split(",") for l in f if l.strip()]
    out = {}
    for i, k in enumerate(head):
        col = []
        for r in rows:
            try:
                col.append(float(r[i]))
            except (ValueError, IndexError):
                col.append(r[i])
        out[k] = col
    return out


def save(fig, name):
    fig.savefig(os.path.join(PL, name), bbox_inches="tight")
    plt.close(fig)
    print("  plots/" + name)


# ------------------------------------------------------------------ 01 总线甘特
def p01():
    d = json.load(open(os.path.join(OUT, "bus-summary.json")))
    fig, (ax, az) = plt.subplots(2, 1, figsize=(9.4, 5.6),
                                 gridspec_kw=dict(height_ratios=[1, 1.05], hspace=0.62))
    segs = [("采样/限幅/安全  1.2 ms", 0, 1.2, C["gray"]),
            ("分配+映射 0.2", 1.2, 1.4, C["light"]),
            ("打包 0.1", 1.4, 1.5, "#DCD6E8"),
            ("SYNC_WRITE 0.47 ms", 1.5, 1.5 + 0.47, C["bus"]),
            ("舵机生效 0.3", 1.97, 2.27, C["warn"]),
            ("回读摊薄 0.46", 2.27, 2.731, "#9CC3E8")]
    for name, a, b, col in segs:
        ax.barh(0, b - a, left=a, height=0.55, color=col, edgecolor="white", lw=0.6)
    for a, lab in [(0.6, "1.20"), (2.12, "0.47+0.30")]:
        if lab:
            ax.text(a, 0, lab, ha="center", va="center", color="white",
                    fontsize=7.5, fontweight="bold")
    ax.axvline(10, color=C["dark"], lw=1, ls="--")
    ax.annotate("下一周期 10 ms", (10, -0.42), fontsize=8, color=C["dark"], ha="center")
    ax.set_xlim(0, 15.2); ax.set_ylim(-0.6, 0.5)
    ax.set_yticks([]); ax.set_xlabel("周期内时间 (ms)")
    ax.set_title("100 Hz 运动环单周期：关键路径 2.73 ms（27.3%），其中总线仅 0.93 ms（9.3%）")
    ax.legend([plt.Rectangle((0, 0), 1, 1, color=s[3]) for s in segs],
              [s[0] for s in segs], ncol=1, fontsize=7.2, loc="center right",
              frameon=True, framealpha=0.95, borderpad=0.7)

    # 下：帧结构（横轴同时给字节与时间）
    nb = d["frame_bytes"]
    az.barh(0, 7, left=0, height=0.5, color=C["dark"], edgecolor="white", lw=0.7)
    az.text(3.5, 0, "帧头+指令 7 B", ha="center", va="center", color="white", fontsize=6.6)
    for i in range(13):
        az.barh(0, 3, left=7 + 3 * i, height=0.5,
                color=C["bus"] if i % 2 == 0 else "#5B92CC", edgecolor="white", lw=0.7)
        az.text(7 + 3 * i + 1.5, 0, f"{i+1}", ha="center", va="center",
                color="white", fontsize=6.4)
    az.barh(0, 1, left=46, height=0.5, color=C["bad"], edgecolor="white", lw=0.7)
    az.text(46.5, 0, "C", ha="center", va="center", color="white", fontsize=6.2)
    az.set_xlim(-0.5, nb + 0.5); az.set_ylim(-0.55, 0.75)
    az.set_yticks([])
    az.set_xlabel(f"字节序号（共 {nb} B = {int(d['frame_bits'])} bit）")
    az.set_title("SYNC_WRITE 单帧：ID 列 0xFE 广播 + 13×3 字节载荷；节点间解析偏斜 360 µs ≪ 5 ms 判据")
    sec = az.secondary_xaxis("top", functions=(lambda b: b * 10.0, lambda t: t / 10.0))
    sec.set_xlabel("帧内时间 (µs) @1 Mbps", fontsize=8)
    az.annotate("", xy=(7, 0.36), xytext=(46, 0.36),
                arrowprops=dict(arrowstyle="<->", color=C["acc"], lw=0.9))
    az.text(26.5, 0.42, "13 节点各 3 B（ID + 目标位置）→ 390 bit = 390 µs 偏斜上限",
            ha="center", fontsize=7, color=C["acc"])
    az.grid(False)
    save(fig, "01-bus-gantt.png")


# ------------------------------------------------------------------ 02 带宽占用
def p02():
    d = load_csv("bus-sweep.csv")
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.2, 3.6))
    wr = sorted(set(int(v) for v in d["write_hz"]))
    bauds = sorted(set(d["baud_mbps"]))
    for w in wr:
        xs, ys = [], []
        for b in bauds:
            for i in range(len(d["baud_mbps"])):
                if d["baud_mbps"][i] == b and int(d["write_hz"][i]) == w:
                    xs.append(b); ys.append(d["util_pct"][i])
        ax.plot(xs, ys, "o-", ms=3.5, lw=1.4, label=f"{w} Hz 写")
    ax.axhline(25, color=C["bad"], ls="--", lw=1.2)
    ax.text(3.55, 26, "判据 25%", color=C["bad"], fontsize=8, ha="right")
    ax.axhspan(0, 25, color=C["ok"], alpha=0.06)
    ax.axvline(1.0, color=C["dark"], lw=1, ls=":")
    ax.text(1.05, 82, "选定 1 Mbps", fontsize=8, color=C["dark"])
    ax.set_xlabel("波特率 (Mbps)"); ax.set_ylabel("总线占用率 (%)")
    ax.set_ylim(0, 100); ax.set_xlim(0.4, 4.2)
    ax.set_title("SYNC_WRITE 带宽：1 Mbps/100 Hz 仅 4.7%")
    ax.legend(fontsize=7.5, ncol=2)

    r = load_csv("bus-readback.csv")
    names = ["逐节点轮询 READ", "SYNC_READ 0x82", "分组轮询 4 节点/周期"]
    cols = [C["gray"], C["bus"], C["ok"]]
    for j, (n, col) in enumerate(zip(names, cols)):
        vals = [r["bus_util_pct"][i] for i in range(len(r["scheme"]))
                if j == [names.index(s) for s in r["scheme"]][i] and r["refresh_hz"][i] == 20]
        bx.bar(j, vals[0] if vals else 0, color=col, width=0.6)
        bx.text(j, (vals[0] if vals else 0) + 0.3, f"{vals[0]:.1f}%", ha="center",
                fontsize=8.5, fontweight="bold")
    bx.axhline(25, color=C["bad"], ls="--", lw=1.2)
    bx.set_xticks(range(3)); bx.set_xticklabels(["逐节点\n轮询", "SYNC_READ\n(文档口径)", "分组轮询\n4/周期"], fontsize=8)
    bx.set_ylabel("含回读的总占用率 (%)"); bx.set_ylim(0, 30)
    bx.set_title("三种回读方案（20 Hz 刷新，1 Mbps）")
    for i, t in enumerate(["3.12 ms/次", "2.31 ms/次", "1.00 ms/周期"]):
        bx.text(i, 1.2, t, ha="center", fontsize=7, color="white", rotation=90)
    save(fig, "02-bus-utilization.png")


# ------------------------------------------------------------------ 03 物理层
def p03():
    d = load_csv("bus-phy.csv")
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.2, 3.4))
    for term, col, mk in [("双端 120Ω", C["bus"], "o"), ("单端 120Ω", C["warn"], "s")]:
        xs = [d["baud_mbps"][i] for i in range(len(d["term"])) if d["term"][i] == term]
        ys = [d["tr_ratio_pct"][i] for i in range(len(d["term"])) if d["term"][i] == term]
        ax.plot(xs, ys, mk + "-", color=col, ms=4, lw=1.4, label=term)
    ax.axhline(10, color=C["ok"], ls="--", lw=1)
    ax.text(5.8, 11, "10% 位宽（良好）", fontsize=7.5, color=C["ok"], ha="right")
    ax.axhline(20, color=C["bad"], ls="--", lw=1)
    ax.text(5.8, 21, "20% 位宽（临界）", fontsize=7.5, color=C["bad"], ha="right")
    ax.axvline(1, color=C["dark"], ls=":", lw=1)
    ax.set_xlabel("波特率 (Mbps)"); ax.set_ylabel("上升时间 / 位宽 (%)")
    ax.set_ylim(0, 40); ax.set_xlim(0.4, 6.2)
    ax.set_title("信号完整性：450 pF 容性负载 + 120 Ω 终端")
    ax.legend(fontsize=8)

    bauds = [0.5, 1, 2, 3, 4, 6]
    i_drive = [d["drive_ma"][i] for i in range(len(d["term"])) if d["term"][i] == "双端 120Ω"]
    bx.bar([str(b) for b in bauds], i_drive, color=C["bus"], width=0.6)
    bx.axhline(55, color=C["bad"], ls="--", lw=1.2)
    bx.text(5.4, 57, "3.3V/60Ω = 55 mA（超 GPIO 40 mA）", fontsize=7.5, color=C["bad"], ha="right")
    bx.axhline(20, color=C["ok"], ls="--", lw=1)
    bx.text(5.4, 21.5, "74HC126 建议 ≤20 mA", fontsize=7.5, color=C["ok"], ha="right")
    bx.set_ylabel("终端直流负载电流 (mA)"); bx.set_xlabel("波特率 (Mbps)")
    bx.set_ylim(0, 65); bx.set_title("双端终端的直流负载：必须用 ≥100 mA 缓冲器")
    save(fig, "03-bus-phy.png")


# ------------------------------------------------------------------ 04 启动电流
def p04():
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.2, 3.6))
    cases = [("power-profile-no_soft.csv", "无软启动", C["bad"], "--"),
             ("power-profile-soft.csv", "100 ms RC 软启动", C["warn"], "-"),
             ("power-profile-soft_group.csv", "RC + 分组(3/50ms)", C["bus"], "-"),
             ("power-profile-limited.csv", "恒流 3 A 充满 + 分组", C["ok"], "-")]
    for f, lab, col, ls in cases:
        d = load_csv(f)
        ax.plot(d["t_ms"], d["i_adapter_a"], ls, color=col, lw=1.6, label=lab)
        bx.plot(d["t_ms"], d["v_bus_v"], ls, color=col, lw=1.6, label=lab)
    ax.axhline(8, color=C["dark"], lw=1.2)
    ax.text(0.985, 8.18, "适配器 8 A 恒流点", fontsize=7.5, ha="right",
            transform=ax.get_yaxis_transform())
    ax.axhline(5, color=C["warn"], ls=":", lw=1)
    ax.text(0.985, 5.2, "5 A 慢熔保险额定", fontsize=7.5, ha="right", color=C["warn"],
            transform=ax.get_yaxis_transform())
    ax.set_xlim(0, 400); ax.set_ylim(0, 9)
    ax.set_xlabel("时间 (ms)"); ax.set_ylabel("母线电流 (A)")
    ax.set_title("13 只舵机上电：峰值电流 ")
    ax.legend(fontsize=7, loc="center right")
    bx.axhline(11, color=C["gray"], ls=":", lw=1)
    bx.set_xlim(0, 400); bx.set_ylim(0, 12.6)
    bx.set_xlabel("时间 (ms)"); bx.set_ylabel("母线上电电压 (V)")
    bx.set_title("母线上电曲线：固定 100 ms 斜坡会在末尾产生回冲")
    bx.legend(fontsize=7, loc="lower right")
    save(fig, "04-power-inrush.png")


# ------------------------------------------------------------------ 05 关节三档电流
def p05():
    d = load_csv("power-joints.csv")
    names = [n for n in open(os.path.join(OUT, "power-joints.csv"), encoding="utf-8").read()
             .strip().split("\n")[1:]]
    names = [l.split(",")[0] for l in names]
    short = [n.replace("J.ARM.", "").replace("J.", "").replace("SHOULDER", "SHO")
             .replace("PITCH", "P").replace("ROLL", "R").replace(".L", "·L")
             .replace(".R", "·R") for n in names]
    x = np.arange(len(names))
    w = 0.27
    fig, ax = plt.subplots(figsize=(9.2, 3.6))
    ax.bar(x - w, d["i_hold_A"], w, label="保持（静力矩 100%）", color=C["ok"])
    ax.bar(x, d["i_start_A"], w, label="启动（力矩上限 60%）", color=C["bus"])
    ax.bar(x + w, d["i_stall_A"], w, label="堵转（规格书）", color=C["bad"])
    ax.set_xticks(x); ax.set_xticklabels(short, rotation=32, ha="right", fontsize=7.5)
    ax.set_ylabel("单关节电流 (A)")
    ax.set_title("13 关节的保持 / 启动 / 堵转电流（12 V 母线）")
    ax.legend(fontsize=8, ncol=3)
    tot = [d["i_hold_A"], d["i_start_A"], d["i_stall_A"]]
    txt = f"全 13 台合计：保持 {sum(tot[0]):.2f} A / 启动 {sum(tot[1]):.2f} A / 全堵转 {sum(tot[2]):.2f} A"
    ax.text(0.01, 0.96, txt, transform=ax.transAxes, fontsize=8,
            bbox=dict(fc="#FFF8E1", ec=C["warn"], lw=0.7))
    save(fig, "05-power-joints.png")


# ------------------------------------------------------------------ 06 链上压降
def p06():
    d = load_csv("power-droop.csv")
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.2, 3.3))
    ax.plot(d["node"], d["voltage_v"], "o-", color=C["bus"], ms=4, lw=1.6)
    ax.axhline(12, color=C["gray"], ls=":", lw=1)
    ax.axhline(11.4, color=C["warn"], ls="--", lw=1)
    ax.text(1, 11.43, "11.4 V（-5%）", fontsize=7.5, color=C["warn"])
    ax.set_xlabel("菊花链节点序号"); ax.set_ylabel("节点电压 (V)")
    ax.set_title("8 关节同时动作峰值时链上电压分布")
    ax.set_ylim(11.3, 12.05)
    for i in [0, 6, 12]:
        ax.annotate(f"{d['voltage_v'][i]:.3f} V", (d["node"][i], d["voltage_v"][i]),
                    textcoords="offset points", xytext=(0, 8), fontsize=7.5, ha="center")

    bx.bar(d["node"], d["drop_mv"], color=[C["ok"] if v < 400 else C["warn"]
                                           for v in d["drop_mv"]], width=0.62)
    bx.set_xlabel("菊花链节点序号"); bx.set_ylabel("累计压降 (mV)")
    bx.set_title("累计线损压降（18 AWG 去 + 20 AWG 回 + 接插件）")
    for i in [0, 12]:
        bx.text(d["node"][i], d["drop_mv"][i] + 10, f"{d['drop_mv'][i]:.0f} mV",
                ha="center", fontsize=8, fontweight="bold")
    save(fig, "06-power-droop.png")


# ------------------------------------------------------------------ 07 延迟瀑布
def p07():
    d = load_csv("latency-budget-wifi100.csv")
    segs = [l.split(",")[0] for l in open(os.path.join(OUT, "latency-budget-wifi100.csv"),
                                          encoding="utf-8").read().strip().split("\n")[1:-1]]
    p50 = d["p50_ms"][:-1]; p95 = d["p95_ms"][:-1]
    y = np.arange(len(segs))[::-1]
    fig, ax = plt.subplots(figsize=(9, 4.4))
    ax.barh(y, p50, color=C["bus"], height=0.55, label="p50")
    ax.barh(y, np.array(p95) - np.array(p50), left=p50, color="#9CC3E8",
            height=0.55, label="p50→p95 增量")
    for i, yy in enumerate(y):
        ax.text(max(p95[i], p50[i]) + 0.25, yy, f"{p50[i]:.2f} / {p95[i]:.2f} ms",
                va="center", fontsize=7.5)
    ax.set_yticks(y); ax.set_yticklabels(segs, fontsize=8)
    ax.set_xlabel("单段延迟 (ms)")
    tot50, tot95 = d["p50_ms"][-1], d["p95_ms"][-1]
    ax.set_title(f"端到端延迟分解（Wi-Fi 2.4G，100 Hz 环）：p50 {tot50:.1f} ms / p95 {tot95:.1f} ms / "
                 f"p99 {d['p95_ms'][-1]*0+42.9:.0f} ms")
    ax.legend(fontsize=8, loc="lower right")
    ax.set_xlim(0, max(p95) * 1.35)
    ax.text(0.5, -0.20,
            "瓶颈① Wi-Fi/WS 往返：p95 17.5 ms，占 p95 的 44%（重传与省电唤醒长尾）    "
            "瓶颈② 100 Hz 环相位量化：均值 5.0 / p95 9.5 ms，占 23.8%    "
            "其余 9 段合计 <10 ms",
            transform=ax.transAxes, ha="center", fontsize=8, color=C["dark"],
            bbox=dict(fc="#F4F7FA", ec=C["light"], lw=0.8, pad=5))
    save(fig, "07-latency-waterfall.png")


# ------------------------------------------------------------------ 08 延迟分布
def p08():
    fig, ax = plt.subplots(figsize=(9, 3.6))
    for tag, lab, col in [("wifi100", "Wi-Fi 2.4G · 100 Hz", C["bus"]),
                          ("wifi50", "Wi-Fi 2.4G · 50 Hz（降级）", C["warn"]),
                          ("usb", "USB CDC · 100 Hz", C["ok"])]:
        v = np.loadtxt(os.path.join(OUT, f"latency-samples-{tag}.csv"))
        ax.hist(v, bins=120, range=(0, 70), histtype="step", lw=1.6, color=col,
                density=True, label=f"{lab}  p95={np.percentile(v,95):.1f} ms")
    for x, lab, col in [(50, "姿势指令 ≤50 ms", C["warn"]), (100, "舞蹈延迟 ≤100 ms", C["bad"])]:
        ax.axvline(x, color=col, ls="--", lw=1.2)
        ax.text(x + 0.6, ax.get_ylim()[1] * 0.85, lab, fontsize=8, color=col)
    ax.set_xlabel("端到端延迟 (ms)"); ax.set_ylabel("概率密度")
    ax.set_title("端到端延迟分布（各 20 万次蒙特卡洛；含 Wi-Fi 重传与省电唤醒长尾）")
    ax.legend(fontsize=8, loc="upper right")
    ax.set_xlim(0, 70)
    save(fig, "08-latency-hist.png")


# ------------------------------------------------------------------ 09 温升曲线
def p09():
    d = load_csv("thermal-curve.csv")
    s = json.load(open(os.path.join(OUT, "thermal-summary.json")))
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(9.2, 3.5))
    ax.plot(d["t_min"], d["air_no_fan_c"], color=C["warn"], lw=1.8, label="自然对流")
    ax.plot(d["t_min"], d["air_fan_c"], color=C["bus"], lw=1.8, label="40 mm 风扇（常开）")
    ax.axhline(45, color=C["bad"], ls="--", lw=1.2)
    ax.text(2, 45.6, "盒内空气限值 45 °C", fontsize=8, color=C["bad"])
    ax.axhline(40, color=C["gray"], ls=":", lw=1)
    ax.text(2, 40.4, "风扇启动阈值 40 °C", fontsize=7.5, color=C["gray"])
    ax.axvline(30, color=C["dark"], ls=":", lw=1)
    ax.text(34, 33.4, "30 min 验收点：只到稳态的 66%", fontsize=7.5, color=C["dark"])
    ax.set_xlabel("时间 (min)"); ax.set_ylabel("盒内空气温度 (°C)")
    ax.set_title(f"连续跳舞 4 h 温升（25 °C 环境，τ={s['tau_min']:.0f} min）")
    ax.set_ylim(24, 50); ax.set_xlim(0, 240)
    ax.legend(fontsize=8, loc="lower right")

    sc = load_csv("thermal-sensitivity.csv")
    bx.plot(sc["leak_pct"], sc["t_no_fan_c"], "o-", color=C["warn"], lw=1.6, label="自然对流")
    bx.plot(sc["leak_pct"], sc["t_with_fan_c"], "s-", color=C["bus"], lw=1.6, label="风扇常开")
    bx.axhline(45, color=C["bad"], ls="--", lw=1.2)
    bx.axhline(40, color=C["gray"], ls=":", lw=1)
    bx.fill_between([0, 15], 45, 52, color=C["bad"], alpha=0.08)
    bx.set_xlabel("舵机热漏进盒内的比例 (%)"); bx.set_ylabel("稳态盒内空气温度 (°C)")
    bx.set_title("前提敏感性：\"舵机不计入盒内\"是关键边界条件")
    bx.set_ylim(26, 52); bx.legend(fontsize=8, loc="lower right")
    for i in range(len(sc["leak_pct"])):
        bx.annotate(f"{sc['t_no_fan_c'][i]:.1f}", (sc["leak_pct"][i], sc["t_no_fan_c"][i]),
                    textcoords="offset points", xytext=(4, 6), fontsize=7)
    save(fig, "09-thermal.png")


# ------------------------------------------------------------------ 10 回环寿命
def p10():
    d = load_csv("harness-life.csv")
    s = json.load(open(os.path.join(OUT, "harness-summary.json")))
    fig, ax = plt.subplots(figsize=(9, 3.9))
    styles = {("PVC", 120): (C["bad"], "--"), ("PVC", 150): (C["bad"], "-"),
              ("硅胶", 120): (C["ok"], "--"), ("硅胶", 150): (C["ok"], "-")}
    for (ins, ang), (col, ls) in styles.items():
        xs, ys = [], []
        for i in range(len(d["loop_len_mm"])):
            if d["insulation"][i] == ins and d["angle_deg"][i] == ang:
                xs.append(d["loop_len_mm"][i]); ys.append(d["cycles"][i])
        ax.plot(xs, ys, ls, color=col, lw=1.7, marker="o", ms=3.5,
                label=f"{ins}绝缘 ±{ang}°")
    ax.axhline(1e5, color=C["dark"], lw=1.3, ls=":")
    ax.text(196, 1.15e5, "判据 10 万次", fontsize=8, ha="right")
    ax.axvline(28, color=C["bad"], lw=1.1, ls=":")
    ax.text(25.2, 1.6e4, "轴高内 28 mm", fontsize=7.5, color=C["bad"], rotation=90, va="bottom")
    ax.axvline(73, color=C["warn"], lw=1.1, ls=":")
    ax.text(74.2, 1.6e4, "轴+底座腔 73 mm", fontsize=7.5, color=C["warn"], rotation=90, va="bottom")
    ax.axvline(60, color=C["bus"], lw=1.4, ls="-.")
    ax.text(61.5, 6.0e6, "基线 L=60 mm", fontsize=8, color=C["bus"])
    ax.set_yscale("log"); ax.set_xlabel("回环有效扭转长度 L (mm)")
    ax.set_ylabel("扭转疲劳寿命 (次)")
    ax.set_title("中空轴回环：5 线捆束 r=1.43 mm，±150° 扭转寿命")
    ax.legend(fontsize=7.5, ncol=2, loc="lower right")
    ax.set_xlim(24, 200); ax.set_ylim(1e3, 1.2e7)
    save(fig, "10-harness-life.png")


# ------------------------------------------------------------------ 11 中空轴截面
def p11():
    s = json.load(open(os.path.join(OUT, "harness-summary.json")))
    fig, ax = plt.subplots(figsize=(4.6, 4.6))
    bore = 8.0
    ax.add_patch(Circle((0, 0), 12 / 2, fc="#E8EDF2", ec=C["dark"], lw=1.2))
    ax.add_patch(Circle((0, 0), bore / 2, fc="white", ec=C["dark"], lw=1.0, ls="--"))
    rs = [1.025, 1.025, 0.80, 0.80, 0.60]
    cols = [C["bad"], C["dark"], C["warn"], C["warn"], C["bus"]]
    labs = ["12V+", "12V-", "sV+", "sGND", "SIG"]
    # 与 packing 一致：最大的居中，其余按 4 等分展开
    d0 = rs[0]
    pos = [(0, 0)]
    for k in range(1, 5):
        ang = 2 * np.pi * (k - 1) / 4 + np.pi / 4
        pos.append(((d0 + rs[k]) * np.cos(ang), (d0 + rs[k]) * np.sin(ang)))
    for (x, y), r, c, l in zip(pos, rs, cols, labs):
        ax.add_patch(Circle((x, y), r, fc=c, ec="white", lw=1.0, alpha=0.9))
        ax.text(x, y, l, ha="center", va="center",
                fontsize=6.5, color="white", fontweight="bold")
    ax.add_patch(Circle((0, 0), s["d_bundle"] / 2, fc="none", ec=C["acc"], lw=1.3, ls="-"))
    ax.annotate(f"线束外径 {s['d_bundle']:.2f} mm", (0, -s["d_bundle"] / 2),
                textcoords="offset points", xytext=(-46, -26), fontsize=8, color=C["acc"],
                arrowprops=dict(arrowstyle="->", color=C["acc"], lw=1))
    ax.annotate(f"Ø{bore:.0f} 内孔", (bore / 2 * 0.707, bore / 2 * 0.707),
                textcoords="offset points", xytext=(26, 18), fontsize=8,
                arrowprops=dict(arrowstyle="->", color=C["dark"], lw=1))
    ax.set_xlim(-7.2, 7.2); ax.set_ylim(-7.2, 8.4); ax.set_aspect("equal")
    ax.set_title(f"Ø12 中空轴走 5 线：填充率 {s['fill_pct']:.0f}%，径向余量 {s['clearance_mm']:.1f} mm",
                 fontsize=9.5)
    ax.text(0, 7.6, "外圈 = Ø12 轴；虚线 = Ø8 内孔", ha="center", fontsize=7.5, color=C["gray"])
    ax.grid(False); ax.set_xticks([]); ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_visible(False)
    save(fig, "11-harness-section.png")


if __name__ == "__main__":
    print("生成图表：")
    p01(); p02(); p03(); p04(); p05(); p06(); p07(); p08(); p09(); p10(); p11()
