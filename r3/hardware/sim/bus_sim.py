"""1) 总线仿真：25 节点 / 100 Hz / 单帧 SYNC_WRITE 的帧长、带宽、时序、物理层

三种拓扑都算：
  T1 单条菊花链 25 节点（r2 的直接外推）
  T2 双总线（躯干+四肢 24 节点 / 底座 2 节点）—— 下限方案
  T3 七分区总线（躯干3/头3/臂L6/臂R6/腿L3/腿R3/底座2）—— 推荐
"""
import csv, json, os
import numpy as np
from params import BUS, BUS_ZONES, PHY, SINGLE_CHAIN

OUT = os.path.join(os.path.dirname(__file__), "out")
os.makedirs(OUT, exist_ok=True)

H = BUS["hdr"] + BUS["id_b"] + BUS["len_b"] + BUS["cmd_b"] + BUS["addr_b"] + BUS["dlen_b"]


def frame_bytes(n):
    return H + n * BUS["payload_per_node"] + BUS["chk_b"]


def frame_us(n, baud):
    return frame_bytes(n) * BUS["bits_per_byte"] / baud * 1e6


def zone_rows():
    rows = []
    for z, (n, ln, desc, cross) in BUS_ZONES.items():
        fb, t = frame_bytes(n), frame_us(n, BUS["baud"])
        rows.append(dict(zone=z, nodes=n, length_m=ln, frame_bytes=fb,
                         frame_bits=fb * BUS["bits_per_byte"], frame_us=round(t, 1),
                         write_util_pct=round(t * 1e-6 * BUS["ring_hz"] * 100, 2),
                         cross_turntable=("是" if cross else "否"), desc=desc))
    return rows


def topology_summary():
    """三种拓扑的每周期写帧开销（并行发送，取最长帧为关键路径）"""
    zones = zone_rows()
    longest = max(zones, key=lambda r: r["frame_us"])
    t3_busy = sum(r["frame_us"] for r in zones if r["zone"] != "base")  # 6 条体总线并行，占空比之和
    t1 = frame_us(SINGLE_CHAIN["nodes"], BUS["baud"])
    t2_a = frame_us(24, BUS["baud"])
    t2_b = frame_us(2, BUS["baud"])
    return dict(
        T1=dict(label="T1 单菊花链 25 节点", per_cycle_us=t1, n_bus=1,
                critical_frame_us=t1, util_pct=t1 * 1e-6 * BUS["ring_hz"] * 100),
        T2=dict(label="T2 双总线（24 + 2）", per_cycle_us=t2_a + t2_b, n_bus=2,
                critical_frame_us=max(t2_a, t2_b),
                util_pct=max(t2_a, t2_b) * 1e-6 * BUS["ring_hz"] * 100),
        T3=dict(label="T3 七分区（6 体 + 1 底座）", per_cycle_us=longest["frame_us"],
                n_bus=7, critical_frame_us=longest["frame_us"],
                util_pct=longest["write_util_pct"], sum_util_pct=sum(r["write_util_pct"] for r in zones)),
    )


def readback_us(n, baud, data_bytes=8):
    """逐节点轮询：REQ(8B) + 换向 + ACK(hdr+id+len+chk+data) + 换向"""
    req = 8 * BUS["bits_per_byte"] / baud * 1e6
    ack = (BUS["hdr"] + BUS["id_b"] + BUS["len_b"] + BUS["chk_b"] + data_bytes) / baud * 1e6 * BUS["bits_per_byte"]
    return n * (req + BUS["turnaround_us"] + ack + BUS["turnaround_us"])


def sync_read_us(n, baud, data_bytes=8, reply_delay_us=30.0):
    req = frame_bytes(n) / baud * 1e6 * BUS["bits_per_byte"]
    ack = (BUS["hdr"] + BUS["id_b"] + BUS["len_b"] + BUS["chk_b"] + data_bytes) / baud * 1e6 * BUS["bits_per_byte"]
    return req + BUS["turnaround_us"] + n * (ack + reply_delay_us)


def phy(baud, n_nodes, length_m, n_term=2):
    c = (n_nodes * PHY["pF_per_node"] + length_m * PHY["pF_per_m"]) * 1e-12
    r_eq = PHY["term_ohm"] / n_term if n_term else 1e5
    tr = 2.2 * r_eq * c
    bit = 1.0 / baud
    return dict(c_pf=c * 1e12, r_eq=r_eq, tr_ns=tr * 1e9, bit_ns=bit * 1e9,
                tr_ratio=tr / bit, i_drive_ma=PHY["v_drive"] / r_eq * 1e3,
                t_prop_ns=length_m / PHY["vel_m_per_s"] * 1e9,
                electrically_short=(length_m / PHY["vel_m_per_s"]) < tr / 4)


def max_baud(n_nodes, length_m, tr_limit=0.10, n_term=2):
    """上升时间 ≤ tr_limit×位宽 所允许的最高波特率"""
    c = (n_nodes * PHY["pF_per_node"] + length_m * PHY["pF_per_m"]) * 1e-12
    r_eq = PHY["term_ohm"] / n_term
    tr = 2.2 * r_eq * c
    return tr_limit / tr


def main():
    baud, ring = BUS["baud"], BUS["ring_hz"]

    # ---- 分区帧表
    zr = zone_rows()
    with open(os.path.join(OUT, "bus-zones.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(zr[0]))
        w.writeheader(); w.writerows(zr)

    topo = topology_summary()
    with open(os.path.join(OUT, "bus-topology.csv"), "w", encoding="utf-8") as f:
        f.write("拓扑,总线数,单周期写帧_us_,关键帧_us,写占用_%,说明\n")
        for k, v in topo.items():
            f.write(f"{v['label']},{v['n_bus']},{v['per_cycle_us']:.0f},{v['critical_frame_us']:.0f},"
                    f"{v['util_pct']:.2f},{'跨转台；SI 12.7% 位宽' if k=='T1' else ''}\n")

    # ---- 波特率 × 写频率 扫描（三条拓扑的关键帧）
    sweep = []
    for b in [0.5e6, 1e6, 1.5e6, 2e6, 3e6, 6e6]:
        for wr in [50, 100, 200, 400]:
            for tag, n, ln in [("T1 单链 25", 25, SINGLE_CHAIN["length_m"]),
                               ("T2 双总线 24", 24, 3.0),
                               ("T3 分区 6", 6, 0.70)]:
                tf = frame_us(n, b)
                sweep.append(dict(baud_mbps=b / 1e6, write_hz=wr, topo=tag,
                                  frame_us=round(tf, 1), util_pct=round(tf * 1e-6 * wr * 100, 2),
                                  ok=("是" if tf * 1e-6 * wr < 0.25 else "否")))
    with open(os.path.join(OUT, "bus-sweep.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(sweep[0]))
        w.writeheader(); w.writerows(sweep)

    # ---- 物理层：拓扑 × 波特率
    phy_rows = []
    for tag, n, ln in [("T1 单链 25 节点 / 3.2 m", 25, SINGLE_CHAIN["length_m"]),
                       ("T2 体总线 24 节点 / 3.0 m", 24, 3.0),
                       ("T3 单分区 ≤6 节点 / 0.70 m", 6, 0.70),
                       ("T3 底座总线 2 节点 / 0.85 m", 2, 0.85)]:
        for b in [0.5e6, 1e6, 2e6, 3e6, 6e6]:
            p = phy(b, n, ln)
            phy_rows.append(dict(topology=tag, baud_mbps=b / 1e6, c_pf=round(p["c_pf"], 1),
                                 tr_ns=round(p["tr_ns"], 1), bit_ns=round(p["bit_ns"], 1),
                                 tr_ratio_pct=round(p["tr_ratio"] * 100, 1),
                                 drive_ma=round(p["i_drive_ma"]),
                                 short=("是" if p["electrically_short"] else "否"),
                                 verdict=("余量充足" if p["tr_ratio"] < 0.10 else
                                          "可用但需眼图确认" if p["tr_ratio"] < 0.20 else "不可用")))
    with open(os.path.join(OUT, "bus-phy.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(phy_rows[0]))
        w.writeheader(); w.writerows(phy_rows)

    # ---- 最高可用波特率（tr ≤10% 位宽）
    mb = []
    for tag, n, ln in [("T1 单链 25 节点 / 3.2 m", 25, 3.20),
                       ("T2 体总线 24 节点 / 3.0 m", 24, 3.00),
                       ("T3 单分区 6 节点 / 0.70 m", 6, 0.70)]:
        mb.append(dict(topology=tag, baud_10pct_mbps=round(max_baud(n, ln) / 1e6, 2),
                       baud_20pct_mbps=round(max_baud(n, ln, 0.20) / 1e6, 2)))
    with open(os.path.join(OUT, "bus-maxbaud.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(mb[0]))
        w.writeheader(); w.writerows(mb)

    # ---- 回读方案（分区口径：每条总线 ≤6 节点）
    rb = []
    for tag, n in [("单链 25 节点", 25), ("分区 6 节点（臂/腿）", 6), ("底座 2 节点", 2)]:
        for name, t in [("逐节点轮询", readback_us(n, baud)),
                        ("SYNC_READ 全量", sync_read_us(n, baud)),
                        ("分块 SYNC_READ（≤5 节点/块）", sync_read_us(min(n, 5), baud))]:
            for hz in [20, 10]:
                rb.append(dict(scope=tag, scheme=name, nodes=n, once_us=round(t),
                               refresh_hz=hz,
                               per_cycle_us=round(t * hz / ring),
                               util_pct=round(t * 1e-6 * hz * 100, 2)))
    with open(os.path.join(OUT, "bus-readback.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rb[0]))
        w.writeheader(); w.writerows(rb)

    # ---- 同步偏斜（帧内解析时刻）
    skew = []
    for tag, n in [("T1 单链 25 节点", 25), ("T2 体总线 24 节点", 24), ("T3 分区 ≤6 节点", 6),
                   ("T3 底座 2 节点", 2)]:
        bits = (n - 1) * BUS["payload_per_node"] * BUS["bits_per_byte"]
        skew.append(dict(topology=tag, skew_immediate_us=round(bits / baud * 1e6, 1),
                         skew_latched_us=0.0,
                         skew_deg_at_180dps=round(bits / baud * 1e6 * 1e-3 * 180, 3),
                         cross_bus_skew_us=BUS["start_skew_us"],
                         cross_bus_skew_deg=round(BUS["start_skew_us"] * 1e-3 * 180, 3)))
    with open(os.path.join(OUT, "bus-sync.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(skew[0]))
        w.writeheader(); w.writerows(skew)

    # ---- 单周期时序预算（100 Hz）：三套口径并列
    # 逐关节开销随 13→25 关节线性增长，但传感采样是固定开销，两者分开列，
    # 才能看出 25 轴的瓶颈其实是"传感轮询"而不是总线（见 report §2.7）。
    arm = [r for r in zr if r["zone"] == "armL"][0]
    rb_zone = sync_read_us(5, baud)                  # 每周期读一块 5 节点
    t1 = frame_us(25, baud)
    rbs1 = sync_read_us(5, baud) * 5 * 20 / ring     # 25 节点分 5 块、20 Hz 摊薄
    variants = {
        "T3 分区（基线，I²C 传感全速轮询）": [
            ("传感采样（INA226×2 + NTC×6 + IMU，I²C 400 kHz）", 850.0, "固定开销"),
            ("状态机 + 安全层（25 关节逐点限幅）", 550.0, "0.022 ms/关节"),
            ("turn 分配器 + 直驱映射（25 关节查表）", 220.0, ""),
            ("帧打包（7 帧并行）", 180.0, ""),
            ("总线 SYNC_WRITE（关键帧 armL 6 节点 26 B）", arm["frame_us"], "其余 6 条并行"),
            ("舵机解码生效（帧尾锁存）", BUS["servo_decode_us"], "不在 CPU 侧"),
            ("回读（分块 SYNC_READ 5 节点，20 Hz 摊薄）", rb_zone * 20 / ring,
             f"单次 {rb_zone:.0f} us"),
        ],
        "T3 分区（优化：INA226 改 SPI、NTC 走 ADC DMA）": [
            ("传感采样（SPI + ADC DMA + 10 Hz 温度）", 250.0, "固定开销"),
            ("状态机 + 安全层（25 关节逐点限幅）", 550.0, ""),
            ("turn 分配器 + 直驱映射（25 关节查表）", 220.0, ""),
            ("帧打包（7 帧并行）", 180.0, ""),
            ("总线 SYNC_WRITE（关键帧 armL 6 节点 26 B）", arm["frame_us"], ""),
            ("舵机解码生效（帧尾锁存）", BUS["servo_decode_us"], ""),
            ("回读（分块 SYNC_READ 5 节点，20 Hz 摊薄）", rb_zone * 20 / ring, ""),
        ],
        "T1 单链 25 节点（对照）": [
            ("传感采样（INA226×2 + NTC×6 + IMU）", 850.0, ""),
            ("状态机 + 安全层（25 关节逐点限幅）", 550.0, ""),
            ("turn 分配器 + 直驱映射", 220.0, ""),
            ("帧打包（单帧 83 B）", 100.0, ""),
            ("总线 SYNC_WRITE（25 节点单帧）", t1, "83 B = 830 bit"),
            ("舵机解码生效", BUS["servo_decode_us"], ""),
            ("回读（25 节点 5 块，20 Hz 摊薄）", rbs1, "5 × 1045 us × 20 Hz"),
        ],
    }
    with open(os.path.join(OUT, "bus-timing.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["口径", "段", "耗时_us", "占 10ms 周期_%", "说明"])
        totals = {}
        for vname, segs in variants.items():
            tot = sum(v for _, v, _ in segs)
            totals[vname] = tot
            for name, us, note in segs:
                w.writerow([vname, name, f"{us:.1f}", f"{us / 10000 * 100:.2f}", note])
            w.writerow([vname, "单周期合计", f"{tot:.1f}", f"{tot / 10000 * 100:.2f}", ""])
    base_pct = totals["T3 分区（基线，I²C 传感全速轮询）"] / 10000 * 100
    opt_pct = totals["T3 分区（优化：INA226 改 SPI、NTC 走 ADC DMA）"] / 10000 * 100
    t1_pct = totals["T1 单链 25 节点（对照）"] / 10000 * 100
    cpu_total = 850.0 + 550.0 + 220.0 + 180.0          # 用于打印
    bus_total = arm["frame_us"] + BUS["servo_decode_us"] + rb_zone * 20 / ring

    summary = dict(
        frame_report=dict(zone=zr, topo={k: {kk: round(vv, 2) if isinstance(vv, float) else vv
                                             for kk, vv in v.items()} for k, v in topo.items()}),
        readback_chunk_us=round(rb_zone), readback_per_cycle_us=round(rb_zone * 20 / ring),
        cycle_total_us=round(totals["T3 分区（基线，I²C 传感全速轮询）"]),
        cycle_total_pct=round(base_pct, 1),
        cycle_opt_pct=round(opt_pct, 1),
        t1_cycle_total_pct=round(t1_pct, 1),
        max_baud=mb, skew=skew,
        phy_at_1m=dict(T1=phy(1e6, 25, 3.2), T2=phy(1e6, 24, 3.0), T3=phy(1e6, 6, 0.70)),
    )
    json.dump(summary, open(os.path.join(OUT, "bus-summary.json"), "w"), indent=2, ensure_ascii=False)

    print("==" * 34)
    for r in zr:
        print(f"  {r['zone']:6s} {r['nodes']} 节点 {r['frame_bytes']:3d} B  "
              f"{r['frame_us']:6.1f} us  写占用 {r['write_util_pct']:5.2f}%  跨转台 {r['cross_turntable']}")
    print(f"  T1 单链 25 节点 {frame_bytes(25)} B = {frame_us(25, baud):.0f} us，"
          f"写占用 {frame_us(25, baud) * 1e-6 * ring * 100:.1f}%")
    print(f"  单周期：T3 基线 {totals['T3 分区（基线，I²C 传感全速轮询）']:.0f} us = {base_pct:.1f}%；"
          f"T3 优化 {totals['T3 分区（优化：INA226 改 SPI、NTC 走 ADC DMA）']:.0f} us = {opt_pct:.1f}%；"
          f"T1 {t1_pct:.1f}%")
    print("  回读：单链 25 节点 SYNC_READ %.0f us；分区 6 节点 %.0f us"
          % (sync_read_us(25, baud), sync_read_us(6, baud)))
    for r in mb:
        print(f"  最高波特率(tr≤10%%) {r['topology']}: {r['baud_10pct_mbps']} Mbps")
    p1 = phy(1e6, 25, 3.2)
    print(f"  PHY T1@1Mbps: C={p1['c_pf']:.0f} pF, tr={p1['tr_ns']:.0f} ns "
          f"= {p1['tr_ratio'] * 100:.1f}% 位宽，驱动 {p1['i_drive_ma']:.0f} mA")


if __name__ == "__main__":
    main()
