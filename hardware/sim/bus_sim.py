"""1) 总线仿真：13 节点 / 100 Hz / 单帧 SYNC_WRITE 的帧长、带宽、最坏延迟、物理层余量"""
import csv, json, os
import numpy as np
from params import BUS, PHY, SERVOS, JOINTS

OUT = os.path.join(os.path.dirname(__file__), "out")
os.makedirs(OUT, exist_ok=True)


def frame_bits(n_nodes=BUS["n_nodes"]):
    nbytes = BUS["frame_bytes"] if n_nodes == BUS["n_nodes"] else (
        BUS["hdr"] + BUS["id_b"] + BUS["len_b"] + BUS["cmd_b"] + BUS["addr_b"]
        + BUS["dlen_b"] + n_nodes * BUS["sync_payload_per_node"] + BUS["chk_b"])
    return nbytes, nbytes * BUS["bits_per_byte"]


def frame_time(baud, n_nodes=BUS["n_nodes"]):
    nb, bit = frame_bits(n_nodes)
    return bit / baud, nb


def readback_time(baud, n_nodes=BUS["n_nodes"], data_bytes=8):
    """逐节点轮询：REQ(8B) + 换向 + ACK(2+hdr... data) + 换向"""
    req_b = 8 * BUS["bits_per_byte"]
    ack_b = (BUS["hdr"] + BUS["id_b"] + BUS["len_b"] + BUS["chk_b"] + data_bytes) * BUS["bits_per_byte"]
    t = BUS["turnaround_us"] * 1e-6
    return n_nodes * (req_b / baud + t + ack_b / baud + t)


def sync_read_time(baud, n_nodes=BUS["n_nodes"], data_bytes=8, reply_delay_us=30.0):
    """SYNC READ(0x82)：一帧请求列出 13 个 ID，各节点按时隙顺序应答（r2 文档 1.3 ms 口径）"""
    req_b = (BUS["hdr"] + BUS["id_b"] + BUS["len_b"] + BUS["cmd_b"] + BUS["addr_b"]
             + BUS["dlen_b"] + n_nodes + BUS["chk_b"]) * BUS["bits_per_byte"]
    ack_b = (BUS["hdr"] + BUS["id_b"] + BUS["len_b"] + BUS["chk_b"] + data_bytes) * BUS["bits_per_byte"]
    return req_b / baud + BUS["turnaround_us"] * 1e-6 + n_nodes * (ack_b / baud + reply_delay_us * 1e-6)


def phy(baud, n_nodes=BUS["n_nodes"], n_term=2, cable_m=1.2):
    c = n_nodes * PHY["pF_per_node"] + cable_m * PHY["pF_per_m"]
    c *= 1e-12
    r = PHY["term_ohm"] / n_term if n_term else 1e5
    tr = 2.2 * r * c                       # 10-90% 上升时间
    bit = 1.0 / baud
    drive_v = 3.3
    i_dc = drive_v / r if n_term else 0.0  # 终端直流负载电流
    t_prop = cable_m / PHY["vel_m_per_s"]
    return dict(c_pf=c * 1e12, r_eq=r, tr_ns=tr * 1e9, bit_ns=bit * 1e9,
                tr_ratio=tr / bit, i_drive_ma=i_dc * 1e3, t_prop_ns=t_prop * 1e9,
                electrically_short=(t_prop < tr / 4))


def main():
    baud = BUS["baud"]
    nb, nbits = frame_bits()
    t_frame, _ = frame_time(baud)
    t_rb_poll = readback_time(baud)
    t_rb_sync = sync_read_time(baud)
    t_rb_grp = readback_time(baud, n_nodes=4)     # 每周期轮询 4 个节点，13 节点 ≈ 3.25 周期全覆盖
    ring = BUS["ring_hz"]

    # ---- 同步误差：13 个节点在帧内被解析的时刻（相对帧尾）
    slot_first = (BUS["hdr"] + BUS["id_b"] + BUS["len_b"] + BUS["cmd_b"] + BUS["addr_b"] + BUS["dlen_b"]) * BUS["bits_per_byte"]
    slot_skew_bits = (BUS["n_nodes"] - 1) * BUS["sync_payload_per_node"] * BUS["bits_per_byte"]
    skew_immediate = slot_skew_bits / baud          # 节点解析即执行
    skew_latched = 0.0                               # 帧尾校验通过后统一执行

    rows = []
    for b in [0.5e6, 1e6, 1.5e6, 2e6, 3e6, 4e6]:
        tf, _ = frame_time(b)
        for wr in [50, 100, 200, 400]:
            util = tf * wr
            rows.append(dict(baud_mbps=b / 1e6, write_hz=wr, frame_us=tf * 1e6,
                             util_pct=util * 100, ok=util < 0.25))
    with open(os.path.join(OUT, "bus-sweep.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader(); w.writerows(rows)

    # ---- 单周期时序预算（100 Hz），回读按 SYNC READ(0x82) 口径
    cycle = [
        ("采样+状态机+限幅+安全", 1200.0),
        ("turn 分配器 + 直驱映射", 200.0),
        ("帧打包", 100.0),
        ("总线 SYNC_WRITE 13 节点", t_frame * 1e6),
        ("舵机解码生效(帧尾校验)", BUS["servo_decode_us"]),
    ]
    bus_total = cycle[3][1] + cycle[4][1]
    cpu_total = sum(v for _, v in cycle) - bus_total
    rb_share = t_rb_sync * 1e6 * 20 / ring
    rb_share_poll = t_rb_poll * 1e6 * 20 / ring
    with open(os.path.join(OUT, "bus-timing.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["段", "耗时_us", "占 10ms 周期_%", "说明"])
        for name, us in cycle:
            w.writerow([name, f"{us:.1f}", f"{us / 10000 * 100:.2f}", ""])
        w.writerow(["回读 SYNC_READ(20Hz 摊薄)", f"{rb_share:.1f}", f"{rb_share / 10000 * 100:.2f}",
                    f"单次 {t_rb_sync * 1e6:.0f} us"])
        w.writerow(["单周期合计", f"{cpu_total + bus_total + rb_share:.1f}",
                    f"{(cpu_total + bus_total + rb_share) / 10000 * 100:.2f}", ""])

    # ---- 三种回读方案对比
    rb_rows = []
    for tag, t, note in [("逐节点轮询 READ", t_rb_poll, "13×(REQ 8B + ACK 14B + 2×换向)"),
                         ("SYNC_READ 0x82", t_rb_sync, "单请求 21B + 13×时隙应答 + 30us 应答延时"),
                         ("分组轮询 4 节点/周期", t_rb_grp, "13 节点 3.25 个周期轮完，节点刷新率 ≈31 Hz")]:
        for hz, hz_note in [(20, "文档口径"), (10, "降频方案")]:
            share = t * 1e6 * hz / ring / 1e6
            rb_rows.append(dict(scheme=tag, once_us=round(t * 1e6), refresh_hz=hz,
                                per_cycle_us=round(t * 1e6 * hz / ring),
                                bus_util_pct=round((t_frame * ring + t * hz) * 100, 2),
                                note=note))
    with open(os.path.join(OUT, "bus-readback.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rb_rows[0]))
        w.writeheader(); w.writerows(rb_rows)

    # ---- 最坏延迟
    lat = dict(
        frame_us=t_frame * 1e6,
        apply_last_node_us=(t_frame * 1e6 + BUS["servo_decode_us"]),
        with_servo_loop_us=(t_frame * 1e6 + BUS["servo_decode_us"] + BUS["servo_loop_us"]),
        tick_wait_mean_us=(1 / ring) * 1e6 / 2,
        tick_wait_max_us=(1 / ring) * 1e6,
        skew_immediate_us=skew_immediate * 1e6,
        skew_latched_us=skew_latched,
        readback_us=t_rb_sync * 1e6,
        readback_poll_us=t_rb_poll * 1e6,
        util_write_pct=t_frame * ring * 100,
        util_total_pct=(t_frame * ring + t_rb_sync * 20) * 100,
        util_total_poll_pct=(t_frame * ring + t_rb_poll * 20) * 100,
        cycle_total_us=cpu_total + bus_total + rb_share,
        cycle_total_pct=(cpu_total + bus_total + rb_share) / 10000 * 100,
        cycle_total_poll_pct=(cpu_total + bus_total + rb_share_poll) / 10000 * 100,
    )

    # ---- 物理层
    phy_rows = []
    for b in [0.5e6, 1e6, 2e6, 3e6, 4e6, 6e6]:
        for nt, tag in [(2, "双端 120Ω"), (1, "单端 120Ω")]:
            p = phy(b, n_term=nt)
            phy_rows.append(dict(baud_mbps=b / 1e6, term=tag, c_pf=round(p["c_pf"], 1),
                                 r_eq=p["r_eq"], tr_ns=p["tr_ns"], bit_ns=p["bit_ns"],
                                 tr_ratio_pct=p["tr_ratio"] * 100,
                                 drive_ma=p["i_drive_ma"],
                                 short=("是" if p["electrically_short"] else "否"),
                                 verdict=("余量充足" if p["tr_ratio"] < 0.10 else
                                          "可用但需眼图确认" if p["tr_ratio"] < 0.20 else "不可用")))
    with open(os.path.join(OUT, "bus-phy.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(phy_rows[0]))
        w.writeheader(); w.writerows(phy_rows)

    # ---- 最坏情况带宽（含重发余量）
    worst = dict(util_write=t_frame * ring * 100,
                 util_rb=t_rb_sync * 20 * 100,
                 util_sum=(t_frame * ring + t_rb_sync * 20) * 100)
    worst["util_sum_poll"] = (t_frame * ring + t_rb_poll * 20) * 100
    worst["util_with_retry_1pct"] = worst["util_sum"] * 1.01 + 1.0
    worst["margin_pct"] = 100 - worst["util_sum"]

    json.dump(dict(latency=lat, worst=worst, frame_bytes=nb, frame_bits=nbits,
                   rb_sync_us=t_rb_sync * 1e6, rb_poll_us=t_rb_poll * 1e6),
              open(os.path.join(OUT, "bus-summary.json"), "w"), indent=2, ensure_ascii=False)

    print(f"帧长 {nb} B = {nbits} bit，@1Mbps = {t_frame*1e6:.0f} us")
    print(f"13 节点解析偏斜 {skew_immediate*1e6:.0f} us（立即执行）/ 0 us（帧尾锁存）")
    print(f"最坏总线延迟 {lat['apply_last_node_us']:.0f} us，含舵机环 {lat['with_servo_loop_us']:.0f} us")
    print(f"回读：SYNC_READ {t_rb_sync*1e6:.0f} us / 逐节点 {t_rb_poll*1e6:.0f} us")
    print(f"占用：写 {worst['util_write']:.2f}% + 回读 {worst['util_rb']:.2f}% = {worst['util_sum']:.2f}%"
          f"（余量 {worst['margin_pct']:.1f}%）；逐节点口径 {worst['util_sum_poll']:.2f}%")
    print(f"单周期关键路径 {lat['cycle_total_us']:.0f} us = {lat['cycle_total_pct']:.1f}%"
          f"（逐节点回读 {lat['cycle_total_poll_pct']:.1f}%）")
    p = phy(1e6)
    print(f"PHY@1Mbps: C={p['c_pf']:.0f}pF Req={p['r_eq']:.0f}Ω tr={p['tr_ns']:.0f}ns "
          f"({p['tr_ratio']*100:.1f}% bit) 驱动电流 {p['i_drive_ma']:.0f} mA")


if __name__ == "__main__":
    main()
