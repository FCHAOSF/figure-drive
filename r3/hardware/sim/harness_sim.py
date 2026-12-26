"""5) 线束与布局仿真：25 路走线在转台/躯干/四肢上的分布、线束直径、
   中空轴回环从 5 线扩到 8 线后的寿命，以及"分区总线 + 星型供电"的物理走线预算。"""
import csv, json, os
import numpy as np
from params import (HARNESS, SHAFT, FATIGUE, AWG_OD, POWER_TREE, BUS_ZONES,
                    JOINTS, RESERVED)

OUT = os.path.join(os.path.dirname(__file__), "out")
os.makedirs(OUT, exist_ok=True)


FILL = 0.72     # 束内填充率（六方最密堆积 0.907，实际线缆 0.70–0.75）


def bundle_od(wires):
    """线束外径：按等效填充率折算 d = sqrt(Σd_i² / fill)。
    比"圆packing"更接近实际柔性线束（线在束内会重排），也与线缆行业经验一致。"""
    return float(np.sqrt(sum(od ** 2 for _, _, od in wires) / FILL))


def life(gamma, gamma_ref, n_ref=FATIGUE["n_ref"], exp=FATIGUE["exponent"]):
    return n_ref * (gamma_ref / max(gamma, 1e-9)) ** exp


def loop_geometry(wires):
    d = bundle_od(wires)
    return d, d / 2, sum(np.pi * (od / 2) ** 2 for _, _, od in wires)


def main():
    # ---------- 中空轴回环：5 线（r2） vs 8 线（25 轴）
    rows = []
    for tag, wires in [("r2：5 线（PQ 主馈 2 + 底座舵机 3）", HARNESS["wires_r2"]),
                       ("R3：8 线（主馈 2 + 底座总线 3 + 公转预留 3）", HARNESS["wires"])]:
        d, r, area_w = loop_geometry(wires)
        for bore in [8.0, 10.0, 12.0]:
            area_bore = np.pi * (bore / 2) ** 2
            r_o = bore / 2
            # 分束独立走线（每根自占一个导向槽）时的等效最外层半径
            r_ind = max(od / 2 for _, _, od in wires) + 0.5
            for layout, rr in [("捆成一束", min(r, r_o)), ("独立导向", min(r_ind, r_o))]:
                g = rr * np.radians(HARNESS["angle_deg"]) / HARNESS["loop_len_mm"]
                for ins, gref in [("PVC", FATIGUE["gamma_ref_pvc"]),
                                  ("硅胶", FATIGUE["gamma_ref_silicone"])]:
                    n = life(g, gref)
                    rr_phys = r if layout == "捆成一束" else r_ind
                    rows.append(dict(cfg=tag, bore_mm=bore, layout=layout, insulation=ins,
                                     bundle_od_mm=round(d, 2), r_eff_mm=round(rr, 2),
                                     fill_pct=round(area_w / area_bore * 100, 1),
                                     clearance_mm=round(r_o - rr_phys, 2),
                                     fit=("可穿" if rr_phys < r_o else "放不进"),
                                     gamma_pct=round(g * 100, 2), cycles=f"{n:.2g}",
                                     pass_1e5=("是" if n >= 1e5 else "否")))
    # 只保留可视化的关键几行
    with open(os.path.join(OUT, "harness-loop.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)

    # ---------- 25 路走线分布：按分区统计线长/直径/接插件
    dist = []
    for z, (n, ln, desc, cross) in BUS_ZONES.items():
        awg, plen, fuse_a = POWER_TREE[z]
        # 每段 3 芯舵机线（22/22/26 AWG 等效 OD 1.6 mm），共 n 段
        od_seg = 1.6
        dist.append(dict(zone=z, nodes=n, signal_len_m=round(ln, 2),
                         seg_count=n, seg_od_mm=od_seg,
                         power_awg=awg, power_len_m=round(plen, 2),
                         connectors=2 * n, cross_turntable=("是" if cross else "否"),
                         note=desc))
    # 躯干枢纽到控制盒的公共段
    dist.append(dict(zone="ctrl", nodes=0, signal_len_m=0.20, seg_count=0, seg_od_mm=0.0,
                     power_awg=16, power_len_m=0.20, connectors=2, cross_turntable="否",
                     note="控制盒 → 躯干枢纽（总线与 12 V 主干并行）"))
    with open(os.path.join(OUT, "harness-routing.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(dist[0])); w.writeheader(); w.writerows(dist)

    # ---------- 线束总重与占位
    copper_mm2 = {16: 1.31, 18: 0.823, 20: 0.518, 22: 0.326, 24: 0.205, 26: 0.129}
    tot_len = sum(d["signal_len_m"] * d["seg_count"] / max(d["seg_count"], 1) for d in dist
                  if d["seg_count"])
    sig_len = sum(d["signal_len_m"] for d in dist)
    pwr_len = sum(d["power_len_m"] for d in dist)
    # 3 芯 × (22+22+26 AWG) 的铜截面
    a_sig = (copper_mm2[22] * 2 + copper_mm2[26]) * 1e-6
    mass_sig = 8900 * a_sig * sig_len
    mass_pwr = 8900 * copper_mm2[18] * 1e-6 * pwr_len * 2
    with open(os.path.join(OUT, "harness-mass.csv"), "w", newline="", encoding="utf-8") as f:
        f.write("item,value,unit\n")
        f.write(f"信号线总长,{sig_len:.2f},m\n")
        f.write(f"供电线总长（含回报）,{pwr_len:.2f},m\n")
        f.write(f"信号线铜重,{mass_sig*1000:.0f},g\n")
        f.write(f"供电线铜重,{mass_pwr*1000:.0f},g\n")
        f.write(f"接插件总数,{sum(d['connectors'] for d in dist)},个\n")

    geom = dict(bundle_od_mm=round(loop_geometry(HARNESS["wires"])[0], 2),
                fill_pct=round(loop_geometry(HARNESS["wires"])[2]
                               / (np.pi * (SHAFT["bore_mm"] / 2) ** 2) * 100, 1))
    json.dump(dict(loop=rows, routing=dist, geom=geom,
                   mass=dict(sig_g=round(mass_sig * 1000), pwr_g=round(mass_pwr * 1000))),
              open(os.path.join(OUT, "harness-summary.json"), "w"), indent=2, ensure_ascii=False)

    print("== 中空轴回环 ==")
    for r in rows:
        if r["bore_mm"] in (8.0, 10.0) and r["layout"] == "捆成一束" and r["insulation"] == "PVC":
            print(f"  {r['cfg'][:3]} Ø{r['bore_mm']:.0f} {r['layout']} {r['insulation']}: "
                  f"外径 {r['bundle_od_mm']} mm，填充 {r['fill_pct']}%，"
                  f"γ {r['gamma_pct']}% → {r['cycles']} 次 ({r['pass_1e5']})")
    print("== 25 路走线分布 ==")
    for d in dist:
        print(f"  {d['zone']:6s} {d['nodes']:2d} 节点  信号 {d['signal_len_m']:.2f} m  "
              f"供电 {d['power_awg']} AWG × {d['power_len_m']:.2f} m  接插件 {d['connectors']}")
    print(f"  信号线总长 {sig_len:.2f} m，供电 {pwr_len:.2f} m，"
          f"铜重 {(mass_sig+mass_pwr)*1000:.0f} g，接插件 {sum(d['connectors'] for d in dist)} 个")


if __name__ == "__main__":
    main()
