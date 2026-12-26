"""2) 供电仿真：25 舵机的保持/启动/堵转电流、峰值、星型 vs 菊花链线损压降、
   软启动与分组使能、保险 I²t、储能缓冲、以及"运动预算"（同时启动关节数上限）"""
import csv, json, os
import numpy as np
from params import (SERVOS, JOINTS, FRICTION_CREDIT, TORQUE_CAP, ADAPTER, FUSE,
                    ESTOP_R, PMOS_R, BULK_CAP, POWER_TREE, AWG_R, CONN_R,
                    CHAIN_SEG, STORE_ENERGY_J, V_BUS, RESERVED)

OUT = os.path.join(os.path.dirname(__file__), "out")
os.makedirs(OUT, exist_ok=True)

TAU_LOAD = 0.030          # 阶跃指令下力矩从饱和衰减到巡航的时间常数 (s)


def srv(j):
    return SERVOS[j["servo"]]


def i_of(j, tau_out):
    s = srv(j)
    return min(s["i_nl"] + max(tau_out, 0.0) / s["kt_eff"], s["i_stall"])


def i_hold(j, factor=1.0):
    """保持电流：静力矩需求 × factor，扣除静摩擦承担的部分"""
    return i_of(j, j["hold"] * factor * (1 - FRICTION_CREDIT))


def i_start(j):
    """启动电流：力矩上限（60% 堵转）扣静摩擦后所需电流"""
    tau_cap = TORQUE_CAP * srv(j)["tau_s"] * (1 - FRICTION_CREDIT)
    return i_of(j, max(tau_cap, j["hold"]))


def joint_three_tier():
    rows = []
    for j in JOINTS:
        cap = TORQUE_CAP * srv(j)["tau_s"] * (1 - FRICTION_CREDIT)
        rows.append(dict(idx=j["idx"], joint=j["name"], servo=j["servo"], bus=j["bus"],
                         id=j["id"], limb=j["limb"],
                         hold_tau=round(j["hold"] * (1 - FRICTION_CREDIT), 4),
                         cap_tau=round(cap, 4),
                         margin=round(cap / j["hold"], 2),
                         i_hold=round(i_hold(j), 3), i_start=round(i_start(j), 3),
                         i_stall=srv(j)["i_stall"],
                         start_hold_ratio=round(i_start(j) / i_hold(j), 2)))
    return rows


def hold_modes():
    out = []
    for tag, f in [("卸力（扭矩关，电子静耗）", 0.0), ("静音保持 30%", 0.30), ("精确保持 100%", 1.00)]:
        tot = 0.0
        by = {}
        for j in JOINTS:
            i = SERVOS[j["servo"]]["i_q"] if f == 0 else i_hold(j, f)
            tot += i
            by[j["limb"]] = by.get(j["limb"], 0.0) + i
        out.append(dict(mode=tag, total_a=round(tot, 2), power_w=round(tot * V_BUS, 1),
                        per_joint_ma=round(tot / len(JOINTS) * 1000),
                        **{f"i_{k}": round(v, 2) for k, v in by.items()}))
    # 仅空载（力矩零但舵机使能）—— 25 只舵机的下限
    i_nl = sum(srv(j)["i_nl"] for j in JOINTS)
    out.append(dict(mode="使能但不加力矩（空载下限）", total_a=round(i_nl, 2),
                    power_w=round(i_nl * V_BUS, 1),
                    per_joint_ma=round(i_nl / len(JOINTS) * 1000)))
    return out


def hold_sensitivity():
    rows = []
    for fc in [0.30, 0.40, 0.50, 0.60]:
        tot = sum(SERVOS[j["servo"]]["i_nl"] + j["hold"] * (1 - fc) / SERVOS[j["servo"]]["kt_eff"]
                  for j in JOINTS)
        rows.append(dict(friction_credit=fc, total_a=round(tot, 2), power_w=round(tot * V_BUS, 1)))
    return rows


# ------------------------------------------------------------------ 线损网络
def branch_currents(jid_currents):
    """按分区汇总电流，返回 {zone: [每节点电流]}"""
    by = {z: [] for z in POWER_TREE}
    for j, i in zip(JOINTS, jid_currents):
        by[j["bus"]].append(i)
    for k in by:
        # 保持关节顺序：按 id 排列，靠近枢纽的先
        order = [j for j in JOINTS if j["bus"] == k]
        by[k] = [i for j, i in zip(order, by[k])]
    return by


def star_voltages(jid_currents, v_src=V_BUS):
    by = branch_currents(jid_currents)
    i_tr = sum(sum(v) for v in by.values())
    awg, ln, _ = POWER_TREE["trunk"]
    r_tr = AWG_R[awg] * ln * 2 + CONN_R
    v_hub = v_src - r_tr * i_tr
    rows = []
    for z, cur in by.items():
        if z == "trunk":
            continue
        awg, ln, fuse_a = POWER_TREE[z]
        n = max(len(cur), 1)
        seg = ln / n
        r_seg = AWG_R[awg] * seg * 2 + CONN_R
        v = v_hub
        order = [j for j in JOINTS if j["bus"] == z]
        for k, (j, i) in enumerate(zip(order, cur)):
            v -= r_seg * sum(cur[k:])
            rows.append(dict(zone=z, node=j["id"], joint=j["name"], current_a=round(i, 3),
                             voltage_v=round(v, 3), drop_mv=round((v_src - v) * 1000),
                             branch_sum_a=round(sum(cur), 2), fuse_a=fuse_a))
    # 躯干三轴挂在枢纽上
    awg, ln, fuse_a = POWER_TREE["trunk"]
    cur = by["trunk"]
    r_seg = AWG_R[awg] * (ln / max(len(cur), 1)) * 2 + CONN_R
    v = v_hub
    order = [j for j in JOINTS if j["bus"] == "trunk"]
    for k, (j, i) in enumerate(zip(order, cur)):
        v -= r_seg * sum(cur[k:])
        rows.append(dict(zone="trunk", node=j["id"], joint=j["name"], current_a=round(i, 3),
                         voltage_v=round(v, 3), drop_mv=round((v_src - v) * 1000),
                         branch_sum_a=round(sum(cur), 2), fuse_a=fuse_a))
    return rows, v_hub


def chain_voltages(jid_currents, v_src=V_BUS):
    """对照：25 节点串成一条菊花链（18 AWG 去 + 20 AWG 回，3.2 m 分 25 段）"""
    n = len(jid_currents)
    seg = CHAIN_SEG["seg_len_m"]
    r_seg = (CHAIN_SEG["r_per_m"] + AWG_R[CHAIN_SEG["return_awg"]]) * seg + CONN_R
    pre = FUSE["r"] + ESTOP_R + PMOS_R
    v = v_src - pre * sum(jid_currents)
    rows = []
    for k, (j, i) in enumerate(zip(JOINTS, jid_currents)):
        v -= r_seg * sum(jid_currents[k:])
        rows.append(dict(idx=k + 1, joint=j["name"], current_a=round(i, 3),
                         voltage_v=round(v, 3), drop_mv=round((v_src - v) * 1000)))
    return rows, r_seg * n


# ------------------------------------------------------------------ 上电仿真
def simulate(cc_pre=4.0, cc_run=7.0, grouping=True, group_size=5, group_gap=0.040,
             precharge=0.020, dur=0.9, dt=2e-5, initial_v=0.0):
    """两阶段上电：① 舵机卸力，恒流 cc_pre 把母线电容充满；② 分组使能舵机力矩，
    之后母线限流抬到 cc_run（必须 > 25 台的保持电流，否则母线上不去）。"""
    n = len(JOINTS)
    c_tot = BULK_CAP["n"] * BULK_CAP["uf"] * 1e-6 + sum(srv(j)["cap_uf"] * 1e-6 for j in JOINTS)
    r_pre = FUSE["r"] + ESTOP_R + PMOS_R
    t_en = (np.array([precharge + group_gap * (i // group_size) for i in range(n)])
            if grouping else np.full(n, precharge))
    t = np.arange(0, dur, dt)
    v = initial_v
    i_ad = np.zeros_like(t); v_bus = np.zeros_like(t); v_end = np.zeros_like(t)
    loads = [i_hold(j) for j in JOINTS]
    i_hold_tot = sum(loads)
    for k, tk in enumerate(t):
        i_cap = cc_pre if v < 11.5 else ADAPTER["i_max"]
        if tk >= precharge:
            i_cap = max(i_cap, cc_run) if v < 11.5 else ADAPTER["i_max"]
        r_src = ADAPTER["r_out"] + r_pre
        il = [loads[i] if tk >= t_en[i] else 0.0 for i in range(n)]
        i_src = min((ADAPTER["v"] - v) / max(r_src, 1e-4), i_cap)
        v = max(v + (i_src - sum(il)) / c_tot * dt, 0.0)
        i_ad[k] = i_src; v_bus[k] = v
        v_end[k] = v - sum(il) * 0.05
    idx = np.where(v_bus >= 11.0)[0]
    t_rise = float(t[idx[0]] * 1e3) if len(idx) else float("nan")
    return dict(t=t, i=i_ad, v=v_bus, peak=float(i_ad.max()), t_rise=t_rise,
                i2t=float(np.sum(i_ad ** 2) * dt),
                over10=float(np.sum(i_ad > 10.0) * dt * 1e3),
                v_min=float(v_bus[t > 0.4].min()),
                c_tot=c_tot, i_hold_tot=i_hold_tot)


SCEN = {
    "S1 无软启动·25 只直接使能": dict(cc_pre=ADAPTER["i_max"], cc_run=ADAPTER["i_max"],
                                      grouping=False, precharge=0.010),
    "S2 恒流 4A 预充 + 一次使能": dict(cc_pre=4.0, cc_run=7.0, grouping=False),
    "S3 恒流 4A 预充 + 分组 5 只/40ms（推荐）": dict(cc_pre=4.0, cc_run=7.0, grouping=True),
    "S4 恒流 4A 预充 + 分组 3 只/30ms": dict(cc_pre=4.0, cc_run=7.0, grouping=True,
                                             group_size=3, group_gap=0.030),
    "S5 12V/10A 适配器 + 分组 5 只": dict(cc_pre=3.5, cc_run=6.5, grouping=True),
}


def dance_set(k=12):
    """按"大关节优先 + 四肢对称"排序，取前 k 个作为同时动作的关节"""
    pri = [7, 13, 19, 22, 2, 1, 20, 23, 10, 16, 4, 5, 8, 14, 9, 15, 11, 17, 3, 6, 12, 18, 21, 24, 25]
    return set(pri[:min(k, len(pri))])


def peak_current(k_move):
    mv = dance_set(k_move)
    return sum(i_start(j) if j["idx"] in mv else i_hold(j) for j in JOINTS)


def main():
    three = joint_three_tier()
    with open(os.path.join(OUT, "power-joints.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(three[0])); w.writeheader(); w.writerows(three)

    hm = hold_modes()
    with open(os.path.join(OUT, "power-hold.csv"), "w", newline="", encoding="utf-8") as f:
        keys = ["mode", "total_a", "power_w", "per_joint_ma"]
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader(); w.writerows(hm)

    sens = hold_sensitivity()
    with open(os.path.join(OUT, "power-hold-sensitivity.csv"), "w", newline="") as f:
        f.write("静摩擦承担比例,25台合计_A,功率_W\n")
        for s in sens:
            f.write(f"{s['friction_credit']},{s['total_a']},{s['power_w']}\n")

    # 峰值 vs 同时启动关节数（运动预算）
    mb = []
    for k in range(1, 26):
        mb.append(dict(move=k, peak_a=round(peak_current(k), 2)))
    with open(os.path.join(OUT, "power-motion-budget.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(mb[0])); w.writeheader(); w.writerows(mb)

    # 上电
    res = {k: simulate(**v) for k, v in SCEN.items()}
    ss = []
    for k, r in res.items():
        ss.append(dict(scenario=k, peak_a=round(r["peak"], 2), t_to_11v_ms=round(r["t_rise"], 1),
                       over10A_ms=round(r["over10"], 1), i2t=round(r["i2t"], 1),
                       fuse_margin=round(FUSE["i2t"] / max(r["i2t"], 1e-9), 1),
                       verdict=("贴适配器 CC 点" if r["peak"] > ADAPTER["i_max"] - 0.05 else "通过")))
    with open(os.path.join(OUT, "power-softstart.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(ss[0])); w.writeheader(); w.writerows(ss)
    for tag, k in [("none", "S1 无软启动·25 只直接使能"),
                   ("cc", "S2 恒流 4A 预充 + 一次使能"),
                   ("group", "S3 恒流 4A 预充 + 分组 5 只/40ms（推荐）"),
                   ("group3", "S4 恒流 4A 预充 + 分组 3 只/30ms"),
                   ("ad10", "S5 12V/10A 适配器 + 分组 5 只")]:
        r = res[k]
        with open(os.path.join(OUT, f"power-profile-{tag}.csv"), "w") as f:
            f.write("t_ms,i_adapter_a,v_bus_v\n")
            step = max(1, len(r["t"]) // 4000)
            for i in range(0, len(r["t"]), step):
                f.write(f"{r['t'][i]*1e3:.3f},{r['i'][i]:.3f},{r['v'][i]:.3f}\n")

    # 线损：12 关节同时启的动作峰值
    mv = dance_set(12)
    cur = [i_start(j) if j["idx"] in mv else i_hold(j) for j in JOINTS]
    star, v_hub = star_voltages(cur)
    chain, r_chain = chain_voltages(cur)
    with open(os.path.join(OUT, "power-droop.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["节点顺序", "关节", "分区", "电流_A", "星型电压_V", "星型压降_mV",
                    "菊花链电压_V", "菊花链压降_mV"])
        limb_of = {j["name"]: j["limb"] for j in JOINTS}
        for i, (s, c) in enumerate(zip(star, chain)):
            w.writerow([i + 1, s["joint"], limb_of[s["joint"]], s["current_a"],
                        s["voltage_v"], s["drop_mv"], c["voltage_v"], c["drop_mv"]])

    br = []
    for z, (awg, ln, fa) in POWER_TREE.items():
        zc = [i for j, i in zip(JOINTS, cur) if j["bus"] == z]
        tot = sum(zc)
        r = AWG_R[awg] * ln * 2
        br.append(dict(zone=z, nodes=len(zc), sum_a=round(tot, 2), awg=awg,
                       r_mohm=round(r * 1000, 1), p_loss_w=round(tot ** 2 * r, 3),
                       efuse_a=fa, headroom=round(fa / max(tot, 1e-3), 2)))
    with open(os.path.join(OUT, "power-branches.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(br[0])); w.writeheader(); w.writerows(br)

    total_i = sum(cur)
    p_star = sum(b["p_loss_w"] for b in br)
    p_chain = total_i ** 2 * r_chain
    with open(os.path.join(OUT, "power-loss.csv"), "w", newline="", encoding="utf-8") as f:
        f.write("item,value,unit\n")
        f.write(f"峰值总电流（12 关节启）,{total_i:.2f},A\n")
        f.write(f"星型链路总损耗,{p_star:.2f},W\n")
        f.write(f"菊花链链路总损耗,{p_chain:.2f},W\n")
        f.write(f"星型最大压降,{max(r['drop_mv'] for r in star)},mV\n")
        f.write(f"菊花链最大压降,{max(r['drop_mv'] for r in chain)},mV\n")
        f.write(f"星型末端电压,{min(r['voltage_v'] for r in star):.2f},V\n")
        f.write(f"菊花链末端电压,{min(r['voltage_v'] for r in chain):.2f},V\n")

    # 储能
    eta, v1, v2 = 0.85, 12.0, 6.0
    c_need = 2 * STORE_ENERGY_J / (eta * (v1 ** 2 - v2 ** 2))
    cells = int(np.ceil(12.6 / 2.7))
    with open(os.path.join(OUT, "power-energy.csv"), "w", newline="", encoding="utf-8") as f:
        f.write("item,value,unit\n")
        f.write(f"受控下降所需能量,{STORE_ENERGY_J:.0f},J\n")
        f.write(f"所需等效电容(12→6V,eta=0.85),{c_need:.2f},F\n")
        f.write(f"串联只数(2.7V 单体),{cells},只\n")
        f.write(f"单体容量,{c_need*cells:.1f},F\n")
        f.write(f"每只储能,{0.5*(c_need*cells)*2.7**2:.0f},J\n")

    summary = dict(joints=three, hold=hm, hold_sens=sens, motion_budget=mb,
                   softstart=ss, branches=br,
                   wire=dict(total_i=round(total_i, 2), p_star=round(p_star, 2),
                             p_chain=round(p_chain, 2),
                             drop_star=max(r["drop_mv"] for r in star),
                             drop_chain=max(r["drop_mv"] for r in chain)),
                   energy=dict(j=c_need, cells=cells, cell_f=round(c_need * cells, 1)))
    json.dump(summary, open(os.path.join(OUT, "power-summary.json"), "w"), indent=2,
              ensure_ascii=False)

    print("== 三档电流 ==")
    print(f"  25 台合计：保持 {sum(r['i_hold'] for r in three):.2f} A / "
          f"启动 {sum(r['i_start'] for r in three):.2f} A / "
          f"堵转 {sum(r['i_stall'] for r in three):.2f} A")
    for h in hm:
        print(f"  {h['mode']:22s} {h['total_a']:5.2f} A  {h['power_w']:5.1f} W")
    print("== 上电 ==")
    for s in ss:
        print(f"  {s['scenario']:36s} peak {s['peak_a']:5.2f} A  {s['t_to_11v_ms']:6.1f} ms  "
              f"I2t {s['i2t']:6.1f}  裕量 {s['fuse_margin']:5.1f}×")
    print(f"== 线损（{total_i:.2f} A 峰值）==")
    print(f"  星型：损耗 {p_star:.2f} W，最大压降 {max(r['drop_mv'] for r in star)} mV，"
          f"末端 {min(r['voltage_v'] for r in star):.2f} V")
    print(f"  单链：损耗 {p_chain:.2f} W，最大压降 {max(r['drop_mv'] for r in chain)} mV，"
          f"末端 {min(r['voltage_v'] for r in chain):.2f} V")
    print("== 运动预算（峰值电流）==")
    for k in [4, 6, 8, 10, 12, 16, 20, 25]:
        print(f"  {k:2d} 关节同时启动 → {peak_current(k):5.2f} A")
    print(f"== 储能：{STORE_ENERGY_J:.0f} J → {c_need:.2f} F → {cells}S × {c_need*cells:.1f} F ==")


if __name__ == "__main__":
    main()
