"""2) 供电仿真：12V 母线 + 13 舵机的启动/堵转/保持电流、线损、跌落、软启动与限流策略

模型：集总 RC（母线电容 ‖ 13 只本地电容）+ 静态电阻梯形网络。
13 只本地电容与母线电容之间只隔 ~76 mΩ，链上 RC ≈0.8 ms，远快于关注的 ms 级动态，
合并为单一集总电容不会改变结论（节点跌落用静态梯形按瞬时电流分配，偏保守）。
"""
import json, os
import numpy as np
from params import (SERVOS, JOINTS, ADAPTER, FUSE, ESTOP_R, PMOS_R, BULK_CAP,
                    WIRE, R_RETURN_PER_M)

OUT = os.path.join(os.path.dirname(__file__), "out")
os.makedirs(OUT, exist_ok=True)

TAU_LOAD = 0.030        # 阶跃指令下力矩从饱和衰减到巡航的时间常数 (s)
FRICTION_CREDIT = 0.50  # 齿轮/输出静摩擦承担的比例（L4，区间 0.3–0.6）
TORQUE_CAP = 0.60       # 固件配置的输出力矩上限（‰ 堵转）


def servo_of(jid):
    return SERVOS[JOINTS[jid - 1][2]]


def joint_current(jid, tau_out):
    s = servo_of(jid)
    return min(s["i_nl"] + max(tau_out, 0) / s["kt_eff"], s["i_stall"])


def seg_resistance():
    per_seg = WIRE["length_m"] / WIRE["segs"]
    return per_seg * WIRE["r_per_m"] + per_seg * R_RETURN_PER_M + WIRE["conn_r"]


def load_currents(jid, hold, tk, t_move, moving, stall=False):
    """返回该关节在 tk 时刻的母线电流 (A)"""
    s = servo_of(jid)
    if stall:
        return s["i_stall"]
    if moving and tk >= t_move:
        tau_cap = TORQUE_CAP * s["tau_s"] * (1 - FRICTION_CREDIT)
        dtm = tk - t_move
        tau = hold + (tau_cap - hold) * np.exp(-dtm / TAU_LOAD)
        return joint_current(jid, tau)
    return joint_current(jid, hold)


def simulate(sc, dur=0.8, dt=2e-5):
    n = 13
    r_seg = seg_resistance()
    c_tot = BULK_CAP["n"] * BULK_CAP["uf"] * 1e-6 + sum(
        servo_of(i + 1)["cap_uf"] * 1e-6 for i in range(n))
    r_pre = FUSE["r"] + ESTOP_R + PMOS_R

    t_en = np.array([0.010 + 0.050 * (i // 3) for i in range(n)]) if sc.get("grouping") \
        else np.full(n, 0.010)
    t_move = sc.get("move_t0", 0.4)
    moving_set = set(sc.get("moving", []))

    t = np.arange(0, dur, dt)
    v = float(sc.get("initial_v", 0.0))
    i_ad = np.zeros_like(t); v_bus = np.zeros_like(t); v_end = np.zeros_like(t)
    i_load = np.zeros((len(t), n))

    for k, tk in enumerate(t):
        if sc.get("i_limit") and v < 11.5:      # 热插拔控制器：母线未充满前恒流
            i_cap = sc["i_limit"]
        else:
            i_cap = ADAPTER["i_max"]
        if sc.get("softstart"):
            r_ss = (22e-3 + (40.0 - 22e-3) * (1 - tk / sc["softstart"]) ** 3
                    if tk < sc["softstart"] else 22e-3)
        else:
            r_ss = 22e-3
        r_src = ADAPTER["r_out"] + r_pre + r_ss

        il = np.zeros(n)
        for j in range(n):
            if tk < t_en[j]:
                continue
            jid = j + 1
            hold = JOINTS[jid - 1][3] * (1 - FRICTION_CREDIT)
            il[j] = load_currents(jid, hold, tk, t_move, jid in moving_set,
                                  stall=(sc.get("stall_jid") == jid and tk >= t_move + 0.05))
        i_load[k] = il

        i_src = min((ADAPTER["v"] - v) / max(r_src, 1e-4), i_cap)
        v = max(v + (i_src - float(np.sum(il))) / c_tot * dt, 0.0)
        i_ad[k] = i_src; v_bus[k] = v
        v_end[k] = v - float(np.sum(r_seg * np.cumsum(il[::-1])[::-1]))

    # 到 11 V 的时刻
    idx = np.where(v_bus >= 11.0)[0]
    t_rise = float(t[idx[0]] * 1e3) if len(idx) else float("nan")
    op = t > 0.35
    i2t = float(np.sum(i_ad ** 2) * dt)
    return dict(t=t, i_ad=i_ad, v_bus=v_bus, v_end=v_end, i_load=i_load, dt=dt,
                i2t=i2t, r_seg=r_seg, c_tot=c_tot, t_rise=t_rise,
                peak=float(i_ad.max()), peak_1ms=float(np.convolve(i_ad, np.ones(50) / 50, "valid").max()),
                v_min_op=float(v_bus[op].min()) if op.any() else float("nan"),
                v_end_min=float(v_end[op].min()) if op.any() else float("nan"),
                over5_ms=float(np.sum(i_ad > 5.0) * dt * 1e3))


DANCE8 = [1, 2, 5, 6, 7, 9, 10, 11]
SCEN = {
    "S1 冷启动·无软启动": dict(moving=[]),
    "S2 冷启动·100ms RC 软启动": dict(softstart=0.100, moving=[]),
    "S3 100ms 软启动+分组(3/50ms)": dict(softstart=0.100, grouping=True, moving=[]),
    "S4 恒流 3A 充满+分组（推荐）": dict(i_limit=3.0, grouping=True, moving=[]),
    "S5 舞蹈·8 关节同时启": dict(moving=DANCE8, move_t0=0.20, initial_v=12.0),
    "S6 舞蹈·13 关节同时启": dict(moving=[j[0] for j in JOINTS], move_t0=0.20, initial_v=12.0),
    "S7 单关节堵转故障": dict(moving=DANCE8, move_t0=0.20, initial_v=12.0, stall_jid=5),
}


def hold_table():
    rows = []
    for tag, factor in [("卸载(扭矩关)", 0.0), ("静音保持 30%", 0.30),
                        ("精确保持 100%", 1.00), ("文档口径 §3.2", None)]:
        tot = 0.0
        for jid, name, st, tau_hold, *_ in JOINTS:
            if factor is None:
                i = 0.30 / 13
            elif factor == 0.0:
                i = 0.0
            else:
                i = servo_of(jid)["i_nl"] + tau_hold * factor * (1 - FRICTION_CREDIT) / servo_of(jid)["kt_eff"]
            tot += i
        rows.append(dict(mode=tag, total_a=round(tot, 3), power_w=round(tot * 12, 1),
                         per_servo_ma=round(tot / 13 * 1000)))
    return rows


def joint_states():
    """每个关节的 保持/启动/堵转 三档电流"""
    rows = []
    for jid, name, st, tau_hold, vmax, *_ in JOINTS:
        s = SERVOS[st]
        hold = tau_hold * (1 - FRICTION_CREDIT)
        i_hold = joint_current(jid, hold)
        tau_cap = TORQUE_CAP * s["tau_s"] * (1 - FRICTION_CREDIT)
        i_start = joint_current(jid, max(tau_cap, hold))
        rows.append(dict(joint=name, servo=st, tau_hold=round(hold, 4),
                         i_hold=round(i_hold, 3), i_start=round(i_start, 3),
                         i_stall=s["i_stall"], ratio_start=round(i_start / i_hold, 2)))
    return rows


def droop_profile(il):
    r = seg_resistance()
    r_loop = 0.30 * WIRE["r_per_m"] * 2 + 0.010
    pre = FUSE["r"] + ESTOP_R + PMOS_R + r_loop
    v = [ADAPTER["v"] - pre * float(np.sum(il))]
    for j in range(13):
        v.append(v[-1] - r * float(np.sum(il[j:])))
    return np.array(v[1:])


def main():
    res = {}
    for name, sc in SCEN.items():
        res[name] = simulate(sc)

    hold = hold_table()
    with open(os.path.join(OUT, "power-hold.csv"), "w") as f:
        f.write("模式,13台合计_A,功率_W,单台平均_mA,判决\n")
        for h in hold:
            verdict = "超 R-PERF-22(≤10W)" if h["power_w"] > 10 else "达标"
            f.write(f"{h['mode']},{h['total_a']},{h['power_w']},{h['per_servo_ma']},{verdict}\n")

    js = joint_states()
    with open(os.path.join(OUT, "power-joints.csv"), "w") as f:
        f.write("joint,servo,hold_tau_Nm,i_hold_A,i_start_A,i_stall_A,start_hold_ratio\n")
        for r in js:
            f.write(f"{r['joint']},{r['servo']},{r['tau_hold']},{r['i_hold']},"
                    f"{r['i_start']},{r['i_stall']},{r['ratio_start']}\n")

    rows = []
    for name in SCEN:
        r = res[name]
        rows.append(dict(scenario=name, peak_a=round(r["peak"], 2),
                         peak_1ms_a=round(r["peak_1ms"], 2),
                         v_min_op=round(r["v_min_op"], 2),
                         v_node13_min=round(r["v_end_min"], 2),
                         t_to_11v_ms=round(r["t_rise"], 1),
                         over5_ms=round(r["over5_ms"], 1),
                         i2t=round(r["i2t"], 1),
                         fuse_margin=round(FUSE["i2t"] / max(r["i2t"], 1e-9), 1),
                         verdict=("贴适配器 CC 点(无余量)" if r["peak"] > ADAPTER["i_max"] - 1e-6
                                  else "通过")))
    with open(os.path.join(OUT, "power-budget.csv"), "w") as f:
        f.write(",".join(rows[0].keys()) + "\n")
        for r in rows:
            f.write(",".join(str(v) for v in r.values()) + "\n")

    for tag, key in [("no_soft", "S1 冷启动·无软启动"),
                     ("soft", "S2 冷启动·100ms RC 软启动"),
                     ("soft_group", "S3 100ms 软启动+分组(3/50ms)"),
                     ("limited", "S4 恒流 3A 充满+分组（推荐）"),
                     ("dance", "S5 舞蹈·8 关节同时启"),
                     ("stall", "S7 单关节堵转故障")]:
        r = res[key]
        with open(os.path.join(OUT, f"power-profile-{tag}.csv"), "w") as f:
            f.write("t_ms,i_adapter_a,v_bus_v,v_node13_v\n")
            step = max(1, len(r["t"]) // 4000)
            for k in range(0, len(r["t"]), step):
                f.write(f"{r['t'][k]*1e3:.3f},{r['i_ad'][k]:.3f},{r['v_bus'][k]:.3f},"
                        f"{r['v_end'][k]:.3f}\n")

    r5 = res["S5 舞蹈·8 关节同时启"]
    k_peak = int(np.argmax(r5["i_ad"]))
    prof = r5["i_load"][k_peak]
    vprof = droop_profile(prof)
    with open(os.path.join(OUT, "power-droop.csv"), "w") as f:
        f.write("node,joint,current_a,voltage_v,drop_mv\n")
        for j in range(13):
            f.write(f"{j+1},{JOINTS[j][1]},{prof[j]:.3f},{vprof[j]:.3f},"
                    f"{(ADAPTER['v']-vprof[j])*1000:.0f}\n")

    total_i = float(np.sum(prof))
    r_chain = seg_resistance() * 13 + 0.05
    p_wire = total_i ** 2 * r_chain
    with open(os.path.join(OUT, "power-loss.csv"), "w") as f:
        f.write("item,value,unit\n")
        f.write(f"峰值总电流,{total_i:.2f},A\n")
        f.write(f"链路总电阻(含回环),{r_chain*1000:.1f},mOhm\n")
        f.write(f"线损(峰值),{p_wire:.2f},W\n")
        f.write(f"末端节点电压,{vprof[-1]:.2f},V\n")
        f.write(f"最大跌落,{(ADAPTER['v']-vprof.min())*1000:.0f},mV\n")

    with open(os.path.join(OUT, "power-softstart.csv"), "w") as f:
        f.write("case,peak_a,peak_1ms_a,>5A时长_ms,到11V时刻_ms,i2t,fuse_margin\n")
        for k in ["S1 冷启动·无软启动", "S2 冷启动·100ms RC 软启动",
                  "S3 100ms 软启动+分组(3/50ms)", "S4 恒流 3A 充满+分组（推荐）"]:
            r = res[k]
            f.write(f"{k},{r['peak']:.2f},{r['peak_1ms']:.2f},{r['over5_ms']:.1f},"
                    f"{r['t_rise']:.1f},{r['i2t']:.1f},{FUSE['i2t']/r['i2t']:.1f}\n")

    # 静摩擦折减灵敏度（保持电流的主不确定项）
    sens = []
    for fc in [0.30, 0.40, 0.50, 0.60]:
        tot = sum(servo_of(jid)["i_nl"] + JOINTS[jid - 1][3] * (1 - fc) / servo_of(jid)["kt_eff"]
                  for jid in range(1, 14))
        sens.append(dict(friction_credit=fc, total_a=round(tot, 2), power_w=round(tot * 12, 1)))
    with open(os.path.join(OUT, "power-hold-sensitivity.csv"), "w") as f:
        f.write("静摩擦承担比例,13台合计_A,功率_W\n")
        for s_ in sens:
            f.write(f"{s_['friction_credit']},{s_['total_a']},{s_['power_w']}\n")

    e_need = 10.0 * 5.0
    eff, v1, v2 = 0.85, 12.0, 6.0
    c_need = 2 * e_need / (eff * (v1 ** 2 - v2 ** 2))
    cells = int(np.ceil(12.6 / 2.7))
    with open(os.path.join(OUT, "power-energy.csv"), "w") as f:
        f.write("item,value,unit\n")
        f.write(f"受控下降所需能量,{e_need:.0f},J\n")
        f.write(f"所需电容(12→6V,eta={eff}),{c_need:.2f},F\n")
        f.write(f"串联只数(2.7V 单体,留 12.6V),{cells},只\n")
        f.write(f"单体容量({cells}S 达成 {c_need:.2f}F),{c_need*cells:.1f},F\n")
        f.write(f"等体积能量密度校验(5F/2.7V×{cells}),{0.5*(5/cells)*(cells*2.7)**2:.0f},J\n")

    print("\n保持电流：")
    for h in hold:
        print(f"  {h['mode']:14s} {h['total_a']:5.2f} A  {h['power_w']:5.1f} W  ({h['per_servo_ma']:3d} mA/台)")
    print("\n工况峰值：")
    for r in rows:
        print(f"  {r['scenario']:30s} peak {r['peak_a']:5.2f} A  Vmin {r['v_min_op']:5.2f} V  "
              f"到11V {r['t_to_11v_ms']:6.1f} ms  I2t {r['i2t']:5.1f}  {r['verdict']}")
    print(f"\n跳舞8关节：总流 {total_i:.2f} A，线损 {p_wire:.2f} W，"
          f"末端 {vprof[-1]:.2f} V，最大跌落 {(ADAPTER['v']-vprof.min())*1000:.0f} mV")
    print("保持电流-静摩擦灵敏度：" + "  ".join(
        f"{s_['friction_credit']*100:.0f}%→{s_['total_a']:.2f}A" for s_ in sens))
    print(f"储能：{e_need:.0f} J → C={c_need:.2f} F → {cells}S×{c_need*cells:.1f}F 单体")
    print("\n关节三档电流：")
    for r in js:
        print(f"  {r['joint']:26s} hold {r['i_hold']:.3f}  start {r['i_start']:.3f}  "
              f"stall {r['i_stall']:.2f}")

    json.dump(dict(rows=rows, hold=hold, joints=js, hold_sens=sens,
                   energy=dict(E_need_j=e_need, C_need_f=round(c_need, 2), cells=cells,
                               cell_f=round(c_need * cells, 1)),
                   wire=dict(total_i=total_i, p_wire=round(p_wire, 2),
                             v_end=float(vprof[-1]),
                             droop_mv=float((ADAPTER["v"] - vprof.min()) * 1000))),
              open(os.path.join(OUT, "power-summary.json"), "w"), indent=2, ensure_ascii=False)


if __name__ == "__main__":
    main()
