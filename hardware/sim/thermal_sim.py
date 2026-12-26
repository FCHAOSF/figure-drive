"""4) 热仿真：控制盒内发热（舵机不计入盒内）、25°C 环境、盒内温升与风扇判据"""
import json, os
import numpy as np
from params import BOX, HEAT, FAN_W, T_LIMIT_BOX_AIR, T_FAN_ON, T_FAN_OFF

OUT = os.path.join(os.path.dirname(__file__), "out")
os.makedirs(OUT, exist_ok=True)


def areas():
    w, h, d = BOX["w"], BOX["h"], BOX["d"]
    t = BOX["wall_mm"] / 1000
    a_ext = 2 * (w * h + w * d + h * d)
    a_int = 2 * ((w - 2 * t) * (h - 2 * t) + (w - 2 * t) * (d - 2 * t) + (h - 2 * t) * (d - 2 * t))
    a_mid = (a_ext + a_int) / 2
    return a_ext, a_int, a_mid


def resistances(fan=False):
    a_ext, a_int, a_mid = areas()
    r_int = 1.0 / (BOX["h_in_fan" if fan else "h_in_nat"] * a_int)
    r_wall = (BOX["wall_mm"] / 1000) / (BOX["k_wall"] * a_mid)
    r_ext = 1.0 / (BOX["h_ext"] * a_ext)
    return dict(r_int=r_int, r_wall=r_wall, r_ext=r_ext, r_total=r_int + r_wall + r_ext,
                a_ext=a_ext, a_int=a_int)


def heat(mode, i_bus):
    """盒内热源。i_bus 用于按 I²R 缩放配电/采样电阻损耗"""
    base = sum(v for k, v in HEAT.items() if "配电" not in k)
    p_pass = i_bus ** 2 * 0.015
    if mode == "idle":
        base -= 0.10          # Wi-Fi 空闲，射频功耗下降
    return base + p_pass


def run(mode="dance", i_bus=3.8, hours=4.0, dt=2.0, fan=True, leak=0.0, p_servo=0.0,
        t_amb=None, record=None):
    t_amb = BOX["t_amb"] if t_amb is None else t_amb
    r = resistances(fan=False)
    r_fan = resistances(fan=True)
    c = BOX["c_th"]
    p_box = heat(mode, i_bus) + leak * p_servo
    t = 0.0
    temp = t_amb
    fan_on = False
    res = []
    period_marks = []
    while t <= hours * 3600:
        rr = r_fan if fan_on else r
        p = p_box + (FAN_W if fan_on else 0.0)
        dT = temp - t_amb
        temp += (p - dT / rr["r_total"]) / c * dt
        if fan:
            if not fan_on and temp >= T_FAN_ON:
                fan_on = True; period_marks.append(t)
            elif fan_on and temp <= T_FAN_OFF:
                fan_on = False
        if record is not None:
            record.append((t / 60, temp, p, fan_on))
        res.append(temp)
        t += dt
    on_time = 0.0
    return dict(temp=temp, p_box=p_box, r=r, t_amb=t_amb, fan_on=fan_on,
                cycles=len(period_marks) // 2)


def main():
    a_ext, a_int, a_mid = areas()
    r0, r1 = resistances(False), resistances(True)

    p_idle = heat("idle", 1.9)
    p_hold = heat("hold", 1.9)
    p_dance = heat("dance", 3.8)

    rows = []
    for name, p in [("待机(Wi-Fi 空闲)", p_idle), ("保持(13 舵机 1.9A)", p_hold),
                    ("跳舞(峰值 3.8A)", p_dance)]:
        for fan, rr, tag in [(False, r0, "自然对流"), (True, r1, "40mm 风扇")]:
            pp = p + (FAN_W if fan else 0)
            dT = pp * rr["r_total"]
            rows.append(dict(mode=name, cooling=tag, p_w=round(pp, 2),
                             r_total=round(rr["r_total"], 2),
                             dT_k=round(dT, 1), t_air_c=round(BOX["t_amb"] + dT, 1),
                             verdict=("超标" if BOX["t_amb"] + dT > T_LIMIT_BOX_AIR else "达标")))
    with open(os.path.join(OUT, "thermal-budget.csv"), "w") as f:
        f.write(",".join(rows[0].keys()) + "\n")
        for r in rows:
            f.write(",".join(str(v) for v in r.values()) + "\n")

    # 30 min 连续跳舞的温升曲线（自然对流 + 风扇两版）
    rec_nf, rec_f = [], []
    sim_nf = run("dance", 3.8, hours=4.0, dt=2.0, fan=False, record=rec_nf)
    sim_f = run("dance", 3.8, hours=4.0, dt=2.0, fan=True, record=rec_f)
    with open(os.path.join(OUT, "thermal-curve.csv"), "w") as f:
        f.write("t_min,air_no_fan_c,air_fan_c,power_w\n")
        for (tm, tn, pn, _), (_, tf, _, _) in zip(rec_nf[::15], rec_f[::15]):
            f.write(f"{tm:.1f},{tn:.2f},{tf:.2f},{pn:.2f}\n")

    tau = r0["r_total"] * BOX["c_th"]
    t63 = tau * np.log(1 / (1 - 0.63))
    t95 = tau * np.log(1 / (1 - 0.95))
    reach30 = -tau * np.log(1 - (sim_nf["temp"] - BOX["t_amb"]) * 0.66 / (sim_nf["temp"] - BOX["t_amb"]))

    # 舵机热泄漏灵敏度（"舵机不计入盒内"这一前提的敏感性）
    sens = []
    p_servo_dance = 34.0     # 跳舞时 13 舵机总耗散估算 (W)，输入 45.7W、效率 ~25%
    for leak in [0.0, 0.05, 0.10, 0.15]:
        extra = leak * p_servo_dance
        p_tot = p_dance + extra
        t_nf = BOX["t_amb"] + p_tot * r0["r_total"]
        t_f = BOX["t_amb"] + (p_tot + FAN_W) * r1["r_total"]
        sens.append(dict(leak_pct=round(leak * 100, 1), extra_w=round(extra, 2),
                         p_box_w=round(p_tot, 2),
                         t_no_fan_c=round(t_nf, 1), t_with_fan_c=round(t_f, 1),
                         need_fan=("需要" if t_nf > T_FAN_ON else "不需要"),
                         verdict=("超标" if min(t_nf, t_f) > T_LIMIT_BOX_AIR else "达标")))
    with open(os.path.join(OUT, "thermal-sensitivity.csv"), "w") as f:
        f.write(",".join(sens[0].keys()) + "\n")
        for s in sens:
            f.write(",".join(str(v) for v in s.values()) + "\n")

    # 风扇启停占空比（迟滞 40/35）
    rec = []
    s_f = run("dance", 3.8, hours=2.0, dt=1.0, fan=True, record=rec)
    fan_on = sum(1 for _, _, _, f in rec if f) / len(rec) * 100

    # 45°C 盒内空气限值对应的最大允许盒内热源
    p_max_nf = (T_LIMIT_BOX_AIR - BOX["t_amb"]) / r0["r_total"]
    p_max_f = (T_LIMIT_BOX_AIR - BOX["t_amb"]) / r1["r_total"] - FAN_W

    print(f"表面积 外 {a_ext*1e4:.0f} cm² / 内 {a_int*1e4:.0f} cm²")
    print(f"热阻：R_int {r0['r_int']:.2f} + R_wall {r0['r_wall']:.3f} + R_ext {r0['r_ext']:.2f}"
          f" = {r0['r_total']:.2f} K/W（风扇 {r1['r_total']:.2f}）")
    print(f"盒内热源：待机 {p_idle:.2f} W / 保持 {p_hold:.2f} W / 跳舞 {p_dance:.2f} W")
    print(f"稳态：跳舞 自然对流 ΔT {p_dance*r0['r_total']:.1f} K → {BOX['t_amb']+p_dance*r0['r_total']:.1f} °C；"
          f"风扇 ΔT {(p_dance+FAN_W)*r1['r_total']:.1f} K → {BOX['t_amb']+(p_dance+FAN_W)*r1['r_total']:.1f} °C")
    print(f"时间常数 τ={tau/60:.1f} min，30 min 只走到稳态的 {1-np.exp(-1800/tau):.0%}，"
          f"需 {3*tau/60:.0f} min 才近似稳态")
    print(f"45°C 限值：无风扇允许 {p_max_nf:.2f} W，有风扇允许 {p_max_f:.2f} W")
    print(f"风扇占空比 {fan_on:.0f}%（跳舞工况，迟滞 {T_FAN_ON}/{T_FAN_OFF} °C）")
    print("舵机热泄漏敏感性：")
    for s in sens:
        print(f"  {s['leak_pct']:4.1f}% → 盒内 {s['p_box_w']:4.2f} W  无风扇 {s['t_no_fan_c']:5.1f} °C  "
              f"有风扇 {s['t_with_fan_c']:5.1f} °C  风扇{s['need_fan']}")

    json.dump(dict(rows=rows, sens=sens,
                   r=r0, r_fan=r1, p=dict(idle=p_idle, hold=p_hold, dance=p_dance),
                   tau_min=tau / 60, p_max_nf=p_max_nf, p_max_fan=p_max_f,
                   fan_duty_pct=fan_on,
                   steady=dict(no_fan=BOX["t_amb"] + p_dance * r0["r_total"],
                               fan=BOX["t_amb"] + (p_dance + FAN_W) * r1["r_total"])),
              open(os.path.join(OUT, "thermal-summary.json"), "w"), indent=2, ensure_ascii=False)


if __name__ == "__main__":
    main()
