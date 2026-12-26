"""4) 热仿真：25 轴的两个热场
   (a) 控制盒内（盒子变大、7 路 eFuse 上板）
   (b) 手办/外骨骼包络（25 轴新增判据：R-PERF-20 壳 ≤55 °C / 硅胶接触面 ≤45 °C）
   (c) 保持策略对比：连续精确保持 / 连续静音保持 / 点动保持 / 抱闸卸力
   (d) 三种散热配置下的"连续动作关节数"上限

功率口径（与 power_sim 一致）：
  P_elec = V_bus × I，I = i_nl + τ/Kt（保持）或 i_nl + (τ_cap−τ_hold)×load_frac/Kt（动作）
  保持工况：全部电功率变热（无机械功）；动作工况：按 (1−η_mech) 折算。
"""
import csv, json, os
import numpy as np
from params import (BOX, HEAT, FAN_W, T_LIMIT_BOX_AIR, T_FAN_ON, T_FAN_OFF,
                    FIG, JOINTS, SERVOS, FRICTION_CREDIT, TORQUE_CAP, V_BUS)

OUT = os.path.join(os.path.dirname(__file__), "out")
os.makedirs(OUT, exist_ok=True)
ETA_MECH = 0.35


# ------------------------------------------------------------------ 盒内
def areas():
    w, h, d = BOX["w"], BOX["h"], BOX["d"]
    t = BOX["wall_mm"] / 1000
    a_ext = 2 * (w * h + w * d + h * d)
    a_int = 2 * ((w - 2 * t) * (h - 2 * t) + (w - 2 * t) * (d - 2 * t) + (h - 2 * t) * (d - 2 * t))
    return a_ext, a_int, (a_ext + a_int) / 2


def resistances(fan=False):
    a_ext, a_int, a_mid = areas()
    r_int = 1.0 / (BOX["h_in_fan" if fan else "h_in_nat"] * a_int)
    r_wall = (BOX["wall_mm"] / 1000) / (BOX["k_wall"] * a_mid)
    r_ext = 1.0 / (BOX["h_ext"] * a_ext)
    return dict(r_int=r_int, r_wall=r_wall, r_ext=r_ext, r_total=r_int + r_wall + r_ext)


def box_heat(i_bus):
    base = sum(v for k, v in HEAT.items() if "I²R" not in k and "eFuse" not in k)
    return base + i_bus ** 2 * 0.020 + 7 * 0.014 * (i_bus / 7) ** 2


# ------------------------------------------------------------------ 单只舵机功率
def p_elec(j, mode, load_frac=None):
    s = SERVOS[j["servo"]]
    lf = FIG["load_frac"] if load_frac is None else load_frac
    if mode == "off":
        return 0.0
    if mode == "idle":
        return V_BUS * s["i_q"]
    if mode == "hold30":
        return V_BUS * (s["i_nl"] + j["hold"] * 0.30 * (1 - FRICTION_CREDIT) / s["kt_eff"])
    if mode == "hold100":
        return V_BUS * (s["i_nl"] + j["hold"] * (1 - FRICTION_CREDIT) / s["kt_eff"])
    if mode == "move":
        tau_cap = TORQUE_CAP * s["tau_s"] * (1 - FRICTION_CREDIT)
        tau_avg = j["hold"] + (tau_cap - j["hold"]) * lf
        return V_BUS * (s["i_nl"] + max(tau_avg, 0.0) / s["kt_eff"])
    raise ValueError(mode)


def model_powers(move_k, rest_mode="idle", off_n=0, duty=1.0):
    """move_k 个关节在动作（占空比 duty），其余按 rest_mode；返回 (电功率, 耗散, 明细)"""
    p_in = p_diss = 0.0
    det = []
    for j in JOINTS:
        if j["idx"] <= off_n:
            pe = 0.0
            mode = "off"
        elif j["idx"] <= off_n + move_k:
            pe_m, pe_i = p_elec(j, "move"), p_elec(j, "idle")
            pe = duty * pe_m + (1 - duty) * pe_i
            mode = "move"
        else:
            pe = p_elec(j, rest_mode)
            mode = rest_mode
        pd = pe if mode != "move" else duty * pe * (1 - ETA_MECH) + (1 - duty) * pe
        p_in += pe
        p_diss += pd
        det.append(dict(joint=j["name"], servo=j["servo"], mode=mode,
                        p_in=round(pe, 2), p_diss=round(pd, 2)))
    return p_in, p_diss, det


# ------------------------------------------------------------------ 包络
COOLING = {
    "裸机自然对流 A=0.118m² h=8.5": dict(area=FIG["area_m2"], h=FIG["h_nat"]),
    "骨架兼散热器 A=0.160m² h=11": dict(area=FIG["area_boned_m2"], h=FIG["h_air_moving"]),
    "底座轴流风扇 A=0.160m² h=18": dict(area=FIG["area_boned_m2"], h=FIG["h_forced"]),
}


def r_fig(area=None, h=None):
    a = FIG["area_m2"] if area is None else area
    hh = FIG["h_nat"] if h is None else h
    return 1.0 / (hh * a)


def case_temps(p_list, area=None, h=None, bonded=True):
    r = r_fig(area, h)
    t_frame = FIG["t_amb"] + float(np.sum(p_list)) * r
    r_int = FIG["r_case_bonded"] if bonded else None
    out = []
    for j, p in zip(JOINTS, p_list):
        rc = (FIG["r_case_scs15"] if j["servo"] != "SCS0009" else FIG["r_case_scs0009"])
        r_eff = min(rc, (rc * r_int) / (rc + r_int)) if r_int else rc
        out.append(t_frame + p * r_eff)
    return t_frame, out


def main():
    # ---------- (a) 盒内
    r0, r1 = resistances(False), resistances(True)
    rows = []
    for name, i_bus in [("待机（卸力 0.9 A）", 0.9), ("保持 25 台（3.3 A）", 3.3),
                        ("舞蹈（峰值 9.4 A）", 9.4)]:
        p = box_heat(i_bus)
        for fan, rr, tag in [(False, r0, "自然对流"), (True, r1, "40 mm 风扇")]:
            pp = p + (FAN_W if fan else 0)
            dt = pp * rr["r_total"]
            rows.append(dict(mode=name, cooling=tag, p_w=round(pp, 2),
                             r_total=round(rr["r_total"], 2), dT_k=round(dt, 1),
                             t_air_c=round(BOX["t_amb"] + dt, 1),
                             verdict=("超标" if BOX["t_amb"] + dt > T_LIMIT_BOX_AIR else "达标")))
    with open(os.path.join(OUT, "thermal-box.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)

    # ---------- (b) 包络：同时动作关节数（其余卸力）
    fig_rows = []
    for k in range(0, 26):
        p_in, p_diss, det = model_powers(k, duty=1.0)
        tf1, tc1 = case_temps([d["p_diss"] for d in det])
        _, pd5, det5 = model_powers(k, duty=0.5)
        tf5, tc5 = case_temps([d["p_diss"] for d in det5])
        fig_rows.append(dict(move=k, p_in_w=round(p_in, 1), p_diss_w=round(p_diss, 1),
                             frame_c=round(tf1, 1), case_max_c=round(max(tc1), 1),
                             contact_c=round(tf1 + 2.0, 1),
                             p_diss_d50=round(pd5, 1), case_max_d50=round(max(tc5), 1),
                             contact_d50=round(tf5 + 2.0, 1),
                             case_ok=("通过" if max(tc1) <= FIG["t_case_limit"] else "超"),
                             contact_ok=("通过" if tf1 + 2.0 <= FIG["t_contact_limit"] else "超")))
    with open(os.path.join(OUT, "thermal-figure.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(fig_rows[0])); w.writeheader(); w.writerows(fig_rows)

    # ---------- (c) 三种散热配置 → 可连续动作的关节数上限
    cool_rows = []
    for cname, cfg in COOLING.items():
        kmax = {}
        for duty in (1.0, 0.5):
            kmax[duty] = 0
            for k in range(0, 26):
                _, det = model_powers(k, duty=duty)[1:]
                t_frame, tc = case_temps([d["p_diss"] for d in det], **cfg)
                if max(tc) <= FIG["t_case_limit"] and t_frame + 2 <= FIG["t_contact_limit"]:
                    kmax[duty] = k
        cool_rows.append(dict(cooling=cname, max_move_d100=kmax[1.0],
                              max_move_d50=kmax[0.5],
                              r_fig=round(r_fig(cfg["area"], cfg["h"]), 2),
                              p_budget_w=round((FIG["t_contact_limit"] - 2 - FIG["t_amb"])
                                               / r_fig(cfg["area"], cfg["h"]), 1)))
    with open(os.path.join(OUT, "thermal-cooling.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(cool_rows[0])); w.writeheader(); w.writerows(cool_rows)

    # ---------- (d) 保持策略
    hold_rows = []
    for tag, note, mode, duty in [
        ("连续精确保持（100% 力矩）", "25 台持续出力", "hold100", 1.0),
        ("连续静音保持（30% 力矩）", "降力矩到 30%", "hold30", 1.0),
        ("点动保持（每 30 min 上电 3 s）", "卸力 + 定期回零，平均 = 精确保持 × 3/1800",
         "hold100", 3 / 1800),
        ("抱闸 + 卸力", "关节靠手办自身阻尼，舵机仅电子静耗", "idle", 1.0),
        ("eFuse 断开（深待机）", "配电板切断舵机电源", "off", 1.0),
    ]:
        p_tot = sum(p_elec(j, mode) for j in JOINTS) * duty
        t_frame, tc = case_temps([p_tot / len(JOINTS)] * len(JOINTS))
        hold_rows.append(dict(strategy=tag, p_avg_w=round(p_tot, 2),
                              frame_c=round(t_frame, 1), case_c=round(max(tc), 1),
                              contact_c=round(t_frame + 2.0, 1),
                              contact_ok=("通过" if t_frame + 2 <= FIG["t_contact_limit"] else "超"),
                              note=note))
    with open(os.path.join(OUT, "thermal-hold.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(hold_rows[0])); w.writeheader(); w.writerows(hold_rows)

    # ---------- (e) 敏感性
    sens = []
    for area in [0.10, 0.118, 0.14, 0.16]:
        for h in [8.5, 11.0, 18.0]:
            for k in [4, 6, 8, 12]:
                _, det = model_powers(k)[1:]
                tf, tc = case_temps([d["p_diss"] for d in det], area=area, h=h)
                sens.append(dict(area_m2=area, h=h, move=k, r_fig=round(r_fig(area, h), 2),
                                 t_frame_c=round(tf, 1), t_case_c=round(max(tc), 1),
                                 verdict=("通过" if max(tc) <= FIG["t_case_limit"]
                                          and tf + 2 <= FIG["t_contact_limit"] else "超")))
    with open(os.path.join(OUT, "thermal-sensitivity.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(sens[0])); w.writeheader(); w.writerows(sens)

    # ---------- (f) 4 h 曲线：连续 18 关节 vs 热预算调度 vs 底座风扇
    dt, hours = 2.0, 4.0
    n = int(hours * 3600 / dt)
    c_fig = 260.0
    p_hot = model_powers(18)[1]
    p_cold = model_powers(2)[1]
    rec = []
    ta = tb = tc_ = FIG["t_amb"]
    temp_box = BOX["t_amb"]; fan_on = False
    for i in range(n):
        ta += (p_hot - (ta - FIG["t_amb"]) / r_fig()) / c_fig * dt
        # 调度版：裸机散热 + 表面 >42 °C 降到 4 关节，<38 °C 放开
        cmd = p_hot if tb < 42.0 else (p_cold if tb > 38.0 else p_hot)
        tb += (cmd - (tb - FIG["t_amb"]) / r_fig()) / c_fig * dt
        # 风扇版：骨架散热 + 底座风扇常开（DANCE 态）
        tc_ += (p_hot - (tc_ - FIG["t_amb"]) / r_fig(FIG["area_boned_m2"], FIG["h_forced"])) / c_fig * dt
        temp_box += (box_heat(9.4) + FAN_W - (temp_box - BOX["t_amb"]) / r1["r_total"]) / BOX["c_th"] * dt
        if temp_box >= T_FAN_ON:
            fan_on = True
        elif temp_box <= T_FAN_OFF:
            fan_on = False
        if i % 15 == 0:
            rec.append((i * dt / 60, ta, tb, tc_, temp_box))
    with open(os.path.join(OUT, "thermal-curve.csv"), "w") as f:
        f.write("t_min,fig_free_c,fig_gov_c,fig_fan_c,box_c\n")
        for r in rec:
            f.write(f"{r[0]:.1f},{r[1]:.2f},{r[2]:.2f},{r[3]:.2f},{r[4]:.2f}\n")

    summary = dict(box_rows=rows, box_r=r0, box_r_fan=r1,
                   area_fig=FIG["area_m2"], r_fig=r_fig(), tau_fig_min=r_fig() * c_fig / 60,
                   box=dict(p_idle=round(box_heat(0.9), 2), p_hold=round(box_heat(3.3), 2),
                            p_dance=round(box_heat(9.4), 2),
                            steady_dance=round(BOX["t_amb"] + box_heat(9.4) * r0["r_total"], 1)),
                   figure=dict(rows=fig_rows, hold=hold_rows, cooling=cool_rows, sens=sens,
                               p_move18=round(p_hot, 1), p_move2=round(p_cold, 1),
                               p_idle=round(model_powers(0)[1], 1)),
                   peak=dict(free=round(float(max(r[1] for r in rec)), 1),
                             gov=round(float(max(r[2] for r in rec)), 1),
                             fan=round(float(max(r[3] for r in rec)), 1)))
    json.dump(summary, open(os.path.join(OUT, "thermal-summary.json"), "w"), indent=2,
              ensure_ascii=False)

    print(f"盒内：R {r0['r_total']:.2f} K/W（风扇 {r1['r_total']:.2f}），"
          f"舞蹈 {box_heat(9.4):.2f} W → {BOX['t_amb'] + box_heat(9.4) * r0['r_total']:.1f} °C")
    print(f"包络：A={FIG['area_m2']:.3f} m²  R_fig={r_fig():.2f} K/W  τ={r_fig()*c_fig/60:.0f} min")
    print("保持策略：")
    for r in hold_rows:
        print(f"  {r['strategy']:26s} {r['p_avg_w']:6.2f} W → 骨架 {r['frame_c']:5.1f}，"
              f"壳 {r['case_c']:5.1f}，接触 {r['contact_c']:5.1f}  {r['contact_ok']}")
    print("散热配置 → 可连续动作的关节数：")
    for r in cool_rows:
        print(f"  {r['cooling']:34s} R={r['r_fig']:.2f}  热预算 {r['p_budget_w']:5.1f} W  "
              f"→ 连续 {r['max_move_d100']:2d} 个 / 50% 占空比 {r['max_move_d50']:2d} 个关节")
    print("同时动作关节数 → 包络温度（裸机）：")
    for r in fig_rows:
        if r["move"] in (0, 2, 4, 6, 8, 12, 18, 25):
            print(f"  {r['move']:2d} → 耗散 {r['p_diss_w']:5.1f} W，骨架 {r['frame_c']:5.1f}，"
                  f"壳 {r['case_max_c']:5.1f}，接触 {r['contact_c']:5.1f}  "
                  f"{r['case_ok']}/{r['contact_ok']}")
    print(f"4 h 连续 18 关节：裸机 {summary['peak']['free']} °C / 调度 {summary['peak']['gov']} °C / "
          f"风扇 {summary['peak']['fan']} °C")


if __name__ == "__main__":
    main()
