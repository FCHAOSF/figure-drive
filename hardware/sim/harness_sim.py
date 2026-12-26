"""5) 转台布线：Ø12 中空轴走 5 根功率/舵机线的可行性、回环半径与扭转寿命"""
import json, os
import numpy as np
from params import SHAFT, HARNESS, FATIGUE, WIRE, R_RETURN_PER_M

OUT = os.path.join(os.path.dirname(__file__), "out")
os.makedirs(OUT, exist_ok=True)

AWG_OD = {18: 2.05, 20: 1.80, 22: 1.60, 24: 1.40, 26: 1.20}
AWG_R = {18: 0.02095, 20: 0.0333, 22: 0.0529, 24: 0.0842, 26: 0.1339}


def min_enclosing(radii, n_grid=801, span=5.0):
    """加权重最小包围圆：min over C of max_i(|C-p_i| + r_i)，网格搜索后局部细化"""
    pts = []
    # 初始摆位：最大的放中心，其余按六边形展开
    order = np.argsort(-np.array(radii))
    pts.append((0.0, 0.0))
    k = 1
    for idx in order[1:]:
        ang = 2 * np.pi * (k - 1) / max(len(radii) - 1, 1)
        d = radii[order[0]] + radii[idx]
        pts.append((d * np.cos(ang), d * np.sin(ang)))
        k += 1
    pts = np.array(pts)

    best = (1e9, 0.0, 0.0)
    for _ in range(3):
        xs = np.linspace(best[1] - span, best[1] + span, n_grid // 4 if best[0] < 1e8 else n_grid)
        ys = np.linspace(best[2] - span, best[2] + span, n_grid // 4 if best[0] < 1e8 else n_grid)
        X, Y = np.meshgrid(xs, ys)
        R = np.zeros_like(X)
        for (px, py), rr in zip(pts, radii):
            R = np.maximum(R, np.hypot(X - px, Y - py) + rr)
        i = np.unravel_index(np.argmin(R), R.shape)
        best = (float(R[i]), float(X[i]), float(Y[i]))
        span /= 8
    return best[0]


def life(gamma, gamma_ref=FATIGUE["gamma_ref"], n_ref=FATIGUE["n_ref"],
         exp=FATIGUE["exponent"]):
    return n_ref * (gamma_ref / max(gamma, 1e-9)) ** exp


def main():
    wires = HARNESS["wires"]
    radii = [od / 2 for _, _, od in wires]
    d_bundle = min_enclosing(radii, n_grid=601)
    r_bundle = d_bundle / 2
    bore_r = SHAFT["bore_mm"] / 2
    area_w = sum(np.pi * r ** 2 for r in radii)
    area_bore = np.pi * bore_r ** 2
    fill = area_w / area_bore * 100
    clearance = bore_r - r_bundle

    with open(os.path.join(OUT, "harness-geometry.csv"), "w") as f:
        f.write("item,value,unit\n")
        f.write(f"芯线数,{len(wires)},根\n")
        f.write(f"线束最小外径,{d_bundle:.2f},mm\n")
        f.write(f"线束半径(扭转最外层),{r_bundle:.2f},mm\n")
        f.write(f"中空轴内径,{SHAFT['bore_mm']:.1f},mm\n")
        f.write(f"径向余量,{clearance:.2f},mm\n")
        f.write(f"铜+绝缘截面积,{area_w:.2f},mm2\n")
        f.write(f"管内截面积,{area_bore:.2f},mm2\n")
        f.write(f"填充率,{fill:.1f},%\n")
        f.write(f"最小弯曲半径(4×OD,18AWG),{4*AWG_OD[18]:.1f},mm\n")
        f.write(f"轴高内可容纳回环长度,{SHAFT['height_mm']*0.75:.0f},mm\n")
        f.write("底座腔内可加回环长度,45,mm\n")
        f.write(f"总可用回环长度,{SHAFT['height_mm']*0.75+45:.0f},mm\n")

    # ---- 扭转寿命面（回环长度 × 角度 × 绝缘）
    rows = []
    for insul, gref in [("PVC", 0.020), ("硅胶", 0.040)]:
        for ang in [90, 120, 150, 180]:
            for L in [40, 60, 80, 100, 120, 150, 200]:
                g = r_bundle * np.radians(ang) / L
                n = life(g, gamma_ref=gref)
                rows.append(dict(insulation=insul, angle_deg=ang, loop_len_mm=L,
                                 gamma_pct=round(g * 100, 2), cycles=f"{n:.3g}",
                                 pass_1e5=("是" if n >= 1e5 else "否")))
    with open(os.path.join(OUT, "harness-life.csv"), "w") as f:
        f.write(",".join(rows[0].keys()) + "\n")
        for r in rows:
            f.write(",".join(str(v) for v in r.values()) + "\n")

    # ---- 达到 1e5 / 2e5 循环所需回环长度
    need = []
    for insul, gref in [("PVC", 0.020), ("硅胶", 0.040)]:
        for ang in [120, 150]:
            for target in [1e5, 2e5]:
                g_allow = gref * (FATIGUE["n_ref"] / target) ** (1 / FATIGUE["exponent"])
                L_need = r_bundle * np.radians(ang) / g_allow
                need.append(dict(insulation=insul, angle_deg=ang, target_cycles=f"{target:.0f}",
                                 gamma_allow_pct=round(g_allow * 100, 2),
                                 loop_len_needed_mm=round(L_need, 1)))
    with open(os.path.join(OUT, "harness-life-target.csv"), "w") as f:
        f.write(",".join(need[0].keys()) + "\n")
        for r in need:
            f.write(",".join(str(v) for v in r.values()) + "\n")

    # ---- 单根独立走线（不捆束）的收益：r 由 2.2 降到 1.0
    alt = []
    for tag, rr in [("捆成一束", r_bundle), ("5 根独立走线", max(radii))]:
        for L in [60, 100, 150]:
            g = rr * np.radians(150) / L
            alt.append(dict(layout=tag, r_mm=round(rr, 2), loop_len_mm=L,
                            gamma_pct=round(g * 100, 2), cycles=f"{life(g):.3g}"))
    with open(os.path.join(OUT, "harness-life-layout.csv"), "w") as f:
        f.write(",".join(alt[0].keys()) + "\n")
        for r in alt:
            f.write(",".join(str(v) for v in r.values()) + "\n")

    # ---- 载流与压降（回环 0.30 m）
    loop_m = 0.30
    cur = []
    for (name, awg, od) in wires:
        if "12V" in name or name == "GND":
            i_case = 5.0
        elif "SIG" in name:
            i_case = 0.03
        else:
            i_case = 3.0
        r_loop = AWG_R[awg] * loop_m * 2
        drop_mv = r_loop * i_case * 1000
        p_loss = i_case ** 2 * r_loop
        cur.append(dict(wire=name, awg=awg, od_mm=od, i_peak_a=i_case,
                        r_mohm=round(r_loop * 1000, 1), drop_mv=round(drop_mv),
                        loss_w=round(p_loss, 2),
                        note=("载流裕量 1.6×" if awg == 18 else "信号线")))
    with open(os.path.join(OUT, "harness-current.csv"), "w") as f:
        f.write(",".join(cur[0].keys()) + "\n")
        for r in cur:
            f.write(",".join(str(v) for v in r.values()) + "\n")

    g60 = r_bundle * np.radians(150) / HARNESS["loop_len_mm"]
    print(f"线束最小外径 {d_bundle:.2f} mm（管内 {SHAFT['bore_mm']:.0f} mm，"
          f"径向余量 {clearance:.2f} mm，填充率 {fill:.0f}%）")
    print(f"默认回环 L={HARNESS['loop_len_mm']:.0f} mm、±{HARNESS['angle_deg']:.0f}°、PVC："
          f"γ={g60*100:.1f}% → 寿命 {life(g60):.3g} 次")
    print("达成 1e5 次所需回环长度：")
    for r in need:
        print(f"  {r['insulation']:3s} ±{r['angle_deg']}° 目标 {r['target_cycles']:>7s} 次 → "
              f"{r['loop_len_needed_mm']:6.1f} mm（γ 允许 {r['gamma_allow_pct']:.2f}%）")
    print("布局对比（±150°, L=60）：")
    for r in alt:
        if r["loop_len_mm"] == 60:
            print(f"  {r['layout']:12s} r={r['r_mm']:.1f} mm → γ {r['gamma_pct']:.1f}% "
                  f"→ {r['cycles']} 次")
    print("载流：", ", ".join(f"{c['wire']} {c['drop_mv']}mV/{c['loss_w']}W" for c in cur))

    json.dump(dict(d_bundle=round(d_bundle, 2), fill_pct=round(fill, 1),
                   clearance_mm=round(clearance, 2),
                   life_default=f"{life(g60):.3g}", gamma_default=g60,
                   need=need, layout=alt, current=cur),
              open(os.path.join(OUT, "harness-summary.json"), "w"), indent=2, ensure_ascii=False)


if __name__ == "__main__":
    main()
