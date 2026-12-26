"""6) 成本：25 轴 BOM、与 13 轴的逐项对照、可降本路径与档位判定"""
import csv, json, os
from params import BOM_25, COST_13, SERVOS, JOINTS

OUT = os.path.join(os.path.dirname(__file__), "out")
os.makedirs(OUT, exist_ok=True)

TIER = [("A 档", 0, 800), ("B 档", 800, 1800), ("C 档", 1800, 3500)]


def tier_of(total):
    for tag, lo, hi in TIER:
        if total <= hi:
            return tag
    return "超 C 档"


def main():
    rows = []
    for cat, item, qty, unit, note in BOM_25:
        rows.append(dict(cat=cat, item=item, qty=qty, unit=unit,
                         subtotal=round(qty * unit, 2), note=note))
    total = round(sum(r["subtotal"] for r in rows), 2)
    with open(os.path.join(OUT, "cost-bom.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader()
        for r in rows:
            w.writerow(r)
        f.write(f"合计,,,,,{total},,,\n")

    # 分类汇总
    bycat = {}
    for r in rows:
        bycat[r["cat"]] = bycat.get(r["cat"], 0.0) + r["subtotal"]
    cats = sorted(bycat.items(), key=lambda kv: -kv[1])
    with open(os.path.join(OUT, "cost-by-category.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["分类", "金额", "占比_%", "13 轴对照"])
        ref = dict(zip(["执行器", "转台", "主控与通信", "电源与保护", "传感与安全", "机械"],
                       [COST_13["actuator"], COST_13["turntable"], COST_13["mcu_comm"],
                        COST_13["power"] + COST_13["storage"], COST_13["sense"],
                        COST_13["mech"]]))
        for c, v in cats:
            w.writerow([c, round(v, 1), round(v / total * 100, 1), ref.get(c, "")])

    # 与 13 轴对照
    cmp_rows = []
    # 13 轴的"储能缓冲 25 元"并入"电源与保护"，才能与 25 轴同口径比较
    ref = dict(zip(["执行器", "转台", "主控与通信", "电源与保护", "传感与安全", "机械"],
                   [COST_13["actuator"], COST_13["turntable"], COST_13["mcu_comm"],
                    COST_13["power"] + COST_13["storage"], COST_13["sense"],
                    COST_13["mech"]]))
    for c, v in cats:
        r13 = ref.get(c, 0.0)
        cmp_rows.append(dict(item=c, cost_13=r13, cost_25=round(v, 1),
                             delta=round(v - r13, 1),
                             pct=round((v / r13 - 1) * 100, 1) if r13 else None))
    cmp_rows.append(dict(item="合计", cost_13=COST_13["total"], cost_25=total,
                         delta=round(total - COST_13["total"], 1),
                         pct=round((total / COST_13["total"] - 1) * 100, 1)))
    with open(os.path.join(OUT, "cost-compare.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(cmp_rows[0])); w.writeheader(); w.writerows(cmp_rows)

    # 降本路径（累计）
    path = [dict(step="0 基线", item="25 轴 BOM", delta=0.0, total=total, tier=tier_of(total))]
    cur = total
    for name, d, note in [("1 腿部 6 轴→被动腿托+髋 2 轴", -231.0, "19 轴"),
                          ("2 肩 pitch 回 SCS0009", -40.0, "余量 1.0×"),
                          ("3 执行器批量价", -339.0, "-22%"),
                          ("4 适配件注塑化", -110.0, ""),
                          ("5 配电板与主板合并", -50.0, ""),
                          ("6 12V/10A + 动态限流", -25.0, "")]:
        cur += d
        path.append(dict(step=name, item=note, delta=d, total=round(cur, 1), tier=tier_of(cur)))
    with open(os.path.join(OUT, "cost-down.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(path[0])); w.writeheader(); w.writerows(path)

    # 执行器明细
    cnt = {}
    for j in JOINTS:
        cnt[j["servo"]] = cnt.get(j["servo"], 0) + 1
    act = []
    for k, n in cnt.items():
        act.append(dict(servo=k, qty=n, unit=SERVOS[k]["unit_price"],
                        subtotal=n * SERVOS[k]["unit_price"],
                        mass_g=round(n * SERVOS[k]["mass_g"])))
    with open(os.path.join(OUT, "cost-actuators.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(act[0])); w.writeheader(); w.writerows(act)

    act_mass = sum(a["mass_g"] for a in act)
    summary = dict(total=total, by_cat=dict(cats), tier=tier_of(total),
                   retail_low=round(total * 2.0), retail_high=round(total * 2.2),
                   cost13=COST_13["total"], delta_pct=round((total / COST_13["total"] - 1) * 100, 1),
                   down_path=path, actuator_mass_g=act_mass,
                   actuator_cost=round(sum(a["subtotal"] for a in act), 1))
    json.dump(summary, open(os.path.join(OUT, "cost-summary.json"), "w"), indent=2,
              ensure_ascii=False)

    print(f"25 轴 BOM 合计 ¥{total:.0f}（{tier_of(total)}）；13 轴 ¥{COST_13['total']:.0f}"
          f"（+{(total/COST_13['total']-1)*100:.0f}%）")
    for c, v in cats:
        print(f"  {c:10s} ¥{v:7.0f}  {v/total*100:5.1f}%")
    print(f"  执行器合计 ¥{summary['actuator_cost']:.0f}，执行器自重 {act_mass} g"
          f"（手办 180–320 g）")
    print("降本路径：")
    for p in path:
        print(f"  {p['step']:28s} {p['delta']:+7.0f} → ¥{p['total']:7.0f}  {p['tier']}")


if __name__ == "__main__":
    main()
