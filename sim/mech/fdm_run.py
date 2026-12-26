#!/usr/bin/env python3
"""fdm_run —— 主计算：干涉/包络/力矩/质量/结构/走线/四档裁剪，全部落 CSV。

用法：python3 fdm_run.py            # 全量
      python3 fdm_run.py --quick    # 舞蹈只抽 100 帧
"""
import csv
import json
import math
import os
import sys
import time

import numpy as np

import fdm_params as P
import fdm_model as M
import fdm_dyn as D
import fdm_check as C
from fdm_geom import convex_hull2, poly_area, point_poly_margin

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
RIG = "/home/trae/figuredrive/r3/control/data"
os.makedirs(OUT, exist_ok=True)
HOME = C.home_q()


def w(name, rows, header):
    with open(os.path.join(OUT, name), "w", newline="", encoding="utf-8") as f:
        cw = csv.writer(f)
        cw.writerow(header)
        cw.writerows(rows)


def load_dance():
    d = json.load(open(os.path.join(RIG, "dance_30s.json"), encoding="utf-8"))
    order = d["joint_order"]
    T = len(d["tracks"][order[0]])
    arr = np.zeros((len(order), T))
    for i, n in enumerate(order):
        arr[i] = np.asarray(d["tracks"][n], float)
    slot_of = np.array([P.CTRL2SLOT[n] for n in order])
    return arr, slot_of, float(d.get("fps", 100.0)), d


# ------------------------------------------------------------------ 质量
def mass_table(mask):
    """完整质量表：手办 + 舵机 + 适配件 + 结构件（逐件落到帧上）。"""
    on = set(P.MASKS[mask])
    rows = []
    rows.append(("手办本体", 320.0, "REQ §6.1（H=232/320 g 最重）"))
    srv = sum(P.SERVO[P.SLOT_BY_ID[s][7]]["mass"] for s in on)
    rows.append(("执行器 24 只", srv, "6×SCS15@45 + 17×SCS0009@20 + 1×STS3215@80（含底座）"))
    ada = sum(P.SLOT_BY_ID[s][13] for s in on)
    rows.append(("适配件", ada, "逐槽位适配质量累加"))
    for pid, nm, mat, proc, mg, cost, note in P.PARTS:
        if pid in ("S5",):
            continue
        rows.append((nm, mg, "BOM " + pid))
    return rows


# ------------------------------------------------------------------ 力矩
def dance_torque(mask, step=1, clamp_floor=True):
    arr, slot_of, fps, _ = load_dance()
    T = arr.shape[1]
    idx = list(range(0, T, step))
    qs = []
    fl = P.figure(200.0)
    for k in idx:
        q = {int(slot_of[i]): float(arr[i, k]) for i in range(len(slot_of))}
        if clamp_floor:
            q[6] = max(q[6], 6.0)
            q[11] = min(q[11], -6.0)
        qs.append(q)
    # 预取质量点：件定义缓存
    pinfo = []
    for p in M.build_parts(mask, fl):
        if p["frame"] in ("world", "platform"):
            continue
        pinfo.append((p["frame"], p["c"], p["mass"], p["path"], p["id"]))
    on = set(P.MASKS[mask])
    for s in P.SLOTS:
        if s[0] not in on or s[0] == 25:
            continue
        pinfo.append((D.JOINT_FRAME[s[0]][0], np.zeros(3), s[13], D._path_of(s[0]), ""))
    n = len(pinfo) + 15
    pos = np.zeros((len(qs), n, 3))
    mass = np.zeros(n)
    paths = []
    for k, q in enumerate(qs):
        frames, pts = M.fk(q, fig=fl, platform_z=0.0)
        fr = D._frames_extra(frames, q)
        j = 0
        for (fname, c, mg, path, pid) in pinfo:
            base = fr.get(fname.replace("sh_pitch_L", "sh_L").replace("sh_pitch_R", "sh_R")
                          .replace("sh_yaw_L", "sh_L").replace("sh_yaw_R", "sh_R"), fr.get(fname))
            pos[k, j] = base[:3, :3] @ c + base[:3, 3]
            if k == 0:
                mass[j] = mg
                paths.append(path)
            j += 1
        # 手办分段
        mf = P.FIG_MASS_FRAC
        seg = [("head", pts["head_c"], 0.080, [3, 4, 1, 2]),
               ("torso", 0.5 * (pts["pelvis"] + pts["neck"]), 0.364, [3, 4]),
               ("pelvis", pts["pelvis"], 0.100, [])]
        for s in ("L", "R"):
            b = [3, 4, 5 if s == "L" else 10, 6 if s == "L" else 11, 7 if s == "L" else 12]
            lz = [17 if s == "L" else 22, 15 if s == "L" else 20, 16 if s == "L" else 21]
            seg += [("uarm" + s, 0.5 * (pts["S_" + s] + pts["E_" + s]), 0.028, b),
                    ("farm" + s, 0.5 * (pts["E_" + s] + pts["W_" + s]), 0.022, b + [8 if s == "L" else 13]),
                    ("hand" + s, pts["H_" + s], 0.006, b + [8 if s == "L" else 13, 9 if s == "L" else 14]),
                    ("thigh" + s, 0.5 * (pts["hip_" + s] + pts["K_" + s]), 0.095, lz),
                    ("shank" + s, 0.5 * (pts["K_" + s] + pts["A_" + s]), 0.060, lz + [18 if s == "L" else 23]),
                    ("foot" + s, 0.5 * (pts["heel_" + s] + pts["toe_" + s]), 0.017,
                     lz + [18 if s == "L" else 23, 19 if s == "L" else 24])]
        for (nm, p, fr_, path) in seg:
            pos[k, j] = p
            if k == 0:
                mass[j] = 320.0 * fr_
                paths.append(path)
            j += 1
    dt = step / fps
    acc = np.gradient(np.gradient(pos, dt, axis=0), dt, axis=0) if len(qs) > 2 else np.zeros_like(pos)
    F = (mass[None, :, None] / 1000.0) * (np.array([0, 0, -P.G])[None, None, :] - acc)
    res = {}
    for s in P.SLOTS:
        slot = s[0]
        if slot == 25 or slot not in on:
            continue
        parent, ax, child = D.JOINT_FRAME[slot]
        tau = np.zeros(len(qs))
        for k in range(len(qs)):
            fr = D._frames_extra(M.fk(qs[k], fig=fl, platform_z=0.0)[0], qs[k])
            fname = parent if parent in fr else ("sh_L" if parent.startswith("sh_") else
                                                "sh_R" if parent.startswith("sh_") else parent)
            o = fr[child][:3, 3] if child else np.zeros(3)
            a = fr[fname][:3, :3] @ D.AXV[ax]
            sel = [i for i, pth in enumerate(paths) if slot in pth]
            if not sel:
                continue
            d = pos[k, sel] - o
            tau[k] = np.sum(np.cross(d, F[k, sel]) @ a) / 1.0e6
        res[slot] = tau
    return res, idx, fps


def main():
    quick = "--quick" in sys.argv
    t0 = time.time()
    summary = {}

    # ---------------- 1. 质量表
    mt = mass_table(25)
    tot = sum(r[1] for r in mt)
    w("mass-budget.csv", [(r[0], round(r[1], 1), r[2]) for r in mt], ["项目", "质量_g", "依据"])
    rotor = tot - sum(P.PART_MASS[p] for p in ("S1", "S2", "S3", "S4", "S5", "S6", "S7", "S8")) - 0
    summary["mass"] = {"total_g": round(tot, 1), "rotor_g": round(rotor, 1),
                       "limit_g": P.LIMITS["mass_total"], "delta_g": round(tot - P.LIMITS["mass_total"], 1)}

    # ---------------- 2. 姿态库：干涉 / 包络 / 质心 / 稳定
    rows, envrows, comrows = [], [], []
    for tag, d in list(C.POSES.items()) + list(C.RISK_POSES.items()):
        q_raw = C.merge(d)
        q, s, mode = C.safe_q(q_raw)
        cl = C.clearances(q, 25, margin=6.0)
        exo = [c for c in cl if c[3] != "fig-fig"]
        mn = exo[0] if exo else (99.0, "-", "-", "-")
        r, z, who = C.envelope(q, 25)
        items = D.mass_items(q, 25)
        com, ms = D.com(items)
        hull, marg, area = D.support_and_margin(
            M.fk(q, platform_z=0.0)[1], com[:2])
        rows.append((tag, round(mn[0], 2), mn[1], mn[2],
                     len([c for c in exo if c[0] < 3.0]),
                     len([c for c in exo if 1.0 <= c[0] < 3.0]),
                     mode, round(s, 2)))
        envrows.append((tag, round(2 * r, 1), round(z + P.LIMITS["platform_h"], 1), who))
        comrows.append((tag, round(com[0], 1), round(com[1], 1), round(com[2], 1),
                        round(marg, 2), round(area, 0), round(ms, 0)))
    w("clearance-poses.csv", rows,
      ["姿态", "最小间隙_mm", "件A", "件B", "硬违规数", "贴线数", "投影方式", "幅度系数"])
    w("envelope-poses.csv", envrows, ["姿态", "水平包络_宽_mm", "整机高_mm", "主导件"])
    w("com-stability-poses.csv", comrows,
      ["姿态", "CoMx", "CoMy", "CoMz", "稳定裕度_mm", "支撑多边形_mm2", "总质量_g"])

    # ---------------- 3. 舞蹈：力矩 / 包络 / 骨盆滑台
    step = 30 if quick else 10
    tau, idx, fps = dance_torque(25, step=step)
    trows = []
    for s in P.SLOTS:
        slot = s[0]
        if slot == 25:
            continue
        if slot not in tau:
            continue
        t = tau[slot]
        dem = max(0.0, float(np.max(np.abs(t))) - P.SPRING.get(slot, 0.0)) + s[11]
        cap = s[12] if s[12] else P.SERVO[s[7]]["stall"]
        trows.append((slot, s[1], s[7], round(float(np.max(np.abs(t))), 3), s[11],
                      round(dem, 3), round(float(np.mean(np.abs(t))), 3),
                      round(cap, 3), round(cap / dem, 2), round(float(np.percentile(np.abs(t), 95)), 3)))
    w("torque-budget-dance.csv", trows,
      ["槽位", "关节", "型号", "最大重力+惯性_Nm", "摩擦_Nm", "需求_Nm", "均值_Nm",
       "上限_Nm", "安全余量×", "P95_Nm"])
    summary["torque"] = {"min_margin": min(r[8] for r in trows),
                         "min_margin_slot": min(trows, key=lambda r: r[8])[0],
                         "max_demand": max(r[5] for r in trows)}
    summary["joint_count"] = len(trows)

    # 基座自转：转动惯量 + 加减速扭矩
    arr, slot_of, fps2, dance = load_dance()
    q0 = C.home_q()
    items = D.mass_items(q0, 25)
    Iz = D.inertia_z(items)
    base = arr[list(slot_of).index(25)]
    w_ = np.gradient(base * P.DEG, 1.0 / fps2)
    al = np.gradient(w_, 1.0 / fps2)
    summary["base"] = {"Iz_kgm2": round(Iz, 5), "max_accel_rpm_s": round(float(np.max(np.abs(al))) * 60 / (2 * math.pi), 1),
                       "inertia_torque_Nm": round(float(np.max(np.abs(al))) * Iz, 3),
                       "bearing_tipover_Nm": round(P.LIMITS["tipover_nm"], 2),
                       "bearing_rated_Nm": P.LIMITS["bearing_rated"],
                       "margin": round(P.LIMITS["bearing_rated"] / P.LIMITS["tipover_nm"], 2)}

    # ---------------- 4. 舞蹈抽样：最小间隙（每 3 帧取 1）
    drows = []
    minc = (99, None, None, None)
    maxr = 0.0
    lim_hit = {k: 0 for k in P.MECH_LIMITS}
    for k in range(arr.shape[1]):
        for sl, (lo, hi) in P.MECH_LIMITS.items():
            i = list(slot_of).index(sl)
            if arr[i, k] > hi + 1e-6 or arr[i, k] < lo - 1e-6:
                lim_hit[sl] += 1
    for k in range(0, arr.shape[1], step * 3):
        q_raw = {int(slot_of[i]): float(arr[i, k]) for i in range(len(slot_of))}
        q, _s, _m = C.safe_q(q_raw)
        cl = [c for c in C.clearances(q, 25, margin=5.0) if c[3] != "fig-fig"]
        mn = cl[0] if cl else (99, "-", "-", "-")
        r, z, who = C.envelope(q, 25)
        maxr = max(maxr, r)
        drows.append((round(k / fps2, 2), round(mn[0], 2), mn[1], mn[2], round(2 * r, 1)))
        if mn[0] < minc[0]:
            minc = (mn[0], mn[1], mn[2], round(k / fps2, 2))
    w("clearance-dance.csv", drows, ["t_s", "最小间隙_mm", "件A", "件B", "水平包络_mm"])
    summary["dance"] = {"min_clear": round(minc[0], 2), "pair": f"{minc[1]} / {minc[2]}",
                        "at_s": minc[3], "max_width_mm": round(2 * maxr, 1),
                        "frames": len(drows), "limit_hits": lim_hit,
                        "limit_pct": {k: round(v * 100.0 / arr.shape[1], 1) for k, v in lim_hit.items()}}

    # ---------------- 5. 骨盆滑台行程
    prow = []
    for knee in range(0, 121, 10):
        q = C.home_q()
        q[15] = knee / 2.0
        q[18] = knee
        q[19] = knee - knee / 2.0
        q[20] = knee / 2.0
        q[23] = knee
        q[24] = knee - knee / 2.0
        f, pts = M.fk(q, platform_z=0.0)
        pz = pts["pelvis_dz"]
        sole = min(p[2] for p in pts["sole_L"] + pts["sole_R"])
        prow.append((knee, round(pz, 2), round(sole, 3),
                     round(float(np.degrees(np.arctan2(
                         (pts["toe_L"][2] - pts["heel_L"][2]),
                         (pts["toe_L"][1] - pts["heel_L"][1])))), 2)))
    w("pelvis-carriage.csv", prow, ["膝角_deg", "骨盆高_mm", "足底最低_mm", "足底俯仰_deg"])
    summary["carriage"] = {"travel_mm": round(prow[0][1] - min(r[1] for r in prow), 2),
                           "knee_110_drop_mm": round(prow[0][1] - prow[-1][1], 2)}

    # ---------------- 6. 髋/肩堆叠扫描（H-16）
    srows = []
    for drop in (0, 4, 8, 12):
        for abd in (-30, -20, -10, 0, 10):
            q = C.home_q()
            q[15] = 20
            q[18] = 40
            q[16] = abd
            q[6] = 6.0
            q[11] = -6.0
            cl = [c for c in C.clearances(q, 25, margin=4.0) if c[3] != "fig-fig"]
            mn = cl[0] if cl else (99, "-", "-")
            srows.append((drop, abd, round(mn[0], 2), mn[1], mn[2]))
    w("hip-stack-sweep.csv", srows, ["髋下移_mm", "髋外展_deg", "最小间隙_mm", "件A", "件B"])

    # ---------------- 7. 走线：通道填充率 + 跨台线数 + 回环寿命
    brows = []
    for zname in P.ZONE_ORDER:
        z = P.ZONES[zname]
        nn = len(z["nodes"])
        wires = nn * 3 + 2
        od = 1.35
        area_w = wires * math.pi * (od / 2) ** 2
        ch = z["ch"]
        fill = area_w / (ch[0] * ch[1])
        brows.append((zname, nn, wires, round(od, 2), f"{ch[0]}×{ch[1]}",
                      round(area_w, 2), round(fill * 100, 1),
                      round(6 * od, 1), "OK" if fill < 0.4 else "超标"))
    cross = 8
    a1 = cross * math.pi * (1.35 / 2) ** 2
    brows.append(("跨转台(base 2 节点)", 2, cross, 1.35, "Ø10 中空轴",
                  round(a1, 2), round(a1 / (math.pi * 25) * 100, 1), 8.1, "OK"))
    w("bus-channels.csv", brows,
      ["分区", "节点数", "线数", "单线OD_mm", "通道_mm", "线束截面_mm2", "填充率_%", "最小弯曲R_mm", "判定"])
    # 回环寿命（Coffin-Manson，与 control 同口径）
    gam = 0.08
    L = 73.0
    lam = 0.45
    eps = gam * (1.6 / 2) / L
    Nf = 1.0e6 * (1.0 / (2 * eps / 0.01)) ** (1 / lam) if eps > 0 else 1e9
    summary["loop"] = {"eps": round(eps, 6), "Nf": f"{Nf:.2e}", "pass": bool(Nf > 1e5)}

    # ---------------- 8. 四档裁剪
    mrows = []
    for mask in P.MASK_ORDER:
        on = set(P.MASKS[mask])
        ms = 320.0 + sum(P.SERVO[P.SLOT_BY_ID[s][7]]["mass"] for s in on) \
            + sum(P.SLOT_BY_ID[s][13] for s in on) + sum(r[1] for r in mass_table(mask)[4:])
        q = C.home_q()
        for s in P.SLOTS:
            if s[0] not in on and s[0] != 25:
                q[s[0]] = 0.0
        cl = [c for c in C.clearances(q, mask, margin=4.0) if c[3] != "fig-fig"]
        mn = cl[0] if cl else (99, "-", "-")
        r, z, who = C.envelope(q, mask)
        items = D.mass_items(q, mask)
        com, _ = D.com(items)
        tt = dance_torque(mask, step=60)[0]
        if not tt:
            print("WARN empty tau for mask", mask, file=sys.stderr)
        if not tt:
            print("EMPTY", mask, file=sys.stderr)
        _m = [(s2[12] if s2[12] else P.SERVO[s2[7]]["stall"]) /
              (max(0.0, float(np.max(np.abs(tt[s2[0]]))) - P.SPRING.get(s2[0], 0.0)) + s2[11])
           for s2 in P.SLOTS
              if s2[0] in tt and s2[0] in on]
        marg = min(_m) if _m else 0.0
        _ = on
        mrows.append((mask, len(on), round(ms, 0), round(com[0], 1), round(com[1], 1),
                      round(mn[0], 2), mn[1], round(2 * r, 1), round(z + 180, 1), round(marg, 2)))
        if mask == 25:
            summary["full"] = {"mass": round(ms, 0), "com": [round(com[0], 1), round(com[1], 1)],
                               "min_clear": round(mn[0], 2), "margin": round(marg, 2)}
    w("masks.csv", mrows, ["档位", "槽位数", "总质量_g", "CoMx", "CoMy",
                           "最小间隙_mm", "件对", "水平包络_mm", "整机高_mm", "最小安全余量×"])
    summary["masks"] = [r[0] for r in mrows]
    summary["runtime_s"] = round(time.time() - t0, 1)
    json.dump(summary, open(os.path.join(OUT, "summary.json"), "w", encoding="utf-8"),
              ensure_ascii=False, indent=1)
    print(json.dumps(summary, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
