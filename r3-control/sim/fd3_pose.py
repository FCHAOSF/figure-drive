#!/usr/bin/env python3
"""fd3_pose —— R3 全身姿态库：11 个姿势（8 个合格 + 3 个故意越界）。

每个姿势只写"非 home 关节 + yaw 语义"，其余由 rig 补齐；yaw 走 turn 分配器
（腰/台分工），hip_yaw 走 stance 通道。输出：
  data/poses_r3.json        姿势源文件（人写的部分）
  data/poses_resolved.json  解算后的 25 关节值 + 检查 + 指标 + 关键点坐标
  data/pose-checks.csv      每个姿势一行指标
  data/mapping-table.csv    25 关节 → 总线号/计数/脉宽 全映射表
  data/rig-trim-report.csv  裁剪族对照
  figs/pose_grid.png        11 姿势 3D 网格（PASS/FAIL 标题）
  figs/pose_stability.png   稳定裕度条形图
  figs/pose_margin.png      4 个姿势的俯视支撑多边形
"""
import csv
import json
import os

import matplotlib.pyplot as plt

import fd3_draw as D
from fd3_core import Rig, data_dir, fig_dir

# ------------------------------------------------------------------ 姿势库
POSES = [
    {
        "id": "P01", "name": "静止站立", "group": "standing",
        "expect": {"pass": True, "note": "全 home；校准与上电基准"},
        "joints": {},
    },
    {
        "id": "P02", "name": "举手打招呼", "group": "greet",
        "expect": {"pass": True, "note": "右臂上举外展，头随手臂轻转"},
        "joints": {
            "sh_R_pitch": 142, "sh_R_roll": -30, "elbow_R": 52, "wrist_R": 14,
            "sh_L_pitch": 10, "sh_L_roll": 9, "elbow_L": 14,
            "head_yaw": 12, "head_pitch": -7, "waist_pitch": -3, "waist_yaw": 4,
        },
    },
    {
        "id": "P03", "name": "托腮思考", "group": "expressive",
        "expect": {"pass": True, "note": "右手到下巴/胸前，低头看手"},
        "joints": {
            "sh_R_pitch": 118, "sh_R_roll": -14, "elbow_R": 102, "wrist_R": 22,
            "sh_L_pitch": 22, "sh_L_roll": 6, "elbow_L": 78, "wrist_L": -12,
            "head_pitch": 13, "head_yaw": -10, "waist_pitch": 6, "waist_yaw": -5,
        },
    },
    {
        "id": "P04", "name": "鞠躬", "group": "expressive",
        "expect": {"pass": True, "note": "腰前倾 24°、双手背后；需 R2 放宽 waist_pitch"},
        "joints": {
            "waist_pitch": 24, "head_pitch": 20,
            "sh_L_pitch": -13, "sh_L_roll": 7, "elbow_L": 12,
            "sh_R_pitch": -13, "sh_R_roll": -7, "elbow_R": 12,
            "hip_L_pitch": 5, "hip_R_pitch": 5, "knee_L": 7, "knee_R": 7,
            "ankle_L": 2, "ankle_R": 2,
        },
    },
    {
        "id": "P05", "name": "回头看", "group": "turn",
        "expect": {"pass": True, "note": "total_yaw 78° = 腰 30 + 台 48；头再加 42°"},
        "yaw": {"mode": "total_yaw", "value": 78},
        "prev_yaw": 0,
        "joints": {
            "head_yaw": 42, "head_pitch": 4, "waist_pitch": -2,
            "sh_L_pitch": 12, "sh_L_roll": 10, "elbow_L": 24,
            "sh_R_pitch": -10, "sh_R_roll": -8, "elbow_R": 30,
        },
    },
    {
        "id": "P06", "name": "转身展示", "group": "turn",
        "expect": {"pass": True, "note": "total_yaw 140° = 腰 30 + 台 110；双臂平举"},
        "yaw": {"mode": "total_yaw", "value": 140},
        "prev_yaw": 100,
        "joints": {
            "head_yaw": 10, "head_pitch": -4, "waist_pitch": -4,
            "sh_L_pitch": 24, "sh_L_roll": 40, "elbow_L": 12, "wrist_L": 10,
            "sh_R_pitch": 24, "sh_R_roll": -40, "elbow_R": 12, "wrist_R": 10,
        },
    },
    {
        "id": "P07", "name": "屈膝下沉", "group": "legs",
        "expect": {"pass": True, "note": "髋 30/膝 50/踝 20 保持脚掌贴台；腰前倾 25 配平"},
        "joints": {
            "hip_L_pitch": 30, "hip_R_pitch": 30, "knee_L": 50, "knee_R": 50,
            "ankle_L": 20, "ankle_R": 20, "waist_pitch": 25, "head_pitch": -10,
            "sh_L_pitch": 45, "sh_L_roll": 12, "elbow_L": 22,
            "sh_R_pitch": 45, "sh_R_roll": -12, "elbow_R": 22,
        },
    },
    {
        "id": "P08", "name": "前后错步", "group": "legs",
        "expect": {"pass": True, "note": "左脚上前、右脚后撤，双脚均贴台；上身前转 22°"},
        "yaw": {"mode": "total_yaw", "value": 22},
        "prev_yaw": 0,
        "joints": {
            "hip_L_pitch": 20, "knee_L": 30, "ankle_L": 10,
            "hip_R_pitch": -15, "knee_R": 5, "ankle_R": 20,
            "waist_pitch": 10, "head_yaw": 26, "head_pitch": 2,
            "sh_L_pitch": -12, "sh_L_roll": 10, "elbow_L": 28,
            "sh_R_pitch": 34, "sh_R_roll": -10, "elbow_R": 42, "wrist_R": 8,
        },
    },
    {
        "id": "P09", "name": "单腿后抬（风险）", "group": "risk",
        "expect": {"pass": False, "code": "stability",
                   "note": "单脚支撑：脚间距 26 mm，CoM 在 x=0，支撑多边形够不到 → 必然失稳"},
        "joints": {
            "hip_R_pitch": 8, "knee_R": 6, "ankle_R": 2,
            "hip_L_pitch": -28, "knee_L": 10, "ankle_L": 10,
            "waist_pitch": 26, "head_pitch": -14, "head_yaw": 14,
            "sh_L_pitch": 88, "sh_L_roll": 24, "elbow_L": 10,
            "sh_R_pitch": -18, "sh_R_roll": -16, "elbow_R": 18,
        },
    },
    {
        "id": "P10", "name": "踮脚（风险）", "group": "risk",
        "expect": {"pass": False, "code": "stability",
                   "note": "双踝跖屈 −22°，只剩脚趾接触，支撑多边形退化成窄条 → 失稳 + 抬跟"},
        "joints": {
            "ankle_L": -22, "ankle_R": -22, "waist_pitch": 6,
            "sh_L_pitch": 6, "sh_L_roll": 18, "elbow_L": 8,
            "sh_R_pitch": 6, "sh_R_roll": -18, "elbow_R": 8,
            "head_pitch": -6,
        },
    },
    {
        "id": "P11", "name": "后仰失衡（风险）", "group": "risk",
        "expect": {"pass": False, "code": "stability",
                   "note": "双腿后撤 30° + 腰后仰 18°，CoM 落到脚跟之后 → 后向失稳（重心偏移风险）"},
        "joints": {
            "hip_L_pitch": -30, "hip_R_pitch": -30, "ankle_L": 30, "ankle_R": 30,
            "waist_pitch": -18, "head_pitch": -8,
            "sh_L_pitch": -16, "sh_L_roll": 8, "elbow_L": 16,
            "sh_R_pitch": -16, "sh_R_roll": -8, "elbow_R": 16,
        },
    },
]


def codes(issues):
    return ";".join(sorted({i["kind"] + ":" + i.get("joint", "") for i in issues}))


def main():
    ddir, fdir = data_dir(), fig_dir()
    os.makedirs(fdir, exist_ok=True)
    rig = Rig(os.path.join(ddir, "rig_FD-R3-FULL.json"))

    resolved, rows = [], []
    for pose in POSES:
        p, tinfo = rig.resolve_pose(pose, pose.get("prev_yaw"))
        chk = rig.check_pose(p, pose["id"])
        k = chk["fk"]
        st = chk["stability"]
        k["com"] = st["com"]
        ok = not chk["hard"]
        exp = pose["expect"]
        hit_expected = (ok == exp["pass"]) and (
            exp["pass"] or any(i["kind"] == exp["code"] for i in chk["hard"]))
        moved = sum(1 for n in rig.order if abs(p[n] - rig.joints[n]["home"]) > 0.5)
        rec = {
            "id": pose["id"], "name": pose["name"], "group": pose["group"],
            "expect": exp, "result": "PASS" if ok else "FAIL",
            "expect_hit": hit_expected,
            "hard": chk["hard"], "soft": chk["soft"],
            "metrics": chk["metrics"],
            "turn": {kk: tinfo.get(kk) for kk in
                     ("mode", "turn_mode", "total_yaw", "waist", "base", "hip", "warnings")},
            "moved_joints": moved,
            "joints": {n: round(float(p[n]), 2) for n in rig.order},
            "keypoints": {kk: [round(x, 2) for x in v] for kk, v in k.items()
                          if isinstance(v, list) and len(v) == 3},
            "sole": {s: [[round(q[j], 2) for j in range(3)] for q in k["sole_" + s]]
                     for s in ("L", "R")},
            "hull": st["hull"],
        }
        resolved.append(rec)
        rows.append({
            "pose": pose["id"], "name": pose["name"], "group": pose["group"],
            "expect": "PASS" if exp["pass"] else "FAIL/" + exp.get("code", ""),
            "result": rec["result"], "hit": "Y" if hit_expected else "N",
            "hard": codes(chk["hard"]), "soft": codes(chk["soft"]),
            "moved_joints": moved,
            "total_yaw": tinfo.get("total_yaw"), "waist_yaw": round(tinfo.get("waist", 0), 1),
            "base_yaw": round(tinfo.get("base", 0), 1), "turn_mode": tinfo.get("turn_mode"),
            "com_x": chk["metrics"]["com_x_mm"], "com_y": chk["metrics"]["com_y_mm"],
            "com_h": chk["metrics"]["com_h_mm"],
            "margin_mm": chk["metrics"]["stability_margin_mm"],
            "support_mm2": chk["metrics"]["support_area_mm2"],
            "n_contact": chk["metrics"]["n_contact"],
            "heel_lift_mm": chk["metrics"]["heel_lift_mm"],
            "hand_gap_mm": chk["metrics"]["hand_gap_mm"],
            "hand_head_mm": chk["metrics"]["hand_head_mm"],
            "hand_torso_mm": chk["metrics"]["hand_torso_mm"],
            "foot_gap_mm": chk["metrics"]["foot_gap_mm"],
        })

    # ---------------------------------------------------------- 源文件
    with open(os.path.join(ddir, "poses_r3.json"), "w", encoding="utf-8") as fh:
        json.dump({"schema": "fd.poses/1.2", "rig": "FD-R3-FULL",
                   "coordinate": "见 rig.frame；yaw.mode=total_yaw 时由分配器拆给腰/台",
                   "poses": POSES}, fh, ensure_ascii=False, indent=1)
    with open(os.path.join(ddir, "poses_resolved.json"), "w", encoding="utf-8") as fh:
        json.dump({"schema": "fd.poses.resolved/1.2", "rig": "FD-R3-FULL",
                   "joint_order": rig.order, "poses": resolved}, fh, ensure_ascii=False, indent=1)

    # ---------------------------------------------------------- CSV
    cols = list(rows[0].keys())
    with open(os.path.join(ddir, "pose-checks.csv"), "w", encoding="utf-8-sig", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)

    # 关节映射表
    mrows = []
    for i, n in enumerate(rig.order):
        j = rig.joints[n]
        mrows.append({
            "idx": i, "bus_id": j["motor"]["id"], "joint": n, "role": j["role"],
            "chain": j["chain"], "axis": j["axis"], "model": j["model"],
            "min": j["min"], "max": j["max"], "home": j["home"],
            "soft_lo": round(rig.lo(n), 1), "soft_hi": round(rig.hi(n), 1),
            "vmax_dps": j["vmax"], "amax_dps2": j["amax"], "torque_cap_nm": j["torque_cap_nm"],
            "dir": j["dir"], "gear": j["gear"], "mirror_of": j["mirror_of"] or "",
            "counts_min": rig.to_counts(n, j["min"]), "counts_home": rig.to_counts(n, j["home"]),
            "counts_max": rig.to_counts(n, j["max"]),
            "pulse_min_us": rig.to_pulse(n, j["min"]), "pulse_max_us": rig.to_pulse(n, j["max"]),
            "sign_note": j["sign_note"],
        })
    with open(os.path.join(ddir, "mapping-table.csv"), "w", encoding="utf-8-sig", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(mrows[0].keys()))
        w.writeheader()
        w.writerows(mrows)

    # 裁剪族对照
    with open(os.path.join(ddir, "variants.json"), "r", encoding="utf-8") as fh:
        variants = json.load(fh)
    trows = []
    full = set(rig.order)
    for v in variants.get("variants", []):
        p = os.path.join(ddir, "rig_%s.json" % v["id"].replace("FD-R3-", "FD-R3-"))
        if not os.path.exists(p):
            cand = [f for f in os.listdir(ddir) if f.startswith("rig_") and v["id"].split("-")[-1] in f]
            p = os.path.join(ddir, cand[0]) if cand else None
        if not p or not os.path.exists(p):
            continue
        r2 = Rig(p)
        missing = [n for n in rig.order if n not in r2.joints]
        extra = [n for n in r2.order if n not in full]
        trows.append({
            "variant": r2.d["id"], "actuators": r2.d["actuator_count"],
            "missing_count": len(missing), "missing": " ".join(missing),
            "extra": " ".join(extra),
            "has_waist_yaw": "Y" if r2.has("waist_yaw") else "N",
            "has_base_yaw": "Y" if r2.has("base_yaw") else "N",
            "has_legs": "Y" if r2.has_legs() else "N",
            "hip_stance_keys": len(r2.turn.get("hip_keys") or []),
            "turn_rule": r2.turn.get("rule_fallback", "full（腰 ≤30 + 台余量，hip stance 按存在的 hip_*_yaw 数生效）"),
        })
    with open(os.path.join(ddir, "rig-trim-report.csv"), "w", encoding="utf-8-sig", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(trows[0].keys()))
        w.writeheader()
        w.writerows(trows)

    # ---------------------------------------------------------- 打印
    print("%-4s %-12s %-4s %-4s %-22s %7s %7s %9s %6s %5s %4s" %
          ("id", "name", "期望", "实际", "hard", "腰", "台", "margin", "heel", "接触", "hit"))
    for r in rows:
        mg = "退化(-∞)" if r["margin_mm"] < -999 else "%.2f" % r["margin_mm"]
        print("%-4s %-12s %-4s %-4s %-22s %7.1f %7.1f %9s %6.1f %5d %4s" %
              (r["pose"], r["name"][:6], r["expect"][:4], r["result"],
               r["hard"][:22], r["waist_yaw"], r["base_yaw"], mg,
               r["heel_lift_mm"], r["n_contact"], r["hit"]))
    bad = [r["pose"] for r in rows if r["hit"] == "N"]
    print("未按预期：" + (",".join(bad) if bad else "无"))
    print("PASS %d / %d" % (sum(1 for r in rows if r["result"] == "PASS"), len(rows)))

    # ---------------------------------------------------------- 图
    D.setup()
    fig, axes = D.fig3d(3, 4, (3.6, 3.9))
    for ax, rec in zip(axes, resolved):
        D.draw_platform(ax, rig.fig)
        D.draw_column(ax, rig.fig)
        k = {kk: v for kk, v in rec["keypoints"].items()}
        k.update({"head_r": rig.fig["head_r_mm"],
                  "com": [rec["metrics"]["com_x_mm"], rec["metrics"]["com_y_mm"],
                          rec["metrics"]["com_h_mm"] - rig.fig["pelvis_to_platform_mm"]],
                  "pelvis_dz": 0.0})
        D.draw_hull(ax, {"hull": rec["hull"]}, rig.fig)
        D.draw_figure(ax, k)
        col = "#2a9d8f" if rec["result"] == "PASS" else "#c1121f"
        D.style3d(ax, rig.fig, "%s %s\n%s" % (rec["id"], rec["name"], rec["result"]),
                  zoom=1.0)
        ax.title.set_color(col)
    for ax in axes[len(resolved):]:
        ax.set_axis_off()
    fig.suptitle("FigureDrive R3 · 全身 25 执行器姿态库（绿=合格，红=故意暴露的风险）",
                 fontsize=10, y=0.99)
    fig.savefig(os.path.join(fdir, "pose_grid.png"))
    plt.close(fig)

    # 稳定裕度条形图
    fig, ax = plt.subplots(figsize=(7.6, 3.4))
    ids = [r["pose"] for r in rows]
    mg = [max(r["margin_mm"], -13.0) for r in rows]
    cols = ["#2a9d8f" if r["result"] == "PASS" else "#c1121f" for r in rows]
    ax.bar(ids, mg, color=cols, alpha=0.85)
    ax.axhline(rig.safety["min_stability_margin_mm"], color="#e09f3e", lw=1.2, ls="--",
               label="软限 %.1f mm" % rig.safety["min_stability_margin_mm"])
    ax.axhline(0, color="#555", lw=0.9)
    for i, r in enumerate(rows):
        if r["margin_mm"] < -999:
            ax.text(i, -12.4, "退化\n(线接触)", ha="center", va="bottom", fontsize=6.5)
        else:
            ax.text(i, mg[i] + (0.5 if mg[i] >= 0 else -0.8), "%.1f" % mg[i],
                    ha="center", va="bottom", fontsize=7)
    ax.set_ylabel("静态稳定裕度 (mm)")
    ax.set_title("姿态静态稳定裕度（负值=CoM 落在支撑多边形外）")
    ax.legend(fontsize=8)
    ax.grid(axis="y", alpha=0.2)
    fig.savefig(os.path.join(fdir, "pose_stability.png"))
    plt.close(fig)

    # 俯视支撑多边形
    pick = ["P01", "P07", "P08", "P09"]
    fig, axes = plt.subplots(1, 4, figsize=(13.2, 3.6))
    for ax, pid in zip(axes, pick):
        rec = next(r for r in resolved if r["id"] == pid)
        k = {"sole_L": rec["sole"]["L"], "sole_R": rec["sole"]["R"]}
        st = {"hull": rec["hull"], "com": [rec["metrics"]["com_x_mm"], rec["metrics"]["com_y_mm"], 0],
              "com_eff": [rec["metrics"]["com_x_mm"], rec["metrics"]["com_y_mm"], 0]}
        D.topdown(ax, k, st, rig.fig, "%s %s (%.1f mm)" % (pid, next(r["name"] for r in rows if r["pose"] == pid),
                                                           rec["metrics"]["stability_margin_mm"]))
    fig.suptitle("俯视：脚掌接触面（橙=左/蓝=右）、支撑凸包（绿）、CoM（红点）", fontsize=10)
    fig.savefig(os.path.join(fdir, "pose_margin.png"))
    plt.close(fig)
    print("图已写：pose_grid / pose_stability / pose_margin")


if __name__ == "__main__":
    main()
