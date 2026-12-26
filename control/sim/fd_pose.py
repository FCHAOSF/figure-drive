#!/usr/bin/env python3
"""任务 1：13 DOF 姿态映射与 6 个典型姿势的限位/碰撞/转台参与验证。

输出
  data/poses_resolved.json   解析后的 13 关节目标 + turn 拆分 + 舵机指令
  data/pose-checks.csv       每姿势 × 每关节：角、软/硬限位、余量、总线计数、PWM 脉宽
  data/mapping-table.csv     canonical ↔ 舵机（符号/零位/计数/脉宽）
  figs/pose_grid.png         6 姿势线框（正视 + 俯视，俯视看转台角）
  figs/pose_margin.png       关节余量热力图
"""
import csv
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fd_core import Rig, data_dir, fig_dir, use_cjk

use_cjk()

RIG = Rig(os.path.join(data_dir(), "rig_FD-G2-A.json"))
POSES = json.load(open(os.path.join(data_dir(), "poses_g2.json"), encoding="utf-8"))
TURN_POSES = {"look_back", "turn_showcase"}


def segments(k):
    sg = []
    sg.append((k["pelvis"], k["neck"], 3.0))
    sg.append((k["neck"], k["head_center"], 2.0))
    for s in ("L", "R"):
        sg.append((k["shoulder_" + s], k["elbow_" + s], 3.0))
        sg.append((k["elbow_" + s], k["hand_" + s], 2.4))
        sg.append((k["neck"], k["shoulder_" + s], 2.0))
    return sg


def draw_front(ax, k, base_yaw=0.0, color="#0b5c8a"):
    for a, b, lw in segments(k):
        ax.plot([a[0], b[0]], [a[2], b[2]], "-", lw=lw, color=color, solid_capstyle="round")
    ax.add_patch(Circle((k["head_center"][0], k["head_center"][2]), k["head_r"],
                        fill=False, lw=1.6, color=color))
    for hn in ("hand_L", "hand_R"):
        h = k[hn]
        ax.plot([h[0]], [h[2]], "o", ms=3, color="#a12622")
    ax.plot([-70, 70], [-RIG.fig["pelvis_to_desk_mm"]] * 2, "-", color="#aaaaaa", lw=1)
    ax.set_xlim(-95, 95)
    ax.set_ylim(-115, 145)
    ax.set_aspect("equal")
    ax.set_title("front  (base=%+.0f°)" % base_yaw, fontsize=8)
    ax.axis("off")


def draw_top(ax, k, base_yaw=0.0):
    ax.add_patch(Circle((0, 0), 170, fill=False, ls="--", lw=0.8, color="#c9d1d6"))
    for a, b, lw in segments(k):
        ax.plot([a[0], b[0]], [a[1], b[1]], "-", lw=max(lw - 1, 1.0), color="#0b5c8a")
    for hn in ("hand_L", "hand_R"):
        ax.plot([k[hn][0]], [k[hn][1]], "o", ms=2.6, color="#a12622")
    ax.plot([0], [0], "k+", ms=6)
    ax.set_aspect("equal")
    ax.set_xlim(-190, 190)
    ax.set_ylim(-190, 190)
    ax.set_title("top  (sweep Ø340)", fontsize=8)
    ax.axis("off")


def main():
    rows, resolved, summary = [], [], []
    for pose in POSES["poses"]:
        p, tinfo = RIG.resolve_pose(pose)
        chk = RIG.check_pose(p, pose["id"])
        need_turn = abs(tinfo["base"]) > 1e-6
        summary.append({
            "id": pose["id"], "label": pose.get("label"),
            "total_yaw": tinfo["total_yaw"], "waist": round(tinfo["waist"], 1),
            "base": round(tinfo["base"], 1), "turn_mode": tinfo["turn_mode"],
            "turn_participates": need_turn,
            "hard": len(chk["hard"]), "soft": len(chk["soft"]),
            "verdict": "FAIL" if chk["hard"] else ("WARN" if chk["soft"] else "PASS"),
            "metrics": chk["metrics"],
            "issues": [i["joint"] + ":" + i["kind"] for i in chk["hard"] + chk["soft"]],
        })
        resolved.append({
            "id": pose["id"], "label": pose.get("label"), "tags": pose.get("tags", []),
            "joints": {n: round(p[n], 2) for n in RIG.order},
            "turn": tinfo,
            "servo": {n: {"counts": RIG.to_counts(n, p[n]), "pulse_us": RIG.to_pulse(n, p[n])}
                      for n in RIG.order},
            "check": {"hard": chk["hard"], "soft": chk["soft"], "metrics": chk["metrics"]},
        })
        for n in RIG.order:
            j = RIG.joints[n]
            v = p[n]
            m = min(v - j["min"], j["max"] - v)
            rows.append({
                "pose": pose["id"], "joint": n, "axis": j["axis"],
                "deg": round(v, 2), "min": j["min"], "max": j["max"],
                "margin_deg": round(m, 2), "margin_pct": round(100 * m / (j["max"] - j["min"]), 1),
                "soft_ok": int(RIG.lo(n) - 1e-6 <= v <= RIG.hi(n) + 1e-6),
                "hard_ok": int(j["min"] - 1e-6 <= v <= j["max"] + 1e-6),
                "counts": RIG.to_counts(n, v), "pulse_us": RIG.to_pulse(n, v),
                "dir": j["dir"], "zero": j["zero"],
            })

    with open(os.path.join(data_dir(), "pose-checks.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    with open(os.path.join(data_dir(), "mapping-table.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["idx", "joint", "axis", "min", "max", "vmax", "home", "zero",
                    "dir", "gear", "deg_per_count", "counts_at_home", "pulse_at_home",
                    "motor", "bus_id", "mirror_of", "torque_cap_nm"])
        for i, n in enumerate(RIG.order):
            j = RIG.joints[n]
            w.writerow([i, n, j["axis"], j["min"], j["max"], j["vmax"], j["home"], j["zero"],
                        j["dir"], j["gear"], RIG.cal["deg_per_count"],
                        RIG.to_counts(n, j["home"]), RIG.to_pulse(n, j["home"]),
                        j["motor"]["model"], j["motor"]["id"], j["mirror_of"] or "-", j["torque_cap_nm"]])

    with open(os.path.join(data_dir(), "poses_resolved.json"), "w", encoding="utf-8") as fh:
        json.dump({"schema": "fd.poses.resolved/1", "rig_profile": RIG.d["id"],
                   "generated_by": "sim/fd_pose.py", "poses": resolved}, fh,
                  ensure_ascii=False, indent=1)

    # ---- 图 1：6 姿势网格（只取正例）
    good = [r for r in resolved if "BAD" not in r["id"]]
    fig, axes = plt.subplots(2, len(good), figsize=(2.35 * len(good), 4.6))
    for i, r in enumerate(good):
        p = {n: r["joints"][n] for n in RIG.order}
        k = RIG.check_pose(p)["fk"]
        draw_front(axes[0][i], k, r["turn"]["base"])
        axes[0][i].set_title("\n" + r["id"].replace("_", " "), fontsize=7.2)
        draw_top(axes[1][i], k, r["turn"]["base"])
        tag = "转台参与 %+.0f°" % r["turn"]["base"] if abs(r["turn"]["base"]) > 1e-6 else "转台不动"
        axes[1][i].set_xlabel(tag, fontsize=6.8)
    fig.suptitle("FD-G2-A · 6 典型姿势线框（上：正视；下：俯视 + 转台角）", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir(), "pose_grid.png"), dpi=170)
    plt.close(fig)

    # ---- 图 2：关节余量热力图（余量 / 行程一半，越红越贴限位）
    import numpy as _np
    ids = [r["id"] for r in resolved]
    M = _np.zeros((len(RIG.order), len(ids)))
    for ci, r in enumerate(resolved):
        for ri, n in enumerate(RIG.order):
            j = RIG.joints[n]
            half = (j["max"] - j["min"]) / 2.0
            m = min(r["joints"][n] - j["min"], j["max"] - r["joints"][n])
            M[ri, ci] = m / half  # 1 = 在中位, 0 = 贴死限位, <0 = 越界
    fig, ax = plt.subplots(figsize=(8.2, 5.4))
    im = ax.imshow(M, cmap="RdYlGn", vmin=-0.3, vmax=1.0, aspect="auto")
    ax.set_xticks(range(len(ids)))
    ax.set_xticklabels([i.replace("_", "\n") for i in ids], fontsize=6.4)
    ax.set_yticks(range(len(RIG.order)))
    ax.set_yticklabels(RIG.order, fontsize=7.4)
    for ri in range(M.shape[0]):
        for ci in range(M.shape[1]):
            v = M[ri, ci]
            if v < 0.15:
                ax.text(ci, ri, "%.2f" % v, ha="center", va="center", fontsize=5.6,
                        color="#7a0000" if v < 0 else "#3a3a3a")
    ax.set_title("关节余量（0 = 贴死硬限位，1 = 行程中点，红 = 边界风险）", fontsize=9)
    fig.colorbar(im, ax=ax, shrink=0.8, label="margin / half-range")
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir(), "pose_margin.png"), dpi=170)
    plt.close(fig)

    print(json.dumps(summary, ensure_ascii=False, indent=1))
    return summary


if __name__ == "__main__":
    main()
