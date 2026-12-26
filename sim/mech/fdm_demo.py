#!/usr/bin/env python3
"""fdm_demo —— 生成可交互 HTML 演示的数据与页面。

产物：demo/mech/index.html（双击即用，无外部依赖）
数据：内联 JS（零件表 / 25 槽位 / 舞蹈轨迹 / 各表）
"""
import csv
import json
import math
import os

import numpy as np

import fdm_params as P
import fdm_model as M
import fdm_check as C
import fdm_dyn as D

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
DEMO = os.path.abspath(os.path.join(HERE, "../../demo/mech"))
os.makedirs(DEMO, exist_ok=True)


def rd(name):
    with open(os.path.join(OUT, name), encoding="utf-8") as f:
        return list(csv.DictReader(f))


def export():
    fig = P.figure(200.0)
    parts = []
    for p in M.build_parts(25, fig):
        if p["kind"] != "box":
            continue
        parts.append({
            "id": p["id"], "n": p["name"], "f": p["frame"],
            "c": [round(float(v), 2) for v in p["c"]],
            "h": [round(float(v), 2) for v in p["h"]],
            "m": p["mass"], "col": p["color"],
            "p": [int(v) for v in p["path"]],
        })
    slots = []
    for s in P.SLOTS:
        slot = s[0]
        lo2, hi2 = P.MECH_LIMITS.get(slot, (s[3], s[4]))
        slots.append({"s": slot, "code": s[1], "ax": s[2], "lo": s[3], "hi": s[4],
                      "home": s[5], "v": s[6], "model": s[7], "tier": s[8],
                      "mod": s[9], "mask": s[10], "fric": s[11],
                      "cap": s[12] if s[12] else P.SERVO[s[7]]["stall"],
                      "mlo": round(float(lo2), 1), "mhi": round(float(hi2), 1)})
    # 舞蹈：100 Hz -> 30 Hz，角度保留 1 位小数
    d = json.load(open("/home/trae/figuredrive/r3/control/data/dance_30s.json", encoding="utf-8"))
    order = d["joint_order"]
    T = len(d["tracks"][order[0]])
    src = np.linspace(0, T - 2, 900).astype(int)
    tracks = {str(s[0]): [] for s in P.SLOTS}
    for k in src:
        raw = {int(P.CTRL2SLOT[n]): float(d["tracks"][n][k]) for n in order}
        q, _s, _m = C.safe_q(raw)
        for s in P.SLOTS:
            tracks[str(s[0])].append(round(float(q[s[0]]), 1))
    # 每帧的最小间隙/包络（来自 clearance-dance.csv，10 Hz 采样，前端线性提示）
    cl = rd("clearance-dance.csv")
    env = rd("envelope-poses.csv")
    data = {
        "figure": {k: round(float(v), 3) for k, v in fig.items()},
        "parts": parts, "slots": slots,
        "masks": {str(k): P.MASKS[k] for k in P.MASK_ORDER},
        "tracks": tracks, "fps": 30,
        "poses": {k: C.safe_q(C.merge(v))[0] for k, v in C.POSES.items()},
        "risk": {k: C.safe_q(C.merge(v))[0] for k, v in C.RISK_POSES.items()},
        "torque": rd("torque-budget-dance.csv"),
        "clearance": rd("clearance-poses.csv"),
        "clearance_dance": cl,
        "envelope": env,
        "com": rd("com-stability-poses.csv"),
        "masks_tbl": rd("masks.csv"),
        "bus": rd("bus-channels.csv"),
        "carriage": rd("pelvis-carriage.csv"),
        "mass": rd("mass-budget.csv"),
        "summary": json.load(open(os.path.join(OUT, "summary.json"), encoding="utf-8")),
        "limits": {"desk": P.LIMITS["desk_xy"], "h": P.LIMITS["desk_z"],
                   "plat": P.LIMITS["platform_h"], "plat_r": fig["platform_r_mm"]},
        "mech": {"sh_abd_lo": M.L["sh_abd_mech_lo"]},
    }
    js = "const FD=" + json.dumps(data, ensure_ascii=False, separators=(",", ":")) + ";\n"
    open(os.path.join(DEMO, "data.js"), "w", encoding="utf-8").write(js)
    print("data.js", os.path.getsize(os.path.join(DEMO, "data.js")) // 1024, "KB")


if __name__ == "__main__":
    export()
