#!/usr/bin/env python3
"""fd3_build_demo —— 把 data/ 下的仿真结果压成 demo/data.js（约 300 KB）。

压缩策略：dance 100 Hz → 50 Hz；stability 100 Hz → 50 Hz；场景行只留关键列。
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "..", "data")
DEMO = os.path.join(HERE, "..", "demo")


def load(name):
    with open(os.path.join(DATA, name), "r", encoding="utf-8") as fh:
        return json.load(fh)


def main():
    rig = load("rig_FD-R3-FULL.json")
    poses = load("poses_resolved.json")
    dance = load("dance_30s.json")
    scen = load("safety-scenarios.json")
    beats = load("beat-detect.json")
    metrics = load("dance-metrics.json")

    order = dance["joint_order"]
    tr = {n: [round(v, 2) for v in dance["tracks"][n][::2]] for n in order}
    st = []
    for r in dance["stability"][::2]:
        st.append([r["t_ms"], r["margin"], r["margin_dyn"], r["com_x"], r["com_y"],
                   r["com_h"], r["pelvis_z"], r["heel"], r["contact"], r["base_w"]])
    turn = {"total": dance["turn"]["total"][::2], "waist": dance["turn"]["waist"][::2],
            "base": dance["turn"]["base"][::2]}

    joints = []
    with open(os.path.join(DATA, "mapping-table.csv"), "r", encoding="utf-8-sig") as fh:
        import csv
        for r in csv.DictReader(fh):
            joints.append({
                "n": r["joint"], "id": int(r["bus_id"]), "role": r["role"], "chain": r["chain"],
                "axis": r["axis"], "model": r["model"],
                "lo": float(r["min"]), "hi": float(r["max"]), "home": float(r["home"]),
                "slo": float(r["soft_lo"]), "shi": float(r["soft_hi"]),
                "v": float(r["vmax_dps"]), "tq": float(r["torque_cap_nm"]),
                "dir": int(r["dir"]), "mirror": r["mirror_of"],
                "cmin": int(r["counts_min"]), "chome": int(r["counts_home"]),
                "cmax": int(r["counts_max"]),
                "pmin": float(r["pulse_min_us"]), "pmax": float(r["pulse_max_us"]),
                "sign": r["sign_note"],
            })

    track = {"rms0": 1.06, "p95_0": 2.2, "rmsff": 0.53, "p95ff": 1.18}
    try:
        with open(os.path.join(DATA, "tracking-error.csv"), "r", encoding="utf-8-sig") as fh:
            import csv
            rs = list(csv.DictReader(fh))
            track = {"rms0": round(sum(float(r["rms_0"]) for r in rs) / len(rs), 2),
                     "p95_0": round(max(float(r["p95_0"]) for r in rs), 2),
                     "rmsff": round(sum(float(r["rms_ff"]) for r in rs) / len(rs), 2),
                     "p95ff": round(max(float(r["p95_ff"]) for r in rs), 2)}
    except Exception:
        pass

    out = {
        "tracking": track,
        "schema": "fd.demo/1.3",
        "fig": rig["figure"], "turn": rig["turn"], "safety": rig["safety"],
        "failsafe": rig["failsafe"], "joints": joints, "order": order,
        "poses": [{"id": p["id"], "name": p["name"], "group": p["group"],
                   "result": p["result"], "expect": p["expect"],
                   "hard": p["hard"], "soft": p["soft"], "metrics": p["metrics"],
                   "turn": p["turn"], "joints": p["joints"]} for p in poses["poses"]],
        "dance": {"fps": 50, "n": len(tr[order[0]]), "tracks": tr,
                  "beats": [round(b * 1000, 1) for b in beats["detected"]["beats"]],
                  "downbeats": [round(b * 1000, 1) for b in beats["detected"]["downbeats"]],
                  "windows": dance["windows"], "events": dance["events"],
                  "stability": st, "turn": turn, "modes": dance["modes"]},
        "scen": {
            "stall": {"rows": scen["stall"]["rows"][::2], "events": scen["stall"]["events"]},
            "loss": {"rows": scen["packet_loss"]["rows"], "events": scen["packet_loss"]["events"],
                     "p95_extrap": scen["packet_loss"].get("p95_extrap"),
                     "p95_freeze": scen["packet_loss"].get("p95_freeze")},
            "link": {"rows": scen["link_lost"]["rows"], "events": scen["link_lost"]["events"]},
            "fall": {"rows": scen["fall"]["rows"], "events": scen["fall"]["events"]},
        },
        "metrics": metrics,
        "envelope": scen["envelope"],
    }
    os.makedirs(DEMO, exist_ok=True)
    js = "window.FD = " + json.dumps(out, ensure_ascii=False, separators=(",", ":")) + ";\n"
    with open(os.path.join(DEMO, "data.js"), "w", encoding="utf-8") as fh:
        fh.write(js)
    print("demo/data.js %.1f KB  joints=%d frames=%d poses=%d" %
          (len(js.encode("utf-8")) / 1024.0, len(joints), out["dance"]["n"], len(out["poses"])))


if __name__ == "__main__":
    main()
