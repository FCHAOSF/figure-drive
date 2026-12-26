#!/usr/bin/env python3
"""把仿真产物打包成 demo/data.js（离线可用，file:// 直接打开）。

除搬运外还做两件事：
  1) 用与 report 相同的 100 Hz 环模型重算 actual（q_actual = target + 跟踪误差），
     保证"演示里看到的滞后"与"报告里的误差"是同一份数据；
  2) 为每个真实拍点抽一组"反应式/预测式"实际误差，供面板实时显示。
"""
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fd_core import Rig, data_dir
import fd_track as T

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
DEMO = os.path.join(ROOT, "demo")


def r1(x):
    return round(float(x), 1)


def main():
    rig = Rig(os.path.join(data_dir(), "rig_FD-G2-A.json"))
    dance = json.load(open(os.path.join(data_dir(), "dance_30s.json"), encoding="utf-8"))
    poses = json.load(open(os.path.join(data_dir(), "poses_resolved.json"), encoding="utf-8"))
    fsv = json.load(open(os.path.join(data_dir(), "failsafe-events.json"), encoding="utf-8"))
    beat = json.load(open(os.path.join(data_dir(), "beat-detect.json"), encoding="utf-8"))
    lib = json.load(open(os.path.join(data_dir(), "dance_library.json"), encoding="utf-8"))

    # --- 100 Hz 跟踪误差（无前馈 / 有前馈）
    err, loop, tracks = T.run_tracking(rig, dance, ff_ms=0.0)
    err_ff, _, _ = T.run_tracking(rig, dance, ff_ms=(T.TAU + T.DT) * 1000)
    actual = {n: [r1(tracks[n][i] + err[n][i]) for i in range(len(tracks[n]))] for n in rig.order}

    # --- 每个拍点的一次抽样（反应式 / 预测式）
    rng = np.random.default_rng(11)
    per_beat = []
    det_lat = 1024 / 2 / 22050 * 1000 + 256 / 22050 * 1000
    for tb in dance["beats_ms"]:
        L_mech = float(rng.triangular(38, 46, 72))
        L_mech_hat = 46.0 + float(rng.normal(0, 4))
        L_net = float(max(0.5, rng.lognormal(math.log(3.0), 0.7)))
        L_proc = float(rng.uniform(2, 4))
        jit = float(rng.normal(0, 1.5))
        e_naive = det_lat + L_proc + L_net + L_mech + jit
        e_pred = (L_proc - 3.0) + (L_net - 3.0) + (L_mech - L_mech_hat) + jit
        per_beat.append({"t": tb, "naive": round(e_naive, 1), "pred": round(e_pred, 1)})

    sync = dance["metrics"]["sync"]
    dturn = dance["targets_total_yaw"]

    # --- 降级剧本（50 Hz 抽样，减半体积）
    def ds(a, k=2):
        return [r1(v) for v in a[::k]]

    stall = fsv["stall"]
    pl = fsv["packet_loss"]
    ll = fsv["link_lost"]
    failsafe = {
        "fps": 50,
        "stall": {"t_block": stall["t_block"],
                  "detect_current_t": fsv["summary"]["stall"]["detect_current_t"],
                  "detect_error_t": fsv["summary"]["stall"]["detect_error_t"],
                  "max_err_a": fsv["summary"]["stall"]["max_err_current_detector"],
                  "max_err_b": fsv["summary"]["stall"]["max_err_error_detector"],
                  "err": ds(stall["err"]), "i_ma": ds(stall["i_ma"]),
                  "q": ds(stall["q"]), "target": ds(stall["target"]),
                  "cmd": ds(stall["cmd"])},
        "packet_loss": {"loss": [int(x) for x in pl["loss"][::2]],
                        "p95": fsv["summary"]["packet_loss"]["p95_deg"],
                        "max": fsv["summary"]["packet_loss"]["max_deg"],
                        "worst": pl["worst"],
                        "err": ds(pl["err"][pl["worst"]]),
                        "base": ds(pl["err"]["base_yaw"] if "base_yaw" in pl["err"] else [])},
        "link_lost": {"t_cut": ll["t_cut"],
                      "states": ll["states"][::2],
                      "q": {k: ds(v) for k, v in ll["q"].items()},
                      "events": ll["events"]},
    }

    out = {
        "generated_by": "sim/fd_build_demo.py",
        "rig": {
            "id": rig.d["id"], "figure": rig.fig, "turn": rig.turn, "safety": rig.safety,
            "joints": [{"name": n, "min": rig.joints[n]["min"], "max": rig.joints[n]["max"],
                        "home": rig.joints[n]["home"], "vmax": rig.joints[n]["vmax"],
                        "dir": rig.joints[n]["dir"], "zero": rig.joints[n]["zero"]}
                       for n in rig.order],
        },
        "poses": [{"id": p["id"], "label": p["label"], "joints": p["joints"],
                   "turn": p["turn"], "check": p["check"]} for p in poses["poses"]],
        "dance": {
            "fps": dance["fps"], "frames": dance["frames"], "duration_ms": dance["duration_ms"],
            "bpm": dance["bpm"], "beat_ms": dance["beat_ms"], "bar_ms": dance["bar_ms"],
            "beats_ms": dance["beats_ms"], "beats_detected_ms": dance["beats_detected_ms"],
            "downbeats_ms": dance["downbeats_ms"],
            "windows": dance["windows"], "events": dance["events"],
            "turn_modes": dance["turn_modes"], "total_yaw": dturn,
            "joint_order": dance["joint_order"],
            "tracks": dance["tracks"], "actual": actual,
            "metrics": dance["metrics"],
        },
        "sync": {"naive": sync["naive"], "predictive": sync["predictive"], "per_beat": per_beat},
        "beat": {"bpm_detected": beat["detected"]["bpm_detected"],
                 "bpm_error": beat["detected"]["bpm_error"],
                 "f1": beat["detected"]["beat_f1"],
                 "phase_offset_ms": beat["detected"]["phase_offset_ms"],
                 "truth_beats": beat["truth"]["beats"],
                 "detected_beats": beat["detected"]["beats"]},
        "library": [{"id": c["id"], "energy": c["energy"], "labels": c["labels"],
                     "feature": c["feature"]} for c in lib["clips"]],
        "failsafe": failsafe,
        "tracking": {
            "no_ff": {k: round(v, 3) for k, v in
                      T.stats(np.concatenate([np.abs(err[n]) for n in rig.order])).items()},
            "with_ff": {k: round(v, 3) for k, v in
                        T.stats(np.concatenate([np.abs(err_ff[n]) for n in rig.order])).items()},
            "tau_ms": T.TAU * 1000, "per_joint": [],
        },
    }
    for n in rig.order:
        out["tracking"]["per_joint"].append({
            "joint": n, "p95": round(T.stats(np.abs(err[n]))["p95"], 3),
            "p95_ff": round(T.stats(np.abs(err_ff[n]))["p95"], 3)})

    os.makedirs(DEMO, exist_ok=True)
    path = os.path.join(DEMO, "data.js")
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("// 由 sim/fd_build_demo.py 自动生成，勿手改\n")
        fh.write("window.FD = ")
        json.dump(out, fh, ensure_ascii=False, separators=(",", ":"))
        fh.write(";\n")
    kb = os.path.getsize(path) / 1024.0
    print("wrote %s  (%.0f KB)" % (path, kb))


if __name__ == "__main__":
    main()
