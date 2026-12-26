#!/usr/bin/env python3
"""一键复现：姿态 → 舞蹈 → 跟踪/降级 → 打包 demo，并汇总 data/metrics.json。

用法：
    python3 sim/run_all.py
依赖：numpy、matplotlib（仅标准库之外的这两个）。全部图与数据写在 sim/figs 与 data。
"""
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DATA = os.path.join(ROOT, "data")


def run(script):
    print("\n=== %s ===" % script)
    r = subprocess.run([sys.executable, os.path.join(HERE, script)], cwd=HERE)
    if r.returncode != 0:
        raise SystemExit("失败：%s" % script)


def load(name):
    with open(os.path.join(DATA, name), encoding="utf-8") as fh:
        return json.load(fh)


def main():
    run("fd_pose.py")
    run("fd_beats.py")
    run("fd_track.py")
    run("fd_build_demo.py")

    poses = load("poses_resolved.json")["poses"]
    dance = load("dance_30s.json")
    beat = load("beat-detect.json")
    fsv = load("failsafe-events.json")["summary"]

    verdict = {}
    for p in poses:
        c = p["check"]
        verdict[p["id"]] = "FAIL" if c["hard"] else ("WARN" if c["soft"] else "PASS")

    metrics = {
        "rig": "FD-G2-A (13 DOF, 1/10 190-230mm)",
        "pose": {
            "poses": len(poses),
            "pass": sum(1 for v in verdict.values() if v == "PASS"),
            "warn": sum(1 for v in verdict.values() if v == "WARN"),
            "fail": sum(1 for v in verdict.values() if v == "FAIL"),
            "needs_turntable": [p["id"] for p in poses if abs(p["turn"]["base"]) > 1e-6],
            "verdict": verdict,
            "bow_soft_limit": [s["joint"] for p in poses if p["id"] == "bow" for s in p["check"]["soft"]],
        },
        "beat": {
            "bpm_true": beat["truth"]["bpm"],
            "bpm_detected": beat["detected"]["bpm_detected"],
            "bpm_error": beat["detected"]["bpm_error"],
            "beat_f1": beat["detected"]["beat_f1"],
            "phase_offset_ms": beat["detected"]["phase_offset_ms"],
            "beats": beat["detected"]["beat_count"],
        },
        "dance": {
            "frames": dance["frames"], "fps": dance["fps"],
            "windows": [w["clip"] for w in dance["windows"]],
            "clamp_hits": dance["metrics"]["clamp_hits"],
            "rate_limit_frames": dance["metrics"]["rate_limit_joints"],
            "limit_shape_error_deg": dance["metrics"]["limit_shape_error"],
            "sync": dance["metrics"]["sync"],
        },
        "tracking": {
            "no_ff": fsv["no_ff"], "with_ff": fsv["with_ff"],
            "tau_ms": fsv["tau_ms"],
        },
        "failsafe": {
            "stall": fsv["stall"], "packet_loss": fsv["packet_loss"],
            "link_lost": fsv["link_lost"],
        },
        "sync_13node": fsv["sync"],
        "quantization": fsv["quantization"],
    }
    path = os.path.join(DATA, "metrics.json")
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(metrics, fh, ensure_ascii=False, indent=1)

    print("\n=== 汇总 ===")
    print(json.dumps({
        "poses": {k: metrics["pose"][k] for k in ("pass", "warn", "fail")},
        "turntable_poses": metrics["pose"]["needs_turntable"],
        "bpm": metrics["beat"]["bpm_detected"], "f1": metrics["beat"]["beat_f1"],
        "sync_naive_p95": round(metrics["dance"]["sync"]["naive"]["p95"], 1),
        "sync_pred_p95": round(metrics["dance"]["sync"]["predictive"]["p95"], 1),
        "track_p95": metrics["tracking"]["no_ff"]["p95"],
        "track_p95_ff": metrics["tracking"]["with_ff"]["p95"],
    }, ensure_ascii=False, indent=1))
    print("\nmetrics -> %s" % path)


if __name__ == "__main__":
    main()
