#!/usr/bin/env python3
"""离线 BPM / 节拍检测：音频 -> beatmap.json（供固件与演示共用）。

算法链路（每一步都可单独打印、单独验证，没有黑盒模型）：
  1. STFT（2048/256）取对数幅度谱，谱通量（半波整流）得到 onset 包络；
     另算 30-250Hz 低频通量，代表底鼓；
  2. 包络去局部均值 + 归一化；
  3. 自相关 + 谐波梳 + 对数正态速度先验（中心 120BPM）-> 拍周期 bpm0；
  4. 动态规划节拍跟踪（Ellis 2007，代价 -λ·log(间隔/周期)²）-> 带抖动的拍点；
  5. 用 bpm0 把拍点投影到整数拍号，去重后最小二乘 -> 等距栅格（BPM + 相位）。
     这一步是关键：DP 在稀疏段落会漏拍（间隔变成 2 拍），投影法能把漏拍补回来；
  6. 首拍（downbeat）：两条独立线索投票
       a) 和声变化：每拍在 40-200Hz 取基频峰值，跨拍频率突变处在小节首拍（和弦换位）
       b) 低频能量：30-250Hz 通量在首拍最强
     两轴投票后取相位；分不清时给出低置信度，允许 --phase 人工覆盖；
  7. 输出每拍强度、逐小节 RMS，供演示做音画对齐和能量配色。

用法：
  python3 tools/beat_detect.py [音频] [--out build/beatmap.json] [--phase 0]
  非 wav 音频自动 ffmpeg 转 44.1k 单声道。
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import tempfile
import wave

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

N_FFT = 2048
HOP = 256
LAMBDA_TIGHT = 60.0
BPM_MIN, BPM_MAX = 55.0, 200.0


# ---------------------------------------------------------------- 音频读取
def load_mono(path: str, target_sr: int = 44100) -> tuple[np.ndarray, int]:
    tmp = None
    if not path.lower().endswith(".wav"):
        tmp = tempfile.NamedTemporaryFile(suffix=".wav", delete=False)
        tmp.close()
        subprocess.run(
            ["ffmpeg", "-y", "-loglevel", "error", "-i", path,
             "-ac", "1", "-ar", str(target_sr), tmp.name],
            check=True,
        )
        path = tmp.name
    try:
        with wave.open(path, "rb") as w:
            sr, ch, sw = w.getframerate(), w.getnchannels(), w.getsampwidth()
            raw = w.readframes(w.getnframes())
        dtype = {1: np.uint8, 2: "<i2", 4: "<i4"}[sw]
        x = np.frombuffer(raw, dtype=dtype).astype(np.float32)
        x = (x - 128.0) / 128.0 if sw == 1 else x / float(np.iinfo(dtype).max)
        if ch > 1:
            x = x.reshape(-1, ch).mean(axis=1)
        if sr != target_sr:
            x = resample_linear(x, sr, target_sr)
            sr = target_sr
        return x, sr
    finally:
        if tmp is not None:
            os.unlink(tmp.name)


def resample_linear(x: np.ndarray, sr_in: int, sr_out: int) -> np.ndarray:
    n_out = int(len(x) * sr_out / sr_in)
    xi = np.linspace(0, len(x) - 1, n_out)
    return np.interp(xi, np.arange(len(x)), x).astype(np.float32)


# ---------------------------------------------------------------- onset 包络
def onset_envelopes(x: np.ndarray, sr: int) -> dict:
    win = np.hanning(N_FFT).astype(np.float32)
    n_frames = 1 + (len(x) - N_FFT) // HOP
    idx = np.arange(N_FFT)[None, :] + HOP * np.arange(n_frames)[:, None]
    mag = np.abs(np.fft.rfft(x[idx] * win, axis=1))
    logmag = np.log1p(10.0 * mag)
    diff = np.diff(logmag, axis=0, prepend=logmag[:1])
    flux = np.maximum(0.0, diff).sum(axis=1)
    freqs = np.fft.rfftfreq(N_FFT, 1.0 / sr)
    lo = (freqs >= 30) & (freqs <= 250)
    flux_low = np.maximum(0.0, diff[:, lo]).sum(axis=1)
    times = (np.arange(n_frames) * HOP + N_FFT / 2) / sr
    return {"times": times, "flux": flux, "flux_low": flux_low, "frame_rate": sr / HOP}


def normalize_env(env: np.ndarray, fps: float, win_s: float = 0.5) -> np.ndarray:
    w = max(3, int(win_s * fps) | 1)
    local = np.convolve(env, np.ones(w) / w, mode="same")
    out = np.maximum(0.0, env - local)
    return out / (out.std() + 1e-9)


# ---------------------------------------------------------------- 速度估计
def tempo_candidates(env: np.ndarray, fps: float, top_k: int = 6) -> list[dict]:
    e = env - env.mean()
    n = 1 << int(np.ceil(np.log2(len(e) * 2)))
    spec = np.fft.rfft(e, n)
    acf = np.fft.irfft(spec * np.conj(spec), n)[: len(e)]
    acf = acf / (acf[0] + 1e-9)

    def acf_at(lag: float) -> float:
        if lag < 1 or lag >= len(acf) - 1:
            return 0.0
        i = int(lag)
        f = lag - i
        return float(acf[i] * (1 - f) + acf[i + 1] * f)

    out = []
    bpm = BPM_MIN
    while bpm <= BPM_MAX:
        p = 60.0 / bpm * fps
        score = acf_at(p) + 0.5 * acf_at(2 * p) + 0.25 * acf_at(3 * p)
        if p * 0.5 >= 2:
            score += 0.15 * acf_at(p * 0.5)
        prior = float(np.exp(-0.5 * (np.log2(bpm / 120.0) / 0.85) ** 2))
        out.append({"bpm": round(bpm, 2), "raw_score": round(score, 4),
                    "prior": round(prior, 4), "score": round(score * prior, 4)})
        bpm += 0.25
    out.sort(key=lambda d: -d["score"])
    return out[:top_k]


# ---------------------------------------------------------------- 拍点跟踪
def track_beats(env: np.ndarray, period: float, tightness: float = LAMBDA_TIGHT) -> np.ndarray:
    """Ellis 动态规划。返回拍点帧序号。"""
    n = len(env)
    lo = max(2, int(period * 0.5))
    hi = int(period * 2.0) + 1
    tau = np.arange(lo, hi + 1)
    penalty = tightness * (np.log(tau / period) ** 2)

    cum = np.zeros(n)
    back = np.full(n, -1, dtype=np.int32)
    for t in range(lo, n):
        m = min(len(tau), t - lo + 1)          # 只保留 t-tau>=0 的合法间隔
        if m <= 0:
            cum[t] = env[t]
            continue
        taus = tau[:m]
        prev = cum[t - taus] - penalty[:m]
        k = int(np.argmax(prev))
        if prev[k] > 0:
            cum[t] = env[t] + prev[k]
            back[t] = t - taus[k]
        else:
            cum[t] = env[t]

    tail_n = max(1, int(period * 1.5))
    start = int(np.argmax(cum[n - tail_n:])) + (n - tail_n)
    beats = []
    t = start
    while t >= 0:
        beats.append(t)
        t = int(back[t])
    beats.reverse()
    return np.array(beats, dtype=np.int32)


def fit_grid(beat_times: np.ndarray, strength: np.ndarray, period0: float) -> dict:
    """把带漏拍/抖动的 DP 拍点投影到整数拍号，再最小二乘拟合等距栅格。"""
    t0 = beat_times[0]
    period = period0
    idx = None
    for _ in range(3):
        idx = np.round((beat_times - t0) / period).astype(int)
        idx = idx - idx[0]
        # 同一拍号出现多次时保留 onset 更强的那个
        keep = {}
        for i, k in enumerate(idx):
            if k not in keep or strength[i] > strength[keep[k]]:
                keep[k] = i
        keys = np.array(sorted(keep))
        sel = np.array([keep[k] for k in keys])
        A = np.stack([keys.astype(np.float64), np.ones(len(keys))], axis=1)
        coef, *_ = np.linalg.lstsq(A, beat_times[sel], rcond=None)
        period, offset = float(coef[0]), float(coef[1])
    resid = beat_times[sel] - (period * keys + offset)
    return {
        "period_s": period,
        "bpm": 60.0 / period,
        "offset_s": offset,
        "max_index": int(keys.max()),
        "used_beats": int(len(keys)),
        "dropped_beats": int(len(beat_times) - len(keys)),
        "residual_ms_std": float(resid.std() * 1000),
        "residual_ms_max": float(np.abs(resid).max() * 1000),
    }


# ---------------------------------------------------------------- 首拍线索
def bass_pitch_per_beat(x: np.ndarray, sr: int, times: np.ndarray) -> np.ndarray:
    """每拍取 4096 点窗，在 40-200Hz 找基频峰（抛物线插值），用于检测和声变化点。"""
    n = 4096
    freqs = np.fft.rfft(np.zeros(n)).real  # 占位，下面统一算
    freqs = np.fft.rfftfreq(n, 1.0 / sr)
    band = (freqs >= 40) & (freqs <= 200)
    win = np.hanning(n)
    out = np.zeros(len(times))
    for i, t in enumerate(times):
        a = int(t * sr) - n // 2
        a = max(0, min(a, len(x) - n))
        seg = x[a:a + n]
        if len(seg) < n:
            seg = np.pad(seg, (0, n - len(seg)))
        mag = np.abs(np.fft.rfft(seg * win))
        idx = np.where(band)[0]
        j = idx[int(np.argmax(mag[idx]))]
        if 0 < j < len(mag) - 1:                       # 抛物线插值
            a_, b_, c_ = mag[j - 1], mag[j], mag[j + 1]
            denom = (a_ - 2 * b_ + c_)
            delta = 0.5 * (a_ - c_) / denom if abs(denom) > 1e-9 else 0.0
            delta = float(np.clip(delta, -0.5, 0.5))
        else:
            delta = 0.0
        out[i] = (j + delta) * sr / n
    return out


def detect_phase(times, flux_low, sr, fps, pitch, meter) -> dict:
    nb = len(times)
    # 每拍低频通量
    low = np.zeros(nb)
    for i, t in enumerate(times):
        f = int(round(t * fps))
        a, b = max(0, f - 2), min(len(flux_low), f + 3)
        low[i] = float(flux_low[a:b].max()) if b > a else 0.0
    low_n = low / (low.max() + 1e-9)

    # 和声变化：与前一拍的基频比变化超过 4% 视为换和弦
    change = np.zeros(nb)
    for i in range(1, nb):
        if pitch[i - 1] > 0 and abs(pitch[i] - pitch[i - 1]) / pitch[i - 1] > 0.04:
            change[i] = 1.0

    scores = []
    for p in range(meter):
        sel = np.arange(p, nb, meter)
        h = change[sel].mean() if len(sel) else 0.0
        l = low_n[sel].mean() if len(sel) else 0.0
        scores.append({"phase": p, "harmony": round(float(h), 3),
                       "lowband": round(float(l), 3),
                       "combined": round(0.7 * float(h) + 0.3 * float(l), 4)})
    order = sorted(scores, key=lambda d: -d["combined"])
    conf = float((order[0]["combined"] - order[1]["combined"]) / (order[0]["combined"] + 1e-9))
    return {"phase": order[0]["phase"], "confidence": round(conf, 3), "scores": scores}


# ---------------------------------------------------------------- 主流程
def detect(path: str, meter: int = 4, phase_override: int | None = None) -> dict:
    x, sr = load_mono(path)
    env_raw = onset_envelopes(x, sr)
    fps = env_raw["frame_rate"]
    flux = normalize_env(env_raw["flux"], fps)
    flux_low = normalize_env(env_raw["flux_low"], fps)

    cands = tempo_candidates(flux, fps)
    period0_s = 60.0 / cands[0]["bpm"]           # 秒
    frames = track_beats(flux, period0_s * fps)  # 帧
    btimes = env_raw["times"][frames]
    strength = flux[frames]

    grid = fit_grid(btimes, strength, period0_s)
    if grid["period_s"] <= 0:
        raise RuntimeError("拍周期拟合失败")

    # 等距栅格：DP 只从有 onset 的位置开始数拍，前面稀疏的拍会漏掉，
    # 因此以拟合栅格向前后补全，使拍点覆盖整段音频。
    times = grid["offset_s"] + grid["period_s"] * np.arange(grid["max_index"] + 1)
    pre = []
    t = times[0] - grid["period_s"]
    while t >= -0.05:
        pre.append(t)
        t -= grid["period_s"]
    if pre:
        times = np.concatenate([np.array(pre[::-1]), times])
    # 首拍贴着 0 时吸附到 0，避免负时间
    snap_ms = 0.0
    if times[0] < 0:
        snap_ms = float(-times[0] * 1000)
        times = times - times[0]

    bars = len(times) // meter
    n_beats = bars * meter          # 只保留整小节，避免尾部半小节
    times = times[:n_beats]
    if bars == 0:
        raise RuntimeError("未检测到足够的小节")

    # 每拍强度（0-1），供演示做强调
    bstr = np.zeros(n_beats)
    for i, t in enumerate(times):
        f = int(round(t * fps))
        a, b = max(0, f - 2), min(len(flux), f + 3)
        bstr[i] = float(flux[a:b].max()) if b > a else 0.0
    bstr /= (bstr.max() + 1e-9)

    pitch = bass_pitch_per_beat(x, sr, times)
    ph = detect_phase(times, flux_low, sr, fps, pitch, meter)
    phase = ph["phase"] if phase_override is None else phase_override
    downbeats = times[phase::meter]

    bar_rms = []
    for k, tb in enumerate(downbeats):
        t_end = downbeats[k + 1] if k + 1 < len(downbeats) else times[-1] + grid["period_s"]
        a, b = int(tb * sr), min(len(x), int(t_end * sr))
        bar_rms.append(float(np.sqrt(np.mean(x[a:b] ** 2)) + 1e-9))
    peak = float(np.max(bar_rms)) or 1.0

    return {
        "version": "05.1",
        "source": {"file": os.path.relpath(path, HERE), "sample_rate": sr,
                   "duration_s": round(len(x) / sr, 3)},
        "bpm": round(grid["bpm"], 2),
        "bpm_rounded": int(round(grid["bpm"])),
        "period_s": round(grid["period_s"], 6),
        "meter": meter,
        "beats_per_bar": meter,
        "offset_s": round(float(times[0]), 4),
        "offset_snap_ms": round(snap_ms, 1),
        "beats": [round(float(t), 4) for t in times],
        "beat_strength": [round(float(v), 3) for v in bstr],
        "downbeats": [round(float(t), 4) for t in downbeats],
        "bars": bars,
        "bar_rms": [round(v / peak, 3) for v in bar_rms],
        "downbeat_detection": {
            "phase": phase,
            "phase_source": "manual_override" if phase_override is not None else "auto(harmony 0.7 + lowband 0.3)",
            "confidence": ph["confidence"],
            "scores": ph["scores"],
            "note": "和弦每小节一换的曲目置信度高；4/4 全底鼓的曲目两条线索都会打平，此时用 --phase 人工指定",
        },
        "grid_fit": {
            "residual_ms_std": round(grid["residual_ms_std"], 2),
            "residual_ms_max": round(grid["residual_ms_max"], 2),
            "beats_from_dp": int(len(btimes)),
            "beats_used": grid["used_beats"],
            "dropped_dp_beats": grid["dropped_beats"],
        },
        "confidence": {
            "tempo": round(float(cands[0]["score"] / (cands[1]["score"] + 1e-9)), 3),
            "note": "tempo = 首选/次选谱得分比，>1.1 视为无倍速歧义",
        },
        "tempo_candidates": cands,
        "detector": {"method": "spectral_flux -> comb tempo -> DP beat tracking -> index projection + LSQ grid",
                     "n_fft": N_FFT, "hop": HOP, "lambda": LAMBDA_TIGHT,
                     "frame_rate_hz": round(fps, 2)},
    }


def verify_against_truth(bm: dict, gt_path: str) -> dict:
    with open(gt_path, encoding="utf-8") as f:
        gt = json.load(f)
    det = np.array(bm["beats"])
    ref = np.array(gt["beat_times"])
    ref = ref[ref <= det[-1] + 1e-6]
    errs = np.array([float(np.min(np.abs(det - t))) for t in ref])

    best_shift, best_err = 0, 1e9
    for shift in range(-2, 3):
        cand = np.array(bm["downbeats"]) + shift * bm["period_s"]
        e = float(np.min(np.abs(cand[:, None] - np.array(gt["downbeat_times"])[None, :])))
        if e < best_err:
            best_err, best_shift = e, shift

    return {
        "bpm_gt": gt["bpm"], "bpm_detected": bm["bpm"],
        "bpm_error": round(bm["bpm"] - gt["bpm"], 3),
        "beats_compared": int(len(errs)),
        "beat_err_ms_median": round(float(np.median(errs)) * 1000, 2),
        "beat_err_ms_max": round(float(errs.max()) * 1000, 2),
        "downbeat_shift_beats": best_shift,
        "downbeat_err_ms": round(best_err * 1000, 2),
        "pass": bool(abs(bm["bpm"] - gt["bpm"]) < 1.0 and np.median(errs) < 0.03 and best_shift == 0),
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("audio", nargs="?", default=os.path.join(HERE, "audio", "track_showcase.wav"))
    ap.add_argument("--out", default=os.path.join(HERE, "build", "beatmap.json"))
    ap.add_argument("--gt", default=os.path.join(HERE, "audio", "ground_truth.json"))
    ap.add_argument("--meter", type=int, default=4)
    ap.add_argument("--phase", type=int, default=None, help="人工指定首拍相位 0..meter-1")
    args = ap.parse_args()

    bm = detect(args.audio, meter=args.meter, phase_override=args.phase)
    os.makedirs(os.path.dirname(args.out), exist_ok=True)

    print(f"BPM        : {bm['bpm']} (tempo conf {bm['confidence']['tempo']})")
    print(f"beats/bars : {len(bm['beats'])} / {bm['bars']}, offset {bm['offset_s']}s")
    print(f"downbeat   : phase {bm['downbeat_detection']['phase']} "
          f"(conf {bm['downbeat_detection']['confidence']}, {bm['downbeat_detection']['phase_source']})")
    print(f"grid fit   : std {bm['grid_fit']['residual_ms_std']}ms / max {bm['grid_fit']['residual_ms_max']}ms, "
          f"dp beats {bm['grid_fit']['beats_from_dp']} -> used {bm['grid_fit']['beats_used']}")
    print("candidates : " + ", ".join(str(c["bpm"]) for c in bm["tempo_candidates"]))

    lines = [f"bpm={bm['bpm']} conf={bm['confidence']['tempo']}",
             f"beats={len(bm['beats'])} bars={bm['bars']} offset={bm['offset_s']}",
             f"grid_std={bm['grid_fit']['residual_ms_std']}ms"]

    if os.path.exists(args.gt):
        v = verify_against_truth(bm, args.gt)
        bm["ground_truth_check"] = v
        txt = (f"truth: bpm {v['bpm_detected']} vs {v['bpm_gt']} (err {v['bpm_error']}), "
               f"beat err median {v['beat_err_ms_median']}ms / max {v['beat_err_ms_max']}ms, "
               f"downbeat shift {v['downbeat_shift_beats']}, {'PASS' if v['pass'] else 'FAIL'}")
        print(txt)
        lines.append(txt)

    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(bm, f, ensure_ascii=False, indent=1)
    with open(os.path.join(HERE, "build", "beat_detect_report.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    if "ground_truth_check" in bm and not bm["ground_truth_check"]["pass"]:
        sys.exit(3)


if __name__ == "__main__":
    main()
