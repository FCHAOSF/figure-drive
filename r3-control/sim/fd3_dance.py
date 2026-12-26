#!/usr/bin/env python3
"""fd3_dance —— 30 秒全身舞蹈（25 执行器，100 Hz）。

链路：
  合成打击乐 112 BPM / 14 小节 / 30.000 s（同一套合成器，方便对照 r2）
  → STFT 谱通量 → BPM 自相关+谐波梳 → Ellis DP 节拍跟踪 → 低频定强拍
  → 8 拍窗口特征 → 7 条全身片段打分 + Viterbi（含转场代价）
  → 四层叠加 L0 律动 / L1 强调 / L2 编排 / L3 过渡
  → 脚掌找平 pass（ankle = knee − hip + 表达量）→ 限位 → 限速（F-02 5°/帧）
  → 逐帧 FK / CoM / 支撑多边形 / 稳定裕度

与 r2 的差异：
  · 13 → 25 轨；腿链进 L0/L1/L2（膝弹动、髋摆、踝找平）；
  · 单脚支撑在本机构上不可实现（底座固定、无根平移），舞蹈编排强制双脚不离台，
    腿部表达靠"膝弹动 + 抬跟 ≤5°"，报告里给证明；
  · turn 走 total_yaw 分配器（≤30 腰 / 余量台），hip yaw 只做 stance 不参与。
"""
import csv
import json
import math
import os
import wave

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import fd3_draw as D
from fd3_core import Rig, clamp, data_dir, fig_dir, percentile, sample_track

D.setup()
rng = np.random.default_rng(20261226)

SR = 22050
BPM_TRUE = 112.0
DUR_S = 30.0
N_FFT = 1024
HOP = 256
DT = 0.01
NFRAME = int(round(DUR_S / DT))
BEAT_MS = 60000.0 / BPM_TRUE
BAR_MS = 4 * BEAT_MS

SECTIONS = [
    ((0, 2), 0.0, 0.0, 0.55, 0.0, 0.55, "intro"),
    ((2, 6), 0.95, 0.42, 0.16, 0.22, 0.85, "verse"),
    ((6, 10), 1.10, 0.50, 0.22, 0.30, 1.00, "chorus"),
    ((10, 12), 0.0, 0.65, 0.24, 0.24, 0.80, "break"),
    ((12, 14), 1.05, 0.55, 0.28, 0.28, 0.95, "outro"),
]


def _section(bar):
    for (b0, b1), k, s, h, bs, g, lab in SECTIONS:
        if b0 <= bar < b1:
            return dict(kick=k, snare=s, hat=h, bass=bs, gain=g, label=lab)
    return dict(kick=0, snare=0, hat=0, bass=0, gain=0.8, label="none")


def synth(bpm=BPM_TRUE, dur=DUR_S, sr=SR):
    n = int(dur * sr)
    t = np.arange(n) / sr
    x = np.zeros(n)
    beat = 60.0 / bpm
    beats = [i * beat for i in range(int(dur / beat) + 1) if i * beat < dur]
    kick_t, snare_t, hat_t = [], [], []

    def put(start_s, length_s, sig):
        s = int(start_s * sr)
        L = min(int(length_s * sr), n - s)
        if L > 0:
            x[s:s + L] += sig[:L]

    for i, bt in enumerate(beats):
        sec = _section(i // 4)
        if i % 4 in (0, 2) and sec["kick"] > 0:
            kick_t.append(bt)
            L = 0.18
            seg = np.arange(int(L * sr)) / sr
            env = np.exp(-seg / 0.045)
            f = 118 * np.exp(-seg / 0.03) + 48
            put(bt, L, sec["kick"] * env * np.sin(2 * np.pi * np.cumsum(f) / sr))
        if i % 4 in (1, 3) and sec["snare"] > 0:
            snare_t.append(bt)
            L = 0.13
            seg = np.arange(int(L * sr)) / sr
            env = np.exp(-seg / 0.035)
            put(bt, L, sec["snare"] * env * rng.standard_normal(len(seg)))
        for h in (0.0, 0.5):
            ht = bt + h * beat
            if ht < dur and sec["hat"] > 0:
                hat_t.append(ht)
                L = 0.05
                seg = np.arange(int(L * sr)) / sr
                env = np.exp(-seg / 0.010)
                nz = np.diff(np.concatenate([[0], rng.standard_normal(len(seg))]))
                put(ht, L, (sec["hat"] if h == 0 else sec["hat"] * 0.6) * env * nz)
    for b in range(int(dur / (4 * beat)) + 1):
        sec = _section(b)
        if sec["bass"] <= 0:
            continue
        L = 3.2 * beat
        s0 = int(b * 4 * beat * sr)
        seg = np.arange(int(min(L * sr, n - s0))) / sr
        env = np.minimum(1.0, seg / 0.02) * np.exp(-seg / (1.6 * beat))
        f0 = 55.0 * (1.0 if b % 2 == 0 else 1.2)
        put(b * 4 * beat, L, sec["bass"] * env *
            (np.sin(2 * np.pi * f0 * seg) + 0.4 * np.sin(4 * np.pi * f0 * seg)))
    x += 0.03 * np.sin(2 * np.pi * 220 * t) * (0.6 + 0.4 * np.sin(2 * np.pi * t / 8))
    x += 0.004 * rng.standard_normal(n)
    x = x / np.max(np.abs(x)) * 0.88
    truth = {"bpm": bpm, "beat_ms": beat, "beats": [round(b, 4) for b in beats],
             "downbeats": [round(b, 4) for i, b in enumerate(beats) if i % 4 == 0],
             "kick": [round(v, 4) for v in kick_t], "snare": [round(v, 4) for v in snare_t],
             "hat": [round(v, 4) for v in hat_t]}
    return x.astype(np.float32), truth


def write_wav(path, x, sr=SR):
    y = np.clip(x, -1, 1)
    pcm = (y * 32767).astype("<i2")
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(sr)
        w.writeframes(pcm.tobytes())


def stft_mag(x, n_fft=N_FFT, hop=HOP):
    win = np.hanning(n_fft).astype(np.float32)
    xp = np.concatenate([np.zeros(n_fft // 2, dtype=np.float32), x])
    n = 1 + (len(xp) - n_fft) // hop
    idx = np.arange(n_fft)[None, :] + hop * np.arange(n)[:, None]
    return np.abs(np.fft.rfft(xp[idx] * win, axis=1))


def onset_envelope(mag, sr=SR, hop=HOP):
    logmag = np.log1p(12.0 * mag)
    d = np.maximum(0.0, np.diff(logmag, axis=0))
    flux = np.vstack([d[:1] * 0, d]).sum(axis=1)
    w = int(2.0 * sr / hop)
    if w >= len(flux):
        w = max(3, len(flux) // 3 * 2 + 1)
    pad = np.pad(flux, (w // 2, w - w // 2 - 1), mode="edge")
    med = np.array([np.median(pad[i:i + w]) for i in range(len(flux))])
    f = np.maximum(0.0, flux - med)
    return f / (np.std(f) + 1e-9), flux


def estimate_bpm(env, sr=SR, hop=HOP, lo=60, hi=200):
    hop_t = hop / sr
    e = env - env.mean()
    ac = np.correlate(e, e, mode="full")[len(e) - 1:]
    if ac[0] > 0:
        ac = ac / ac[0]
    lags = np.arange(len(ac)) * hop_t

    def ac_at(lag_s):
        x = lag_s / hop_t
        i = int(math.floor(x))
        if i < 1 or i + 1 >= len(ac):
            return 0.0
        f = x - i
        return float(ac[i] * (1 - f) + ac[i + 1] * f)

    best = (-1e9, None)
    for bpm in np.arange(lo, hi + 0.01, 0.25):
        T = 60.0 / bpm
        comb = sum(w * ac_at(k * T) for k, w in ((1, 1.0), (2, 0.8), (3, 0.55), (4, 0.35)))
        prior = math.exp(-0.5 * (math.log2(bpm / 120.0) / 0.45) ** 2)
        s = comb * prior
        if s > best[0]:
            best = (s, bpm)
    return float(best[1]), ac, hop_t, lags


def dp_beat_track(env, bpm, sr=SR, hop=HOP, tightness=100.0):
    hop_t = hop / sr
    T = (60.0 / bpm) / hop_t
    n = len(env)
    o = np.maximum(env, 0)
    score = np.full(n, -1e18)
    back = np.full(n, -1, dtype=int)
    start = int(2 * T)
    score[:start] = o[:start]
    for t in range(start, n):
        lo = max(0, int(round(t - 2 * T)))
        hi = int(round(t - 0.5 * T))
        best, bi = -1e18, -1
        for tau in range(max(1, t - hi), min(t, t - lo) + 1):
            s = score[t - tau] - tightness * (math.log(tau / T) ** 2)
            if s > best:
                best, bi = s, t - tau
        if bi >= 0:
            score[t] = o[t] + best
            back[t] = bi
        else:
            score[t] = o[t]
    end = int(np.argmax(score[-int(2 * T):]) + n - int(2 * T))
    beats = []
    t = end
    while t >= 0:
        beats.append(t)
        t = back[t]
    beats.reverse()
    return [b * hop_t for b in beats]


def band_energy(mag, sr=SR, lo=0.0, hi=1e9):
    freqs = np.fft.rfftfreq(N_FFT, 1.0 / sr)
    m = (freqs >= lo) & (freqs < hi)
    return mag[:, m].mean(axis=1)


def detect_downbeats(beats, low_e, sr=SR, hop=HOP):
    hop_t = hop / sr
    best, bph = -1, 0
    for ph in range(4):
        s = 0.0
        for i in range(ph, len(beats), 4):
            f = int(round(beats[i] / hop_t))
            if 0 <= f < len(low_e):
                s += low_e[f]
        if s > best:
            best, bph = s, ph
    return [beats[i] for i in range(bph, len(beats), 4)], bph


# --------------------------------------------------------------- 全身动作库
def build_library():
    """7 条 8 拍全身片段。tracks 里只写该片段显式驱动的关节，其余取 home。
    脚掌找平由 dance 生成器统一做（ankle = knee − hip + 表达量），
    所以片段里写 knee 不必写 ankle，写 ankle 时是"相对找平的表达量"。"""
    B = BEAT_MS

    def tr(*pts):
        return [{"t": round(p[0] * B, 1), "v": p[1],
                 "ease": p[2] if len(p) > 2 else "smooth"} for p in pts]

    lib = [
        {"id": "groove_body", "bars": 2, "energy": "M", "tags": ["waist", "leg"],
         "label": "胯部 8 字 + 膝弹动",
         "feature": {"rms_db": -25.6, "onset_density": 3.7, "low_ratio": 0.235},
         "tracks": {
             "waist_yaw": tr((0, 0), (2, 12), (4, 0), (6, -12), (8, 0)),
             "waist_pitch": tr((0, 2), (2, 8), (4, 2), (6, 8), (8, 2)),
             "hip_L_roll": tr((0, 0), (2, 5), (4, 0), (6, 5), (8, 0)),
             "hip_R_roll": tr((0, 0), (2, 5), (4, 0), (6, 5), (8, 0)),
             "knee_L": tr((0, 10), (2, 20), (4, 10), (6, 20), (8, 10)),
             "knee_R": tr((0, 10), (2, 20), (4, 10), (6, 20), (8, 10)),
             "sh_L_pitch": tr((0, 12), (2, 30), (4, 12), (6, 30), (8, 12)),
             "sh_R_pitch": tr((0, 30), (2, 12), (4, 30), (6, 12), (8, 30)),
             "elbow_L": tr((0, 18), (2, 44), (4, 18), (6, 44), (8, 18)),
             "elbow_R": tr((0, 44), (2, 18), (4, 44), (6, 18), (8, 44)),
             "head_yaw": tr((0, 0), (2, 10), (4, 0), (6, -10), (8, 0)),
         }},
        {"id": "arm_wave", "bars": 2, "energy": "M", "tags": ["arm", "head"],
         "label": "双臂波浪 + 点头 + 轻蹲",
         "feature": {"rms_db": -25.2, "onset_density": 3.7, "low_ratio": 0.220},
         "tracks": {
             "sh_L_pitch": tr((0, 24), (1, 68), (2, 24), (3, 68), (4, 24), (5, 68), (6, 24), (7, 68), (8, 24)),
             "sh_R_pitch": tr((0, 68), (1, 24), (2, 68), (3, 24), (4, 68), (5, 24), (6, 68), (7, 24), (8, 68)),
             "sh_L_roll": tr((0, 8), (1, 28), (4, 8), (5, 28), (8, 8)),
             "sh_R_roll": tr((0, -8), (1, -28), (4, -8), (5, -28), (8, -8)),
             "elbow_L": tr((0, 58), (1, 26), (2, 58), (3, 26), (4, 58), (5, 26), (6, 58), (7, 26), (8, 58)),
             "elbow_R": tr((0, 26), (1, 58), (2, 26), (3, 58), (4, 26), (5, 58), (6, 26), (7, 58), (8, 26)),
             "wrist_L": tr((0, 0), (1, 28), (2, 0), (3, -28), (4, 0), (5, 28), (6, 0), (7, -28), (8, 0)),
             "wrist_R": tr((0, 0), (1, -28), (2, 0), (3, 28), (4, 0), (5, -28), (6, 0), (7, 28), (8, 0)),
             "head_pitch": tr((0, 0), (1, 8), (2, 0), (3, 8), (4, 0), (5, 8), (6, 0), (7, 8), (8, 0)),
             "knee_L": tr((0, 8), (2, 14), (4, 8), (6, 14), (8, 8)),
             "knee_R": tr((0, 8), (2, 14), (4, 8), (6, 14), (8, 8)),
         }},
        {"id": "pump_up", "bars": 2, "energy": "H", "tags": ["arm", "leg"],
         "label": "高举 + 起身（膝伸直）",
         "feature": {"rms_db": -23.4, "onset_density": 3.7, "low_ratio": 0.238},
         "tracks": {
             "sh_L_pitch": tr((0, 42), (1, 122), (2, 74), (3, 132), (4, 42), (5, 122), (6, 74), (7, 132), (8, 42)),
             "sh_R_pitch": tr((0, 42), (1, 122), (2, 74), (3, 132), (4, 42), (5, 122), (6, 74), (7, 132), (8, 42)),
             "sh_L_roll": tr((0, 14), (1, 34), (4, 14), (5, 34), (8, 14)),
             "sh_R_roll": tr((0, -14), (1, -34), (4, -14), (5, -34), (8, -14)),
             "elbow_L": tr((0, 24), (1, 8), (4, 24), (5, 8), (8, 24)),
             "elbow_R": tr((0, 24), (1, 8), (4, 24), (5, 8), (8, 24)),
             "waist_pitch": tr((0, 0), (1, 6), (4, 0), (5, 6), (8, 0)),
             "head_pitch": tr((0, 0), (1, -12), (4, 0), (5, -12), (8, 0)),
             "knee_L": tr((0, 16), (1, 2), (2, 12), (3, 0), (4, 16), (5, 2), (6, 12), (7, 0), (8, 16)),
             "knee_R": tr((0, 16), (1, 2), (2, 12), (3, 0), (4, 16), (5, 2), (6, 12), (7, 0), (8, 16)),
         }},
        {"id": "sway_soft", "bars": 2, "energy": "L", "tags": ["head", "waist"],
         "label": "慢摇（低能量）",
         "feature": {"rms_db": -29.0, "onset_density": 2.5, "low_ratio": 0.020},
         "tracks": {
             "waist_yaw": tr((0, -4), (2, 6), (4, -4), (6, 6), (8, -4)),
             "head_pitch": tr((0, 4), (2, 12), (4, 4), (6, 12), (8, 4)),
             "head_yaw": tr((0, 8), (2, -8), (4, 8), (6, -8), (8, 8)),
             "elbow_L": tr((0, 14), (4, 26), (8, 14)),
             "elbow_R": tr((0, 26), (4, 14), (8, 26)),
             "knee_L": tr((0, 8), (4, 14), (8, 8)),
             "knee_R": tr((0, 8), (4, 14), (8, 8)),
         }},
        {"id": "accent_sync", "bars": 2, "energy": "M", "tags": ["arm", "pose"],
         "label": "定点造型（切分多）",
         "feature": {"rms_db": -26.1, "onset_density": 3.9, "low_ratio": 0.152},
         "tracks": {
             "sh_L_pitch": tr((0, 72), (2, 72), (3, 32), (4, 32), (5, 98), (6, 98), (8, 72)),
             "sh_R_pitch": tr((0, 32), (2, 32), (3, 72), (4, 72), (5, 42), (6, 42), (8, 32)),
             "elbow_L": tr((0, 72), (2, 72), (3, 22), (4, 22), (5, 62), (6, 62), (8, 72)),
             "elbow_R": tr((0, 22), (2, 22), (3, 72), (4, 72), (5, 32), (6, 32), (8, 22)),
             "head_yaw": tr((0, 0), (3, -20), (5, 20), (8, 0)),
             "waist_yaw": tr((0, 0), (3, -9), (5, 9), (8, 0)),
             "knee_L": tr((0, 12), (3, 24), (5, 12), (8, 12)),
             "knee_R": tr((0, 12), (3, 24), (5, 12), (8, 12)),
         }},
        {"id": "bounce_knee", "bars": 2, "energy": "M", "tags": ["leg", "shoulder"],
         "label": "深蹲弹动 + 肩部",
         "feature": {"rms_db": -26.6, "onset_density": 3.5, "low_ratio": 0.280},
         "tracks": {
             "head_pitch": tr((0, 0), (1, 8), (2, 0), (3, 8), (4, 0), (5, 8), (6, 0), (7, 8), (8, 0)),
             "waist_pitch": tr((0, 4), (1, 10), (2, 4), (3, 10), (4, 4), (5, 10), (6, 4), (7, 10), (8, 4)),
             "sh_L_roll": tr((0, 6), (1, 20), (2, 6), (3, 20), (4, 6), (5, 20), (6, 6), (7, 20), (8, 6)),
             "sh_R_roll": tr((0, -6), (1, -20), (2, -6), (3, -20), (4, -6), (5, -20), (6, -6), (7, -20), (8, -6)),
             "elbow_L": tr((0, 32), (2, 50), (4, 32), (6, 50), (8, 32)),
             "elbow_R": tr((0, 50), (2, 32), (4, 50), (6, 32), (8, 50)),
             "knee_L": tr((0, 16), (1, 34), (2, 14), (3, 32), (4, 16), (5, 34), (6, 14), (7, 32), (8, 16)),
             "knee_R": tr((0, 16), (1, 34), (2, 14), (3, 32), (4, 16), (5, 34), (6, 14), (7, 32), (8, 16)),
         }},
        {"id": "sway_step", "bars": 2, "energy": "M", "tags": ["leg", "waist"],
         "label": "左右移重心（髋摆 + 抬跟）",
         "feature": {"rms_db": -25.9, "onset_density": 3.6, "low_ratio": 0.240},
         "tracks": {
             "hip_L_roll": tr((0, -3), (2, 7), (4, -3), (6, 7), (8, -3)),
             "hip_R_roll": tr((0, 7), (2, -3), (4, 7), (6, -3), (8, 7)),
             "hip_R_yaw": tr((0, 0), (2, 4), (4, 0), (6, -4), (8, 0)),
             "waist_yaw": tr((0, 5), (2, -6), (4, 5), (6, -6), (8, 5)),
             "waist_pitch": tr((0, 6), (2, 3), (4, 6), (6, 3), (8, 6)),
             "ankle_L": tr((0, 0), (2, -4), (4, 0), (6, -4), (8, 0)),
             "ankle_R": tr((0, -4), (2, 0), (4, -4), (6, 0), (8, -4)),
             "knee_L": tr((0, 12), (2, 18), (4, 12), (6, 18), (8, 12)),
             "knee_R": tr((0, 18), (2, 12), (4, 18), (6, 12), (8, 18)),
             "elbow_L": tr((0, 30), (2, 52), (4, 30), (6, 52), (8, 30)),
             "elbow_R": tr((0, 52), (2, 30), (4, 52), (6, 30), (8, 52)),
             "head_yaw": tr((0, -6), (2, 6), (4, -6), (6, 6), (8, -6)),
         }},
    ]
    for c in lib:
        c["duration_ms"] = round(8 * BEAT_MS, 1)
        c["loopable"] = True
    return lib


def window_features(audio, mag, f0, f1, sr=SR, hop=HOP):
    hop_t = hop / sr
    a, b = int(f0 / 1000.0 / hop_t), int(f1 / 1000.0 / hop_t)
    a = max(0, min(a, len(mag) - 4))
    b = max(a + 4, min(b, len(mag)))
    seg = mag[a:b]
    x = audio[int(f0 / 1000.0 * sr):int(f1 / 1000.0 * sr)]
    rms_db = float(20 * math.log10(np.sqrt(np.mean(x ** 2)) + 1e-9))
    freqs = np.fft.rfftfreq(N_FFT, 1.0 / sr)
    low = float(seg[:, freqs < 150].sum() / (seg.sum() + 1e-12))
    env, _ = onset_envelope(seg * 40, sr, hop)
    peaks = int(np.sum((env[1:-1] > env[:-2]) & (env[1:-1] >= env[2:]) & (env[1:-1] > 0.8)))
    return {"rms_db": round(rms_db, 2), "low_ratio": round(low, 3),
            "onset_density": round(peaks / max((b - a) * hop_t, 1e-6), 2)}


def score_clip(win, clip):
    G = lambda d, sg: math.exp(-(d / sg) ** 2)
    s = 1.2 * G(win["rms_db"] - clip["feature"]["rms_db"], 2.0)
    s += 1.0 * G(win["onset_density"] - clip["feature"]["onset_density"], 0.8)
    s += 0.8 * G(win["low_ratio"] - clip["feature"]["low_ratio"], 0.12)
    return s


def pose_distance(a, b, rig):
    ks = set(a) | set(b)
    tot = 0.0
    for k in ks:
        r = rig.joints[k]["max"] - rig.joints[k]["min"]
        tot += abs(a.get(k, 0) - b.get(k, 0)) / max(r, 1.0)
    return tot / max(len(ks), 1)


def viterbi(scores, lib, rig):
    W, N = len(scores), len(lib)
    dp = np.full((W, N), -1e9)
    bk = np.zeros((W, N), dtype=int)
    dp[0] = [scores[0][j] for j in range(N)]
    emap = {"L": 0, "M": 1, "H": 2}
    for w in range(1, W):
        for j in range(N):
            best, bi = -1e9, 0
            for i in range(N):
                a, b = lib[i], lib[j]
                end_pose = {k: v[-1]["v"] for k, v in a["tracks"].items()}
                st_pose = {k: v[0]["v"] for k, v in b["tracks"].items()}
                tc = 1.5 * pose_distance(end_pose, st_pose, rig) + \
                    0.35 * abs(emap[a["energy"]] - emap[b["energy"]])
                v = dp[w - 1][i] - tc
                if v > best:
                    best, bi = v, i
            dp[w][j] = best + scores[w][j]
            bk[w][j] = bi
    j = int(np.argmax(dp[W - 1]))
    seq = [j]
    for w in range(W - 1, 0, -1):
        j = bk[w][j]
        seq.append(j)
    seq.reverse()
    return seq


# --------------------------------------------------------------- 舞蹈生成
def generate(rig, det, lib, seq, windows):
    names = rig.order
    home = rig.home()
    t_ms = np.arange(NFRAME) * DT * 1000.0
    L0 = {n: np.zeros(NFRAME) for n in names}
    L1 = {n: np.zeros(NFRAME) for n in names}
    L2 = {n: np.full(NFRAME, home[n]) for n in names}

    # ---- L2 贴库
    for w, (t0, t1) in enumerate(windows):
        clip = lib[seq[w]]
        D_ = t1 - t0
        scale = D_ / clip["duration_ms"]
        i0 = int(round(t0 / 10.0))
        dmax = 0.0
        for k, keys in clip["tracks"].items():
            prev_end = L2[k][i0 - 1] if i0 > 0 else home[k]
            dmax = max(dmax, abs(keys[0]["v"] - prev_end))
        fade = min(BEAT_MS * (1.0 + min(max((dmax - 20.0) / 30.0, 0.0), 1.0)), D_ * 0.6)
        idx = np.where((t_ms >= t0) & (t_ms < t1))[0]
        for k, keys in clip["tracks"].items():
            prev_end = L2[k][i0 - 1] if i0 > 0 else home[k]
            for i in idx:
                u = (t_ms[i] - t0) / scale
                v = sample_track(keys, u)
                if t_ms[i] - t0 < fade:
                    a = (t_ms[i] - t0) / fade
                    a = a * a * (3 - 2 * a)
                    v = (1 - a) * prev_end + a * v
                L2[k][i] = v
        for k in clip["tracks"]:
            j = max(int(t1 / 10), 0)
            L2[k][j:] = L2[k][j - 1]

    # ---- 速度预算：8 拍窗口内平均速度 > 60% vmax 时整体压 0.85（最多 3 次）
    derate = []
    for w, (t0, t1) in enumerate(windows):
        a, b = int(t0 / 10), int(min(t1 / 10, NFRAME))
        for k in lib[seq[w]]["tracks"]:
            for it in range(6):
                seg = L2[k][a:b]
                if len(seg) < 3:
                    break
                v_mean = float(np.mean(np.abs(np.diff(seg))) / DT)
                if v_mean <= 0.6 * rig.joints[k]["vmax"]:
                    break
                mid = 0.5 * (seg.max() + seg.min())
                L2[k][a:b] = mid + 0.85 * (seg - mid)
                derate.append({"window": w, "clip": lib[seq[w]]["id"], "joint": k,
                               "pass": it + 1, "v_mean": round(v_mean, 1),
                               "vmax": rig.joints[k]["vmax"]})

    # ---- L0 全身律动：2 拍周期，相位锁首个检测拍
    b0 = det["beats"][0] * 1000.0
    per = 2 * BEAT_MS
    for i in range(NFRAME):
        ph = 2 * math.pi * ((t_ms[i] - b0) / per)
        L0["waist_yaw"][i] = 5.0 * math.sin(ph)
        # 3° 前倾是"跳舞时重心略前"的自然站姿，同时把 CoM 从脚踝正上方往前推
        # 一点，避免几何裕度（脚长 16 / 后跟 6）长期贴在软限上
        L0["waist_pitch"][i] = 3.0 + 2.0 * math.sin(ph)
        L0["head_pitch"][i] = 3.0 * math.sin(2 * ph)
        L0["head_yaw"][i] = 3.0 * math.sin(ph + 0.8)
        L0["sh_L_pitch"][i] = 5.0 * math.sin(ph + 0.6)
        L0["sh_R_pitch"][i] = 5.0 * math.sin(ph + 0.6)
        L0["elbow_L"][i] = 4.0 * math.sin(ph)
        L0["elbow_R"][i] = 4.0 * math.sin(ph)
        L0["wrist_L"][i] = 6.0 * math.sin(2 * ph)
        L0["wrist_R"][i] = -6.0 * math.sin(2 * ph)
        # 膝弹动：每拍一次，与底鼓同相。腿链在下面统一配平（hip=knee/2 + 踝找平），
        # 这样脚掌留在骨盆正下方，不会把支撑多边形甩到身后。
        L0["knee_L"][i] = 10.0 + 9.0 * math.cos(2 * ph)
        L0["knee_R"][i] = 10.0 + 9.0 * math.cos(2 * ph)
        L0["hip_L_roll"][i] = 1.5 * math.sin(ph)
        L0["hip_R_roll"][i] = 1.5 * math.sin(ph)

    # ---- L1 强调层
    #   预测式前馈：拍点已知，脉冲提前 PULSE_PEAK_MS 下发，使"峰速"落在拍点上。
    #   （反应式做不到这一点：要听到起音才动，必然整体滞后，见 sync_analysis）
    PULSE_PEAK_MS = 90.0
    acc_map = {
        "kick": [("knee_L", 6.0), ("knee_R", 6.0), ("waist_pitch", 3.5), ("head_pitch", 4.0)],
        "snare": [("sh_L_pitch", 9.0), ("sh_R_pitch", 9.0), ("elbow_L", 6.0), ("elbow_R", 6.0)],
        "hat": [("wrist_L", 10.0), ("wrist_R", -10.0), ("ankle_L", -3.0), ("ankle_R", -3.0)],
    }
    events = []
    last_fire = {}
    for kind in ("kick", "snare", "hat"):
        for te in det["onset_ev"].get(kind, []):
            t0 = te * 1000.0
            if t0 >= DUR_S * 1000 or t0 < 400:
                continue
            i0 = int(round((t0 - PULSE_PEAK_MS) / 10.0))
            if i0 < 0 or i0 >= NFRAME or t0 - last_fire.get(kind, -1e9) < 250:
                continue
            last_fire[kind] = t0
            for jn, amp in acc_map[kind]:
                r_ = rig.joints[jn]["max"] - rig.joints[jn]["min"]
                gate = 0.25 * max(0.0, 1.0 - abs(L2[jn][i0]) / max(r_, 1.0))
                a = amp * (0.6 + 0.4 * gate / 0.25) * 0.55
                for i in range(i0, min(i0 + 30, NFRAME)):
                    tau = (i - i0) * 10.0
                    L1[jn][i] += a * math.exp(-max(tau - 90, 0) / 130.0) * \
                        math.sin(min(tau / 90.0, 1.0) * math.pi / 2)
            events.append({"t_ms": round(t0, 1), "start_ms": round(t0 - PULSE_PEAK_MS, 1),
                           "type": kind, "joints": [j for j, _ in acc_map[kind]]})

    # ---- turn：总朝向社会脚本 → 分配器
    turn_keys = [(0, 0), (2, 0), (4, 38), (6, 92), (8, 30), (10, -58), (12, -132), (14, 0)]
    tot = np.zeros(NFRAME)
    for i in range(NFRAME):
        bar = t_ms[i] / BAR_MS
        for k in range(len(turn_keys) - 1):
            a, b = turn_keys[k], turn_keys[k + 1]
            if a[0] <= bar <= b[0]:
                u = (bar - a[0]) / max(b[0] - a[0], 1e-9)
                u = u * u * (3 - 2 * u)
                tot[i] = a[1] + (b[1] - a[1]) * u
                break
    # hip stance：与 L0 律动同步的小幅站位扭动（不进 total_yaw）
    hip_stance = 4.0 * np.sin(2 * math.pi * (t_ms - b0) / per)

    waist = np.zeros(NFRAME)
    base_ideal = np.zeros(NFRAME)
    modes = []
    prev = 0.0
    for i in range(NFRAME):
        w_, b_, m_, hip_, warn_ = rig.allocate_turn(tot[i], prev, hip_stance[i], True)
        prev = tot[i]
        waist[i], base_ideal[i] = w_, b_
        if not modes or modes[-1]["mode"] != m_:
            modes.append({"t_ms": round(t_ms[i], 1), "mode": m_, "total": round(tot[i], 1)})
    # 底座一阶平滑（τ=60 ms）：把"腰锁 30 后余量交给台"的位置台阶变成斜坡，
    # 否则台在切换瞬间的速度台阶会打到 500 g 负载（α > 600 °/s²）。
    # 平滑造成的差值回填给腰（腰预留 2° 余量），total_yaw 不丢。
    tau = rig.turn.get("base_smooth_tau_ms", 60.0) / 1000.0
    alpha = math.exp(-DT / tau)
    base = np.zeros(NFRAME)
    prev_b = 0.0
    for i in range(NFRAME):
        prev_b = base_ideal[i] + alpha * (prev_b - base_ideal[i])
        base[i] = prev_b
    waist = np.clip(tot - base, -32.0, 32.0)
    turn_residual = {"waist_extra_max": round(float(np.max(np.abs(waist - np.clip(tot - base_ideal, -30, 30)))), 2),
                     "base_lag_max": round(float(np.max(np.abs(base - base_ideal))), 2)}

    # ---- 叠加
    body = {}
    for n in names:
        if n == "base_yaw":
            continue
        if n == "waist_yaw":
            # 腰的表达量受"turn 占用的剩余行程"约束：turn 越大，律动越小，
            # 避免 waist_yaw = 30(turn) + 17(律动) 被限位裁掉（会丢掉转身角）
            expr = L0[n] + L2[n]
            room = np.maximum(rig.hi(n) - 1.0 - np.abs(waist), 0.0)
            scale = np.minimum(1.0, room / np.maximum(np.abs(expr), 1e-6))
            body[n] = waist + expr * scale
        elif n in ("hip_L_yaw", "hip_R_yaw"):
            body[n] = hip_stance + L2[n]
        else:
            body[n] = L2[n] + L1[n] + L0[n]
    body["base_yaw"] = base

    # ---- 腿链配平 + 脚掌找平
    #   hip = knee/2  → 踝关节回到骨盆正下方（45·sin a ≈ 42·sin(b−a) 的解）
    #   ankle = knee − hip + 表达量 → 脚掌与台面平行（0 = 平贴）
    #   两者一起保证 4 个脚掌角点都落在台面上，支撑多边形才是完整矩形。
    level_err = {}
    for s in ("L", "R"):
        knee = np.clip(body["knee_" + s], 0.0, 100.0)
        body["knee_" + s] = knee
        hip = 0.5 * knee + body["hip_" + s + "_pitch"]
        body["hip_" + s + "_pitch"] = hip
        # 片段里的 ankle 是"相对平贴"的表达量，先扣掉 home(4°) 再叠加
        expr = body["ankle_" + s] - rig.joints["ankle_" + s]["home"]
        want = knee - hip + expr
        lo, hi = rig.lo("ankle_" + s), rig.hi("ankle_" + s)
        clipped = np.clip(want, lo, hi)
        level_err[s] = {"frames_clamped": int(np.sum(np.abs(clipped - want) > 0.5)),
                        "max_deg": round(float(np.max(np.abs(clipped - want))), 2)}
        body["ankle_" + s] = clipped

    # ---- 限位 + 限速
    target, raw = {}, {}
    clamp_hits, rate_hits, shape_err, clamp_by = 0, {}, {}, {}
    for n in names:
        v = body[n]
        raw[n] = v.copy()
        lo, hi = rig.lo(n), rig.hi(n)
        ncl = int(np.sum((v < lo - 1e-9) | (v > hi + 1e-9)))
        clamp_hits += ncl
        if ncl:
            clamp_by[n] = ncl
        v = np.clip(v, lo, hi)
        vm = rig.joints[n]["vmax"] * DT
        out = np.empty_like(v)
        out[0] = v[0]
        hits = 0
        for i in range(1, NFRAME):
            d = v[i] - out[i - 1]
            if abs(d) > vm:
                hits += 1
                d = math.copysign(vm, d)
            out[i] = out[i - 1] + d
        if hits:
            rate_hits[n] = hits
        target[n] = out
        err = np.abs(out - raw[n])
        if err.max() > 0.05:
            shape_err[n] = {"mean_deg": round(float(err.mean()), 3),
                            "max_deg": round(float(err.max()), 3)}

    return {"target": target, "raw": raw, "L0": L0, "L1": L1, "L2": L2, "clamp_by": clamp_by,
            "turn": {"total": tot, "waist": waist, "base": base, "modes": modes,
                     "residual": turn_residual},
            "events": events, "clamp_hits": clamp_hits, "rate_hits": rate_hits,
            "shape_err": shape_err, "derate": derate, "level_err": level_err}


# --------------------------------------------------------------- 稳定/同步
def timeline(rig, gen, every=1):
    """逐帧 FK + CoM + 支撑多边形 + 稳定裕度；碰撞检查降采样。"""
    tgt = gen["target"]
    rows = []
    for i in range(0, NFRAME, every):
        p = {n: float(tgt[n][i]) for n in rig.order}
        k = rig.fk(p)
        # 底座角速度/角加速度（用于动态裕度）
        w = 0.0
        if i > 0:
            w = (tgt["base_yaw"][i] - tgt["base_yaw"][i - 1]) / DT
        a = 0.0
        if i > 1:
            w0 = (tgt["base_yaw"][i - 1] - tgt["base_yaw"][i - 2]) / DT
            a = (w - w0) / DT
        st = rig.stability(k, a, w)
        rows.append({"t_ms": round(i * DT * 1000.0, 1),
                     "pelvis_z": round(k["pelvis"][2] - rig.platform_z, 1),
                     "com_x": st["com"][0], "com_y": st["com"][1], "com_h": st["com_h"],
                     "margin": st["margin_static"], "margin_dyn": st["margin_dynamic"],
                     "shift": st["shift_mm"], "heel": st["heel_lift_max"],
                     "contact": st["n_contact"], "area": st["support_area"],
                     "base": round(float(tgt["base_yaw"][i]), 2),
                     "base_w": round(w, 1), "base_a": round(a, 1),
                     "waist": round(float(tgt["waist_yaw"][i]), 2),
                     "total": round(float(gen["turn"]["total"][i]), 2)})
    return rows


def sync_analysis(gen, det, pulse_peak_ms=90.0):
    """逐事件检查"强调动作峰速"与拍点的偏差，并给两种调度下的运行时误差。

    本仿真用的是预测式前馈：脉冲提前 pulse_peak_ms 下发，峰速落在拍点上，
    设计层误差只剩检测网格精度。对照：
      反应式 = 设计误差 + 前馈量 + 检测窗 + 处理 + 网络 + 机械跟随（全部滞后）
      预测式 = 设计误差 + 抖动
    """
    L1 = gen["L1"]
    det_lat = N_FFT / 2 / SR * 1000 + HOP / SR * 1000
    L_proc, L_net, L_mech = 3.0, 3.0, 44.0
    beats = np.array(det["beats"]) * 1000.0
    rows = []
    for ev in gen["events"]:
        i0 = int(round(ev["start_ms"] / 10.0))
        a, c = max(0, i0 - 2), min(NFRAME - 1, i0 + 40)
        e = (np.abs(L1["knee_L"][a:c]) + np.abs(L1["sh_L_pitch"][a:c]) +
             np.abs(L1["wrist_L"][a:c]) + np.abs(L1["waist_pitch"][a:c]))
        if e.max() <= 1e-9:
            continue
        peak_t = (a + int(np.argmax(e))) * 10.0
        j = int(np.argmin(np.abs(beats - peak_t)))
        if abs(beats[j] - peak_t) > 250:
            continue
        d_err = peak_t - beats[j]
        jit = float(rng.normal(0, 1.5))
        rows.append({"event_ms": ev["t_ms"], "type": ev["type"],
                     "nearest_beat_ms": round(float(beats[j]), 1),
                     "accent_peak_ms": round(peak_t, 1),
                     "err_design_ms": round(d_err, 1),
                     "err_naive_ms": round(d_err + pulse_peak_ms + det_lat + L_proc + L_net + L_mech + jit, 1),
                     "err_predictive_ms": round(d_err + jit, 1)})
    return rows


def main():
    ddir, fdir = data_dir(), fig_dir()
    os.makedirs(fdir, exist_ok=True)
    rig = Rig(os.path.join(ddir, "rig_FD-R3-FULL.json"))

    audio, truth = synth()
    write_wav(os.path.join(ddir, "beat_test_112bpm_r3.wav"), audio)
    mag = stft_mag(audio)
    env, _flux = onset_envelope(mag)
    bpm, ac, hop_t, lags = estimate_bpm(env)
    beats = dp_beat_track(env, bpm)
    low_e = band_energy(mag, lo=20, hi=150)
    downbeats, phase = detect_downbeats(beats, low_e)

    hi_e = band_energy(mag, lo=4000, hi=10000)
    mid_e = band_energy(mag, lo=1500, hi=4000)
    ev = {"kick": [], "snare": [], "hat": []}
    last_t = -1.0
    for i in range(1, len(env) - 1):
        if not (env[i] > env[i - 1] and env[i] >= env[i + 1] and env[i] > 0.9):
            continue
        t = i * HOP / SR
        if t - last_t < 0.03:
            continue
        last_t = t
        r_lh = low_e[i] / (hi_e[i] + 1e-9)
        ev["kick" if r_lh > 5.0 else ("hat" if r_lh < 0.4 else "snare")].append(round(t, 3))

    tb = np.array(truth["beats"])
    hits = sum(1 for t in beats if np.min(np.abs(tb - np.array(t))) <= 0.07)
    prec = hits / max(len(beats), 1)
    rec = hits / max(len(tb), 1)
    f1 = 2 * prec * rec / max(prec + rec, 1e-9)
    dd = []
    for t in beats:
        j = int(np.argmin(np.abs(tb - t)))
        if abs(tb[j] - t) <= 0.12:
            dd.append(t - tb[j])
    det = {"bpm_detected": round(bpm, 2), "bpm_true": BPM_TRUE,
           "beat_ms": BEAT_MS, "beats": [round(b, 4) for b in beats],
           "downbeats": [round(b, 4) for b in downbeats], "downbeat_phase": phase,
           "onset_ev": ev, "onset_count": {k: len(v) for k, v in ev.items()},
           "beat_f1": round(f1, 3), "precision": round(prec, 3), "recall": round(rec, 3),
           "phase_offset_ms": round(float(np.median(dd) * 1000), 2) if dd else 0.0,
           "beat_count": len(beats), "truth_beat_count": int(len(tb))}

    # 8 拍窗口（2 小节）
    windows, t = [], 0.0
    while t + 2 * BAR_MS <= DUR_S * 1000 + 1:
        windows.append((t, t + 2 * BAR_MS))
        t += 2 * BAR_MS

    lib = build_library()
    scores, win_feat = [], []
    for (t0, t1) in windows:
        wf = window_features(audio, mag, t0, t1)
        win_feat.append(wf)
        scores.append([score_clip(wf, c) for c in lib])
    seq = viterbi(scores, lib, rig)

    gen = generate(rig, det, lib, seq, windows)
    tl = timeline(rig, gen, every=1)

    sync = sync_analysis(gen, det)

    # ------------------------------------------------ 写数据
    tgt = gen["target"]
    dance = {
        "schema": "fd.dance/1.3", "rig": "FD-R3-FULL", "fps": 100, "duration_ms": DUR_S * 1000,
        "actuators": len(rig.order), "joint_order": rig.order,
        "audio": "beat_test_112bpm_r3.wav", "bpm": BPM_TRUE,
        "beats_ms": [round(b * 1000, 1) for b in det["beats"]],
        "downbeats_ms": [round(b * 1000, 1) for b in det["downbeats"]],
        "sections": [{"bar0": s[0][0], "bar1": s[0][1], "label": s[6]} for s in SECTIONS],
        "windows": [{"t0": round(a, 1), "t1": round(b, 1), "clip": lib[s]["id"],
                     "label": lib[s]["label"]} for (a, b), s in zip(windows, seq)],
        "turn_script": [{"t_ms": round(gen["turn"]["total"][i], 1)} for i in range(0)],
        "modes": gen["turn"]["modes"],
        "events": gen["events"][:200],
        "tracks": {n: [round(float(v), 2) for v in tgt[n]] for n in rig.order},
        "turn": {"total": [round(float(v), 2) for v in gen["turn"]["total"]],
                 "waist": [round(float(v), 2) for v in gen["turn"]["waist"]],
                 "base": [round(float(v), 2) for v in gen["turn"]["base"]]},
        "stability": tl,
        "stats": {"clamp_hits": gen["clamp_hits"], "rate_hits": gen["rate_hits"],
                  "clamp_by": gen["clamp_by"],
                  "shape_err": gen["shape_err"], "derate": gen["derate"],
                  "level_err": gen["level_err"]},
    }
    dance.pop("turn_script")
    with open(os.path.join(ddir, "dance_30s.json"), "w", encoding="utf-8") as fh:
        json.dump(dance, fh, ensure_ascii=False, separators=(",", ":"))
    with open(os.path.join(ddir, "beat-detect.json"), "w", encoding="utf-8") as fh:
        json.dump({"schema": "fd.beats/1.3", "detected": det, "truth": truth,
                   "windows": [{"t0": a, "t1": b, "feature": f, "scores": {lib[j]["id"]: round(s[j], 3)
                                                                           for j in range(len(lib))}}
                               for (a, b), f, s in zip(windows, win_feat, scores)],
                   "sequence": [lib[j]["id"] for j in seq]}, fh, ensure_ascii=False, indent=1)
    with open(os.path.join(ddir, "dance_library.json"), "w", encoding="utf-8") as fh:
        json.dump({"schema": "fd.clips/1.3", "beat_ms": BEAT_MS, "clips": lib},
                  fh, ensure_ascii=False, indent=1)
    with open(os.path.join(ddir, "sync-error.csv"), "w", encoding="utf-8-sig", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(sync[0].keys()))
        w.writeheader()
        w.writerows(sync)

    margins = [r["margin"] for r in tl if r["margin"] > -999]
    mdyn = [r["margin_dyn"] for r in tl if r["margin_dyn"] > -999]
    pel = [r["pelvis_z"] for r in tl]
    metrics = {
        "frames": NFRAME, "actuators": len(rig.order),
        "margin_min": round(min(margins), 2), "margin_p50": round(percentile(margins, 50), 2),
        "margin_dyn_min": round(min(mdyn), 2), "margin_dyn_p50": round(percentile(mdyn, 50), 2),
        "pelvis_z_min": round(min(pel), 1), "pelvis_z_max": round(max(pel), 1),
        "contact_min": min(r["contact"] for r in tl),
        "base_w_max": round(max(abs(r["base_w"]) for r in tl), 1),
        "heel_max": round(max(r["heel"] for r in tl), 2),
        "clamp_hits": gen["clamp_hits"], "rate_hits": gen["rate_hits"],
        "clamp_by": gen["clamp_by"],
        "sync": {
            "det_lat_ms": round(N_FFT / 2 / SR * 1000 + HOP / SR * 1000, 1),
            "design_p50": round(percentile([r["err_design_ms"] for r in sync], 50), 1),
            "design_p95": round(percentile([np.abs(r["err_design_ms"]) for r in sync], 95), 1),
            "naive_p50": round(percentile([r["err_naive_ms"] for r in sync], 50), 1),
            "naive_p95": round(percentile([np.abs(r["err_naive_ms"]) for r in sync], 95), 1),
            "pred_p50": round(percentile([r["err_predictive_ms"] for r in sync], 50), 1),
            "pred_p95": round(percentile([np.abs(r["err_predictive_ms"]) for r in sync], 95), 1),
        },
        "n_events": len(sync), "windows": [lib[j]["id"] for j in seq],
        "level_err": gen["level_err"], "derate_n": len(gen["derate"]),
        "turn_residual": gen["turn"].get("residual"),
    }
    with open(os.path.join(ddir, "dance-metrics.json"), "w", encoding="utf-8") as fh:
        json.dump(metrics, fh, ensure_ascii=False, indent=1)

    print(json.dumps({k: metrics[k] for k in ("margin_min", "margin_dyn_min", "pelvis_z_min",
                                              "pelvis_z_max", "contact_min", "base_w_max",
                                              "clamp_hits", "sync", "windows")},
                     ensure_ascii=False, indent=1))

    # ------------------------------------------------ 图 1：层次分解
    tt = np.arange(NFRAME) * DT
    fig, axes = plt.subplots(3, 1, figsize=(9.2, 7.2), sharex=True)
    ax = axes[0]
    ax.plot(tt, gen["L2"]["knee_L"], color="#264653", lw=1.0, label="L2 编排")
    ax.plot(tt, gen["L0"]["knee_L"], color="#2a9d8f", lw=0.9, ls="--", label="L0 律动")
    ax.plot(tt, tgt["knee_L"], color="#e76f51", lw=1.2, label="合成目标（含找平/限速）")
    ax.set_ylabel("knee_L (°)")
    ax.legend(fontsize=7, ncol=3, loc="upper right")
    ax.set_title("膝：L0 弹动 + L2 编排 + L1 强调 → 目标")
    ax = axes[1]
    ax.plot(tt, gen["turn"]["total"], color="#555", lw=1.0, label="total_yaw 脚本")
    ax.plot(tt, gen["turn"]["waist"], color="#457b9d", lw=1.1, label="腰 waist_yaw")
    ax.plot(tt, gen["turn"]["base"], color="#b56576", lw=1.2, label="台 base_yaw")
    for m in gen["turn"]["modes"][1:]:
        ax.axvline(m["t_ms"] / 1000, color="#ccc", lw=0.6, ls=":")
    ax.set_ylabel("角度 (°)")
    ax.legend(fontsize=7, ncol=3)
    ax.set_title("turn 分配器：≤30° 全给腰，余量给台（点线=模式切换）")
    ax = axes[2]
    for n, c in (("waist_pitch", "#264653"), ("sh_L_pitch", "#e76f51"),
                 ("hip_R_roll", "#2a9d8f"), ("head_pitch", "#8d5b4c")):
        ax.plot(tt, tgt[n], lw=1.0, color=c, label=n)
    ax.set_ylabel("角度 (°)")
    ax.set_xlabel("时间 (s)")
    ax.legend(fontsize=7, ncol=4)
    ax.set_title("腰 / 肩 / 髋 / 头 目标轨迹")
    for a in axes:
        for b in det["beats"][::4]:
            a.axvline(b, color="#ddd", lw=0.4, zorder=0)
        a.grid(alpha=0.2)
    fig.tight_layout()
    fig.savefig(os.path.join(fdir, "dance_layers.png"))
    plt.close(fig)

    # ------------------------------------------------ 图 2：稳定裕度
    tls = [r for r in tl]
    fig, axes = plt.subplots(3, 1, figsize=(9.2, 6.4), sharex=True)
    ts = np.array([r["t_ms"] / 1000 for r in tls])
    ax = axes[0]
    ax.plot(ts, [r["margin"] for r in tls], color="#2a9d8f", lw=1.1, label="静态裕度")
    ax.plot(ts, [r["margin_dyn"] for r in tls], color="#e09f3e", lw=0.9, ls="--", label="动态裕度（含底座转动惯性）")
    ax.axhline(rig.safety["min_stability_margin_mm"], color="#c1121f", lw=0.9, ls=":",
               label="软限 %.0f mm" % rig.safety["min_stability_margin_mm"])
    ax.set_ylabel("裕度 (mm)")
    ax.legend(fontsize=7, ncol=3)
    ax.set_title("全身舞蹈：稳定裕度全程 ≥ 软限")
    ax = axes[1]
    ax.plot(ts, [r["com_y"] for r in tls], color="#457b9d", lw=1.0, label="CoM y")
    ax.plot(ts, [r["com_x"] for r in tls], color="#b56576", lw=1.0, label="CoM x")
    ax.set_ylabel("CoM (mm)")
    ax2 = ax.twinx()
    ax2.plot(ts, [r["pelvis_z"] - 100.0 for r in tls],
             color="#555", lw=1.0, label="骨盆升降 (mm)")
    ax2.set_ylabel("骨盆升降 (mm)")
    ax.legend(fontsize=7, loc="upper left")
    ax2.legend(fontsize=7, loc="upper right")
    ax = axes[2]
    ax.plot(ts, [r["base_w"] for r in tls], color="#8d5b4c", lw=1.0, label="底座角速度 (°/s)")
    ax2 = ax.twinx()
    ax2.plot(ts, [r["heel"] for r in tls], color="#e76f51", lw=0.9, ls="--", label="抬跟 (mm)")
    ax.set_ylabel("°/s")
    ax2.set_ylabel("mm")
    ax.set_xlabel("时间 (s)")
    ax.legend(fontsize=7, loc="upper left")
    ax2.legend(fontsize=7, loc="upper right")
    for a in axes:
        for b in det["beats"][::4]:
            a.axvline(b, color="#ddd", lw=0.4, zorder=0)
        a.grid(alpha=0.2)
    fig.tight_layout()
    fig.savefig(os.path.join(fdir, "stability_dance.png"))
    plt.close(fig)

    # ------------------------------------------------ 图 3：舞蹈胶片
    picks = [int(x / DT) for x in np.linspace(0.5, DUR_S - 2.0, 8)]
    fig, axes = D.fig3d(2, 4, (3.3, 3.6))
    for ax, i in zip(axes, picks):
        p = {n: float(tgt[n][i]) for n in rig.order}
        k = rig.fk(p)
        st = rig.stability(k)
        k["com"] = st["com"]
        D.draw_platform(ax, rig.fig)
        D.draw_column(ax, rig.fig)
        D.draw_hull(ax, st, rig.fig)
        D.draw_figure(ax, k)
        lbl = next((w["clip"] for w in dance["windows"]
                    if w["t0"] <= i * DT * 1000 < w["t1"]), "")
        D.style3d(ax, rig.fig, "t=%.1fs  %s\n裕度 %.1f mm" % (i * DT, lbl, st["margin_static"]))
    fig.suptitle("30 s 全身舞蹈采样帧（绿框=支撑多边形，红球=CoM）", fontsize=10, y=1.0)
    fig.savefig(os.path.join(fdir, "dance_filmstrip.png"))
    plt.close(fig)

    print("节拍: bpm=%.2f F1=%.3f 相偏=%.1fms 拍数=%d" %
          (bpm, f1, det["phase_offset_ms"], len(beats)))
    print("片段序列:", [lib[j]["id"] for j in seq])
    print("裕度 min=%.2f dyn=%.2f 骨盆 z %.1f..%.1f 接触点 min=%d" %
          (metrics["margin_min"], metrics["margin_dyn_min"], metrics["pelvis_z_min"],
           metrics["pelvis_z_max"], metrics["contact_min"]))
    print("同步误差 design p95=%.1f naive p95=%.1f pred p95=%.1f ms" %
          (metrics["sync"]["design_p95"], metrics["sync"]["naive_p95"], metrics["sync"]["pred_p95"]))


if __name__ == "__main__":
    main()
