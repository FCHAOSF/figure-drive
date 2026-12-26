#!/usr/bin/env python3
"""任务 2：30 秒音乐舞蹈仿真（节拍检测 → 动作库匹配 → 预测调度 → 同步误差）。

链路与 r1 §3 一致：
  合成打击乐（112 BPM，14 小节 = 30.000 s）
  → STFT + 谱通量 + 自适应峰选
  → 自相关估 BPM → Ellis DP 节拍跟踪 → 低频重音定强拍
  → 8 拍窗口特征 → 动作库打分 + 转场代价
  → 四层叠加（L0 律动 / L1 强调 / L2 编排 / L3 过渡）+ turn 分配器
  → 100 Hz 目标帧 + 强调事件
  → 两种调度（反应式 vs 预测式）下"动作峰值到拍点"的误差分布

输出
  data/beat_test_112bpm.wav   测试音频（可复现，无版权）
  data/beat-detect.json       检测结果与真值对照
  data/dance_library.json     动作库（6 条 × 8 拍，含元数据与特征）
  data/clip-match.csv         每窗口的库匹配打分
  data/dance_30s.json         30 s × 100 Hz × 13 关节目标轨迹 + 拍点 + 事件
  data/sync-error.csv         每个强调事件的误差（反应式 / 预测式）
  figs/beat-detect.png        波形 + 谱通量 + 真值/检测拍点
  figs/sync-hist.png          同步误差分布
  figs/layer-contribution.png 四层叠加的关节角分解
"""
import csv
import json
import math
import os
import sys
import wave

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fd_core import Rig, clamp, data_dir, fig_dir, percentile, use_cjk

use_cjk()
rng = np.random.default_rng(20261226)

SR = 22050
BPM_TRUE = 112.0
DUR_S = 30.0
N_FFT = 1024
HOP = 256
FPS = 100
DT = 0.01
T_DUR = DUR_S
NFRAME = int(round(DUR_S / DT))
BEAT_MS = 60000.0 / BPM_TRUE          # 535.714
BAR_MS = 4 * BEAT_MS                  # 2142.857
NBAR = 14


# ------------------------------------------------------------------ 音频合成
#: 编曲结构（小节 → 乐器开关与增益），让 8 拍窗口的特征有区分度
SECTIONS = [
    # (bars, kick, snare, hat8, bass, gain, label)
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
    nb = int(dur / beat) + 1
    beats = [i * beat for i in range(nb) if i * beat < dur]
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
    # 低音线：每小节根音，给"强拍"一个低频线索
    for b in range(int(dur / (4 * beat)) + 1):
        sec = _section(b)
        if sec["bass"] <= 0:
            continue
        L = 3.2 * beat
        seg = np.arange(int(min(L * sr, n - int(b * 4 * beat * sr)))) / sr
        env = np.minimum(1.0, seg / 0.02) * np.exp(-seg / (1.6 * beat))
        f0 = 55.0 * (1.0 if b % 2 == 0 else 1.2)
        put(b * 4 * beat, L, sec["bass"] * env *
            (np.sin(2 * np.pi * f0 * seg) + 0.4 * np.sin(4 * np.pi * f0 * seg)))
    # 垫底和声（避免静音段把谱通量归一化放大）
    x += 0.03 * np.sin(2 * np.pi * 220 * t) * (0.6 + 0.4 * np.sin(2 * np.pi * t / 8))
    x += 0.004 * rng.standard_normal(n)
    x = x / np.max(np.abs(x)) * 0.88
    truth = {"bpm": bpm, "beat_ms": beat, "beats": [round(b, 4) for b in beats],
             "downbeats": [round(b, 4) for i, b in enumerate(beats) if i % 4 == 0],
             "kick": [round(v, 4) for v in kick_t], "snare": [round(v, 4) for v in snare_t],
             "hat": [round(v, 4) for v in hat_t],
             "sections": [{"bar0": s[0][0], "bar1": s[0][1], "label": s[6]} for s in SECTIONS]}
    return x.astype(np.float32), truth


def write_wav(path, x, sr=SR):
    y = np.clip(x, -1, 1)
    pcm = (y * 32767).astype("<i2")
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(sr)
        w.writeframes(pcm.tobytes())


# --------------------------------------------------------------- 节拍检测
def stft_mag(x, n_fft=N_FFT, hop=HOP):
    """短时傅里叶幅值。起始补 n_fft/2，使帧 i 的时间戳 = i*hop（窗中心对齐），
    否则窗首对齐会引入 ~40 ms 的系统性相位偏差（实测 -43 ms）。"""
    win = np.hanning(n_fft).astype(np.float32)
    xp = np.concatenate([np.zeros(n_fft // 2, dtype=np.float32), x])
    n = 1 + (len(xp) - n_fft) // hop
    idx = np.arange(n_fft)[None, :] + hop * np.arange(n)[:, None]
    frames = xp[idx] * win
    return np.abs(np.fft.rfft(frames, axis=1))


def onset_envelope(mag, sr=SR, hop=HOP):
    logmag = np.log1p(12.0 * mag)
    d = np.diff(logmag, axis=0)
    d = np.maximum(0.0, d)
    # diff[i] 是 frame[i+1]-frame[i]，左移一帧使下标与帧时间戳对齐
    flux = np.vstack([d[:1] * 0, d]).sum(axis=1)
    # 2 s 滑动中值抑制稳态
    w = int(2.0 * sr / hop)
    if w >= len(flux):
        w = max(3, len(flux) // 3 * 2 + 1)
    pad = np.pad(flux, (w // 2, w - w // 2 - 1), mode="edge")
    med = np.array([np.median(pad[i:i + w]) for i in range(len(flux))])
    f = np.maximum(0.0, flux - med)
    sigma = np.std(f) + 1e-9
    return f / sigma, flux


def estimate_bpm(env, sr=SR, hop=HOP, lo=60, hi=200):
    """自相关 + 谐波梳 + 节拍先验。

    单纯取自相关最大值会被半/倍频与"两拍一循环"的鼓型骗到（实测差 3 BPM）。
    做法：对每个候选 BPM 累加 lag、2lag、3lag、4lag 的自相关（谐波梳），
    再乘一个以 120 BPM 为中心的八度先验。先验是真实系统的常见做法，
    但也是本仿真的一个假设：慢歌/圆舞曲会被拉向 120。
    """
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
        comb = 0.0
        for k, w in ((1, 1.0), (2, 0.8), (3, 0.55), (4, 0.35)):
            comb += w * ac_at(k * T)
        prior = math.exp(-0.5 * (math.log2(bpm / 120.0) / 0.45) ** 2)
        s = comb * prior
        if s > best[0]:
            best = (s, bpm)
    return float(best[1]), best[0], ac, hop_t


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


def band_energy(mag, sr=SR, lo=None, hi=None):
    freqs = np.fft.rfftfreq(N_FFT, 1.0 / sr)
    if lo is None:
        lo = freqs[0]
    if hi is None:
        hi = freqs[-1]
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


# --------------------------------------------------------------- 动作库
def build_library():
    """6 条 8 拍片段；tracks 为绝对 canonical 角（未写的关节取 home）。"""
    B = BEAT_MS
    def tr(*pts):
        return [{"t": round(p[0] * B, 1), "v": p[1], "ease": p[2] if len(p) > 2 else "smooth"} for p in pts]

    lib = [
        {"id": "groove_hip", "bars": 2, "bpm_nominal": 112, "energy": "M",
         "tags": ["hip", "arm"], "labels": "胯部律动 + 小幅摆臂",
         "feature": {"rms_db": -25.6, "onset_density": 3.7, "low_ratio": 0.235, "centroid_hz": 4300},
         "tracks": {
             "spine_yaw": tr((0, 0), (1, 10), (2, 0), (3, -10), (4, 0), (5, 10), (6, 0), (7, -10), (8, 0)),
             "sh_L_pitch": tr((0, 10), (2, 26), (4, 10), (6, 26), (8, 10)),
             "sh_R_pitch": tr((0, 26), (2, 10), (4, 26), (6, 10), (8, 26)),
             "elbow_L": tr((0, 14), (2, 40), (4, 14), (6, 40), (8, 14)),
             "elbow_R": tr((0, 40), (2, 14), (4, 40), (6, 14), (8, 40)),
             "head_yaw": tr((0, 0), (2, 8), (4, 0), (6, -8), (8, 0)),
         }},
        {"id": "groove_arm", "bars": 2, "bpm_nominal": 112, "energy": "M",
         "tags": ["arm", "shoulder"], "labels": "双臂上下摆",
         "feature": {"rms_db": -25.2, "onset_density": 3.7, "low_ratio": 0.220, "centroid_hz": 4250},
         "tracks": {
             "sh_L_pitch": tr((0, 20), (1, 62), (2, 20), (3, 62), (4, 20), (5, 62), (6, 20), (7, 62), (8, 20)),
             "sh_R_pitch": tr((0, 62), (1, 20), (2, 62), (3, 20), (4, 62), (5, 20), (6, 62), (7, 20), (8, 62)),
             "elbow_L": tr((0, 55), (1, 28), (2, 55), (3, 28), (4, 55), (5, 28), (6, 55), (7, 28), (8, 55)),
             "elbow_R": tr((0, 28), (1, 55), (2, 28), (3, 55), (4, 28), (5, 55), (6, 28), (7, 55), (8, 28)),
             "wrist_L": tr((0, 0), (1, 26), (2, 0), (3, -26), (4, 0), (5, 26), (6, 0), (7, -26), (8, 0)),
             "wrist_R": tr((0, 0), (1, -26), (2, 0), (3, 26), (4, 0), (5, -26), (6, 0), (7, 26), (8, 0)),
         }},
        {"id": "pump_up", "bars": 2, "bpm_nominal": 112, "energy": "H",
         "tags": ["arm", "jump"], "labels": "高举 + 抬头（高能量段）",
         "feature": {"rms_db": -23.4, "onset_density": 3.7, "low_ratio": 0.238, "centroid_hz": 4310},
         "tracks": {
             "sh_L_pitch": tr((0, 40), (1, 118), (2, 70), (3, 128), (4, 40), (5, 118), (6, 70), (7, 128), (8, 40)),
             "sh_R_pitch": tr((0, 40), (1, 118), (2, 70), (3, 128), (4, 40), (5, 118), (6, 70), (7, 128), (8, 40)),
             "sh_L_roll": tr((0, 14), (1, 34), (4, 14), (5, 34), (8, 14)),
             "sh_R_roll": tr((0, -14), (1, -34), (4, -14), (5, -34), (8, -14)),
             "elbow_L": tr((0, 22), (1, 8), (4, 22), (5, 8), (8, 22)),
             "elbow_R": tr((0, 22), (1, 8), (4, 22), (5, 8), (8, 22)),
             "spine_pitch": tr((0, 0), (1, 8), (4, 0), (5, 8), (8, 0)),
             "head_pitch": tr((0, 0), (1, -12), (4, 0), (5, -12), (8, 0)),
         }},
        {"id": "sway_soft", "bars": 2, "bpm_nominal": 112, "energy": "L",
         "tags": ["head", "hip"], "labels": "慢摇（低能量/前奏）",
         "feature": {"rms_db": -29.0, "onset_density": 2.5, "low_ratio": 0.020, "centroid_hz": 6400},
         "tracks": {
             "spine_yaw": tr((0, -5), (2, 5), (4, -5), (6, 5), (8, -5)),
             "head_pitch": tr((0, 4), (2, 10), (4, 4), (6, 10), (8, 4)),
             "head_yaw": tr((0, 6), (2, -6), (4, 6), (6, -6), (8, 6)),
             "elbow_L": tr((0, 12), (4, 22), (8, 12)),
             "elbow_R": tr((0, 22), (4, 12), (8, 22)),
         }},
        {"id": "accent_sync", "bars": 2, "bpm_nominal": 112, "energy": "M",
         "tags": ["arm", "pose"], "labels": "停顿 + 定点造型（切分多）",
         "feature": {"rms_db": -26.1, "onset_density": 3.9, "low_ratio": 0.152, "centroid_hz": 4890},
         "tracks": {
             "sh_L_pitch": tr((0, 70), (2, 70), (3, 30), (4, 30), (5, 95), (6, 95), (8, 70)),
             "sh_R_pitch": tr((0, 30), (2, 30), (3, 70), (4, 70), (5, 40), (6, 40), (8, 30)),
             "elbow_L": tr((0, 70), (2, 70), (3, 20), (4, 20), (5, 60), (6, 60), (8, 70)),
             "elbow_R": tr((0, 20), (2, 20), (3, 70), (4, 70), (5, 30), (6, 30), (8, 20)),
             "head_yaw": tr((0, 0), (3, -18), (5, 18), (8, 0)),
             "spine_yaw": tr((0, 0), (3, -8), (5, 8), (8, 0)),
         }},
        {"id": "groove_bounce", "bars": 2, "bpm_nominal": 112, "energy": "M",
         "tags": ["hip", "head"], "labels": "点头 + 肩部弹动",
         "feature": {"rms_db": -26.6, "onset_density": 3.5, "low_ratio": 0.280, "centroid_hz": 4000},
         "tracks": {
             "head_pitch": tr((0, 0), (1, 8), (2, 0), (3, 8), (4, 0), (5, 8), (6, 0), (7, 8), (8, 0)),
             "spine_pitch": tr((0, 0), (1, 5), (2, 0), (3, 5), (4, 0), (5, 5), (6, 0), (7, 5), (8, 0)),
             "sh_L_roll": tr((0, 6), (1, 18), (2, 6), (3, 18), (4, 6), (5, 18), (6, 6), (7, 18), (8, 6)),
             "sh_R_roll": tr((0, -6), (1, -18), (2, -6), (3, -18), (4, -6), (5, -18), (6, -6), (7, -18), (8, -6)),
             "elbow_L": tr((0, 30), (2, 48), (4, 30), (6, 48), (8, 30)),
             "elbow_R": tr((0, 48), (2, 30), (4, 48), (6, 30), (8, 48)),
         }},
    ]
    for c in lib:
        c["duration_ms"] = round(8 * BEAT_MS, 1)
        c["loopable"] = True
    return lib


# --------------------------------------------------------------- 特征/匹配
def window_features(audio, mag, f0, f1, sr=SR, hop=HOP):
    hop_t = hop / sr
    a, b = int(f0 / 1000.0 / hop_t), int(f1 / 1000.0 / hop_t)
    a = max(0, min(a, len(mag) - 4))
    b = max(a + 4, min(b, len(mag)))
    seg = mag[a:b]
    # RMS 用时域信号算 dBFS（STFT 幅值的绝对尺度没有物理意义）
    s0, s1 = int(f0 / 1000.0 * sr), int(f1 / 1000.0 * sr)
    x = audio[s0:s1]
    rms_db = float(20 * math.log10(np.sqrt(np.mean(x ** 2)) + 1e-9))
    freqs = np.fft.rfftfreq(N_FFT, 1.0 / sr)
    centro = seg.mean(axis=0)
    centroid = float(np.sum(centro * freqs) / (np.sum(centro) + 1e-12))
    low = float(seg[:, freqs < 150].sum() / (seg.sum() + 1e-12))
    env, _ = onset_envelope(seg * 40, sr, hop)
    peaks = int(np.sum((env[1:-1] > env[:-2]) & (env[1:-1] >= env[2:]) & (env[1:-1] > 0.8)))
    dur = max((b - a) * hop_t, 1e-6)
    return {"rms_db": round(rms_db, 2), "onset_density": round(peaks / dur, 2),
            "low_ratio": round(low, 3), "centroid_hz": round(centroid, 0)}


def score_clip(win, clip):
    s = 0.0
    G = lambda d, sg: math.exp(-(d / sg) ** 2)
    bpm_ratio = math.log(clip["bpm_nominal"] / BPM_TRUE)
    s += 2.0 * G(bpm_ratio, 0.06)
    s += 1.2 * G(win["rms_db"] - clip["feature"]["rms_db"], 2.0)
    s += 1.0 * G(win["onset_density"] - clip["feature"]["onset_density"], 0.8)
    s += 0.8 * G(win["low_ratio"] - clip["feature"]["low_ratio"], 0.12)
    s += 0.6 * G((win["centroid_hz"] - clip["feature"]["centroid_hz"]) / 1000.0, 0.5)
    if abs(clip["bpm_nominal"] / BPM_TRUE - 1) > 0.12:
        s -= 4.0
    return s


def pose_distance(a, b, rig):
    ks = set(a) | set(b)
    tot = 0.0
    for k in ks:
        rng_ = rig.joints[k]["max"] - rig.joints[k]["min"]
        tot += abs(a.get(k, 0) - b.get(k, 0)) / max(rng_, 1.0)
    return tot / max(len(ks), 1)


def viterbi_windows(scores, lib, rig):
    W = len(scores)
    N = len(lib)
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
                # 转场代价：姿态距离 + 能量档跳变。权重必须按 8 拍窗口归一——
                # r1 §3.3 未给权重，若直接取 1.0 量级，能量切换代价(1.2)会大于
                # 相邻窗口的打分差(实测 0.7)，副歌永远换不上高能量片段（见 report 第 1 轮问题）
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
    return seq, dp


# --------------------------------------------------------------- 舞蹈生成
def generate_dance(rig, det, lib, seq, windows):
    """四层叠加 + turn 分配器 → 100 Hz × 13 关节目标。"""
    from fd_core import sample_track
    names = rig.order
    L0 = {n: np.zeros(NFRAME) for n in names}
    L1 = {n: np.zeros(NFRAME) for n in names}
    home = rig.home()
    L2 = {n: np.full(NFRAME, home[n]) for n in names}
    t_ms = np.arange(NFRAME) * 10.0

    # ---- L2：按窗口贴库（时间轴缩放到窗口实际时长）
    for w, (t0, t1) in enumerate(windows):
        clip = lib[seq[w]]
        D = t1 - t0
        scale = D / clip["duration_ms"]
        i0 = int(round(t0 / 10.0))
        # L3 过渡时长自适应：姿态差越大给越长的过渡（1.0–2.0 拍）。
        # 固定 1 拍在"高能量片段 + 大幅姿态差"时会把峰值速度顶到 200 °/s（>vmax 180）
        dmax = 0.0
        for k, keys in clip["tracks"].items():
            prev_end = L2[k][i0 - 1] if i0 > 0 else home[k]
            dmax = max(dmax, abs(keys[0]["v"] - prev_end))
        fade = min(BEAT_MS * (1.0 + min(max((dmax - 20.0) / 30.0, 0.0), 1.0)), D * 0.6)
        for k, keys in clip["tracks"].items():
            # 过渡（L3）：从窗口起点的姿态线性淡入，起点值必须冻结，
            # 否则 a 很小时 (raw - 当前值) 仍会形成单帧台阶（实测 4.6°/帧 = 460 °/s）
            prev_end = L2[k][i0 - 1] if i0 > 0 else home[k]
            for i in np.where((t_ms >= t0) & (t_ms < t1))[0]:
                u = (t_ms[i] - t0) / scale
                v = sample_track(keys, u)
                if t_ms[i] - t0 < fade:
                    a = (t_ms[i] - t0) / fade
                    a = a * a * (3 - 2 * a)
                    v = (1 - a) * prev_end + a * v
                L2[k][i] = v
        # 窗口末尾保持到下一窗口起点，避免台阶
        for k in clip["tracks"]:
            last = L2[k][max(int(t1 / 10) - 1, 0)]
            L2[k][int(t1 / 10):] = last

    # ---- 速度预算（r1 §3.4 第 3 条）：8 拍内平均速度 > 60% vmax 时整体 ×0.8。
    # 单次 ×0.8 不够（实测 pump_up 仍 131 °/s > 0.6×180），故迭代至达标，最多 3 次。
    speed_derate = []
    for w, (t0, t1) in enumerate(windows):
        a, b = int(t0 / 10), int(min(t1 / 10, NFRAME))
        clip = lib[seq[w]]
        for k in clip["tracks"]:
            for it in range(3):
                seg = L2[k][a:b]
                if len(seg) < 3:
                    break
                v_mean = float(np.mean(np.abs(np.diff(seg))) / DT)
                if v_mean <= 0.6 * rig.joints[k]["vmax"]:
                    break
                mid = 0.5 * (seg.max() + seg.min())
                L2[k][a:b] = mid + 0.8 * (seg - mid)
                speed_derate.append({"window": w, "joint": k, "pass": it + 1,
                                     "v_mean": round(v_mean, 1),
                                     "vmax": rig.joints[k]["vmax"]})

    # ---- L0：基础律动（2 拍正弦，相位锁到检测到的拍点）
    b0 = det["beats"][0] * 1000.0
    per = 2 * BEAT_MS
    for i in range(NFRAME):
        ph = 2 * math.pi * ((t_ms[i] - b0) / per)
        L0["spine_yaw"][i] = 5.0 * math.sin(ph)
        L0["spine_pitch"][i] = 2.5 * math.sin(ph)
        L0["sh_L_pitch"][i] = 5.0 * math.sin(ph + 0.6)
        L0["sh_R_pitch"][i] = 5.0 * math.sin(ph + 0.6)
        L0["elbow_L"][i] = 4.0 * math.sin(ph)
        L0["elbow_R"][i] = 4.0 * math.sin(ph)
        L0["head_pitch"][i] = 3.0 * math.sin(2 * ph)
        L0["wrist_L"][i] = 6.0 * math.sin(2 * ph)
        L0["wrist_R"][i] = -6.0 * math.sin(2 * ph)

    # ---- L1：强调层（起音事件 → 单发衰减脉冲，幅度受 L2 占用度门控）
    events = []
    acc_map = {
        "kick": [("spine_pitch", 4.5), ("head_pitch", 5.0)],
        "snare": [("sh_L_pitch", 9.0), ("sh_R_pitch", 9.0)],
        "hat": [("wrist_L", 10.0), ("wrist_R", -10.0)],
    }
    last_fire = {}
    for kind in ("kick", "snare", "hat"):
        for te in det["onset_ev"].get(kind, []):
            t0 = te * 1000.0
            if t0 >= DUR_S * 1000 or t0 < 400:
                continue
            i0 = int(round(t0 / 10.0))
            if i0 >= NFRAME:
                continue
            # 不重复：同一强调 250 ms 内不重复触发
            if t0 - last_fire.get(kind, -1e9) < 250:
                continue
            last_fire[kind] = t0
            for jn, amp in acc_map[kind]:
                r_ = rig.joints[jn]["max"] - rig.joints[jn]["min"]
                k_gate = 0.25 * max(0.0, 1.0 - abs(L2[jn][i0]) / max(r_, 1.0))
                a = amp * (0.6 + 0.4 * k_gate / 0.25) * 0.55
                for i in range(i0, min(i0 + 30, NFRAME)):
                    tau = (i - i0) * 10.0
                    L1[jn][i] += a * (math.exp(-max(tau - 90, 0) / 130.0)) * \
                        math.sin(min(tau / 90.0, 1.0) * math.pi / 2)
            events.append({"t_ms": round(t0, 1), "type": kind, "joints": [j for j, _ in acc_map[kind]]})

    # ---- turn 编排：总朝向脚本（每 2 小节一个目标），分配器拆腰/台
    turn_keys = [(0, 0), (2, 0), (4, 38), (6, 92), (8, 30), (10, -58), (12, -132), (14, 0)]
    prev = 0.0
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
    waist = np.zeros(NFRAME)
    base = np.zeros(NFRAME)
    modes = []
    for i in range(NFRAME):
        w_, b_, m_ = rig.allocate_turn(tot[i], prev)
        prev = tot[i]
        waist[i], base[i] = w_, b_
        if not modes or modes[-1]["mode"] != m_:
            modes.append({"t_ms": round(t_ms[i], 1), "mode": m_, "total": round(tot[i], 1)})
    base_curve = {"base_yaw": base}
    # 腰：turn 分量 + L0 律动 + L2（律动只进腰，不污染 total_yaw 语义），限幅 ±30
    waist_total = np.clip(waist + L0["spine_yaw"] + L2["spine_yaw"], -30, 30)

    # ---- 叠加 + 限幅 + 限速
    target = {}
    raw = {}
    clamp_hits = 0
    rate_hits = {}
    shape_err = {}
    for n in names:
        if n == "base_yaw":
            v = base.copy()
        elif n == "spine_yaw":
            v = waist_total.copy()
        else:
            v = L2[n] + L1[n] + L0[n]
        raw[n] = v.copy()
        lo, hi = rig.lo(n), rig.hi(n)
        ncl = int(np.sum((v < lo - 1e-9) | (v > hi + 1e-9)))
        clamp_hits += ncl
        v = np.clip(v, lo, hi)
        # 限速（一阶）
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

    return {"target": target, "raw": raw, "L0": L0, "L1": L1, "L2": L2,
            "turn": {"total": tot, "waist": waist_total, "base": base, "modes": modes},
            "events": events, "clamp_hits": clamp_hits, "rate_hits": rate_hits,
            "shape_err": shape_err, "speed_derate": speed_derate}

# --------------------------------------------------------------- 调度仿真
def simulate_sync(det, ev_times_ms, n_draw=4000):
    """两种调度下"动作峰值 − 目标拍点"的误差。"""
    # 机械跟随延迟真值：60° 阶跃到 90% 的时间，标定值有误差
    L_mech = rng.triangular(38.0, 46.0, 72.0, n_draw)   # 60° 阶跃到 90% 到位
    L_mech_hat = 46.0 + rng.normal(0, 4.0, n_draw)
    L_net = np.maximum(0.5, rng.lognormal(mean=math.log(3.0), sigma=0.7, size=n_draw))
    L_net_hat = 3.0
    L_proc = rng.uniform(2.0, 4.0, n_draw)          # 采样+特征+决策
    L_proc_hat = 3.0
    jit = rng.normal(0, 1.5, n_draw)                 # 抖动缓冲残余
    naive, pred = [], []
    for tb in ev_times_ms:
        # 反应式：听到起音才开始，检测延迟 = 窗长/2 + hop
        det_lat = N_FFT / 2 / SR * 1000 + HOP / SR * 1000
        t_act = tb + det_lat + L_proc + L_net + L_mech + jit
        naive.extend((t_act - tb).tolist())
        # 预测式：拍点提前已知，下发时刻 = 拍点 − 各延迟估计
        t_act2 = tb + L_proc + L_net - L_net_hat + L_mech - L_mech_hat \
                 + (L_proc - L_proc_hat) + jit
        pred.extend((t_act2 - tb).tolist())
    naive = np.array(naive)
    pred = np.array(pred)
    return {
        "naive": {"p50": float(np.percentile(naive, 50)), "p95": float(np.percentile(naive, 95)),
                  "mean": float(naive.mean()), "abs_p50": float(np.percentile(np.abs(naive), 50)),
                  "abs_p95": float(np.percentile(np.abs(naive), 95))},
        "predictive": {"p50": float(np.percentile(pred, 50)), "p95": float(np.percentile(pred, 95)),
                       "mean": float(pred.mean()), "abs_p50": float(np.percentile(np.abs(pred), 50)),
                       "abs_p95": float(np.percentile(np.abs(pred), 95))},
        "raw": {"naive": naive, "pred": pred},
    }


def main():
    audio, truth = synth()
    write_wav(os.path.join(data_dir(), "beat_test_112bpm.wav"), audio)
    mag = stft_mag(audio)
    env, flux = onset_envelope(mag)
    bpm, acv, ac, hop_t = estimate_bpm(env)
    beats = dp_beat_track(env, bpm)
    low_e = band_energy(mag, lo=20, hi=150)
    downbeats, phase = detect_downbeats(beats, low_e)

    # 起音事件分类（给强调层）
    hi_e = band_energy(mag, lo=4000, hi=10000)
    mid_e = band_energy(mag, lo=1500, hi=4000)
    ev = {"kick": [], "snare": [], "hat": []}
    last_t = -1.0
    for i in range(1, len(env) - 1):
        is_peak = env[i] > env[i - 1] and env[i] >= env[i + 1] and env[i] > 0.9
        if not is_peak:
            continue
        t = i * HOP / SR
        if t - last_t < 0.03:
            continue
        last_t = t
        # 按低频/高频能量比分类：实测 kick≈18、snare≈2、hat≈0.04
        r_lh = low_e[i] / (hi_e[i] + 1e-9)
        kind = "kick" if r_lh > 5.0 else ("hat" if r_lh < 0.4 else "snare")
        ev[kind].append(round(t, 3))

    # 检测评分（±70 ms 容差）
    tb = np.array(truth["beats"])
    db = np.array(beats)
    hits = 0
    for t in db:
        if np.min(np.abs(tb - t)) <= 0.07:
            hits += 1
    prec = hits / max(len(db), 1)
    rec = hits / max(len(tb), 1)
    f1 = 2 * prec * rec / max(prec + rec, 1e-9)
    off = float(np.median(db - tb[:len(db)]) * 1000) if len(db) == len(tb) else 0.0
    # 逐拍最近真值配对的相位偏差（更稳，不受漏检个数影响）
    dd = []
    for t in db:
        j = int(np.argmin(np.abs(tb - t)))
        if abs(tb[j] - t) <= 0.12:
            dd.append(t - tb[j])
    off = float(np.median(dd) * 1000) if dd else 0.0
    off_abs = float(np.median([abs(v) * 1000 for v in dd])) if dd else 0.0

    det = {"bpm_detected": round(bpm, 2), "bpm_true": BPM_TRUE,
           "bpm_error": round(bpm - BPM_TRUE, 2),
           "beats": [round(b, 4) for b in beats],
           "downbeats": [round(b, 4) for b in downbeats],
           "downbeat_phase": phase,
           "onset_ev": ev, "onset_count": {k: len(v) for k, v in ev.items()},
           "beat_f1": round(f1, 3), "precision": round(prec, 3), "recall": round(rec, 3),
           "phase_offset_ms": round(off, 2),
           "beat_count": len(beats), "truth_beat_count": len(tb)}

    # 8 拍窗口（2 小节）
    windows = []
    t = 0.0
    while t + 2 * BAR_MS <= DUR_S * 1000 + 1:
        windows.append((t, t + 2 * BAR_MS))
        t += 2 * BAR_MS
    lib = build_library()
    scores, feats = [], []
    for (a, b) in windows:
        f = window_features(audio, mag, a, b)
        feats.append(f)
        scores.append([score_clip(f, c) for c in lib])
    if "--debug" in sys.argv:
        for i, f in enumerate(feats):
            print(i, f)
    seq, dp = viterbi_windows(scores, lib, Rig(os.path.join(data_dir(), "rig_FD-G2-A.json")))

    rig = Rig(os.path.join(data_dir(), "rig_FD-G2-A.json"))
    dance = generate_dance(rig, det, lib, seq, windows)

    # 同步误差：强调事件（用检测到的拍点作"目标拍点"会让误差恒 0，
    # 故用真值拍点作参考，反应式/预测式都按真实拍点计时）
    ev_times = [b * 1000.0 for b in truth["beats"][1:-1]]
    sync = simulate_sync(det, ev_times)

    # ---- 输出 JSON
    with open(os.path.join(data_dir(), "beat-detect.json"), "w", encoding="utf-8") as fh:
        json.dump({"audio": "beat_test_112bpm.wav", "sr": SR, "n_fft": N_FFT, "hop": HOP,
                   "truth": truth, "detected": det}, fh, ensure_ascii=False, indent=1)
    with open(os.path.join(data_dir(), "dance_library.json"), "w", encoding="utf-8") as fh:
        json.dump({"schema": "fd.clips/1", "rig_profile": rig.d["id"], "clips": lib}, fh,
                  ensure_ascii=False, indent=1)

    with open(os.path.join(data_dir(), "clip-match.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["window", "t0_ms", "t1_ms", "rms_db", "onset_density", "low_ratio",
                    "centroid_hz"] + ["score_" + c["id"] for c in lib] + ["picked"])
        for i, (a, b) in enumerate(windows):
            w.writerow([i, round(a, 1), round(b, 1), feats[i]["rms_db"], feats[i]["onset_density"],
                        feats[i]["low_ratio"], feats[i]["centroid_hz"]] +
                       [round(s, 2) for s in scores[i]] + [lib[seq[i]]["id"]])

    # 轨迹（100 Hz）
    tracks = {n: [round(float(v), 2) for v in dance["target"][n]] for n in rig.order}
    out = {
        "schema": "fd.dance/1", "rig_profile": rig.d["id"], "fps": FPS,
        "duration_ms": DUR_S * 1000, "frames": NFRAME,
        "bpm": BPM_TRUE, "beat_ms": round(BEAT_MS, 3), "bar_ms": round(BAR_MS, 3),
        "beats_ms": [round(b * 1000, 1) for b in truth["beats"]],
        "beats_detected_ms": [round(b * 1000, 1) for b in beats],
        "downbeats_ms": [round(b * 1000, 1) for b in truth["downbeats"]],
        "windows": [{"t0": round(a, 1), "t1": round(b, 1), "clip": lib[seq[i]]["id"],
                     "energy": lib[seq[i]]["energy"]} for i, (a, b) in enumerate(windows)],
        "turn_modes": dance["turn"]["modes"],
        "events": dance["events"][:400],
        "tracks": tracks,
        "targets_total_yaw": [round(float(v), 1) for v in dance["turn"]["total"]],
        "joint_order": rig.order,
        "metrics": {
            "clamp_hits": dance["clamp_hits"],
            "rate_limit_joints": dance["rate_hits"],
            "limit_shape_error": dance["shape_err"],
            "speed_derate": dance["speed_derate"],
            "sync": {k: v for k, v in sync.items() if k != "raw"},
        },
    }
    with open(os.path.join(data_dir(), "dance_30s.json"), "w", encoding="utf-8") as fh:
        json.dump(out, fh, ensure_ascii=False, separators=(",", ":"))

    with open(os.path.join(data_dir(), "sync-error.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["scheme", "p50_ms", "p95_ms", "mean_ms", "abs_p50_ms", "abs_p95_ms"])
        for k in ("naive", "predictive"):
            s = sync[k]
            w.writerow([k, round(s["p50"], 2), round(s["p95"], 2), round(s["mean"], 2),
                        round(s["abs_p50"], 2), round(s["abs_p95"], 2)])

    # ---- 图 1：节拍检测
    tt = np.arange(len(env)) * HOP / SR
    fig, ax = plt.subplots(3, 1, figsize=(11, 6.4), sharex=True,
                           gridspec_kw={"height_ratios": [2, 1.4, 1.2]})
    ax[0].plot(np.arange(len(audio)) / SR, audio, lw=0.25, color="#7f8c8d")
    for b in truth["beats"]:
        ax[0].axvline(b, color="#c0392b", lw=0.5, alpha=0.55)
    ax[0].set_title("测试音频 112 BPM（红线=真值拍点，14 小节 = 30.000 s）", fontsize=9)
    ax[1].plot(tt, env, lw=0.7, color="#0b5c8a")
    ax[1].set_ylabel("谱通量 σ")
    for b in truth["beats"]:
        ax[1].axvline(b, color="#c0392b", lw=0.5, alpha=0.5)
    for b in beats:
        ax[1].axvline(b, color="#1c6b3c", lw=0.9, ls="--", alpha=0.9)
    ax[1].set_title("谱通量 + 检测拍点（绿虚线）｜ BPM %.2f（误差 %+.2f），F1=%.2f，相位 %+.1f ms"
                    % (bpm, bpm - BPM_TRUE, f1, off), fontsize=9)
    errs = [round((b - tb[int(np.argmin(np.abs(tb - b)))]) * 1000, 1) for b in beats]
    ax[2].plot(range(len(errs)), errs, "o-", ms=3, lw=0.8, color="#8e44ad")
    ax[2].axhline(0, color="#555", lw=0.7)
    ax[2].axhspan(-25, 25, color="#1c6b3c", alpha=0.08)
    ax[2].set_ylabel("拍点误差 ms")
    ax[2].set_xlabel("检测拍序号")
    ax[2].set_title("逐拍误差（检测 − 最近真值拍）｜ 均值 %+.1f ms"
                    % float(np.mean(errs)), fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir(), "beat-detect.png"), dpi=170)
    plt.close(fig)

    # ---- 图 2：同步误差分布
    fig, ax = plt.subplots(1, 2, figsize=(10.4, 3.6))
    bins = np.arange(-20, 200, 5)
    ax[0].hist(sync["raw"]["naive"], bins=bins, color="#c0392b", alpha=0.75, label="反应式（听到才动）")
    ax[0].hist(sync["raw"]["pred"], bins=bins, color="#1c6b3c", alpha=0.75, label="预测式（提前下发）")
    ax[0].axvline(120, color="#333", ls="--", lw=1)
    ax[0].text(122, ax[0].get_ylim()[1] * 0.9, "V4 门槛 120ms", fontsize=7)
    ax[0].set_xlabel("动作峰值 − 目标拍点 (ms)")
    ax[0].set_ylabel("事件数")
    ax[0].legend(fontsize=7.5)
    ax[0].set_title("同步误差分布", fontsize=9)
    lab = ["p50", "p95"]
    xs = np.arange(2)
    ax[1].bar(xs - 0.18, [sync["naive"]["p50"], sync["naive"]["p95"]], 0.36, color="#c0392b", label="反应式")
    ax[1].bar(xs + 0.18, [sync["predictive"]["p50"], sync["predictive"]["p95"]], 0.36, color="#1c6b3c", label="预测式")
    for i, v in enumerate([sync["naive"]["p50"], sync["naive"]["p95"]]):
        ax[1].text(i - 0.18, v + 2, "%.0f" % v, ha="center", fontsize=7.5)
    for i, v in enumerate([sync["predictive"]["p50"], sync["predictive"]["p95"]]):
        ax[1].text(i + 0.18, v + 2, "%.0f" % v, ha="center", fontsize=7.5)
    ax[1].set_xticks(xs)
    ax[1].set_xticklabels(lab)
    ax[1].set_ylabel("ms")
    ax[1].legend(fontsize=7.5)
    ax[1].set_title("误差分位数", fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir(), "sync-hist.png"), dpi=170)
    plt.close(fig)

    # ---- 图 3：四层分解（取 2 个代表关节）
    t_ms = np.arange(NFRAME) * 10.0
    fig, ax = plt.subplots(2, 1, figsize=(10.4, 4.6), sharex=True)
    for k, jn in enumerate(("sh_L_pitch", "spine_yaw")):
        ax[k].plot(t_ms / 1000, dance["L2"][jn], lw=1.0, color="#0b5c8a", label="L2 编排")
        ax[k].plot(t_ms / 1000, dance["L0"][jn], lw=0.8, color="#d99a1a", label="L0 律动")
        ax[k].plot(t_ms / 1000, dance["L1"][jn], lw=0.8, color="#8e44ad", label="L1 强调")
        ax[k].plot(t_ms / 1000, dance["target"][jn], lw=1.4, color="#161a1d", label="合成目标")
        ax[k].set_ylabel(jn + " (°)")
        ax[k].legend(fontsize=7, ncol=4, loc="upper right")
    ax[1].set_xlabel("时间 (s)")
    ax[0].set_title("四层叠加分解（30 s）", fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(fig_dir(), "layer-contribution.png"), dpi=170)
    plt.close(fig)

    print(json.dumps({
        "bpm": det["bpm_detected"], "bpm_err": det["bpm_error"],
        "f1": det["beat_f1"], "phase_ms": det["phase_offset_ms"],
        "beats": det["beat_count"],
        "windows": [lib[s]["id"] for s in seq],
        "clamp_hits": dance["clamp_hits"], "rate_hits": dance["rate_hits"],
        "sync_naive": {k: round(v, 1) for k, v in sync["naive"].items()},
        "sync_pred": {k: round(v, 1) for k, v in sync["predictive"].items()},
        "events": len(dance["events"]),
    }, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
