#!/usr/bin/env python3
"""生成 05 版评审用演示音轨（112 BPM / 4/4 / 28 小节 / 60.0s）。

为什么自己合成而不是找一首歌：
1. 授权干净，可直接进仓库和演示；
2. 有节奏真值（ground_truth.json），可以反向验证 beat_detect.py 的正确率，
   换成真实曲目时才知道检测器本身有没有偏差；
3. 段落结构可控，能精确对上 choreography 里的能量分段。

输出：
  audio/track_showcase.wav   44100Hz / 16bit / mono
  audio/ground_truth.json    BPM、每拍时间、每小节首拍、段落
"""
from __future__ import annotations

import json
import os
import wave

import numpy as np

SR = 44100
BPM = 112
METER = 4
BARS = 28
BEAT_S = 60.0 / BPM
DUR_S = BARS * METER * BEAT_S  # 60.0s

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# 和弦：Am - F - C - G，每小节一个
CHORDS = [
    {"name": "Am", "bass": 110.00, "tones": [220.00, 261.63, 329.63]},
    {"name": "F",  "bass": 87.31,  "tones": [174.61, 220.00, 261.63]},
    {"name": "C",  "bass": 130.81, "tones": [261.63, 329.63, 392.00]},
    {"name": "G",  "bass": 98.00,  "tones": [196.00, 246.94, 293.66]},
]


def section_of(bar: int) -> str:
    if 1 <= bar <= 4:
        return "intro"
    if 5 <= bar <= 12:
        return "verse"
    if 13 <= bar <= 16:
        return "build"
    if 17 <= bar <= 22:
        return "chorus"
    return "outro"


ENERGY = {"intro": 0.55, "verse": 0.8, "build": 0.92, "chorus": 1.0, "outro": 0.6}


def exp_env(n: int, tau: float) -> np.ndarray:
    return np.exp(-np.arange(n) / (tau * SR))


def kick(dur=0.36, amp=1.0) -> np.ndarray:
    n = int(dur * SR)
    t = np.arange(n) / SR
    f = 45.0 + 75.0 * np.exp(-t / 0.032)          # 110Hz -> 45Hz
    ph = 2 * np.pi * np.cumsum(f) / SR
    body = np.sin(ph) * np.exp(-t / 0.115)
    click = np.random.default_rng(1).normal(0, 1, n) * np.exp(-t / 0.004) * 0.35
    return (body + click) * amp


def snare(dur=0.22, amp=1.0) -> np.ndarray:
    n = int(dur * SR)
    t = np.arange(n) / SR
    rng = np.random.default_rng(2)
    noise = rng.normal(0, 1, n)
    noise = np.diff(np.concatenate([[0.0], noise]))      # 一阶高通，去掉低频轰鸣
    noise /= np.max(np.abs(noise)) + 1e-9
    body = np.sin(2 * np.pi * 186.0 * t) * np.exp(-t / 0.05) * 0.45
    return (noise * np.exp(-t / 0.085) + body) * amp


def hat(dur=0.055, amp=1.0, open_=False) -> np.ndarray:
    d = dur if not open_ else 0.22
    n = int(d * SR)
    t = np.arange(n) / SR
    rng = np.random.default_rng(3)
    noise = rng.normal(0, 1, n)
    noise = np.diff(np.concatenate([[0.0], noise]))
    noise = np.diff(np.concatenate([[0.0], noise]))      # 二阶高通，只留下沙沙
    noise /= np.max(np.abs(noise)) + 1e-9
    return noise * np.exp(-t / (0.018 if not open_ else 0.07)) * amp


def clap(dur=0.25, amp=1.0) -> np.ndarray:
    n = int(dur * SR)
    out = np.zeros(n)
    rng = np.random.default_rng(4)
    base = rng.normal(0, 1, n)
    base = np.diff(np.concatenate([[0.0], base]))
    base /= np.max(np.abs(base)) + 1e-9
    for off in (0.0, 0.011, 0.022):
        i = int(off * SR)
        seg = base[i:] * exp_env(n - i, 0.045)
        out[i:] += seg
    return out * amp / 1.6


def bass_note(freq, dur, amp=1.0) -> np.ndarray:
    n = int(dur * SR)
    t = np.arange(n) / SR
    sig = (np.sin(2 * np.pi * freq * t)
           + 0.35 * np.sin(2 * np.pi * freq * 2 * t)
           + 0.18 * np.sin(2 * np.pi * freq * 3 * t))
    env = np.exp(-t / 0.14) * (1 - np.exp(-t / 0.006))
    return sig * env * amp


def pluck(freq, dur, amp=1.0) -> np.ndarray:
    n = int(dur * SR)
    t = np.arange(n) / SR
    sig = (np.sin(2 * np.pi * freq * t) + 0.4 * np.sin(2 * np.pi * freq * 2.005 * t)
           + 0.2 * np.sin(2 * np.pi * freq * 3.01 * t))
    env = np.exp(-t / 0.085) * (1 - np.exp(-t / 0.004))
    return sig * env * amp


def pad(chord_tones, dur, amp=1.0) -> np.ndarray:
    n = int(dur * SR)
    t = np.arange(n) / SR
    sig = np.zeros(n)
    for k, f in enumerate(chord_tones):
        sig += np.sin(2 * np.pi * f * t + k * 0.6) * (0.6 ** k)
    # 缓慢起伏
    lfo = 0.8 + 0.2 * np.sin(2 * np.pi * 0.12 * t)
    env = (1 - np.exp(-t / 0.35)) * np.exp(-t / 3.0)
    return sig * env * lfo * amp / 3.0


def add(buf: np.ndarray, sig: np.ndarray, start_s: float, gain: float = 1.0) -> None:
    i = int(round(start_s * SR))
    if i >= len(buf):
        return
    j = min(len(buf), i + len(sig))
    buf[i:j] += sig[: j - i] * gain


def build() -> np.ndarray:
    buf = np.zeros(int(DUR_S * SR) + SR // 2)
    rng = np.random.default_rng(11)

    for bar in range(1, BARS + 1):
        sec = section_of(bar)
        e = ENERGY[sec]
        chord = CHORDS[(bar - 1) % 4]
        bar_start = (bar - 1) * METER * BEAT_S
        step = BEAT_S / 4.0  # 十六分音符

        # ---- pad：全程铺底，副歌最厚 ----
        pad_gain = {"intro": 0.10, "verse": 0.13, "build": 0.15, "chorus": 0.17, "outro": 0.10}[sec]
        add(buf, pad(chord["tones"], METER * BEAT_S * 1.1, pad_gain), bar_start)

        for s in range(16):
            t = bar_start + s * step
            is_down = (s % 4 == 0)

            # ---- kick ----
            if sec == "intro":
                if s in (0, 8) or (bar >= 3 and s in (4, 12)):
                    add(buf, kick(amp=0.85 * (1.0 if is_down else 0.7)), t)
            elif sec == "outro":
                if bar <= 26:
                    if s in (0, 8):
                        add(buf, kick(amp=0.8), t)
                elif bar == 27:
                    if s == 0:
                        add(buf, kick(amp=0.8), t)
                else:  # bar 28 最后一记
                    if s == 0:
                        add(buf, kick(amp=1.0, dur=0.6), t)
            else:
                if s % 4 == 0:
                    add(buf, kick(amp=(0.95 if sec == "chorus" else 0.85)), t)
                if sec == "chorus" and s == 14:      # 反拍补一记
                    add(buf, kick(amp=0.55), t)

            # ---- snare ----
            if sec in ("verse", "build", "chorus", "outro"):
                if s in (4, 12):
                    add(buf, snare(amp=0.62 * e), t)
                if sec == "build" and bar >= 15 and s in (7, 15):
                    add(buf, snare(amp=0.35 * e), t)
                if sec == "chorus" and s in (6, 14):
                    add(buf, snare(amp=0.28), t)

            # ---- clap ----
            if sec in ("build", "chorus") and s in (4, 12):
                add(buf, clap(amp=0.42 * e), t)

            # ---- hat ----
            if sec == "intro" and bar >= 3 and s % 4 == 2:
                add(buf, hat(amp=0.16), t)
            elif sec in ("verse", "build", "chorus"):
                if sec == "build" and bar >= 15:
                    add(buf, hat(amp=0.13 if s % 2 else 0.2), t)         # 16 分
                elif s % 2 == 0:
                    add(buf, hat(amp=0.2 if s % 4 == 2 else 0.13), t)     # 8 分
                if sec == "chorus" and s == 14:
                    add(buf, hat(amp=0.22, open_=True), t)
            elif sec == "outro" and bar <= 26 and s % 4 == 2:
                add(buf, hat(amp=0.14), t)

            # ---- bass ----
            if sec in ("verse", "build", "chorus"):
                if sec == "chorus":
                    if s % 2 == 0:
                        f = chord["bass"] * (2.0 if s == 14 else 1.0)
                        add(buf, bass_note(f, 0.26, 0.55), t)
                elif sec == "verse" and s % 2 == 0:
                    add(buf, bass_note(chord["bass"], 0.24, 0.42), t)
                elif sec == "build" and s % 2 == 0:
                    add(buf, bass_note(chord["bass"], 0.24, 0.5), t)
            elif sec == "intro" and bar >= 3 and s in (0, 8):
                add(buf, bass_note(chord["bass"], 0.9, 0.3), t)

            # ---- arp ----
            if sec in ("verse", "build", "chorus") and s % 2 == 0:
                tone = chord["tones"][(s // 2) % 3] * (2.0 if sec == "chorus" else 1.0)
                if sec == "verse" and bar < 7:
                    continue
                add(buf, pluck(tone, 0.22, 0.16 if sec != "chorus" else 0.2), t)

        # ---- build 段末尾的上行噪声 ----
        if bar == 16:
            n = int(METER * BEAT_S * SR)
            t = np.arange(n) / SR
            noise = rng.normal(0, 1, n)
            noise = np.diff(np.concatenate([[0.0], noise]))
            noise /= np.max(np.abs(noise)) + 1e-9
            add(buf, noise * (t / t[-1]) ** 2 * 0.22, bar_start)

    # ---- 段落切换处的镲片 ----
    for bar in (17, 23):
        n = int(1.4 * SR)
        t = np.arange(n) / SR
        rng2 = np.random.default_rng(bar)
        crash = rng2.normal(0, 1, n)
        crash = np.diff(np.concatenate([[0.0], crash]))
        crash /= np.max(np.abs(crash)) + 1e-9
        add(buf, crash * np.exp(-t / 0.42) * 0.3, (bar - 1) * METER * BEAT_S)

    # ---- 母带：软削波 + 尾部淡出 ----
    buf = np.tanh(buf * 1.25) * 0.92
    fade = int(0.25 * SR)
    buf[-fade:] *= np.linspace(1.0, 0.0, fade)
    return buf


def main() -> None:
    np.random.seed(11)
    y = build()
    peak = float(np.max(np.abs(y)))
    y = y / peak * 0.89

    # 单声道 16bit：体积最小，节拍检测与演示回放都够用
    pcm = (np.clip(y, -1.0, 1.0) * 32767).astype("<i2")
    wav_path = os.path.join(HERE, "audio", "track_showcase.wav")
    os.makedirs(os.path.dirname(wav_path), exist_ok=True)
    with wave.open(wav_path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(SR)
        w.writeframes(pcm.tobytes())

    beats = [round(i * BEAT_S, 4) for i in range(BARS * METER)]
    gt = {
        "source": "synthetic_reference_track",
        "bpm": BPM,
        "meter": METER,
        "bars": BARS,
        "beats_per_bar": METER,
        "duration_s": round(DUR_S, 3),
        "sample_rate": SR,
        "beat_times": beats,
        "downbeat_times": [round(i * METER * BEAT_S, 4) for i in range(BARS)],
        "sections": [
            {"id": "intro", "bars": [1, 4]},
            {"id": "verse", "bars": [5, 12]},
            {"id": "build", "bars": [13, 16]},
            {"id": "chorus", "bars": [17, 22]},
            {"id": "outro", "bars": [23, 28]},
        ],
        "note": "所有拍点严格等距，用于校验 beat_detect.py 的 BPM 与相位；真实曲目会有 ±10ms 级抖动",
    }
    with open(os.path.join(HERE, "audio", "ground_truth.json"), "w", encoding="utf-8") as f:
        json.dump(gt, f, ensure_ascii=False, indent=2)

    print(f"wav   : {wav_path}  ({len(y)/SR:.2f}s, {os.path.getsize(wav_path)/1e6:.2f} MB)")
    print(f"bpm   : {BPM}, bars: {BARS}, beats: {BARS*METER}")
    print(f"peak  : {peak:.3f} -> normalized 0.89")


if __name__ == "__main__":
    main()
