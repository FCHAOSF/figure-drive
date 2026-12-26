#!/usr/bin/env python3
"""生成插值参考点：用 Python 复刻固件的线性插值，供 JS 侧交叉校验。

目的：演示里播放的是编译后的表，固件里也是同一张表 + 线性插值。
只要 Python 与 JS 在任意拍位置上的采样结果一致（<1e-6），
就能确认「演示看到的轨迹 == 固件将来跑的轨迹」。

输出：build/interp_reference.json
"""
from __future__ import annotations

import json
import os

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def sample_axis(table, rate, beats, beat_local):
    b = beat_local % beats
    n = len(table)
    pos = b * rate
    i = int(np.floor(pos))
    if i > n - 2:
        i = n - 2
    if i < 0:
        i = 0
    f = pos - i
    return table[i] * (1 - f) + table[i + 1] * f


def main() -> None:
    data = json.load(open(os.path.join(HERE, "build", "motions_compiled.json"), encoding="utf-8"))
    rng = np.random.default_rng(7)
    out = {}
    for m in data["motions"]:
        r, beats = m["rate_per_beat"], m["beats"]
        pts = []
        for b in list(np.linspace(0, beats, 9)) + list(rng.uniform(0, beats, 24)):
            yaw = sample_axis(m["tables"]["yaw"], r, beats, float(b))
            pitch = sample_axis(m["tables"]["pitch"], r, beats, float(b))
            # 拍位置不做四舍五入（json 的 float repr 可无损往返），否则会引入 dv/db*5e-7 的假差异
            pts.append([float(b), round(float(yaw), 9), round(float(pitch), 9)])
        out[m["key"]] = pts
    path = os.path.join(HERE, "build", "interp_reference.json")
    json.dump(out, open(path, "w", encoding="utf-8"), ensure_ascii=False)
    print(f"{path}: {len(out)} motions x {len(next(iter(out.values())))} pts")


if __name__ == "__main__":
    main()
