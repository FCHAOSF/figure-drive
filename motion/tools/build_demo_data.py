#!/usr/bin/env python3
"""把演示需要的数据打成一个可 file:// 直接打开的 bundle。

为什么要打 bundle：
  演示要求『独立可播』——双击 index.html 就能看，不需要起服务器。
  但 file:// 下 fetch 会被 CORS 拦，所以把 json 与音频一起内联进 js。
  JSON 仍以 config/ presets/ build/ 为唯一真源，本脚本只做搬运，不复制逻辑。

输出：demo/js/data_bundle.js  (window.FD_DATA = {...})
"""
from __future__ import annotations

import base64
import json
import os
import shutil
import subprocess
import tempfile

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def read(rel: str):
    with open(os.path.join(HERE, rel), encoding="utf-8") as f:
        return json.load(f)


def encode_audio() -> dict:
    wav = os.path.join(HERE, "audio", "track_showcase.wav")
    if not shutil.which("ffmpeg"):
        data = base64.b64encode(open(wav, "rb").read()).decode()
        return {"mime": "audio/wav", "data": data, "note": "未找到 ffmpeg，退回 wav（体积大）"}
    tmp = tempfile.NamedTemporaryFile(suffix=".mp3", delete=False)
    tmp.close()
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", wav,
                    "-codec:a", "libmp3lame", "-b:a", "96k", "-ac", "1", tmp.name], check=True)
    raw = open(tmp.name, "rb").read()
    os.unlink(tmp.name)
    return {"mime": "audio/mpeg", "data": base64.b64encode(raw).decode(),
            "note": f"由 track_showcase.wav 转 96kbps 单声道 mp3，{len(raw)/1024:.0f}KB"}


def main() -> None:
    axes = read("config/axes.json")
    profiles = read("config/figure_profiles.json")
    poses = read("config/figure_poses.json")
    rules = read("config/music_sync_rules.json")
    beatmap = read("build/beatmap.json")
    choreo = read("choreography/showcase_28bars.json")
    motions = read("build/motions_compiled.json")
    validation = read("build/validation_report.json")

    bundle = {
        "meta": {
            "product": "FigureDrive 05 两轴桌面装置",
            "generated_by": "tools/build_demo_data.py",
            "sources": ["config/*.json", "presets/*.json", "choreography/*.json",
                        "build/beatmap.json", "build/motions_compiled.json"],
            "note": "演示不重算动作，直接播放 compile_motions.py 产出的表，与固件同源",
        },
        "axes": axes,
        "profiles": profiles,
        "poses": poses,
        "rules": rules,
        "beatmap": beatmap,
        "choreography": choreo,
        "motions": motions["motions"],
        "validation": validation,
        "audio": encode_audio(),
    }

    out = os.path.join(HERE, "demo", "js", "data_bundle.js")
    body = json.dumps(bundle, ensure_ascii=False, separators=(",", ":"))
    with open(out, "w", encoding="utf-8") as f:
        f.write("/* 自动生成，勿手改。源：motion/config + motion/build。 */\n")
        f.write("window.FD_DATA = " + body + ";\n")
    print(f"bundle: {out}  ({os.path.getsize(out)/1024:.0f} KB)")
    print(f"motions: {len(bundle['motions'])}, beats: {len(beatmap['beats'])}, bpm: {beatmap['bpm']}")
    print(f"audio: {bundle['audio']['mime']} {len(bundle['audio']['data'])/1024:.0f}KB(base64)")


if __name__ == "__main__":
    main()
