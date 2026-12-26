#!/usr/bin/env python3
"""fdm_anim —— 动态演示：MP4（30 fps）+ GIF（12 fps）。

镜头：主视 3/4 视角，叠加"桌面 400×400 包络 / 台面 Ø236 / 当前位姿数据"。
运动源：control/data/dance_30s.json（冻结基线），并套用本轮的机械限位。
"""
import json
import math
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import fdm_params as P
import fdm_model as M
import fdm_render as R
import fdm_check as C

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
MEDIA = os.path.abspath(os.path.join(HERE, "../../docs/mech/media"))
os.makedirs(MEDIA, exist_ok=True)

W, H = 960, 720
FONT = None
try:
    FONT = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 15, index=2)
except Exception:
    FONT = ImageFont.load_default()
if FONT is None:
    FONT = ImageFont.load_default()


def load_tracks():
    d = json.load(open("/home/trae/figuredrive/r3/control/data/dance_30s.json", encoding="utf-8"))
    order = d["joint_order"]
    T = len(d["tracks"][order[0]])
    arr = np.zeros((len(order), T))
    for i, n in enumerate(order):
        arr[i] = np.asarray(d["tracks"][n], float)
    return arr, np.array([P.CTRL2SLOT[n] for n in order]), int(d.get("fps", 100))


_QCACHE = {}


def q_at(arr, slot_of, k):
    """结构安全投影（机械限位 + 局部修复 + 幅度缩放），逐帧缓存。"""
    if k in _QCACHE:
        return _QCACHE[k]
    raw = {int(slot_of[i]): float(arr[i, k]) for i in range(len(slot_of))}
    q, _s, _m = C.safe_q(raw)
    _QCACHE[k] = q
    return q


def draw_hud(dr, lines):
    dr.rectangle([0, 0, W, 16 + 14 * len(lines)], fill=(12, 16, 20))
    y = 8
    for t, c in lines:
        dr.text((10, y), t, fill=c, font=FONT)
        y += 14


def ground(dr, cam, q):
    """画桌面 400×400、台面 Ø236、底座投影、以及高度标尺。"""
    pts = []
    for sx in (-200, 200):
        for sy in (-200, 200):
            pts.append([sx, sy, -180.0])
    p2, z = cam.proj(pts, W, H)
    dr.line([tuple(p2[0]), tuple(p2[1]), tuple(p2[3]), tuple(p2[2]), tuple(p2[0])],
            fill=(70, 110, 90), width=1)
    th = np.linspace(0, 2 * math.pi, 49)
    cir = [[118 * math.cos(t), 118 * math.sin(t), 0.0] for t in th]
    p2, _ = cam.proj(cir, W, H)
    dr.line([tuple(p) for p in p2], fill=(120, 200, 150), width=2)
    sq = [[-140, -140, 0], [140, -140, 0], [140, 140, 0], [-140, 140, 0], [-140, -140, 0]]
    p2, _ = cam.proj(sq, W, H)
    dr.line([tuple(p) for p in p2], fill=(90, 120, 150), width=1)
    # 450 mm 高度线（整机高上限）
    hz = [[-200, 210, -180 + 450], [200, 210, -180 + 450]]
    p2, _ = cam.proj(hz, W, H)
    dr.line([tuple(p2[0]), tuple(p2[1])], fill=(200, 90, 90), width=1)
    dr.text((float(p2[0][0]) + 4, float(p2[0][1]) - 14), "H<=450", fill=(210, 110, 110), font=FONT)


def render_frame(q, cam, hud, mask=25):
    im = Image.new("RGB", (W, H), (18, 22, 28))
    dr = ImageDraw.Draw(im)
    ground(dr, cam, q)
    items, parts, figs, frames, pts = R.frame_items(q, cam, W, H, mask=mask)
    R.draw(dr, items, W, H)
    draw_hud(dr, hud)
    return im


def main():
    arr, slot_of, fps = load_tracks()
    T = arr.shape[1]
    cam = R.Cam(az=205, el=12, dist=700, target=(0, 0, 20), fov=900)
    out_fps, gif_fps = 30, 12
    dur = 30.0
    n_out = int(out_fps * dur)
    src = np.linspace(0, T - 2, n_out).astype(int)

    # 预计算 HUD 数据（最小间隙按 5 帧一采样，其余插值）
    gt = P.figure(200.0)
    cache = {}
    for k in range(0, T, 25):
        q = q_at(arr, slot_of, k)
        cl = [c for c in C.clearances(q, 25, margin=6.0) if c[3] != "fig-fig"]
        r, z, _ = C.envelope(q, 25)
        items = __import__("fdm_dyn").mass_items(q, 25)
        com, ms = __import__("fdm_dyn").com(items)
        cache[k] = (cl[0][0] if cl else 99.0, 2 * r, z + 180.0, com)
    keys = sorted(cache)

    frames_img = []
    for i, k in enumerate(src):
        q = q_at(arr, slot_of, k)
        kk = min(keys, key=lambda a: abs(a - k))
        mn, wid, hgt, com = cache[kk]
        t = k / float(fps)
        hud = [
            ("FigureDrive FD-R3  |  25 槽位外骨骼机架  |  姿态源: control dance_30s (100 Hz)",
             (200, 220, 235)),
            (f"t={t:5.2f}s  frame {k:4d}   整机高 {hgt:5.1f}/450 mm   水平包络 {wid:5.1f}/400 mm",
             (180, 200, 215)),
            (f"最小结构间隙 {mn:5.2f} mm   质心 r={math.hypot(com[0],com[1]):4.1f} mm   底座自转 {q.get(25,0):+6.1f}deg",
             (150, 190, 170)),
            ("橙=舵机 青=适配件/夹口 灰=结构件 米=手办   绿圈=台面 Ø236   红=450 mm 限高",
             (130, 150, 165)),
        ]
        frames_img.append(render_frame(q, cam, hud))
        if i % 30 == 0:
            print("frame", i, "/", n_out, flush=True)

    import subprocess
    tmp = os.path.join(MEDIA, "_frames")
    os.makedirs(tmp, exist_ok=True)
    for i, im in enumerate(frames_img):
        im.save(os.path.join(tmp, f"f{i:04d}.png"))
    mp4 = os.path.join(MEDIA, "mech-dance.mp4")
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(out_fps),
           "-i", os.path.join(tmp, "f%04d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p",
           "-crf", "20", mp4]
    subprocess.run(cmd, check=True)
    print("mp4 ->", mp4, os.path.getsize(mp4) // 1024, "KB")

    # GIF：12 fps，缩短到 24 s，缩放到 640 宽
    step = int(out_fps / gif_fps)
    gif_imgs = [frames_img[i].resize((640, 480), Image.LANCZOS) for i in range(0, len(frames_img), step)]
    gif = os.path.join(MEDIA, "mech-dance.gif")
    gif_imgs[0].save(gif, save_all=True, append_images=gif_imgs[1:], duration=int(1000 / gif_fps),
                     loop=0, optimize=True)
    print("gif ->", gif, os.path.getsize(gif) // 1024, "KB")

    # 静帧：4 张关键帧
    for name, k in (("pose-home", 0), ("pose-p02", int(0.28 * T)), ("pose-p06", int(0.55 * T)),
                    ("pose-p07", int(0.82 * T))):
        q = q_at(arr, slot_of, k)
        im = render_frame(q, cam, [("FD-R3 mech / " + name, (210, 225, 235))])
        im.save(os.path.join(MEDIA, name + ".png"))
    for f in os.listdir(tmp):
        os.remove(os.path.join(tmp, f))
    os.rmdir(tmp)


if __name__ == "__main__":
    main()
