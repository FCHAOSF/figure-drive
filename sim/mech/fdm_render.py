#!/usr/bin/env python3
"""fdm_render —— 轻量 3D 渲染（画家算法 + 简单光照），给动画与静帧用。

只画"箱体 + 球"，足够表达外骨骼结构、包络与干涉关系。
"""
import math
import numpy as np

import fdm_params as P
import fdm_model as M
import fdm_check as C
from fdm_geom import OBB


def _hex2rgb(h):
    h = h.lstrip("#")
    return np.array([int(h[i:i + 2], 16) for i in (0, 2, 4)], float)


class Cam:
    def __init__(self, az=-28.0, el=14.0, dist=760.0, target=(0, -10, 96), fov=420.0):
        a = math.radians(az)
        e = math.radians(el)
        self.eye = np.array([math.sin(a) * math.cos(e), -math.cos(a) * math.cos(e), math.sin(e)]) * dist
        self.eye = self.eye + np.array(target, float)
        self.t = np.array(target, float)
        f = self.t - self.eye
        f /= np.linalg.norm(f)
        up = np.array([0, 0, 1.0])
        r = np.cross(f, up)
        r /= np.linalg.norm(r)
        u = np.cross(r, f)
        self.R = np.stack([r, u, f])
        self.fov = fov

    def proj(self, pts, W, H):
        p = (np.asarray(pts, float) - self.eye) @ self.R.T
        z = np.maximum(p[:, 2], 1.0)
        x = W / 2 + p[:, 0] / z * self.fov
        y = H / 2 - p[:, 1] / z * self.fov
        return np.stack([x, y], axis=1), p[:, 2]


LIGHT = np.array([-0.45, -0.55, 0.7])
LIGHT /= np.linalg.norm(LIGHT)


def _shade(base, n):
    l = max(0.0, float(abs(np.dot(n, LIGHT))))
    k = 0.42 + 0.62 * l
    c = np.clip(base * k, 0, 255)
    return tuple(int(v) for v in c)


def box_faces(obb, W, H, cam):
    V = obb.corners()
    idx = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    P2, z = cam.proj(V, W, H)
    cn = np.array([obb.R[:, i] * obb.h[i] for i in range(3)])
    base = _hex2rgb(obb.color)
    out = []
    for f in idx:
        n = np.cross(V[f[1]] - V[f[0]], V[f[2]] - V[f[0]])
        ln = np.linalg.norm(n)
        if ln < 1e-9:
            continue
        n /= ln
        c = V[list(f)].mean(0)
        if np.dot(n, cam.eye - c) <= 0:
            continue
        out.append({"poly": [tuple(P2[i]) for i in f], "z": float(z[list(f)].mean()),
                    "fill": _shade(base, n), "edge": tuple(int(v * 0.55) for v in _shade(base, n))})
    return out


def sphere_disc(s, W, H, cam):
    p2, z = cam.proj([s.c], W, H)
    r = s.r * cam.fov / max(z[0], 1.0)
    if r < 0.4:
        return None
    n = (s.c - cam.eye)
    n /= max(np.linalg.norm(n), 1e-9)
    return {"circle": (float(p2[0][0]), float(p2[0][1]), float(r)), "z": float(z[0]),
            "fill": _shade(_hex2rgb(s.color if s.color else "#cccccc"), n)}


def build_scene(q, mask=25, fig=None, base_yaw=None):
    parts, figs, frames, pts = C.scene(q, mask, fig, base_yaw)
    return parts, figs, frames, pts


def draw(im_draw, items, W, H):
    items.sort(key=lambda d: -d["z"])
    for it in items:
        if "poly" in it:
            im_draw.polygon(it["poly"], fill=it["fill"], outline=it["edge"])
        else:
            x, y, r = it["circle"]
            im_draw.ellipse([x - r, y - r, x + r, y + r], fill=it["fill"],
                            outline=tuple(int(v * 0.75) for v in it["fill"]))


def disc_item(c, r, z, color, cam, W, H, n=40):
    th = np.linspace(0, 2 * math.pi, n)
    pts = np.stack([c[0] + r * np.cos(th), c[1] + r * np.sin(th), np.full(n, z)], axis=1)
    p2, zz = cam.proj(pts, W, H)
    return {"poly": [tuple(p) for p in p2], "z": float(zz.mean()) + 0.5,
            "fill": _shade(_hex2rgb(color), np.array([0, 0, 1.0])),
            "edge": (120, 130, 140)}


def frame_items(q, cam, W, H, mask=25, fig=None, show_fig=True):
    parts, figs, frames, pts = build_scene(q, mask, fig)
    items = []
    for o in parts:
        if o.name == "平台盘":
            items.append(disc_item([o.c[0], o.c[1]], o.h[0], o.c[2] + o.h[2],
                                   o.color, cam, W, H))
            continue
        if o.name == "转台盘":
            items.append(disc_item([o.c[0], o.c[1]], o.h[0], o.c[2] + o.h[2],
                                   o.color, cam, W, H))
            continue
        items += box_faces(o, W, H, cam)
    if show_fig:
        for s in figs:
            s.color = "#c9a98d" if ("foot" in s.name or "hand" in s.name) else "#efe0cf"
            d = sphere_disc(s, W, H, cam)
            if d:
                items.append(d)
    return items, parts, figs, frames, pts


def overlay(draw, W, H, q, parts, pts, txt=None, env=True):
    """画包络框 400×400、台面圆、坐标轴、HUD。"""
    if env:
        # 桌面 400×400 与台面 Ø236
        y0 = H - 26
        for (cx, cy, w, h, col) in [(W / 2, y0, 400 * 0.30, 44, (90, 160, 120)),
                                    (W / 2, y0, 236 * 0.30, 26, (110, 190, 140))]:
            pass
    if txt:
        y = 8
        for line, col in txt:
            draw.text((8, y), line, fill=col)
            y += 13
