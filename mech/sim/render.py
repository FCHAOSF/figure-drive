"""SIM-M · 轻量正交投影渲染器（画家算法），供静态出图与动画共用。"""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle
from . import config as C

matplotlib.rcParams['font.sans-serif'] = ['Noto Sans CJK SC', 'Noto Sans CJK JP', 'DejaVu Sans']
matplotlib.rcParams['axes.unicode_minus'] = False


class Cam:
    """方位角 azimuth（0=正对 +y 即手办正面）、仰角 elev。正交投影，u 指向相机。"""

    def __init__(self, yaw=-35.0, pitch=18.0, scale=1000.0, center=(0, 0, 0.20)):
        th, ph = np.radians(yaw), np.radians(pitch)
        self.r = np.array([np.cos(th), -np.sin(th), 0.0])
        self.up = np.array([-np.sin(ph) * np.sin(th), -np.sin(ph) * np.cos(th), np.cos(ph)])
        self.u = np.array([np.cos(ph) * np.sin(th), np.cos(ph) * np.cos(th), np.sin(ph)])
        self.scale = scale
        self.center = np.asarray(center, float)

    def proj(self, pts):
        p = np.atleast_2d(pts) - self.center
        return np.column_stack([p @ self.r * self.scale, p @ self.up * self.scale]), p @ self.u


class Scene:
    """收集图元 -> 按深度排序 -> 绘制。"""

    def __init__(self, ax, cam):
        self.ax, self.cam, self.items = ax, cam, []

    def add(self, depth_pts, draw, zorder_bias=0.0):
        d = float(np.mean(self.cam.proj(depth_pts)[1]))
        self.items.append((d, len(self.items), draw))

    def flush(self):
        for d, _, draw in sorted(self.items, key=lambda t: (t[0], t[1])):
            draw()
        self.items = []


def box(scene, center, half, R=np.eye(3), fc='#cfd8dc', ec='#546e7a', lw=0.6, shade=True):
    c, h = np.asarray(center, float), np.asarray(half, float)
    corners = np.array([[sx * h[0], sy * h[1], sz * h[2]]
                        for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    W = corners @ R.T + c
    faces = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4),
             (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    norms = [np.array([0., 0, -1]), np.array([0., 0, 1]), np.array([0., -1, 0]),
             np.array([0., 1, 0]), np.array([-1., 0, 0]), np.array([1., 0, 0])]
    scr, dep = scene.cam.proj(W)
    vis = [(np.mean(dep[list(f)]), fi) for fi, f in enumerate(faces)
           if (R @ norms[fi]) @ scene.cam.u > 0.02]
    for k, (dv, fi) in enumerate(sorted(vis)):
        f = faces[fi]
        col = fc if not shade else _shade(fc, 0.86 + 0.06 * k)
        scene.add(W[list(f)], _mk_poly(scene.ax, scr[list(f)], col, ec, lw))


def _mk_poly(ax, xy, fc, ec, lw):
    def d():
        ax.add_patch(Polygon(xy, closed=True, facecolor=fc, edgecolor=ec,
                             linewidth=lw, joinstyle='round', zorder=1))
    return d


def disc(scene, center, r, thick, R=np.eye(3), n=28, fc='#b0bec5', ec='#546e7a'):
    c = np.asarray(center, float)
    ang = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = np.column_stack([np.cos(ang) * r, np.sin(ang) * r, np.zeros(n)]) @ R.T + c
    top = ring + (R @ np.array([0, 0, thick / 2]))
    bot = ring + (R @ np.array([0, 0, -thick / 2]))
    scr, dep = scene.cam.proj(top)
    scene.add(top, _mk_poly(scene.ax, scr, fc, ec, 0.6))
    for i in range(n):
        j = (i + 1) % n
        quad = np.array([top[i], top[j], bot[j], bot[i]])
        m = quad.mean(axis=0)
        out = m - c
        out[2] = 0
        if out @ scene.cam.u > 0.02:
            s2, d2 = scene.cam.proj(quad)
            scene.add(quad, _mk_poly(scene.ax, s2, _shade(fc, 0.9), ec, 0.4))


def _shade(hexcol, k):
    hexcol = hexcol.lstrip('#')
    r, g, b = (int(hexcol[i:i + 2], 16) for i in (0, 2, 4))
    f = lambda v: int(np.clip(v * k, 0, 255))
    return f'#{f(r):02x}{f(g):02x}{f(b):02x}'


def capsule(scene, p0, p1, r, color, ec='none', alpha=1.0, z=2):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    scr, dep = scene.cam.proj(np.vstack([p0, p1]))
    lw = max(0.6, 2 * r * scene.cam.scale * 72 / 100.0)

    def d():
        scene.ax.plot(scr[:, 0], scr[:, 1], color=color, lw=lw, alpha=alpha,
                      solid_capstyle='round', zorder=z)
    scene.add(np.vstack([p0, p1]), d)


def ball(scene, p, r, color, ec='none', alpha=1.0, z=3):
    p = np.asarray(p, float)
    scr, _ = scene.cam.proj(p)
    rad = r * scene.cam.scale

    def d():
        scene.ax.add_patch(Circle((scr[0, 0], scr[0, 1]), rad, facecolor=color,
                                  edgecolor=ec, linewidth=0.5, alpha=alpha, zorder=z))
    scene.add(p.reshape(1, 3), d)


def ground(scene, size=0.30, z=0.0, color='#d9dee3'):
    n = 6
    for i in range(-n, n + 1):
        a = i * size / n
        for seg in (([a, -size, z], [a, size, z]), ([-size, a, z], [size, a, z])):
            p0, p1 = np.array(seg[0]), np.array(seg[1])
            scr, _ = scene.cam.proj(np.vstack([p0, p1]))
            scene.ax.plot(scr[:, 0], scr[:, 1], color=color, lw=0.5, zorder=0)


# ------------------------------------------------------------------ 整机
FIG_C = '#b0bec5'
FIG_E = '#607d8b'
EXO_C = '#f0a030'
EXO_E = '#8a4b00'
FRAME_C = '#cfd8dc'
FRAME_E = '#546e7a'
SERVO_C = '#37474f'


def draw_machine(scene, sc, show_col=True, highlight=None):
    P, g = sc['P'], sc['geom']
    zt = C.Z_TABLE

    # 桌面
    ground(scene, 0.30, 0.0)
    # 固定底盘
    box(scene, [0, 0, C.BASE_H / 2], [C.BASE_W / 2, C.BASE_W / 2, C.BASE_H / 2],
        fc='#eceff1', ec='#90a4ae')
    # 转台座（底座与转台盘之间的立柱座）
    zped0, zped1 = C.BASE_H, C.Z_TABLE - C.TURNTABLE_T
    box(scene, [0, 0, (zped0 + zped1) / 2], [0.050, 0.050, (zped1 - zped0) / 2],
        fc='#cfd8dc', ec='#78909c')
    # 转台盘（Ø200 圆盘）
    rb = sc['R_base']
    disc(scene, [0, 0, zt - C.TURNTABLE_T / 2], C.TURNTABLE_D / 2, C.TURNTABLE_T,
         R=rb, fc='#aebcc4', ec='#546e7a')
    # 立柱
    cmid = (np.asarray(P['col_base']) + np.asarray(P['col_top'])) / 2
    hz = (P['col_top'][2] - P['col_base'][2]) / 2
    box(scene, cmid, [C.COLUMN_W / 2, C.COLUMN_W / 2, hz], R=rb, fc=FRAME_C, ec=FRAME_E)
    # 电控舱
    box(scene, P['ebox_c'], [C.EBOX_X, (C.EBOX_Y0 - C.EBOX_Y1) / 2, (C.EBOX_Z1 - C.EBOX_Z0) / 2],
        R=rb, fc='#8d9aa3', ec='#455a64')

    # 手办：腿（被动、随台转）+ 躯干 + 头 + 双臂
    hip = np.array([0, 0, zt + 0.53 * g['H']])
    for sx in (-1, 1):
        p_top = hip + rb @ np.array([sx * 0.032, 0, 0])
        p_bot = np.array([0, 0, zt]) + rb @ np.array([sx * 0.034, 0.004, 0.012])
        capsule(scene, p_top, p_bot, 0.030 * g['H'], FIG_C, FIG_E)
        box(scene, p_bot + np.array([0, 0.008, 0]), [0.012, 0.026, 0.007], R=rb,
            fc=FIG_C, ec=FIG_E, lw=0.4)
    ball(scene, hip, 0.055 * g['H'], FIG_C, FIG_E)
    capsule(scene, P['waist'], P['shoulder_c'], g['r_torso'], FIG_C, FIG_E)
    capsule(scene, P['shoulder_c'], P['neck'], g['r_torso'] * 0.55, FIG_C, FIG_E)
    ball(scene, P['head_c'], g['r_head'], FIG_C, FIG_E)
    for s in 'LR':
        capsule(scene, P[f'sh_{s}'], P[f'el_{s}'], g['r_arm'], FIG_C, FIG_E)
        capsule(scene, P[f'el_{s}'], P[f'wr_{s}'], g['r_fore'], FIG_C, FIG_E)
        capsule(scene, P[f'wr_{s}'], P[f'hand_{s}'], g['r_fore'] * 0.85, FIG_C, FIG_E)

    # 外骨骼
    caps = sc.get('caps')
    if caps is None:
        from .kinematics import capsules
        caps = capsules(sc)
    for k, v in caps.items():
        if not k.startswith('ex_'):
            continue
        p0, p1, r = v[0], v[1], v[2]
        if k.startswith('ex_sh') or k.startswith('ex_el') or k.startswith('ex_wr'):
            servo_box(scene, p0, p1, r)
        elif k.startswith('ex_hd'):
            ball(scene, p0, r, EXO_C, EXO_E, z=4)
        elif k.startswith('ex_column') or k.startswith('ex_ebox'):
            continue
        else:
            col = '#a1887f' if k.startswith('ex_yoke') else FRAME_C
            capsule(scene, p0, p1, r, col, z=3)

    # 重心投影
    if show_col and 'com' in sc:
        com = sc['com']
        p = np.array([com[0], com[1], 0.001])
        scr, _ = scene.cam.proj(p.reshape(1, 3))
        scene.ax.plot([scr[0, 0]], [scr[0, 1]], marker='+', ms=9, mew=2,
                      color='#c62828', zorder=9)
        scr2, _ = scene.cam.proj(np.array([[com[0], com[1], com[2]]]))
        scene.ax.plot([scr2[0, 0]], [scr2[0, 1]], marker='o', ms=4,
                      color='#c62828', zorder=9)


def servo_box(scene, p0, p1, r, fc=SERVO_C, ec='#1c2529'):
    """把沿轴摆放的舵机画成 2r x 2r x (len+2r) 的方盒。"""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    a = p1 - p0
    L = np.linalg.norm(a)
    if L < 1e-9:
        return
    a = a / L
    t = np.cross(a, np.array([0, 0, 1.0]))
    if np.linalg.norm(t) < 0.3:
        t = np.cross(a, np.array([1.0, 0, 0]))
    t /= np.linalg.norm(t)
    n = np.cross(a, t)
    R = np.column_stack([t, n, a])
    box(scene, (p0 + p1) / 2, [r, r, L / 2 + r * 0.5], R=R, fc=fc, ec=ec, lw=0.4)


def style_axes(ax, xlim=(-250, 250), ylim=(-240, 270)):
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_aspect('equal')
    ax.axis('off')
