"""SIM-M r3 · 轻量正交投影渲染器（画家算法），静图与动画共用。"""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle
from . import config as C

matplotlib.rcParams['font.sans-serif'] = ['Noto Sans CJK SC', 'DejaVu Sans']
matplotlib.rcParams['axes.unicode_minus'] = False


class Cam:
    def __init__(self, yaw=-35.0, pitch=16.0, scale=1000.0, center=(0, 0, 0.20)):
        th, ph = np.radians(yaw), np.radians(pitch)
        self.r = np.array([np.cos(th), -np.sin(th), 0.0])
        self.up = np.array([-np.sin(ph) * np.sin(th), -np.sin(ph) * np.cos(th), np.cos(ph)])
        self.u = np.array([np.cos(ph) * np.sin(th), np.cos(ph) * np.cos(th), np.sin(ph)])
        self.scale, self.center = scale, np.asarray(center, float)

    def proj(self, pts):
        p = np.atleast_2d(pts) - self.center
        return np.column_stack([p @ self.r * self.scale, p @ self.up * self.scale]), p @ self.u


class Scene:
    def __init__(self, ax, cam):
        self.ax, self.cam, self.items = ax, cam, []

    def add(self, depth_pts, draw):
        self.items.append((float(np.mean(self.cam.proj(depth_pts)[1])), len(self.items), draw))

    def flush(self):
        for _, _, d in sorted(self.items, key=lambda t: (t[0], t[1])):
            d()
        self.items = []


def _shade(hexcol, k):
    h = hexcol.lstrip('#')
    r, g, b = (int(h[i:i + 2], 16) for i in (0, 2, 4))
    f = lambda v: int(np.clip(v * k, 0, 255))
    return f'#{f(r):02x}{f(g):02x}{f(b):02x}'


def _poly(ax, xy, fc, ec, lw):
    def d():
        ax.add_patch(Polygon(xy, closed=True, facecolor=fc, edgecolor=ec, linewidth=lw,
                             joinstyle='round', zorder=1))
    return d


def box(scene, center, half, R=np.eye(3), fc='#cfd8dc', ec='#546e7a', lw=0.5):
    c, h = np.asarray(center, float), np.asarray(half, float)
    cr = np.array([[sx * h[0], sy * h[1], sz * h[2]]
                   for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    W = cr @ np.asarray(R).T + c
    faces = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    norms = [np.array([0., 0, -1]), np.array([0., 0, 1]), np.array([0., -1, 0]),
             np.array([0., 1, 0]), np.array([-1., 0, 0]), np.array([1., 0, 0])]
    vis = [(np.mean(scene.cam.proj(W[list(f)])[1]), fi) for fi, f in enumerate(faces)
           if (np.asarray(R) @ norms[fi]) @ scene.cam.u > 0.02]
    for k, (dv, fi) in enumerate(sorted(vis)):
        f = faces[fi]
        scene.add(W[list(f)], _poly(scene.ax, scene.cam.proj(W[list(f)])[0],
                                    _shade(fc, 0.86 + 0.05 * k), ec, lw))


def disc(scene, center, r, thick, R=np.eye(3), n=36, fc='#b0bec5', ec='#546e7a'):
    c = np.asarray(center, float)
    ang = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = np.column_stack([np.cos(ang) * r, np.sin(ang) * r, np.zeros(n)]) @ np.asarray(R).T + c
    top = ring + (np.asarray(R) @ np.array([0, 0, thick / 2]))
    bot = ring + (np.asarray(R) @ np.array([0, 0, -thick / 2]))
    scene.add(top, _poly(scene.ax, scene.cam.proj(top)[0], fc, ec, 0.6))
    for i in range(n):
        j = (i + 1) % n
        quad = np.array([top[i], top[j], bot[j], bot[i]])
        if (quad.mean(axis=0) - c)[:2] @ scene.cam.u[:2] > 0.02:
            scene.add(quad, _poly(scene.ax, scene.cam.proj(quad)[0], _shade(fc, 0.9), ec, 0.4))


def capsule(scene, p0, p1, r, color, alpha=1.0, z=2, ec='none'):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    scr, _ = scene.cam.proj(np.vstack([p0, p1]))
    lw = max(0.7, 2 * r * scene.cam.scale * 72 / 100.0)

    def d():
        scene.ax.plot(scr[:, 0], scr[:, 1], color=color, lw=lw, alpha=alpha,
                      solid_capstyle='round', zorder=z)
    scene.add(np.vstack([p0, p1]), d)


def ball(scene, p, r, color, z=3, ec='none'):
    p = np.asarray(p, float)
    scr, _ = scene.cam.proj(p)
    def d():
        scene.ax.add_patch(Circle((scr[0, 0], scr[0, 1]), r * scene.cam.scale, facecolor=color,
                                  edgecolor=ec, linewidth=0.5, zorder=z))
    scene.add(p.reshape(1, 3), d)


def ground(scene, size=0.30, color='#dfe5ea', z0=-C.Z_TABLE):
    for i in range(-6, 7):
        a = i * size / 6
        for seg in (([a, -size, z0], [a, size, z0]), ([-size, a, z0], [size, a, z0])):
            scr, _ = scene.cam.proj(np.array([seg[0], seg[1]]))
            scene.ax.plot(scr[:, 0], scr[:, 1], color=color, lw=0.4, zorder=0)


FIG_C, FIG_E = '#b7c5d0', '#5d7280'
EXO_C, EXO_E = '#e8963a', '#7d4300'
FRM_C, FRM_E = '#c9d4db', '#4e6472'
SRV_C = '#2f3d45'
CAB_C = '#7f8c8d'


def draw_machine(scene, sc, show_com=True):
    P, g = sc['P'], sc['geom']
    Rb = sc['R_base']
    ground(scene)
    box(scene, [0, 0, -C.Z_TABLE + C.BASE_H / 2], [C.BASE_W / 2, C.BASE_W / 2, C.BASE_H / 2],
        fc='#eef1f3', ec='#93a4ae')
    z0, z1 = -C.Z_TABLE + C.BASE_H, -C.TT_T
    box(scene, [0, 0, (z0 + z1) / 2], [0.048, 0.048, (z1 - z0) / 2], fc='#cfd8dc', ec='#7a8b95')
    disc(scene, [0, 0, -C.TT_T / 2], C.TT_D / 2, C.TT_T, R=Rb, fc='#aebcc4', ec='#546e7a')
    box(scene, [0, 0, 0.001], [C.TT_D / 2 * 0.99, C.TT_D / 2 * 0.99, 0.0012], R=Rb,
        fc='#f2f5f7', ec='#c7d2d9', lw=0.3)
    # 立柱 / 电控舱（随自转）
    box(scene, Rb @ np.array([0, C.COLUMN_Y, C.COLUMN_TOP / 2]),
        [C.COLUMN_W / 2, C.COLUMN_W / 2, C.COLUMN_TOP / 2], R=Rb, fc=FRM_C, ec=FRM_E)
    box(scene, Rb @ np.array([0, (C.EB_Y0 + C.EB_Y1) / 2, (C.EB_Z0 + C.EB_Z1) / 2]),
        [C.EB_X, (C.EB_Y0 - C.EB_Y1) / 2, (C.EB_Z1 - C.EB_Z0) / 2], R=Rb, fc='#8d9aa3', ec='#3f5560')

    # 手办
    capsule(scene, P['pelvis'], P['waist'], 0.050 * g['H'] / 0.2 * 0.24, FIG_C)
    capsule(scene, P['waist'], P['shoulder_c'], g['r_torso'], FIG_C)
    capsule(scene, P['shoulder_c'], P['neck'], g['r_torso'] * 0.55, FIG_C)
    ball(scene, P['head_c'], g['r_head'], FIG_C, 3, FIG_E)
    for s in 'LR':
        capsule(scene, P['sh_' + s], P['el_' + s], g['r_uarm'], FIG_C)
        capsule(scene, P['el_' + s], P['wr_' + s], g['r_farm'], FIG_C)
        capsule(scene, P['wr_' + s], P['hd_' + s], g['r_farm'] * 0.9, FIG_C)
        capsule(scene, P['hip_' + s], P['kn_' + s], g['r_thigh'], FIG_C)
        capsule(scene, P['kn_' + s], P['an_' + s], g['r_shank'], FIG_C)
        capsule(scene, P['heel_' + s], P['toe_' + s], g['foot_w'], FIG_C)

    caps = sc.get('caps')
    if caps is None:
        from .kinematics import capsules
        caps = capsules(sc)
    for k, v in caps.items():
        p0, p1, r = v[0], v[1], v[2]
        if k.startswith('cab_'):
            capsule(scene, p0, p1, r, CAB_C, z=1)
        elif k.startswith('ex_pad'):
            capsule(scene, p0, p1, r, '#5d4037', z=4)
        elif k.startswith('ex_hd'):
            ball(scene, p0, r, EXO_C, 4)
        elif k.startswith('ex_column') or k.startswith('ex_ebox'):
            continue
        elif k.startswith('ex_brk') or k.startswith('ex_thorax'):
            capsule(scene, p0, p1, r, FRM_C, z=3)
        else:
            servo_box(scene, p0, p1, r)
    if show_com and 'com' in sc:
        com = sc['com']
        scr, _ = scene.cam.proj(np.array([[com[0], com[1], com[2]]]))
        scene.ax.plot([scr[0, 0]], [scr[0, 1]], marker='o', ms=4, color='#c62828', zorder=9)


def servo_box(scene, p0, p1, r, fc=SRV_C, ec='#141c21'):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    a = p1 - p0
    L = np.linalg.norm(a)
    if L < 1e-9:
        ball(scene, p0, r, fc, 4, ec)
        return
    a = a / L
    t = np.cross(a, np.array([0, 0, 1.0]))
    if np.linalg.norm(t) < 0.3:
        t = np.cross(a, np.array([1.0, 0, 0]))
    t /= np.linalg.norm(t)
    n = np.cross(a, t)
    box(scene, (p0 + p1) / 2, [r * 1.15, r * 1.15, L / 2 + r * 0.6],
        R=np.column_stack([t, n, a]), fc=fc, ec=ec, lw=0.35)


def style_axes(ax, xlim=(-235, 235), ylim=(-215, 235)):
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_aspect('equal')
    ax.axis('off')
