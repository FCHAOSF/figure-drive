#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""FD-SK-F15 v0 实体展示图（等轴测、有体积与材质，非工程三视图）

figs/fig21-hero.svg      整机英雄图（引线标注）
figs/fig22-explode.svg   爆炸图（7 层 + 件号 + 对位虚线）
figs/fig23-clamp.svg     夹持特写（上臂夹爪 / 背架腰托）
figs/fig24-assembly.svg  装配序列 6 格
solid-viewer.html        离线交互页（拖动旋转 + 爆炸滑块）

几何单位 mm，z 向上；手办面朝 -y，立柱在 +y 侧。
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'figs')

# ------------------------------------------------------------------ 材质
MAT = {
    'alu':      '#c9cfd5',
    'alu_dark': '#8e969e',
    'steel':    '#aab3bb',
    'resin':    '#efe9dd',
    'resin2':   '#dcd3c2',
    'silicone': '#6f7b87',
    'servo':    '#39424c',
    'cap':      '#2f6fb0',
    'pcb':      '#2f7d4f',
    'skin':     '#f1d3be',
    'hair':     '#5b4437',
    'cloth':    '#f8f5f0',
    'navy':     '#31405c',
    'shoe':     '#3a3f47',
    'rubber':   '#4b525a',
    'table':    '#ebe7e0',
}
LIGHT = (0.36, -0.55, 0.75)


# ------------------------------------------------------------------ 向量 / 颜色
def _n(v):
    m = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2) or 1.0
    return (v[0] / m, v[1] / m, v[2] / m)


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cen(pts):
    n = len(pts)
    return (sum(p[0] for p in pts) / n, sum(p[1] for p in pts) / n, sum(p[2] for p in pts) / n)


def _rgb(h):
    h = h.lstrip('#')
    return (int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16))


def tint(h, k):
    r, g, b = _rgb(h)
    r, g, b = (min(255, int(r * k)), min(255, int(g * k)), min(255, int(b * k)))
    return '#%02x%02x%02x' % (r, g, b)


def shade(h, nrm):
    d = max(0.0, _dot(nrm, LIGHT))
    k = 0.60 + 0.44 * d + (0.05 if d > 0.9 else 0.0)
    return tint(h, k)


def esc(s):
    return str(s).replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')


# ------------------------------------------------------------------ 基本体
def _face(pts, center):
    n = _n(_cross(_sub(pts[1], pts[0]), _sub(pts[2], pts[0])))
    if _dot(n, _sub(_cen(pts), center)) < 0:
        n = (-n[0], -n[1], -n[2])
    return (list(pts), n)


def box(cx, cy, cz, sx, sy, sz, yaw=0.0):
    hx, hy, hz = sx / 2.0, sy / 2.0, sz / 2.0
    ca, sa = math.cos(yaw), math.sin(yaw)

    def P(dx, dy, dz):
        return (cx + dx * ca - dy * sa, cy + dx * sa + dy * ca, cz + dz)

    b = [P(-hx, -hy, -hz), P(hx, -hy, -hz), P(hx, hy, -hz), P(-hx, hy, -hz)]
    t = [P(-hx, -hy, hz), P(hx, -hy, hz), P(hx, hy, hz), P(-hx, hy, hz)]
    c = (cx, cy, cz)
    f = [_face([b[3], b[2], b[1], b[0]], c), _face([t[0], t[1], t[2], t[3]], c)]
    for i in range(4):
        j = (i + 1) % 4
        f.append(_face([b[i], b[j], t[j], t[i]], c))
    return f


def cyl(cx, cy, z0, r, h, axis='z', n=18, r2=None):
    """圆柱/圆台；axis='z' 起于 z0，'x'/'y' 时 cx/cy 为轴线位置，z0 为轴向起点坐标"""
    r2 = r if r2 is None else r2
    f = []
    ring = []
    for i in range(n):
        a = 2 * math.pi * i / n
        ca, sa = math.cos(a), math.sin(a)
        if axis == 'z':
            ring.append(((cx + r * ca, cy + r * sa, z0), (cx + r2 * ca, cy + r2 * sa, z0 + h)))
        elif axis == 'x':
            ring.append(((z0, cx + r * ca, cy + r * sa), (z0 + h, cx + r2 * ca, cy + r2 * sa)))
        else:
            ring.append(((cx + r * ca, z0, cy + r * sa), (cx + r2 * ca, z0 + h, cy + r2 * sa)))
    if axis == 'z':
        c = (cx, cy, z0 + h / 2.0)
    elif axis == 'x':
        c = (z0 + h / 2.0, cx, cy)
    else:
        c = (cx, z0 + h / 2.0, cy)
    for i in range(n):
        j = (i + 1) % n
        f.append(_face([ring[i][0], ring[j][0], ring[j][1], ring[i][1]], c))
    # 端面切成三角扇：避免整张大面在画家算法里盖住更近的小件
    if axis == 'z':
        cb, ct, nb, nt = (cx, cy, z0), (cx, cy, z0 + h), (0, 0, -1), (0, 0, 1)
    elif axis == 'x':
        cb, ct, nb, nt = (z0, cx, cy), (z0 + h, cx, cy), (-1, 0, 0), (1, 0, 0)
    else:
        cb, ct, nb, nt = (cx, z0, cy), (cx, z0 + h, cy), (0, -1, 0), (0, 1, 0)
    for i in range(n):
        j = (i + 1) % n
        f.append(([cb, ring[j][0], ring[i][0]], nb))
        f.append(([ct, ring[i][1], ring[j][1]], nt))
    return f


def ring(cx, cy, z0, ro, ri, h, n=24, skip=()):
    """环形件（胸环 / 夹爪）；skip 为要留缺口的段号"""
    f = []
    c = (cx, cy, z0 + h / 2.0)
    seg = []
    for i in range(n):
        a = 2 * math.pi * i / n
        seg.append(((cx + ro * math.cos(a), cy + ro * math.sin(a)), (cx + ri * math.cos(a), cy + ri * math.sin(a))))
    for i in range(n):
        if i in skip:
            continue
        j = (i + 1) % n
        o0, i0 = seg[i]
        o1, i1 = seg[j]
        f.append(_face([(o0[0], o0[1], z0), (o1[0], o1[1], z0), (o1[0], o1[1], z0 + h), (o0[0], o0[1], z0 + h)], c))
        f.append(_face([(i0[0], i0[1], z0), (i1[0], i1[1], z0), (i1[0], i1[1], z0 + h), (i0[0], i0[1], z0 + h)], c))
        f.append(_face([(o0[0], o0[1], z0 + h), (o1[0], o1[1], z0 + h), (i1[0], i1[1], z0 + h), (i0[0], i0[1], z0 + h)], c))
        f.append(_face([(o1[0], o1[1], z0), (o0[0], o0[1], z0), (i0[0], i0[1], z0), (i1[0], i1[1], z0)], c))
    return f


def sph(cx, cy, cz, r, n=16, m=10, keep=None):
    f = []
    c = (cx, cy, cz)
    for j in range(m):
        t0, t1 = math.pi * j / m, math.pi * (j + 1) / m
        for i in range(n):
            p0, p1 = 2 * math.pi * i / n, 2 * math.pi * (i + 1) / n
            pts = []
            for (t, p) in ((t0, p0), (t0, p1), (t1, p1), (t1, p0)):
                pts.append((cx + r * math.sin(t) * math.cos(p),
                            cy + r * math.sin(t) * math.sin(p),
                            cz + r * math.cos(t)))
            nn = _n(_sub(_cen(pts), c))
            if keep and not keep(nn):
                continue
            f.append((pts, nn))
    return f


def cone(cx, cy, z0, r0, r1, h, n=20):
    f = []
    c = (cx, cy, z0 + h / 2.0)
    bot, top = [], []
    for i in range(n):
        a = 2 * math.pi * i / n
        bot.append((cx + r0 * math.cos(a), cy + r0 * math.sin(a), z0))
        top.append((cx + r1 * math.cos(a), cy + r1 * math.sin(a), z0 + h))
    for i in range(n):
        j = (i + 1) % n
        f.append(_face([bot[i], bot[j], top[j], top[i]], c))
    for i in range(n):
        j = (i + 1) % n
        f.append(([(cx, cy, z0), bot[j], bot[i]], (0, 0, -1)))
        f.append(([(cx, cy, z0 + h), top[i], top[j]], (0, 0, 1)))
    return f


# ------------------------------------------------------------------ 相机
class Cam:
    def __init__(self, W, H, s, yaw=-35.0, pitch=22.0, tx=0.0, ty=0.0, tz=90.0, cx=None, cy=None):
        self.W, self.H, self.s = W, H, s
        self.yaw, self.pitch = math.radians(yaw), math.radians(pitch)
        self.cy_, self.sy_ = math.cos(self.yaw), math.sin(self.yaw)
        self.cp, self.sp = math.cos(self.pitch), math.sin(self.pitch)
        self.tx, self.ty, self.tz = tx, ty, tz
        self.cx = W / 2.0 if cx is None else cx
        self.cyy = H / 2.0 if cy is None else cy

    def at(self, p):
        x, y, z = p[0] - self.tx, p[1] - self.ty, p[2] - self.tz
        x1 = x * self.cy_ - y * self.sy_
        y1 = x * self.sy_ + y * self.cy_
        y2 = y1 * self.cp - z * self.sp
        z2 = y1 * self.sp + z * self.cp
        return (self.cx + x1 * self.s, self.cyy - z2 * self.s, y2)


# ------------------------------------------------------------------ 几何：整机
LAYERS = [
    (1, '底板 / 脚垫', 0.0),
    (2, '转台 / 底座舵机', 56.0),
    (3, '立柱 / 滑台', 150.0),
    (4, '背架 / 骨盆夹具', 290.0),
    (5, '胸环 / 肩桥', 400.0),
    (6, '肩 pod / 延长轴', 480.0),
    (7, '双臂 / 夹爪 / 手办', 600.0),
]
DZ = {n: d for n, _, d in LAYERS}


def cylx(y, z, x0, r, h, n=18, r2=None):
    """轴线沿 x：给定 y、z 与 x 起点"""
    return cyl(y, z, x0, r, h, axis='x', n=n, r2=r2)


def cyly(x, z, y0, r, h, n=18, r2=None):
    """轴线沿 y：给定 x、z 与 y 起点"""
    return cyl(x, z, y0, r, h, axis='y', n=n, r2=r2)


# 关键高度（mm）——桌面 z=0
Z_PLATE = (0.0, 16.0)          # 底板
Z_DECK = 34.0                  # 转台面上表面
Z_FOOT = 36.0                  # 手办足底（离台面 2 mm）
Z_SHO = 152.0                  # 肩 pitch 轴
Z_ELB = 128.0                  # 肘轴
Z_CLU = 141.0                  # 上臂夹持点
Z_CLF = 116.0                  # 前臂夹持点
Z_CHEST = 147.0                # 胸环中心
Z_WAIST = 126.0                # 背孔 / 腰托
X_ARM = 13.0                   # 手办手臂轴
X_POD = 42.0                   # 肩 pod 中心
Y_COL = 48.0                   # 立柱中心


def build():
    P = []

    def add(name, layer, mat, prims, note='', flat=False):
        faces = []
        for pr in prims:
            faces.extend(pr)
        P.append({'name': name, 'layer': layer, 'mat': mat, 'faces': faces,
                  'note': note, 'flat': flat})

    # ---------------- L1 底板 / 脚垫 / 配重
    add('底板 200×200', 1, 'alu_dark', [
        box(-62, 0, 10, 72, 196, 12),
        box(62, 0, 10, 72, 196, 12),
        box(0, -56, 10, 52, 84, 12),
        box(0, 56, 10, 52, 84, 12),
    ], '6061 阳极氧化，中间为舵机槽')
    for sx in (-1, 1):
        for sy in (-1, 1):
            add('脚垫 Ø18', 1, 'rubber', [cyl(sx * 88, sy * 88, 0, 10, 4)], '硅胶，防滑减振')
    add('配重 120 g', 1, 'steel', [box(0, 62, 14, 70, 40, 6)], '压在底板后段')

    # ---------------- L2 转台 / 底座舵机
    add('底座舵机 STS3215', 2, 'servo', [
        box(0, 0, 13, 48, 26, 26),
        box(0, -13.4, 13, 20, 1.8, 16),
        cyl(0, 0, 26, 7, 2, n=20),
    ], '直驱同轴，±140°')
    add('转台盘 Ø104', 2, 'alu', [
        cyl(0, 0, 26, 52, 8, n=40),
    ], '8 mm 厚，4×M4 接立柱', flat=True)

    # ---------------- L3 立柱 / 滑台
    add('立柱 2020', 3, 'alu', [
        box(0, Y_COL, 125, 20, 20, 182),
        box(-5, Y_COL - 10.3, 125, 3.4, 0.7, 178),
        box(5, Y_COL - 10.3, 125, 3.4, 0.7, 178),
        box(-10.3, Y_COL, 125, 0.7, 3.4, 178),
    ], '2020 铝型材，T 槽走线')
    add('滑台 P', 3, 'alu_dark', [
        box(0, Y_COL, 150, 34, 30, 24),
        box(0, Y_COL - 17, 150, 26, 4, 16),
        cyly(10, 150, Y_COL - 21, 3.5, 7, n=12),
    ], '升降 24 mm，手动锁紧')

    # ---------------- L4 背架 / 骨盆夹具
    add('背架 E0', 4, 'resin', [
        box(0, 22.5, 139, 44, 5, 86),
        box(-14, 31, 104, 8, 26, 10),
        box(14, 31, 104, 8, 26, 10),
        box(-14, 31, 174, 8, 26, 10),
        box(14, 31, 174, 8, 26, 10),
        box(0, 27, 190, 26, 14, 6),
    ], '光敏树脂，挂 B 板 4×M3')
    add('骨盆夹具 B 板', 4, 'resin2', [
        box(0, 20.5, 131, 46, 3, 46),
        box(0, 14, 108, 34, 9, 5),
    ], '46×46×3，贴背平面')
    add('腰托 V 鞍', 4, 'resin2', [
        box(-7.5, 12, 132, 7, 12, 24, yaw=math.radians(-12)),
        box(7.5, 12, 132, 7, 12, 24, yaw=math.radians(12)),
    ], '硅胶内衬，抗滚转')
    add('Ø3 背孔插头', 4, 'steel', [
        cyly(0, Z_WAIST, 6, 1.5, 13, n=12),
        cyly(0, Z_WAIST, 17, 4, 4, n=14),
    ], '8–15 N 保持力')

    # ---------------- L5 胸环 / 肩桥
    add('胸环 Ø36', 5, 'resin', [
        ring(0, 0, Z_CHEST - 5, 18, 12.5, 4, n=26),
        ring(0, 0, Z_CHEST - 1, 16.5, 12.5, 5, n=26),
        ring(0, 0, Z_CHEST + 4, 18, 12.5, 4, n=26),
        box(-19, 0, Z_CHEST, 5, 10, 16),
    ], '拉线 2:1，±22°')
    add('肩桥', 5, 'resin', [
        box(0, 17, Z_SHO - 5, 150, 12, 10),
        box(-48, 17, Z_SHO, 12, 18, 18),
        box(48, 17, Z_SHO, 12, 18, 18),
    ], '托住两个肩 pod，随胸环转')

    # ---------------- L6 肩 pod / 延长轴
    for sx, tag in ((-1, 'L'), (1, 'R')):
        add('肩 pod ' + tag, 6, 'resin', [
            box(sx * X_POD, 14, Z_SHO, 24, 28, 32),
            cylx(14, Z_SHO, sx * 23, 11, 6, n=18),
        ], '肩 pitch + abduct 两轴')
        add('肩舵机 ' + tag, 6, 'servo', [
            cylx(2, Z_SHO, sx * 21, 9.6, 10, n=16),
            cyl(sx * X_POD, 14, Z_SHO + 15, 8.8, 9, n=16),
        ], 'SCS0009 ×2')
        add('延长轴 Ø4', 6, 'steel', [
            cylx(0, Z_SHO, sx * 15, 2, 14, n=12),
        ], '双轴承，跨距 27 mm')
        add('轴承 683ZZ', 6, 'steel', [
            cylx(0, Z_SHO, sx * 20, 5, 4, n=16),
            cylx(0, Z_SHO, sx * 26, 5, 4, n=16),
        ], '两只，压住轴端')

    # ---------------- L7 双臂 / 夹爪 / 手办
    for sx, tag in ((-1, 'L'), (1, 'R')):
        add('上臂夹爪 ' + tag, 7, 'resin', [
            ring(sx * X_ARM, 0, Z_CLU - 7, 8.6, 4.8, 14, n=18, skip=(4, 5, 6)),
            box(sx * (X_ARM + 8), 0, Z_CLU, 8, 9, 9),
            box(sx * 19, 0, Z_CLU + 6, 6, 7, 12),
        ], '3 垫 120°，快换')
        for a in (90, 210, 330):
            rad = math.radians(a)
            add('硅胶垫 ' + tag, 7, 'silicone', [
                box(sx * X_ARM + 5.9 * math.cos(rad), 5.9 * math.sin(rad), Z_CLU,
                    3.2, 3.2, 11, yaw=-rad),
            ], 'Shore A35，4.8 N/片')
        add('肘支架 ' + tag, 7, 'resin', [
            box(sx * 40, 12, 134, 10, 20, 12),
            box(sx * 34, 2, Z_ELB, 12, 8, 8),
        ], '近肘安装')
        add('肘舵机 ' + tag, 7, 'servo', [
            cylx(0, Z_ELB, sx * 28, 9.6, 12, n=16),
            box(sx * 40, 0, Z_ELB, 14, 18, 16),
        ], 'SCS0009，串在肩轴上')
        add('肘延长轴 Ø4', 7, 'steel', [
            cylx(0, Z_ELB, sx * 15, 2, 13, n=12),
        ], '与肩同构')
        add('前臂夹 ' + tag, 7, 'resin', [
            ring(sx * X_ARM, 0, Z_CLF - 6, 7.4, 4.2, 12, n=16, skip=(4, 5)),
            box(sx * (X_ARM + 7), 0, Z_CLF, 7, 8, 8),
        ], '从动，仅随前臂摆')

    # 手办 F15（145 mm，悬吊 2 mm）——按身体部件拆开，便于特写与悬停
    add('手办 臂 L', 7, 'skin', [
        sph(-13, 0, Z_SHO, 4.0),
        cyl(-13, 0, Z_ELB, 3.9, Z_SHO - Z_ELB, n=14),
        sph(-13, 0, Z_ELB, 3.7),
        cyl(-13, 0, 108, 3.2, 20, n=14),
        sph(-13, 0, 107, 3.3),
    ], '上臂 Ø8 / 前臂 Ø7')
    add('手办 臂 R', 7, 'skin', [
        sph(13, 0, Z_SHO, 4.0),
        cyl(13, 0, Z_ELB, 3.9, Z_SHO - Z_ELB, n=14),
        sph(13, 0, Z_ELB, 3.7),
        cyl(13, 0, 108, 3.2, 20, n=14),
        sph(13, 0, 107, 3.3),
    ], '与左臂镜像')
    add('手办 躯干', 7, 'skin', [
        cyl(-6.5, 0, 42, 3.3, 64, n=14), cyl(6.5, 0, 42, 3.3, 64, n=14),
        cyl(0, 0, 150, 2.6, 12, n=14),
    ], '腿 + 颈')
    add('手办 鞋', 7, 'shoe', [
        box(-7, -1, 39, 15, 26, 6), box(7, -1, 39, 15, 26, 6),
    ], '鞋底离台 2 mm')
    add('手办 裙', 7, 'navy', [
        cone(0, 0, 104, 11.5, 17, 20, n=24),
    ], '裙（不夹持）')
    add('手办 上衣', 7, 'cloth', [
        cyl(0, 0, 122, 10.5, 30, n=20),
        cyl(0, 0, 148, 8, 6, n=18),
    ], '上衣')
    add('手办 头', 7, 'skin', [
        sph(0, 0, 170, 8.8, n=18, m=12),
        box(0, -3.5, 160, 4, 4, 5),
    ], '头部')
    add('手办 发', 7, 'hair', [
        sph(0, 0.6, 170.6, 9.3, n=18, m=12,
            keep=lambda n: (n[2] > 0.42 or n[1] > 0.3)),
        box(0, 7, 163, 12, 6, 15),
    ], '后脑发量（夹持避让）')
    return P


# ------------------------------------------------------------------ 绘图基件
class Svg:
    def __init__(self, w, h, bg='#ffffff'):
        self.w, self.h = w, h
        self.s = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" '
                  f'viewBox="0 0 {w} {h}" font-family="Noto Sans CJK SC, Source Han Sans SC, '
                  f'PingFang SC, Microsoft YaHei, sans-serif">']
        if bg:
            self.s.append(f'<rect width="{w}" height="{h}" fill="{bg}"/>')

    def add(self, x):
        self.s.append(x)

    def poly(self, pts, fill, stroke='none', sw=0.5, op=1.0, sop=1.0):
        d = ' '.join(f'{p[0]:.1f},{p[1]:.1f}' for p in pts)
        self.s.append(f'<polygon points="{d}" fill="{fill}" stroke="{stroke}" '
                      f'stroke-width="{sw}" fill-opacity="{op}" stroke-opacity="{sop}" '
                      f'stroke-linejoin="round"/>')

    def line(self, x1, y1, x2, y2, col='#333', w=1, dash=None, op=1):
        d = f' stroke-dasharray="{dash}"' if dash else ''
        self.s.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
                      f'stroke="{col}" stroke-width="{w}" stroke-opacity="{op}"{d}/>')

    def txt(self, x, y, t, size=10, col='#1d2630', anchor='start', weight='400', op=1):
        self.s.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{col}" '
                      f'text-anchor="{anchor}" font-weight="{weight}" fill-opacity="{op}">{esc(t)}</text>')

    def circle(self, x, y, r, fill, stroke='none', sw=1):
        self.s.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r}" fill="{fill}" '
                      f'stroke="{stroke}" stroke-width="{sw}"/>')

    def path(self, d, col, w=1, dash=None, fill='none'):
        ds = f' stroke-dasharray="{dash}"' if dash else ''
        self.s.append(f'<path d="{d}" fill="{fill}" stroke="{col}" stroke-width="{w}"{ds}/>')

    def save(self, path):
        self.s.append('</svg>')
        open(path, 'w', encoding='utf-8').write('\n'.join(self.s))


def draw_parts(p, cam, parts, explode=0.0, hide=(), alpha=1.0, edge=True, mat_override=None):
    buf = []
    for pt in parts:
        if pt['layer'] in hide:
            continue
        off = DZ.get(pt['layer'], 0.0) * explode
        base = mat_override or MAT[pt['mat']]
        for poly, nrm in pt['faces']:
            pp = [(v[0], v[1], v[2] + off) for v in poly]
            q = [cam.at(v) for v in pp]
            depth = sum(v[2] for v in q) / len(q)
            buf.append((depth, q, shade(base, nrm), pt.get('flat')))
    buf.sort(key=lambda t: -t[0])
    for depth, q, col, flat in buf:
        if flat:
            # 同色描边：盖住相邻三角面之间的抗锯齿白缝
            p.poly(q, col, col, 0.7, alpha)
        elif edge:
            p.poly(q, col, tint(col, 0.7), 0.45, alpha, 0.5)
        else:
            p.poly(q, col, 'none', 0, alpha)


def draw_table(p, cam, w=340, d=320, t=10):
    top = [(-w / 2, -d / 2, 0), (w / 2, -d / 2, 0), (w / 2, d / 2, 0), (-w / 2, d / 2, 0)]
    p.poly([cam.at(v) for v in top], '#f3f0ea', 'none')
    front = [(-w / 2, -d / 2, 0), (w / 2, -d / 2, 0), (w / 2, -d / 2, -t), (-w / 2, -d / 2, -t)]
    p.poly([cam.at(v) for v in front], '#ddd8cf', 'none')
    side = [(w / 2, -d / 2, 0), (w / 2, d / 2, 0), (w / 2, d / 2, -t), (w / 2, -d / 2, -t)]
    p.poly([cam.at(v) for v in side], '#e8e3da', 'none')
    side2 = [(-w / 2, -d / 2, 0), (-w / 2, d / 2, 0), (-w / 2, d / 2, -t), (-w / 2, -d / 2, -t)]
    p.poly([cam.at(v) for v in side2], '#e2ddd4', 'none')


def draw_shadow(p, cam, r=118, op=0.12, dx=0, dy=8):
    c = cam.at((dx, dy, 0))
    p.add(f'<ellipse cx="{c[0]:.1f}" cy="{c[1]:.1f}" rx="{r * cam.s:.1f}" '
          f'ry="{r * cam.s * 0.32:.1f}" fill="#2b3540" fill-opacity="{op}"/>')


def leader(p, cam, anchor, tx, ty, title, sub='', side='left', size=10):
    a = cam.at(anchor)
    ex = tx + (16 if side == 'left' else -16)
    p.line(a[0], a[1], ex, ty, '#94a0ac', 0.9)
    p.line(ex, ty, tx, ty, '#94a0ac', 0.9)
    p.circle(a[0], a[1], 2.2, '#c2500f', 'none')
    p.circle(ex, ty, 1.5, '#94a0ac', 'none')
    if side == 'left':
        p.txt(tx - 5, ty - 4, title, size, '#1d2630', 'end', '600')
        if sub:
            p.txt(tx - 5, ty + 9, sub, size - 2, '#7b8794', 'end')
    else:
        p.txt(tx + 5, ty - 4, title, size, '#1d2630', 'start', '600')
        if sub:
            p.txt(tx + 5, ty + 9, sub, size - 2, '#7b8794', 'start')


def auto_labels(p, cam, items, W, H, left=188, right=188, y0=196, gap=64):
    """按投影高度自动排布引线标签，尽量不交叉"""
    for side in ('left', 'right'):
        rows = sorted([it for it in items if it[0] == side], key=lambda it: cam.at(it[1])[1])
        y = y0
        for _, anchor, title, sub in rows:
            ay = cam.at(anchor)[1]
            y = max(y, ay - 26)
            y = min(y, H - 150)
            tx = left if side == 'left' else W - right
            leader(p, cam, anchor, tx, y, title, sub, side)
            y += gap


# ------------------------------------------------------------------ 图 21 英雄图
def fig_hero(parts):
    W, H = 1480, 1200
    p = Svg(W, H)
    cam = Cam(W, H, 3.55, yaw=-34, pitch=20, tz=106)
    p.txt(56, 60, '整机英雄图', 22, '#1d2630', 'start', '700')
    p.txt(56, 84, '等轴测 · 铝型材 / 光敏树脂 / 硅胶 / 舵机 四类材质 · 手办 145 mm 悬吊离台 2 mm',
          10.5, '#7b8794')
    draw_table(p, cam)
    draw_shadow(p, cam)
    draw_parts(p, cam, parts, explode=0.0)
    items = [
        ('left',  (-72, -62, 12), '底板 200×200', '6061 阳极氧化 + 配重 120 g'),
        ('left',  (-48, -20, 30), '转台 Ø104', '内置 STS3215，直驱 ±140°'),
        ('left',  (-20, -2, Z_CHEST), '腰转胸环 Ø36', '拉线 2:1 · ±22°'),
        ('left',  (-13, -11, Z_CLU), '上臂夹爪', '3 片硅胶垫 120° · 4.8 N/片'),
                ('right', (0, 58, 196), '2020 立柱', 'T 槽走线 · 滑台升降 24 mm'),
        ('right', (0, -10, 172), '手办 F15', '145 mm / 75 g，脚底离台 2 mm'),
        ('right', (0, 24, 180), '背架 E0', '光敏树脂，挂 B 板 4×M3'),
        ('right', (50, 26, Z_SHO + 8), '肩 pod ×2', '肩 pitch + abduct 各 1 只'),
        ('right', (24, 0, Z_SHO), '延长轴 Ø4', '双轴承，跨距 27 mm'),
        ('right', (34, 4, Z_ELB), '肘舵机', '近肘安装，配重抵消'),
    ]
    auto_labels(p, cam, items, W, H)
    p.txt(W - 56, H - 40, '只画结构与本体接触关系；线束、螺栓头按可读性省略', 9, '#9aa7b4', 'end')
    p.save(os.path.join(OUT, 'fig22-hero.svg'))




# ------------------------------------------------------------------ 件号
PNO = [
    ('P01', '底板 200×200', 1, (-78, -58, 12)),
    ('P02', '脚垫 Ø18 ×4', 1, (-88, 88, 3)),
    ('P03', '配重 120 g', 1, (0, 62, 18)),
    ('P04', '底座舵机 STS3215', 2, (0, -13, 24)),
    ('P05', '转台盘 Ø104', 2, (44, -22, 32)),
    ('P06', '立柱 2020', 3, (10, 58, 176)),
    ('P07', '滑台 P', 3, (17, 31, 152)),
    ('P08', '背架 E0', 4, (24, 23, 168)),
    ('P09', '骨盆夹具 B 板', 4, (-24, 21, 140)),
    ('P10', '腰托 V 鞍', 4, (16, 12, 128)),
    ('P11', 'Ø3 背孔插头', 4, (-8, 2, 126)),
    ('P12', '胸环 Ø36', 5, (-18, 0, 150)),
    ('P13', '肩桥', 5, (-62, 17, 152)),
    ('P14', '肩 pod ×2', 6, (-60, 12, 140)),
    ('P15', '肩舵机 ×4', 6, (-44, 0, 178)),
    ('P16', '延长轴 Ø4 + 轴承', 6, (-20, -8, 160)),
    ('P17', '上臂夹爪 + 硅胶垫', 7, (-13, -14, 134)),
    ('P18', '肘组（支架 + 舵机）', 7, (-50, 0, 122)),
    ('P19', '手办 F15', 7, (0, -6, 188)),
]


def fig_explode(parts):
    W, H = 1240, 1580
    p = Svg(W, H)
    cam = Cam(W, H, 1.86, yaw=-32, pitch=17, tz=390, cx=470, cy=H / 2 + 30)
    p.txt(56, 62, '爆炸图：7 层，从底板到手办', 21, '#1d2630', 'start', '700')
    p.txt(56, 86, '层间沿竖直方向拉开，虚线为对位基准；件号与 §11 的 BOM 对应', 10.5, '#7b8794')

    # 层基础高度
    zmin, zmax = {}, {}
    for pt in parts:
        zs = [v[2] for f in pt['faces'] for v in f[0]]
        zmin[pt['layer']] = min(zmin.get(pt['layer'], 1e9), min(zs))
        zmax[pt['layer']] = max(zmax.get(pt['layer'], -1e9), max(zs))
    top = max(DZ.values()) + zmax[7] + 40

    # 对位虚线（画在零件之前）
    for x in (-74, 74):
        a, b = cam.at((x, 0, 0)), cam.at((x, 0, top))
        p.line(a[0], a[1], b[0], b[1], '#c9d2da', 1, dash='6 8')

    draw_parts(p, cam, parts, explode=1.0)

    # 层标签（左侧，竖向导轨）
    rail = []
    for n, name, dz in LAYERS:
        z = zmax[n] + dz + 10
        a = cam.at((-104, 0, z))
        ly = max(a[1], 136)
        p.line(a[0], ly, a[0] + 26, ly, '#dbe3ea', 1)
        p.txt(84, ly + 4, 'L%d' % n, 9.5, '#c2500f', 'start', '700')
        p.txt(108, ly + 4, name, 9.5, '#1d2630', 'start', '600')
        rail.append(ly)
    if len(rail) > 1:
        p.line(84, rail[0], 84, rail[-1], '#dfe6ec', 1)
        for ly in rail:
            p.circle(84, ly, 2.2, '#c2500f', 'none')

    # 件号气泡
    for no, name, layer, anchor in PNO:
        q = cam.at((anchor[0], anchor[1], anchor[2] + DZ[layer]))
        p.circle(q[0], q[1], 10.5, '#ffffff', '#c2500f', 1.1)
        p.txt(q[0], q[1] + 3.6, no[1:], 9.5, '#c2500f', 'middle', '700')

    # 右侧件号表
    x0 = 900
    p.txt(x0, 150, '件号', 10, '#7b8794', 'start', '600')
    for i, (no, name, layer, _) in enumerate(PNO):
        y = 176 + i * 27
        p.txt(x0, y, no, 9.5, '#c2500f', 'start', '700')
        p.txt(x0 + 34, y, name, 9.5, '#1d2630')
        p.txt(x0 + 34, y + 12, 'L%d' % layer, 8, '#9aa7b4')
    p.txt(x0, 176 + len(PNO) * 27 + 12, 'L7 含手办时整机 1,271 g', 8.5, '#7b8794')
    p.save(os.path.join(OUT, 'fig23-explode.svg'))


# ------------------------------------------------------------------ 图 23 夹持特写
def arrow(p, x1, y1, x2, y2, col='#c2500f', w=1.7, head=7):
    p.line(x1, y1, x2, y2, col, w)
    ang = math.atan2(y2 - y1, x2 - x1)
    for s in (-1, 1):
        p.line(x2, y2, x2 - head * math.cos(ang + s * 0.42), y2 - head * math.sin(ang + s * 0.42), col, w)


def fig_clamp(parts):
    W, H = 1720, 900
    p = Svg(W, H)
    p.txt(56, 58, '夹持特写：夹爪咬上臂，背架托住背', 21, '#1d2630', 'start', '700')
    p.txt(56, 82, 'A 实物局部 · A′ 同一夹爪的俯视剖面 · B 背架 / B 板 / 腰托的闭合', 10.5, '#7b8794')
    p.line(660, 116, 660, 844, '#eef2f6', 1)
    p.line(1000, 116, 1000, 844, '#eef2f6', 1)

    # ---------------- A 实物局部
    keepA = {'上臂夹爪 L', '硅胶垫 L', '手办 臂 L', '延长轴 Ø4'}
    camA = Cam(W, H, 9.2, yaw=-34, pitch=16, tx=-17, ty=0, tz=145, cx=360, cy=470)
    draw_parts(p, camA, [x for x in parts if x['name'] in keepA])
    p.txt(360, 126, 'A　上臂夹爪（实物局部）', 12, '#1d2630', 'middle', '700')
    leader(p, camA, (-13, -6, Z_CLU), 60, 244, '夹爪壳体', '光敏树脂 2.4 壁厚', 'left', 9.5)
    leader(p, camA, (-21, 0, Z_CLU + 4), 60, 268 + 96, '压紧螺栓', 'M2.5，0.35 N·m', 'left', 9.5)
    leader(p, camA, (-24, 0, Z_SHO), 60, 620, '延长轴 Ø4', '双轴承，与肩同轴', 'left', 9.5)

    # ---------------- A′ 俯视剖面（2D）
    cx, cy, k = 828, 476, 12.0
    p.txt(828, 126, 'A′　俯视剖面（同一夹爪）', 12, '#1d2630', 'middle', '700')
    ro, ri, rm = 8.6 * k, 4.8 * k, 6.7 * k
    # 夹爪环（缺口朝右）
    a0, a1 = math.radians(38), math.radians(322)
    x0, y0 = cx + rm * math.cos(a0), cy + rm * math.sin(a0)
    x1, y1 = cx + rm * math.cos(a1), cy + rm * math.sin(a1)
    p.add(f'<path d="M{x0:.1f},{y0:.1f} A {rm:.1f},{rm:.1f} 0 1 1 {x1:.1f},{y1:.1f}" '
          f'fill="none" stroke="#ded6c7" stroke-width="{ro-ri:.1f}" stroke-linecap="butt"/>')
    p.add(f'<path d="M{x0:.1f},{y0:.1f} A {rm:.1f},{rm:.1f} 0 1 1 {x1:.1f},{y1:.1f}" '
          f'fill="none" stroke="#b9ad99" stroke-width="0.8"/>')
    # 上臂
    p.circle(cx, cy, 3.9 * k, '#f1d3be', '#d3b49e', 1)
    p.circle(cx, cy, 3.9 * k - 3, 'none', '#e6cbb8', 0.8)
    p.circle(cx, cy, 1.2, '#d3b49e', 'none')
    # 三片硅胶垫 + 压紧箭头
    for ang in (90, 210, 330):
        rad = math.radians(ang)
        px, py = cx + 6.4 * k * math.cos(rad), cy + 6.4 * k * math.sin(rad)
        p.circle(px, py, 2.0 * k, '#6f7b87', 'none')
        ax0, ay0 = cx + 5.2 * k * math.cos(rad), cy + 5.2 * k * math.sin(rad)
        ax1, ay1 = cx + 3.9 * k * math.cos(rad), cy + 3.9 * k * math.sin(rad)
        arrow(p, ax0, ay0, ax1, ay1)
    p.txt(cx, cy - 3.9 * k - 16, 'Ø8 上臂', 9, '#8a6a55', 'middle', '600')
    p.txt(cx - 8.6 * k - 16, cy + 2, '4.8 N ×3', 9.5, '#c2500f', 'end', '600')
    p.txt(cx - 8.6 * k - 16, cy + 16, '120° 均布', 8.5, '#7b8794', 'end')
    p.txt(cx, cy + 8.6 * k + 26, '夹爪环 Ø17.2 · 内壁 Ø9.6 · 间隙 0.3', 9, '#8b7f68', 'middle')
    p.txt(cx, cy + 8.6 * k + 44, '接触面 8×10 mm · 面压 0.075 MPa · μ0.9', 9, '#5b6a78', 'middle')

    # ---------------- B 背架
    keepB = {'背架 E0', '骨盆夹具 B 板', '腰托 V 鞍', 'Ø3 背孔插头',
             '手办 躯干', '手办 裙', '手办 上衣'}
    camB = Cam(W, H, 5.2, yaw=96, pitch=11, tx=0, ty=10, tz=126, cx=1360, cy=470)
    subB = [x for x in parts if x['name'] in keepB]
    draw_parts(p, camB, [x for x in subB if x['name'] != '背架 E0'])
    draw_parts(p, camB, [x for x in subB if x['name'] == '背架 E0'], alpha=0.42)
    p.txt(1360, 126, 'B　背架 / B 板 / 腰托（侧视，E0 半透明）', 12, '#1d2630', 'middle', '700')
    q1, q2 = camB.at((0, 8, 133)), camB.at((0, 8, 121))
    arrow(p, q1[0], q1[1], q2[0], q2[1], '#2f6fb0')
    p.txt(q1[0] + 10, q1[1] - 8, '0.74 N', 9, '#2f6fb0', 'start', '600')
    for sx in (-1, 1):
        q1 = camB.at((sx * 18, 9, 132))
        q2 = camB.at((sx * 8, 8, 132))
        arrow(p, q1[0], q1[1], q2[0], q2[1])
    leader(p, camB, (0, 21, 166), 1450, 250, 'B 板贴合面', '0.104 MPa（9.6×）', 'right', 9.5)
    leader(p, camB, (0, 4, 126), 1450, 372, 'Ø3 插头', '8–15 N（86.8×）', 'right', 9.5)
    leader(p, camB, (-8, 12, 132), 1450, 494, '腰托 V 鞍', '2×4.8 N，抗滚转', 'right', 9.5)
    leader(p, camB, (0, 30, 106), 1450, 616, '背架 E0', '4×M3 挂在 B 板背面', 'right', 9.5)
    p.txt(1450, 700, '躯干 yaw 反力矩 24 mN·m 经腰托闭合，', 9, '#7b8794')
    p.txt(1450, 716, '容量 60.5 mN·m（2.5×）。', 9, '#7b8794')
    p.save(os.path.join(OUT, 'fig24-clamp.svg'))


# ------------------------------------------------------------------ 图 24 装配序列
def fig_assembly(parts):
    W, H = 1400, 1120
    p = Svg(W, H)
    p.txt(56, 58, '装配序列：从空底板到手办挂上', 21, '#1d2630', 'start', '700')
    p.txt(56, 82, '每格只显示已装好的层；快换在 L2（夹具↔机器）与 L1（手办↔夹具）两级完成', 10.5, '#7b8794')
    steps = [
        (1, '底板落台，四只脚垫找平，配重压住后段'),
        (2, '转台盘与 STS3215 对插，4×M4 上紧'),
        (3, '2020 立柱入转台，滑台停在行程中位'),
        (4, '背架 E0 挂 B 板 4×M3，腰托贴腰线'),
        (5, '胸环抱胸廓，肩桥两端接 pod 座'),
        (6, 'pod 对销，夹爪咬上臂，手办挂背孔'),
    ]
    cols, rows = 3, 2
    cw, chh = 450, 470
    for i, (n, cap) in enumerate(steps):
        col, row = i % cols, i // cols
        ox = 70 + col * cw
        oy = 130 + row * chh
        hide = set(range(n + 1, 8))
        cam = Cam(W, H, 1.42, yaw=-34, pitch=20, tz=112, cx=ox + cw / 2 - 18, cy=oy + 188)
        p.add(f'<rect x="{ox}" y="{oy}" width="{cw-30}" height="{chh-78}" rx="10" '
              f'fill="#fafbfc" stroke="#eef2f6"/>')
        draw_parts(p, cam, parts, hide=hide)
        p.circle(ox + 26, oy + 26, 13, '#c2500f', 'none')
        p.txt(ox + 26, oy + 31, str(n), 13, '#ffffff', 'middle', '700')
        p.txt(ox + 18, oy + chh - 40, cap, 9.5, '#43505c')
    p.save(os.path.join(OUT, 'fig25-assembly.svg'))


# ------------------------------------------------------------------ 交互页
HTML = r'''<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>FD-SK-F15 实体模型 · 拖动旋转</title>
<style>
  :root { --ink:#1d2630; --grey:#7b8794; --acc:#c2500f; }
  * { box-sizing: border-box; }
  body { margin:0; background:#fff; color:var(--ink);
         font-family:"Noto Sans CJK SC","Source Han Sans SC","PingFang SC","Microsoft YaHei",sans-serif; }
  header { padding:22px 28px 10px; }
  h1 { margin:0; font-size:19px; letter-spacing:.2px; }
  .sub { margin-top:6px; font-size:11.5px; color:var(--grey); }
  #stage { position:relative; }
  canvas { display:block; width:100%; height:calc(100vh - 210px); min-height:520px; cursor:grab; }
  canvas.drag { cursor:grabbing; }
  #bar { display:flex; align-items:center; gap:18px; padding:10px 28px 18px; flex-wrap:wrap; }
  #bar label { font-size:12px; color:var(--grey); }
  input[type=range] { width:190px; accent-color:var(--acc); }
  button { font:inherit; font-size:12px; padding:6px 12px; border:1px solid #d8dfe6;
           background:#fff; color:var(--ink); border-radius:6px; cursor:pointer; }
  button:hover { border-color:var(--acc); color:var(--acc); }
  #hint { font-size:11.5px; color:#9aa7b4; }
  #tip { position:absolute; pointer-events:none; background:#fff; border:1px solid #e3e9ee;
         border-radius:8px; padding:8px 10px; font-size:12px; box-shadow:0 6px 20px rgba(30,45,60,.10);
         opacity:0; transition:opacity .12s; white-space:nowrap; }
  #tip b { font-size:12.5px; }
  #tip .k { color:#9aa7b4; }
</style>
</head>
<body>
<header>
  <h1>FD-SK-F15 v0 · 实体模型</h1>
  <div class="sub">拖动旋转 · 滚轮缩放 · 滑块爆炸 · 悬停看件名（纯 canvas，无外部依赖，可离线打开）</div>
</header>
<div id="stage">
  <canvas id="cv"></canvas>
  <div id="tip"></div>
</div>
<div id="bar">
  <label for="ex">爆炸 <span id="exv">0%</span></label>
  <input id="ex" type="range" min="0" max="100" value="0">
  <button id="btn">切换爆炸</button>
  <button id="reset">复位视角</button>
  <span id="hint">左键拖动 = 转视角；滚轮 = 缩放</span>
</div>
<script>
const DATA = __DATA__;
const cv = document.getElementById('cv'), ctx = cv.getContext('2d');
const tip = document.getElementById('tip');
const Q = new URLSearchParams(location.search);
let yaw = +(Q.get('yaw') || -0.60), pitch = +(Q.get('pitch') || 0.34), zoom = 1;
let ex = Math.max(0, Math.min(1, +(Q.get('ex') || 0) / 100)), hover = -1, drag = null;
let SB = [];   // 每件屏幕包围盒
let W = 0, H = 0, DPR = Math.min(2, window.devicePixelRatio || 1);

function resize(){
  W = cv.clientWidth; H = cv.clientHeight;
  cv.width = W * DPR; cv.height = H * DPR;
  ctx.setTransform(DPR, 0, 0, DPR, 0, 0);
  draw();
}
window.addEventListener('resize', resize);

function shade(hex, nx, ny, nz){
  const d = Math.max(0, nx*0.36 + ny*-0.55 + nz*0.75);
  let k = 0.60 + 0.44*d + (d > 0.9 ? 0.05 : 0);
  const r = parseInt(hex.slice(1,3),16), g = parseInt(hex.slice(3,5),16), b = parseInt(hex.slice(5,7),16);
  return 'rgb(' + Math.min(255, r*k|0) + ',' + Math.min(255, g*k|0) + ',' + Math.min(255, b*k|0) + ')';
}

function draw(){
  ctx.clearRect(0,0,W,H);
  const s = Math.min(W/300, H/240) * zoom / (1 + 2.35*ex);
  const cx = W*0.5, cy = H*0.53;
  const cyw = Math.cos(yaw), syw = Math.sin(yaw);
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const tz = 96 + ex*300, ty = 6;
  const proj = (x,y,z) => {
    y -= ty; z -= tz;
    const x1 = x*cyw - y*syw, y1 = x*syw + y*cyw;
    const y2 = y1*cp - z*sp, z2 = y1*sp + z*cp;
    return [cx + x1*s, cy - z2*s, y2];
  };
  const faces = [];
  SB = [];
  for (const p of DATA.parts){
    const off = ex * DATA.dz[p.l-1];
    const lx = ex * (p.l - 1) * 15;
    let bx0 = 1e9, by0 = 1e9, bx1 = -1e9, by1 = -1e9;
    for (const f of p.f){
      const n = f.length;
      const pts = []; let d = 0;
      for (let i = 3; i < n; i += 3){
        const q = proj(f[i] + lx, f[i+1], f[i+2] + off);
        pts.push(q); d += q[2];
        if (q[0] < bx0) bx0 = q[0]; if (q[0] > bx1) bx1 = q[0];
        if (q[1] < by0) by0 = q[1]; if (q[1] > by1) by1 = q[1];
      }
      faces.push({d: d/pts.length, pts, c: p.c, p: p.i});
    }
    SB[p.i] = [bx0, by0, bx1, by1];
  }
  faces.sort((a,b)=> b.d - a.d);
  for (const f of faces){
    ctx.beginPath();
    ctx.moveTo(f.pts[0][0], f.pts[0][1]);
    for (let i=1;i<f.pts.length;i++) ctx.lineTo(f.pts[i][0], f.pts[i][1]);
    ctx.closePath();
    ctx.fillStyle = f.c;
    ctx.fill();
    ctx.strokeStyle = f.p === hover ? '#c2500f' : 'rgba(38,52,66,.20)';
    ctx.lineWidth = f.p === hover ? 1.2 : 0.55;
    ctx.stroke();
  }
}

function hitTest(mx, my){
  // 从后往前找最小包围盒命中（近似）
  let best = -1, area = 1e9;
  for (const p of DATA.parts){
    const b = p.b;
    const q = projB(b);
    if (mx >= q[0] && mx <= q[2] && my >= q[1] && my <= q[3]){
      const a = (q[2]-q[0])*(q[3]-q[1]);
      if (a < area){ area = a; best = p.i; }
    }
  }
  return best;
}

function hitTest(mx, my){
  let best = -1, area = 1e9;
  for (const p of DATA.parts){
    const b = SB[p.i];
    if (!b) continue;
    if (mx >= b[0] && mx <= b[2] && my >= b[1] && my <= b[3]){
      const a = (b[2]-b[0]) * (b[3]-b[1]);
      if (a < area){ area = a; best = p.i; }
    }
  }
  return best;
}

function bind(){
  cv.addEventListener('pointerdown', e=>{ drag = {x:e.clientX, y:e.clientY, yaw, pitch}; cv.classList.add('drag'); });
  window.addEventListener('pointerup', ()=>{ drag = null; cv.classList.remove('drag'); });
  window.addEventListener('pointermove', e=>{
    if (drag){
      yaw = drag.yaw + (e.clientX - drag.x) * 0.008;
      pitch = Math.max(-0.15, Math.min(1.25, drag.pitch + (e.clientY - drag.y) * 0.006));
      draw(); return;
    }
    const r = cv.getBoundingClientRect();
    const id = hitTest(e.clientX - r.left, e.clientY - r.top);
    if (id !== hover){ hover = id; draw(); }
    if (id >= 0){
      const p = DATA.parts[id];
      tip.innerHTML = '<b>' + p.n + '</b><br><span class="k">层</span> L' + p.l + '　<span class="k">件</span> ' + p.id;
      tip.style.opacity = 1;
      tip.style.left = Math.min(e.clientX - r.left + 18, W - 190) + 'px';
      tip.style.top = Math.max(e.clientY - r.top - 54, 6) + 'px';
    } else tip.style.opacity = 0;
  });
  cv.addEventListener('wheel', e=>{
    e.preventDefault();
    zoom = Math.max(0.6, Math.min(2.6, zoom * (e.deltaY > 0 ? 0.93 : 1.07)));
    draw();
  }, {passive:false});
  const exEl = document.getElementById('ex'), exv = document.getElementById('exv');
  exEl.value = ex*100; exv.textContent = Math.round(ex*100) + '%';
  exEl.addEventListener('input', ()=>{ ex = exEl.value/100; exv.textContent = exEl.value + '%'; draw(); });
  document.getElementById('btn').addEventListener('click', ()=>{
    ex = ex > 0.5 ? 0 : 1; exEl.value = ex*100; exv.textContent = (ex*100) + '%'; draw();
  });
  document.getElementById('reset').addEventListener('click', ()=>{
    yaw = -0.60; pitch = 0.34; zoom = 1; ex = 0;
    exEl.value = 0; exv.textContent = '0%'; draw();
  });
}
bind(); resize();
</script>
</body>
</html>
'''


def build_viewer(parts):
    NO2 = {name: no for no, name, _, _ in PNO}
    for extra in ('手办 臂 L', '手办 臂 R', '手办 躯干', '手办 鞋', '手办 裙', '手办 上衣', '手办 头', '手办 发', '硅胶垫 L', '硅胶垫 R'):
        NO2[extra] = 'P19'
    layer_dz = [d for _, _, d in LAYERS]
    data = {'dz': layer_dz, 'parts': []}
    for i, pt in enumerate(parts):
        fs = []
        for poly, nrm in pt['faces']:
            flat = [round(v, 1) for p3 in poly for v in p3]
            fs.append([round(nrm[0], 3), round(nrm[1], 3), round(nrm[2], 3)] + flat)
        xs = [v[0] for f in pt['faces'] for v in f[0]]
        ys = [v[1] for f in pt['faces'] for v in f[0]]
        zs = [v[2] for f in pt['faces'] for v in f[0]]
        data['parts'].append({
            'i': i, 'n': pt['name'], 'l': pt['layer'], 'id': NO2.get(pt['name'], '—'),
            'c': MAT[pt['mat']],
            'b': [min(xs), min(ys), min(zs), max(xs), max(ys), max(zs)],
            'f': fs,
        })
    js = __import__('json').dumps(data, ensure_ascii=False, separators=(',', ':'))
    html = HTML.replace('__DATA__', js)
    open(os.path.join(HERE, 'solid-viewer.html'), 'w', encoding='utf-8').write(html)
    return len(js)


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    parts = build()
    fig_hero(parts)
    fig_explode(parts)
    fig_clamp(parts)
    fig_assembly(parts)
    n = build_viewer(parts)
    print('parts', len(parts), 'faces', sum(len(x['faces']) for x in parts), 'json', n)
