#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""FD-SKEL-F15 v0 示意图（插画风格，非工程三视图）
figs/fig2-clamp.svg   夹持载荷路径（放大）
figs/fig3-drive-map.svg  驱动总图：10 只舵机 → 传动 → 夹爪 → 关节
figs/fig4..12-*.svg   9 个体侧自由度逐张
figs/fig13-base-yaw.svg  底座自转
joint-explorer.html   交互动图
"""
import os
import math

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'figs')

BG = '#ffffff'
INK = '#1d2630'
GREY = '#8c9aa8'
SIL = '#ccd6e0'
SILF = '#e6ebf0'
ORG = '#a35a20'
ORGH = '#f0a13a'
BRZ = '#b5651d'
BLU = '#2f6ea8'
GRN = '#2e8b57'
RED = '#c0392b'


def esc(s):
    return str(s).replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')


class P:
    def __init__(self, w, h):
        self.w, self.h, self.s = w, h, []

    def add(self, x):
        self.s.append(x)

    def rect(self, x, y, w, h, fill='none', stroke='none', sw=1, rx=0, op=1, dash=None):
        d = f' stroke-dasharray="{dash}"' if dash else ''
        self.add(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{rx}" fill="{fill}" '
                 f'stroke="{stroke}" stroke-width="{sw}" opacity="{op}"{d}/>')

    def line(self, x1, y1, x2, y2, stroke=INK, sw=1, dash=None, cap='round', op=1):
        d = f' stroke-dasharray="{dash}"' if dash else ''
        self.add(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{stroke}" '
                 f'stroke-width="{sw}" stroke-linecap="{cap}" opacity="{op}"{d}/>')

    def circle(self, cx, cy, r, fill='none', stroke='none', sw=1, op=1, dash=None):
        d = f' stroke-dasharray="{dash}"' if dash else ''
        self.add(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r:.1f}" fill="{fill}" stroke="{stroke}" '
                 f'stroke-width="{sw}" opacity="{op}"{d}/>')

    def path(self, d, fill='none', stroke=INK, sw=1, op=1, dash=None):
        da = f' stroke-dasharray="{dash}"' if dash else ''
        self.add(f'<path d="{d}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}" opacity="{op}" '
                 f'stroke-linecap="round" stroke-linejoin="round"{da}/>')

    def poly(self, pts, fill='none', stroke=INK, sw=1, op=1, dash=None):
        self.path('M' + ' L'.join(f'{x:.1f},{y:.1f}' for x, y in pts) + ' Z', fill, stroke, sw, op, dash)

    def txt(self, x, y, s, size=13, fill=INK, anchor='start', weight='400', op=1):
        self.add(f'<text x="{x:.1f}" y="{y:.1f}" font-family="sans-serif" font-size="{size}" fill="{fill}" '
                 f'text-anchor="{anchor}" font-weight="{weight}" opacity="{op}">{esc(s)}</text>')

    def arrow(self, x1, y1, x2, y2, stroke=INK, sw=1.6, dash=None, size=7, op=1):
        a = math.atan2(y2 - y1, x2 - x1)
        self.line(x1, y1, x2 - size * 0.8 * math.cos(a), y2 - size * 0.8 * math.sin(a), stroke, sw, dash, op=op)
        p1 = (x2 - size * math.cos(a - 0.42), y2 - size * math.sin(a - 0.42))
        p2 = (x2 - size * math.cos(a + 0.42), y2 - size * math.sin(a + 0.42))
        self.poly([(x2, y2), p1, p2], stroke, stroke, 1, op)

    def arc(self, cx, cy, r, a0, a1, stroke=INK, sw=1.4, dash=None, op=1, sweep=1):
        x0, y0 = cx + r * math.cos(a0), cy + r * math.sin(a0)
        x1, y1 = cx + r * math.cos(a1), cy + r * math.sin(a1)
        span = abs(a1 - a0)
        laf = 1 if span > math.pi else 0
        d = f' stroke-dasharray="{dash}"' if dash else ''
        self.add(f'<path d="M{x0:.1f},{y0:.1f} A{r:.1f},{r:.1f} 0 {laf} {sweep} {x1:.1f},{y1:.1f}" fill="none" '
                 f'stroke="{stroke}" stroke-width="{sw}" opacity="{op}"{d}/>')

    def arrow_arc(self, cx, cy, r, a0, a1, stroke=ORGH, sw=2.6, size=9, sweep=1):
        self.arc(cx, cy, r, a0, a1, stroke, sw, sweep=sweep)
        x1, y1 = cx + r * math.cos(a1), cy + r * math.sin(a1)
        tang = a1 + (math.pi / 2 if sweep else -math.pi / 2)
        p1 = (x1 - size * math.cos(tang - 0.5), y1 - size * math.sin(tang - 0.5))
        p2 = (x1 - size * math.cos(tang + 0.5), y1 - size * math.sin(tang + 0.5))
        self.poly([(x1, y1), p1, p2], stroke, stroke, 1)

    def svg(self):
        return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.w}" height="{self.h}" '
                f'viewBox="0 0 {self.w} {self.h}"><rect width="{self.w}" height="{self.h}" fill="{BG}"/>'
                + ''.join(self.s) + '</svg>')

    def save(self, name):
        with open(os.path.join(OUT, name), 'w', encoding='utf-8') as f:
            f.write(self.svg())
        print('  ', name)


class F:
    """mm → px：y 向右（前），z 向上"""
    def __init__(self, cx, cy, k):
        self.cx, self.cy, self.k = cx, cy, k

    def __call__(self, y, z):
        return (self.cx + y * self.k, self.cy - z * self.k)


# ---------------------------------------------------------------- 手办（半透明插画）
def doll_side(p, F, pose=None, ghost=False, hl=None):
    q = dict(sh=0, el=0, head=0)
    if pose:
        q.update(pose)
    body = SILF if ghost else SIL
    op = 0.5 if ghost else 0.62
    st = '#b3bfcb' if ghost else '#9fadbc'
    k, cy = F.k, F.cy

    def pt(y, z):
        return F(y, z)

    # 头发 + 头
    hx, hy = pt(-0.5, 135)
    p.circle(hx, hy + 1.5 * k, 10.4 * k, fill=body, stroke=st, sw=1, op=op)
    p.circle(hx, hy - 0.5 * k, 8.6 * k, fill='#dfe6ee' if ghost else '#d7dfe8', stroke=st, sw=0.8, op=op)
    # 颈
    p.rect(hx - 2 * k, hy + 7 * k, 4 * k, 5 * k, fill=body, stroke='none', op=op)
    # 躯干（肩宽 15、腰 7）
    p.path(f'M{pt(-7.5,126)[0]:.1f},{pt(-7.5,126)[1]:.1f} L{pt(7.5,126)[0]:.1f},{pt(7.5,126)[1]:.1f} '
           f'L{pt(8,112)[0]:.1f},{pt(8,112)[1]:.1f} L{pt(6,72)[0]:.1f},{pt(6,72)[1]:.1f} '
           f'L{pt(-6,72)[0]:.1f},{pt(-6,72)[1]:.1f} L{pt(-8,112)[0]:.1f},{pt(-8,112)[1]:.1f} Z',
           body, st, 1, op)
    # 裙（遮髋）
    p.path(f'M{pt(-6,72)[0]:.1f},{pt(-6,72)[1]:.1f} L{pt(6,72)[0]:.1f},{pt(6,72)[1]:.1f} '
           f'L{pt(11,52)[0]:.1f},{pt(11,52)[1]:.1f} L{pt(-11,52)[0]:.1f},{pt(-11,52)[1]:.1f} Z',
           body, st, 1, op)
    # 腿
    for dy in (-3.4, 3.4):
        p.path(f'M{pt(dy,53)[0]:.1f},{pt(dy,53)[1]:.1f} L{pt(dy*1.05,30)[0]:.1f},{pt(dy*1.05,30)[1]:.1f} '
               f'L{pt(dy*1.1,8)[0]:.1f},{pt(dy*1.1,8)[1]:.1f}', 'none', body, 5.2 * k * 0.34, op)
    # 手臂
    th = math.radians(q['sh'])
    sx, sy = pt(0, 119)
    ex = sx + 27 * k * math.sin(th)
    ey = sy + 27 * k * math.cos(th)
    a2 = th + math.radians(q['el'])
    wx = ex + 21 * k * math.sin(a2)
    wy = ey + 21 * k * math.cos(a2)
    cU = ORGH if hl == 'upper' else body
    cF = ORGH if hl == 'fore' else body
    oU = 0.92 if hl == 'upper' else op
    oF = 0.92 if hl == 'fore' else op
    p.line(sx, sy, ex, ey, cU, 5.6 * k * 0.34, op=oU)
    p.line(ex, ey, wx, wy, cF, 4.8 * k * 0.34, op=oF)
    p.circle(ex, ey, 2.4 * k * 0.34 + 2, fill='#e8a07c', stroke='none', op=0.9)
    p.circle(wx, wy, 2.8 * k * 0.34 + 2, fill='#e8a07c', stroke='none', op=0.9)
    return dict(sh=(sx, sy), el=(ex, ey), wr=(wx, wy))


def doll_front(p, F, pose=None, ghost=False, hl=None):
    q = dict(roll=8, el=8)
    if pose:
        q.update(pose)
    body = SILF if ghost else SIL
    op = 0.5 if ghost else 0.62
    st = '#b3bfcb' if ghost else '#9fadbc'
    k = F.k
    p.circle(*F(0, 135), 9.6 * k, fill=body, stroke=st, sw=1, op=op)
    p.path(f'M{F(-7.5,126)[0]:.1f},{F(-7.5,126)[1]:.1f} L{F(7.5,126)[0]:.1f},{F(7.5,126)[1]:.1f} '
           f'L{F(8.5,105)[0]:.1f},{F(8.5,105)[1]:.1f} L{F(6,72)[0]:.1f},{F(6,72)[1]:.1f} '
           f'L{F(-6,72)[0]:.1f},{F(-6,72)[1]:.1f} L{F(-8.5,105)[0]:.1f},{F(-8.5,105)[1]:.1f} Z', body, st, 1, op)
    p.path(f'M{F(-6,72)[0]:.1f},{F(-6,72)[1]:.1f} L{F(6,72)[0]:.1f},{F(6,72)[1]:.1f} '
           f'L{F(12,52)[0]:.1f},{F(12,52)[1]:.1f} L{F(-12,52)[0]:.1f},{F(-12,52)[1]:.1f} Z', body, st, 1, op)
    for dx in (-3.4, 3.4):
        p.line(*F(dx, 53), *F(dx * 1.1, 8), body, 5.2 * k * 0.34, op=op)
    for sgn in (-1, 1):
        r = math.radians(q['roll'])
        sx, sy = F(sgn * 15, 119)
        ex = sx + sgn * 27 * k * math.sin(r)
        ey = sy + 27 * k * math.cos(r)
        a2 = r + math.radians(q['el'])
        wx = ex + sgn * 21 * k * math.sin(a2)
        wy = ey + 21 * k * math.cos(a2)
        p.line(sx, sy, ex, ey, body, 5.6 * k * 0.34, op=op)
        p.line(ex, ey, wx, wy, body, 4.8 * k * 0.34, op=op)


def doll_top(p, F, ghost=False, yaw=0):
    body = SILF if ghost else SIL
    op = 0.5 if ghost else 0.62
    k = F.k

    def g(rot=0):
        p.add(f'<g transform="rotate({rot} {F(0,0)[0]:.1f} {F(0,0)[1]:.1f})" opacity="{op}">')
        p.rect(F(-8, 9)[0], F(-8, 9)[1], 16 * k, 22 * k, fill=body, stroke='#9fadbc', sw=1, rx=3)
        p.circle(*F(0, 1), 9 * k, fill=body, stroke='#9fadbc', sw=1)
        p.poly([F(-2.6, 10), F(2.6, 10), F(0, 13.4)], fill='#c9a18a', stroke='none', op=0.95)
        p.add('</g>')
    g(yaw)


def servo(p, x, y, sz=22, hl=False, label=None, ang=0):
    c = ORGH if hl else ORG
    p.rect(x - sz / 2, y - sz / 2, sz, sz, fill=c, stroke='#5c3312', sw=1.3, rx=3, op=0.97)
    p.rect(x - sz * 0.26, y - sz * 0.26, sz * 0.52, sz * 0.52, fill='#fff8ee', stroke='none', rx=1.5, op=0.9)
    p.circle(x, y, sz * 0.16, fill='#2b2b2b', stroke='#fff', sw=1)
    if label:
        p.txt(x, y + sz / 2 + 13, label, 9.5, '#7a4a12', 'middle')


def clamp(p, x, y, ang, span=26, hl=False, label=None, ldx=0, ldy=0):
    c = ORGH if hl else BRZ
    nx, ny = -math.sin(ang), math.cos(ang)
    for s in (-1, 1):
        cx, cy = x + nx * s * span * 0.5, y + ny * s * span * 0.5
        p.rect(cx - 4, cy - 4, 8, 8, fill=c, stroke='#5c3312', sw=1, rx=2, op=0.97)
    p.line(x - nx * span * 0.5, y - ny * span * 0.5, x + nx * span * 0.5, y + ny * span * 0.5, c, 2.4)
    if label:
        p.txt(x + ldx, y + ldy, label, 10, c, 'middle')


def strip(p, y, items, active=-1, x0=40, bw=158, gap=22):
    for i, it in enumerate(items):
        x = x0 + i * (bw + gap)
        on = (i == active) or active < 0
        p.rect(x, y, bw, 42, fill='#fff6e8' if on else '#f5f7f9', stroke=ORGH if on else '#d5dde5',
               sw=1.6 if on else 1, rx=5)
        p.txt(x + bw / 2, y + 18, it[0], 11.5, '#7a4a12' if on else '#5b6a78', 'middle', '700')
        p.txt(x + bw / 2, y + 33, it[1], 9.5, '#93a0ad', 'middle')
        if i < len(items) - 1:
            p.arrow(x + bw + 4, y + 21, x + bw + gap - 4, y + 21, '#b4bfca', 1.6, size=6)


def head_title(p, t, sub, w=760):
    p.txt(28, 34, t, 17, INK, weight='700')
    p.txt(28, 55, sub, 11.5, '#5b6a78')


# ================================================================ 图 2 夹持
def fig_clamp():
    p = P(760, 480)
    head_title(p, '夹持：夹哪一段、力怎么走',
               '以右臂为例（左侧镜像）。手办半透明，机构实色；夹爪只夹上臂中段 Ø8。')
    F = F_(340, 450, 2.5)
    doll_side(p, F, pose=dict(sh=40, el=28), hl='upper')
    sx, sy = F(0, 119)
    th = math.radians(40)
    ax = sx + 13.5 * F.k * math.sin(th)
    ay = sy + 13.5 * F.k * math.cos(th)
    clamp(p, ax, ay, th + math.pi / 2, span=30, hl=True, label='上臂夹', ldx=60, ldy=0)
    p.circle(sx, sy, 4.5, fill='#d05c5c', stroke='#8c2f2f', sw=1)
    p.txt(sx - 14, sy - 30, '手办肩关节', 9.5, '#8c2f2f', 'end')
    nx, ny = -math.sin(th + math.pi / 2), math.cos(th + math.pi / 2)
    for s in (-1, 1):
        p.arrow(ax + nx * s * 34, ay + ny * s * 34, ax + nx * s * 16, ay + ny * s * 16, RED, 1.8, size=6)
    p.txt(ax + 26, ay + 62, '4.8 N × 2 片', 9.5, RED, 'start')
    p.arrow_arc(sx, sy, 46, math.radians(-155), math.radians(-45), ORGH, 2.4, 8)
    p.txt(sx - 56, sy + 74, '27 mN·m', 10, '#a35a20', 'end')
    # 背架 / 立柱
    p.rect(F(-30, 122)[0], F(-30, 122)[1], 14 * F.k, 64, fill='#eef2f6', stroke='#c3ccd6', sw=1, rx=4)
    p.txt(F(-26, 122)[0] + 4, F(-26, 122)[1] - 5, 'E0 背架', 9.5, GREY)
    p.rect(F(-58, 130)[0], F(-58, 130)[1], 32, 330, fill='#f4f7fa', stroke='#dde4ea', sw=1, rx=4)
    p.txt(F(-58, 130)[0] + 5, F(-58, 130)[1] - 5, '立柱', 9.5, GREY)
    p.line(F(-26, 90)[0] - 10, F(-26, 90)[1], F(-58, 90)[0] + 32, F(-58, 90)[1], '#c3ccd6', 5)
    # 右栏
    x0 = 556
    p.rect(x0 - 12, 86, 196, 300, fill='#f8fafc', stroke='#e2e8ee', sw=1, rx=8)
    p.txt(x0, 108, '力怎么走', 12, INK, weight='600')
    seq = [('舵机', 'SCS0009 出轴'), ('延长轴', 'Ø4 × 双轴承'), ('夹爪', '硅胶 4.8 N/片'), ('上臂', 'Ø8 塑料'), ('手办肩', '只受 27 mN·m')]
    for i, (a, b) in enumerate(seq):
        y = 132 + i * 46
        p.circle(x0 + 9, y, 7, fill=ORGH if i < 3 else '#cfd8e2', stroke='none')
        p.txt(x0 + 9, y + 3.5, str(i + 1), 9, '#fff', 'middle', '700')
        p.txt(x0 + 24, y - 2, a, 11.5, INK, weight='600')
        p.txt(x0 + 24, y + 13, b, 10, GREY)
        if i < 4:
            p.line(x0 + 9, y + 7, x0 + 9, y + 39, '#cfd8e2', 1.4)
    p.txt(x0, 372, '外骨骼自重不进这条链；', 10.5, '#5b6a78')
    p.txt(x0, 390, '手办自重 0.74 N 走 Ø3 背孔，', 10.5, '#5b6a78')
    p.txt(x0, 408, '也不经过任何夹爪。', 10.5, '#5b6a78')
    p.save('fig2-clamp.svg')


F_ = F


# ================================================================ 图 3 驱动总图
def fig_drive_map():
    p = P(900, 700)
    p.txt(28, 34, '驱动总图：10 只舵机，分别管哪个关节', 17, INK, weight='700')
    p.txt(28, 55, '编号 ①–⑩ 与正文一致。橙=舵机　铜=夹爪　蓝=直驱轴　绿=拉线　灰=手办（半透明）', 11, '#5b6a78')
    k = 3.3
    ox, oy = 500, 640
    F = F_(ox, oy, k)
    # 机架（淡）
    p.rect(F(-24, 152)[0], F(-24, 152)[1], 9 * k, 26 * k, fill='#f2f5f8', stroke='#dde4ea', sw=1, rx=3)
    p.txt(F(-24, 152)[0] + 15, F(-24, 152)[1] - 6, '立柱', 9, GREY)
    p.rect(F(-100, 6)[0], F(-100, 6)[1], 200 * k, 6 * k, fill='#f2f5f8', stroke='#dde5ec', sw=1, rx=3)
    p.rect(F(-60, 12)[0], F(-60, 12)[1], 120 * k, 5 * k, fill='#e9eef3', stroke='#dde5ec', sw=1, rx=2)
    p.txt(F(-100, 6)[0] + 4, F(-100, 6)[1] - 6, '底板 + 转台', 9, GREY)
    doll_side(p, F, pose=dict(sh=14, el=14))
    # 底座舵机
    bx, by = F(-36, 9)
    p.rect(bx - 14, by - 14, 28, 28, fill=ORG, stroke='#5c3312', sw=1.3, rx=3)
    p.circle(bx, by, 5, fill='#2b2b2b', stroke='#fff', sw=1)
    # 标注：编号徽章 + 引线（手工排布，避免交叉）
    B = [('①', (0, 137), (330, 150), '#c0392b', '头 yaw'),
         ('②', (0, 132), (330, 196), '#c0392b', '头 pitch'),
         ('③', (0, 101), (330, 360), '#8e44ad', '腰 yaw'),
         ('④', (0, 119), (650, 250), '#d35400', 'R 肩抬'),
         ('⑤', (2, 115), (690, 300), '#d35400', 'R 肩张'),
         ('⑥', (1, 96), (650, 360), '#a0522d', 'R 肘'),
         ('⑦', (-2, 118), (650, 170), '#2f6ea8', 'L 肩抬'),
         ('⑧', (2, 113), (690, 118), '#2f6ea8', 'L 肩张'),
         ('⑨', (2, 94), (650, 410), '#1f4e79', 'L 肘'),
         ('⑩', (-36, 9), (208, 560), '#7a4a12', '底座')]
    for num, j, b, col, _ in B:
        jx, jy = F(*j)
        p.line(jx, jy, b[0], b[1], col, 0.9, dash='3 3', op=0.9)
        p.circle(jx, jy, 3.2, fill=col, stroke='#fff', sw=1)
        p.circle(b[0], b[1], 11, fill='#fff', stroke=col, sw=1.4)
        p.txt(b[0], b[1] + 3.8, num, 10, col, 'middle', '700')
    # 左栏：清单
    p.txt(28, 96, '体侧 9 只 SCS0009', 12, INK, weight='700')
    rows = [('①', '头 左右转', '直驱', '后脑夹'), ('②', '头 点头', '直驱', '耳侧夹'),
            ('③', '腰 转', '拉线 2:1', '胸环'), ('④', '肩 抬放 R', '直驱同轴', '上臂夹 R'),
            ('⑤', '肩 张收 R', '直驱同轴', '上臂夹 R'), ('⑥', '肘 弯 R', '串轴', '前臂夹 R'),
            ('⑦', '肩 抬放 L', '直驱同轴', '上臂夹 L'), ('⑧', '肩 张收 L', '直驱同轴', '上臂夹 L'),
            ('⑨', '肘 弯 L', '串轴', '前臂夹 L')]
    for i, r in enumerate(rows):
        y = 116 + i * 20
        p.rect(28, y - 13, 240, 18, fill='#f8fafc', stroke='#e6ecf2', sw=0.8, rx=3)
        p.txt(35, y, r[0], 10, '#7a4a12', weight='700')
        p.txt(52, y, r[1], 10.5, INK)
        p.txt(124, y, r[2], 9.5, BLU)
        p.txt(184, y, r[3], 9.5, BRZ)
    p.txt(28, 330, '底座 1 只 STS3215（⑩）', 12, INK, weight='700')
    p.rect(28, 338, 240, 18, fill='#fff6e8', stroke='#f0d9b8', sw=0.8, rx=3)
    p.txt(35, 351, '⑩', 10, '#7a4a12', weight='700')
    p.txt(52, 351, '整机自转', 10.5, INK)
    p.txt(124, 351, '直驱', 9.5, BLU)
    p.txt(184, 351, '全部', 9.5, BRZ)
    p.txt(28, 384, '合计 10 只 = 体侧 9 + 底座 1', 11, '#5b6a78', weight='600')
    p.txt(28, 402, '被动手办关节 15 个（腕 4、腿 10、腰前屈 1）不驱动', 10, GREY)
    # 右栏：链路
    x0 = 760
    p.txt(x0, 96, '链路读法', 12, INK, weight='700')
    steps = [('舵机', 'SCS0009', ORG), ('传动', '轴 / 拉线', BLU), ('夹爪', '硅胶 4.8 N', BRZ), ('关节', '手办摩擦', '#5b6a78')]
    for i, (a_, b_, c) in enumerate(steps):
        y = 108 + i * 54
        p.rect(x0, y, 112, 38, fill='#f8fafc', stroke=c, sw=1.4, rx=5)
        p.txt(x0 + 56, y + 16, a_, 11.5, c, 'middle', '700')
        p.txt(x0 + 56, y + 30, b_, 8.5, GREY, 'middle')
        if i < 3:
            p.arrow(x0 + 56, y + 39, x0 + 56, y + 51, '#b4bfca', 1.8, size=6)
    p.txt(x0, 348, '力在夹爪闭合，', 10.5, '#5b6a78')
    p.txt(x0, 364, '手办只当被夹住的杆件。', 10.5, '#5b6a78')
    p.save('fig3-drive-map.svg')


# ================================================================ 分关节
def joint_panel(title, sub, fname, view='side', k=2.6, org=(430, 450),
                pose=None, lo=None, hi=None, hl='upper', serve=(0, 0), servo_sz=22, shaft=None,
                clamp_at=None, clamp_span=28, arc=None, notes=(), strip_items=(), active=0,
                extra=None):
    p = P(760, 500)
    head_title(p, title, sub)
    F = F_(*org, k=k)
    if view == 'side':
        if lo: doll_side(p, F, pose=lo, ghost=True)
        if hi: doll_side(p, F, pose=hi, ghost=True)
        doll_side(p, F, pose=pose, hl=hl)
    elif view == 'front':
        if lo: doll_front(p, F, pose=lo, ghost=True)
        if hi: doll_front(p, F, pose=hi, ghost=True)
        doll_front(p, F, pose=pose)
    else:
        doll_top(p, F)
    # 舵机 + 轴
    sx, sy = F(*serve)
    servo(p, sx, sy, servo_sz, hl=True)
    # 直驱轴
    if shaft:
        a1 = F(*shaft[0]); a2 = F(*shaft[1])
        p.line(*a1, *a2, '#fff', 7)
        p.line(*a1, *a2, BLU, 4)
        p.circle(*a2, 3, fill='#fff', stroke=BLU, sw=1.6)
    # 夹爪
    if clamp_at:
        cx, cy = F(*clamp_at[0])
        clamp(p, cx, cy, clamp_at[1], span=clamp_span, hl=True, label=clamp_at[2] if len(clamp_at) > 2 else None,
              ldx=clamp_at[3] if len(clamp_at) > 3 else 0, ldy=clamp_at[4] if len(clamp_at) > 4 else -20)
    # 运动弧
    if arc:
        ax, ay = F(arc[0], arc[1])
        p.arrow_arc(ax, ay, arc[2] * k, arc[3], arc[4], ORGH, 2.6, 9, arc[5] if len(arc) > 5 else 1)
    for t in notes:
        p.txt(t[0], t[1], t[2], t[3] if len(t) > 3 else 10.5,
              t[4] if len(t) > 4 else '#5b6a78', t[5] if len(t) > 5 else 'start')
    if extra:
        extra(p, F)
    strip(p, 438, strip_items, active=active)
    p.save(fname)


def joints():
    def side_org(): return (470, 450)

    # ① 头 yaw
    joint_panel('① 头 左右转（head yaw）', '舵机在颈后，竖轴直驱；夹爪夹后脑下缘一圈 2 mm 高的边，不碰头发。',
                'fig4-head-yaw.svg', view='top', k=5.0, org=(430, 255),
                serve=(0, 8), servo_sz=26, shaft=((0, 8), (0, -14)),
                clamp_at=((0, -13), 0, '后脑下缘夹', 0, -30), clamp_span=64,
                arc=(0, 0, 30, math.radians(-152), math.radians(-28)),
                notes=[(28, 108, '俯视：鼻子朝上 = 正前', 10.5, GREY),
                       (28, 132, '±38°', 13, '#a35a20'),
                       (28, 300, '夹持圈在发梢最低点之上 8 mm；', 11),
                       (28, 320, '扭头时头发不会被夹爪刮到。', 11)],
                strip_items=[('舵机', 'SCS0009 颈后'), ('直驱', 'Ø4 竖轴'), ('夹爪', '后脑下缘'), ('头 yaw', '手办颈关节')])

    # ② 头 pitch
    joint_panel('② 头 点头（head pitch）', '与 yaw 同轴的第二个舵机，L 形支架绕到耳侧；夹爪夹耳侧 2 点。',
                'fig5-head-pitch.svg', view='side', k=3.2, org=(420, 470),
                pose=dict(head=0), lo=dict(head=-20), hi=dict(head=25), hl='head',
                serve=(-24, 138), servo_sz=26, shaft=((-24, 138), (0, 135)),
                clamp_at=((4, 133), math.pi / 2, '耳侧夹', 46, 6), clamp_span=34,
                arc=(0, 133, 24, math.radians(250), math.radians(292)),
                notes=[(28, 108, '侧视', 10.5, GREY), (28, 132, '−20° … +25°', 13, '#a35a20'),
                       (28, 300, '点头轴在颈根，夹爪在耳侧，', 11),
                       (28, 320, '力臂 12 mm；下巴/刘海不接触。', 11)],
                strip_items=[('舵机', 'SCS0009 颈后'), ('L 支架', '绕到耳侧'), ('夹爪', '耳侧 2 点'), ('头 pitch', '手办颈球')])

    # ③ 腰 yaw
    def waist_extra(p, F):
        cx, cy = F(0, 1)
        r = 12 * F.k
        # 胸环：240° 开口环
        p.arc(cx, cy, r, math.radians(122), math.radians(418), BRZ, 6, op=0.95)
        for a in (0, 180):
            p.circle(cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a)), 5,
                     fill=BRZ, stroke='#5c3312', sw=1)
        # 偏置舵机 + 滑轮 + 拉线
        sx, sy = F(-46, -4)
        p.circle(sx, sy, 9, fill='#e9eef3', stroke=BLU, sw=1.6)
        p.txt(sx, sy + 30, '滑轮', 9, BLU, 'middle')
        p.line(sx + 8, sy - 5, cx - r * 0.86, cy - r * 0.5, GRN, 2.2, dash='5 3')
        p.line(sx + 8, sy + 5, cx - r * 0.86, cy + r * 0.5, GRN, 2.2, dash='5 3')
        p.txt((sx + cx) / 2 - 10, sy - 40, '拉线 2:1', 9.5, GRN, 'middle')
    joint_panel('③ 腰 转（waist yaw）', '躯干几何转不过去 → 舵机偏置 + 拉线 2:1 拖胸环，胸环绕自身轴转。',
                'fig6-waist-yaw.svg', view='top', k=4.6, org=(430, 255),
                serve=(-46, -4), servo_sz=28,
                arc=(0, 0, 19, math.radians(-140), math.radians(-40)),
                extra=waist_extra,
                notes=[(28, 108, '俯视：胸环绕自身轴转，不偏摆', 10.5, GREY),
                       (28, 132, '±22°', 13, '#a35a20'),
                       (28, 300, '拉线 2:1：舵机转 2°，胸环转 1°，', 11),
                       (28, 320, '回差被减半到 <0.3°。', 11)],
                strip_items=[('舵机', 'SCS0009 偏置'), ('拉线 2:1', '滑轮 + 尼龙线'), ('胸环', '两半抱合'), ('腰 yaw', '手办胸球')], active=1)

    def arm(side, sgn):
        num = '④⑤⑥' if side == 'R' else '⑦⑧⑨'
        idx = dict(R=('fig7', 'fig8', 'fig9'), L=('fig10', 'fig11', 'fig12'))[side]
        pid = dict(R=('7', '6', '8'), L=('9', '8', '10'))[side]
        # 肩 pitch
        joint_panel(f'{num[0]} 肩 抬/放 {side}（shoulder pitch）',
                    '舵机在肩桥 pod 里，输出轴与手办肩同轴；夹爪夹上臂中段。',
                    f'{idx[0]}-shoulder-pitch-{side}.svg', view='side', k=2.6, org=(470, 460),
                    pose=dict(sh=45, el=18), lo=dict(sh=0, el=18), hi=dict(sh=96, el=18), hl='upper',
                    serve=(-14, 124), servo_sz=24, shaft=((-14, 124), (0, 119)),
                    clamp_at=((9.5, 107), math.radians(45) + math.pi / 2, '上臂夹', 54, -6), clamp_span=26,
                    arc=(0, 119, 27, math.radians(90), math.radians(-6), 0),
                    notes=[(28, 108, f'侧视（{side} 臂{"，与右镜像" if side == "L" else ""}）', 10.5, GREY), (28, 132, '0° … 96°', 13, '#a35a20'),
                           (28, 300, '双轴承跨 pod 两侧，轴只受弯不受扭；', 11),
                           (28, 320, '夹爪在上臂 1/3，力臂 14 mm，2.7 N 即可转动。', 11)],
                    strip_items=[('舵机', f'SCS0009 #{pid[0]}'), ('直驱同轴', 'Ø4 延长轴'), ('夹爪', '上臂夹'), ('肩 pitch', '手办肩')])
        # 肩 roll
        joint_panel(f'{num[1]} 肩 张/收 {side}（shoulder roll）',
                    '同一 pod 内的第二个舵机，轴向朝前；正视才看得出张合。',
                    f'{idx[1]}-shoulder-roll-{side}.svg', view='front', k=2.6, org=(420, 460),
                    pose=dict(roll=14, el=8), lo=dict(roll=4, el=8), hi=dict(roll=22, el=8),
                    serve=(sgn * 12, 128), servo_sz=22, shaft=((sgn * 12, 128), (sgn * 15, 119)),
                    clamp_at=((sgn * 15, 112), math.radians(14) * sgn, '上臂夹', sgn * 54, -6), clamp_span=24,
                    notes=[(28, 108, '正视', 10.5, GREY), (28, 132, '4° … 22°', 13, '#a35a20'),
                           (28, 300, '两轴同点：抬放绕 y、张收绕 x，', 11),
                           (28, 320, '轴交于手办肩球心，所以不会互相拖拽。', 11)],
                    strip_items=[('舵机', f'SCS0009 #{pid[1]}'), ('直驱', '前向轴'), ('夹爪', '上臂夹'), ('肩 roll', '手办肩')])
        # 肘
        joint_panel(f'{num[2]} 肘 弯 {side}（elbow）',
                    '串在肩轴延长线上，跟着上臂一起抬；夹爪夹前臂近端。',
                    f'{idx[2]}-elbow-{side}.svg', view='side', k=2.6, org=(470, 460),
                    pose=dict(sh=24, el=90), lo=dict(sh=24, el=0), hi=dict(sh=24, el=135), hl='fore',
                    serve=(4.5, 96), servo_sz=22, shaft=((4.5, 96), (0, 92)),
                    clamp_at=((12, 86), math.radians(150), '前臂夹', 56, 10), clamp_span=24,
                    arc=(0, 92, 21, math.radians(66), math.radians(-69), 0),
                    notes=[(28, 108, f'侧视（{side} 臂{"，与右镜像" if side == "L" else ""}）', 10.5, GREY), (28, 132, '0° … 135°', 13, '#a35a20'),
                           (28, 300, '同轴串接：舵机本体随上臂动，', 11),
                           (28, 320, '前臂只剩 1 个自由度。', 11)],
                    strip_items=[('舵机', f'SCS0009 #{pid[2]}'), ('串轴', '与肩同线'), ('夹爪', '前臂夹'), ('肘弯', '手办肘')])

    arm('R', 1)
    arm('L', -1)


# ================================================================ 图 13 底座
def fig_base():
    p = P(760, 560)
    p.txt(28, 34, '⑩ 底座自转：整个转台带着手办一起转', 17, INK, weight='700')
    p.txt(28, 56, '俯视。STS3215 在底板中心，Ø120 转台盘上装着立柱、外骨骼、手办——上层全部刚性随动。', 11.5, '#5b6a78')
    cx, cy, R = 320, 320, 128
    p.circle(cx, cy, R + 30, fill='#f5f8fa', stroke='#cfd8e2', sw=1.2, dash='6 5')
    p.circle(cx, cy, R, fill='#eef2f6', stroke='#b9c4cf', sw=1.5)
    p.txt(cx + R + 8, cy - R - 14, '转台 Ø120（示意放大）', 10, GREY)
    for a in (0, -70, 70):
        op = 0.62 if a == 0 else 0.32
        p.add(f'<g transform="translate({cx},{cy}) rotate({a})" opacity="{op}">')
        p.rect(-8 * 3.4, -18 * 3.4, 16 * 3.4, 30 * 3.4, fill=SIL, stroke='#9fadbc', sw=1, rx=4)
        p.circle(0, -24 * 3.4, 9 * 3.4, fill=SIL, stroke='#9fadbc', sw=1)
        p.add('</g>')
    p.rect(cx - 17, cy - 17, 34, 34, fill=ORG, stroke='#5c3312', sw=1.4, rx=4)
    p.circle(cx, cy, 6, fill='#2b2b2b', stroke='#fff', sw=1)
    p.txt(cx, cy + 40, 'STS3215', 10, '#7a4a12', 'middle', '600')
    p.arrow_arc(cx, cy, R + 52, math.radians(-72), math.radians(72), ORGH, 2.8, 11)
    p.txt(cx, cy - R - 46, '360° 连续（演示用 ±70°）', 11.5, '#a35a20', 'middle')
    p.rect(540, 120, 190, 170, fill='#f8fafc', stroke='#e2e8ee', sw=1, rx=8)
    p.txt(556, 142, '跟着转的', 11.5, INK, weight='700')
    for i, s in enumerate(['立柱 + 滑台 + E0', '9 只体侧舵机', '夹具 + 手办 75 g', '合计 671 g 旋转体']):
        p.txt(556, 164 + i * 21, '· ' + s, 10.5, '#5b6a78')
    p.txt(556, 262, '不转：底板 / 配重 / 桌夹', 10, GREY)
    p.txt(28, 480, '底座只解决“朝哪边”，不参与手臂姿态；因此它可以是低速、大扭矩、低分辨率的一只——', 10.5, '#5b6a78')
    p.txt(28, 498, '转角误差 0.3° 在 90 mm 半径上是 0.5 mm，肉眼看不出来。', 10.5, '#5b6a78')
    p.save('fig13-base-yaw.svg')


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    fig_clamp()
    fig_drive_map()
    joints()
    fig_base()
