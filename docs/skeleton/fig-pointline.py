#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""FD-SKEL-F15 v0 点线结构图（节点 + 连杆，非三视图、非电路图）
fig17 整机点线骨架 / fig18 运动链分层 / fig19 控制与供电链路 / fig20 三合一总览
skeleton-hover.html 可悬停结构图
"""
import os
import math

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'figs')

INK = '#1f2a33'
LINE = '#c2ccd6'
DASH = '#9aa7b4'
ACC = '#d9772a'      # 舵机 / 运动弧
BLU = '#3a6ea5'
GRN = '#3f8f6a'
FONT = '-apple-system,"Segoe UI","Microsoft YaHei",sans-serif'


def esc(s):
    return str(s).replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')


class P:
    def __init__(self, w, h, bg='#fff'):
        self.w, self.h, self.s = w, h, []
        self.bg = bg

    def add(self, x):
        self.s.append(x)

    def line(self, x1, y1, x2, y2, stroke=LINE, sw=1.3, dash=None, op=1, cap='round'):
        d = f' stroke-dasharray="{dash}"' if dash else ''
        self.add(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{stroke}" '
                 f'stroke-width="{sw}" stroke-linecap="{cap}" opacity="{op}"{d}/>')

    def circle(self, cx, cy, r, fill='#fff', stroke=INK, sw=1.3, dash=None, op=1):
        d = f' stroke-dasharray="{dash}"' if dash else ''
        self.add(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r:.1f}" fill="{fill}" stroke="{stroke}" '
                 f'stroke-width="{sw}" opacity="{op}"{d}/>')

    def rect(self, x, y, w, h, fill='#fff', stroke=INK, sw=1.2, rx=2, dash=None, op=1):
        d = f' stroke-dasharray="{dash}"' if dash else ''
        self.add(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{rx}" fill="{fill}" '
                 f'stroke="{stroke}" stroke-width="{sw}" opacity="{op}"{d}/>')

    def path(self, d, stroke=LINE, sw=1.3, fill='none', dash=None, op=1):
        da = f' stroke-dasharray="{dash}"' if dash else ''
        self.add(f'<path d="{d}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}" opacity="{op}" '
                 f'stroke-linecap="round" stroke-linejoin="round"{da}/>')

    def txt(self, x, y, s, size=9.5, fill=INK, anchor='start', weight='400', op=1, ls=0):
        self.add(f'<text x="{x:.1f}" y="{y:.1f}" font-family=\'{FONT}\' font-size="{size}" fill="{fill}" '
                 f'text-anchor="{anchor}" font-weight="{weight}" letter-spacing="{ls}" opacity="{op}">{esc(s)}</text>')

    def arc_arrow(self, cx, cy, r, a0, a1, label=None, stroke=ACC, sw=1.6, lr=1.0, size=6):
        x0, y0 = cx + r * math.cos(a0), cy + r * math.sin(a0)
        x1, y1 = cx + r * math.cos(a1), cy + r * math.sin(a1)
        laf = 1 if abs(a1 - a0) > math.pi else 0
        sw_ = 1 if a1 > a0 else 0
        self.path(f'M{x0:.1f},{y0:.1f} A{r:.1f},{r:.1f} 0 {laf} {sw_} {x1:.1f},{y1:.1f}', stroke, sw)
        ta = a1 + (math.pi / 2 if a1 > a0 else -math.pi / 2)
        p1 = (x1 - size * math.cos(ta - 0.5), y1 - size * math.sin(ta - 0.5))
        p2 = (x1 - size * math.cos(ta + 0.5), y1 - size * math.sin(ta + 0.5))
        self.path(f'M{x1:.1f},{y1:.1f} L{p1[0]:.1f},{p1[1]:.1f} L{p2[0]:.1f},{p2[1]:.1f} Z',
                  stroke, 1, stroke)
        if label:
            am = (a0 + a1) / 2
            lx, ly = cx + (r + 9) * lr * math.cos(am), cy + (r + 9) * math.sin(am)
            self.txt(lx, ly + 3, label, 8.5, stroke, 'middle')

    def save(self, name):
        head = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.w}" height="{self.h}" '
                f'viewBox="0 0 {self.w} {self.h}"><rect width="{self.w}" height="{self.h}" fill="{self.bg}"/>')
        open(os.path.join(OUT, name), 'w', encoding='utf-8').write(head + ''.join(self.s) + '</svg>')
        print('  ', name)


# ---------------------------------------------------------------- 节点与连杆
def node(p, x, y, kind='R', label='', side='right', sub='', rng='', servo=False, sname='',
         dim=False, dashed=False, servo_dx=1):
    """kind: R 转动 / P 移动 / F 固定 / G 地面；servo=True 在右侧画实心方块"""
    st = DASH if dim else INK
    if kind == 'R':
        p.circle(x, y, 7, '#fff', st, 1.5, dash='3 2' if dashed else None)
        p.circle(x, y, 2.2, st if not dim else DASH, 'none')
    elif kind == 'P':
        p.add(f'<rect x="{x-6:.1f}" y="{y-6:.1f}" width="12" height="12" fill="#fff" stroke="{st}" '
              f'stroke-width="1.5" transform="rotate(45 {x:.1f} {y:.1f})"'
              + (' stroke-dasharray="3 2"' if dashed else '') + '/>')
    elif kind == 'F':
        p.circle(x, y, 3.4, st if not dim else '#fff', st, 1.2, dash='3 2' if dashed else None)
    else:
        p.line(x - 10, y, x + 10, y, st, 2)
        p.line(x - 6, y + 4, x + 6, y + 4, st, 1)
    if servo:
        sx = x + 13 * servo_dx
        p.rect(sx, y - 5.5, 11, 11, ACC, ACC, 1, rx=1.5)
        if sname:
            p.txt(sx + 5.5, y + (32 if (rng and sub) else 20), sname, 8, ACC, 'middle')
    # 标签
    if label:
        if side == 'right':
            p.txt(x + (34 if servo else 14), y - 3, label, 9.5, INK if not dim else DASH, 'start', '600')
            if sub:
                p.txt(x + (34 if servo else 14), y + 9, sub, 8, '#7b8794', 'start')
        elif side == 'left':
            p.txt(x - (34 if servo else 14), y - 3, label, 9.5, INK if not dim else DASH, 'end', '600')
            if sub:
                p.txt(x - (34 if servo else 14), y + 9, sub, 8, '#7b8794', 'end')
        elif side == 'top':
            p.txt(x, y - 14, label, 9.5, INK if not dim else DASH, 'middle', '600')
            if sub:
                p.txt(x, y - 24, sub, 8, '#7b8794', 'middle')
    if rng:
        dx = (34 if servo else 14)
        dy = 21 if sub else 10
        if side == 'left':
            p.txt(x - dx, y + dy, rng, 8, ACC, 'end')
        elif side == 'top':
            p.txt(x + 12, y - 3, rng, 8, ACC, 'start')
        else:
            p.txt(x + dx, y + dy, rng, 8, ACC, 'start')


def link(p, a, b, style='rigid'):
    ax, ay = a
    bx, by = b
    if style == 'rigid':
        p.line(ax, ay, bx, by, '#6b7885', 1.6)
    elif style == 'passive':
        p.line(ax, ay, bx, by, DASH, 1.2, dash='4 3')
    elif style == 'flex':
        # 折线（避开节点重叠）
        mx = (ax + bx) / 2
        p.path(f'M{ax:.1f},{ay:.1f} L{mx:.1f},{ay:.1f} L{mx:.1f},{by:.1f} L{bx:.1f},{by:.1f}',
               '#6b7885', 1.4)
    else:
        p.line(ax, ay, bx, by, LINE, 1.2)


# ---------------------------------------------------------------- 图 17
def layout17(ox=0, oy=0, s=1.0):
    def T(x, y):
        return (ox + x * s, oy + y * s)
    N = {}
    col = 430
    N['ground'] = T(col, 935)
    N['base'] = T(col, 880)
    N['baseR'] = T(col, 828)
    N['col'] = T(col, 690)
    N['slide'] = T(col, 650)
    N['e0'] = T(col, 596)
    N['pelvis'] = T(col, 540)
    N['chest'] = T(col, 452)
    N['yoke'] = T(col, 396)
    N['headY'] = T(col, 350)
    N['headP'] = T(col, 314)
    N['neck'] = T(col, 280)
    N['figHead'] = T(col, 248)
    N['figTorso'] = T(col, 452)
    N['figPelvis'] = T(col, 540)
    for side, sx in (('L', 200), ('R', 660)):
        N['pod' + side] = T(sx, 396)
        N['shP' + side] = T(sx, 344)
        N['clampU' + side] = T(sx, 292)
        N['elbow' + side] = T(sx, 240)
        N['clampF' + side] = T(sx, 188)
        N['figArm' + side] = T(sx, 146)
    return N


def fig17():
    p = P(880, 1010)
    p.txt(30, 40, '整机点线骨架', 17, INK, 'start', '700')
    p.txt(30, 60, '节点=构件，连线=约束。● R 转动　◆ P 移动　· F 固定　■ 舵机（实心方块）', 9.5, '#7b8794')
    N = layout17(0, 30)
    # 主干
    p.line(N['ground'][0] - 110, N['ground'][1], N['ground'][0] + 110, N['ground'][1], INK, 2)
    p.txt(N['ground'][0] + 118, N['ground'][1] + 3, '桌面', 8.5, '#7b8794')
    link(p, N['ground'], N['base'], 'rigid')
    link(p, N['base'], N['baseR'], 'rigid')
    link(p, N['baseR'], N['col'], 'rigid')
    link(p, N['col'], N['slide'], 'rigid')
    link(p, N['slide'], N['e0'], 'rigid')
    link(p, N['e0'], N['pelvis'], 'rigid')
    link(p, N['pelvis'], N['chest'], 'rigid')
    link(p, N['chest'], N['yoke'], 'rigid')
    link(p, N['yoke'], N['headY'], 'rigid')
    link(p, N['headY'], N['headP'], 'rigid')
    link(p, N['headP'], N['neck'], 'rigid')
    link(p, N['neck'], N['figHead'], 'passive')
    # 手臂
    for s in ('L', 'R'):
        link(p, N['yoke'], N['pod' + s], 'rigid')
        link(p, N['pod' + s], N['shP' + s], 'rigid')
        link(p, N['shP' + s], N['clampU' + s], 'rigid')
        link(p, N['clampU' + s], N['elbow' + s], 'rigid')
        link(p, N['elbow' + s], N['clampF' + s], 'rigid')
        link(p, N['clampF' + s], N['figArm' + s], 'passive')
    # 手办躯干（虚线，穿过胸环）
    p.line(N['pelvis'][0], N['pelvis'][1] - 12, N['chest'][0], N['chest'][1] + 12, DASH, 1.2, dash='4 3')
    # 节点
    node(p, *N['ground'], 'G')
    node(p, *N['base'], 'F', '底板 200×200', 'right', '配重 120 g')
    node(p, *N['baseR'], 'R', '底座自转', 'right', 'STS3215', rng='±140°', servo=True, sname='⑩')
    node(p, *N['col'], 'F', '立柱 2020', 'left')
    node(p, *N['slide'], 'P', '滑台', 'left', '升降 24 mm（手动）')
    node(p, *N['e0'], 'F', '背架 E0', 'left')
    node(p, *N['pelvis'], 'F', '骨盆夹具', 'left', 'A/B/C/D 四件')
    node(p, *N['chest'], 'R', '腰转（胸环）', 'right', '', rng='±22°', servo=True, sname='③')
    node(p, *N['yoke'], 'F', '肩桥', 'left')
    node(p, *N['headY'], 'R', '头 yaw', 'right', '', rng='±38°', servo=True, sname='①')
    node(p, *N['headP'], 'R', '头 pitch', 'right', '−20…25°', rng='', servo=True, sname='②')
    node(p, *N['neck'], 'F', '颈环夹', 'right', '2 垫 + 后脑垫')
    node(p, *N['figHead'], 'F', '手办头', 'right', '被动', dim=True, dashed=True)
    node(p, *N['podL'], 'R', '肩张/收 L', 'left', '', '4…22°', servo=True, sname='⑧', servo_dx=1)
    node(p, *N['shPL'], 'R', '肩抬/放 L', 'left', '', '0…96°', servo=True, sname='⑦', servo_dx=1)
    node(p, *N['clampUL'], 'F', '上臂夹 L', 'left', '摩擦 4.8 N×3')
    node(p, *N['elbowL'], 'R', '肘 L', 'left', '', '0…135°', servo=True, sname='⑨', servo_dx=1)
    node(p, *N['clampFL'], 'F', '前臂夹 L', 'left', '')
    node(p, *N['figArmL'], 'F', '手办臂 L', 'left', '被动', dim=True, dashed=True)
    node(p, *N['podR'], 'R', '肩张/收 R', 'right', '', '4…22°', servo=True, sname='⑤', servo_dx=-1)
    node(p, *N['shPR'], 'R', '肩抬/放 R', 'right', '', '0…96°', servo=True, sname='④', servo_dx=-1)
    node(p, *N['clampUR'], 'F', '上臂夹 R', 'right', '摩擦 4.8 N×3')
    node(p, *N['elbowR'], 'R', '肘 R', 'right', '', '0…135°', servo=True, sname='⑥', servo_dx=-1)
    node(p, *N['clampFR'], 'F', '前臂夹 R', 'right', '')
    node(p, *N['figArmR'], 'F', '手办臂 R', 'right', '被动', dim=True, dashed=True)
    # 运动弧（全部画在主干左侧，标签统一在右侧，互不压线）
    p.arc_arrow(N['baseR'][0] - 32, N['baseR'][1], 16, math.radians(120), math.radians(-120), None)
    p.arc_arrow(N['chest'][0] - 32, N['chest'][1], 15, math.radians(150), math.radians(30), None)
    p.arc_arrow(N['headY'][0] - 32, N['headY'][1], 14, math.radians(150), math.radians(30), None)
    p.arc_arrow(N['headP'][0] - 32, N['headP'][1], 14, math.radians(150), math.radians(30), None)
    for s, sgn in (('L', 1), ('R', -1)):
        pod = N['pod' + s]; shp = N['shP' + s]; elb = N['elbow' + s]
        p.arc_arrow(pod[0] + sgn * 62, pod[1], 13, math.radians(-70), math.radians(70), None)
        p.arc_arrow(shp[0] + sgn * 62, shp[1], 13, math.radians(120), math.radians(-20), None)
        p.arc_arrow(elb[0] + sgn * 62, elb[1], 13, math.radians(120), math.radians(-60), None)
    # 图例
    y0 = 940
    p.txt(30, y0 - 8, '节点类型', 9, INK, 'start', '700')
    p.circle(40, y0 + 10, 7, '#fff', INK, 1.5)
    p.circle(40, y0 + 10, 2.2, INK, 'none')
    p.txt(54, y0 + 13, 'R 转动关节（带行程）', 8.5, '#7b8794')
    p.add(f'<rect x="34" y="{y0+28}" width="12" height="12" fill="#fff" stroke="{INK}" stroke-width="1.5" transform="rotate(45 40 {y0+34})"/>')
    p.txt(54, y0 + 39, 'P 移动副（滑台，手动）', 8.5, '#7b8794')
    p.circle(40, y0 + 58, 3.4, INK, INK, 1.2)
    p.txt(54, y0 + 61, 'F 固定连接', 8.5, '#7b8794')
    p.rect(196, y0 + 4, 11, 11, ACC, ACC, 1, rx=1.5)
    p.txt(214, y0 + 13, '舵机（编号同正文）', 8.5, '#7b8794')
    p.line(196, y0 + 34, 207, y0 + 34, DASH, 1.4, dash='4 3')
    p.txt(214, y0 + 37, '被动/手办自身', 8.5, '#7b8794')
    p.txt(560, y0 + 13, '10 个驱动节点 = 10 只舵机：', 8.5, '#7b8794')
    p.txt(560, y0 + 28, '体侧 9（头 2、腰 1、肩 4、肘 2）+ 底座 1', 8.5, '#7b8794')
    p.save('fig17-skeleton.svg')


# ---------------------------------------------------------------- 图 18 分层
def fig18():
    p = P(880, 1000)
    p.txt(30, 40, '运动链分层：谁带动谁', 17, INK, 'start', '700')
    p.txt(30, 60, '自上而下逐层被带动。橙=主动（有舵机）　灰虚=被动（摩擦/重力）　右侧为传动比与上限', 9.5, '#7b8794')
    rows = [
        ('L0', '桌面', 'F', '', '', 'ground'),
        ('L1', '底板 + 配重', 'F', '—', '', 'fixed'),
        ('L2', '转台', 'R', '主动', 'STS3215 · 1:1 直驱 · ±140°', 'act'),
        ('L3', '立柱 + 滑台', 'F/P', '被动', 'P 24 mm 手动锁紧', 'pass'),
        ('L4', '背架 E0', 'F', '被动', '—', 'fixed'),
        ('L5', '骨盆夹具', 'F', '被动', '摩擦锁定 8–15 N', 'fixed'),
        ('L6', '胸环', 'R', '主动', 'SCS0009 #3 · 拉线 2:1 · ±22°', 'act'),
        ('L7', '肩桥', 'F', '被动', '随胸环', 'fixed'),
        ('L8', '肩 pod（张/收）', 'R', '主动', '#5/#8 · 1:1 · 4…22°', 'act'),
        ('L9', '肩（抬/放）', 'R', '主动', '#4/#7 · 1:1 · 0…96°', 'act'),
        ('L10', '上臂夹', 'F', '被动', '摩擦 μ0.9 · 4.8 N×3 · 51.8 mN·m', 'pass'),
        ('L11', '肘', 'R', '主动', '#6/#9 · 1:1 · 0…135°', 'act'),
        ('L12', '前臂夹', 'F', '被动', '摩擦 μ0.9 · 4.8 N×3 · 45.4 mN·m', 'pass'),
        ('L13', '手办肩 / 肘', 'R', '被动', '手办关节摩擦 20 / 10 mN·m（上限 3×）', 'pass'),
    ]
    y = 100
    dy = 62
    x_box = 60
    for i, (code, name, kind, act, note, cls) in enumerate(rows):
        yy = y + i * dy
        col = ACC if cls == 'act' else (DASH if cls == 'pass' else '#9aa7b4')
        fill = '#fff7ef' if cls == 'act' else '#f7f9fb'
        p.rect(x_box, yy - 21, 300, 42, fill, col if cls == 'act' else '#dbe3ea', 1.4, rx=4)
        p.txt(x_box + 10, yy + 4, code, 8.5, '#9aa7b4')
        p.txt(x_box + 44, yy + 1, name, 11.5, INK if cls != 'pass' else '#5b6a78', 'start', '600')
        p.txt(x_box + 44, yy + 15, kind, 8, '#9aa7b4')
        if act:
            p.txt(x_box + 300 - 10, yy + 4, act, 9, col, 'end', '600')
        p.txt(380, yy + 4, note, 9, '#7b8794')
        if i < len(rows) - 1:
            x0 = x_box + 150
            p.line(x0, yy + 21, x0, yy + dy - 21, '#6b7885', 1.6)
            p.add(f'<path d="M{x0-4:.1f},{yy+dy-27} L{x0:.1f},{yy+dy-21} L{x0+4:.1f},{yy+dy-27} Z" fill="#6b7885"/>')
    # 右侧：汇总
    x0 = 680
    p.txt(x0, 104, '汇总', 10, INK, 'start', '700')
    stats = [('驱动节点', '10'), ('被动节点', '15'), ('最大传动比', '2:1（腰）'), ('其余', '1:1 直驱'),
             ('末端位移', '头 18 mm'), ('', '肩 41 mm'), ('', '肘 30 mm'), ('', '腕 14 mm（不驱动）')]
    for i, (a, b) in enumerate(stats):
        yy = 126 + i * 20
        p.txt(x0, yy, a, 8.5, '#9aa7b4')
        p.txt(x0 + 92, yy, b, 8.5, INK if b else '#7b8794')
    p.txt(x0, 320, '读法', 10, INK, 'start', '700')
    for i, s in enumerate(['每一层只能由上一层带动，', '不能反向（除手办被动关节）。',
                           '主动层=有舵机；被动层=靠', '摩擦或重力保持。', '',
                           '腰的 2:1 是唯一有减速的', '一层：舵机转 2°，环转 1°，', '回差同时减半。']):
        p.txt(x0, 344 + i * 17, s, 8.5, '#7b8794')
    p.save('fig18-chain.svg')


# ---------------------------------------------------------------- 图 19 控制与供电
def fig19():
    p = P(900, 600)
    p.txt(30, 40, '控制与供电：信号走虚线，电与力走实线', 17, INK, 'start', '700')
    p.txt(30, 60, '两条总线按协议分开：体侧 9 节点 SCS 跨转台，底座 1 节点 STS 不跨。', 9.5, '#7b8794')
    # 电源链（实线）
    p.rect(40, 110, 132, 40, '#fff', INK, 1.3, rx=4)
    p.txt(106, 128, '220 V 适配器', 9.5, INK, 'middle', '600')
    p.txt(106, 142, '12 V / 5 A · 60 W', 8, '#7b8794', 'middle')
    p.rect(40, 176, 132, 34, '#fff', INK, 1.3, rx=4)
    p.txt(106, 191, '急停 + 继电器', 9.5, INK, 'middle', '600')
    p.txt(106, 204, '切 12 V 电机域 ≤50 ms', 7.5, '#7b8794', 'middle')
    p.rect(40, 236, 132, 30, '#fff', INK, 1.3, rx=4)
    p.txt(106, 255, 'DC-DC 5 V / 3 A', 9.5, INK, 'middle', '600')
    for a, b in [((106, 150), (106, 176)), ((106, 210), (106, 236))]:
        p.line(a[0], a[1], b[0], b[1], INK, 2)
    # 配电
    p.circle(240, 140, 5, '#fff', INK, 1.4)
    p.txt(196, 118, '12 V 母线  + 2×2200 µF', 9, INK, 'start', '600')
    p.line(172, 130, 240, 140, INK, 2)
    p.rect(240, 186, 120, 26, '#fff', INK, 1.2, rx=4)
    p.txt(300, 205, 'eFuse 3 A（体侧）', 8.5, INK, 'middle')
    p.rect(240, 240, 120, 26, '#fff', INK, 1.2, rx=4)
    p.txt(300, 259, 'eFuse 2 A（底座）', 8.5, INK, 'middle')
    p.line(240, 140, 240, 186, INK, 2)
    p.line(240, 186, 240, 240, INK, 2)
    # 控制器
    p.rect(430, 110, 150, 54, '#fff', BLU, 1.5, rx=5)
    p.txt(505, 132, 'ESP32-S3', 11, INK, 'middle', '700')
    p.txt(505, 148, '双 UART · 100 Hz', 8, '#7b8794', 'middle')
    p.txt(180, 90, '5 V 供电', 7.5, '#7b8794', 'start')
    p.path('M40,251 L24,251 L24,96 L430,96 L430,110', '#7b8794', 1.2, dash='4 3')
    # 总线
    p.rect(430, 220, 150, 30, '#fff', BLU, 1.3, rx=4)
    p.txt(505, 239, 'UART1 · 1 Mbps', 8.5, BLU, 'middle', '600')
    p.rect(430, 300, 150, 30, '#fff', BLU, 1.3, rx=4)
    p.txt(505, 319, 'UART2 · 1 Mbps', 8.5, BLU, 'middle', '600')
    p.line(505, 164, 505, 220, BLU, 1.4, dash='5 3')
    p.line(505, 164, 505, 300, BLU, 1.4, dash='5 3')
    p.rect(430, 262, 150, 26, '#fff', '#dbe3ea', 1.1, rx=4)
    p.txt(505, 279, '74HC126 ×2（半双工）', 7.5, '#7b8794', 'middle')
    # 节点排
    p.rect(636, 177, 190, 44, '#fff', ACC, 1.4, rx=5)
    p.txt(731, 195, '体侧总线 A', 10, ACC, 'middle', '700')
    p.txt(731, 210, '9 节点 · 槽 1,2,3,5,6,8,10,11,13', 7.5, '#7b8794', 'middle')
    p.rect(636, 244, 190, 44, '#fff', ACC, 1.4, rx=5)
    p.txt(731, 262, '底座总线 B', 10, ACC, 'middle', '700')
    p.txt(731, 277, '1 节点 · 槽 25', 7.5, '#7b8794', 'middle')
    p.line(580, 235, 636, 210, BLU, 1.4, dash='5 3')
    p.line(580, 315, 636, 278, BLU, 1.4, dash='5 3')
    p.line(360, 199, 636, 199, INK, 2)
    p.line(360, 253, 636, 253, INK, 2)
    p.line(360, 186, 360, 253, INK, 2)
    # 传感器 / 限位
    p.rect(40, 330, 320, 150, '#f8fafc', '#e2e8ee', 1, rx=6)
    p.txt(54, 350, '传感与限位（不经总线）', 9.5, INK, 'start', '700')
    items = [('机械挡块 ×6', '头、腰、肩、肘的硬限位，先于手办极限'),
             ('12 bit 磁编', '每只舵机内置，位置回读 0.088°/count'),
             ('电流检测', '堵转 0.3 A / 120 ms → 回退 2°'),
             ('零位标定', '上电 CALIB，按槽位存偏置'),
             ('看门狗', '150 ms 保持 / 500 ms 回安全姿')]
    for i, (a, b) in enumerate(items):
        yy = 372 + i * 22
        p.circle(60, yy - 3, 2.4, BLU, 'none')
        p.txt(70, yy, a, 8.5, INK, 'start', '600')
        p.txt(150, yy, b, 8, '#7b8794')
    # 图例
    p.txt(430, 400, '图例', 10, INK, 'start', '700')
    p.line(430, 420, 470, 420, INK, 2)
    p.txt(478, 423, '电力（12 V / 5 V）', 8.5, '#7b8794')
    p.line(430, 442, 470, 442, BLU, 1.4, dash='5 3')
    p.txt(478, 445, '信号（UART / 总线）', 8.5, '#7b8794')
    p.rect(430, 458, 12, 12, ACC, ACC, 1, rx=1.5)
    p.txt(450, 468, '舵机节点', 8.5, '#7b8794')
    p.txt(430, 500, '总线负载：A 9 节点 35 B 帧 / 100 Hz → 2.8% 占用，', 8.5, '#7b8794')
    p.txt(430, 515, '上升沿 51 ns（5.1% 位宽）。B 单节点不占带宽。', 8.5, '#7b8794')
    p.txt(430, 546, '供电：保持 1.83 A / 22 W，峰值 2.87 A，5 A 适配器余量 1.74×。', 8.5, '#7b8794')
    p.save('fig19-power.svg')


# ---------------------------------------------------------------- 图 20 三合一
def fig20():
    p = P(1600, 900)
    p.txt(64, 66, 'FD-SK-F15 v0', 27, INK, 'start', '700')
    p.txt(64, 92, '结构 · 运动 · 控制　三合一总览　｜　figma 早濑优香 145 mm', 11, '#7b8794')
    p.line(64, 112, 1536, 112, '#e2e8ee', 1)

    # ---- 中：点线骨架
    N = layout17(415, 26, 0.849)
    p.line(N['ground'][0] - 96, N['ground'][1], N['ground'][0] + 96, N['ground'][1], INK, 2)
    p.txt(N['ground'][0] + 104, N['ground'][1] + 3, '桌面', 8, '#7b8794')
    pairs = [('ground', 'base'), ('base', 'baseR'), ('baseR', 'col'), ('col', 'slide'),
             ('slide', 'e0'), ('e0', 'pelvis'), ('pelvis', 'chest'), ('chest', 'yoke'),
             ('yoke', 'headY'), ('headY', 'headP'), ('headP', 'neck'), ('neck', 'figHead')]
    for a, b in pairs:
        link(p, N[a], N[b], 'passive' if a == 'neck' else 'rigid')
    for s in ('L', 'R'):
        for a, b in [('yoke', 'pod' + s), ('pod' + s, 'shP' + s), ('shP' + s, 'clampU' + s),
                     ('clampU' + s, 'elbow' + s), ('elbow' + s, 'clampF' + s),
                     ('clampF' + s, 'figArm' + s)]:
            link(p, N[a], N[b], 'passive' if b.startswith('fig') else 'rigid')
    RN = ('baseR', 'chest', 'headY', 'headP', 'podL', 'podR', 'shPL', 'shPR', 'elbowL', 'elbowR')
    for k, v in N.items():
        if k.startswith('fig'):
            node(p, v[0], v[1], 'F', '', 'right', dim=True, dashed=True)
        elif k in RN:
            node(p, v[0], v[1], 'R', '', 'right', servo=True)
        else:
            node(p, v[0], v[1], 'P' if k == 'slide' else ('G' if k == 'ground' else 'F'))
    lab = [('base', '底板 200×200', 'right'), ('baseR', '底座自转 ±140°', 'right'),
           ('col', '立柱 2020', 'left'), ('slide', '滑台 P', 'left'),
           ('e0', '背架 E0', 'left'), ('pelvis', '骨盆夹具', 'left'),
           ('chest', '腰转 ±22°', 'right'), ('yoke', '肩桥', 'left'),
           ('headY', '头 yaw ±38°', 'left'), ('headP', '头 pitch', 'left'),
           ('neck', '颈环夹', 'right'),
           ('podL', '肩张/收', 'left'), ('shPL', '肩抬/放', 'left'), ('elbowL', '肘', 'left'),
           ('clampUL', '上臂夹', 'left'),
           ('podR', '肩张/收', 'right'), ('shPR', '肩抬/放', 'right'), ('elbowR', '肘', 'right'),
           ('clampUR', '上臂夹', 'right')]
    for k, t, side in lab:
        x, y = N[k]
        dx = -50 if side == 'left' else 50
        p.txt(x + dx, y + 3, t, 8.5, INK, 'end' if side == 'left' else 'start', '600')
    for k, t, side in [('figHead', '手办头', 'right'), ('figArmL', '手办臂', 'left'),
                       ('figArmR', '手办臂', 'right')]:
        x, y = N[k]
        dx = -50 if side == 'left' else 50
        p.txt(x + dx, y + 3, t, 8, '#b9c3cd', 'end' if side == 'left' else 'start')

    # ---- 左：运动链
    p.txt(64, 152, '运动链', 11, INK, 'start', '700')
    p.txt(64, 170, '逐层被带动', 8, '#9aa7b4')
    chain = ['桌面（固定）', '底板 + 配重', '转台 R ±140°', '立柱 / 滑台 P',
             '背架 E0', '骨盆夹具', '胸环 R ±22°　2:1', '肩桥',
             '肩张/收 R 4…22°', '肩抬/放 R 0…96°', '上臂夹（摩擦）',
             '肘 R 0…135°', '前臂夹 → 手办肢体']
    y0, dy = 200, 48
    p.line(80, y0 - 14, 80, y0 + dy * (len(chain) - 1) + 6, '#dbe3ea', 1.2)
    for i, t in enumerate(chain):
        yy = y0 + i * dy
        act = 'R' in t
        p.circle(80, yy, 3.2 if act else 2.6, ACC if act else '#c3ccd6', 'none')
        p.txt(96, yy + 3, t, 9, ACC if act else '#5b6a78', 'start', '600' if act else '400')

    # ---- 右：控制与供电
    p.txt(1210, 152, '控制与供电', 11, INK, 'start', '700')
    p.txt(1210, 170, '信号虚线 · 电力实线', 8, '#9aa7b4')
    ctl = ['220 V → 12 V / 5 A', '急停（切电机域 ≤50 ms）', 'ESP32-S3 · 双 UART',
           '总线 A：体侧 9 节点 SCS', '总线 B：底座 1 节点 STS',
           '1 Mbps · 100 Hz · 35 B 帧', 'eFuse 3 A / 2 A 分支', '机械挡块 ×6 先于手办']
    y0 = 200
    p.line(1226, y0 - 14, 1226, y0 + 28 * (len(ctl) - 1) + 6, '#dbe3ea', 1.2)
    for i, t in enumerate(ctl):
        yy = y0 + i * 28
        p.circle(1226, yy + 3, 2.6, BLU, 'none')
        p.txt(1242, yy + 3, t, 9, '#5b6a78')
    p.line(1210, 430, 1536, 430, '#e2e8ee', 1)
    p.txt(1210, 454, '10 只舵机 · 15 个被动自由度', 9.5, INK, 'start', '600')
    for i, t in enumerate(['整机 1,271 g（旋转体 671 g）', '抗倾覆 14.8×　CoM 高 7.8 mm',
                           '最小力矩余量 1.91×（上臂夹）']):
        p.txt(1210, 476 + i * 19, t, 8.5, '#7b8794')

    # ---- 页脚
    p.line(64, 840, 1536, 840, '#e2e8ee', 1)
    p.txt(64, 864, '● R 转动　◆ P 移动　· F 固定　■ 舵机　灰虚 = 被动（摩擦 / 重力 / 手办自身）', 8.5, '#9aa7b4')
    p.txt(1536, 864, '点线构成 · 无外观件', 8.5, '#c3ccd6', 'end')
    p.save('fig20-overview.svg')


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    fig17()
    fig18()
    fig19()
    fig20()
