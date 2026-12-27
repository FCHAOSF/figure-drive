#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""FD-SK-F15 v0 图纸生成：fig1 布局 / fig2 拓扑 / fig3 动作分步
    python3 fig-skeleton.py   → figs/*.svg + anim.html
数字全部读 summary.json（与 calc-skeleton.py 同源）。
"""
import json, math, os

HERE = os.path.dirname(os.path.abspath(__file__))
S = json.load(open(os.path.join(HERE, 'summary.json'), encoding='utf-8'))
FIG, GEO = S['FIG'], S['GEO']
OUT = os.path.join(HERE, 'figs'); os.makedirs(OUT, exist_ok=True)

CSS = """
.fr{fill:#eef1f4;stroke:#2b2b2b;stroke-width:1.1}
.pt{fill:#cfd9e2;stroke:#1d1d1d;stroke-width:1.1}
.sil{fill:#e3e7ea;stroke:#2b2b2b;stroke-width:1.1}
.act{fill:#f6d6c8;stroke:#8a3b1e;stroke-width:1.0}
.fix{fill:#f2e2b8;stroke:#7a5a12;stroke-width:1.0}
.frame{fill:#c9d4dd;stroke:#12324a;stroke-width:1.1}
.hid{fill:none;stroke:#7a8794;stroke-width:1;stroke-dasharray:5 3}
.ax{fill:none;stroke:#c0392b;stroke-width:1;stroke-dasharray:10 3 2 3}
.dm{fill:none;stroke:#1f6feb;stroke-width:0.9}
.lead{fill:none;stroke:#8a8a8a;stroke-width:0.8}
.ts{font-size:10.5px;fill:#444}
.td{font-size:10.5px;fill:#1f6feb}
.h{font-size:14px;fill:#111;font-weight:700}
.ttl{font-size:19px;fill:#111;font-weight:700}
.nt{font-size:10.5px;fill:#222}
.big{font-size:12px;fill:#111;font-weight:700}
"""

def esc(t): return t.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')

class P:
    def __init__(s, w, h): s.w, s.h, s.o = w, h, []
    def add(s, x): s.o.append(x)
    def line(s, x1, y1, x2, y2, cls='dm'):
        s.add(f'<line class="{cls}" x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}"/>')
    def rect(s, x, y, w, h, cls='pt', r=0):
        s.add(f'<rect class="{cls}" x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{r}"/>')
    def circ(s, cx, cy, r, cls='act'):
        s.add(f'<circle class="{cls}" cx="{cx:.1f}" cy="{cy:.1f}" r="{r:.1f}"/>')
    def path(s, d, cls='sil', w=None):
        st = f' stroke-width="{w}"' if w else ''
        s.add(f'<path class="{cls}" d="{d}"{st}/>')
    def txt(s, x, y, t, cls='ts', anchor='start'):
        s.add(f'<text class="{cls}" x="{x:.1f}" y="{y:.1f}" text-anchor="{anchor}">{esc(t)}</text>')
    def svg(s, title):
        return (f'<?xml version="1.0" encoding="UTF-8"?>\n<svg xmlns="http://www.w3.org/2000/svg" '
                f'width="{s.w}" height="{s.h}" viewBox="0 0 {s.w} {s.h}" '
                f'font-family="Noto Sans CJK SC, Source Han Sans SC, Microsoft YaHei, sans-serif">'
                f'<defs><style>{CSS}</style></defs><rect width="{s.w}" height="{s.h}" fill="#fff"/>'
                f'<text class="ttl" x="26" y="36">{esc(title)}</text>'
                f'<text class="ts" x="26" y="55">单位 mm · 比例约 1:1.7（视图，示意）· 未注公差 ±0.3 · 2026-12-27 · FD-SK-F15 v0.1</text>'
                f'<line x1="20" y1="66" x2="{s.w-20}" y2="66" stroke="#111" stroke-width="1.2"/>'
                + ''.join(s.o) + '</svg>')

# ---------------------------------------------------------------- 几何：侧视 (y,z)
K = 1.55
def sx(y): return 260 + y * K
def sy(z): return 470 - z * K

def fig_side(p, sh=0.0, el=8.0, headp=0.0, fill='sil', op=1.0):
    """手办侧视：sh 肩前抬、el 肘屈、headp 低头（deg）"""
    g = f' opacity="{op}"' if op < 1 else ''
    p.add(f'<g{g}>')
    # 头
    hx, hy = sx(0), sy(135)
    p.circ(hx, hy, 11 * K * 0.62, fill)
    p.line(sx(-3), sy(126), sx(-3), sy(124), 'dm')
    # 躯干（肩 119 → 腰 101 → 骨盆 68）
    p.path(f'M{sx(-9):.1f},{sy(126):.1f} L{sx(9):.1f},{sy(126):.1f} '
           f'L{sx(8):.1f},{sy(101):.1f} L{sx(9):.1f},{sy(70):.1f} L{sx(-9):.1f},{sy(70):.1f} '
           f'L{sx(-8):.1f},{sy(101):.1f} Z', fill)
    # 裙（145 手办：裙装遮髋）
    p.path(f'M{sx(-9):.1f},{sy(70):.1f} L{sx(9):.1f},{sy(70):.1f} L{sx(14):.1f},{sy(56):.1f} '
           f'L{sx(-14):.1f},{sy(56):.1f} Z', fill)
    # 腿
    p.line(sx(0), sy(58), sx(0), sy(39), 'dm'); p.line(sx(0), sy(39), sx(0), sy(9), 'dm')
    p.line(sx(-4), sy(9), sx(12), sy(9), 'dm')
    # 臂（肩 → 肘 → 腕 → 手）
    th = math.radians(sh); a = th + math.radians(el)
    ex, ez = 27 * math.sin(th), 119 - 27 * math.cos(th)
    wx, wz = ex + 21 * math.sin(a), ez - 21 * math.cos(a)
    p.line(sx(0), sy(119), sx(ex), sy(ez), 'dm')
    p.line(sx(ex), sy(ez), sx(wx), sy(wz), 'dm')
    p.line(sx(wx), sy(wz), sx(wx + 6 * math.sin(a)), sy(wz - 6 * math.cos(a)), 'dm')
    p.circ(sx(ex), sy(ez), 2.4, 'dm2' if False else 'dm')
    p.add('</g>')

def machine_side(p):
    # 底座 / 转台
    p.rect(sx(-100), sy(-92), 200 * K, 8 * K, 'frame', 6)
    p.txt(sx(-100), sy(-96), 'B1 底板 200×200×8（含 120 g 配重）', 'ts')
    p.rect(sx(-80), sy(-38), 160 * K, 6 * K, 'frame', 3)
    p.rect(sx(-23), sy(-32), 46 * K, 27 * K, 'frame')
    p.rect(sx(-70), sy(-5), 140 * K, 5 * K, 'frame', 3)
    p.txt(sx(72), sy(-2), '平台盘 Ø140（z=0）', 'ts')
    p.circ(sx(0), sy(-49), 4 * K, 'act')
    p.rect(sx(-6), sy(-84), 12 * K, 36 * K, 'act')
    p.txt(sx(8), sy(-70), 'STS3215 + 6810', 'ts')
    # 立柱 + 滑台 + 悬伸
    p.rect(sx(-70), sy(140), 16 * K, 172 * K, 'pt')
    p.txt(sx(-98), sy(40), '2020×172', 'ts')
    p.rect(sx(-74), sy(98), 28 * K, 16 * K, 'frame', 2)
    p.line(sx(-46), sy(90), sx(-19), sy(90), 'dm')
    p.line(sx(-46), sy(112), sx(-19), sy(112), 'dm')
    p.txt(sx(-47), sy(86), '悬伸杆 ×2', 'ts')
    # 背架 E0 + 夹具
    p.rect(sx(-19), sy(152), 6 * K, 100 * K, 'pt')
    p.rect(sx(-13), sy(113), 4 * K, 46 * K, 'fix')
    p.line(sx(-9), sy(90), sx(0), sy(90), 'ax')
    p.txt(sx(-40), sy(120), 'B 接口板 46×46', 'ts')
    p.txt(sx(-40), sy(126), 'A 插头 Ø3 → 背孔 z=90', 'ts')
    # 胸环：240° 弧，后侧开口让 E0
    p.add(f'<path d="M{sx(20*math.cos(math.radians(120))):.1f},{sy(101+20*math.sin(math.radians(120))):.1f} '
          f'A{20*K:.1f},{20*K:.1f} 0 1 1 {sx(20*math.cos(math.radians(-120))):.1f},'
          f'{sy(101+20*math.sin(math.radians(-120))):.1f}" fill="none" stroke="#8a3b1e" stroke-width="3.4"/>')
    p.txt(sx(22), sy(96), '胸环 Ø40（yaw ±22°）', 'ts')
    p.txt(sx(22), sy(90), '后侧开口 120°，2 滚轮 + 前 1 滚轮', 'ts')
    # 肩桥 + pod（pitch 轴过肩心，abduct 轴在肩后）
    p.rect(sx(-19), sy(123), 14 * K, 8 * K, 'pt')
    p.rect(sx(-8), sy(129), 16 * K, 20 * K, 'act', 2)
    p.txt(sx(10), sy(127), '肩 pod（abduct + pitch）', 'ts')
    p.rect(sx(-18), sy(104), 10 * K, 16 * K, 'act', 2)
    p.txt(sx(-46), sy(100), '肘舵机（在上臂侧）', 'ts')
    p.rect(sx(-24), sy(126), 6 * K, 12 * K, 'frame', 1)
    p.txt(sx(-46), sy(134), '肩配重 18 g', 'ts')
    # 头架
    p.path(f'M{sx(-19):.1f},{sy(152):.1f} L{sx(-19):.1f},{sy(158):.1f} L{sx(-3):.1f},{sy(158):.1f} '
           f'L{sx(-3):.1f},{sy(149):.1f}', 'pt')
    p.rect(sx(-16), sy(153), 10 * K, 7 * K, 'act', 1)
    p.txt(sx(-2), sy(162), '头架（yaw+pitch）', 'ts')
    # 拉线
    p.path(f'M{sx(-16):.1f},{sy(110):.1f} C{sx(-30):.1f},{sy(106):.1f} {sx(-22):.1f},{sy(98):.1f} '
           f'{sx(-14):.1f},{sy(101):.1f}', 'hid')
    p.txt(sx(-46), sy(108), '躯干 yaw 拉线 2:1', 'ts')

def view_frame(p, x, y, w, h, title):
    p.rect(x, y, w, h, 'none', 0)
    p.add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="none" stroke="#ddd"/>')
    p.txt(x + 8, y + 16, title, 'h')

# ---------------------------------------------------------------- fig1 布局
def fig1():
    K = 1.72
    def sx(y): return 250 + y * K
    def sy(z): return 520 - z * K
    p = P(1520, 960)
    p.add('<style>.limb{fill:none;stroke:#2b2b2b;stroke-width:5;stroke-linecap:round}'
          '.n{fill:#c0392b;stroke:#fff;stroke-width:1}</style>')

    # ---------------- A 侧视
    p.add('<rect x="20" y="80" width="450" height="640" fill="none" stroke="#ddd"/>')
    p.txt(32, 100, 'A 侧视（y–z，+y = 手办正前）', 'h')
    p.line(30, sy(0), 462, sy(0), 'dm')
    p.txt(34, sy(0) - 5, 'z=0 平台面', 'td')
    # 底座
    p.rect(sx(-100), sy(-92), 200 * K, 8 * K, 'frame', 6)
    p.rect(sx(-80), sy(-38), 160 * K, 6 * K, 'frame', 3)
    p.rect(sx(-70), sy(-5), 140 * K, 5 * K, 'frame', 3)
    p.rect(sx(-23), sy(-32), 46 * K, 27 * K, 'frame')
    p.circ(sx(0), sy(-49), 4 * K, 'act')
    p.rect(sx(-6), sy(-84), 12 * K, 36 * K, 'act')
    # 立柱/滑台/悬伸
    p.rect(sx(-70), sy(140), 16 * K, 172 * K, 'pt')
    p.rect(sx(-74), sy(98), 28 * K, 16 * K, 'frame', 2)
    p.line(sx(-46), sy(90), sx(-19), sy(90), 'dm')
    p.line(sx(-46), sy(112), sx(-19), sy(112), 'dm')
    # E0 + 夹具
    p.rect(sx(-19), sy(152), 6 * K, 100 * K, 'pt')
    p.rect(sx(-13), sy(113), 4 * K, 46 * K, 'fix')
    p.line(sx(-9), sy(90), sx(0), sy(90), 'ax')
    # 胸环
    p.add(f'<path d="M{sx(20*math.cos(math.radians(120))):.1f},{sy(101+20*math.sin(math.radians(120))):.1f} '
          f'A{20*K:.1f},{20*K:.1f} 0 1 1 {sx(20*math.cos(math.radians(-120))):.1f},'
          f'{sy(101+20*math.sin(math.radians(-120))):.1f}" fill="none" stroke="#8a3b1e" stroke-width="3.4"/>')
    # 肩桥/pod/肘/配重/头架
    p.rect(sx(-19), sy(123), 14 * K, 8 * K, 'pt')
    p.rect(sx(-8), sy(129), 16 * K, 20 * K, 'act', 2)
    p.rect(sx(-18), sy(104), 10 * K, 16 * K, 'act', 2)
    p.rect(sx(-25), sy(126), 6 * K, 12 * K, 'frame', 1)
    p.path(f'M{sx(-19):.1f},{sy(152):.1f} L{sx(-19):.1f},{sy(158):.1f} L{sx(-4):.1f},{sy(158):.1f} '
           f'L{sx(-4):.1f},{sy(149):.1f}', 'pt')
    p.rect(sx(-16), sy(153), 10 * K, 7 * K, 'act', 1)
    p.path(f'M{sx(-16):.1f},{sy(110):.1f} C{sx(-30):.1f},{sy(106):.1f} {sx(-22):.1f},{sy(98):.1f} '
           f'{sx(-14):.1f},{sy(101):.1f}', 'hid')
    # 手办
    p.circ(sx(0), sy(135), 9 * K, 'sil')
    p.path(f'M{sx(-9):.1f},{sy(126):.1f} L{sx(9):.1f},{sy(126):.1f} L{sx(8):.1f},{sy(101):.1f} '
           f'L{sx(9):.1f},{sy(70):.1f} L{sx(-9):.1f},{sy(70):.1f} L{sx(-8):.1f},{sy(101):.1f} Z', 'sil')
    p.path(f'M{sx(-9):.1f},{sy(70):.1f} L{sx(9):.1f},{sy(70):.1f} L{sx(15):.1f},{sy(53):.1f} '
           f'L{sx(-15):.1f},{sy(53):.1f} Z', 'sil')
    p.line(sx(2), sy(58), sx(2), sy(9), 'limb'); p.line(sx(-4), sy(9), sx(12), sy(9), 'limb')
    p.line(sx(3), sy(119), sx(3), sy(92), 'limb'); p.line(sx(3), sy(92), sx(3), sy(71), 'limb')
    # 尺寸链
    p.line(452, sy(0), 452, sy(145), 'dm'); p.txt(455, sy(70), '145', 'td')
    p.line(430, sy(0), 430, sy(9), 'dm'); p.txt(432, sy(4), '9', 'ts')
    p.line(30, sy(-92), 30, sy(0), 'dm'); p.txt(34, sy(-46), '92', 'td')
    def N(n, x, y):
        p.add(f'<circle class="n" cx="{x:.0f}" cy="{y:.0f}" r="8"/>')
        p.txt(x, y + 3.6, str(n), 'ts', 'middle')
    N(1, sx(-30), sy(-88)); N(2, sx(0), sy(-72)); N(3, sx(-62), sy(120))
    N(4, sx(-16), sy(133)); N(5, sx(0), sy(121)); N(6, sx(30), sy(101))
    N(7, sx(10), sy(112)); N(8, sx(-30), sy(158)); N(9, sx(8), sy(90)); N(10, sx(-12), sy(118))

    # ---------------- B 俯视
    p.add('<rect x="490" y="80" width="420" height="470" fill="none" stroke="#ddd"/>')
    p.txt(502, 100, 'B 俯视（x–y）', 'h')
    k2 = 1.62
    def tx(x): return 700 + x * k2
    def ty(y): return 320 - y * k2
    p.rect(tx(-100), ty(100), 200 * k2, 200 * k2, 'frame', 8)
    p.add(f'<circle cx="{tx(0):.1f}" cy="{ty(0):.1f}" r="{70*k2:.1f}" fill="none" stroke="#12324a"/>')
    p.add(f'<circle cx="{tx(0):.1f}" cy="{ty(0):.1f}" r="{90*k2:.1f}" fill="none" stroke="#c0392b" '
          f'stroke-dasharray="8 4"/>')
    p.rect(tx(-8), ty(70), 16 * k2, 16 * k2, 'pt')
    p.rect(tx(-23), ty(-9), 46 * k2, 4 * k2, 'fix')
    p.add(f'<circle cx="{tx(0):.1f}" cy="{ty(0):.1f}" r="{20*k2:.1f}" fill="none" stroke="#8a3b1e" stroke-width="3.2"/>')
    for sgn in (-1, 1):
        p.rect(tx(sgn * 32 - 10), ty(10), 20 * k2, 20 * k2, 'act', 2)
        p.line(tx(0), ty(0), tx(sgn * 32), ty(0), 'dm')
    p.circ(tx(0), ty(0), 9 * k2, 'sil')
    p.txt(tx(0), ty(-96), '底座 200×200', 'td', 'middle')
    p.txt(tx(96), ty(-46), '臂展包络 R90', 'td')
    p.txt(tx(96), ty(-30), '平台 Ø140', 'td')
    N(11, tx(-70), ty(-64)); N(12, tx(60), ty(-20)); N(13, tx(-6), ty(46))

    # ---------------- C 正视（缩比 inset）
    p.add('<rect x="930" y="80" width="250" height="470" fill="none" stroke="#ddd"/>')
    p.txt(942, 100, 'C 正视（x–z）', 'h')
    k3 = 1.05
    def fx(x): return 1055 + x * k3
    def fy(z): return 430 - z * k3
    p.rect(fx(-100), fy(-92), 200 * k3, 8 * k3, 'frame', 4)
    p.rect(fx(-70), fy(-5), 140 * k3, 5 * k3, 'frame', 3)
    p.rect(fx(-8), fy(140), 16 * k3, 172 * k3, 'pt')
    p.circ(fx(0), fy(135), 9 * k3, 'sil')
    p.path(f'M{fx(-9):.1f},{fy(126):.1f} L{fx(9):.1f},{fy(126):.1f} L{fx(8):.1f},{fy(101):.1f} '
           f'L{fx(9):.1f},{fy(70):.1f} L{fx(-9):.1f},{fy(70):.1f} L{fx(-8):.1f},{fy(101):.1f} Z', 'sil')
    p.path(f'M{fx(-9):.1f},{fy(70):.1f} L{fx(9):.1f},{fy(70):.1f} L{fx(15):.1f},{fy(53):.1f} '
           f'L{fx(-15):.1f},{fy(53):.1f} Z', 'sil')
    for sgn in (-1, 1):
        p.line(fx(sgn * 17), fy(119), fx(sgn * 21), fy(92), 'limb')
        p.line(fx(sgn * 21), fy(92), fx(sgn * 23), fy(71), 'limb')
        p.line(fx(sgn * 5), fy(54), fx(sgn * 6), fy(9), 'limb')
        p.rect(fx(sgn * 22 if sgn > 0 else -42), fy(129), 20 * k3, 20 * k3, 'act', 2)
    p.rect(fx(-25), fy(158), 50 * k3, 7 * k3, 'pt')
    p.line(fx(-42), fy(110), fx(42), fy(110), 'dm')
    p.txt(fx(0), fy(107), '包络 84', 'td', 'middle')
    p.txt(942, 566, '头 |x|≤11 / pod 内缘 |x|=22 → 11 mm', 'ts')

    # ---------------- D 标注表
    p.txt(930, 590, 'D 标注', 'h')
    items = [(1, '底板 200×200×8 + 120 g 配重钢板'), (2, 'STS3215 + 6810ZZ/51106 + Ø160 转台盘'),
             (3, '2020×172 立柱 + 滑台（z=90±12）'), (4, '肩桥（随胸环旋转）'),
             (5, '肩 pod：abduct 轴在肩后、pitch 轴过肩心'), (6, '胸环 Ø40：3 滚轮 + 3 硅胶垫，yaw ±22°'),
             (7, '肘舵机：机身在上臂侧，轴对齐肘心'), (8, '头架：yaw 座 + pitch 托，颈环夹持'),
             (9, '夹具 FD-M2F-01：A 插头 + B 板 + 腰托 + 保险环'), (10, '肩配重 18 g（配平外骨骼臂）'),
             (11, '立柱中心 y=−62（在 Ø160 转台内）'), (12, '臂展包络 R90（含枪）'), (13, 'B 板 46×46（复用 FD-M1 1.2）')]
    for i, (n, t) in enumerate(items):
        col, row = i // 7, i % 7
        x = 930 + col * 290
        y = 610 + row * 17
        p.add(f'<circle class="n" cx="{x+7}" cy="{y-4}" r="7"/>')
        p.txt(x + 7, y - 0.6, str(n), 'ts', 'middle')
        p.txt(x + 20, y, t, 'ts')
    p.txt(930, 760, 'E 三条口径', 'h')
    for i, t in enumerate(['① 手办 145 mm 站姿：足底离台面 2.0±0.5 mm（悬吊），台面自转不拖脚。',
                           '② 图中手办为 v0 参考块，只表达重心与关节位置，不代表外形。',
                           '③ 夹持件全部为硅胶垫（A30–40，厚 1.5），单片 ≤4.8 N，面压 ≤0.075 MPa。']):
        p.txt(930, 782 + i * 17, t, 'ts')
    open(os.path.join(OUT, 'fig1-layout.svg'), 'w', encoding='utf-8').write(
        p.svg('FD-SK-F15 v0 · 骨架级整机布局'))

# ---------------------------------------------------------------- fig2 拓扑
def fig2():
    p = P(1400, 900)
    p.txt(26, 100, 'A 运动链（T0 → T9）', 'h')
    nodes = [
        (0, 'T0 底板', '固定于桌面', 0), (1, 'T1 转台+立柱+滑台', 'base_yaw ±140°', 1),
        (2, 'T2 背架 E0 + 夹具', '手办骨盆 6 DOF 固定', 2),
        (3, 'T3 胸环', 'waist_yaw ±22°（拉线 2:1）', 3),
        (4, 'T4 肩桥', '随胸旋转', 4), (5, 'T5 肩 pod abduct', '±(8…30)°', 5),
        (6, 'T6 肩 pitch 臂', '−12…110°', 6), (7, 'T7 上臂夹 → 手办上臂', '3 垫 4.8 N', 7),
        (8, 'T8 肘舵机 → 前臂夹', '5…120°', 7), (9, 'T9 头架', 'head yaw ±38 / pitch −20…25', 4),
    ]
    pos = {0: (100, 160), 1: (100, 250), 2: (100, 340), 3: (330, 340), 4: (330, 430),
           5: (330, 520), 6: (330, 610), 7: (330, 700), 8: (600, 700), 9: (600, 430)}
    for (i, name, sub, par) in nodes:
        x, y = pos[i]
        p.rect(x - 85, y - 26, 230, 46, 'frame' if i < 3 else 'pt', 4)
        p.txt(x - 75, y - 6, name, 'big')
        p.txt(x - 75, y + 12, sub, 'ts')
    for (i, name, sub, par) in nodes:
        if i == 0: continue
        x, y = pos[i]; px, py = pos[par]
        if abs(x - px) < 1:
            p.line(px, py + 20, x, y - 26, 'dm')
        else:
            my = (py + 20 + y - 26) / 2
            p.add(f'<polyline class="dm" points="{px},{py+20} {px},{my} {x},{my} {x},{y-26}"/>')
    p.txt(950, 170, 'B 24 个手办自由度 → 9 驱动 + 15 被动', 'h')
    groups = [('头 2', 'yaw/pitch', '2 驱动'), ('腰 2', 'yaw 驱动 / pitch 被动', '1 驱动'),
              ('肩 6', 'pitch+abduct 驱动 / twist 被动', '4 驱动'),
              ('肘 2', '驱动', '2 驱动'), ('腕 4', '摆动+轴向 全被动', '0'),
              ('髋 4', '不驱动（悬吊）', '0'), ('膝 2', '不驱动', '0'), ('踝 2', '不驱动', '0')]
    for i, (a, b, c) in enumerate(groups):
        yy = 200 + i * 34
        p.rect(950, yy - 16, 380, 26, 'pt' if c != '0' or '驱动' in c else 'sil', 3)
        p.txt(958, yy, a, 'big'); p.txt(1010, yy, b, 'ts'); p.txt(1250, yy, c, 'td')
    p.txt(950, 500, 'C 为什么这样切（三条）', 'h')
    notes = ['1. 执行器质量是主要载荷：SCS0009 20 g ≈ 手办整臂 7.5 g 的 2.7 倍，', '   所以肩两轴、肘舵机全部落在架上，上臂只有 26 g 且配平。',
             '2. 手办肩关节只承受 26 mN·m（上限 60），肘 11 mN·m（上限 30）。',
             '3. 腿不驱动：悬吊 2 mm，台面无拖拽（S7 不触发），腿由手办自锁。']
    for i, t in enumerate(notes): p.txt(950, 524 + i * 17, t, 'ts')
    p.txt(950, 620, 'D 力矩上限（按槽位下发，S8）', 'h')
    caps = [('head', '0.030 N·m', '3× 摩擦 0.010'), ('waist', '0.060', '3× 0.020'),
            ('shoulder', '0.060', '3× 0.020'), ('elbow', '0.030', '3× 0.010'),
            ('base', '3.0', '不作用于手办')]
    for i, (a, b, c) in enumerate(caps):
        yy = 644 + i * 17
        p.txt(950, yy, a, 'ts'); p.txt(1040, yy, b, 'td'); p.txt(1160, yy, c, 'ts')
    p.txt(950, 760, 'E 与 R3 的关系', 'h')
    p.txt(950, 782, '槽位号/总线 ID 完全沿用 rig_FD-R3-FULL：用 1,2,3,5,6,8,10,11,13 + 25。', 'ts')
    p.txt(950, 799, '稀疏帧 9 节点 → 35 B；T1(13 槽) 是 47 B。同一套 .rig/.fdj 格式。', 'ts')
    open(os.path.join(OUT, 'fig14-topology.svg'), 'w', encoding='utf-8').write(
        p.svg('FD-SK-F15 v0 · 运动链与自由度分配'))

# ---------------------------------------------------------------- fig3 动作分步
def fig3():
    p = P(1500, 800)
    m = S['motions']['A1']
    ts = [0.0, 0.55, 1.55, 2.05, 2.85, 4.50]
    labels = ['① 待机 0 s', '② 预备 0.55 s', '③ 右臂就位 1.55 s', '④ 左臂就位 2.05 s',
              '⑤ 保持 2.85 s', '⑥ 复位 4.50 s']
    def interp(t):
        tr = m['tracks']
        if t <= tr[0][0]: return tr[0][1]
        if t >= tr[-1][0]: return tr[-1][1]
        for i in range(len(tr) - 1):
            t0, a = tr[i]; t1, b = tr[i + 1]
            if t0 <= t <= t1:
                u = (t - t0) / (t1 - t0); w = 0.5 - 0.5 * math.cos(math.pi * u)
                return {k: a[k] + (b[k] - a[k]) * w for k in a}
        return tr[-1][1]
    for i, t in enumerate(ts):
        q = interp(t)
        ox = 20 + (i % 3) * 490
        oy = 90 + (i // 3) * 310
        p.add(f'<g transform="translate({ox},{oy})">')
        p.add('<rect x="0" y="0" width="470" height="296" fill="#fcfcfd" stroke="#ddd"/>')
        p.txt(12, 18, labels[i], 'h')
        k = 1.92
        def X(y): return 235 + y * k
        def Y(z): return 272 - (z - 68) * k
        # 骨盆参考线（膝下不画）
        p.line(20, Y(68), 450, Y(68), 'hid')
        p.txt(330, Y(68) - 6, '髋（膝下未画）', 'ts')
        # 躯干 + 头 + 颈
        p.path(f'M{X(-8):.1f},{Y(126):.1f} L{X(8):.1f},{Y(126):.1f} L{X(9):.1f},{Y(70):.1f} '
               f'L{X(-9):.1f},{Y(70):.1f} L{X(-8):.1f},{Y(101):.1f} Z', 'sil')
        p.line(X(0), Y(126), X(0), Y(129), 'limb')
        p.circ(X(0), Y(136), 9 * k * 0.72, 'sil')
        p.txt(330, 40, f"head  yaw {q['head_yaw']:.0f}°  pitch {q['head_pitch']:.0f}°", 'td')
        p.txt(330, 56, f"waist yaw {q['waist_yaw']:.0f}°", 'td')
        p.txt(330, 72, f"base  yaw {q['base_yaw']:.0f}°", 'td')
        for side, sgn, col in (('L', -1, '#1f6feb'), ('R', 1, '#c0392b')):
            sh = q[f'sh_{side}_pitch']; el = q[f'elbow_{side}']
            th = math.radians(sh); a = th + math.radians(el)
            ex, ez = 27 * math.sin(th), 119 - 27 * math.cos(th)
            wx, wz = ex + 21 * math.sin(a), ez - 21 * math.cos(a)
            hx, hz = wx + 6 * math.sin(a), wz - 6 * math.cos(a)
            p.add(f'<polyline points="{X(0):.1f},{Y(119):.1f} {X(ex):.1f},{Y(ez):.1f} '
                  f'{X(wx):.1f},{Y(wz):.1f} {X(hx):.1f},{Y(hz):.1f}" fill="none" stroke="{col}" '
                  f'stroke-width="4.5" stroke-linecap="round" stroke-linejoin="round"/>')
            p.circ(X(ex), Y(ez), 3.4, 'act')
            p.txt(24, 244 + (0 if side == 'R' else 16),
                  f"{'右' if side=='R' else '左'}臂  shoulder {sh:.0f}° / elbow {el:.0f}°", 'td')
        p.add('</g>')
    p.txt(26, 776, '注：A1 全程最大关节速度 97 °/s、最大加速度 611 °/s²；余弦缓动，段内无速度台阶。'
                   '红色右臂（持枪手），蓝色左臂（托枪手）。', 'ts')
    open(os.path.join(OUT, 'fig16-storyboard.svg'), 'w', encoding='utf-8').write(
        p.svg('A1 举枪瞄准 · 分步示意（侧视，躯干为参考）'))

# ---------------------------------------------------------------- 动画
def anim():
    js = json.dumps(S['motions'], ensure_ascii=False)
    html = """<!DOCTYPE html><html lang="zh-CN"><head><meta charset="utf-8">
<title>FD-SK-F15 v0 动作演示</title>
<style>
body{margin:0;background:#0f1216;color:#dfe6ee;font:14px/1.55 "Noto Sans CJK SC",system-ui,sans-serif}
header{padding:16px 22px;border-bottom:1px solid #232a33}
h1{margin:0;font-size:17px} .sub{color:#7f8c9b;font-size:12px;margin-top:4px}
.wrap{display:flex;gap:16px;padding:16px 22px;flex-wrap:wrap}
.card{background:#151a20;border:1px solid #232a33;border-radius:10px;padding:10px}
canvas{display:block;background:#0b0e12;border-radius:6px}
.side{width:404px}
button{background:#1d2630;color:#dfe6ee;border:1px solid #2f3b48;border-radius:6px;
padding:6px 12px;cursor:pointer;font-size:13px;margin:0 4px 4px 0}
button.on{background:#2d6cdf;border-color:#2d6cdf}
input[type=range]{width:100%}
table{border-collapse:collapse;font-size:12px}td,th{padding:3px 8px;border-bottom:1px solid #222a33;text-align:right}
th{color:#8c9aa8;font-weight:400}td:first-child{text-align:left}
.k{color:#8c9aa8}.v{color:#e8eef5}
.bar{height:5px;background:#1d2630;border-radius:3px;overflow:hidden;margin-top:3px}
.bar>i{display:block;height:100%;background:#2d6cdf}
</style></head><body>
<header><h1>FD-SK-F15 v0 · 骨架级整机动作演示</h1>
<div class="sub">figma 早濑优香 145 mm / 75 g · 9 驱动 DOF + 底座 · 侧视与俯视同步 · 数据同源 motions.json</div></header>
<div class="wrap">
 <div class="card side"><canvas id="side" width="404" height="440"></canvas></div>
 <div class="card side" style="width:364px"><canvas id="top" width="360" height="440"></canvas></div>
 <div class="card" style="min-width:300px;flex:1">
   <div id="btns"></div>
   <div style="margin:10px 0 4px"><input id="scrub" type="range" min="0" max="1000" value="0"></div>
   <div class="k" id="clock">t = 0.00 s</div>
   <table id="tab"></table>
   <div class="k" style="margin-top:10px;font-size:11px;line-height:1.5">
   侧视：+y 手办正前；俯视：+x 右手办侧。灰＝手办，红／蓝＝左右臂链，橙＝执行器。<br>
   底座 yaw 在俯视里整体旋转；腰部 yaw 只转肩线与头，不转骨盆。
   </div>
 </div>
</div>
<script>
const M = __MOTIONS__;
const J = ['head_yaw','head_pitch','waist_yaw','base_yaw','sh_L_pitch','sh_L_roll','elbow_L','sh_R_pitch','sh_R_roll','elbow_R'];
let cur='A1', t=0, playing=true, key='A1';
function interp(tr,t){if(t<=tr[0][0])return tr[0][1];if(t>=tr[tr.length-1][0])return tr[tr.length-1][1];
 for(let i=0;i<tr.length-1;i++){const[a,x]=tr[i],[b,y]=tr[i+1];if(t>=a&&t<=b){const u=(t-a)/(b-a),w=.5-.5*Math.cos(Math.PI*u);
 const o={};for(const k in x)o[k]=x[k]+(y[k]-x[k])*w;return o;}}return tr[tr.length-1][1];}
const btns=document.getElementById('btns');
for(const k in M){const b=document.createElement('button');b.textContent=k+' '+M[k].name;
 b.onclick=()=>{cur=k;t=0;playing=true;paintBtns();};btns.appendChild(b);}
function paintBtns(){[...btns.children].forEach((b,i)=>b.className=(Object.keys(M)[i]===cur)?'on':'');}
paintBtns();
const scrub=document.getElementById('scrub');
scrub.oninput=()=>{t=scrub.value/1000*M[cur].dur;playing=false;};
const sd=document.getElementById('side').getContext('2d');
const td=document.getElementById('top').getContext('2d');
function arm(g,sx,sy,k,q,side,sgn,col){
 const sh=q['sh_'+side+'_pitch'],el=q['elbow_'+side];
 const th=sh*Math.PI/180,a=th+el*Math.PI/180;
 const ex=27*Math.sin(th),ez=119-27*Math.cos(th);
 const wx=ex+21*Math.sin(a),wz=ez-21*Math.cos(a);
 g.strokeStyle=col;g.lineWidth=4.5;g.lineCap='round';g.lineJoin='round';
 g.beginPath();g.moveTo(sx,sy);g.lineTo(sx+ex*k,sy-ez*k*0+ (119-ez)*k);
 g.lineTo(sx+wx*k,sy+(119-wz)*k);g.stroke();
 g.fillStyle='#e8a07c';g.beginPath();g.arc(sx+ex*k,sy+(119-ez)*k,3.2,0,7);g.fill();
}
function drawSide(q){
 const g=sd,W=404,H=440;g.clearRect(0,0,W,H);
 const k=1.35, ox=205, oy=300;
 const X=y=>ox+y*k, Y=z=>oy-z*k;
 g.strokeStyle='#243040';g.lineWidth=1;
 g.beginPath();g.moveTo(20,Y(0));g.lineTo(W-14,Y(0));g.stroke();
 g.fillStyle='#2a3542';g.fillRect(X(-100),Y(-84),200*k,8*k);      // 底板
 g.fillStyle='#1d2630';g.fillRect(X(-80),Y(-32),160*k,6*k);       // 转台盘
 g.fillStyle='#1d2630';g.fillRect(X(-70),Y(0),140*k,5*k);         // 平台
 g.fillStyle='#26313d';g.fillRect(X(-70),Y(140),16*k,172*k);      // 立柱
 g.fillStyle='#33404e';g.fillRect(X(-74),Y(98),28*k,16*k);        // 滑台
 g.fillStyle='#3c4a59';g.fillRect(X(-19),Y(152),6*k,100*k);       // E0
 g.fillStyle='#8a6a1e';g.fillRect(X(-13),Y(113),4*k,46*k);        // B 板
 g.fillStyle='#a35a20';g.fillRect(X(-8),Y(129),16*k,20*k);        // 肩 pod
 g.fillStyle='#a35a20';g.fillRect(X(-18),Y(104),10*k,16*k);       // 肘舵机
 g.fillStyle='#5b6a78';g.fillRect(X(-25),Y(126),6*k,12*k);        // 配重
 g.fillStyle='#3c4a59';g.fillRect(X(-19),Y(158),15*k,7*k);        // 头架梁
 g.fillStyle='#a35a20';g.fillRect(X(-16),Y(153),10*k,7*k);        // 头舵机
 // 胸环（先画，被身体遮住前半）
 g.strokeStyle='#b5651d';g.lineWidth=3;g.beginPath();
 g.arc(X(0),Y(101),20*k,-2.1,2.1);g.stroke();
 // 悬伸杆
 g.strokeStyle='#5b6a78';g.lineWidth=2;
 g.beginPath();g.moveTo(X(-46),Y(90));g.lineTo(X(-19),Y(90));g.stroke();
 g.beginPath();g.moveTo(X(-46),Y(112));g.lineTo(X(-19),Y(112));g.stroke();
 // 手办
 g.fillStyle='#cfd8e2';
 g.beginPath();g.ellipse(X(0),Y(135),9*k,10*k,0,0,7);g.fill();
 g.beginPath();g.moveTo(X(-9),Y(126));g.lineTo(X(9),Y(126));g.lineTo(X(9),Y(70));
 g.lineTo(X(-9),Y(70));g.closePath();g.fill();
 g.beginPath();g.moveTo(X(-9),Y(70));g.lineTo(X(9),Y(70));g.lineTo(X(15),Y(53));
 g.lineTo(X(-15),Y(53));g.closePath();g.fill();
 g.strokeStyle='#9aa7b4';g.lineWidth=5;g.lineCap='round';
 g.beginPath();g.moveTo(X(0),Y(56));g.lineTo(X(0),Y(0));g.stroke();
 g.beginPath();g.moveTo(X(-4),Y(0));g.lineTo(X(12),Y(0));g.stroke();
 g.strokeStyle='#9aa7b4';g.lineWidth=4;
 g.beginPath();g.moveTo(X(0),Y(126));g.lineTo(X(0),Y(127));g.stroke();
 arm(g,X(0),Y(119),k,q,'R',1,'#e05a4a');arm(g,X(0),Y(119),k,q,'L',-1,'#4b8ef0');
 g.fillStyle='#8c9aa8';g.font='12px sans-serif';
 g.fillText('侧视  y→前  z↑',14,24);
 g.fillText('head '+q.head_pitch.toFixed(0)+'°   waist '+q.waist_yaw.toFixed(0)+'°',14,42);
}
function drawTop(q){
 const g=td,W=400,H=440;g.clearRect(0,0,W,H);
 const k=1.45,cx=200,cy=215;
 g.save();g.translate(cx,cy);g.rotate(-q.base_yaw*Math.PI/180);
 g.strokeStyle='#243040';g.lineWidth=1;g.strokeRect(-100*k,-100*k,200*k,200*k);
 g.strokeStyle='#2a3542';g.beginPath();g.arc(0,0,60*k,0,7);g.stroke();
 g.fillStyle='#26313d';g.fillRect(-8*k,-84*k,16*k,16*k);
 g.fillStyle='#4a3a22';g.fillRect(-23*k,-24*k,46*k,8*k);
 g.strokeStyle='#b5651d';g.lineWidth=3;g.beginPath();g.arc(0,0,20*k,0,7);g.stroke();
 // 肩线随腰转
 g.save();g.rotate(-q.waist_yaw*Math.PI/180);
 g.strokeStyle='#dfe6ee';g.lineWidth=3;g.beginPath();g.moveTo(-15*k,0);g.lineTo(15*k,0);g.stroke();
 const abL=-q.sh_L_roll,abR=-q.sh_R_roll;
 g.fillStyle='#e8a07c';
 g.beginPath();g.arc(-30*k,0,5,0,7);g.fill();g.beginPath();g.arc(30*k,0,5,0,7);g.fill();
 // 手臂在俯视里的投影（由 pitch 决定前伸量）
 const pr=Math.sin(q.sh_L_pitch*Math.PI/180)*30*k;
 g.strokeStyle='#4b8ef0';g.lineWidth=3;g.beginPath();g.moveTo(-15*k,0);
 g.lineTo(-34*k,-pr*0.7);g.stroke();
 const pr2=Math.sin(q.sh_R_pitch*Math.PI/180)*30*k;
 g.strokeStyle='#e05a4a';g.beginPath();g.moveTo(15*k,0);g.lineTo(34*k,-pr2*0.7);g.stroke();
 g.restore();
 // 头朝向
 g.save();g.rotate(-q.head_yaw*Math.PI/180);
 g.fillStyle='#cfd8e2';g.beginPath();g.arc(0,0,9*k,0,7);g.fill();
 g.strokeStyle='#0b0e12';g.lineWidth=2;g.beginPath();g.moveTo(0,0);g.lineTo(0,-9*k);g.stroke();
 g.restore();
 g.restore();
 g.fillStyle='#8c9aa8';g.font='12px sans-serif';
 g.fillText('俯视  base '+q.base_yaw.toFixed(0)+'°',16,26);
 g.fillStyle='#8c9aa8';g.fillText('虚线圆 R90 = 臂展包络',16,44);
}
const tab=document.getElementById('tab');
function drawTab(q,st){
 let h='<tr><th>关节</th><th>当前°</th><th>峰值速度 °/s</th></tr>';
 for(const j of J){h+=`<tr><td>${j}</td><td class="v">${q[j].toFixed(1)}</td><td>${(st[j]?.vmax||0).toFixed(0)}</td></tr>`;}
 tab.innerHTML=h;
}
let last=performance.now();
function loop(now){
 const dt=(now-last)/1000;last=now;
 if(playing){t+=dt;if(t>M[cur].dur)t=0;scrub.value=t/M[cur].dur*1000;}
 const q=interp(M[cur].tracks,t);
 drawSide(q);drawTop(q);drawTab(q,M[cur].stats||{});
 document.getElementById('clock').textContent='t = '+t.toFixed(2)+' s / '+M[cur].dur.toFixed(1)+' s';
 requestAnimationFrame(loop);
}
requestAnimationFrame(loop);
</script></body></html>"""
    html = html.replace('__MOTIONS__', js)
    open(os.path.join(HERE, 'anim.html'), 'w', encoding='utf-8').write(html)

fig1(); fig2(); fig3(); anim()
print('figs ok', os.listdir(OUT))
