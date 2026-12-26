"""
FigureDrive SIM-M · 运动学模型

坐标系
------
世界系 W：x = 手办右侧，y = 手办正面朝向，z = 竖直向上。原点是转台轴线与台面的交点。
手办站立在台面上，脚底 z=0（相对台面），腰 yaw/pitch 在 z = 0.600H 处。

链结构
------
W --[J13 BASE.YAW:Rz]--> 台面/立柱/横梁（旋转体）
      └ 腰托 --[J1 TORSO.YAW:Rz][J2 TORSO.PITCH:Rx]--> 躯干
            ├ 颈 --[J3 HEAD.YAW:Rz][J4 HEAD.PITCH:Rx]--> 头
            └ 肩 L/R --[J5/J9 SHOULDER.PITCH:Rx][J6/J10 SHOULDER.ROLL:Ry]
                  └ 肘 --[J7/J11 ELBOW:Rx] --> 腕 --[J8/J12 WRIST:Rx] --> 手
侧向约定：L 臂在 -x，R 臂在 +x；roll 正方向定义成"两臂都向外"，内部对 R 取反。
"""
import numpy as np
from . import config as C


# ------------------------------------------------------------------ 小工具
def rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def clamp_q(q):
    """限位裁剪（软限位再留 3° 由控制层做，此处只做机械限位）。"""
    return np.clip(np.asarray(q, float), C.LIMIT_LO, C.LIMIT_HI)


SIDES = {'L': -1.0, 'R': +1.0}


# ------------------------------------------------------------------ 正运动学
def fk(q_deg, H=C.H_NOM, geom=None):
    """返回场景字典：关键点、姿态矩阵、13 个关节的 (原点, 轴), 胶囊体列表。"""
    q = np.deg2rad(np.asarray(q_deg, float))
    g = geom or C.link_geometry(H)
    zt = C.Z_TABLE

    P, R = {}, {}
    P['origin'] = np.array([0.0, 0.0, 0.0])

    # ---- J13 转台
    R_base = rz(q[12])
    P['table_c'] = np.array([0.0, 0.0, zt])          # 台面中心
    P['plate_rim'] = np.array([0.0, C.TURNTABLE_D / 2, zt])

    def T(p):                                          # 台面系 -> 世界系
        return R_base @ np.asarray(p, float) + P['table_c']

    def Rf(M):                                         # 台面系姿态 -> 世界系
        return R_base @ M

    # ---- 立柱 / 电控舱（随台转，不随腰转）
    P['col_base'] = T([0, C.COLUMN_Y, 0.0])
    P['col_top'] = T([0, C.COLUMN_Y, C.COLUMN_TOP])
    P['ebox_c'] = T([0, (C.EBOX_Y0 + C.EBOX_Y1) / 2, (C.EBOX_Z0 + C.EBOX_Z1) / 2])

    # ---- 腰
    P['waist'] = T([0, 0, g['z_waist']])
    R_torso = Rf(rz(q[0]) @ rx(q[1]))
    P['shoulder_c'] = P['waist'] + R_torso @ np.array([0, 0, g['l_torso']])
    P['neck'] = P['waist'] + R_torso @ np.array([0, 0, g['z_neck'] - g['z_waist']])

    # ---- 头
    R_head = R_torso @ rz(q[2]) @ rx(q[3])
    P['head_c'] = P['neck'] + R_head @ np.array([0, 0, g['z_head'] - g['z_neck']])
    P['head_top'] = P['head_c'] + R_head @ np.array([0, 0, g['r_head']])

    # ---- 臂
    for s, (i_p, i_r, i_e, i_w) in (('L', (4, 5, 6, 7)), ('R', (8, 9, 10, 11))):
        sd = SIDES[s]
        sh = P['shoulder_c'] + R_torso @ np.array([sd * g['w_shoulder'], 0, 0])
        R_up = R_torso @ rx(q[i_p]) @ ry(-sd * q[i_r])
        el = sh + R_up @ np.array([0, 0, -g['l_upper']])
        R_fo = R_up @ rx(q[i_e])
        wr = el + R_fo @ np.array([0, 0, -g['l_fore']])
        R_ha = R_fo @ rx(q[i_w])
        he = wr + R_ha @ np.array([0, 0, -g['l_hand']])
        P[f'sh_{s}'], P[f'el_{s}'], P[f'wr_{s}'], P[f'hand_{s}'] = sh, el, wr, he
        R[f'up_{s}'], R[f'fore_{s}'], R[f'hand_{s}'] = R_up, R_fo, R_ha

    # ---- 13 个关节的原点与轴（供雅可比用）
    axes = {
        0: (P['waist'], Rf(np.eye(3))[:, 2]),
        1: (P['waist'], Rf(rz(q[0]))[:, 0]),
        2: (P['neck'], R_torso[:, 2]),
        3: (P['neck'], (R_torso @ rz(q[2]))[:, 0]),
        12: (P['table_c'], np.array([0.0, 0.0, 1.0])),
    }
    for s, (i_p, i_r, i_e, i_w) in (('L', (4, 5, 6, 7)), ('R', (8, 9, 10, 11))):
        sd = SIDES[s]
        R_up = R[f'up_{s}']
        axes[i_p] = (P[f'sh_{s}'], (R_torso @ rx(q[i_p]))[:, 0])
        axes[i_r] = (P[f'sh_{s}'], (R_torso @ rx(q[i_p]) @ ry(-sd * q[i_r]))[:, 1] * (-sd))
        axes[i_e] = (P[f'el_{s}'], R_up[:, 0])
        axes[i_w] = (P[f'wr_{s}'], R[f'fore_{s}'][:, 0])

    return dict(P=P, R=R, R_torso=R_torso, R_base=R_base, axes=axes, geom=g, q=np.rad2deg(q))


def jac_point(q_deg, p_index, H=C.H_NOM):
    """数值雅可比 dp/dq（3x13），用解析式 z_j x (p - o_j) 逐关节累加。"""
    sc = fk(q_deg, H)
    p = sc['P'][p_index]
    J = np.zeros((3, C.NJ))
    for j, (o, a) in sc['axes'].items():
        J[:, j] = np.cross(a, p - o)
    return J


# ------------------------------------------------------------------ 胶囊体（碰撞代理）
def capsules(sc, m_fig=None):
    """把整机抽象成胶囊/球列表。返回 dict: name -> (p0, p1, r, group, part)
    group 用于豁免"设计上就要接触"的成对件。"""
    P, g = sc['P'], sc['geom']
    caps = {}

    # 手办本体           (p0, p1, r, group, part, 刚体 id)
    caps['fig_torso'] = (P['waist'], P['shoulder_c'], g['r_torso'], 'fig', 'torso', 'B_torso')
    caps['fig_head'] = (P['head_c'], P['head_c'], g['r_head'], 'fig', 'head', 'B_head')
    for s in 'LR':
        caps[f'fig_up_{s}'] = (P[f'sh_{s}'], P[f'el_{s}'], g['r_arm'], 'fig', f'upperarm_{s}', f'B_uarm_{s}')
        caps[f'fig_fo_{s}'] = (P[f'el_{s}'], P[f'wr_{s}'], g['r_fore'], 'fig', f'forearm_{s}', f'B_farm_{s}')
        caps[f'fig_hd_{s}'] = (P[f'wr_{s}'], P[f'hand_{s}'], g['r_fore'] * 0.85, 'fig', f'hand_{s}', f'B_hand_{s}')

    # 外骨骼：每个舵机都装在"近端肢体"上（C3 语义）——
    # 肩舵机随躯干、肘舵机随上臂、腕舵机随前臂、腰舵机随骨盆（框架）
    for s in 'LR':
        sd = SIDES[s]
        sh, el, wr, hd = P[f'sh_{s}'], P[f'el_{s}'], P[f'wr_{s}'], P[f'hand_{s}']
        ux = sc['R_torso'] @ np.array([sd, 0.0, 0.0])       # 随躯干转的"向外"
        ue = sc['R'][f'up_{s}'] @ np.array([sd, 0.0, 0.0])
        uw = sc['R'][f'fore_{s}'] @ np.array([sd, 0.0, 0.0])
        o_sh = g['r_arm'] + 0.002
        b0 = sh + ux * (o_sh + 0.010)
        caps[f'ex_sh_{s}'] = (b0, b0 + ux * (C.REV['stack_len'] - 0.020), 0.0100,
                              'torso', f'shoulder_servo_{s}', 'B_torso')
        # 肩轭：躯干背面 -> 肩舵机（从肩关节后方绕过，同刚体 B_torso，与躯干豁免）
        cap0 = P['shoulder_c'] + sc['R_torso'] @ np.array(
            [sd * (g['r_torso'] - 0.005), -0.024, 0.004])
        cap1 = b0 + ux * 0.004 + sc['R_torso'] @ np.array([0, -0.024, 0.004])
        caps[f'ex_yoke_{s}'] = (cap0, cap1, 0.0055, 'torso', f'shoulder_yoke_{s}', 'B_torso')
        o_el = g['r_arm'] + 0.002
        y0 = el + ue * (o_el + 0.010)
        caps[f'ex_el_{s}'] = (y0, y0 + ue * (C.SERVO_LEN - 0.020), 0.0100,
                              'upperarm', f'elbow_servo_{s}', f'B_uarm_{s}')
        o_wr = g['r_fore'] + 0.002
        w0 = wr + uw * (o_wr + 0.010)
        caps[f'ex_wr_{s}'] = (w0, w0 + uw * (C.SERVO_LEN - 0.020), 0.0100,
                              'forearm', f'wrist_servo_{s}', f'B_farm_{s}')
        caps[f'ex_hd_{s}'] = (hd, hd, 0.0090, 'hand', f'hand_clamp_{s}', f'B_hand_{s}')

    caps['ex_column'] = (P['col_base'], P['col_top'], C.COLUMN_W / 2, 'frame', 'column', 'B_frame')
    caps['ex_ebox'] = (P['ebox_c'], P['ebox_c'], 0.0300, 'frame', 'ebox', 'B_frame')
    caps['ex_waist_br'] = (
        np.array([0.0, C.COLUMN_Y, P['waist'][2] + C.REV['waist_br_dz']]),
        np.array([0.0, P['waist'][1] - g['r_torso'] - 0.002 + C.REV['waist_br_reach'],
                  P['waist'][2] + C.REV['waist_br_dz']]),
        0.0085, 'frame', 'waist_bracket', 'B_frame')
    return caps


# 豁免对（设计上必须接触/共位）
def exempt_pairs():
    ex = set()
    for s in 'LR':
        ex.add(f'fig_up_{s}|ex_el_{s}')     # 肘舵机夹在上臂-前臂之间
        ex.add(f'fig_fo_{s}|ex_el_{s}')
        ex.add(f'fig_fo_{s}|ex_wr_{s}')     # 腕舵机夹在前臂-手之间
        ex.add(f'fig_hd_{s}|ex_wr_{s}')
        ex.add(f'fig_hd_{s}|ex_hd_{s}')     # 手夹
        ex.add(f'fig_up_{s}|ex_sh_{s}')     # 肩舵机在肩轴
        ex.add(f'fig_up_{s}|fig_fo_{s}')    # 同一肢体的相邻段
        ex.add(f'fig_fo_{s}|fig_hd_{s}')
        ex.add(f'fig_up_{s}|fig_hd_{s}')
        ex.add(f'ex_wr_{s}|ex_hd_{s}')      # 腕端相邻件
        ex.add(f'ex_el_{s}|ex_wr_{s}')
        ex.add(f'fig_fo_{s}|ex_hd_{s}')
    ex.add('fig_torso|ex_waist_br')
    ex.add('fig_torso|fig_head')            # 颈-肩必然重叠
    for s in 'LR':
        ex.add(f'fig_torso|ex_yoke_{s}')    # 肩轭夹在躯干上
    return ex


# ------------------------------------------------------------------ 几何距离
def seg_seg_dist(p1, q1, p2, q2):
    """两线段（capsule 轴）最短距离。"""
    d1, d2 = q1 - p1, q2 - p2
    r = p1 - p2
    a = d1 @ d1
    e = d2 @ d2
    f = d2 @ r
    eps = 1e-12
    if a <= eps and e <= eps:
        return float(np.linalg.norm(r))
    if a <= eps:
        s, t = 0.0, np.clip(f / e, 0, 1)
    else:
        c = d1 @ r
        if e <= eps:
            t, s = 0.0, np.clip(-c / a, 0, 1)
        else:
            b = d1 @ d2
            den = a * e - b * b
            s = np.clip((b * f - c * e) / den, 0, 1) if den > eps else 0.0
            t = (b * s + f) / e
            if t < 0:
                t, s = 0.0, np.clip(-c / a, 0, 1)
            elif t > 1:
                t, s = 1.0, np.clip((b - c) / a, 0, 1)
    c1 = p1 + d1 * s
    c2 = p2 + d2 * t
    return float(np.linalg.norm(c1 - c2))


def clearance_matrix(sc, H=C.H_NOM):
    """返回 {(a,b): 表面间隙 m}（已扣半径），只算非豁免、非同刚体的对。"""
    caps = capsules(sc)
    ex = exempt_pairs()
    out = {}
    names = list(caps)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if f'{a}|{b}' in ex or f'{b}|{a}' in ex:
                continue
            if caps[a][5] == caps[b][5]:
                continue                      # 同一刚体内部不算碰撞
            pa, qa, ra = caps[a][0], caps[a][1], caps[a][2]
            pb, qb, rb = caps[b][0], caps[b][1], caps[b][2]
            out[(a, b)] = seg_seg_dist(pa, qa, pb, qb) - ra - rb
    return out, caps


# ------------------------------------------------------------------ 包络
def envelope(sc):
    P = sc['P']
    pts = [P[k] for k in P if isinstance(P[k], np.ndarray)]
    arr = np.array(pts)
    rad = float(np.max(np.hypot(arr[:, 0], arr[:, 1])))
    return dict(radius=rad, zmax=float(arr[:, 2].max()), zmin=float(arr[:, 2].min()))
