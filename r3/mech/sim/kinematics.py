"""
FigureDrive SIM-M r3 · 运动学

坐标系（table frame，原点 = 转台轴线 ∩ 转台盘上表面，z 向上）
  W = Rz(base_yaw) 作用于整个台面系；自转不改变台面系内的任何相对几何。
  骨盆（pelvis）是"浮动节点"：它由两条腿的闭链决定，不是独立输入。
      脚（heel/toe）夹在转台盘上 → 6 个接触点约束 → 解 5 DOF 骨盆位姿（dx,dy,dz,pitch,roll）
链结构
  pelvis ─[J1 TORSO.YAW:Rz][J2 TORSO.PITCH:Rx]→ waist → 躯干
         ├ neck ─[J3:Rz][J4:Rx]→ head
         ├ shoulder.L ─[J5 Rz][J6 Rx][J7 Ry]→ uarm ─[J8 Rx]→ farm ─[J9 Rx]→ hand
         ├ shoulder.R ─[J10..J14]（镜像）
         ├ hip.L ─[J15 Rz][J16 Rx][J17 Ry]→ thigh ─[J18 Rx(-)]→ shank ─[J19 Rx(-)]→ foot
         └ hip.R ─[J20..J24]（镜像）
符号约定：hip pitch + = 屈髋（膝向前）；knee + = 屈膝（小腿向后）；ankle + = 跖屈（脚尖向下）。
"""
import numpy as np
from . import config as C


def rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


SIDES = {'L': -1.0, 'R': +1.0}
ARM_BASE = {'L': 5, 'R': 10}
LEG_BASE = {'L': 15, 'R': 20}


# ------------------------------------------------------------------ 正运动学
def fk(q_deg, H=C.H_NOM, pel=None, geom=None):
    """返回场景：P（关键点，table frame）、R（姿态）、axes（关节轴）。"""
    q = np.deg2rad(np.asarray(q_deg, float))
    g = geom or C.link_geometry(H)
    pel = np.zeros(5) if pel is None else np.asarray(pel, float)

    R_pel = rx(pel[3]) @ ry(pel[4])
    p_pel = np.array([0.0, 0.0, g['z_hip']]) + np.array([pel[0], pel[1], pel[2]])

    P, R = {}, {}
    P['pelvis'] = p_pel
    P['waist'] = p_pel + R_pel @ np.array([0, 0, g['l_pelvis']])

    R_torso = R_pel @ rz(q[1]) @ rx(q[2])
    P['shoulder_c'] = P['waist'] + R_torso @ np.array([0, 0, g['l_torso']])
    P['neck'] = P['waist'] + R_torso @ np.array([0, 0, g['z_neck'] - g['z_waist']])

    R_head = R_torso @ rz(q[3]) @ rx(q[4])
    P['head_c'] = P['neck'] + R_head @ np.array([0, 0, g['z_head'] - g['z_neck']])
    P['head_top'] = P['head_c'] + R_head @ np.array([0, 0, g['r_head']])

    # ---- 臂
    for s in 'LR':
        b = ARM_BASE[s]
        sd = SIDES[s]
        sh = P['shoulder_c'] + R_torso @ np.array([sd * (g['sh_half'] + C.REV['sh_out']), 0, 0])
        R_up = R_torso @ rz(q[b]) @ rx(q[b + 1]) @ ry(-sd * q[b + 2])
        el = sh + R_up @ np.array([0, 0, -g['l_upper']])
        R_fo = R_up @ rx(q[b + 3])
        wr = el + R_fo @ np.array([0, 0, -g['l_fore']])
        R_ha = R_fo @ rx(q[b + 4])
        hd = wr + R_ha @ np.array([0, 0, -g['l_hand']])
        P[f'sh_{s}'], P[f'el_{s}'], P[f'wr_{s}'], P[f'hd_{s}'] = sh, el, wr, hd
        R[f'up_{s}'], R[f'fo_{s}'], R[f'ha_{s}'] = R_up, R_fo, R_ha

    # ---- 腿
    for s in 'LR':
        b = LEG_BASE[s]
        sd = SIDES[s]
        hip = p_pel + R_pel @ np.array([sd * (g['hip_half'] + C.REV['hip_out']), 0, 0])
        R_th = R_pel @ rz(q[b]) @ rx(q[b + 1]) @ ry(-sd * q[b + 2])
        kn = hip + R_th @ np.array([0, 0, -g['l_thigh']])
        R_sh = R_th @ rx(-q[b + 3])
        an = kn + R_sh @ np.array([0, 0, -g['l_shank']])
        R_ft = R_sh @ rx(-q[b + 4])
        heel = an + R_ft @ np.array([-sd * C.PAD_OFF, -g['foot_heel'], -g['z_ankle']])
        toe = an + R_ft @ np.array([-sd * C.PAD_OFF, g['foot_toe'], -g['z_ankle']])
        P[f'hip_{s}'], P[f'kn_{s}'], P[f'an_{s}'] = hip, kn, an
        P[f'heel_{s}'], P[f'toe_{s}'] = heel, toe
        P[f'mid_{s}'] = 0.5 * (heel + toe)
        R[f'th_{s}'], R[f'sh_{s}'], R[f'ft_{s}'] = R_th, R_sh, R_ft

    # ---- 关节轴（轴 a 对应"q 增大"的旋转方向）
    ax = {0: (np.array([0.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0]))}
    ax[1] = (P['waist'], R_pel[:, 2])
    ax[2] = (P['waist'], (R_pel @ rz(q[1]))[:, 0])
    ax[3] = (P['neck'], R_torso[:, 2])
    ax[4] = (P['neck'], (R_torso @ rz(q[3]))[:, 0])
    for s in 'LR':
        b, sd = ARM_BASE[s], SIDES[s]
        Rt, Ru = R_torso, R[f'up_{s}']
        ax[b] = (P[f'sh_{s}'], Rt[:, 2])
        ax[b + 1] = (P[f'sh_{s}'], (Rt @ rz(q[b]))[:, 0])
        ax[b + 2] = (P[f'sh_{s}'], (Rt @ rz(q[b]) @ rx(q[b + 1]))[:, 1] * (-sd))
        ax[b + 3] = (P[f'el_{s}'], Ru[:, 0])
        ax[b + 4] = (P[f'wr_{s}'], R[f'fo_{s}'][:, 0])
        lb = LEG_BASE[s]
        Rp2, Rth = R_pel, R[f'th_{s}']
        ax[lb] = (P[f'hip_{s}'], Rp2[:, 2])
        ax[lb + 1] = (P[f'hip_{s}'], (Rp2 @ rz(q[lb]))[:, 0])
        ax[lb + 2] = (P[f'hip_{s}'], (Rp2 @ rz(q[lb]) @ rx(q[lb + 1]))[:, 1] * (-sd))
        ax[lb + 3] = (P[f'kn_{s}'], -Rth[:, 0])
        ax[lb + 4] = (P[f'an_{s}'], -R[f'sh_{s}'][:, 0])

    return dict(P=P, R=R, axes=ax, geom=g, q=np.rad2deg(q),
                R_pel=R_pel, R_torso=R_torso, R_base=rz(q[0]), pel=pel)


# ------------------------------------------------------------------ 闭链：脚-骨盆
def foot_points(sc):
    """4 个脚底接触点（heel/toe × L/R）。"""
    P = sc['P']
    return np.vstack([P['heel_L'], P['toe_L'], P['heel_R'], P['toe_R']])


def foot_targets(H=C.H_NOM, geom=None):
    """解剖学落点：脚在台面上的"应该有"的位置，与腿链布置无关。

    这是全身版的一条硬约束——**腿链外置多少，脚垫就要回接多少**；回接臂长超过 8 mm 即为设计失败。
    """
    g = geom or C.link_geometry(H)
    hh = g['hip_half']
    return np.array([[-hh, -g['foot_heel'], 0.0], [-hh, g['foot_toe'], 0.0],
                     [hh, -g['foot_heel'], 0.0], [hh, g['foot_toe'], 0.0]])


def solve_pelvis(q_deg, H=C.H_NOM, geom=None, clamp=True, iters=4):
    """5 DOF 最小二乘：让 4 个脚底点尽量回到"夹持位"。

    返回 (pel, resid_max_mm, res_vec)。v1（刚性腰托）不做求解，只算残差。
    """
    g = geom or C.link_geometry(H)
    tgt = foot_targets(H, g)
    if C.REV['bracket'] == 'rigid':
        sc = fk(q_deg, H, pel=np.zeros(5), geom=g)
        d = foot_points(sc) - tgt
        return np.zeros(5), float(np.max(np.linalg.norm(d, axis=1))), sc, d

    pel = np.zeros(5)
    sc = fk(q_deg, H, pel=pel, geom=g)
    for _ in range(iters):
        cur = foot_points(sc)
        Jm = np.zeros((12, 5))
        for k in range(5):
            dp = np.zeros(5)
            dp[k] = 1e-4
            sc2 = fk(q_deg, H, pel=pel + dp, geom=g)
            Jm[:, k] = ((foot_points(sc2) - cur) / 1e-4).ravel()
        e = (tgt - cur).ravel()
        step = np.linalg.lstsq(Jm, e, rcond=None)[0]
        pel = pel + step
        sc = fk(q_deg, H, pel=pel, geom=g)
    if clamp:
        pel[0] = np.clip(pel[0], -C.FLOAT_XY, C.FLOAT_XY)
        pel[1] = np.clip(pel[1], -C.FLOAT_XY, C.FLOAT_XY)
        pel[2] = np.clip(pel[2], -C.FLOAT_Z, C.FLOAT_Z)
        pel[3] = np.clip(pel[3], -np.deg2rad(C.FLOAT_PITCH), np.deg2rad(C.FLOAT_PITCH))
        pel[4] = np.clip(pel[4], -np.deg2rad(C.FLOAT_PITCH), np.deg2rad(C.FLOAT_PITCH))
        sc = fk(q_deg, H, pel=pel, geom=g)
    # 脚垫不能穿台面：把骨盆整体抬到最低点 z ≥ 0
    dz = -float(np.min(foot_points(sc)[:, 2]))
    if dz > 1e-6:
        pel = pel.copy()
        pel[2] += dz
        sc = fk(q_deg, H, pel=pel, geom=g)
    d = foot_points(sc) - tgt
    return pel, float(np.max(np.linalg.norm(d, axis=1))), sc, d


# ------------------------------------------------------------------ 碰撞代理
def capsules(sc, with_cable=True):
    """name -> (p0, p1, r, group, part, body)"""
    P, g, R = sc['P'], sc['geom'], sc['R']
    p_pel = P['pelvis']
    caps = {}
    ex = C.REV['hip_out']

    # ---- 手办本体
    hw = 0.052 * g['H']
    caps['fig_pelvis'] = (P['pelvis'] + np.array([-hw, 0, 0]), P['pelvis'] + np.array([hw, 0, 0]),
                          0.050 * g['H'], 'fig', 'pelvis', 'B_pelvis')
    caps['fig_waist'] = (P['pelvis'], P['waist'], g['r_torso'] * 0.92, 'fig', 'waist', 'B_pelvis')
    caps['fig_torso'] = (P['waist'], P['shoulder_c'], g['r_torso'], 'fig', 'torso', 'B_torso')
    caps['fig_neck'] = (P['shoulder_c'], P['neck'], g['r_torso'] * 0.5, 'fig', 'neck', 'B_torso')
    caps['fig_head'] = (P['head_c'], P['head_c'], g['r_head'], 'fig', 'head', 'B_head')
    for s in 'LR':
        caps[f'fig_uarm_{s}'] = (P[f'sh_{s}'], P[f'el_{s}'], g['r_uarm'], 'fig', f'uarm_{s}', f'B_uarm_{s}')
        caps[f'fig_farm_{s}'] = (P[f'el_{s}'], P[f'wr_{s}'], g['r_farm'], 'fig', f'farm_{s}', f'B_farm_{s}')
        caps[f'fig_hand_{s}'] = (P[f'wr_{s}'], P[f'hd_{s}'], g['r_farm'] * 0.9, 'fig', f'hand_{s}', f'B_hand_{s}')
        caps[f'fig_thigh_{s}'] = (P[f'hip_{s}'], P[f'kn_{s}'], g['r_thigh'], 'fig', f'thigh_{s}', f'B_thigh_{s}')
        caps[f'fig_shank_{s}'] = (P[f'kn_{s}'], P[f'an_{s}'], g['r_shank'], 'fig', f'shank_{s}', f'B_shank_{s}')
        caps[f'fig_foot_{s}'] = (P[f'heel_{s}'], P[f'toe_{s}'], g['foot_w'], 'fig', f'foot_{s}', f'B_foot_{s}')

    # ---- 外骨骼模块
    for s in 'LR':
        sd = SIDES[s]
        Rt = sc['R_torso']
        ux = Rt @ np.array([sd, 0.0, 0.0])
        sh, el, wr, hd = P[f'sh_{s}'], P[f'el_{s}'], P[f'wr_{s}'], P[f'hd_{s}']
        # 肩三轴簇：v1 同轴串联 75 mm / v2 叉形 32 mm + yaw 上置 26 mm
        b0 = sh + ux * (0.010 + 0.004)
        if C.REV['sh_cluster'] == 'inline':
            caps[f'ex_sh_{s}'] = (b0, b0 + ux * 0.075, 0.0115, 'torso', f'sh_cluster_{s}', 'B_torso')
        else:
            caps[f'ex_sh_{s}'] = (b0, b0 + ux * 0.018, 0.0100, 'torso', f'sh_cluster_{s}', 'B_torso')
            y0 = sh + ux * 0.006 + Rt @ np.array([0.0, -0.006, 0.028])
            caps[f'ex_shy_{s}'] = (y0, y0 + np.array([0.0, 0.0, 0.024]), 0.0105,
                                   'torso', f'sh_yaw_{s}', 'B_torso')
        # 前臂/腕模块
        ue = R[f'up_{s}'] @ np.array([sd, 0.0, 0.0])
        e0 = el + ue * (g['r_uarm'] + 0.004) + R[f'up_{s}'] @ np.array([0.0, -0.004, 0.0])
        caps[f'ex_el_{s}'] = (e0, e0 + ue * 0.016, 0.0095, 'uarm', f'elbow_{s}', f'B_uarm_{s}')
        uw = R[f'fo_{s}'] @ np.array([sd, 0.0, 0.0])
        w0 = wr + uw * (g['r_farm'] + 0.009)
        caps[f'ex_wr_{s}'] = (w0, w0 + uw * 0.018, 0.0095, 'farm', f'wrist_{s}', f'B_farm_{s}')
        caps[f'ex_hd_{s}'] = (hd, hd, 0.0085, 'hand', f'hand_clamp_{s}', f'B_hand_{s}')

        # 髋三轴簇
        hip = P[f'hip_{s}']
        Rpel = sc['R_pel']
        vx = Rpel @ np.array([sd, 0.0, 0.0])
        h0 = hip + vx * 0.008
        if C.REV['hip_cluster'] == 'inline':
            caps[f'ex_hip_{s}'] = (h0, h0 + vx * 0.075, 0.0115, 'pelvis', f'hip_cluster_{s}', 'B_pelvis')
        else:
            caps[f'ex_hip_{s}'] = (hip + vx * 0.010 + Rpel @ np.array([0.0, -0.014, 0.014]),
                                   hip + vx * 0.010 + Rpel @ np.array([0.0, -0.014, -0.022]),
                                   0.0080, 'pelvis', f'hip_cluster_{s}', 'B_pelvis')
            # 髋 yaw：外挂于髋后外侧，经扭力管下传到髋轴（塞不进骨盆环，见 §5 R4）
            y1 = p_pel + Rpel @ np.array([sd * 0.030, -0.014, 0.006])
            caps[f'ex_hipy_{s}'] = (y1, y1 + Rpel @ np.array([0.0, 0.0, 0.022]), 0.0080,
                                    'pelvis', f'hip_yaw_{s}', 'B_pelvis')
        # 膝/踝模块
        vt = R[f'th_{s}'] @ np.array([sd, 0.0, 0.0])
        k0 = P[f'kn_{s}'] + vt * (g['r_thigh'] + 0.010)
        caps[f'ex_kn_{s}'] = (k0, k0 + vt * 0.020, 0.0100, 'thigh', f'knee_{s}', f'B_thigh_{s}')
        vs = R[f'sh_{s}'] @ np.array([sd, 0.0, 0.0])
        up_s = R[f'sh_{s}'] @ np.array([0.0, 0.0, 1.0])
        an_up = 0.022 if C.REV['foot_pad'] == 'compliant' else 0.0
        a0 = P[f'an_{s}'] + vs * (g['r_shank'] + 0.009) + up_s * an_up
        caps[f'ex_an_{s}'] = (a0, a0 + vs * 0.018, 0.0095, 'shank', f'ankle_{s}', f'B_shank_{s}')
        # 脚垫
        pad = P[f'an_{s}'] + np.array([0, 0, -g['z_ankle'] - 0.004])
        caps[f'ex_pad_{s}'] = (pad + np.array([0, -g['foot_heel'], 0]),
                               pad + np.array([0, g['foot_toe'], 0]), 0.0060,
                               'foot', f'pad_{s}', f'B_foot_{s}')

    # ---- 机架（随自转）
    caps['ex_column'] = (np.array([0.0, C.COLUMN_Y, 0.0]),
                         np.array([0.0, C.COLUMN_Y, C.COLUMN_TOP]), C.COLUMN_W / 2,
                         'frame', 'column', 'B_frame')
    caps['ex_ebox'] = (np.array([0.0, (C.EB_Y0 + C.EB_Y1) / 2, (C.EB_Z0 + C.EB_Z1) / 2]),
                       np.array([0.0, (C.EB_Y0 + C.EB_Y1) / 2, (C.EB_Z0 + C.EB_Z1) / 2]),
                       0.030, 'frame', 'ebox', 'B_frame')
    # 浮动腰托：立柱 → 骨盆（竖直臂 + 浮动关节盒）
    zb = P['pelvis'][2] + 0.012
    ymid = min(C.COLUMN_Y + 0.045, P['pelvis'][1] - 0.040)
    caps['ex_brk1'] = (np.array([0.0, C.COLUMN_Y, zb]), np.array([0.0, ymid, zb]),
                       0.0080, 'frame', 'bracket_arm', 'B_frame')
    caps['ex_brk2'] = (np.array([0.0, ymid, zb]),
                       np.array([P['pelvis'][0], P['pelvis'][1] - 0.014, P['pelvis'][2] + 0.002]),
                       0.0095, 'frame', 'bracket_float', 'B_frame')
    # 躯干背包架（随躯干）
    tb = P['waist'] + sc['R_torso'] @ np.array([0, -g['r_torso'] - 0.009, 0.024])
    tt = P['shoulder_c'] + sc['R_torso'] @ np.array([0, -g['r_torso'] - 0.009, -0.004])
    caps['ex_thorax'] = (tb, tt, 0.0075, 'torso', 'thorax_frame', 'B_torso')

    # ---- 线缆（服务环）
    if with_cable:
        Rc = 0.0015
        # 脊柱：电控舱顶 → 背包架 → 颈后
        c0 = np.array([0.0, (C.EB_Y0 + C.EB_Y1) / 2, C.EB_Z1])
        c1 = np.array([0.0, C.COLUMN_Y + 0.004, P['shoulder_c'][2] - 0.02])
        caps['cab_spine1'] = (c0, c1, Rc, 'cable', 'cab_spine', 'B_frame')
        c2 = P['shoulder_c'] + sc['R_torso'] @ np.array([0, -g['r_torso'] - 0.016, 0.0])
        c3 = P['neck'] + sc['R_torso'] @ np.array([0, -0.014, 0.004])
        caps['cab_spine2'] = (c1, c2, Rc, 'cable', 'cab_spine', 'B_frame')
        caps['cab_spine3'] = (c2, c3, Rc, 'cable', 'cab_spine', 'B_torso')
        for s in 'LR':
            sd = SIDES[s]
            # 臂：背包架 → 肩 → 肘 → 腕
            ux = sc['R_torso'] @ np.array([sd, 0, 0])
            base = P[f'sh_{s}'] + ux * 0.006
            e1 = P[f'el_{s}'] + sc['R'][f'up_{s}'] @ np.array([sd * 0.011, -0.006, -0.004])
            e2 = P[f'wr_{s}'] + sc['R'][f'fo_{s}'] @ np.array([sd * 0.010, -0.006, -0.002])
            caps[f'cab_arm_{s}1'] = (base, e1, Rc, 'cable', f'cab_arm_{s}', 'B_uarm_{s}')
            caps[f'cab_arm_{s}2'] = (e1, e2, Rc, 'cable', f'cab_arm_{s}', 'B_farm_{s}')
            # 腿：骨盆环 → 髋 → 膝 → 踝
            l0 = P[f'hip_{s}'] + sc['R_pel'] @ np.array([sd * 0.010, -0.010, 0.004])
            l1 = P[f'kn_{s}'] + sc['R'][f'th_{s}'] @ np.array([sd * 0.011, -0.008, -0.003])
            l2 = P[f'an_{s}'] + sc['R'][f'sh_{s}'] @ np.array([sd * 0.010, -0.007, -0.002])
            caps[f'cab_leg_{s}1'] = (l0, l1, Rc, 'cable', f'cab_leg_{s}', f'B_thigh_{s}')
            caps[f'cab_leg_{s}2'] = (l1, l2, Rc, 'cable', f'cab_leg_{s}', f'B_shank_{s}')
    return caps


def exempt():
    """设计上必然接触/共位的部件对（不做干涉判定）。"""
    ex = set()

    def add(a, b):
        ex.add(f'{a}|{b}')
        ex.add(f'{b}|{a}')

    for s in 'LR':
        # 同一肢体相邻段
        add(f'fig_uarm_{s}', f'fig_farm_{s}')
        add(f'fig_farm_{s}', f'fig_hand_{s}')
        add(f'fig_thigh_{s}', f'fig_shank_{s}')
        add(f'fig_shank_{s}', f'fig_foot_{s}')
        add(f'fig_thigh_{s}', f'fig_pelvis')
        # 模块 ↔ 被夹持/被安装的肢体
        add(f'fig_uarm_{s}', f'ex_sh_{s}')
        add(f'fig_torso', f'ex_sh_{s}')
        add(f'fig_uarm_{s}', f'ex_shy_{s}')
        add(f'fig_torso', f'ex_shy_{s}')
        add(f'fig_uarm_{s}', f'ex_el_{s}')
        add(f'fig_farm_{s}', f'ex_el_{s}')
        add(f'fig_farm_{s}', f'ex_wr_{s}')
        add(f'fig_hand_{s}', f'ex_wr_{s}')
        add(f'fig_hand_{s}', f'ex_hd_{s}')
        add(f'fig_farm_{s}', f'ex_hd_{s}')
        add(f'fig_thigh_{s}', f'ex_hip_{s}')
        add(f'fig_pelvis', f'ex_hip_{s}')
        add(f'fig_thigh_{s}', f'ex_hipy_{s}')
        add(f'fig_pelvis', f'ex_hipy_{s}')
        add(f'fig_thigh_{s}', f'ex_kn_{s}')
        add(f'fig_shank_{s}', f'ex_kn_{s}')
        add(f'fig_shank_{s}', f'ex_an_{s}')
        add(f'fig_foot_{s}', f'ex_an_{s}')
        add(f'fig_foot_{s}', f'ex_pad_{s}')
        add(f'ex_kn_{s}', f'ex_an_{s}')
        add(f'ex_el_{s}', f'ex_wr_{s}')
        # 线缆与自身肢体
        add(f'cab_arm_{s}1', f'fig_uarm_{s}')
        add(f'cab_arm_{s}1', f'ex_sh_{s}')
        add(f'cab_arm_{s}2', f'fig_farm_{s}')
        add(f'cab_arm_{s}2', f'ex_el_{s}')
        add(f'cab_arm_{s}1', f'ex_el_{s}')
        add(f'cab_arm_{s}2', f'ex_wr_{s}')
        add(f'cab_leg_{s}2', f'ex_an_{s}')
        add(f'cab_leg_{s}1', f'ex_kn_{s}')
        add(f'cab_leg_{s}1', f'fig_thigh_{s}')
        add(f'cab_leg_{s}1', f'ex_hip_{s}')
        add(f'cab_leg_{s}1', f'ex_hipy_{s}')
        add(f'cab_leg_{s}1', f'ex_hip_{s}')
        add(f'cab_leg_{s}2', f'fig_shank_{s}')
        add(f'cab_leg_{s}2', f'ex_kn_{s}')
        add(f'cab_leg_{s}1', f'cab_leg_{s}2')
        add(f'cab_leg_{s}1', 'fig_pelvis')
        add(f'cab_arm_{s}1', f'cab_arm_{s}2')

    # 骨架/躯干内部
    add('fig_pelvis', 'fig_waist')
    add('fig_pelvis', 'fig_torso')
    add('fig_waist', 'fig_torso')
    add('fig_torso', 'fig_neck')
    add('fig_neck', 'fig_head')
    add('fig_torso', 'fig_head')
    add('fig_torso', 'ex_brk2')
    add('fig_pelvis', 'ex_brk2')
    add('fig_waist', 'ex_brk2')
    add('fig_pelvis', 'ex_brk1')
    add('fig_waist', 'ex_brk1')
    add('ex_brk1', 'ex_column')
    add('ex_brk2', 'ex_brk1')
    add('ex_thorax', 'fig_torso')
    add('ex_column', 'ex_ebox')
    add('cab_spine1', 'cab_spine2')
    add('cab_spine2', 'cab_spine3')
    add('cab_spine1', 'ex_column')
    add('cab_spine2', 'ex_column')
    add('cab_spine1', 'ex_ebox')
    add('cab_spine2', 'ex_thorax')
    add('cab_spine3', 'fig_torso')
    add('cab_spine3', 'fig_head')
    add('cab_spine2', 'fig_shoulder_c')
    return ex


def seg_seg_dist(p1, q1, p2, q2):
    d1, d2 = q1 - p1, q2 - p2
    r = p1 - p2
    a, e = d1 @ d1, d2 @ d2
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
    return float(np.linalg.norm((p1 + d1 * s) - (p2 + d2 * t)))


def table_plane_gap(p0, p1, r):
    """到转台盘上表面（z=0）的间隙。"""
    return float(min(p0[2], p1[2]) - r)


def clearance_matrix(sc, with_plane=True):
    caps = capsules(sc)
    ex = exempt()
    out = {}
    names = list(caps)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if f'{a}|{b}' in ex or f'{b}|{a}' in ex:
                continue
            ca, cb = caps[a], caps[b]
            if ca[5] == cb[5]:
                continue
            out[(a, b)] = seg_seg_dist(ca[0], ca[1], cb[0], cb[1]) - ca[2] - cb[2]
    if with_plane:
        for a, c in caps.items():
            if c[4].startswith('pad') or c[4].startswith('foot') or c[3] == 'frame':
                continue
            out[(a, 'TABLE')] = table_plane_gap(c[0], c[1], c[2])
    return out, caps


def envelope(sc):
    """包络：最大水平半径、最高点（含版图外的竖直尺寸）。"""
    caps = capsules(sc, with_cable=False)
    pts = [sc['P'][k] for k in sc['P'] if isinstance(sc['P'][k], np.ndarray)]
    rad, zmax, zmin = 0.0, -1e9, 1e9
    for k, c in caps.items():
        if c[3] == 'frame':        # 机架是固定件，单独统计
            continue
        for p in (c[0], c[1]):
            rad = max(rad, float(np.hypot(p[0], p[1])) + c[2])
            zmax = max(zmax, float(p[2]) + c[2])
            zmin = min(zmin, float(p[2]) - c[2])
    for p in pts:
        rad = max(rad, float(np.hypot(p[0], p[1])))
        zmax = max(zmax, float(p[2]))
    return dict(radius=float(rad), zmax=float(zmax), zmin=float(zmin))


def worst(clr, n=3, filt=None):
    items = [(v, k) for k, v in clr.items() if (filt is None or filt(k))]
    items.sort()
    return items[:n]
