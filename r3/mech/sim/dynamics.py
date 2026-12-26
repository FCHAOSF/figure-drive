"""
FigureDrive SIM-M r3 · 质量模型与动力学

三个与 r2（13 DOF）不同的地方，都是"全身"带来的：
 1. **闭链载荷**：脚夹在台面上，上半身的重量必须经腿传到地面。腿关节的力矩不能只用
    "远端质量"的串联公式（那会漏掉上半身），要按自由体把上半身 + 腰托卸载力一起算进去。
 2. **卸载比**：腰托承担 η 倍手办自重，腿关节看到的垂向载荷 = (1−η)·W_up。
 3. **骨盆浮动**：骨盆位姿由脚端约束解出（见 kinematics.solve_pelvis），因此"蹲深"不是输入，
    是腿角 + 浮动行程的结果。
扭矩公式（雅可比转置）：τ_j = −Σ_i (p_i − o_j) × F_i · â_j，F_i 为作用在刚体 i 上的合外力。
"""
import numpy as np
from . import config as C
from . import kinematics as K


def add_link(L, name, p, m, joints, chain):
    L.append(dict(name=name, p=np.asarray(p, float), m=float(m), joints=set(joints), chain=chain))


def build_links(sc, H, m_fig, unload=None):
    P, g, R = sc['P'], sc['geom'], sc['R']
    ms = C.mass_of(H, m_fig)
    M = C.MASS
    srv = C.SERVO['SCS0009']['mass']
    srv15 = C.SERVO['SCS15']['mass']
    L = []

    # 固定件
    add_link(L, 'base', [0, 0, C.BASE_H / 2], M['base'], set(), 'fixed')
    # 旋转体骨架
    add_link(L, 'plate', [0, 0, -C.TT_T / 2], M['plate'], {0}, 'frame')
    add_link(L, 'column', [0, C.COLUMN_Y, C.COLUMN_TOP / 2], M['frame'], {0}, 'frame')
    add_link(L, 'ebox', [0, (C.EB_Y0 + C.EB_Y1) / 2, (C.EB_Z0 + C.EB_Z1) / 2],
             M['ebox'], {0}, 'frame')
    add_link(L, 'bracket', P['pelvis'] + np.array([0, -0.030, 0.020]),
             M['m3_bracket'], {0}, 'frame')

    # 手办：骨盆（腿与躯干的分界）
    add_link(L, 'fig_pelvis', P['pelvis'], ms['pelvis'] + M['m4_pelvis'], {0}, 'upper')
    add_link(L, 'fig_trunk', P['waist'] + sc['R_torso'] @ np.array([0, 0, 0.45 * g['l_torso']]),
             ms['torso'] + M['m6_thorax'], {0, 1, 2}, 'upper')
    add_link(L, 'fig_head', P['head_c'], ms['head'], {0, 1, 2, 3, 4}, 'upper')

    # 臂
    for s in 'LR':
        b = K.ARM_BASE[s]
        sd = K.SIDES[s]
        Rt = sc['R_torso']
        sh, el, wr, hd = P[f'sh_{s}'], P[f'el_{s}'], P[f'wr_{s}'], P[f'hd_{s}']
        # 肩三轴簇：v1 三只同轴串联（质量全部落在外端）/ v2 两只在外、yaw 上置
        if C.REV['sh_cluster'] == 'inline':
            p_sh = sh + Rt @ np.array([sd * (0.008 + 0.050), 0, 0])
            m_sh = 3 * srv
        else:
            p_sh = sh + Rt @ np.array([sd * (0.008 + 0.020), 0, 0.006])
            m_sh = 3 * srv
        up_chain = {0, 1, 2, b, b + 1, b + 2}
        add_link(L, f'sh_srv_{s}', p_sh, m_sh, {0, 1, 2}, 'upper')
        add_link(L, f'uarm_{s}', sh + 0.45 * (el - sh), ms['uarm'], up_chain, 'upper')
        add_link(L, f'el_srv_{s}', el, srv, up_chain, 'upper')
        fo_chain = up_chain | {b + 3}
        add_link(L, f'farm_{s}', el + 0.40 * (wr - el), ms['farm'], fo_chain, 'upper')
        add_link(L, f'wr_srv_{s}', wr, srv, fo_chain, 'upper')
        hd_chain = fo_chain | {b + 4}
        add_link(L, f'hand_{s}', hd, ms['hand'], hd_chain, 'upper')

    # 腿
    for s in 'LR':
        b = K.LEG_BASE[s]
        sd = K.SIDES[s]
        Rpel = sc['R_pel']
        hip, kn, an = P[f'hip_{s}'], P[f'kn_{s}'], P[f'an_{s}']
        if C.REV['hip_cluster'] == 'inline':
            p_hip = hip + Rpel @ np.array([sd * 0.050, 0, 0])
        else:
            p_hip = hip + Rpel @ np.array([sd * 0.018, 0.010, 0.012])
        hip_chain = {0, b, b + 1, b + 2}
        add_link(L, f'hip_srv_{s}', p_hip, 3 * srv, {0}, 'upper')
        add_link(L, f'thigh_{s}', hip + 0.45 * (kn - hip), ms['thigh'], hip_chain, f'leg{s}')
        add_link(L, f'kn_srv_{s}', kn, srv, hip_chain, f'leg{s}')
        kn_chain = hip_chain | {b + 3}
        add_link(L, f'shank_{s}', kn + 0.42 * (an - kn), ms['shank'], kn_chain, f'leg{s}')
        add_link(L, f'an_srv_{s}', an, srv, kn_chain, f'leg{s}')
        an_chain = kn_chain | {b + 4}
        add_link(L, f'foot_{s}', P[f'mid_{s}'], ms['foot'] + M['m10_pad'], an_chain, f'leg{s}')

    add_link(L, 'cable', P['waist'] + sc['R_torso'] @ np.array([0, -g['r_torso'] - 0.012, 0.02]),
             M['cable'], {0}, 'upper')
    return L


def _axis(a):
    return a / max(np.linalg.norm(a), 1e-12)


def torque_static(sc, links, unload=None, m_fig=None):
    """25 关节静态力矩（含闭链载荷）。"""
    eta = C.UNLOAD_NOM if unload is None else unload
    H = sc['geom']['H']
    m_fig = C.M_NOM if m_fig is None else m_fig
    gv = np.array([0.0, 0.0, -C.G])
    tau = np.zeros(C.NJ)
    for ln in links:
        if not ln['joints'] or ln['m'] <= 0:
            continue
        F = ln['m'] * gv
        for j in ln['joints']:
            o, a = sc['axes'][j]
            tau[j] += -float(np.cross(ln['p'] - o, F) @ _axis(a))

    # 闭链：上半身（不含机架件）+ 腰托卸载力 + 两侧髋反力 通过腿传到地面
    upper = [l for l in links if l['chain'] == 'upper' and l['m'] > 0]
    W_up = sum(l['m'] for l in upper) * C.G
    F_brk = np.array([0.0, 0.0, eta * m_fig * C.G])
    F_hip = np.array([0.0, 0.0, (W_up - float(F_brk[2])) / 2.0])
    hips = (sc['P']['hip_L'], sc['P']['hip_R'])
    leg_joints = [j['i'] for j in C.J if j['chain'] in ('legL', 'legR')]
    for j in leg_joints:
        o, a = sc['axes'][j]
        Msum = np.zeros(3)
        for l in upper:
            Msum += np.cross(l['p'] - o, l['m'] * gv)
        Msum += np.cross(sc['P']['pelvis'] - o, F_brk)
        for hp in hips:
            Msum += np.cross(hp - o, F_hip)
        tau[j] += -float(Msum @ _axis(a))
    return tau


def com_of(links):
    M = sum(l['m'] for l in links)
    p = sum(l['m'] * l['p'] for l in links) / M
    return p, M


def support(com, z_com, half=C.BASE_W / 2):
    mx = half - abs(com[0])
    my = half - abs(com[1])
    margin = min(mx, my)
    return dict(margin=float(margin), tip_deg=float(np.degrees(np.arctan2(margin, max(z_com, 1e-6)))),
                offset=float(np.hypot(com[0], com[1])))


def split_mass(H=C.H_NOM, m_fig=C.M_NOM, unload=None):
    """固定件 / 旋转体 质量、质心、绕 z 惯量、倾覆性静不平衡。"""
    sc = K.fk(np.zeros(C.NJ), H)
    links = build_links(sc, H, m_fig)
    rot = [l for l in links if 0 in l['joints'] and l['m'] > 0]
    fix = [l for l in links if 0 not in l['joints'] and l['m'] > 0]
    m_rot = sum(l['m'] for l in rot)
    c_rot = sum(l['m'] * l['p'] for l in rot) / m_rot
    Jzz = 0.0
    for l in rot:
        r = float(np.hypot(l['p'][0], l['p'][1]))
        rr = 0.045 if l['name'] == 'plate' else 0.020
        Jzz += l['m'] * (r ** 2 + rr ** 2)
    m_fix = sum(l['m'] for l in fix)
    c_fix = sum(l['m'] * l['p'] for l in fix) / m_fix
    m_all = m_rot + m_fix
    c_all = (m_rot * c_rot + m_fix * c_fix) / m_all
    r_off = float(np.hypot(c_rot[0], c_rot[1]))
    return dict(m_rot=m_rot, com_rot=c_rot, Jzz=Jzz, unbalance=m_rot * C.G * r_off, r_offset=r_off,
                m_fix=m_fix, com_fix=c_fix, m_all=m_all, com_all=c_all, links=links)


# ---------------------------------------------------------------- 轨迹
def analyze_traj(Q, fps, H=C.H_NOM, m_fig=C.M_NOM, unload=None):
    Q = np.asarray(Q, float)
    N = len(Q)
    dt = 1.0 / fps
    t = np.arange(N) * dt
    qdot = np.gradient(Q, dt, axis=0)
    qddot = np.gradient(qdot, dt, axis=0)
    eta = C.UNLOAD_NOM if unload is None else unload

    gv = np.array([0.0, 0.0, -C.G])
    sc0 = K.fk(Q[0], H)
    links0 = build_links(sc0, H, m_fig)
    names = [l['name'] for l in links0]
    masses = np.array([l['m'] for l in links0])
    chains = [l['joints'] for l in links0]
    kind = [l['chain'] for l in links0]
    nlink = len(links0)

    Ppos = np.zeros((N, nlink, 3))
    coms = np.zeros((N, 3))
    pels = np.zeros((N, 5))
    resid = np.zeros(N)
    scs = []
    for k in range(N):
        pel, r, sc, _ = K.solve_pelvis(Q[k], H, iters=2)
        scs.append(sc)
        pels[k] = pel
        resid[k] = r
        lk = build_links(sc, H, m_fig)
        for i, l in enumerate(lk):
            Ppos[k, i] = l['p']
        coms[k] = sum(l['m'] * l['p'] for l in lk) / sum(l['m'] for l in lk)

    acc = np.gradient(np.gradient(Ppos, dt, axis=0), dt, axis=0)
    taus = np.zeros((N, C.NJ))
    upper_idx = [i for i in range(nlink) if kind[i] == 'upper' and masses[i] > 0]
    leg_joints = np.array([j['i'] for j in C.J if j['chain'] in ('legL', 'legR')])

    for k in range(N):
        sc = scs[k]
        for i in range(nlink):
            if not chains[i] or masses[i] <= 0:
                continue
            F = masses[i] * (acc[k, i] - gv)
            for j in chains[i]:
                o, a = sc['axes'][j]
                taus[k, j] += -float(np.cross(Ppos[k, i] - o, F) @ _axis(a))
        # 闭链项（惯性版）：上半身 + 卸载力
        Fbrk = np.array([0.0, 0.0, eta * m_fig * C.G])
        Wup = masses[upper_idx].sum() * C.G
        Fhip = np.array([0.0, 0.0, (Wup - float(Fbrk[2])) / 2.0])
        hips = (sc['P']['hip_L'], sc['P']['hip_R'])
        for j in leg_joints:
            o, a = sc['axes'][j]
            Ms = np.zeros(3)
            for i in upper_idx:
                if masses[i] <= 0:
                    continue
                Ms += np.cross(Ppos[k, i] - o, masses[i] * (acc[k, i] - gv))
            Ms += np.cross(sc['P']['pelvis'] - o, Fbrk)
            for hp in hips:
                Ms += np.cross(hp - o, Fhip)
            taus[k, j] += -float(Ms @ _axis(a))
    return dict(t=t, Q=Q, qdot=qdot, qddot=qddot, tau=taus, com=coms,
                mass=float(masses.sum()), links=links0, pel=pels, resid=resid)


# ---------------------------------------------------------------- 线缆
CABLE_OD = 0.0015
CABLE_RMIN_FACTOR = 6.0     # 最小弯曲半径 = 6× 线径


def cable_analysis():
    """每个关节的线缆"跨关节"长度变化与所需服务环。

    模型：跨关节的线缆锚点在两侧连杆上，距关节轴 d=12 mm、离轴 h（服务环半径）。
          两端点随关节角 θ 变化 → 所需长度 L(θ) = |A − B(θ)|。
    """
    d, h = 0.012, 0.010
    rows = []
    for j in C.J:
        if j['chain'] == 'base':
            continue
        lo, hi = np.deg2rad(j['lim'][0]), np.deg2rad(j['lim'][1])
        def L(th):
            c, s = np.cos(th), np.sin(th)
            dx = 0.0
            dy = h * c + d * s - h
            dz = h * s - d * c + d
            return np.sqrt(dx * dx + dy * dy + dz * dz)
        lmin, lmax = L(lo), L(hi)
        if L(0) > min(lmin, lmax):
            lmin = min(lmin, lmax, L(0))
        slack = abs(lmax - lmin)
        rows.append(dict(j=j['i'], name=j['name'], chain=j['chain'],
                         range=abs(j['lim'][1] - j['lim'][0]),
                         slack_mm=slack * 1000,
                         bend_r_mm=h * 1000,
                         ok_bend=h >= CABLE_RMIN_FACTOR * CABLE_OD))
    return rows
