"""
FigureDrive SIM-M · 质量模型与动力学

扭矩模型（雅可比转置，L2）
--------------------------------
对每个"刚体块" i（手办各段 / 适配件 / 舵机 / 框架），其质心 p_i、质量 m_i：
    tau_j = sum_i [ (p_i - o_j) x m_i (a_i - g) ] · z_j      (j 属于 i 的运动链)
即"远端质量 + 质心加速度"的准刚体模型。a_i 由轨迹二阶差分得到，
因此离心/科氏效应已隐含在 a_i 里；仅忽略各连杆绕自身质心的转动惯量
（本尺度最大贡献 <3%，见 report 误差来源）。
静态扭矩即 a_i = 0 的特例。
"""
import numpy as np
from . import config as C
from .kinematics import fk, capsules, clearance_matrix, SIDES


# ------------------------------------------------------------------ 刚体块表
def build_links(sc, H, m_fig, servos='SCS0009'):
    """返回 list of dict(name, p, m, joints[set])。"""
    P, R, g = sc['P'], sc['R'], sc['geom']
    ms = C.mass_of(H, m_fig)
    srv = C.SERVO[servos]['mass']
    adp = C.ADP
    L = []

    def add(name, p, m, joints):
        L.append(dict(name=name, p=np.asarray(p, float), m=m, joints=set(joints)))

    # --- 固定件（不参与关节扭矩，只进重心/支撑）
    add('base', np.array([0, 0, C.BASE_H / 2]), C.M_FIX_BASE, set())
    # --- 旋转体
    add('plate', np.array([0, 0, C.Z_TABLE - C.TURNTABLE_T / 2]), C.M_ROT_PLATE, {12})
    add('frame', np.array([0, C.COLUMN_Y, C.Z_TABLE + 0.140]), C.M_ROT_FRAME, {12})
    add('ebox', P['ebox_c'], C.M_ROT_EBOX, {12})
    add('fig_lower', np.array([0, 0, C.Z_TABLE + 0.33 * H]), ms['lower'], {12})
    # --- 躯干链
    add('torso', P['waist'] + sc['R_torso'] @ np.array([0, 0, 0.55 * g['l_torso']]),
        ms['torso_up'] + C.ADP['waist_bracket'], {12, 0, 1})
    add('head', P['head_c'], ms['head'] + C.ADP['head_bracket'], {12, 0, 1, 2, 3})
    # --- 臂链
    for s, base in (('L', 4), ('R', 8)):
        ip, ir, ie, iw = base, base + 1, base + 2, base + 3
        sh, el, wr, hd = P[f'sh_{s}'], P[f'el_{s}'], P[f'wr_{s}'], P[f'hand_{s}']
        up_chain = {12, 0, 1, ip, ir}
        fo_chain = up_chain | {ie}
        hd_chain = fo_chain | {iw}
        add(f'shoulder_servo_{s}',
            sh + sc['R_torso'] @ np.array([SIDES[s] * (g['r_arm'] + 0.0225), 0, 0]),
            srv + adp['shoulder_clamp'], {12, 0, 1})
        add(f'uarm_{s}', sh + 0.45 * (el - sh), ms['upper_arm'] + adp['upperarm_clamp'], up_chain)
        add(f'elbow_servo_{s}', el, srv + adp['elbow_clamp'], up_chain)
        add(f'farm_{s}', el + 0.40 * (wr - el), ms['forearm'] + adp['forearm_clamp'], fo_chain)
        add(f'wrist_servo_{s}', wr, srv + adp['wrist_clamp'], fo_chain)
        add(f'hand_{s}', hd, ms['hand'] + adp['hand_clamp'], hd_chain)
    return L


# ------------------------------------------------------------------ 静态
def analyze_pose(q_deg, H=C.H_NOM, m_fig=C.M_NOM, servos='SCS0009'):
    sc = fk(q_deg, H)
    q = sc['q']
    links = build_links(sc, H, m_fig, servos)
    tau = np.zeros(C.NJ)
    gvec = np.array([0.0, 0.0, -C.G])
    for ln in links:
        if not ln['joints']:
            continue
        m = ln['m']
        if m <= 0:
            continue
        for j in ln['joints']:
            o, a = sc['axes'][j]
            M = np.cross(ln['p'] - o, m * gvec)
            tau[j] += -float(M @ (a / np.linalg.norm(a)))
    com = _com(links)
    env = _envelope(sc)
    clr, caps = clearance_matrix(sc, H)
    return dict(sc=sc, links=links, tau=tau, com=com, env=env,
                clearance=clr, caps=caps, q=q)


def _com(links):
    M = sum(l['m'] for l in links)
    p = sum(l['m'] * l['p'] for l in links) / M
    return p, M


def _envelope(sc):
    P = sc['P']
    pts = np.array([v for v in P.values() if isinstance(v, np.ndarray)])
    caps = capsules(sc)
    rad, zmax = 0.0, -1e9
    for k, v in caps.items():
        p0, p1, r = v[0], v[1], v[2]
        for p in (p0, p1):
            rad = max(rad, float(np.hypot(p[0], p[1])) + r)
            zmax = max(zmax, float(p[2]) + r)
    for p in pts:
        rad = max(rad, float(np.hypot(p[0], p[1])))
        zmax = max(zmax, float(p[2]))
    return dict(radius=float(rad), zmax=float(zmax))


def split_mass(H=C.H_NOM, m_fig=C.M_NOM, servos='SCS0009'):
    """固定件 / 旋转体 的质量、质心、绕 z 惯量、静不平衡力矩。"""
    sc = fk([0] * C.NJ, H)
    links = build_links(sc, H, m_fig, servos)
    rot = [l for l in links if 12 in l['joints'] and l['m'] > 0]
    fix = [l for l in links if 12 not in l['joints'] and l['m'] > 0]
    m_rot = sum(l['m'] for l in rot)
    c_rot = sum(l['m'] * l['p'] for l in rot) / m_rot
    J = 0.0
    for l in rot:
        r = float(np.hypot(l['p'][0], l['p'][1]))
        rr = 0.045 if l['name'] == 'plate' else 0.020
        J += l['m'] * (r ** 2 + rr ** 2)
    m_fix = sum(l['m'] for l in fix)
    c_fix = sum(l['m'] * l['p'] for l in fix) / m_fix
    m_all = m_rot + m_fix
    c_all = (m_rot * c_rot + m_fix * c_fix) / m_all
    r_off = float(np.hypot(c_rot[0], c_rot[1]))
    return dict(m_rot=m_rot, com_rot=c_rot, Jzz=J, unbalance=m_rot * C.G * r_off,
                r_offset=r_off, m_fix=m_fix, com_fix=c_fix,
                m_all=m_all, com_all=c_all)


def turntable_inertia(H=C.H_NOM, m_fig=C.M_NOM, servos='SCS0009'):
    s = split_mass(H, m_fig, servos)
    return s['Jzz'], s['m_rot']


# ------------------------------------------------------------------ 轨迹
def analyze_traj(Q, fps, H=C.H_NOM, m_fig=C.M_NOM, servos='SCS0009'):
    """Q: (N,13) deg 轨迹。返回时间序列：tau, com, env（逐帧）。"""
    Q = np.asarray(Q, float)
    N = len(Q)
    dt = 1.0 / fps
    t = np.arange(N) * dt
    qdot = np.gradient(Q, dt, axis=0)                       # deg/s
    qddot = np.gradient(qdot, dt, axis=0)                   # deg/s^2

    # 逐帧求所有刚体质心位置 -> 加速度
    coms, pos, masses, chains = [], [], [], []
    taus = np.zeros((N, C.NJ))
    gvec = np.array([0.0, 0.0, -C.G])

    P_all = np.zeros((N, 0))
    links0 = None
    for k in range(N):
        sc = fk(Q[k], H)
        links = build_links(sc, H, m_fig, servos)
        if links0 is None:
            links0 = links
            masses = np.array([l['m'] for l in links])
            chains = [l['joints'] for l in links]
            names = [l['name'] for l in links]
            nlink = len(links)
            P_all = np.zeros((N, nlink, 3))
        for i, l in enumerate(links):
            P_all[k, i] = l['p']
        c = sum(l['m'] * l['p'] for l in links) / sum(l['m'] for l in links)
        coms.append(c)

    acc = np.gradient(np.gradient(P_all, dt, axis=0), dt, axis=0)
    for k in range(N):
        sc = fk(Q[k], H)          # 需要关节轴，重复算（可缓存，N 小无所谓）
        for i, ln in enumerate(links0):
            if not ln['joints'] or masses[i] <= 0:
                continue
            F = masses[i] * (acc[k, i] - gvec)
            for j in chains[i]:
                o, a = sc['axes'][j]
                M = np.cross(P_all[k, i] - o, F)
                taus[k, j] += -float(M @ (a / np.linalg.norm(a)))

    coms = np.array(coms)
    return dict(t=t, Q=Q, qdot=qdot, qddot=qddot, tau=taus, com=coms,
                mass=float(sum(x['m'] for x in links0)), links=links0)


# ------------------------------------------------------------------ 轴系惯量与转台
def turntable_inertia(H=C.H_NOM, m_fig=C.M_NOM, servos='SCS0009'):
    """旋转体绕 z 轴的转动惯量（质点近似 + 自身回转半径 0.6r）。"""
    sc = fk([0] * C.NJ, H)
    links = build_links(sc, H, m_fig, servos)
    J, M = 0.0, 0.0
    for l in links:
        if 12 not in l['joints'] or l['m'] <= 0:
            continue
        r = float(np.hypot(l['p'][0], l['p'][1]))
        rr = 0.04 if l['name'] in ('plate',) else 0.020
        J += l['m'] * (r ** 2 + rr ** 2)
        M += l['m']
    return J, M


def support_check(com, z_com):
    """支撑多边形 280x280，返回最小边距与倾覆角。"""
    mx = C.SUPPORT_HALF - abs(com[0])
    my = C.SUPPORT_HALF - abs(com[1])
    margin = min(mx, my)
    tip = np.degrees(np.arctan2(margin, max(z_com, 1e-6)))
    offset = float(np.hypot(com[0], com[1]))
    return dict(margin=float(margin), tip_deg=float(tip), offset=offset)
