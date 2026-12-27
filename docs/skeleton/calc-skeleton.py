#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""FD-SK-F15 v0 骨架级整机 —— 单源数字

一条命令重算全部校核量：
    python3 calc-skeleton.py
输出：checks.csv / mass.csv / bom.csv / dof.csv / motions.json / summary.json
口径：mm / g / N / N·m / deg / s / 元。证据等级 L1 实测 / L2 计算 / L3 规格书 / L4 估算。
"""
import csv, json, math, os

HERE = os.path.dirname(os.path.abspath(__file__))
G = 9.81e-3  # N per g

# ---------------------------------------------------------------- 1 输入
# 手办（L3 官方 145 mm；质量与关节行程为 L4 推断，见 md §1.2）
FIG = dict(H=145, m=75,
           z_neck=125, z_head=135, z_sh=119, z_elbow=92, z_wrist=71,
           z_hip=68, z_knee=39, z_ankle=9, x_sh=15,
           upper=27, fore=21, hand=6)

# 执行器（L3 规格书）
SCS = dict(m=20, t_stall=0.147, i_idle=0.11, i_hold=0.186, i_start=0.29, cost=58)
STS = dict(m=60, t_stall=3.0, i_idle=0.10, i_hold=0.16, i_start=0.26, cost=95)

# 手办各关节静摩擦（L4 推断：按 320 g 参考模型 0.08 按质量比 0.234 折算，向下取整）
FRIC = dict(head=0.010, torso=0.020, shoulder=0.020, elbow=0.010, wrist=0.006, hip=0.019, knee=0.016, ankle=0.012)
# 力矩上限：min(3×摩擦, 该关节绝对上限)。绝对值按 R3 的 0.15 / 0.18 按质量比下调（见 md §6.2）
CAP = {k: round(min(3 * v, 0.15), 3) for k, v in FRIC.items()}
CAP['torso'] = 0.060   # 胸球关节比头/腕粗，允许 3× 摩擦后再留 40% 余量

# 夹持面（S1 判据：单片 3–5 N，接触 ≥8×8 mm，硅胶 A30–40 厚 ≥1 mm）
PAD_N = 4.8           # 单片法向力 N（S1 上限 5 N）
MU_SIL = 0.9          # 硅胶/PVC 摩擦系数（L4，实测档 0.6–1.2）
PAD_A = 8 * 8         # mm²
E_SIL = 1.2           # MPa 硅胶 25% 压缩时的等效模量（L4）

# 机器几何（mm，原点 = 平台盘上表面中心）
GEO = dict(base=200, base_t=8, tt_d=120, tt_t=6, plat_d=120, plat_t=5,
           z_plat=0, z_tt=-35, z_base=-88, col_y=-72, col_h=172,
           z_slider=90, z_chest=101, r_chest=20, z_sh=119, r_shoulder=15,
           x_pod=30, z_head_yoke=150)

def pad_cap(n_pads, r_mm):
    """摩擦型夹持面可传扭矩 N·m"""
    return MU_SIL * PAD_N * n_pads * r_mm / 1000.0

# ---------------------------------------------------------------- 2 手臂质量与力矩
# s = 沿上臂/前臂的距离（mm），负值在肩后（配重侧）
ARM0 = [
    ('pod_arm',      12, 'upper',  8),
    ('elbow_servo',  20, 'upper', 22),
    ('upper_clamp',   6, 'upper',  4),
    ('fore_clamp',    5, 'fore',   5),
    ('cable_guide',   2, 'fore',  14),
]
def _mk_arm(cw):
    return ARM0 + [('counterweight', cw, 'upper', -12)]
ARM = _mk_arm(12)   # 先给缺省值，下方按"全行程最大力矩最小"重选

def arm_moment(sh_pitch, elbow):
    """返回 (对手办肩关节的力矩, 对肘关节的力矩) N·m，含手办自身肢体质量"""
    th = math.radians(sh_pitch); ph = math.radians(elbow)
    # 肩关节处坐标：上臂沿 -z 转 th（+ 为前抬）
    def pos(kind, s):
        if kind == 'upper':
            return (s * math.sin(th), -s * math.cos(th))
        # 前臂：相对上臂再转 -elbow（屈肘向前）
        a = th + ph
        ex, ez = FIG['upper'] * math.sin(th), -FIG['upper'] * math.cos(th)
        return (ex + s * math.sin(a), ez - s * math.cos(a))
    m_sh = 0.0; m_el = 0.0
    for name, m, kind, s in ARM:
        x, z = pos(kind, s)
        m_sh += m * G * x / 1000.0
        if kind == 'fore':
            m_el += m * G * (x - FIG['upper'] * math.sin(th)) / 1000.0
    # 手办自身前臂+手（约 4.5 g，CoM 在前臂中点）
    xf, _ = pos('fore', FIG['fore'] * 0.45)
    m_sh += 4.5 * G * xf / 1000.0
    m_el += 4.5 * G * FIG['fore'] * 0.45 / 1000.0
    return abs(m_sh), abs(m_el)

# 配重取 20 g/臂：解析最优在 ≥29 g（残余 6.06 mN·m），但 20 g 只多 0.5 mN·m，
# 省 18 g 死重与转动惯量——按"够用即止"取 20 g，见 md §3.4
CW = 20
ARM = _mk_arm(CW)
best_sh = max((arm_moment(a, e)[0] for a in range(-20, 141, 5) for e in range(0, 136, 5)))
best_el = max((arm_moment(a, e)[1] for a in range(-20, 141, 5) for e in range(0, 136, 5)))
T_SH = best_sh + FRIC['shoulder']      # 需克服的：外骨骼自重 + 手办关节摩擦
T_EL = best_el + FRIC['elbow']

# ---------------------------------------------------------------- 3 质量表
MASS = [
    ('B1', '底板 200×200×8', 'PETG', 170, 1, 'FDM'),
    ('B2', '底脚配重钢板 4×30 g', 'Q235', 120, 1, '激光切'),
    ('B3', '转台盘 Ø120×6', 'PETG', 60, 1, 'FDM'),
    ('B4', '立筒 Ø36×26 + 平台盘 Ø120×5', 'PETG', 90, 1, 'FDM'),
    ('B5', '转台座/立板', 'PETG', 30, 1, 'FDM'),
    ('B6', 'STS3215 底座舵机', '外购', 60, 1, '—'),
    ('B7', '轴承 6810ZZ + 51106 + 联轴器', 'GCr15', 30, 1, '外购'),
    ('B8', '电源/急停/接插件/线束', '—', 40, 1, '外购'),
    ('C1', '背立柱 2020×172', '6063', 95, 1, '切割'),
    ('C2', '骨盆滑台（含锁紧）', 'PETG', 35, 1, 'FDM'),
    ('C3', '背架 E0', 'PETG', 40, 1, 'FDM'),
    ('C4', '夹具 FD-M2F-01（复用）', 'PETG+硅胶', 15.7, 1, 'FDM'),
    ('C5', '胸环 Ø40（3 滚轮支承）', 'PETG', 20, 1, 'FDM'),
    ('C6', '肩桥 + 2×pod 架', 'PETG', 30 + 44, 1, 'FDM'),
    ('C7', '头架（含 yaw/pitch 座）', 'PETG', 20, 1, 'FDM'),
    ('C8', '上臂夹总成 ×2', 'PETG+硅胶', 36, 2, 'FDM'),
    ('C9', '前臂夹 ×2', 'PETG+硅胶', 16, 2, 'FDM'),
    ('C10', '肩配重 2×12 g', 'Q235', 24, 2, '外购'),
    ('C11', '线束/导向/球头', '—', 40, 1, '外购'),
]
M_STRUCT = sum(m for _, _, _, m, _, _ in MASS)
M_ACT = 9 * SCS['m']          # B6 已在 MASS 里，避免重复计
M_ROT = sum(m for k, _, _, m, _, _ in MASS if k.startswith('C')) + M_ACT + FIG['m']  # 底座舵机不随台转
M_ALL = M_STRUCT + M_ACT + FIG['m']

# 重心（y, z）：粗分块
_mb = sum(m for k, _, _, m, _, _ in MASS if k.startswith('B'))
_mc = sum(m for k, _, _, m, _, _ in MASS if k.startswith('C'))
COM = [('base', _mb - 60, -10, -70), ('col+E0', _mc, -30, 60),
       ('act', M_ACT, -10, 110), ('sts', 60, -10, -60), ('fig', 75, 0, 88)]
cy = sum(m * y for _, m, y, _ in COM) / sum(m for _, m, _, _ in COM)
cz = sum(m * z for _, m, _, z in COM) / sum(m for _, m, _, _ in COM)
M_TOT = sum(m for _, m, _, _ in COM)

# ---------------------------------------------------------------- 4 底座
R_ARM = 90.0                        # 手前伸最大半径（举枪）
M_OVER = (2 * SCS['m'] + 2 * 12 + 2 * 11) * G  # 前伸部分质量（含手办前臂）
T_OVERTURN = M_OVER * R_ARM / 1000.0
FOOT_R = 90.0                      # 4 脚垫内缩到 180×180，取最不利支点半径
T_RESTORE = M_TOT * G * FOOT_R / 1000.0
IZ = M_ROT / 1000.0 * (0.035 ** 2)   # kg·m²，旋转体质量集中在 r≈35 mm
ALPHA = math.radians(300)           # 底座最大角加速度（A2 动作）
T_BASE_INERTIA = IZ * ALPHA
T_BASE = T_BASE_INERTIA + 0.02      # + 轴承摩擦
T_BEARING_STATIC = M_ROT * G * abs(cy) / 1000.0

# ---------------------------------------------------------------- 5 总线 / 电源
NODE_A = [1, 2, 3, 5, 6, 8, 10, 11, 13]
NODE_B = [25]
FRAME_A = 3 * len(NODE_A) + 8
BUS_BPS = 1_000_000
BUS_UTIL = FRAME_A * 8 * 100 / BUS_BPS * 100   # %
C_PF = 9 * 36 + 60                  # 9 节点 + 0.6 m 线
TR_NS = 120 * C_PF / 910            # R3 实测标定：910 pF → 120 ns
I_PEAK = 9 * SCS['i_start'] + STS['i_start']
I_HOLD = 9 * SCS['i_hold'] + STS['i_hold']
P_HOLD = 12 * I_HOLD

# ---------------------------------------------------------------- 6 动作库
# 每段：[t, {joint: deg}]，段内余弦缓动；joint 名沿用 rig_FD-R3 命名
Z = dict(head_yaw=0, head_pitch=0, waist_yaw=0, base_yaw=0,
         sh_L_pitch=0, sh_L_roll=8, elbow_L=8,
         sh_R_pitch=0, sh_R_roll=8, elbow_R=8)

def TR(*steps):
    """关键帧：未写的关节保持上一帧值（绝对姿态序列，不是增量）"""
    out = []; cur = dict(Z)
    for t, kw in steps:
        cur = dict(cur); cur.update(kw); out.append([t, dict(cur)])
    return out

MOTIONS = {
 'A1': dict(name='举枪瞄准', dur=4.5, tracks=TR(
    (0.00, {}),
    (0.55, dict(head_pitch=4, head_yaw=6)),
    (1.55, dict(sh_R_pitch=58, sh_R_roll=16, elbow_R=62, head_pitch=5, head_yaw=10, waist_yaw=8,
               sh_L_pitch=36, sh_L_roll=18, elbow_L=45)),
    (2.05, dict(sh_L_pitch=50, sh_L_roll=20, elbow_L=76, waist_yaw=9)),
    (2.85, dict(sh_R_pitch=59, elbow_R=63, sh_L_pitch=51, elbow_L=77, head_pitch=6, head_yaw=11)),
    (4.50, dict(sh_R_pitch=0, sh_R_roll=8, elbow_R=8, sh_L_pitch=0, sh_L_roll=8, elbow_L=8,
                head_pitch=0, head_yaw=0, waist_yaw=0)))),
 'A2': dict(name='转身展示', dur=3.6, tracks=TR(
    (0.00, {}),
    (0.50, dict(head_yaw=12, head_pitch=2)),
    (2.60, dict(waist_yaw=20, base_yaw=100, head_yaw=18, sh_R_pitch=6, sh_L_pitch=4)),
    (3.60, {}))),
 'A3': dict(name='点头应答', dur=2.2, tracks=TR(
    (0.00, {}), (0.55, dict(head_pitch=18, head_yaw=4)), (0.92, dict(head_pitch=2)),
    (1.30, dict(head_pitch=15, head_yaw=2)), (1.62, dict(head_pitch=2)), (2.20, dict(head_yaw=0)))),
 'A4': dict(name='抬手挥别', dur=3.6, tracks=TR(
    (0.00, {}),
    (1.15, dict(sh_R_pitch=96, sh_R_roll=26, elbow_R=72, head_yaw=-8, head_pitch=-4)),
    (1.45, dict(sh_R_pitch=98, sh_R_roll=27, elbow_R=78)),
    (1.75, dict(sh_R_pitch=96, sh_R_roll=26, elbow_R=66)),
    (2.05, dict(sh_R_pitch=98, sh_R_roll=27, elbow_R=78)),
    (2.35, dict(sh_R_pitch=96, sh_R_roll=26, elbow_R=66)),
    (2.65, dict(sh_R_pitch=98, sh_R_roll=27, elbow_R=78)),
    (3.60, dict(sh_R_pitch=0, sh_R_roll=8, elbow_R=8, head_yaw=0, head_pitch=0)))),
 'A5': dict(name='小幅摆动', dur=4.0, tracks=TR(
    (0.00, {}),
    (0.55, dict(waist_yaw=6, base_yaw=-8, sh_L_pitch=4, sh_R_pitch=4, head_yaw=-5, head_pitch=2)),
    (1.60, dict(waist_yaw=-6, base_yaw=8, head_yaw=5, head_pitch=-2)),
    (2.70, dict(waist_yaw=5, base_yaw=-6, head_yaw=-4, head_pitch=1)),
    (4.00, dict(waist_yaw=0, base_yaw=0, head_yaw=0, head_pitch=0, sh_L_pitch=0, sh_R_pitch=0)))),
}

VMAX = dict(head_yaw=180, head_pitch=180, waist_yaw=120, base_yaw=120,
            sh_L_pitch=180, sh_L_roll=120, elbow_L=180,
            sh_R_pitch=180, sh_R_roll=120, elbow_R=180)
AMAX = dict(head_yaw=1200, head_pitch=1200, waist_yaw=900, base_yaw=600,
            sh_L_pitch=1500, sh_L_roll=900, elbow_L=1200,
            sh_R_pitch=1500, sh_R_roll=900, elbow_R=1200)

def interp(tr, t):
    if t <= tr[0][0]: return tr[0][1]
    if t >= tr[-1][0]: return tr[-1][1]
    for i in range(len(tr) - 1):
        t0, a = tr[i]; t1, b = tr[i + 1]
        if t0 <= t <= t1:
            u = (t - t0) / (t1 - t0)
            w = 0.5 - 0.5 * math.cos(math.pi * u)
            return {k: a[k] + (b[k] - a[k]) * w for k in a}
    return tr[-1][1]

def motion_stats(m):
    dt = 1 / 100.0
    n = int(m['dur'] / dt) + 1
    q = [interp(m['tracks'], i * dt) for i in range(n)]
    out = {}
    for j in Z:
        vs = [(q[i + 1][j] - q[i][j]) / dt for i in range(n - 1)]
        vmax = max(abs(v) for v in vs)
        amax = max(abs(vs[i + 1] - vs[i]) / dt for i in range(len(vs) - 1))
        rng = (min(x[j] for x in q), max(x[j] for x in q))
        out[j] = dict(vmax=vmax, amax=amax, lo=rng[0], hi=rng[1])
    return out

MOT_STATS = {k: motion_stats(v) for k, v in MOTIONS.items()}

# 动作越界检查（对照机械挡块）
MECH = dict(head_yaw=38, head_pitch_lo=-20, head_pitch_hi=25, waist_yaw=22,
            sh_pitch_lo=-12, sh_pitch_hi=110, sh_roll_lo=8, sh_roll_hi=30,
            elbow_lo=5, elbow_hi=120, base_lo=-140, base_hi=140)

def range_violations():
    bad = []
    for mk, st in MOT_STATS.items():
        for j, s in st.items():
            if j == 'head_yaw' and abs(s['hi']) > MECH['head_yaw']: bad.append((mk, j, s['hi']))
            if j == 'head_pitch' and (s['lo'] < MECH['head_pitch_lo'] or s['hi'] > MECH['head_pitch_hi']): bad.append((mk, j, s))
            if j == 'waist_yaw' and abs(s['hi']) > MECH['waist_yaw']: bad.append((mk, j, s['hi']))
            if j.startswith('sh') and j.endswith('pitch') and (s['lo'] < MECH['sh_pitch_lo'] - 1 or s['hi'] > MECH['sh_pitch_hi']): bad.append((mk, j, s))
            if j.startswith('sh') and j.endswith('roll') and (s['lo'] < MECH['sh_roll_lo'] - 1 or s['hi'] > MECH['sh_roll_hi']): bad.append((mk, j, s))
            if j.startswith('elbow') and (s['hi'] > MECH['elbow_hi']): bad.append((mk, j, s['hi']))
            if j == 'base_yaw' and abs(s['hi']) > MECH['base_lo'] * -1: bad.append((mk, j, s['hi']))
    return bad

VIOL = range_violations()
SPEED_VIOL = [(mk, j, round(s['vmax'], 1), VMAX[j]) for mk, st in MOT_STATS.items()
              for j, s in st.items() if s['vmax'] > VMAX[j] + 1e-6]
ACC_VIOL = [(mk, j, round(s['amax'], 0), AMAX[j]) for mk, st in MOT_STATS.items()
            for j, s in st.items() if s['amax'] > AMAX[j] + 1e-6]

# ---------------------------------------------------------------- 7 校核表
CH = []
def chk(cid, item, dem, cap, unit, note):
    sf = cap / dem if dem else float('inf')
    CH.append(dict(id=cid, item=item, demand=round(dem, 4), capacity=round(cap, 4),
                   unit=unit, sf=round(sf, 2), note=note))

chk('C1', '手办肩关节承受力矩（含外骨骼自重）', T_SH, CAP['shoulder'], 'N·m', 'S2：≤3× 摩擦；外骨骼已配平')
chk('C2', '上臂夹爪抗滑（3 垫 120°）', T_SH, pad_cap(3, 4.0), 'N·m', 'Ø8 上臂 r=4 mm，μ0.9，4.8 N/片')
chk('C3', '手办肘关节承受力矩', T_EL, CAP['elbow'], 'N·m', '前臂侧仅 7 g')
chk('C4', '前臂夹爪抗滑', T_EL, pad_cap(3, 3.5), 'N·m', 'Ø7 前臂 r=3.5 mm')
chk('C5', '手办胸球关节 yaw 力矩', FRIC['torso'] + 0.004, CAP['torso'], 'N·m', '含滚轮支承摩擦')
chk('C6', '胸环夹持抗滑（yaw）', FRIC['torso'] + 0.004, pad_cap(3, 12.0), 'N·m', '胸围 r=12 mm')
chk('C7', '腰托 yaw 反力矩（夹具备份路径）', FRIC['torso'] + 0.004, pad_cap(2, 7.0), 'N·m', 'V 鞍 2 垫 r=7 mm')
chk('C8', '手办颈关节 yaw 力矩', FRIC['head'], CAP['head'], 'N·m', '—')
chk('C9', '头夹（颈环 2 垫 + 后脑 1 垫）抗滑', FRIC['head'], 0.6 * (2 * PAD_N * 5 + PAD_N * 10) / 1000, 'N·m', '颈 r=5、后脑 r=10')
chk('C10', '背孔插头竖向剪切（复用 F15）', 1.47, 127.7, 'N', 'fixture-f15 C6')
chk('C11', '背板折减抗撕（复用 F15）', 15.0, 75.4, 'N', 'fixture-f15 C5b，SF 5.0')
chk('C12', '整机抗倾覆（手前伸 90 mm）', T_OVERTURN, T_RESTORE, 'N·m', '底板 200×200、整机 CoM')
chk('C13', '底座轴承静倾覆', T_BEARING_STATIC, 1.2, 'N·m', '6810 估算额定，L4')
chk('C14', '底座舵机扭矩（含惯量）', T_BASE, STS['t_stall'], 'N·m', 'Iz 0.001 kg·m² 级')
chk('C15', '总线占用（9 节点/100 Hz）', BUS_UTIL, 100, '%', f'{FRAME_A} B 稀疏帧')
chk('C16', '总线上升沿占位宽（1 Mbps）', TR_NS, 100, 'ns', f'C={C_PF} pF')
chk('C17', '电源峰值电流（9 同启 + 底座）', I_PEAK, 5.0, 'A', '12 V/5 A 适配器')
chk('C18', '台面占用（200×200）', 200, 300, 'mm', 'R-PERF-01')
chk('C19', '整机高（含头架）', 252, 300, 'mm', 'v0 自定 ≤300；台面下 92 + 台上 160')

# ---------------------------------------------------------------- 8 输出
def w(path, rows, cols):
    with open(os.path.join(HERE, path), 'w', newline='', encoding='utf-8') as f:
        wr = csv.writer(f); wr.writerow(cols)
        for r in rows: wr.writerow([r[c] for c in cols])

w('checks.csv', CH, ['id', 'item', 'demand', 'capacity', 'unit', 'sf', 'note'])
w('mass.csv', [dict(no=k, name=n, mat=m, mass_g=mg, qty=q, proc=p, total=mg * q) for k, n, m, mg, q, p in MASS],
  ['no', 'name', 'mat', 'mass_g', 'qty', 'proc', 'total'])

BOM = [
 ('1', 'ACT', 'SCS0009 总线舵机（20 g / 0.147 N·m）', '外购', 9, 58, '头部 2 + 腰部 1 + 肩 4 + 肘 2'),
 ('2', 'ACT', 'STS3215 总线舵机（底座 yaw）', '外购', 1, 95, '3 N·m，12 V'),
 ('3', 'STR', 'PETG 打印件合计 420 g', 'FDM', 1, 63, '含 3 套变体与废件'),
 ('4', 'STR', '2020 铝型材 172 mm', '切割', 1, 12, '—'),
 ('5', 'STR', '轴承 6810ZZ / 51106 / 683ZZ×3', '外购', 1, 29, '转台 + 胸环滚轮'),
 ('6', 'STR', '配重/底脚钢板 120 g + 肩配重 24 g', '激光切', 1, 12, 'Q235'),
 ('7', 'STR', '销/螺钉/轴/联轴器', '外购', 1, 45, 'M2–M4'),
 ('8', 'STR', 'Dyneema Ø0.6 + PTFE 管 + 张紧器', '外购', 1, 12, '躯干 yaw 拉线'),
 ('9', 'STR', '硅胶片/硅胶管（A30、A50）', '外购', 1, 15, '全部接触面'),
 ('10', 'ELE', 'ESP32-S3 DevKitC-1', '外购', 1, 55, '双 UART'),
 ('11', 'ELE', '12 V/5 A 适配器', '外购', 1, 42, '60 W'),
 ('12', 'ELE', 'DC-DC 5 V/3 A + 74HC126 + 2×2200 µF', '外购', 1, 22, '—'),
 ('13', 'ELE', '急停 + 继电器（切 12 V 电机域）', '外购', 1, 18, '硬件安全链'),
 ('14', 'ELE', '接插件/线束/热缩', '外购', 1, 45, '28 AWG 硅胶'),
 ('15', 'FIX', '夹具 FD-M2F-01（复用，含 13 项）', '已有', 1, 9.4, 'fixture-f15.md'),
 ('16', 'FIG', '验证手办 figma 早濑优香', '外购', 1, 408, '官方价'),
]
w('bom.csv', [dict(no=a, cat=b, name=c, src=d, qty=e, price=f, note=g, sub=round(e * f, 2)) for a, b, c, d, e, f, g in BOM],
  ['no', 'cat', 'name', 'src', 'qty', 'price', 'note', 'sub'])

# DOF 表
DOF = [
 (1, 'head_yaw', '头 左右转', 'z', '±38', '直驱同轴', 'SCS0009', '驱动', '头架'),
 (2, 'head_pitch', '头 俯仰', 'x', '−20…25', '直驱同轴', 'SCS0009', '驱动', '头架'),
 (3, 'waist_yaw', '腰 左右转', 'z', '±22', '拉线 2:1', 'SCS0009', '驱动', '胸环'),
 (4, 'waist_pitch', '腰 前后俯仰', 'x', '±6（被动）', '硅胶限位托', '—', '被动', '胸环'),
 (5, 'sh_L_pitch', '左肩 前抬', 'x', '−12…110', '直驱延长轴', 'SCS0009', '驱动', '肩 pod'),
 (6, 'sh_L_roll', '左肩 外展', 'y', '8…30', '直驱同轴', 'SCS0009', '驱动', '肩 pod'),
 (7, 'sh_L_yaw', '左上臂 旋内', '骨轴', '±20（手动）', '摩擦定位环', '—', '被动', '上臂夹'),
 (8, 'elbow_L', '左肘', 'x', '5…120', '直驱同轴', 'SCS0009', '驱动', '上臂夹'),
 (9, 'wrist_L', '左腕 摆动', 'x', '±40（手动）', '摩擦定位环', '—', '被动', '前臂夹'),
 (10, 'sh_R_pitch', '右肩 前抬', 'x', '−12…110', '直驱延长轴', 'SCS0009', '驱动', '肩 pod'),
 (11, 'sh_R_roll', '右肩 外展', 'y', '8…30', '直驱同轴', 'SCS0009', '驱动', '肩 pod'),
 (12, 'sh_R_yaw', '右上臂 旋内', '骨轴', '±20（手动）', '摩擦定位环', '—', '被动', '上臂夹'),
 (13, 'elbow_R', '右肘', 'x', '5…120', '直驱同轴', 'SCS0009', '驱动', '上臂夹'),
 (14, 'wrist_R', '右腕 摆动', 'x', '±40（手动）', '摩擦定位环', '—', '被动', '前臂夹'),
 (15, 'hip_L', '左髋（球）2 轴', 'x/z', '手办自锁', '不驱动', '—', '被动', '—'),
 (16, 'hip_R', '右髋（球）2 轴', 'x/z', '手办自锁', '不驱动', '—', '被动', '—'),
 (17, 'knee_L', '左膝', 'x', '手办自锁', '不驱动', '—', '被动', '—'),
 (18, 'knee_R', '右膝', 'x', '手办自锁', '不驱动', '—', '被动', '—'),
 (19, 'ankle_L', '左踝', 'x', '手办自锁', '不驱动', '—', '被动', '—'),
 (20, 'ankle_R', '右踝', 'x', '手办自锁', '不驱动', '—', '被动', '—'),
 (21, 'wrist_roll_L', '左腕 轴向', '骨轴', '±50（手动）', '摩擦定位环', '—', '被动', '前臂夹'),
 (22, 'wrist_roll_R', '右腕 轴向', '骨轴', '±50（手动）', '摩擦定位环', '—', '被动', '前臂夹'),
 (25, 'base_yaw', '底座 自转', 'z', '±140', '直驱同轴', 'STS3215', '驱动', '底座'),
]
w('dof.csv', [dict(slot=a, joint=b, cn=c, axis=d, rng=e, trans=f, act=g, kind=h, mount=i) for a, b, c, d, e, f, g, h, i in DOF],
  ['slot', 'joint', 'cn', 'axis', 'rng', 'trans', 'act', 'kind', 'mount'])

json.dump({k: dict(name=v['name'], dur=v['dur'], tracks=v['tracks'], stats=MOT_STATS[k]) for k, v in MOTIONS.items()},
          open(os.path.join(HERE, 'motions.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)

# 导出给绘图脚本
json.dump(dict(FIG=FIG, GEO=GEO, mass=dict(struct=M_STRUCT, act=M_ACT, rot=M_ROT, all=M_ALL, com_y=cy, com_z=cz),
               torque=dict(sh=T_SH, el=T_EL, base=T_BASE, inertia=T_BASE_INERTIA),
               cap=CAP, pads=PAD_N, checks=CH, dof=DOF,
               bus=dict(nodes=NODE_A + NODE_B, frame=FRAME_A, util=BUS_UTIL, c=C_PF, tr=TR_NS),
               power=dict(peak=I_PEAK, hold=I_HOLD, p_hold=P_HOLD),
               motions={k: dict(name=v['name'], dur=v['dur'], tracks=v['tracks'], stats=MOT_STATS[k]) for k, v in MOTIONS.items()}),
          open(os.path.join(HERE, 'summary.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)

print(f'肩 {T_SH*1000:.1f} mN·m / 夹爪 {pad_cap(3,4)*1000:.1f} → SF {pad_cap(3,4)/T_SH:.2f}')
print(f'肘 {T_EL*1000:.1f} mN·m / 夹爪 {pad_cap(3,3.5)*1000:.1f} → SF {pad_cap(3,3.5)/T_EL:.2f}')
print(f'质量 结构 {M_STRUCT:.0f} + 执行器 {M_ACT} + 手办 {FIG["m"]} = {M_ALL:.0f} g；旋转体 {M_ROT:.0f} g')
print(f'CoM ({cy:.1f}, {cz:.1f})；抗倾覆 {T_RESTORE:.2f}/{T_OVERTURN:.3f} = {T_RESTORE/T_OVERTURN:.1f}×')
print(f'总线 {BUS_UTIL:.2f}% 占用, tr {TR_NS:.0f} ns ({TR_NS/10:.1f}%)；峰值 {I_PEAK:.2f} A')
print('最小 SF:', min(c['sf'] for c in CH))
print('越界:', VIOL[:6], '超速:', SPEED_VIOL, '超加速:', ACC_VIOL)
for k, st in MOT_STATS.items():
    print(k, MOTIONS[k]['name'], f'{MOTIONS[k]["dur"]}s', 'vmax',
          round(max(s['vmax'] for s in st.values()), 1), 'amax', round(max(s['amax'] for s in st.values()), 0))
