"""
FigureDrive SIM-M · 参数与假设集中表

所有尺寸单位 m（打印时转 mm），角度对外用 deg，内部用 rad。
每个参数标注来源与证据等级：
  L1 实测 / L2 计算 / L3 规格书 / L4 估算
来源代号：
  REQ  = r2/requirements/requirements-v2.md
  PLAN = r2/requirements/technical-plan.md
  C04  = candidates/04-外骨骼版.html
  R1S  = r1/structure/structure-options.md
  DEM  = Dempster 人体测量比例（公开文献）
"""
import numpy as np

# ---------------------------------------------------------------- 基础几何
Z_TABLE = 0.180          # 台面（转台盘上表面）高，PLAN §2.1 [L2]
BASE_W = 0.280           # 固定底盘 280x280，REQ R-PERF-01 [L2]
BASE_H = 0.045           # 底盘厚，PLAN §2 [L4]
TURNTABLE_D = 0.200      # 转台盘 Ø200，PLAN §2 [L4]
TURNTABLE_T = 0.038      # 转台盘厚
COLUMN_Y = -0.085        # 立柱中心在 y（背后为 -y）[L4]
COLUMN_W = 0.026         # 立柱截面 26x26
COLUMN_TOP = 0.215       # 立柱顶（相对台面）→ 绝对 0.395，低于 230 mm 手办头顶
EBOX_Y0, EBOX_Y1 = -0.100, -0.145   # 电控舱 y 范围（贴立柱背面）
EBOX_Z0, EBOX_Z1 = 0.100, 0.200
EBOX_X = 0.045           # 电控舱半宽
SERVO_LEN = 0.030        # SCS0009 沿转轴方向长度
SHOULDER_STACK = 0.045   # 肩部 pitch+roll 两只舵机叠加后的横向长度

# 肩/腰横梁（可调滑槽行程 → 决定 190–230 适配区间）
BEAM_SHOULDER_Z = (0.140, 0.190)   # 肩横梁中心相对台面高，可调 50 mm [L4]
BEAM_WAIST_Z = (0.100, 0.140)      # 腰托相对台面高，可调 40 mm [L4]
BEAM_Y0, BEAM_Y1 = -0.085, -0.012  # 横梁从立柱前伸到肩/腰后方

# ---------------------------------------------------------------- 手办（1/10）
H_MIN, H_MAX = 0.190, 0.230        # 身高，REQ R-FIG-02
M_MIN, M_MAX = 0.180, 0.320        # 质量，REQ R-FIG-03
H_NOM, M_NOM = 0.200, 0.260        # 仿真的名义手办

# Dempster 比例（相对身高/体重）[L2]
DEMPSTER = dict(
    shoulder=0.818, waist=0.600, neck=0.840, head_c=0.925, hip=0.530,
    upper_arm=0.186, forearm=0.146, hand=0.070,
    m_head=0.081, m_torso_up=0.317, m_torso_low=0.502 - 0.190,
    m_upper_arm=0.028, m_forearm=0.020, m_hand=0.006,
    m_legs=0.320,
)
SHOULDER_HALF_W = 0.118            # 肩关节半宽/H  [L4]（1/10 素体 ≈ ±23.6 mm @200）
TORSO_R = 0.075                    # 躯干等效半径/H [L4]（腰围 55–85 → r 9–14 mm，取胸腰均值）
HEAD_R = 0.072                     # 头等效半径/H
ARM_R = 0.026                      # 上臂半径/H
FORE_R = 0.022

# ---------------------------------------------------------------- 执行器
SERVO = {
    'SCS0009': dict(w=0.020, d=0.020, h=0.030, mass=0.020,
                    stall=0.15, vmax_noload=360.0, src='C04 [L3]'),
    'SCS15':   dict(w=0.040, d=0.020, h=0.0405, mass=0.060,
                    stall=1.50, vmax_noload=300.0, src='C04 [L3]'),
    'STS3215': dict(w=0.045, d=0.024, h=0.048, mass=0.060,
                    stall=3.00, vmax_noload=270.0, src='PLAN §3 H5 [L3]'),
}

# 适配件与夹具附加质量（单侧单件）[L4]
ADP = dict(shoulder_clamp=0.006, upperarm_clamp=0.006, elbow_clamp=0.005,
           forearm_clamp=0.005, wrist_clamp=0.004, hand_clamp=0.004,
           waist_bracket=0.010, head_bracket=0.008)

# 旋转体 / 固定件质量（REQ R-TUR-05 / PLAN §1.3）[L2]
M_ROT_FRAME = 0.600      # 立柱与横梁
M_ROT_EBOX = 0.450       # 电控舱
M_ROT_PLATE = 0.200      # 转台盘
M_ROT_ADAPTERS = 0.130   # 12 件套适配件
M_FIX_BASE = 1.400       # 底盘 + 配重

# ---------------------------------------------------------------- 关节表
# name, axis, limits[deg], vmax[deg/s], servo, friction[N·m]
# friction = 手办关节固有启动力矩(15–45 mN·m, 取 30) + 阻尼套件(0.02–0.08, 取中值)
JOINTS = [
    dict(id=1,  name='J.TORSO.YAW',  axis='z', lim=(-35, 35),  vmax=180, servo='SCS15',   fric=0.100),
    dict(id=2,  name='J.TORSO.PITCH', axis='x', lim=(-15, 15), vmax=180, servo='SCS15',   fric=0.100),
    dict(id=3,  name='J.HEAD.YAW',   axis='z', lim=(-60, 60),  vmax=240, servo='SCS0009', fric=0.060),
    dict(id=4,  name='J.HEAD.PITCH', axis='x', lim=(-20, 30),  vmax=240, servo='SCS0009', fric=0.060),
    dict(id=5,  name='J.SHOULDER.PITCH.L', axis='x', lim=(-20, 150), vmax=180, servo='SCS0009', fric=0.080),
    dict(id=6,  name='J.SHOULDER.ROLL.L',  axis='y', lim=(-45, 45),  vmax=180, servo='SCS0009', fric=0.080),
    dict(id=7,  name='J.ELBOW.L',    axis='x', lim=(0, 135),   vmax=240, servo='SCS0009', fric=0.080),
    dict(id=8,  name='J.WRIST.L',    axis='x', lim=(-45, 45),  vmax=240, servo='SCS0009', fric=0.040),
    dict(id=9,  name='J.SHOULDER.PITCH.R', axis='x', lim=(-20, 150), vmax=180, servo='SCS0009', fric=0.080),
    dict(id=10, name='J.SHOULDER.ROLL.R',  axis='y', lim=(-45, 45),  vmax=180, servo='SCS0009', fric=0.080),
    dict(id=11, name='J.ELBOW.R',    axis='x', lim=(0, 135),   vmax=240, servo='SCS0009', fric=0.080),
    dict(id=12, name='J.WRIST.R',    axis='x', lim=(-45, 45),  vmax=240, servo='SCS0009', fric=0.040),
    dict(id=13, name='J.BASE.YAW',   axis='z', lim=(-150, 150), vmax=180, servo='STS3215', fric=0.100),
]
NJ = 13
JOINT_NAMES = [j['name'] for j in JOINTS]
LIMIT_LO = np.array([j['lim'][0] for j in JOINTS], float)
LIMIT_HI = np.array([j['lim'][1] for j in JOINTS], float)
VMAX = np.array([j['vmax'] for j in JOINTS], float)


def link_geometry(H=H_NOM):
    """由身高 H 推出手办各段长度（m）。"""
    d = DEMPSTER
    return dict(
        H=H,
        z_waist=d['waist'] * H,
        z_shoulder=d['shoulder'] * H,
        z_neck=d['neck'] * H,
        z_head=d['head_c'] * H,
        l_torso=d['shoulder'] * H - d['waist'] * H,
        l_upper=d['upper_arm'] * H,
        l_fore=d['forearm'] * H,
        l_hand=d['hand'] * H,
        w_shoulder=SHOULDER_HALF_W * H + REV['shoulder_extra'],
        r_torso=TORSO_R * H,
        r_head=HEAD_R * H,
        r_arm=ARM_R * H,
        r_fore=FORE_R * H,
    )


def mass_of(H, m_fig):
    """手办各段质量（kg），Dempster 质量比例。"""
    d = DEMPSTER
    return dict(
        head=d['m_head'] * m_fig,
        torso_up=d['m_torso_up'] * m_fig,
        lower=m_fig - d['m_head'] * m_fig - d['m_torso_up'] * m_fig
              - 2 * (d['m_upper_arm'] + d['m_forearm'] + d['m_hand']) * m_fig,
        upper_arm=d['m_upper_arm'] * m_fig,
        forearm=d['m_forearm'] * m_fig,
        hand=d['m_hand'] * m_fig,
    )


# ---------------------------------------------------------------- 支撑与包络
SUPPORT_HALF = BASE_W / 2.0                  # 支撑多边形半宽 140 mm
ENVELOPE_MAX = 0.400                          # 包络 ≤400x400，REQ R-PERF-02
HEIGHT_MAX = 0.450                            # 整机高 ≤450，REQ R-PERF-03
SWEEP_R_MAX = 0.190                           # 旋转体最大半径 ≤190，PLAN §2.3
MIN_GAP = 0.006                               # 任意两部件最小距离 ≥6 mm，PLAN §2.3
TIP_ANGLE_MIN = 20.0                          # 倾覆角 ≥20°，PLAN §2
UNBALANCE_MAX = 0.25                          # 转台静不平衡 ≤0.25 N·m，REQ R-TUR-06
SAFE_TORQUE_ABS = 0.15                        # 关节绝对输出上限，REQ Δ-12

G = 9.80665

# ---------------------------------------------------------------- 第 2 轮修形开关
# 第 1 轮（v1）全 0 = 文件原始设计；第 2 轮（v2）按自评结论改型后重算
REV = dict(
    shoulder_extra=0.0,   # 肩关节外移量（补偿"臂-躯干"基线间隙）
    waist_br_dz=0.0,      # 腰托下移量
    waist_br_reach=0.0,   # 腰托前伸长缩短量
    stack_len=SHOULDER_STACK,  # 肩舵机沿轴堆叠长度
    roll_min=-45.0,       # 编排允许的肩 roll 下限（软限位）
)
