"""
FigureDrive SIM-M r3 · 全身外骨骼（24 关节 + 自转 = 25 执行器）参数与假设集中表

单位：内部一律 m / rad；对外 deg / mm / N·m。
证据等级：L1 实测 / L2 计算 / L3 规格书 / L4 估算
来源代号：REQ=r2 requirements-v2 / PLAN=r2 technical-plan / C04=candidates/04 / R2M=r2 sim/mech
"""
import numpy as np

# ============================================================ 整机骨架
Z_TABLE = 0.180          # 台面（转台盘上表面）高，REQ §6.1 [L2]
BASE_W = 0.280           # 固定底盘 280×280，REQ R-PERF-01 [L2]
BASE_H = 0.045
TT_D = 0.200             # 转台盘 Ø200
TT_T = 0.038
COLUMN_Y = -0.085        # 立柱中心 y
COLUMN_W = 0.026
COLUMN_TOP = 0.200       # 立柱顶（相对台面）
EB_Y0, EB_Y1 = -0.098, -0.148   # 电控舱 y 范围
EB_Z0, EB_Z1 = 0.080, 0.185
EB_X = 0.045

# ============================================================ 手办（1/10）
H_MIN, H_MAX = 0.190, 0.235
M_MIN, M_MAX = 0.180, 0.320
H_NOM, M_NOM = 0.200, 0.260

# Dempster 高度比例 [L2]
DEMP = dict(
    z_ankle=0.039, z_knee=0.285, z_hip=0.530, z_waist=0.600,
    z_shoulder=0.818, z_neck=0.840, z_head=0.925,
    l_upper=0.186, l_fore=0.146, l_hand=0.070,
)
# Dempster 质量比例 [L2]
MASSR = dict(head=0.081, trunk=0.497, uarm=0.028, farm=0.016, hand=0.006,
             thigh=0.100, shank=0.0465, foot=0.0145)
TRUNK_SPLIT = (0.60, 0.40)   # 躯干(腰以上) / 骨盆 [L4]

HIP_HALF = 0.090             # 髋关节半宽/H [L4]（200 mm → ±18 mm）
SH_HALF = 0.118              # 肩关节半宽/H [L4]（±23.6 mm）
R_TORSO = 0.075              # 躯干等效半径/H
R_HEAD = 0.072
R_UARM = 0.026
R_FARM = 0.022
R_THIGH = 0.030
R_SHANK = 0.024
FOOT_HEEL = 0.040            # 踝轴到脚跟/H
FOOT_TOE = 0.112             # 踝轴到脚尖/H
FOOT_W = 0.019               # 脚半宽/H


def link_geometry(H=H_NOM):
    d = DEMP
    g = dict(
        H=H,
        z_ankle=d['z_ankle'] * H, z_knee=d['z_knee'] * H, z_hip=d['z_hip'] * H,
        z_waist=d['z_waist'] * H, z_shoulder=d['z_shoulder'] * H,
        z_neck=d['z_neck'] * H, z_head=d['z_head'] * H,
        l_thigh=d['z_hip'] * H - d['z_knee'] * H,
        l_shank=d['z_knee'] * H - d['z_ankle'] * H,
        l_upper=d['l_upper'] * H, l_fore=d['l_fore'] * H, l_hand=d['l_hand'] * H,
        l_torso=d['z_shoulder'] * H - d['z_waist'] * H,
        l_pelvis=d['z_waist'] * H - d['z_hip'] * H,
        hip_half=HIP_HALF * H, sh_half=SH_HALF * H,
        r_torso=R_TORSO * H, r_head=R_HEAD * H, r_uarm=R_UARM * H, r_farm=R_FARM * H,
        r_thigh=R_THIGH * H, r_shank=R_SHANK * H,
        foot_heel=FOOT_HEEL * H, foot_toe=FOOT_TOE * H, foot_w=FOOT_W * H,
    )
    return g


def mass_of(H=H_NOM, m=M_NOM):
    r = MASSR
    return dict(
        head=r['head'] * m, torso=r['trunk'] * m * TRUNK_SPLIT[0],
        pelvis=r['trunk'] * m * TRUNK_SPLIT[1],
        uarm=r['uarm'] * m, farm=r['farm'] * m, hand=r['hand'] * m,
        thigh=r['thigh'] * m, shank=r['shank'] * m, foot=r['foot'] * m,
    )


# ============================================================ 执行器
SERVO = {
    'SCS0009': dict(w=0.020, d=0.020, h=0.030, mass=0.020, stall=0.15,
                    vmax=360.0, price=58, src='C04 [L3]'),
    'SCS15':   dict(w=0.040, d=0.020, h=0.0405, mass=0.060, stall=1.50,
                    vmax=300.0, price=78, src='C04 [L3]'),
    'STS3215': dict(w=0.045, d=0.024, h=0.048, mass=0.060, stall=3.00,
                    vmax=270.0, price=95, src='PLAN §3 H5 [L3]'),
}

# ============================================================ 25 关节表
# name, axis, limits, vmax, servo, fric(手办关节摩擦+阻尼套件), 链
J = [
    dict(i=0,  name='J.BASE.YAW',        ax='z', lim=(-150, 150), vmax=180, servo='STS3215', fric=0.100, chain='base'),
    dict(i=1,  name='J.TORSO.YAW',       ax='z', lim=(-35, 35),   vmax=180, servo='SCS15',   fric=0.100, chain='torso'),
    dict(i=2,  name='J.TORSO.PITCH',     ax='x', lim=(-18, 18),   vmax=180, servo='SCS15',   fric=0.100, chain='torso'),
    dict(i=3,  name='J.HEAD.YAW',        ax='z', lim=(-60, 60),   vmax=240, servo='SCS0009', fric=0.060, chain='head'),
    dict(i=4,  name='J.HEAD.PITCH',      ax='x', lim=(-22, 32),   vmax=240, servo='SCS0009', fric=0.060, chain='head'),
    # 左臂
    dict(i=5,  name='J.SH.YAW.L',        ax='z', lim=(-35, 35),   vmax=180, servo='SCS0009', fric=0.080, chain='armL'),
    dict(i=6,  name='J.SH.PITCH.L',      ax='x', lim=(-20, 150),  vmax=180, servo='SCS0009', fric=0.080, chain='armL'),
    dict(i=7,  name='J.SH.ROLL.L',       ax='y', lim=(-45, 45),   vmax=180, servo='SCS0009', fric=0.080, chain='armL'),
    dict(i=8,  name='J.ELBOW.L',         ax='x', lim=(0, 135),    vmax=240, servo='SCS0009', fric=0.080, chain='armL'),
    dict(i=9,  name='J.WRIST.L',         ax='x', lim=(-45, 45),   vmax=240, servo='SCS0009', fric=0.040, chain='armL'),
    # 右臂
    dict(i=10, name='J.SH.YAW.R',        ax='z', lim=(-35, 35),   vmax=180, servo='SCS0009', fric=0.080, chain='armR'),
    dict(i=11, name='J.SH.PITCH.R',      ax='x', lim=(-20, 150),  vmax=180, servo='SCS0009', fric=0.080, chain='armR'),
    dict(i=12, name='J.SH.ROLL.R',       ax='y', lim=(-45, 45),   vmax=180, servo='SCS0009', fric=0.080, chain='armR'),
    dict(i=13, name='J.ELBOW.R',         ax='x', lim=(0, 135),    vmax=240, servo='SCS0009', fric=0.080, chain='armR'),
    dict(i=14, name='J.WRIST.R',         ax='x', lim=(-45, 45),   vmax=240, servo='SCS0009', fric=0.040, chain='armR'),
    # 左腿
    dict(i=15, name='J.HIP.YAW.L',       ax='z', lim=(-25, 25),   vmax=180, servo='SCS0009', fric=0.090, chain='legL'),
    dict(i=16, name='J.HIP.PITCH.L',     ax='x', lim=(-30, 90),   vmax=180, servo='SCS0009', fric=0.090, chain='legL'),
    dict(i=17, name='J.HIP.ROLL.L',      ax='y', lim=(-22, 22),   vmax=180, servo='SCS0009', fric=0.090, chain='legL'),
    dict(i=18, name='J.KNEE.L',          ax='x', lim=(0, 115),    vmax=240, servo='SCS0009', fric=0.080, chain='legL'),
    dict(i=19, name='J.ANKLE.L',         ax='x', lim=(-25, 30),   vmax=240, servo='SCS0009', fric=0.050, chain='legL'),
    # 右腿
    dict(i=20, name='J.HIP.YAW.R',       ax='z', lim=(-25, 25),   vmax=180, servo='SCS0009', fric=0.090, chain='legR'),
    dict(i=21, name='J.HIP.PITCH.R',     ax='x', lim=(-30, 90),   vmax=180, servo='SCS0009', fric=0.090, chain='legR'),
    dict(i=22, name='J.HIP.ROLL.R',      ax='y', lim=(-22, 22),   vmax=180, servo='SCS0009', fric=0.090, chain='legR'),
    dict(i=23, name='J.KNEE.R',          ax='x', lim=(0, 115),    vmax=240, servo='SCS0009', fric=0.080, chain='legR'),
    dict(i=24, name='J.ANKLE.R',         ax='x', lim=(-25, 30),   vmax=240, servo='SCS0009', fric=0.050, chain='legR'),
]
NJ = len(J)
JNAMES = [j['name'] for j in J]
LIM_LO = np.array([j['lim'][0] for j in J], float)
LIM_HI = np.array([j['lim'][1] for j in J], float)
VMAX = np.array([j['vmax'] for j in J], float)
FRIC = np.array([j['fric'] for j in J], float)

# 关节索引别名（代码可读性）
IDX = {k: i for i, k in enumerate(
    ['base', 'tyaw', 'tpitch', 'hyaw', 'hpitch',
     'shyL', 'shpL', 'shrL', 'elL', 'wrL',
     'shyR', 'shpR', 'shrR', 'elR', 'wrR',
     'hipyL', 'hippL', 'hiprL', 'knL', 'anL',
     'hipyR', 'hippR', 'hiprR', 'knR', 'anR'])}

# ============================================================ 卸载与闭链
UNLOAD_NOM = 0.60         # 腰托承担的手办自重比例（v2 推荐）[L2]
UNLOAD_V1 = 0.00          # v1：刚性腰托，腿部纯粹"空摆"
FLOAT_Z = 0.045           # 腰托 z 浮动行程 ±45 mm（决定可用蹲深）
FLOAT_XY = 0.030
FLOAT_PITCH = 12.0
FOOT_PAD_XY = 0.004       # 脚垫水平弹性 ±4 mm
FOOT_PAD_Z = 0.002
FOOT_PAD_TILT = 8.0       # 脚垫倾角弹性 ±8°
FOOT_PAD_YAW = 6.0
PAD_OFF = 0.008          # 脚垫相对踝轴的内收量（腿链外置后的回接臂长）

# 桌面（转台盘）半径：脚必须落在盘上
TABLE_R = TT_D / 2

# ============================================================ 判据
ENVELOPE_MAX = 0.400
HEIGHT_MAX = 0.450
SWEEP_R_MAX = 0.190
MIN_GAP = 0.006
TIP_MIN = 20.0
UNBAL_MAX = 0.25
SAFE_ABS = 0.15
G = 9.80665

# ============================================================ 第 1/2 轮改型开关
# v1 = 直接把 r2 上肢方案的刚性腰托 + 同轴串联舵机外推到全身（基线）
# v2 = 按 §7 自评结论改型：L 形髋三轴簇 / 叉形肩三轴簇 / 浮动腰托 / 弹性脚垫 / 非对称软限位 / 服务环
REV = dict(
    ver='v1',
    hip_cluster='inline',      # 'inline' 三轴同轴串联 75 mm | 'L' L 形三轴簇 34 mm
    sh_cluster='inline',       # 'inline' 串联 75 mm | 'fork' 叉形 32 mm
    hip_out=0.075,             # 髋关节相对解剖髋点的外移量（v1 三舵机同轴串联，轴在最外端）
    sh_out=0.075,              # 肩关节外移量（同上）
    bracket='rigid',           # 'rigid' 刚性腰托 | 'float' 浮动腰托
    foot_pad='rigid',          # 'rigid' 卡死 | 'compliant'
    soft=True,                 # 是否启用非对称软限位
)


def set_version(v):
    """切换 v1 / v2 改型参数。"""
    if v == 'v1':
        REV.update(ver='v1', hip_cluster='inline', sh_cluster='inline',
                   hip_out=0.075, sh_out=0.075,
                   bracket='rigid', foot_pad='rigid', soft=False)
    else:
        REV.update(ver='v2', hip_cluster='L', sh_cluster='fork',
                   hip_out=0.008, sh_out=0.012,
                   bracket='float', foot_pad='compliant', soft=True)
    return REV


def limits():
    """返回实际下发的上下限（v2 打开非对称软限位）。"""
    lo, hi = LIM_LO.copy(), LIM_HI.copy()
    if REV['soft']:
        hi[IDX['shrL']] = 45.0
        lo[IDX['shrL']] = -6.0     # 肩内收软限位（r2 M4 结论）
        hi[IDX['shrR']] = 45.0
        lo[IDX['shrR']] = -6.0
        lo[IDX['hiprL']] = -14.0   # 髋内收软限位（腿撞腿）
        hi[IDX['hiprL']] = 14.0
        lo[IDX['hiprR']] = -14.0
        hi[IDX['hiprR']] = 14.0
    return lo, hi


# ============================================================ 模块清单（交付物 1）
# id, 名称, 数量, 覆盖关节, 包络 mm, 质量 g, 工艺, 打印 h, 成本 ¥, 接口, 快换方式
MODULES = [
    ('M0', '固定底座', 1, '—', '280×280×45', 820, 'petg/配重', 11.0, 95,
     'FD-M3（上）/ FD-M8（第二转台预留）', '固定件，不拆'),
    ('M1', '转台模块', 1, 'J0 自转', 'Ø200×38', 260, '铝盘+STS3215', 2.0, 195,
     'FD-M3 / FD-M1', '4×M4 旋钮，30 s'),
    ('M2', '立柱与龙门', 1, '—', '26×26×200', 180, 'petg+玻纤杆', 5.5, 38,
     'FD-M1 / FD-M7', '2×M4，45 s'),
    ('M3', '浮动腰托', 1, '被动 5 DOF', '90×70×40', 95, 'petg+压簧+阻尼脂', 4.0, 55,
     'FD-M2 / FD-M4', '燕尾导轨 + 蝶形螺钉'),
    ('M4', '骨盆环', 1, '—', '86×54×22', 48, 'petg+硅胶内衬', 2.5, 26,
     'FD-M5 ×2', '扣合，随适配件族'),
    ('M5', '腿链子装配 L/R', 2, '髋3+膝1+踝1', '58×42×196', 145, 'petg+舵机×5', 9.5, 214,
     'FD-M5 / FD-M6', '燕尾导轨 + 单螺钉，8 s/条'),
    ('M6', '躯干背包架', 1, '—', '104×30×96', 120, 'petg+3点绑带', 5.0, 42,
     'FD-M7 / FD-M4 ×6', '3 点绑带，20 s'),
    ('M7', '肩三轴簇 L/R', 2, '肩 yaw/pitch/roll', '52×40×46', 74, 'petg+舵机×3', 4.5, 174,
     'FD-M4', '2×M2 + 定位销，12 s'),
    ('M8', '臂链（肘+腕）L/R', 2, '肘1+腕1', '40×34×78', 56, 'petg+舵机×2', 3.5, 116,
     'FD-M4', '2×M2 + 定位销，10 s'),
    ('M9', '头模块', 1, '头 yaw/pitch', '44×40×34', 42, 'petg+舵机×2', 2.0, 116,
     'FD-M4', '磁吸 + 定位销，6 s'),
    ('M10', '弹性脚垫 L/R', 2, '被动 6 DOF 微动', '56×34×12', 22, 'tpu+硅胶', 2.0, 18,
     'FD-M6', '卡扣，5 s'),
    ('M11', '线缆系统', 1, '服务环 ×9', 'Ø1.5 双绞', 55, '硅胶线+编织套', 1.0, 48,
     'FD-E1（2 支线）', '随模块，插拔式'),
    ('M12', '适配件内衬族', 24, '全部夹口', '按族', 130, '硅胶 Shore A35', 0.0, 130,
     'FD-M4 夹口', '随族更换，3 min'),
]

# ============================================================ 接口定义（FD-M）
IFACES = [
    ('FD-M1', '主机法兰', '转台盘 → 立柱', 'Ø80 止口 + 4×M3 + Ø12 过线', '±0.2 mm', '1.2'),
    ('FD-M2', '腰托接口', '立柱 → 浮动腰托', '燕尾 20 mm + 2×M3 + Ø6 走线', '±0.5 mm', '1.2'),
    ('FD-M3', '转台接口', '底座 → 转台', 'Ø160 止口 + 6×M3 环 + Ø12 中空轴', '±0.1 mm', '1.1'),
    ('FD-M4', '关节模块接口', '任意舵机模块 ↔ 相邻连杆', 'Ø10 止口 + 3×M2 + 2×Ø2 销 + 2 触点', '±0.15 mm', '2.0'),
    ('FD-M5', '腿链快换接口', '骨盆环 → 腿链', '燕尾 26 mm + M3 蝶形 + 8 pin 排针', '±0.15 mm', '1.0'),
    ('FD-M6', '脚垫接口', '踝模块 → 脚垫', 'Ø8 止口 + 2×M2 + 硅胶垫', '±0.3 mm', '1.0'),
    ('FD-M7', '躯干背包接口', '躯干 → 背包架', '3 点绑带 + 2 定位销 + 前胸压板', '±1.0 mm', '1.0'),
    ('FD-M8', '第二转台预留', '底座 → 公转层', 'Ø160 止口 + 6×M3 + Ø14 走线 + 4 加强筋位', '±0.2 mm', '0.1（预留）'),
    ('FD-E1', '关节总线', '主控 → 25 节点', '2 支线：A 躯干/臂 15 节点，B 双腿 10 节点', '—', '2.0'),
]

# ============================================================ BOM（量产，¥，不含打印折旧与工时）
BOM = [
    ('执行器', 'SCS0009 ×22（腕/头/肩/髋/膝/踝）', 1276),
    ('执行器', 'SCS15 ×2（腰 yaw/pitch）', 156),
    ('执行器', 'STS3215 ×1（自转）', 95),
    ('主控与通信', 'ESP32-S3 + 2×UART 缓冲 + 接插件 + 杂项（25 节点，双支线）', 163),
    ('电源与保护', '12 V/10 A + 保护 + DC-DC + 配电 PCB + 电容组 + 线材 + 控制盒 + 风扇', 244),
    ('传感与安全', 'IMU + INA226 ×2 + 急停 + 脚垫接触开关 ×2', 62),
    ('转台模块', '舵机 + 中空轴/轴承 + 盘与齿圈 + 回环线束', 195),
    ('机械-上肢', '肩三轴簇 ×2 + 臂链 ×2 + 头模块 + 背包架 + 适配件 14 件', 396),
    ('机械-下肢', '腿链 ×2（含髋三轴簇）+ 骨盆环 + 脚垫 ×2 + 适配件 10 件', 468),
    ('机械-机架', '立柱龙门 + 浮动腰托 + 底座与配重 + 阻尼套件', 268),
    ('储能缓冲', '超级电容 + 升降压（断电受控下降）', 25),
]

BOM_UPPER = [
    ('执行器', 'SCS0009 ×10 + SCS15 ×2', 736),
    ('转台模块', 'STS3215 + 中空轴 + 盘 + 回环', 195),
    ('主控与通信', 'ESP32-S3 + 缓冲 + 接插件 + 杂项', 123),
    ('电源与保护', '12 V/8 A + 保护 + 配电 + 盒', 219),
    ('传感与安全', 'IMU + INA226 + 急停', 40),
    ('机械', '12 件套适配件 + 立柱框架 + 底座配重 + 阻尼', 250),
    ('储能缓冲', '超级电容', 25),
]

# 质量预算（kg）[L2/L4]
MASS = dict(
    base=0.820,        # 底座 + 配重
    plate=0.200,       # 转台盘
    frame=0.180,       # 立柱与龙门
    ebox=0.450,        # 电控舱（主控/电源/总线）
    m3_bracket=0.095,  # 浮动腰托
    m4_pelvis=0.048,   # 骨盆环
    m6_thorax=0.120,   # 躯干背包架
    m10_pad=0.022,     # 单只脚垫
    cable=0.055,       # 线缆
    adapter_total=0.130,   # 24 件适配件（打印+硅胶）
)

# 工时（h）
LABOR = dict(
    print_parts=48.5,        # 全部打印件
    assemble_mech=9.5,       # 机械装配
    wire=4.0,                # 走线与服务环
    test=3.0,
)
