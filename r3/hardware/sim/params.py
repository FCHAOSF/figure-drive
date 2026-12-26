"""
FigureDrive R3 · 25 轴硬件扩容 —— 集中参数表（唯一参数源）

口径：
  · 24 个手办关节 + 1 个底座自转 = 25 轴；第 26 轴 BASE.ORBIT（公转转台）只留接口，首版不装。
  · 运动环 100 Hz；姿势指令 ≤50 ms（局域网）/ 舞蹈 ≤100 ms —— 沿用 REQ-v2.0 R-PERF-14/15。
  · 证据等级：L3 = 规格书；L2 = 由规格书推导；L4 = 工程估算。

与 r2（13 轴）的差异全部集中在三处：关节数（24+1）、总线分区（不再是一条菊花链）、
以及"底座舵机在定子侧"这一机械事实带来的跨转台过线问题。
"""

# ---------------------------------------------------------------- 舵机（沿用 r2 规格书数据）
# tau_s 堵转扭矩 N·m / w_nl 空载转速 deg/s / i_stall 堵转电流 A / i_nl 空载电流 A
SERVOS = {
    # i_q = 卸力（扭矩关但电子仍供电）的静态电流，用于"待机发热"这一项
    "SCS0009": dict(tau_s=0.15, w_nl=600.0, i_stall=0.90, i_nl=0.09, i_q=0.030,
                    mass_g=20.0, cap_uf=400.0, r_esr=0.30),
    "SCS15":   dict(tau_s=1.50, w_nl=375.0, i_stall=2.20, i_nl=0.14, i_q=0.040,
                    mass_g=60.0, cap_uf=680.0, r_esr=0.22),
    "STS3215": dict(tau_s=3.00, w_nl=417.0, i_stall=3.00, i_nl=0.15, i_q=0.045,
                    mass_g=65.0, cap_uf=1000.0, r_esr=0.18),
}
for _k, _v in SERVOS.items():
    _v["kt_eff"] = _v["tau_s"] / (_v["i_stall"] - _v["i_nl"])   # N·m/A（输出轴等效）
    _v["unit_price"] = {"SCS0009": 58.0, "SCS15": 78.0, "STS3215": 95.0}[_k]

# ---------------------------------------------------------------- 25 轴关节表
# hold  = 关节静力矩需求 N·m。口径见 report §1.2：外骨骼自承重，
#         故力矩由「外骨骼连杆自重 + 手办关节阻尼」决定，不由手办体重决定。
#         腿段例外：站立时髋/膝要通过外骨骼把手办上半身重量传到脚底。
# limb  = 物理分区（也决定总线分区、供电支路、线束段）
# bus/id= 分区总线名与该分区内的节点 ID
JOINTS = [
    dict(idx=1,  name="J.TORSO.YAW",           limb="torso", bus="trunk", id=1,
         servo="SCS15",   hold=0.075, vmax=180, stroke=80,  axis="z"),
    dict(idx=2,  name="J.TORSO.PITCH",         limb="torso", bus="trunk", id=2,
         servo="SCS15",   hold=0.170, vmax=180, stroke=30,  axis="x"),
    dict(idx=3,  name="J.TORSO.ROLL",          limb="torso", bus="trunk", id=3,
         servo="SCS15",   hold=0.055, vmax=180, stroke=40,  axis="y"),

    dict(idx=4,  name="J.HEAD.YAW",            limb="head",  bus="head",  id=1,
         servo="SCS0009", hold=0.012, vmax=240, stroke=140, axis="z"),
    dict(idx=5,  name="J.HEAD.PITCH",          limb="head",  bus="head",  id=2,
         servo="SCS0009", hold=0.020, vmax=240, stroke=60,  axis="x"),
    dict(idx=6,  name="J.HEAD.ROLL",           limb="head",  bus="head",  id=3,
         servo="SCS0009", hold=0.009, vmax=240, stroke=60,  axis="y"),

    dict(idx=7,  name="J.ARM.SHOULDER.PITCH.L", limb="armL", bus="armL", id=1,
         servo="SCS15",   hold=0.055, vmax=180, stroke=170, axis="x"),
    dict(idx=8,  name="J.ARM.SHOULDER.ROLL.L",  limb="armL", bus="armL", id=2,
         servo="SCS0009", hold=0.035, vmax=180, stroke=90,  axis="y"),
    dict(idx=9,  name="J.ARM.SHOULDER.YAW.L",   limb="armL", bus="armL", id=3,
         servo="SCS0009", hold=0.020, vmax=240, stroke=80,  axis="z"),
    dict(idx=10, name="J.ARM.ELBOW.L",          limb="armL", bus="armL", id=4,
         servo="SCS0009", hold=0.028, vmax=240, stroke=135, axis="x"),
    dict(idx=11, name="J.ARM.WRIST.PITCH.L",    limb="armL", bus="armL", id=5,
         servo="SCS0009", hold=0.013, vmax=240, stroke=90,  axis="x"),
    dict(idx=12, name="J.ARM.WRIST.YAW.L",      limb="armL", bus="armL", id=6,
         servo="SCS0009", hold=0.008, vmax=240, stroke=60,  axis="z"),

    dict(idx=13, name="J.ARM.SHOULDER.PITCH.R", limb="armR", bus="armR", id=1,
         servo="SCS15",   hold=0.055, vmax=180, stroke=170, axis="x"),
    dict(idx=14, name="J.ARM.SHOULDER.ROLL.R",  limb="armR", bus="armR", id=2,
         servo="SCS0009", hold=0.035, vmax=180, stroke=90,  axis="y"),
    dict(idx=15, name="J.ARM.SHOULDER.YAW.R",   limb="armR", bus="armR", id=3,
         servo="SCS0009", hold=0.020, vmax=240, stroke=80,  axis="z"),
    dict(idx=16, name="J.ARM.ELBOW.R",          limb="armR", bus="armR", id=4,
         servo="SCS0009", hold=0.028, vmax=240, stroke=135, axis="x"),
    dict(idx=17, name="J.ARM.WRIST.PITCH.R",    limb="armR", bus="armR", id=5,
         servo="SCS0009", hold=0.013, vmax=240, stroke=90,  axis="x"),
    dict(idx=18, name="J.ARM.WRIST.YAW.R",      limb="armR", bus="armR", id=6,
         servo="SCS0009", hold=0.008, vmax=240, stroke=60,  axis="z"),

    dict(idx=19, name="J.LEG.HIP.PITCH.L",      limb="legL", bus="legL", id=1,
         servo="SCS15",   hold=0.280, vmax=150, stroke=120, axis="x"),
    dict(idx=20, name="J.LEG.KNEE.L",           limb="legL", bus="legL", id=2,
         servo="SCS15",   hold=0.220, vmax=150, stroke=120, axis="x"),
    dict(idx=21, name="J.LEG.ANKLE.PITCH.L",    limb="legL", bus="legL", id=3,
         servo="SCS0009", hold=0.028, vmax=180, stroke=70,  axis="x"),

    dict(idx=22, name="J.LEG.HIP.PITCH.R",      limb="legR", bus="legR", id=1,
         servo="SCS15",   hold=0.280, vmax=150, stroke=120, axis="x"),
    dict(idx=23, name="J.LEG.KNEE.R",           limb="legR", bus="legR", id=2,
         servo="SCS15",   hold=0.220, vmax=150, stroke=120, axis="x"),
    dict(idx=24, name="J.LEG.ANKLE.PITCH.R",    limb="legR", bus="legR", id=3,
         servo="SCS0009", hold=0.028, vmax=180, stroke=70,  axis="x"),

    dict(idx=25, name="J.BASE.YAW",             limb="base", bus="base", id=1,
         servo="STS3215", hold=0.240, vmax=180, stroke=300, axis="z"),
]
RESERVED = dict(idx=26, name="J.BASE.ORBIT", limb="base", bus="base", id=2,
                servo="STS3215", hold=0.300, vmax=120, stroke=360, axis="z",
                note="第二转台（公转）预留：接口定义 + 总线槽位 + 电源支路，首版不装")

# 静摩擦折减：齿轮箱/输出静摩擦承担的比例（L4，区间 0.3–0.6；与 r2 同口径）
FRICTION_CREDIT = 0.50
# 固件力矩上限：堵转的 60%（超出则视为需要换型）
TORQUE_CAP = 0.60
# 安全下限余量判据（REQ 未定，沿用 technical-plan §9.1 的 ≥1.5×）
MARGIN_MIN = 1.5

# ---------------------------------------------------------------- 总线（分区制）
# 25 轴不再是一条菊花链：底座舵机装在定子上，总线必须跨转台；
# 且 25 节点 × 3.2 m 的容性负载把 1 Mbps 的上升时间推到 12.7% 位宽。
# 分区 = 每个物理肢体一条总线（躯干/头/双臂/双腿/底座），由 PIO 多通道主机驱动。
BUS = dict(
    baud=1.0e6, bits_per_byte=10,          # 8N1
    hdr=2, id_b=1, len_b=1, cmd_b=1, addr_b=1, dlen_b=1, chk_b=1,
    payload_per_node=3,                    # ID(1) + 目标位置(2) 的 SYNC_WRITE 载荷
    turnaround_us=15.0,                    # 半双工换向 + 线延迟
    servo_decode_us=300.0,                 # 帧尾校验通过 → 目标位置生效
    servo_loop_us=2000.0,                  # 舵机内部控制环周期（保守）
    ring_hz=100.0,
    start_skew_us=60.0,                    # 7 条分区总线在同一 tick 内的启动偏差上限（L4）
)
# 分区几何：节点数 / 段长 / 节点输入电容
BUS_ZONES = {
    # zone:  (节点数, 段长 m, 说明, 是否跨转台)
    "trunk": (3, 0.45, "控制器 → 躯干三轴（含配电枢纽）", False),
    "head":  (3, 0.40, "躯干枢纽 → 颈 → 头三轴", False),
    "armL":  (6, 0.70, "躯干枢纽 → 左肩 → 肘 → 腕", False),
    "armR":  (6, 0.70, "躯干枢纽 → 右肩 → 肘 → 腕", False),
    "legL":  (3, 0.75, "骨盆枢纽 → 左髋 → 膝 → 踝", False),
    "legR":  (3, 0.75, "骨盆枢纽 → 右髋 → 膝 → 踝", False),
    "base":  (2, 0.85, "定子侧：底座自转 + 公转预留；信号经中空轴回环", True),
}
PHY = dict(pF_per_node=30.0, pF_per_m=50.0, term_ohm=120.0, vel_m_per_s=2.0e8,
           v_drive=3.3)
# 对照：把 25 轴塞进一条菊花链时的几何
SINGLE_CHAIN = dict(nodes=25, length_m=3.20)

# ---------------------------------------------------------------- 供电
V_BUS = 12.0
ADAPTER = dict(v=12.0, i_max=12.5, r_out=0.12, p_max=150.0)   # 12V/12.5A 砖（25 轴必需）
ADAPTER_ALT = dict(v=12.0, i_max=10.0, r_out=0.15, p_max=120.0)
FUSE = dict(i_rated=10.0, r=0.006, i2t=400.0)        # 10 A 慢熔（25 轴），I²t 400 A²s
ESTOP_R = 0.020
PMOS_R = 0.012
BULK_CAP = dict(n=4, uf=2200.0, esr=0.020)
# 星型供电：主干 + 6 条支路（每条支路 1 颗 eFuse，含电流检测）
POWER_TREE = {
    # zone:  (导线 AWG, 长度 m, eFuse 额定 A)
    "trunk": (16, 0.40, 8.0),
    "head":  (22, 0.40, 1.5),
    "armL":  (22, 0.70, 2.5),
    "armR":  (22, 0.70, 2.5),
    "legL":  (20, 0.75, 3.0),
    "legR":  (20, 0.75, 3.0),
    "base":  (20, 0.85, 4.0),
}
AWG_R = {16: 0.0132, 18: 0.02095, 20: 0.0333, 22: 0.0529, 24: 0.0842, 26: 0.1339}
AWG_OD = {16: 2.30, 18: 2.05, 20: 1.80, 22: 1.60, 24: 1.40, 26: 1.20}
CONN_R = 2.0e-3          # 每处接插件接触电阻
# 菊花链对照：25 节点串起来时的单段
CHAIN_SEG = dict(awg=18, r_per_m=AWG_R[18], return_awg=20, seg_len_m=0.128)
STORE_ENERGY_J = 60.0    # 断电受控下降 5 s @ 12 W（25 轴比 13 轴多耗 20%）

# ---------------------------------------------------------------- 热
BOX = dict(w=0.240, h=0.180, d=0.080, wall_mm=2.0, k_wall=0.20,
           h_in_nat=4.0, h_in_fan=22.0, h_ext=9.0, t_amb=25.0, c_th=620.0)
HEAT = {                  # 控制盒内热源 (W)，舵机不计入
    "ESP32-S3 + RP2040": 0.55,
    "12→5V DC-DC（逻辑域 3 A）": 0.45,
    "5→3.3V 损耗": 0.12,
    "7 路 eFuse 导通损耗": 0.22,      # 7×14 mΩ×(均方根电流)²
    "配电铜排/端子的 I²R": 0.28,
    "超级电容均压 + 漏电": 0.07,
    "状态灯/杂项": 0.10,
}
FAN_W = 0.55
T_LIMIT_BOX_AIR = 45.0
T_FAN_ON, T_FAN_OFF = 40.0, 35.0

# 手办/外骨骼包络的热（本节是 25 轴新增的判据，r2 只算盒内）
FIG = dict(
    t_amb=25.0,
    # 包络表面：躯干圆柱 + 头 + 4 肢 + 骨盆，按 220 mm 手办 + 外骨骼连杆估算
    area_m2=0.118,
    h_nat=8.5,            # 自然对流 + 辐射 综合换热系数 W/m²K（L4）
    h_air_moving=11.0,    # 有轻微气流/转台转动
    h_forced=18.0,        # 底座向上吹的轴流风扇（穿过转台中空区）
    area_boned_m2=0.160,  # 骨架兼散热器（铝型材）后的等效面积
    load_frac=0.30,       # 舞蹈时"移动关节"的平均负载率（相对力矩上限；灵敏度 0.2–0.5）
    r_case_scs0009=22.0,  # 单只 SCS0009 壳到环境热阻 K/W（20 g，裸装）
    r_case_scs15=13.0,    # 60 g 铝壳
    r_case_bonded=10.0,   # 壳与铝骨架导热粘接后的等效热阻
    t_case_limit=55.0,    # R-PERF-20 关节壳 ≤55 °C
    t_contact_limit=45.0, # 硅胶接触面 ≤45 °C（S5 增塑剂迁移）
)

# ---------------------------------------------------------------- 转台中空轴回环
# 25 轴后跨转台的线从 5 根变 8 根：主馈 2 + 底座总线 3（12V/GND/SIG）+ 公转预留 3
SHAFT = dict(bore_mm=8.0, od_mm=12.0, height_mm=38.0)
HARNESS = dict(
    wires=[("12V+ 主馈", 18, 2.05), ("12V- 主馈", 18, 2.05),
           ("BASE V+", 22, 1.60), ("BASE GND", 22, 1.60), ("BASE SIG", 26, 1.20),
           ("ORBIT V+", 22, 1.60), ("ORBIT GND", 22, 1.60), ("ORBIT SIG", 26, 1.20)],
    wires_r2=[("12V+", 18, 2.05), ("GND", 18, 2.05),
              ("SRV V+", 22, 1.60), ("SRV GND", 22, 1.60), ("SRV SIG", 26, 1.20)],
    loop_len_mm=73.0,        # 轴高 38 的 75% + 底座腔 45
    angle_deg=150.0,
    cycles_target=1.0e5,
)
FATIGUE = dict(gamma_ref_pvc=0.020, gamma_ref_silicone=0.040,
               n_ref=1.0e6, exponent=2.5)

# ---------------------------------------------------------------- 成本（量产 BOM，人民币）
COST_13 = dict(   # 来源：requirements-v2.md §8.1
    actuator=736.0, turntable=195.0, mcu_comm=123.0, power=219.0,
    sense=40.0, mech=250.0, storage=25.0, total=1588.0)

# 25 轴 BOM（单价，L4 估算；与 r2 BOM 同口径，量产、不含打印折旧与工时）
BOM_25 = [
    ("执行器", "SCS0009 ×15", 15, 58.0, "头3 + 肩roll/yaw4 + 肘2 + 腕4 + 踝2"),
    ("执行器", "SCS15 ×9", 9, 78.0, "躯干3 + 肩pitch2 + 髋2 + 膝2"),
    ("转台", "STS3215 ×1（底座自转）", 1, 95.0, "公转预留同型"),
    ("转台", "轴承/齿圈/转台盘", 1, 80.0, "Ø200 盘 + 交叉滚子"),
    ("转台", "中空轴回环线束（8 线硅胶）", 1, 28.0, "25 轴后由 5 线扩到 8 线"),
    ("转台", "第二转台机械接口预留", 1, 28.0, "止口 + 连接器 + 结构预留（首版不装）"),
    ("主控与通信", "ESP32-S3 N16R8", 1, 55.0, "应用/网络域"),
    ("主控与通信", "RP2040 总线协处理器", 1, 12.0, "7 路 PIO 半双工 UART + 100 Hz 时基"),
    ("主控与通信", "7 路总线收发与保护", 7, 5.4, "74LVC1T45 + TVS + 终端"),
    ("主控与通信", "接插件（28 组）", 28, 2.1, "每节点 1 组 + 支路"),
    ("主控与通信", "杂项/PCB", 1, 22.0, "—"),
    ("电源与保护", "12 V/12.5 A 适配器", 1, 120.0, "额定 150 W"),
    ("电源与保护", "入口保护（保险+PMOS+TVS）", 1, 18.0, "10 A 慢熔"),
    ("电源与保护", "12→5 V DC-DC 3 A", 1, 16.0, "逻辑域"),
    ("电源与保护", "配电板（7 路 eFuse+电流检测）", 1, 78.0, "分组使能与逐支路限流"),
    ("电源与保护", "母线电容组", 1, 22.0, "4×2200 µF"),
    ("电源与保护", "储能缓冲（60 J）", 1, 38.0, "5S×6.5 F"),
    ("电源与保护", "线材（星型+分区）", 1, 48.0, "16/20/22 AWG 混装"),
    ("电源与保护", "控制盒（240×180×80）", 1, 42.0, "含风扇位"),
    ("电源与保护", "40 mm 风扇", 1, 15.0, "仅 DANCE 允许启动"),
    ("传感与安全", "IMU QMI8658", 1, 15.0, "旋转体倾角/急停保护"),
    ("传感与安全", "INA226 ×2", 2, 13.0, "主干 + 底座支路"),
    ("传感与安全", "急停按钮", 1, 12.0, "切电机域"),
    ("传感与安全", "NTC ×6", 6, 2.0, "盒内 + 2 舵机 + 3 支路"),
    ("机械", "24 件套适配件（打印）", 1, 190.0, "12 件套的 2 倍量"),
    ("机械", "立柱/骨盆架/腿托", 1, 130.0, "承重与站立"),
    ("机械", "底座 280×280 + 配重", 1, 95.0, "旋转体质心上移"),
    ("机械", "阻尼套件（24 关节）", 1, 30.0, "O 圈 + 弹力带"),
]
# 可降本项（累计）
COST_DOWN = [
    ("腿部 6 轴 → 被动腿托 + 髋 2 轴", -231.0, "少 2×SCS15 + 2×SCS0009 + 2 踝适配件"),
    ("肩 pitch 回 SCS0009（余量降到 1.0×）", -40.0, "仅在 ≤250 g 手办成立"),
    ("执行器批量价（-22% / -20%）", -339.0, "10k 量级议价"),
    ("适配件注塑化", -110.0, "24 件套 190→80"),
    ("配电板与主板合并", -50.0, "省 1 板 + 连接器"),
    ("12V/10A + 动态限流", -25.0, "靠运动预算兜底"),
]
