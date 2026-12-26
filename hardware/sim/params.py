"""
FigureDrive SIM-H 集中参数表（全部硬件相关量只在此处定义，业务代码不写死数值）

证据等级：
  L3 = 厂商规格书/器件手册；L2 = 由规格书参数推导；L4 = 工程估算（本表已标注）
凡与 r2 文档口径不同的项，在 NOTE 字段写明差异原因。
"""

# ---------------------------------------------------------------- 舵机
# tau_s  堵转扭矩 (N·m, 12V)          —— L3，与 requirements §4.1 一致
# w_nl   空载转速 (deg/s, 12V)        —— L3
# i_stall堵转电流 (A, 12V)            —— L3；与 r1 hardware §4.3「12 关节同时堵转 ~14 A」自洽
# i_nl   空载电流 (A)                 —— L3
# 派生：kt_eff = tau_s / (i_stall - i_nl)  输出轴每安培扭矩 (N·m/A)
SERVOS = {
    "SCS0009": dict(qty=10, tau_s=0.15, w_nl=600.0, i_stall=0.90, i_nl=0.09,
                    mass_g=20.0, cap_uf=470.0, r_esr=0.30),
    "SCS15":   dict(qty=2,  tau_s=1.50, w_nl=375.0, i_stall=2.20, i_nl=0.14,
                    mass_g=60.0, cap_uf=680.0, r_esr=0.22),
    "STS3215": dict(qty=1,  tau_s=3.00, w_nl=417.0, i_stall=3.00, i_nl=0.15,
                    mass_g=65.0, cap_uf=1000.0, r_esr=0.18),
}
for k, v in SERVOS.items():
    v["kt_eff"] = v["tau_s"] / (v["i_stall"] - v["i_nl"])   # N·m/A
    v["r_wind"] = 12.0 / (v["i_stall"] - v["i_nl"])         # Ω，等效绕组+驱动内阻

# ---------------------------------------------------------------- 13 关节
# hold_tau: 静力矩需求 (N·m)。取 r1 hardware §2.4 的「实测量」而非「需标称」：
#           需标称 = 实测 × SF(2) × 堵转降额(2)，故 0.13 N·m 需标称 → 0.0325 N·m 静力矩。
# NOTE: 文档 §3.2 的保持电流 0.30 A/13 台 = 23 mA/台，隐含 τ≈0；本仿真按物理口径重算。
JOINTS = [
    # (id, name, servo, hold_tau, vmax_deg_s, stroke_deg, group)
    (1,  "J.TORSO.YAW",          "SCS15",   0.080, 180, 70,   "torso"),
    (2,  "J.TORSO.PITCH",        "SCS15",   0.170, 180, 30,   "torso"),
    (3,  "J.HEAD.YAW",           "SCS0009", 0.012, 240, 120,  "head"),
    (4,  "J.HEAD.PITCH",         "SCS0009", 0.018, 240, 50,   "head"),
    (5,  "J.ARM.SHOULDER.PITCH.L","SCS0009",0.040, 180, 170,  "arm_l"),
    (6,  "J.ARM.SHOULDER.ROLL.L", "SCS0009",0.033, 180, 90,   "arm_l"),
    (7,  "J.ARM.ELBOW.L",         "SCS0009",0.023, 240, 135,  "arm_l"),
    (8,  "J.ARM.WRIST.PITCH.L",   "SCS0009",0.013, 240, 90,   "arm_l"),
    (9,  "J.ARM.SHOULDER.PITCH.R","SCS0009",0.040, 180, 170,  "arm_r"),
    (10, "J.ARM.SHOULDER.ROLL.R", "SCS0009",0.033, 180, 90,   "arm_r"),
    (11, "J.ARM.ELBOW.R",         "SCS0009",0.023, 240, 135,  "arm_r"),
    (12, "J.ARM.WRIST.PITCH.R",   "SCS0009",0.013, 240, 90,   "arm_r"),
    (13, "J.BASE.YAW",            "STS3215", 0.240, 180, 300,  "base"),
]

# 关节侧折算惯量 (kg·m²)，用于启动加速度扭矩项
JOINT_INERTIA = 1.2e-4

# ---------------------------------------------------------------- 供电链
V_BUS = 12.0                 # 母线标称 (V)
ADAPTER = dict(v=12.0, i_max=8.0, r_out=0.20, p_max=96.0)   # 12V/8A 砖
FUSE = dict(i_rated=5.0, r=0.030, i2t=80.0)                 # 5A 慢熔，I²t 80 A²s (L3 量级)
ESTOP_R = 0.020              # 蘑菇头 NC 触点电阻
PMOS_R = 0.022               # 防反接 PMOS Rds(on)
TVS_R = 0.05
BULK_CAP = dict(n=2, uf=2200.0, esr=0.030)                  # 母线电容组

# 线束：18 AWG 双流（去+回），1.2 m 总长，分 13 段
WIRE = dict(awg=18, r_per_m=0.02095, length_m=1.2, segs=13,
            conn_r=2.0e-3)          # 每个节点 2 个接插件，共 2 mΩ
RETURN_AWG = 20
R_RETURN_PER_M = 0.0333

# ---------------------------------------------------------------- 总线
BUS = dict(baud=1e6, bits_per_byte=10,   # 8N1
           hdr=2, id_b=1, len_b=1, cmd_b=1, addr_b=1, dlen_b=1, chk_b=1,
           sync_payload_per_node=3,      # ID(1)+目标位置(2)
           n_nodes=13,
           turnaround_us=15.0,           # 74HC126 半双工换向 + 线延迟
           servo_decode_us=300.0,        # 帧尾校验通过 → 目标位置生效
           servo_loop_us=2000.0,         # 舵机内部控制环周期（保守取 2 ms）
           ring_hz=100.0)
BUS["frame_bytes"] = (BUS["hdr"] + BUS["id_b"] + BUS["len_b"] + BUS["cmd_b"]
                      + BUS["addr_b"] + BUS["dlen_b"]
                      + BUS["n_nodes"] * BUS["sync_payload_per_node"] + BUS["chk_b"])

# 物理层（信号完整性）
PHY = dict(pF_per_node=30.0, pF_per_m=50.0, term_ohm=120.0, vel_m_per_s=2.0e8)

# ---------------------------------------------------------------- 热
BOX = dict(w=0.200, h=0.150, d=0.065, wall_mm=2.0, k_wall=0.20,
           h_in_nat=4.0, h_in_fan=22.0, h_ext=9.0, t_amb=25.0,
           c_th=450.0)            # J/K，PCB+壳+空气 集总热容 (L4)
HEAT = {                          # 盒内热源 (W)，舵机不计入
    "ESP32-S3 (Wi-Fi 平均)": 0.45,
    "12→5V DC-DC 损耗": 0.24,
    "5→3.3V 损耗": 0.10,
    "母线采样电阻+配电铜箔": 0.15,
    "接插件/端子": 0.08,
    "超级电容均压+漏电": 0.05,
    "状态灯/杂项": 0.10,
}
FAN_W = 0.60
T_LIMIT_BOX_AIR = 45.0
T_FAN_ON = 40.0
T_FAN_OFF = 35.0

# ---------------------------------------------------------------- 转台中空轴回环
SHAFT = dict(bore_mm=8.0, od_mm=12.0, height_mm=38.0)
HARNESS = dict(
    # 5 根线：12V+ / GND（18AWG，旋转体供电）+ 转台舵机 V+/GND/SIG（22AWG）
    wires=[("12V+", 18, 2.05), ("GND", 18, 2.05),
           ("SRV V+", 22, 1.60), ("SRV GND", 22, 1.60), ("SRV SIG", 26, 1.20)],
    strand_d_mm=0.10,          # 铜丝单丝直径（影响弯曲疲劳）
    insul="PVC",
    loop_len_mm=60.0,          # 回环有效扭转长度（中空轴内 + 下腔）
    bundle_r_mm=2.2,           # 线束半径（扭转应变取最外层）
    angle_deg=150.0,
    cycles_target=1.0e5,
)
# 扭转疲劳参考点：γ=2% 时 1e6 次（柔性绞合线缆量级，L3/L4），Coffin-Manson 指数 2.5
FATIGUE = dict(gamma_ref=0.02, n_ref=1.0e6, exponent=2.5)
