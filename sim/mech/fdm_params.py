#!/usr/bin/env python3
"""fdm_params —— FigureDrive v3 (REQ-v3.0) 机械侧唯一参数源。

口径
----
* 长度 mm，质量 g，角度 deg，力矩 N·m，力 N，时间 s。
* 世界系：原点 = 平台盘上表面中心；+x 手办右侧，+y 手办正前，+z 上。
  桌面上表面 z = -180（台面高 180，REQ §7.1 R-PERF-03）。
* 手办局部系：骨盆中心原点，与 control/data/rig_FD-R3-FULL.json 的 `frame` 一致。
* 一切几何都从本文件来；报告里的每个数字都能由 sim/ 复算（见 run_all.py）。

证据等级：L1 实测 / L2 计算 / L3 规格书 / L4 估算。本文件逐项标注。
"""

DEG = 3.141592653589793 / 180.0
G = 9810.0  # mm/s^2

# ---------------------------------------------------------------- 执行器
# L3：外形/质量/堵转取自厂家规格（SCS0009、SCS15、STS3215 同系列）。
# 质量取 REQ §6.1 的口径（SCS15 45 g / SCS0009 20 g），与冻结质量表一致。
# 轴向 = 20 mm 的那一维（舵盘在 20×H 面），cross = 与轴向垂直的两维。
SERVO = {
    "SCS0009": {"axial": 20.0, "c1": 20.0, "c2": 30.0, "mass": 20.0,
                "stall": 0.15, "speed": 600.0, "i_nl": 0.075, "led": "L3"},
    "SCS15":   {"axial": 20.0, "c1": 40.0, "c2": 40.5, "mass": 45.0,
                "stall": 1.50, "speed": 450.0, "i_nl": 0.110, "led": "L3"},
    "STS3215": {"axial": 20.0, "c1": 40.0, "c2": 40.5, "mass": 60.0,
                "stall": 3.00, "speed": 312.0, "i_nl": 0.120, "led": "L3"},
}

# ---------------------------------------------------------------- 手办
# 基准手办 H=200（与 control rig 同几何），最重工况 H=232 / 320 g。
FIGURE_BASE = {
    "height_mm": 200.0, "torso_h_mm": 60.0, "neck_h_mm": 18.0, "head_r_mm": 14.0,
    "shoulder_offset_mm": 24.0, "shoulder_drop_mm": 4.0,
    "upper_arm_mm": 39.0, "fore_arm_mm": 31.0, "hand_len_mm": 6.0,
    "hip_offset_x_mm": 13.0, "hip_z_mm": -6.0,
    "thigh_mm": 45.0, "shank_mm": 42.0, "ankle_h_mm": 7.0,
    "foot_len_mm": 16.0, "foot_w_mm": 15.0, "heel_back_mm": 6.0,
    "torso_r_mm": 19.0, "pelvis_r_mm": 13.0,
    "platform_r_mm": 118.0, "platform_rim_mm": 6.0,
    "column_y_mm": -66.0, "column_r_mm": 13.0,
    # 段半径（A-04，L4）：
    "r_upper_arm": 5.2, "r_fore_arm": 4.4, "r_hand": 4.0,
    "r_thigh": 7.0, "r_shank": 5.5, "r_head": 13.0,
    "r_torso_lo": 12.5, "r_torso_hi": 17.0,
}
# Dempster 段质量比（与 control/sim/fd3_core.py::com 同口径，L2）
FIG_MASS_FRAC = {"head": 0.080, "torso": 0.364, "pelvis": 0.100,
                 "upper_arm": 0.028, "fore_arm": 0.022, "hand": 0.006,
                 "thigh": 0.095, "shank": 0.060, "foot": 0.017}


def figure(h=200.0):
    """按身高线性缩放段长（1/10 素体的 Dempster 比例），伺服不缩放。"""
    s = h / FIGURE_BASE["height_mm"]
    f = dict(FIGURE_BASE)
    for k in ("torso_h_mm", "neck_h_mm", "head_r_mm", "shoulder_offset_mm",
              "shoulder_drop_mm", "upper_arm_mm", "fore_arm_mm", "hand_len_mm",
              "hip_offset_x_mm", "hip_z_mm", "thigh_mm", "shank_mm",
              "ankle_h_mm", "foot_len_mm", "foot_w_mm", "heel_back_mm",
              "torso_r_mm", "pelvis_r_mm", "r_upper_arm", "r_fore_arm",
              "r_hand", "r_thigh", "r_shank", "r_head", "r_torso_lo", "r_torso_hi"):
        f[k] = FIGURE_BASE[k] * s
    f["height_mm"] = h
    return f


# ---------------------------------------------------------------- 25 槽位
# slot = 总线 ID = 永久槽位号（INV §2）。range 取 control rig（含 r2 P-1 放宽）。
# tier: M/O/S；module: P1/P2/P3/P4；mask_min: 该槽位进入哪一档（13/15/21/25）。
# friction: 来自 .fdj.json 参考模型（L4，H-15 待实测）。
# cap: REQ §8.5 力矩上限（N·m）。
SLOTS = [
    # slot, code,                 axis, lo,  hi,  home, vmax, model,     tier, mod, mask, fric, cap, adapter_g
    (1,  "head.yaw",             "z", -60,  60,  0.0, 240, "SCS0009", "M", "P1", 13, 0.060, 0.15, 8.0),
    (2,  "head.pitch",           "x", -25,  35,  0.0, 240, "SCS0009", "M", "P1", 13, 0.060, 0.15, 8.0),
    (3,  "torso.yaw",            "z", -35,  35,  0.0, 180, "SCS15",   "M", "P2", 15, 0.100, 0.18, 12.0),
    (4,  "torso.pitch",          "x", -18,  28,  0.0, 180, "SCS15",   "M", "P2", 15, 0.100, 0.18, 12.0),
    (5,  "arm.shoulder.pitch.L", "x", -20, 150,  0.0, 180, "SCS15",   "M", "P1", 13, 0.080, 0.18, 12.0),
    (6,  "arm.shoulder.abduct.L","y",   0,  45,  6.0, 180, "SCS0009", "M", "P1", 13, 0.080, 0.15, 7.0),
    (7,  "arm.shoulder.twist.L", "z", -25,  25,  0.0, 180, "SCS0009", "O", "P1", 13, 0.070, 0.15, 6.0),
    (8,  "arm.elbow.pitch.L",    "x",   0, 135,  8.0, 240, "SCS0009", "M", "P1", 13, 0.080, 0.15, 6.0),
    (9,  "arm.wrist.pitch.L",    "x", -45,  45,  0.0, 240, "SCS0009", "M", "P1", 13, 0.040, 0.15, 5.0),
    (10, "arm.shoulder.pitch.R", "x", -20, 150,  0.0, 180, "SCS15",   "M", "P1", 13, 0.080, 0.18, 12.0),
    (11, "arm.shoulder.abduct.R","y", -45,   0, -6.0, 180, "SCS0009", "M", "P1", 13, 0.080, 0.15, 7.0),
    (12, "arm.shoulder.twist.R", "z", -25,  25,  0.0, 180, "SCS0009", "O", "P1", 13, 0.070, 0.15, 6.0),
    (13, "arm.elbow.pitch.R",    "x",   0, 135,  8.0, 240, "SCS0009", "M", "P1", 13, 0.080, 0.15, 6.0),
    (14, "arm.wrist.pitch.R",    "x", -45,  45,  0.0, 240, "SCS0009", "M", "P1", 13, 0.040, 0.15, 5.0),
    (15, "leg.hip.pitch.L",      "x", -30, 100,  0.0, 180, "SCS15",   "M", "P3", 21, 0.080, 0.18, 11.0),
    (16, "leg.hip.abduct.L",     "y", -22,  22,  0.0, 180, "SCS0009", "O", "P3", 25, 0.080, 0.15, 8.0),
    (17, "leg.hip.rotation.L",   "z", -20,  20,  0.0, 180, "SCS0009", "S", "P3", 25, 0.075, 0.15, 7.0),
    (18, "leg.knee.pitch.L",     "x",   0, 110,  4.0, 240, "SCS0009", "M", "P3", 21, 0.070, 0.15, 7.0),
    (19, "leg.ankle.pitch.L",    "x", -25,  35,  4.0, 240, "SCS0009", "M", "P3", 21, 0.050, 0.15, 6.0),
    (20, "leg.hip.pitch.R",      "x", -30, 100,  0.0, 180, "SCS15",   "M", "P3", 21, 0.080, 0.18, 11.0),
    (21, "leg.hip.abduct.R",     "y", -22,  22,  0.0, 180, "SCS0009", "O", "P3", 25, 0.080, 0.15, 8.0),
    (22, "leg.hip.rotation.R",   "z", -20,  20,  0.0, 180, "SCS0009", "S", "P3", 25, 0.075, 0.15, 7.0),
    (23, "leg.knee.pitch.R",     "x",   0, 110,  4.0, 240, "SCS0009", "M", "P3", 21, 0.070, 0.15, 7.0),
    (24, "leg.ankle.pitch.R",    "x", -25,  35,  4.0, 240, "SCS0009", "M", "P3", 21, 0.050, 0.15, 6.0),
    (25, "base.yaw",             "z", -150, 150, 0.0, 180, "STS3215", "M", "P4", 13, 0.100, None, 0.0),
]
SLOT_IDX = {s[1]: s[0] for s in SLOTS}
# control/sim 的关节名（同一槽位，命名口径不同，映射用）
CTRL_NAME = ["head_yaw", "head_pitch", "waist_yaw", "waist_pitch",
             "sh_L_pitch", "sh_L_roll", "sh_L_yaw", "elbow_L", "wrist_L",
             "sh_R_pitch", "sh_R_roll", "sh_R_yaw", "elbow_R", "wrist_R",
             "hip_L_pitch", "hip_L_roll", "hip_L_yaw", "knee_L", "ankle_L",
             "hip_R_pitch", "hip_R_roll", "hip_R_yaw", "knee_R", "ankle_R", "base_yaw"]
CTRL2SLOT = {n: i + 1 for i, n in enumerate(CTRL_NAME)}
SLOT2CTRL = {i + 1: n for i, n in enumerate(CTRL_NAME)}
SLOT_BY_ID = {s[0]: s for s in SLOTS}
N_SLOT = 25

# 四档裁剪（严格嵌套：13 ⊂ 15 ⊂ 21 ⊂ 25）
MASKS = {
    13: [s[0] for s in SLOTS if s[10] <= 13],
    15: [s[0] for s in SLOTS if s[10] <= 15],
    21: [s[0] for s in SLOTS if s[10] <= 21],
    25: [s[0] for s in SLOTS if s[10] <= 25],
}
# T1/T3/T2 与档位的对应（REQ §4.2）：T1→13、T3→19(=13+腰2+髋pitch2+膝2)
TIER_ALIAS = {"T1": 13, "T3": 21, "T2": 25}
MASK_ORDER = [13, 15, 21, 25]


# ---------------------------------------------------------------- 七分区总线
# 节点 = 槽位号；分区与 REQ/hardware 报告一致（底座单独一条，跨转台）。
ZONES = {
    "trunk": {"nodes": [3, 4],        "len_mm": 450, "ch": (8.0, 5.0)},
    "head":  {"nodes": [1, 2],        "len_mm": 400, "ch": (7.0, 4.5)},
    "armL":  {"nodes": [5, 6, 7, 8, 9],    "len_mm": 700, "ch": (11.0, 6.5)},
    "armR":  {"nodes": [10, 11, 12, 13, 14], "len_mm": 700, "ch": (11.0, 6.5)},
    "legL":  {"nodes": [15, 16, 17, 18, 19], "len_mm": 750, "ch": (11.0, 6.5)},
    "legR":  {"nodes": [20, 21, 22, 23, 24], "len_mm": 750, "ch": (11.0, 6.5)},
    "base":  {"nodes": [25],          "len_mm": 850, "ch": (7.0, 4.0)},
}
ZONE_ORDER = ["trunk", "head", "armL", "armR", "legL", "legR", "base"]

# ---------------------------------------------------------------- 结构件
# 每个件：id, 中文名, 材料, 工艺, 质量 g, 成本 ¥, 备注（L2/L4）
PARTS = [
    ("S1", "底板 280×280×8",         "PETG", "FDM", 168, 24, "配重腔/ORB 孔位/脚垫"),
    ("S2", "轴承座圈 Ø160",          "PETG", "FDM", 120, 14, "XRU1208 座 + 抱闸座"),
    ("S3", "交叉滚子轴承 Ø120×15",    "GCr15", "外购", 260, 70, "倾覆 ≥5 N·m"),
    ("S4", "常闭电磁抱闸 4 N·m",      "—", "外购", 145, 75, "失电锁；C 级保持载体"),
    ("S5", "转台舵机 STS3215 + 座",   "—", "外购", 85, 95, "直驱 1:1"),
    ("S6", "定子中心管 Ø30/Ø16",      "POM", "车", 18, 8, "8 线回环导向"),
    ("S7", "配重块 510 g",         "45#钢", "外购", 510, 30, "底座后腔"),
    ("S8", "急停 + XT60 入口",        "—", "外购", 22, 24, "面板"),
    ("R1", "转台盘 Ø200×6",          "PETG", "FDM", 200, 22, "Ø10 过线孔"),
    ("R2", "电控舱 240×180×78",      "PETG", "FDM", 380, 42, "旋转侧（D-01）"),
    ("R3", "立筒 Ø110→Ø80",          "PETG", "FDM", 110, 26, "3 条走线肋"),
    ("R4", "平台盘 Ø236×4",          "PETG", "FDM", 95, 18, "足接触基准面 ≤0.2 mm"),
    ("R5", "背立柱 2020 铝 150",      "6063", "型材", 70, 22, "根部弯矩 1.1 N·m"),
    ("R6", "骨盆滑台 + 4 衬套",       "PETG/POM", "FDM", 62, 20, "行程 45 mm"),
    ("R7", "恒力弹簧 ×2（12 N）",     "65Mn", "外购", 34, 36, "悬吊配重"),
    ("R8", "止退棘爪 0.3 mm",        "钢", "外购", 12, 9, "S-R-SAF-09"),
    ("R9", "二次保险带 1 kg",         "尼龙", "外购", 8, 6, "S-R-SAF-09"),
    ("R10", "骨盆夹持件（4 片）",      "PETG+硅胶", "FDM", 36, 22, "5× 静载"),
    ("R11", "斜拉杆 Ø6×2 + 球头",     "碳管", "外购", 18, 18, "立柱根部弯矩回传立筒"),
    ("R12", "腰环 + 同步带 1:1",      "POM/橡胶", "FDM", 24, 16, "腰 yaw 偏置传动"),
    ("R13", "肩 pod ×2 + 头 pitch 座", "PETG/POM", "FDM", 62, 32, "肩 pitch 外置 pod / 头顶座"),
    ("R14", "背架（脊柱总成）",        "PETG", "FDM", 44, 24, "H-16 解法"),
    ("R15", "腿杆 ×4（大腿/小腿）",    "PETG", "FDM", 56, 26, "含走线槽"),
    ("R16", "足板 ×2（FSR 槽）",      "PETG", "FDM", 18, 12, "S7 触地检测"),
    ("R17", "快换法兰 FD-M1 ×6",      "POM", "CNC/FDM", 28, 48, "2 销 + M3 + 3bit 码"),
    ("R18", "空位替身件 ×11",         "PETG", "FDM", 80, 33, "缺装降级不改外形"),
    ("R19", "线束/接插件/导向",        "—", "外购", 70, 96, "7 分区 + 8 线回环"),
    ("R20", "硅胶垫/阻尼套件",         "硅胶", "外购", 24, 30, "Shore A30-40"),
    ("R21", "重力补偿扭簧 ×4",         "65Mn", "外购", 26, 22, "腰 pitch/双肩 pitch 配平"),
]
PART_MASS = {p[0]: p[4] for p in PARTS}

# ---------------------------------------------------------------- 硬指标
# 结构反推的机械限位（见报告 §5.3）；与 control 软限位不同处即"结构卡住控制"
MECH_LIMITS = {3: (-35.0, 35.0), 4: (-14.0, 26.0), 5: (-20.0, 148.0), 10: (-20.0, 148.0),
               6: (6.0, 30.0), 11: (-30.0, -6.0), 15: (-25.0, 100.0), 20: (-25.0, 100.0),
               19: (-15.0, 35.0), 24: (-15.0, 35.0)}
# 肩 pitch 与 abduct 的耦合上限（第二版：abduct 越大，上臂/肘/腕越靠近肩 pod）
# 表：(abduct 上限, 该 abduct 以下允许的 pitch 上限)
SHOULDER_COUPLING = [(12.0, 148.0), (20.0, 100.0), (30.0, 80.0)]
# 上臂下垂（pitch < 25°）时肘不能大角度弯：前臂会压到髋 abduct 舱
ELBOW_LO_PITCH = (25.0, 40.0)   # (pitch 阈值, 该阈值以下的肘上限)
# 重力补偿扭簧（R21）：预载力矩 N·m，靠弹簧抵消静重力分量
SPRING = {3: 0.03, 4: 0.055, 5: 0.06, 10: 0.06}

LIMITS = {
    "desk_xy": 400.0,          # 用户硬约束：桌面占用 ≤400×400
    "desk_z": 450.0,           # 用户硬约束：整机高 ≤450
    "base_xy": 300.0,          # REQ R-PERF-01 底座投影 ≤300×300
    "platform_h": 180.0,       # 台面高（REQ R-PERF-03）
    "mass_total": 3900.0,      # Δ-42 整机 ≤3.9 kg
    "mass_rotor": 2450.0,      # REQ §6.1
    "clear_min": 3.0,          # C2 通过
    "clear_tight": 1.0,        # C2 不可装
    "tipover_nm": 3.6,         # R-BASE-05 静倾覆由轴承承担
    "bearing_rated": 5.0,      # ORB/§2 交叉滚子额定倾覆
    "stability_margin": 5.0,   # 稳定裕度 mm（control 同口径）
    "loop_life": 1.0e5,        # 回环 ≥10 万次
    "pelvis_travel": 45.0,     # 滑台行程
}
