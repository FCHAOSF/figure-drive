#!/usr/bin/env python3
"""fd3_rig —— FigureDrive R3 N-DOF rig 生成器。

设计原则（对应任务 1）：
  1) 25 个执行器 = 24 个手办关节 + 1 个底座自转；关节表是**数据**，不是代码常量。
  2) 每个关节带 limit / vmax / amax / torque_cap / 符号 / 零位 / 总线号 / 镜像关系，
     控制层只认这张表；换手办时改表或裁剪表，不改算法。
  3) 裁剪：给一份"该手办实际有的关节清单"，生成子 rig（关节被删、总线重编号、
     turn 分配器自动降级），控制器据此只下发存在的执行器。

输出（data/）：
  rig_FD-R3-FULL.json      25 执行器全配
  rig_FD-R3-21.json        去掉肩 yaw ×2 + 髋 yaw ×2（简化族）
  rig_FD-R3-15.json        无腿（胸像/半身）
  rig_FD-R3-13.json        与 r2 的 13 DOF 兼容
  variants.json            裁剪清单与每份清单的执行器数 / 缺失关节
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "..", "data")


# ------------------------------------------------------------------ 几何
# 1/10、H≈200 mm 素体；骨盆中心为原点，+x 手办右侧，+y 正前，+z 上。
FIGURE = {
    "height_mm": 200,
    "torso_h_mm": 60,          # 骨盆 → 颈根
    "neck_h_mm": 18,           # 颈根 → 头心（沿头系 +z）
    "head_r_mm": 14,
    "shoulder_offset_mm": 24,
    "shoulder_drop_mm": 4,
    "upper_arm_mm": 39,        # 0.186H
    "fore_arm_mm": 31,         # 0.146H（与 R-FIG-02 下限同源）
    "hand_len_mm": 6,
    "hip_offset_x_mm": 13,
    "hip_z_mm": -6,
    "thigh_mm": 45,
    "shank_mm": 42,
    "ankle_h_mm": 7,           # 踝轴 → 脚底
    "foot_len_mm": 16,
    "foot_w_mm": 15,
    "heel_back_mm": 6,
    "pelvis_to_platform_mm": 100,   # 脚底到骨盆；同时是台面相对骨盆的 z
    "torso_r_mm": 19,
    "platform_r_mm": 118,      # 转台盘半径
    "platform_rim_mm": 6,      # 盘缘台阶高度
    "column_y_mm": -66,        # 背后立柱轴线 y
    "column_r_mm": 13,
    "note": "段长按 Dempster 比例；平台半径按 r2 的 Ø236 转台盘，背后立柱为 04 的背板支撑柱",
}


# ------------------------------------------------------------------ 关节
# axis: 旋转轴；min/max: 机械硬限位；home: 上电/未写时的姿势
# vmax: °/s；amax: °/s²；torque_cap_nm: 手办保护上限（requirements §7.5）
# role: head/waist/arm/leg/base；chain: 用于 UI 分组的链名
# sign_note: 正方向语义（写进报告，避免左右手各写一套）
def J(name, axis, lo, hi, home, vmax, amax, torque, model, role, chain,
      mirror=None, soft=None, dir_=1, sign_note="", note=""):
    d = {
        "name": name, "axis": axis, "min": lo, "max": hi, "home": home,
        "zero": 0, "dir": dir_, "gear": 1.0,
        "vmax": vmax, "amax": amax, "torque_cap_nm": torque,
        "role": role, "chain": chain, "mirror_of": mirror, "model": model,
        "sign_note": sign_note,
    }
    if soft is not None:
        d["soft_margin"] = soft
    if note:
        d["note"] = note
    return d


def joint_table():
    t = []
    # 头 2
    t.append(J("head_yaw", "z", -60, 60, 0, 240, 1200, 0.09, "SCS0009", "head", "head",
               sign_note="+ 向左转（从头顶看逆时针）"))
    t.append(J("head_pitch", "x", -25, 35, 0, 240, 1200, 0.09, "SCS0009", "head", "head",
               sign_note="+ 低头（下巴向下）"))
    # 腰 2（pitch 上限按 r2 SIM-C 的 P-1 结论由 +15 放宽到 +28，鞠躬才够）
    t.append(J("waist_yaw", "z", -35, 35, 0, 180, 900, 0.15, "SCS15", "waist", "waist",
               sign_note="+ 向左扭腰"))
    t.append(J("waist_pitch", "x", -18, 28, 0, 180, 900, 0.15, "SCS15", "waist", "waist",
               sign_note="+ 前倾",
               note="r2 SIM-C P-1：鞠躬需 ≥18°，原 ±15 不够；结构侧需给到 −18…+28"))
    # 左臂 5
    t.append(J("sh_L_pitch", "x", -20, 150, 0, 300, 1500, 0.13, "SCS0009", "arm", "arm_L",
               sign_note="+ 抬臂向前/上"))
    t.append(J("sh_L_roll", "y", 0, 45, 4, 180, 900, 0.13, "SCS0009", "arm", "arm_L",
               soft=1.0, dir_=-1, sign_note="+ 外展（远离躯干）",
               note="0° 是贴体位；软限位 1°（r2 SIM-C P-8）"))
    t.append(J("sh_L_yaw", "z", -25, 25, 0, 180, 900, 0.08, "SCS0009", "arm", "arm_L",
               sign_note="+ 手臂整体向前摆（水平面）"))
    t.append(J("elbow_L", "x", 0, 135, 8, 240, 1200, 0.09, "SCS0009", "arm", "arm_L",
               sign_note="+ 屈肘（前臂向前）"))
    t.append(J("wrist_L", "x", -45, 45, 0, 240, 1200, 0.05, "SCS0009", "arm", "arm_L",
               sign_note="+ 手腕上翘"))
    # 右臂 5（pitch/yaw 与左臂同号同义，roll 镜像）
    t.append(J("sh_R_pitch", "x", -20, 150, 0, 300, 1500, 0.13, "SCS0009", "arm", "arm_R",
               mirror="sh_L_pitch", sign_note="+ 抬臂向前/上"))
    t.append(J("sh_R_roll", "y", -45, 0, -4, 180, 900, 0.13, "SCS0009", "arm", "arm_R",
               mirror="sh_L_roll", soft=1.0, sign_note="− 外展（与左臂镜像）"))
    t.append(J("sh_R_yaw", "z", -25, 25, 0, 180, 900, 0.08, "SCS0009", "arm", "arm_R",
               mirror="sh_L_yaw", sign_note="+ 向前摆"))
    t.append(J("elbow_R", "x", 0, 135, 8, 240, 1200, 0.09, "SCS0009", "arm", "arm_R",
               mirror="elbow_L", dir_=-1, sign_note="+ 屈肘"))
    t.append(J("wrist_R", "x", -45, 45, 0, 240, 1200, 0.05, "SCS0009", "arm", "arm_R",
               mirror="wrist_L", dir_=-1, sign_note="+ 上翘"))
    # 左腿 5
    t.append(J("hip_L_pitch", "x", -30, 100, 0, 180, 900, 0.14, "SCS0009", "leg", "leg_L",
               sign_note="+ 大腿前摆（屈髋）"))
    t.append(J("hip_L_roll", "y", -22, 22, 0, 180, 900, 0.11, "SCS0009", "leg", "leg_L",
               sign_note="+ 腿向手办左侧摆（世界向，非镜像）",
               note="roll 采用世界向符号：两腿同号=同向平移，便于重心横移"))
    t.append(J("hip_L_yaw", "z", -20, 20, 0, 180, 900, 0.09, "SCS0009", "leg", "leg_L",
               sign_note="+ 大腿绕 z 向左旋（世界向）"))
    t.append(J("knee_L", "x", 0, 110, 4, 240, 1200, 0.14, "SCS0009", "leg", "leg_L",
               sign_note="+ 屈膝（小腿向后）"))
    t.append(J("ankle_L", "x", -25, 35, 4, 240, 1200, 0.07, "SCS0009", "leg", "leg_L",
               sign_note="+ 勾脚（趾尖向上）",
               note="跖屈（−）会把脚趾压到台面，实际可用下限由台面约束决定"))
    # 右腿 5
    t.append(J("hip_R_pitch", "x", -30, 100, 0, 180, 900, 0.14, "SCS0009", "leg", "leg_R",
               mirror="hip_L_pitch", sign_note="+ 大腿前摆"))
    t.append(J("hip_R_roll", "y", -22, 22, 0, 180, 900, 0.11, "SCS0009", "leg", "leg_R",
               sign_note="+ 腿向手办左侧摆（世界向）"))
    t.append(J("hip_R_yaw", "z", -20, 20, 0, 180, 900, 0.09, "SCS0009", "leg", "leg_R",
               sign_note="+ 大腿绕 z 向左旋（世界向）"))
    t.append(J("knee_R", "x", 0, 110, 4, 240, 1200, 0.14, "SCS0009", "leg", "leg_R",
               mirror="knee_L", dir_=-1, sign_note="+ 屈膝"))
    t.append(J("ankle_R", "x", -25, 35, 4, 240, 1200, 0.07, "SCS0009", "leg", "leg_R",
               mirror="ankle_L", dir_=-1, sign_note="+ 勾脚"))
    # 底座自转 1
    t.append(J("base_yaw", "z", -150, 150, 0, 180, 600, 1.0, "STS3215", "base", "base",
               dir_=-1, sign_note="+ 从上方看逆时针（整机连同脚一起转）",
               note="首版只自转；公转（orbit）接口预留但 enabled=false"))
    # 总线号 = 列表序（0-based ch / 1-based id），由 write_rig 写入
    return t


def motor_of(j, idx):
    return {"bus": "scs", "ch": idx, "id": idx + 1, "model": j["model"]}


def build_rig(joints=None, rid="FD-R3-FULL", name="Full-body 24-joint + turntable",
              note="", inventory=None):
    joints = joints if joints is not None else joint_table()
    js = []
    for i, j in enumerate(joints):
        jj = dict(j)
        jj["motor"] = motor_of(j, i)
        js.append(jj)
    names = [j["name"] for j in js]
    has = lambda n: n in names
    turn = {
        "split_deg": 30.0,
        "base_smooth_tau_ms": 60.0,
        "hyst_deg": 3.0,
        "waist_key": "waist_yaw" if has("waist_yaw") else None,
        "base_key": "base_yaw" if has("base_yaw") else None,
        "hip_keys": [n for n in ("hip_L_yaw", "hip_R_yaw") if has(n)],
        "hip_grounded_max_deg": 5.0,
        "hip_lifted_max_deg": 20.0,
        "vmax_sum_ratio": 0.8,
        "rule": ("|total_yaw| ≤ 30 全给腰；30…180 腰锁 30、余量给台；再大报 E01。"
                 "底座指令在控制环里再过 τ=60 ms 一阶平滑（避免速度台阶打到 500 g 负载），"
                 "平滑期间差值回填给腰（腰预留 2°），因此 total_yaw 不丢。"
                 "hip yaw 不进 total_yaw，只做 stance；双脚着地时 |hip_yaw|≤5°。"),
        "orbit": {
            "reserved": True, "enabled": False, "schema_field": "base_orbit",
            "note": "公转（绕外部轴/场景中心）首版不实现；动作文件可写 base_orbit，控制器回 E04_UNSUPPORTED 并忽略",
        },
    }
    if turn["waist_key"] is None and turn["base_key"] is not None:
        turn["rule_fallback"] = "无腰：total_yaw 全部给底座；底座也不存在时 total_yaw 被忽略"
    return {
        "schema": "fd.rig/1.2",
        "id": rid,
        "rev": 1,
        "name": name,
        "figure_class": ["1/10"],
        "figure_size_mm": [190, 230],
        "figure_mass_g": [180, 320],
        "actuator_count": len(js),
        "frame": {
            "origin": "pelvis-center",
            "x": "right (+ = figure's right)",
            "y": "forward",
            "z": "up",
            "rot_order": "ZYX",
            "handedness": "right",
            "ground": "platform plane z = -pelvis_to_platform_mm（骨盆高度按支撑脚求解）",
            "note": "base_yaw 绕世界 z 轴旋转整机（脚随台转）；其余关节在手办本地系内定义",
        },
        "units": {"angle": "deg", "length": "mm", "time": "ms"},
        "figure": FIGURE,
        "turn": turn,
        "joints": js,
        "motor_cal": {
            "scs": {
                "pos_counts": 4096,
                "deg_per_count": 0.087890625,
                "center": 2048,
                "formula": "pos = center + round(dir * gear * (q - zero) / deg_per_count)",
                "pwm_fallback": {
                    "pulse_us_center": 1500,
                    "us_per_deg": 11.111,
                    "formula": "pulse = 1500 + dir * gear * (q - zero) * 11.111",
                },
            }
        },
        "safety": {
            "soft_margin_deg": 3.0,
            "min_hand_gap_mm": 40,
            "min_hand_head_mm": 22,
            "min_hand_torso_mm": 4,
            "min_hand_foot_mm": 12,
            "min_foot_foot_mm": 8,
            "min_foot_platform_margin_mm": 3,
            # 5 mm：脚长 16 / 后跟 6，CoM 落在踝关节正上方时几何裕度只有 ~6 mm，
            # 取 6 会把所有正常站立帧都标黄；5 mm 仍高于 3 mm 的"接近跌倒"阈值。
            "min_stability_margin_mm": 5.0,
            "fall_margin_mm": 0.0,
            "tilt_warn_deg": 8.0,
            "tilt_fall_deg": 15.0,
            "com_shift_warn_mm": 12.0,
            "stall": {"current_ma": 900, "hold_ms": 120, "backoff_deg": 2.0, "speed_scale": 0.5},
            "stall_fast": {"pos_err_deg": 5.0, "hold_ms": 80},
            "thermal": {"derate_c": 55, "fault_c": 70, "window_s": 30},
        },
        "failsafe": {
            "stream_timeout_ms": 150,
            "link_lost_ms": 500,
            "hold_ramp_ms": 600,
            "safe_hold_ms": 10000,
            "on_link_lost": "stability_homing",
            "homing": {
                "order": ["freeze_base", "settle_lower", "home_upper", "home_lower"],
                "settle_lower_ms": 400,
                "home_upper_ms": 800,
                "home_lower_ms": 800,
                "knee_settle_deg": 12.0,
                "note": "先冻结底座→屈膝降重心→收上身→最后收腿，避免回 home 过程中重心越界",
            },
            "ramp_speed_deg_s": 60,
            "max_step_deg_per_frame": 5.0,
            "fall": {
                "freeze_base_ms": 100,
                "arms_spread_roll_deg": 32.0,
                "knee_lower_deg": 18.0,
            },
        },
        "rate_hz": {"realtime": 100, "status": 25, "beat_clock": 25},
        "ext_slots": ["waist_roll", "head_roll", "ankle_yaw_L", "ankle_yaw_R",
                      "base_orbit_theta", "base_orbit_radius"],
        "ext_note": "未定义关节按增量语义忽略并 warning；base_orbit 为公转预留字段，首版回 E04",
        "trim": {"inventory": inventory, "note": note},
    }


# ------------------------------------------------------------------ 裁剪
def trim(joint_names, rid, name, note=""):
    """按手办实际关节清单裁剪：只保留清单里的关节，总线重编号。"""
    full = {j["name"]: j for j in joint_table()}
    keep = [full[n] for n in [j["name"] for j in joint_table()] if n in set(joint_names)]
    missing = sorted(set(full) - set(j["name"] for j in keep))
    return build_rig(keep, rid=rid, name=name, note=note, inventory=sorted(joint_names)), missing


VARIANTS = {
    "FD-R3-21": {
        "name": "No auxiliary yaw (no sh_*_yaw / hip_*_yaw)",
        "note": "简化族：省 4 个微型舵机，代价是手臂不能水平内收、髋不能独立扭",
        "drop": ["sh_L_yaw", "sh_R_yaw", "hip_L_yaw", "hip_R_yaw"],
    },
    "FD-R3-15": {
        "name": "Bust / no legs",
        "note": "半身或坐姿手办：腿部 9 个执行器不装，姿态里的腿轨道被忽略",
        "drop": ["hip_L_pitch", "hip_L_roll", "hip_L_yaw", "knee_L", "ankle_L",
                 "hip_R_pitch", "hip_R_roll", "hip_R_yaw", "knee_R", "ankle_R"],
    },
    "FD-R3-13": {
        "name": "r2-compatible 13 DOF",
        "note": "与 r2 的 FD-G2-A 等价：头2+腰2+肩 pitch/roll×2+肘2+腕2+底座1",
        "drop": ["sh_L_yaw", "sh_R_yaw",
                 "hip_L_pitch", "hip_L_roll", "hip_L_yaw", "knee_L", "ankle_L",
                 "hip_R_pitch", "hip_R_roll", "hip_R_yaw", "knee_R", "ankle_R"],
    },
}


def main():
    os.makedirs(DATA, exist_ok=True)
    full = build_rig()
    out = {"FD-R3-FULL": full}
    for rid, v in VARIANTS.items():
        names = [j["name"] for j in joint_table() if j["name"] not in set(v["drop"])]
        rig, missing = trim(names, rid, v["name"], v["note"])
        rig["removed_joints"] = missing
        out[rid] = rig
    for rid, rig in out.items():
        p = os.path.join(DATA, "rig_%s.json" % rid)
        with open(p, "w", encoding="utf-8") as fh:
            json.dump(rig, fh, ensure_ascii=False, indent=1)
        print("wrote %-28s  %2d actuators" % (p, rig["actuator_count"]))
    variants = {
        "schema": "fd.variants/1",
        "full": "FD-R3-FULL",
        "variants": [
            {"id": "FD-R3-FULL", "actuators": 25, "name": "Full body",
             "note": "24 手办关节 + 底座自转", "removed": []},
        ] + [
            {"id": rid, "actuators": out[rid]["actuator_count"], "name": v["name"],
             "note": v["note"], "removed": out[rid]["removed_joints"]}
            for rid, v in VARIANTS.items()
        ],
    }
    with open(os.path.join(DATA, "variants.json"), "w", encoding="utf-8") as fh:
        json.dump(variants, fh, ensure_ascii=False, indent=1)
    print("wrote variants.json")


if __name__ == "__main__":
    main()
