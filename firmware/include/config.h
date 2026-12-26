// FigureDrive G1-05 —— 集中硬件与安全参数
// 原则：所有硬件相关数值只出现在本文件，业务逻辑不得写死引脚、脉冲端点和限位。
#pragma once

#include <Arduino.h>

#define FD_FW_VERSION "0.5.0"

// ===================== 1. 主控与引脚（ESP32-C3 SuperMini） =====================
// C3 的 strapping 脚（GPIO2/8/9）一律不接负载，避免上电进不了正常启动。
#define PIN_SERVO_PAN 3    // 水平旋转舵机信号（MG90S）
#define PIN_SERVO_PITCH 4  // 俯仰舵机信号（MG996R）
#define PIN_ESTOP_BTN 10   // 板外急停按钮，另一端接 GND，内部上拉，低电平触发
#define PIN_STATUS_LED 255 // 255 = 不使用（板载 LED 在 GPIO8，属 strapping，不占用）

#define USE_ESTOP_BTN 1 // 1 = 启用物理急停按钮；0 = 只用网页急停

// ===================== 2. 舵机 PWM =====================
#define SERVO_PWM_FREQ_HZ 50
#define SERVO_PWM_RES_BITS 16
#define SERVO_PULSE_MIN_US 500  // 全局硬脉冲下限，任何标定都不能越界
#define SERVO_PULSE_MAX_US 2500 // 全局硬脉冲上限
#define LEDC_CH_PAN 0
#define LEDC_CH_PITCH 1

// 角度域固定 -90..+90，标定只改脉冲端点。这样上位机/网页/固件的角度语义永远一致。
#define ANGLE_MIN (-90.0f)
#define ANGLE_MAX (90.0f)

// ===================== 3. 关节参数模型 =====================
// hard* = 机械硬限位，软件永远不可越过（结构装配保证不会撞壳）
// soft* = 出厂软限位，用户可在网页上收窄，但会被夹在 hard* 之内
struct JointCfg {
  const char *name;
  uint8_t ledcCh;
  uint8_t pin;
  uint16_t pulseMinUs; // 角度 -90° 对应的脉冲（默认值，可标定）
  uint16_t pulseMaxUs; // 角度 +90° 对应的脉冲（默认值，可标定）
  float hardMin;
  float hardMax;
  float softMin;
  float softMax;
  float maxSpeedDegS; // 单关节速度上限
  float accelDegS2;   // 单关节加速度上限（防冲击、防堵转尖峰）
  bool invert;        // 装配方向相反时置 true
};

static const JointCfg JOINT_CFG[2] = {
    // 下标 0：水平旋转。MG90S 1.8kg·cm，负载绕轴力臂很短
    {"pan", LEDC_CH_PAN, PIN_SERVO_PAN, 500, 2500, -85.0f, 85.0f, -60.0f, 60.0f, 100.0f, 400.0f, false},
    // 下标 1：俯仰。MG996R 9.4kg·cm@4.8V，负责托住 1/10 手办
    {"pitch", LEDC_CH_PITCH, PIN_SERVO_PITCH, 500, 2500, -18.0f, 45.0f, -12.0f, 32.0f, 70.0f, 300.0f, false},
};

// ===================== 4. 全局安全上限（不可被接口覆盖） =====================
#define GLOBAL_MAX_SPEED_DEG_S 120.0f   // 任何关节的速度天花板
#define GLOBAL_MAX_ACCEL_DEG_S2 600.0f  // 任何关节的加速度天花板
#define MAX_STEP_DT_S 0.05f             // 单次积分步长上限，防卡顿导致跳变
#define CMD_MIN_INTERVAL_MS 20          // 指令最小间隔，防刷接口
#define FOLLOW_TIMEOUT_MS 1500          // 跟随模式下上位机断流则自动停住

// 软件热累积模型：PWM 舵机没有电流反馈，用"运动量×时间"估算发热并降速/停机，
// 配合硬件保险丝与降压模块限流，构成两级保护。
#define HEAT_TIME_FULL_S 70.0f  // 全程满速运动约 70s 把热度推到 1.0
#define HEAT_COOL_TAU_S 90.0f   // 静置冷却时间常数
#define HEAT_DERATE_AT 0.70f    // 超过该热度开始降速
#define HEAT_STOP_AT 1.60f      // 超过该热度禁止继续运动（只允许保持）
#define HEAT_DERATE_FACTOR 0.25f

// ===================== 5. 节拍与预设 =====================
#define BPM_MIN 40.0f
#define BPM_MAX 160.0f
#define BPM_DEFAULT 90.0f

#define SWAY_PAN_AMP 25.0f
#define SWAY_PITCH_AMP 8.0f
#define IDLE_PAN_AMP 3.0f
#define IDLE_PITCH_AMP 2.0f
#define GREET_PITCH_UP 24.0f
#define GREET_PITCH_DOWN 4.0f

// ===================== 6. 网络 =====================
// FD_STA_SSID 留空 = 纯 AP 模式（出厂状态，最稳，现场不用路由器）
#define FD_STA_SSID ""
#define FD_STA_PASS ""
#define FD_AP_SSID "FigureDrive-05"
#define FD_AP_PASS "figure005" // WPA2 至少 8 位
#define FD_HOSTNAME "figuredrive"
#define FD_STA_TIMEOUT_MS 8000

// ===================== 7. 回零 =====================
// 无位置传感器：回零 = 以低速把两轴送到 0°（标定中点），并等待到位。
#define HOME_SPEED_DEG_S 25.0f
#define HOME_DELAY_MS 600       // 上电后等舵机上电稳定再动
#define HOME_TIMEOUT_MS 12000   // 回零超时 → 报警，不允许进入运行
