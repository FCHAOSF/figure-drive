// 单关节抽象：标定、限位、限速、限加速、热保护、急停锁存
#pragma once

#include "config.h"

struct AxisCal {
  uint16_t pulseMinUs;
  uint16_t pulseMaxUs;
  float softMin;
  float softMax;
};

class Axis {
 public:
  void begin(const JointCfg &cfg);

  // ---- 标定 ----
  const AxisCal &cal() const { return _cal; }
  bool applyCal(uint16_t pulseMinUs, uint16_t pulseMaxUs, float softMin, float softMax);
  void restoreDefaultCal();

  // ---- 运动指令 ----
  void setTarget(float deg, float speedDegS); // 角度限幅 + 速度限幅
  void setTarget(float deg) { setTarget(deg, _cfg->maxSpeedDegS); }
  void hold() { _target = _pos; _vel = 0.0f; }
  void setCalibrationMode(bool on) { _calibMode = on; }

  // ---- 急停 ----
  void latchStop() {
    _latched = true;
    hold();
  }
  void clearLatch() { _latched = false; }
  bool latched() const { return _latched; }

  // ---- 周期更新 ----
  void update(float dt);

  // ---- 观测 ----
  const JointCfg &cfg() const { return *_cfg; }
  const char *name() const { return _cfg->name; }
  float pos() const { return _pos; }
  float target() const { return _target; }
  float vel() const { return _vel; }
  bool moving() const { return fabsf(_target - _pos) > 0.15f; }
  float heat() const { return _heat; }
  bool overheated() const { return _heat >= HEAT_STOP_AT; }
  float effectiveSpeedCap() const;
  uint16_t pulseUs() const { return _pulseUs; }

 private:
  void writePulse();

  const JointCfg *_cfg = nullptr;
  AxisCal _cal = {500, 2500, -60.0f, 60.0f};
  float _pos = 0.0f;
  float _target = 0.0f;
  float _vel = 0.0f;
  float _speedReq = 0.0f;
  float _heat = 0.0f;
  uint16_t _pulseUs = 1500;
  bool _latched = false;
  bool _calibMode = false;
};
