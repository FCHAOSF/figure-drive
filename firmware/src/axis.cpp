#include "axis.h"

namespace {
inline float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}
inline float mapf(float x, float inLo, float inHi, float outLo, float outHi) {
  if (inHi == inLo) return outLo;
  return outLo + (x - inLo) * (outHi - outLo) / (inHi - inLo);
}
}  // namespace

void Axis::begin(const JointCfg &cfg) {
  _cfg = &cfg;
  _cal.pulseMinUs = cfg.pulseMinUs;
  _cal.pulseMaxUs = cfg.pulseMaxUs;
  _cal.softMin = cfg.softMin;
  _cal.softMax = cfg.softMax;
  _speedReq = cfg.maxSpeedDegS;

  pinMode(cfg.pin, OUTPUT);
  ledcSetup(cfg.ledcCh, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS);
  ledcAttachPin(cfg.pin, cfg.ledcCh);

  _pos = 0.0f;  // 上电位置未知，按"在标定中点"处理；真正的回零由上层慢速执行
  _target = 0.0f;
  _vel = 0.0f;
  writePulse();
}

bool Axis::applyCal(uint16_t pulseMinUs, uint16_t pulseMaxUs, float softMin, float softMax) {
  // 脉冲必须落在全局硬窗口内，且保持正向跨度 ≥ 300us（±90° 至少 300us 行程）
  if (pulseMinUs < SERVO_PULSE_MIN_US || pulseMaxUs > SERVO_PULSE_MAX_US) return false;
  if (pulseMaxUs - pulseMinUs < 300) return false;
  // 软限位必须落在机械硬限位内，且区间非空
  if (softMin >= softMax) return false;
  if (softMin < _cfg->hardMin || softMax > _cfg->hardMax) return false;

  _cal.pulseMinUs = pulseMinUs;
  _cal.pulseMaxUs = pulseMaxUs;
  _cal.softMin = softMin;
  _cal.softMax = softMax;
  _target = clampf(_target, softMin, softMax);
  _pos = clampf(_pos, softMin, softMax);
  writePulse();
  return true;
}

void Axis::restoreDefaultCal() {
  applyCal(_cfg->pulseMinUs, _cfg->pulseMaxUs, _cfg->softMin, _cfg->softMax);
}

float Axis::effectiveSpeedCap() const {
  float cap = _speedReq;
  if (cap > _cfg->maxSpeedDegS) cap = _cfg->maxSpeedDegS;
  if (cap > GLOBAL_MAX_SPEED_DEG_S) cap = GLOBAL_MAX_SPEED_DEG_S;
  if (_heat > HEAT_DERATE_AT) cap *= HEAT_DERATE_FACTOR;
  if (_heat >= HEAT_STOP_AT) cap = 0.0f;
  return cap;
}

void Axis::setTarget(float deg, float speedDegS) {
  if (isnan(deg)) return;
  // 双重限幅：先夹到软限位，再夹到机械硬限位（软限位已被校验在硬限位内，这里只是保险）
  deg = clampf(deg, _cal.softMin, _cal.softMax);
  deg = clampf(deg, _cfg->hardMin, _cfg->hardMax);

  if (isnan(speedDegS) || speedDegS <= 0.0f) speedDegS = _cfg->maxSpeedDegS;
  speedDegS = clampf(speedDegS, 1.0f, GLOBAL_MAX_SPEED_DEG_S);

  _target = deg;
  _speedReq = speedDegS;
}

void Axis::update(float dt) {
  if (dt <= 0.0f) return;
  if (dt > MAX_STEP_DT_S) dt = MAX_STEP_DT_S;

  // 热模型更新：以"相对转速 × 时间"累计，静置按指数冷却
  float load = fabsf(_vel) / _cfg->maxSpeedDegS;
  if (load > 1.0f) load = 1.0f;
  _heat += load * dt / HEAT_TIME_FULL_S;
  _heat -= _heat * dt / HEAT_COOL_TAU_S;
  if (_heat < 0.0f) _heat = 0.0f;
  if (_heat > 2.5f) _heat = 2.5f;

  if (_latched) {  // 急停：锁死位置，不再响应目标
    _vel = 0.0f;
    _target = _pos;
    return;
  }
  if (overheated()) {  // 过热：只允许保持
    hold();
    return;
  }

  float accel = _cfg->accelDegS2;
  if (accel > GLOBAL_MAX_ACCEL_DEG_S2) accel = GLOBAL_MAX_ACCEL_DEG_S2;

  float err = _target - _pos;
  if (fabsf(err) < 0.02f) {
    _pos = _target;
    _vel = 0.0f;
    writePulse();
    return;
  }

  // 梯形速度规划：巡航速度受限于速度上限，接近目标时按 sqrt(2*a*s) 减速
  float cap = effectiveSpeedCap();
  float brake = sqrtf(2.0f * accel * fabsf(err));
  float vWant = fminf(cap, brake);
  if (err < 0.0f) vWant = -vWant;

  float dv = accel * dt;
  _vel += clampf(vWant - _vel, -dv, dv);

  float step = _vel * dt;
  if (fabsf(step) >= fabsf(err)) {
    _pos = _target;
    _vel = 0.0f;
  } else {
    _pos += step;
  }

  // 位置永远不越界（软限位，且软限位已保证在硬限位内）
  _pos = clampf(_pos, _cal.softMin, _cal.softMax);
  writePulse();
}

void Axis::writePulse() {
  float a = _pos;
  if (_cfg->invert) a = -a;
  float us = mapf(a, ANGLE_MIN, ANGLE_MAX, (float)_cal.pulseMinUs, (float)_cal.pulseMaxUs);
  us = clampf(us, SERVO_PULSE_MIN_US, SERVO_PULSE_MAX_US);
  _pulseUs = (uint16_t)(us + 0.5f);

  const float periodUs = 1000000.0f / (float)SERVO_PWM_FREQ_HZ;
  uint32_t maxDuty = (1u << SERVO_PWM_RES_BITS) - 1u;
  uint32_t duty = (uint32_t)((us / periodUs) * (float)maxDuty + 0.5f);
  if (duty > maxDuty) duty = maxDuty;
  ledcWrite(_cfg->ledcCh, duty);
}
