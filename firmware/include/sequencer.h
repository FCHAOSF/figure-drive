// 节拍序列器：把 BPM 换算成两轴目标角度。只输出"角度指令"，不碰 PWM。
#pragma once

#include "config.h"

enum class Preset : uint8_t { Idle = 0, Center, Sway, Dance, Greet, Count };

class Sequencer {
 public:
  void begin(float bpm = BPM_DEFAULT);

  bool setByName(const char *name); // 未知名字返回 false，保持原状态
  void setPreset(Preset p);
  Preset preset() const { return _preset; }
  const char *presetName() const;

  void setBpm(float bpm);
  float bpm() const { return _bpm; }
  float beatPhase() const; // 0..1，网页节拍灯用

  // 输出当前目标角度；调用方负责限位（Axis::setTarget 会再夹一次）
  void update(float dt, float &panOut, float &pitchOut);
  bool active() const { return _preset != Preset::Center; }

 private:
  Preset _preset = Preset::Idle;
  float _bpm = BPM_DEFAULT;
  float _t = 0.0f;
};
