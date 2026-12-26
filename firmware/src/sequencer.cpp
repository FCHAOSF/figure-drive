#include "sequencer.h"

#include <math.h>
#include <string.h>

namespace {
constexpr float kPi = 3.14159265358979f;

const char *const kPresetNames[] = {"idle", "center", "sway", "dance", "greet"};

// 8 拍循环编舞（度数）。数值全部落在出厂软限位内，用户收窄软限位后仍由 Axis 再夹一次。
const float kDancePan[8] = {0.0f, 32.0f, 0.0f, -32.0f, 0.0f, 28.0f, -28.0f, 0.0f};
const float kDancePitch[8] = {8.0f, 16.0f, 8.0f, 16.0f, 26.0f, 2.0f, 12.0f, 8.0f};

// 6 拍一次性打招呼：抬起 → 三次点头 → 回中
const float kGreetPan[6] = {0.0f, 0.0f, 18.0f, -18.0f, 0.0f, 0.0f};
const float kGreetPitch[6] = {0.0f, GREET_PITCH_UP, GREET_PITCH_DOWN, GREET_PITCH_UP, GREET_PITCH_DOWN, 0.0f};

inline float lerp(float a, float b, float t) { return a + (b - a) * t; }
inline float smoothstep(float t) { return t * t * (3.0f - 2.0f * t); }

// 按拍号在关键帧表里插值，i 为当前拍，frac 为拍内进度
void sampleTable(const float *panTab, const float *pitchTab, uint8_t len, float beatIdx, float &pan, float &pitch) {
  // 先对表长取模，避免长时间运行后整数溢出导致跳帧
  float wrapped = fmodf(beatIdx, (float)len);
  if (wrapped < 0.0f) wrapped += (float)len;
  uint16_t i = (uint16_t)wrapped;
  uint16_t j = (uint16_t)(i + 1) % len;
  float s = smoothstep(wrapped - (float)i);
  pan = lerp(panTab[i], panTab[j], s);
  pitch = lerp(pitchTab[i], pitchTab[j], s);
}
}  // namespace

void Sequencer::begin(float bpm) { setBpm(bpm); }

void Sequencer::setBpm(float bpm) {
  if (isnan(bpm)) return;
  if (bpm < BPM_MIN) bpm = BPM_MIN;
  if (bpm > BPM_MAX) bpm = BPM_MAX;
  _bpm = bpm;
}

float Sequencer::beatPhase() const {
  float beat = 60.0f / _bpm;
  float p = fmodf(_t, beat) / beat;
  return (p < 0.0f) ? 0.0f : p;
}

const char *Sequencer::presetName() const {
  uint8_t i = (uint8_t)_preset;
  if (i >= (uint8_t)Preset::Count) i = 0;
  return kPresetNames[i];
}

bool Sequencer::setByName(const char *name) {
  if (!name) return false;
  for (uint8_t i = 0; i < (uint8_t)Preset::Count; i++) {
    if (strcmp(name, kPresetNames[i]) == 0) {
      setPreset((Preset)i);
      return true;
    }
  }
  return false;
}

void Sequencer::setPreset(Preset p) {
  if ((uint8_t)p >= (uint8_t)Preset::Count) p = Preset::Idle;
  if (p != _preset) _t = 0.0f;
  _preset = p;
}

void Sequencer::update(float dt, float &panOut, float &pitchOut) {
  if (dt < 0.0f) dt = 0.0f;
  if (dt > MAX_STEP_DT_S) dt = MAX_STEP_DT_S;
  _t += dt;

  const float beat = 60.0f / _bpm;
  panOut = 0.0f;
  pitchOut = 0.0f;

  switch (_preset) {
    case Preset::Center:
      break;

    case Preset::Idle: {
      // 极缓呼吸，展示用/"待机"用
      const float w = 2.0f * kPi * 0.15f;
      panOut = IDLE_PAN_AMP * sinf(w * _t);
      pitchOut = IDLE_PITCH_AMP * sinf(0.73f * w * _t + 1.0f);
      break;
    }

    case Preset::Sway: {
      // 4 拍一个 8 字：水平一圈 + 俯仰两圈
      const float w = 2.0f * kPi / (4.0f * beat);
      panOut = SWAY_PAN_AMP * sinf(w * _t);
      pitchOut = SWAY_PITCH_AMP * sinf(2.0f * w * _t);
      break;
    }

    case Preset::Dance: {
      float beatIdx = _t / beat;
      sampleTable(kDancePan, kDancePitch, 8, beatIdx, panOut, pitchOut);
      // 拍内小弹跳，让动作"踩点"
      float frac = fmodf(beatIdx, 1.0f);
      pitchOut += 3.0f * sinf(kPi * frac);
      break;
    }

    case Preset::Greet: {
      float beatIdx = _t / beat;
      if (beatIdx >= 6.0f) {
        _preset = Preset::Center;
        _t = 0.0f;
        panOut = 0.0f;
        pitchOut = 0.0f;
      } else {
        sampleTable(kGreetPan, kGreetPitch, 6, beatIdx, panOut, pitchOut);
      }
      break;
    }

    default:
      break;
  }
}
