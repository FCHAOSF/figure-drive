/* FigureDrive G1-05 —— 与固件同构的两轴运动模型（浏览器与 Node 共用）
 * 常量来源：firmware/include/config.h，改动请两边同步。
 * 该文件只做纯计算，不接触 DOM，便于用 node 做回归测试。
 */
(function (global) {
  'use strict';

  const LIMITS = {
    angleMin: -90,
    angleMax: 90,
    pulseMin: 500,
    pulseMax: 2500,
    globalMaxSpeed: 120,
    globalMaxAccel: 600,
    heatTimeFull: 70,
    heatCoolTau: 90,
    heatDerateAt: 0.7,
    heatStopAt: 1.6,
    heatDerateFactor: 0.25,
    bpmMin: 40,
    bpmMax: 160,
    bpmDefault: 90,
    swayPanAmp: 25,
    swayPitchAmp: 8,
    idlePanAmp: 3,
    idlePitchAmp: 2,
    greetUp: 24,
    greetDown: 4,
    joints: [
      { name: 'pan', hardMin: -85, hardMax: 85, softMin: -60, softMax: 60, maxSpeed: 100, accel: 400, invert: false },
      { name: 'pitch', hardMin: -18, hardMax: 45, softMin: -12, softMax: 32, maxSpeed: 70, accel: 300, invert: false },
    ],
  };

  const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);

  class Axis {
    constructor(cfg) {
      this.cfg = cfg;
      this.cal = { pulseMin: LIMITS.pulseMin, pulseMax: LIMITS.pulseMax, softMin: cfg.softMin, softMax: cfg.softMax };
      this.pos = 0;
      this.target = 0;
      this.vel = 0;
      this.speedReq = cfg.maxSpeed;
      this.heat = 0;
      this.latched = false;
    }

    setCal(pulseMin, pulseMax, softMin, softMax) {
      if (pulseMin < LIMITS.pulseMin || pulseMax > LIMITS.pulseMax) return false;
      if (pulseMax - pulseMin < 300) return false;
      if (!(softMin < softMax)) return false;
      if (softMin < this.cfg.hardMin || softMax > this.cfg.hardMax) return false;
      this.cal = { pulseMin, pulseMax, softMin, softMax };
      this.target = clamp(this.target, softMin, softMax);
      this.pos = clamp(this.pos, softMin, softMax);
      return true;
    }

    speedCap() {
      let cap = Math.min(this.speedReq, this.cfg.maxSpeed, LIMITS.globalMaxSpeed);
      if (this.heat > LIMITS.heatDerateAt) cap *= LIMITS.heatDerateFactor;
      if (this.heat >= LIMITS.heatStopAt) cap = 0;
      return cap;
    }

    setTarget(deg, speed) {
      if (!Number.isFinite(deg)) return;
      const s = Number.isFinite(speed) && speed > 0 ? speed : this.cfg.maxSpeed;
      this.target = clamp(clamp(deg, this.cal.softMin, this.cal.softMax), this.cfg.hardMin, this.cfg.hardMax);
      this.speedReq = clamp(s, 1, LIMITS.globalMaxSpeed);
    }

    hold() {
      this.target = this.pos;
      this.vel = 0;
    }

    latch() {
      this.latched = true;
      this.hold();
    }

    clearLatch() {
      this.latched = false;
    }

    update(dt) {
      if (!(dt > 0)) return;
      dt = Math.min(dt, 0.05);

      const load = Math.min(1, Math.abs(this.vel) / this.cfg.maxSpeed);
      this.heat += (load * dt) / LIMITS.heatTimeFull;
      this.heat -= (this.heat * dt) / LIMITS.heatCoolTau;
      this.heat = Math.max(0, Math.min(2.5, this.heat));

      if (this.latched) {
        this.vel = 0;
        this.target = this.pos;
        return;
      }
      if (this.heat >= LIMITS.heatStopAt) {
        this.hold();
        return;
      }

      const accel = Math.min(this.cfg.accel, LIMITS.globalMaxAccel);
      const err = this.target - this.pos;
      if (Math.abs(err) < 0.02) {
        this.pos = this.target;
        this.vel = 0;
        return;
      }

      const brake = Math.sqrt(2 * accel * Math.abs(err));
      let want = Math.min(this.speedCap(), brake);
      if (err < 0) want = -want;

      const dv = accel * dt;
      this.vel += clamp(want - this.vel, -dv, dv);

      const step = this.vel * dt;
      if (Math.abs(step) >= Math.abs(err)) {
        this.pos = this.target;
        this.vel = 0;
      } else {
        this.pos += step;
      }
      this.pos = clamp(this.pos, this.cal.softMin, this.cal.softMax);
    }

    moving() {
      return Math.abs(this.target - this.pos) > 0.15;
    }

    pulseUs() {
      const a = this.cfg.invert ? -this.pos : this.pos;
      const t = (a - LIMITS.angleMin) / (LIMITS.angleMax - LIMITS.angleMin);
      const us = this.cal.pulseMin + t * (this.cal.pulseMax - this.cal.pulseMin);
      return clamp(us, LIMITS.pulseMin, LIMITS.pulseMax);
    }
  }

  const DANCE_PAN = [0, 32, 0, -32, 0, 28, -28, 0];
  const DANCE_PITCH = [8, 16, 8, 16, 26, 2, 12, 8];
  const GREET_PAN = [0, 0, 18, -18, 0, 0];
  const GREET_PITCH = [0, LIMITS.greetUp, LIMITS.greetDown, LIMITS.greetUp, LIMITS.greetDown, 0];
  const PRESETS = ['idle', 'center', 'sway', 'dance', 'greet'];
  const smoothstep = (t) => t * t * (3 - 2 * t);
  const lerp = (a, b, t) => a + (b - a) * t;

  function sampleTable(panTab, pitchTab, beatIdx) {
    const len = panTab.length;
    let wrapped = beatIdx % len;
    if (wrapped < 0) wrapped += len;
    const i = Math.floor(wrapped);
    const j = (i + 1) % len;
    const s = smoothstep(wrapped - i);
    return [lerp(panTab[i], panTab[j], s), lerp(pitchTab[i], pitchTab[j], s)];
  }

  class Sequencer {
    constructor(bpm) {
      this.preset = 'idle';
      this.bpm = bpm || LIMITS.bpmDefault;
      this.t = 0;
    }

    setPreset(p) {
      if (PRESETS.indexOf(p) < 0) return false;
      if (p !== this.preset) this.t = 0;
      this.preset = p;
      return true;
    }

    setBpm(v) {
      if (!Number.isFinite(v)) return;
      this.bpm = clamp(v, LIMITS.bpmMin, LIMITS.bpmMax);
    }

    beatPhase() {
      const beat = 60 / this.bpm;
      const phase = ((this.t % beat) + beat) % beat;
      return phase / beat;
    }

    update(dt) {
      dt = Math.min(Math.max(dt, 0), 0.05);
      this.t += dt;
      const beat = 60 / this.bpm;
      const TAU = Math.PI * 2;
      switch (this.preset) {
        case 'center':
          return [0, 0];
        case 'idle': {
          const w = TAU * 0.15;
          return [LIMITS.idlePanAmp * Math.sin(w * this.t), LIMITS.idlePitchAmp * Math.sin(0.73 * w * this.t + 1)];
        }
        case 'sway': {
          const w = TAU / (4 * beat);
          return [LIMITS.swayPanAmp * Math.sin(w * this.t), LIMITS.swayPitchAmp * Math.sin(2 * w * this.t)];
        }
        case 'dance': {
          const bi = this.t / beat;
          const [p, q] = sampleTable(DANCE_PAN, DANCE_PITCH, bi);
          const frac = bi % 1;
          return [p, q + 3 * Math.sin(Math.PI * frac)];
        }
        case 'greet': {
          const bi = this.t / beat;
          if (bi >= 6) {
            this.preset = 'center';
            this.t = 0;
            return [0, 0];
          }
          return sampleTable(GREET_PAN, GREET_PITCH, bi);
        }
        default:
          return [0, 0];
      }
    }
  }

  const FD = { LIMITS, Axis, Sequencer, PRESETS, clamp };
  if (typeof module !== 'undefined' && module.exports) module.exports = FD;
  global.FDMotion = FD;
})(typeof window !== 'undefined' ? window : globalThis);
