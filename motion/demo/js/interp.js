/* interp.js —— 与固件同构的播放逻辑：表采样 + 编排切换 + 交叉淡入。
 * 独立成模块是为了能被 Node 直接 require，用来和 Python 参考实现做交叉校验
 * （tools/crosscheck_interp.py + tools/crosscheck_interp.mjs）。 */
(function (root, factory) {
  const api = factory();
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  if (root) root.FDInterp = api;
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  const CROSSFADE_BEATS = 0.5;

  function clamp(v, a, b) { return v < a ? a : v > b ? b : v; }
  function smootherstep(u) { u = clamp(u, 0, 1); return u * u * u * (u * (u * 6 - 15) + 10); }
  function lerp(a, b, u) { return a + (b - a) * u; }

  /** 单轴表采样：表长 = beats*rate+1，末点=首点，循环取模。 */
  function sampleAxis(table, ratePerBeat, beats, beatLocal) {
    let b = beatLocal % beats;
    if (b < 0) b += beats;
    const n = table.length;
    let i = Math.floor(b * ratePerBeat);
    if (i > n - 2) i = n - 2;
    if (i < 0) i = 0;
    const f = b * ratePerBeat - i;
    return table[i] * (1 - f) + table[i + 1] * f;
  }

  /** 采样一条动作：返回 {yaw, pitch}。 */
  function sampleMotion(motion, beatLocal) {
    const r = motion.rate_per_beat;
    const beats = motion.beats;
    return {
      yaw: sampleAxis(motion.tables.yaw, r, beats, beatLocal),
      pitch: sampleAxis(motion.tables.pitch, r, beats, beatLocal),
    };
  }

  function createPlayer(data) {
    const idx = new Map();
    for (const m of data.motions) idx.set(m.preset + '@' + m.profile, m);
    const choreo = data.choreography;
    const bpb = choreo.beats_per_bar || 4;
    const cues = [...choreo.cues].sort((a, b) => a.start_bar - b.start_bar);

    const st = {
      profile: data.profiles.default_profile,
      mode: 'show',
      auditionPreset: null,
      auditionStartBeat: 0,
      cueIndex: -1,
      switchBeat: -99,
      from: null,
      lastSample: null,
    };

    const motionFor = (presetId, profileId) => idx.get(presetId + '@' + profileId) || null;

    function cueAtBar(bar) {
      for (const c of cues) if (bar >= c.start_bar && bar <= c.end_bar) return c;
      return cues[cues.length - 1] || null;
    }

    function resolveCue(c) {
      const m0 = motionFor(c.motion, st.profile);
      if (m0) return { motion: m0, presetId: c.motion, fellBack: false };
      if (c.fallback) {
        const m1 = motionFor(c.fallback, st.profile);
        if (m1) return { motion: m1, presetId: c.fallback, fellBack: true };
      }
      const m2 = motionFor(c.motion, data.profiles.default_profile);
      return { motion: m2, presetId: c.motion, fellBack: true };
    }

    function setProfile(id) { st.profile = id; st.cueIndex = -1; st.from = null; }
    function setShow() { st.mode = 'show'; st.cueIndex = -1; st.from = null; }
    function setAudition(presetId, beatPos) {
      st.mode = 'audition';
      st.auditionPreset = presetId;
      st.auditionStartBeat = beatPos;
      st.from = null;
    }

    /** beatPos：以拍为单位的全局位置（可含小数）。每帧调用一次。 */
    function update(beatPos) {
      let out;
      if (st.mode === 'audition') {
        const m = motionFor(st.auditionPreset, st.profile) ||
          motionFor(st.auditionPreset, data.profiles.default_profile);
        const s = sampleMotion(m, beatPos - st.auditionStartBeat);
        out = {
          yaw: s.yaw, pitch: s.pitch, motion: m, presetId: m.preset, fellBack: false,
          bar: Math.floor(beatPos / bpb) + 1, beatInBar: beatPos % bpb,
          blend: 1, cueLabel: '手动试演', local: beatPos - st.auditionStartBeat,
        };
      } else {
        const bar = Math.floor(beatPos / bpb) + 1;
        const cue = cueAtBar(bar);
        const ci = cues.indexOf(cue);
        if (ci !== st.cueIndex) {
          st.from = st.lastSample ? { yaw: st.lastSample.yaw, pitch: st.lastSample.pitch } : null;
          st.switchBeat = beatPos;
          st.cueIndex = ci;
        }
        const res = resolveCue(cue);
        const m = res.motion;
        const elapsed = beatPos - (cue.start_bar - 1) * bpb;
        // loop:false 的一次性动作（收势）不循环，走完停在末帧
        const local = m.loop === false ? Math.min(elapsed, m.beats) : elapsed;
        const now = sampleMotion(m, local);

        let sample = now, blend = 1;
        const e = beatPos - st.switchBeat;
        if (st.from && e >= 0 && e < CROSSFADE_BEATS) {
          blend = smootherstep(e / CROSSFADE_BEATS);
          sample = { yaw: lerp(st.from.yaw, now.yaw, blend), pitch: lerp(st.from.pitch, now.pitch, blend) };
        }
        out = {
          yaw: sample.yaw, pitch: sample.pitch, motion: m, presetId: res.presetId,
          fellBack: res.fellBack, bar, beatInBar: beatPos % bpb, blend, local,
          cueLabel: `${cue.start_bar}-${cue.end_bar} 小节`,
        };
      }
      st.lastSample = { yaw: out.yaw, pitch: out.pitch };
      return out;
    }

    return {
      state: st, cues, update, setProfile, setShow, setAudition, motionFor,
      get profile() { return st.profile; },
      get mode() { return st.mode; },
    };
  }

  return { sampleAxis, sampleMotion, createPlayer, smootherstep, lerp, CROSSFADE_BEATS };
});
