/* app.js —— 演示主程序：音频时钟 -> 节拍位置 -> 两轴角度 -> 场景渲染 + HUD。
 * 数据全部来自 data_bundle.js（由 tools/build_demo_data.py 生成，源是 motion/config 与 build/）。 */
(function () {
  'use strict';

  const D = window.FD_DATA;
  const { camera, createScene, render } = window.FD3D;
  const { buildRig } = window.FDRig;
  const IP = window.FDInterp;

  const $ = (id) => document.getElementById(id);

  // ---------------------------------------------------------------- 状态
  const beatmap = D.beatmap;
  const BPM = beatmap.bpm;
  const BEAT_S = 60 / BPM;
  const BARS = beatmap.bars;
  const BEATS_PER_BAR = beatmap.beats_per_bar;

  const axesById = Object.fromEntries(D.axes.axes.map((a) => [a.id, a]));
  const profilesById = Object.fromEntries(D.profiles.profiles.map((p) => [p.id, p]));
  const posesById = Object.fromEntries(D.poses.poses.map((p) => [p.id, p]));

  const player = IP.createPlayer({
    motions: D.motions,
    profiles: D.profiles,
    choreography: D.choreography,
  });

  const presetMeta = new Map();
  for (const m of D.motions) {
    if (!presetMeta.has(m.preset)) {
      presetMeta.set(m.preset, {
        id: m.preset, name: m.name, name_en: m.name_en, category: m.category,
        intent: m.intent, note: m.audition_note, bars: m.bars,
        energy: m.energy, pose: m.figure_pose,
        profiles: new Set(), fit: {},
      });
    }
    const pm = presetMeta.get(m.preset);
    pm.profiles.add(m.profile);
    pm.fit[m.profile] = Math.min(...Object.values(m.fit_gain || { 1: 1 }));
  }

  const state = {
    playing: false,
    muted: false,
    beatPos: 0,
    profile: D.profiles.default_profile,
    compliance: true,
    envelope: false,
    leanX: 0,
    prev: null,
    lastMotion: null,
    lastLocal: 0,
    lastBeatIdx: -1,
    ledUntil: 0,
    ledDown: false,
  };

  // ---------------------------------------------------------------- 音频时钟
  const clock = {
    ctx: null, buf: null, src: null, gain: null, startedAt: 0, offset: 0, ok: false,
    async init() {
      const bytes = Uint8Array.from(atob(D.audio.data), (c) => c.charCodeAt(0));
      this.ctx = new (window.AudioContext || window.webkitAudioContext)();
      this.buf = await this.ctx.decodeAudioData(bytes.buffer);
      this.gain = this.ctx.createGain();
      this.gain.gain.value = 0.85;
      this.gain.connect(this.ctx.destination);
      this.ok = true;
    },
    get duration() { return this.buf ? this.buf.duration : 60; },
    get t() {
      if (!this.ok) return this.offset;
      if (this.ctx.state !== 'running' || !this.src) return this.offset;
      const t = this.ctx.currentTime - this.startedAt;
      return Math.min(t, this.buf.duration);
    },
    play(from) {
      if (!this.ok) return;
      this.ctx.resume();
      this.stopSrc();
      this.offset = from ?? this.offset;
      if (this.offset >= this.buf.duration - 0.02) this.offset = 0;
      const s = this.ctx.createBufferSource();
      s.buffer = this.buf;
      s.connect(this.gain);
      s.start(0, this.offset);
      this.src = s;
      this.startedAt = this.ctx.currentTime - this.offset;
    },
    pause() {
      this.offset = this.t;
      this.stopSrc();
    },
    stopSrc() {
      if (this.src) { try { this.src.stop(); } catch (e) { /* 已停止 */ } this.src = null; }
    },
    seek(t) {
      this.offset = Math.max(0, Math.min(t, this.duration - 0.05));
      if (state.playing) this.play(this.offset);
    },
    setMuted(m) { if (this.gain) this.gain.gain.value = m ? 0 : 0.85; },
  };

  // ---------------------------------------------------------------- 相机
  const cam = { az: 0.26, elev: 0.19, dist: 0.58, target: [0, 0.01, 0.126] };

  function cameraNow() {
    const eye = [
      cam.target[0] + cam.dist * Math.cos(cam.elev) * Math.sin(cam.az),
      cam.target[1] - cam.dist * Math.cos(cam.elev) * Math.cos(cam.az),
      cam.target[2] + cam.dist * Math.sin(cam.elev),
    ];
    return camera(eye, cam.target, 34);
  }

  // ---------------------------------------------------------------- 画布
  const stage = $('stage');
  const ctx2d = stage.getContext('2d');
  const tl = $('timeline');
  const tlCtx = tl.getContext('2d');
  const plot = $('plot');
  const plotCtx = plot.getContext('2d');

  function fitCanvas(cv, c) {
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const r = cv.getBoundingClientRect();
    const w = Math.max(1, Math.round(r.width * dpr));
    const h = Math.max(1, Math.round(r.height * dpr));
    if (cv.width !== w || cv.height !== h) { cv.width = w; cv.height = h; }
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { w: r.width, h: r.height };
  }

  // ---------------------------------------------------------------- 交互：拖动 / 缩放
  (function bindStage() {
    let dragging = false, lx = 0, ly = 0;
    stage.addEventListener('pointerdown', (e) => { dragging = true; lx = e.clientX; ly = e.clientY; stage.setPointerCapture(e.pointerId); });
    stage.addEventListener('pointerup', (e) => { dragging = false; try { stage.releasePointerCapture(e.pointerId); } catch (err) { } });
    stage.addEventListener('pointermove', (e) => {
      if (!dragging) return;
      cam.az -= (e.clientX - lx) * 0.006;
      cam.elev = Math.max(0.04, Math.min(1.15, cam.elev + (e.clientY - ly) * 0.004));
      lx = e.clientX; ly = e.clientY;
    });
    stage.addEventListener('wheel', (e) => {
      e.preventDefault();
      cam.dist = Math.max(0.30, Math.min(1.4, cam.dist * (1 + Math.sign(e.deltaY) * 0.07)));
    }, { passive: false });
  })();

  // ---------------------------------------------------------------- 主循环
  let lastFrameT = performance.now();

  function frame(now) {
    const dt = Math.min(0.05, (now - lastFrameT) / 1000);
    lastFrameT = now;

    if (state.playing) {
      if (clock.ok) {
        state.beatPos = (clock.t - beatmap.offset_s) / BEAT_S;
        if (clock.t >= clock.duration - 0.03) { state.beatPos = 0; clock.play(0); }
      } else {
        // 音频不可用时自由走时（只影响演示，不影响动作数据）
        state.beatPos += dt / BEAT_S;
      }
    }

    const s = player.update(state.beatPos);

    // 被动惯性：由俯仰角加速度驱动的二阶响应（只影响手办上身，示意其机械柔性）
    let leanTarget = 0;
    if (state.compliance && state.prev) {
      const pitchVel = (s.pitch - state.prev.pitch) / dt;      // deg/s
      const prevVel = state.prev.pitchVel || 0;
      const acc = (pitchVel - prevVel) / dt;                    // deg/s²
      leanTarget = Math.max(-0.06, Math.min(0.06, -acc * 0.000055));
      state.leanX = state.leanX + (leanTarget - state.leanX) * Math.min(1, dt * 14);
      state.prev.pitchVel = pitchVel;
    } else {
      state.leanX *= 0.9;
    }
    state.prev = { pitch: s.pitch, pitchVel: state.prev ? state.prev.pitchVel : 0 };

    drawStage(s);
    updateHud(s);
    drawTimeline();
    state.lastMotion = s.motion;
    state.lastLocal = s.local;
    drawPlot();

    requestAnimationFrame(frame);
  }

  function drawStage(s) {
    const { w, h } = fitCanvas(stage, ctx2d);
    const prof = profilesById[state.profile];
    const pose = posesById[s.motion.figure_pose] || posesById[D.poses.default];

    const scene = createScene();
    buildRig(scene, {
      yawDeg: s.yaw, pitchDeg: s.pitch,
      H: prof.height_mm / 1000,
      pose, profile: prof,
      leanX: state.leanX,
      showEnvelope: state.envelope,
    });
    const c = cameraNow();
    ctx2d.save();
    render(ctx2d, scene, c, w, h);
    ctx2d.restore();
  }

  // ---------------------------------------------------------------- HUD
  let hudCache = {};
  function updateHud(s) {
    const prof = profilesById[state.profile];
    const fit = Math.min(...Object.values(s.motion.fit_gain || { 1: 1 }));

    if (hudCache.preset !== s.presetId || hudCache.profile !== state.profile) {
      hudCache.preset = s.presetId;
      hudCache.profile = state.profile;
      const meta = presetMeta.get(s.presetId);
      $('pName').textContent = meta ? meta.name : s.presetId;
      $('pCat').textContent = meta ? meta.category : '';
      $('pIntent').textContent = meta ? meta.intent : '';
      $('pBars').textContent = `${s.motion.bars} 小节`;
      $('pEnergy').textContent = (s.motion.energy * 100).toFixed(0);
      $('pPose').textContent = (posesById[s.motion.figure_pose] || {}).label || s.motion.figure_pose;
      $('pFit').textContent = `${(fit * 100).toFixed(0)}%`;
      const warn = [];
      if (s.fellBack) warn.push(`该手办未登记此动作，已按编排替换为 ${s.presetId}。`);
      if (fit < 0.99) warn.push(`触到限位/限速/限加速度，幅度自动缩到 ${(fit * 100).toFixed(0)}%（保形降幅，不削波）。`);
      if (s.motion.audition_note) warn.push(s.motion.audition_note);
      const el = $('pWarn');
      el.hidden = warn.length === 0;
      el.textContent = warn.join(' ');
      $('cueName').textContent = meta ? `${meta.name} · ${s.motion.name_en}` : s.motion.name;
      $('cueNote').textContent = `${s.cueLabel} · ${s.motion.bars} 小节循环`;
    }

    $('hudBpm').innerHTML = `${BPM.toFixed(1)}<small>BPM</small>`;
    const bar = Math.floor(state.beatPos / BEATS_PER_BAR) + 1;
    const beatIn = state.beatPos % BEATS_PER_BAR;
    $('hudBar').textContent = String(Math.max(1, Math.min(BARS, bar)));
    $('hudBeat').textContent = (beatIn + 1).toFixed(2);

    // 轴读数
    const limY = Math.min(prof.limits.yaw_deg, axesById.yaw.range_deg[1]);
    const limP = Math.min(prof.limits.pitch_deg, axesById.pitch.range_deg[1]);
    $('valYaw').textContent = `${s.yaw >= 0 ? '+' : ''}${s.yaw.toFixed(1)}°`;
    $('valPitch').textContent = `${s.pitch >= 0 ? '+' : ''}${s.pitch.toFixed(1)}°`;
    const setBar = (el, v, lim) => {
      const frac = Math.max(-1, Math.min(1, v / lim));
      const w = Math.abs(frac) * 50;
      el.style.width = `${w}%`;
      el.style.left = frac >= 0 ? '50%' : `${50 - w}%`;
    };
    setBar($('barYaw'), s.yaw, limY);
    setBar($('barPitch'), s.pitch, limP);
    $('limYaw').textContent = `限位 ±${limY}°`;
    $('limPitch').textContent = `限位 -${Math.abs(prof.limits.pitch_deg)}°..+${limP}°`;
    $('pulseYaw').textContent = `${pulse(axesById.yaw, s.yaw)} µs`;
    $('pulsePitch').textContent = `${pulse(axesById.pitch, s.pitch)} µs`;

    // 速度：由表内 0.06 拍差分估算（仅显示用）
    if (s.local !== undefined) {
      const d = 0.06;
      const a = IP.sampleMotion(s.motion, s.local);
      const b = IP.sampleMotion(s.motion, s.local + d);
      const vy = (b.yaw - a.yaw) / (d * BEAT_S);
      const vp = (b.pitch - a.pitch) / (d * BEAT_S);
      $('speedRow').textContent =
        `vel  yaw ${Math.abs(vy).toFixed(0)}°/s (≤${axesById.yaw.max_vel_deg_s})   pitch ${Math.abs(vp).toFixed(0)}°/s (≤${axesById.pitch.max_vel_deg_s})`;
    }

    // 节拍灯
    const bi = Math.floor(state.beatPos);
    if (bi !== state.lastBeatIdx) {
      state.lastBeatIdx = bi;
      state.ledDown = ((bi % BEATS_PER_BAR) + BEATS_PER_BAR) % BEATS_PER_BAR === 0;
      state.ledUntil = performance.now() + (state.ledDown ? 130 : 85);
    }
    const led = $('led');
    const on = performance.now() < state.ledUntil;
    led.className = `led${on ? (state.ledDown ? ' down' : ' hit') : ''}`;
  }

  function pulse(axis, deg) {
    const sv = axis.servo;
    const v = deg * sv.mech_ratio * (sv.invert ? -1 : 1);
    return Math.round(1500 + v / sv.angle_per_us);
  }

  // ---------------------------------------------------------------- 时间轴
  function drawTimeline() {
    const { w, h } = fitCanvas(tl, tlCtx);
    const bars = BARS;
    const bw = w / bars;
    tlCtx.clearRect(0, 0, w, h);

    const catColor = {
      idle: '#4a5c74', groove: '#3f7fa8', pose: '#8a6fb0',
      accent: '#c8752f', transition: '#5b8a63',
    };
    const secColor = 'rgba(255,255,255,0.035)';

    // 段落带
    for (const sec of D.choreography.sections) {
      const x = (sec.bars[0] - 1) * bw;
      tlCtx.fillStyle = secColor;
      tlCtx.fillRect(x, 0, (sec.bars[1] - sec.bars[0] + 1) * bw, h);
      tlCtx.fillStyle = '#5b6675';
      tlCtx.font = '10px system-ui, sans-serif';
      tlCtx.fillText(sec.label, x + 4, 12);
    }

    // 小节线
    for (let b = 0; b <= bars; b++) {
      tlCtx.strokeStyle = b % 4 === 0 ? 'rgba(255,255,255,0.10)' : 'rgba(255,255,255,0.045)';
      tlCtx.beginPath();
      tlCtx.moveTo(b * bw, 0);
      tlCtx.lineTo(b * bw, h);
      tlCtx.stroke();
    }

    // 动作块
    for (const c of D.choreography.cues) {
      const x = (c.start_bar - 1) * bw;
      const wid = (c.end_bar - c.start_bar + 1) * bw;
      const meta = presetMeta.get(c.motion);
      const supported = meta && meta.profiles.has(state.profile);
      tlCtx.fillStyle = supported ? (catColor[meta.category] || '#46607a') : 'rgba(120,120,120,0.25)';
      tlCtx.globalAlpha = supported ? 0.34 : 0.2;
      tlCtx.fillRect(x + 1, 22, wid - 2, h - 34);
      tlCtx.globalAlpha = 1;
      if (supported) {
        tlCtx.strokeStyle = 'rgba(255,255,255,0.13)';
        tlCtx.strokeRect(x + 1.5, 22.5, wid - 3, h - 35);
      }
      tlCtx.fillStyle = supported ? '#d5deea' : '#7d8794';
      tlCtx.font = '10.5px system-ui, sans-serif';
      const label = meta ? meta.name : c.motion;
      if (tlCtx.measureText(label).width < wid - 6) tlCtx.fillText(label, x + 4, 40);
    }

    // 播放头 + 拍点
    const x = (state.beatPos / BEATS_PER_BAR) * bw;
    tlCtx.strokeStyle = '#e88e4a';
    tlCtx.lineWidth = 1.6;
    tlCtx.beginPath();
    tlCtx.moveTo(x, 0);
    tlCtx.lineTo(x, h);
    tlCtx.stroke();
    tlCtx.fillStyle = '#e88e4a';
    tlCtx.beginPath();
    tlCtx.moveTo(x - 4, 0); tlCtx.lineTo(x + 4, 0); tlCtx.lineTo(x, 6);
    tlCtx.closePath(); tlCtx.fill();
  }

  tl.addEventListener('click', (e) => {
    const r = tl.getBoundingClientRect();
    const frac = (e.clientX - r.left) / r.width;
    const beat = Math.max(0, frac * BARS * BEATS_PER_BAR);
    state.beatPos = beat;
    if (clock.ok) clock.seek(beat * BEAT_S);
  });

  // ---------------------------------------------------------------- 轨迹图
  // 画的是「当前动作整段的形状」，而不是历史记录：
  // 暂停时也能看出这条动作的轮廓，评审更关心形状而不是滚动条。
  function drawPlot() {
    const { w, h } = fitCanvas(plot, plotCtx);
    plotCtx.clearRect(0, 0, w, h);
    const prof = profilesById[state.profile];
    const limY = Math.min(prof.limits.yaw_deg, axesById.yaw.range_deg[1]);
    const limP = Math.min(prof.limits.pitch_deg, axesById.pitch.range_deg[1]);
    const m = state.lastMotion;
    if (!m) return;

    const beats = m.beats;
    const x0 = 26, pad = 8;
    const X = (b) => x0 + (b / beats) * (w - x0 - pad);
    const Y = (v, lim) => h / 2 - (v / lim) * (h / 2 - 14);

    plotCtx.strokeStyle = 'rgba(255,255,255,0.075)';
    plotCtx.beginPath(); plotCtx.moveTo(0, h / 2); plotCtx.lineTo(w, h / 2); plotCtx.stroke();

    const dashed = (lim, color) => {
      plotCtx.setLineDash([3, 4]);
      plotCtx.strokeStyle = color;
      plotCtx.beginPath();
      plotCtx.moveTo(x0, Y(lim, lim)); plotCtx.lineTo(w - pad, Y(lim, lim));
      plotCtx.moveTo(x0, Y(-lim, lim)); plotCtx.lineTo(w - pad, Y(-lim, lim));
      plotCtx.stroke();
      plotCtx.setLineDash([]);
    };
    dashed(limY, 'rgba(232,142,74,0.28)');
    dashed(limP, 'rgba(90,169,230,0.28)');

    // 小节分隔
    for (let b = 0; b <= beats; b += BEATS_PER_BAR) {
      plotCtx.strokeStyle = 'rgba(255,255,255,0.06)';
      plotCtx.beginPath(); plotCtx.moveTo(X(b), 6); plotCtx.lineTo(X(b), h - 6); plotCtx.stroke();
    }

    const trace = (key, lim, color) => {
      plotCtx.strokeStyle = color;
      plotCtx.lineWidth = 1.7;
      plotCtx.beginPath();
      const N = 240;
      for (let i = 0; i <= N; i++) {
        const b = (i / N) * beats;
        const v = IP.sampleMotion(m, b)[key];
        const px = X(b), py = Y(v, lim);
        if (i === 0) plotCtx.moveTo(px, py); else plotCtx.lineTo(px, py);
      }
      plotCtx.stroke();
    };
    trace('yaw', limY, '#e88e4a');
    trace('pitch', limP, '#5aa9e6');

    // 当前位置标记
    const local = m.loop === false
      ? Math.min(state.lastLocal || 0, beats)
      : ((state.lastLocal || 0) % beats + beats) % beats;
    const cur = IP.sampleMotion(m, local);
    const px = X(local);
    plotCtx.strokeStyle = 'rgba(255,255,255,0.5)';
    plotCtx.lineWidth = 1;
    plotCtx.beginPath(); plotCtx.moveTo(px, 4); plotCtx.lineTo(px, h - 4); plotCtx.stroke();
    for (const [key, lim, color] of [['yaw', limY, '#e88e4a'], ['pitch', limP, '#5aa9e6']]) {
      plotCtx.fillStyle = color;
      plotCtx.beginPath();
      plotCtx.arc(px, Y(cur[key], lim), 2.8, 0, Math.PI * 2);
      plotCtx.fill();
    }

    plotCtx.fillStyle = '#66738a';
    plotCtx.font = '9.5px system-ui, sans-serif';
    plotCtx.fillText(`${beats} 拍`, w - pad - 30, h - 4);
    plotCtx.fillText(`±${limY}°`, 3, 12);
    plotCtx.fillText(`±${limP}°`, 3, h - 5);
  }

  // ---------------------------------------------------------------- 动作库
  function buildPresetList() {
    const host = $('presetList');
    host.innerHTML = '';
    for (const [id, m] of presetMeta) {
      const sup = m.profiles.has(state.profile);
      const btn = document.createElement('button');
      btn.className = `p-item${sup ? '' : ' unsup'}`;
      btn.dataset.preset = id;
      btn.innerHTML = `<span class="nm">${m.name}</span>
        <span class="mt">${m.category} · ${m.bars} 小节${sup ? '' : ' · 未登记该手办'}</span>`;
      btn.addEventListener('click', () => {
        player.setAudition(id, state.beatPos);
        if (!state.playing) togglePlay();
        refreshActive();
      });
      host.appendChild(btn);
    }
    refreshActive();
  }

  function refreshActive() {
    const active = player.mode === 'audition' ? player.state.auditionPreset : null;
    for (const btn of $('presetList').children) {
      btn.classList.toggle('active', btn.dataset.preset === active);
    }
    $('btnShow').style.opacity = player.mode === 'audition' ? '1' : '0.45';
  }

  // ---------------------------------------------------------------- 控件
  function togglePlay() {
    state.playing = !state.playing;
    $('btnPlay').textContent = state.playing ? '暂停' : '▶ 播放';
    if (state.playing) {
      if (clock.ok) clock.play(state.beatPos * BEAT_S);
    } else if (clock.ok) {
      clock.pause();
    }
  }

  $('btnPlay').addEventListener('click', togglePlay);
  $('btnRestart').addEventListener('click', () => {
    state.beatPos = 0;
    player.setShow();
    refreshActive();
    if (clock.ok) clock.seek(0);
  });
  $('btnShow').addEventListener('click', () => { player.setShow(); refreshActive(); });
  $('btnMute').addEventListener('click', () => {
    state.muted = !state.muted;
    clock.setMuted(state.muted);
    $('btnMute').textContent = state.muted ? '静音' : '有声';
  });

  const sel = $('selProfile');
  for (const p of D.profiles.profiles) {
    const o = document.createElement('option');
    o.value = p.id;
    o.textContent = `${p.label}（${p.height_mm}mm / ${p.mass_g}g）`;
    sel.appendChild(o);
  }
  sel.value = state.profile;
  sel.addEventListener('change', () => {
    state.profile = sel.value;
    player.setProfile(sel.value);
    hudCache = {};
    buildPresetList();
  });

  $('chkCompliance').addEventListener('change', (e) => { state.compliance = e.target.checked; });
  $('chkEnvelope').addEventListener('change', (e) => { state.envelope = e.target.checked; });

  window.addEventListener('keydown', (e) => {
    if (e.code === 'Space') { e.preventDefault(); togglePlay(); }
    if (e.code === 'ArrowRight') { state.beatPos += 1; clock.seek(state.beatPos * BEAT_S); }
    if (e.code === 'ArrowLeft') { state.beatPos = Math.max(0, state.beatPos - 1); clock.seek(state.beatPos * BEAT_S); }
  });

  // ---------------------------------------------------------------- 启动
  // 深链：?beat=40&preset=p06_figure8&profile=fig_1_10&autoplay=1
  // 评审可以直接把某一个小节 / 某一个动作发给别人看。
  (function applyQuery() {
    const q = new URLSearchParams(location.search);
    if (q.has('profile') && profilesById[q.get('profile')]) {
      state.profile = q.get('profile');
      player.setProfile(state.profile);
      sel.value = state.profile;
    }
    if (q.has('beat')) {
      const b = parseFloat(q.get('beat'));
      if (isFinite(b)) state.beatPos = Math.max(0, b);
    }
    if (q.has('preset')) player.setAudition(q.get('preset'), state.beatPos);
    if (q.get('autoplay') === '1') {
      state.playing = true;
      $('btnPlay').textContent = '暂停';
    }
  })();

  buildPresetList();

  // 先跑渲染循环：音频解码是异步的（甚至可能失败），不能让它卡住首帧
  requestAnimationFrame(frame);

  clock.init().then(() => {
    $('hudBpm').title = `音频 ${clock.duration.toFixed(1)}s`;
    if (state.playing) clock.play(state.beatPos * BEAT_S);
  }).catch((err) => {
    console.error('音频解码失败', err);
    $('cueNote').textContent = '音频不可用：以 BPM 自由走时';
  });
})();
