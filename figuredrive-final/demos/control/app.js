/* FigureDrive R3 · 全身控制版演示
 * 结构：① 数学/FK（与 Python fd3_core 同一套公式） ② CoM/支撑/裕度 ③ 相机与绘制
 *       ④ 交互（拖关节 / 转视角） ⑤ UI（姿态 / 舞蹈 / 安全 / 接口）
 */
'use strict';
const FD = window.FD;
const D2R = Math.PI / 180;
const C = {
  torso: '#4b6491', arm: '#5f88bd', leg: '#b57f6b', head: '#e0b53a',
  com: '#d1495b', hull: 'rgba(102,161,130,.28)', hullLine: '#66a182',
  plat: '#8894a3', col: '#6b705c', ghost: '#39485c'
};

/* ------------------------------------------------------------------ 数学 */
const I3 = [1, 0, 0, 0, 1, 0, 0, 0, 1];
function rx(a) { a *= D2R; const c = Math.cos(a), s = Math.sin(a); return [1, 0, 0, 0, c, -s, 0, s, c]; }
function ry(a) { a *= D2R; const c = Math.cos(a), s = Math.sin(a); return [c, 0, s, 0, 1, 0, -s, 0, c]; }
function rz(a) { a *= D2R; const c = Math.cos(a), s = Math.sin(a); return [c, -s, 0, s, c, 0, 0, 0, 1]; }
function mm(a, b) {
  const o = new Array(9);
  for (let i = 0; i < 3; i++)for (let j = 0; j < 3; j++)
    o[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j];
  return o;
}
function mv(m, v) {
  return [m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
          m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
          m[6] * v[0] + m[7] * v[1] + m[8] * v[2]];
}
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const norm = a => Math.hypot(a[0], a[1], a[2]);
const clamp = (x, lo, hi) => x < lo ? lo : (x > hi ? hi : x);

/* ------------------------------------------------------------- 关节与 FK */
const J = {};           // name -> 关节元数据
FD.joints.forEach(j => J[j.n] = j);
const ORDER = FD.order;
const HOME = {};
ORDER.forEach(n => HOME[n] = J[n].home);

function fk(p) {
  const f = FD.fig;
  const g = n => (p[n] !== undefined ? p[n] : (HOME[n] || 0));
  const Rw = mm(rz(g('waist_yaw')), rx(-g('waist_pitch')));
  const neck = mv(Rw, [0, 0, f.torso_h_mm]);
  const Rh = mm(mm(Rw, rz(g('head_yaw'))), rx(-g('head_pitch')));
  const head_c = add(neck, mv(Rh, [0, 0, f.neck_h_mm]));
  const k = {
    pelvis: [0, 0, 0], neck, head_c,
    head_top: add(head_c, mv(Rh, [0, 0, f.head_r_mm])),
    head_r: f.head_r_mm, torso_r: f.torso_r_mm
  };
  [['L', -1], ['R', 1]].forEach(([s, sg]) => {
    const pre = 'sh_' + s;
    const S = add(neck, mv(Rw, [sg * f.shoulder_offset_mm, 0, -f.shoulder_drop_mm]));
    const Rsh = mm(mm(mm(Rw, rz(g(pre + '_yaw'))), rx(g(pre + '_pitch'))), ry(g(pre + '_roll')));
    const E = add(S, mv(Rsh, [0, 0, -f.upper_arm_mm]));
    const Rf = mm(Rsh, rx(g('elbow_' + s)));
    const W = add(E, mv(Rf, [0, 0, -f.fore_arm_mm]));
    const Rh2 = mm(Rf, rx(g('wrist_' + s)));
    const H = add(W, mv(Rh2, [0, 0, -f.hand_len_mm]));
    k['S_' + s] = S; k['E_' + s] = E; k['W_' + s] = W; k['H_' + s] = H;

    const hip = [sg * f.hip_offset_x_mm, 0, f.hip_z_mm];
    const Rleg = mm(mm(rz(g('hip_' + s + '_yaw')), rx(g('hip_' + s + '_pitch'))),
                    ry(g('hip_' + s + '_roll')));
    const K = add(hip, mv(Rleg, [0, 0, -f.thigh_mm]));
    const Rshin = mm(Rleg, rx(-g('knee_' + s)));
    const A = add(K, mv(Rshin, [0, 0, -f.shank_mm]));
    const Rf2 = mm(Rshin, rx(g('ankle_' + s)));
    const toe = add(A, mv(Rf2, [0, f.foot_len_mm, -f.ankle_h_mm]));
    const heel = add(A, mv(Rf2, [0, -f.heel_back_mm, -f.ankle_h_mm]));
    const sole = [];
    [-f.foot_w_mm / 2, f.foot_w_mm / 2].forEach(hw => {
      [-f.heel_back_mm, f.foot_len_mm].forEach(yy => {
        sole.push(add(A, mv(Rf2, [hw, yy, -f.ankle_h_mm])));
      });
    });
    k['hip_' + s] = hip; k['K_' + s] = K; k['A_' + s] = A;
    k['toe_' + s] = toe; k['heel_' + s] = heel; k['sole_' + s] = sole;
  });
  // 脚踩台面：按最低脚底反解骨盆高度
  const z0 = -f.pelvis_to_platform_mm;
  let minz = 1e9;
  ['L', 'R'].forEach(s => k['sole_' + s].forEach(q => minz = Math.min(minz, q[2])));
  const dz = z0 - minz;
  if (Math.abs(dz) > 1e-9) {
    for (const key in k) {
      const v = k[key];
      if (Array.isArray(v) && v.length === 3 && typeof v[0] === 'number') k[key] = [v[0], v[1], v[2] + dz];
      else if (Array.isArray(v) && v.length && Array.isArray(v[0]))
        k[key] = v.map(q => [q[0], q[1], q[2] + dz]);
    }
  }
  k.dz = dz;
  const by = g('base_yaw');
  k.base_yaw = by;
  if (Math.abs(by) > 1e-9) {
    const Rb = rz(by);
    for (const key in k) {
      const v = k[key];
      if (Array.isArray(v) && v.length === 3 && typeof v[0] === 'number') k[key] = mv(Rb, v);
      else if (Array.isArray(v) && v.length && Array.isArray(v[0])) k[key] = v.map(q => mv(Rb, q));
    }
  }
  return k;
}

/* ------------------------------------------------- CoM / 支撑多边形 / 裕度 */
function com(k) {
  const pts = [], ws = [];
  const put = (p, w) => { pts.push(p); ws.push(w); };
  put(k.head_c, 0.080);
  put(mul(add(k.pelvis, k.neck), 0.5), 0.364);
  put(k.pelvis, 0.100);
  ['L', 'R'].forEach(s => {
    put(mul(add(k['S_' + s], k['E_' + s]), 0.5), 0.028);
    put(mul(add(k['E_' + s], k['W_' + s]), 0.5), 0.022);
    put(k['H_' + s], 0.006);
    put(mul(add(k['hip_' + s], k['K_' + s]), 0.5), 0.095);
    put(mul(add(k['K_' + s], k['A_' + s]), 0.5), 0.060);
    put(mul(add(k['A_' + s], k['toe_' + s]), 0.5), 0.017);
  });
  const s = ws.reduce((a, b) => a + b, 0);
  const c = [0, 0, 0];
  for (let i = 0; i < pts.length; i++) for (let j = 0; j < 3; j++) c[j] += pts[i][j] * ws[i];
  return mul(c, 1 / s);
}
function hull2(pts) {
  const ps = pts.map(p => [p[0], p[1]]).sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lo = [], up = [];
  for (const p of ps) {
    while (lo.length >= 2 && cross(lo[lo.length - 2], lo[lo.length - 1], p) <= 0) lo.pop();
    lo.push(p);
  }
  for (let i = ps.length - 1; i >= 0; i--) {
    const p = ps[i];
    while (up.length >= 2 && cross(up[up.length - 2], up[up.length - 1], p) <= 0) up.pop();
    up.push(p);
  }
  return lo.slice(0, -1).concat(up.slice(0, -1));
}
function polyDist(p, poly) {
  if (poly.length < 3) return -9999;
  let inside = true, best = 1e9;
  for (let i = 0; i < poly.length; i++) {
    const a = poly[i], b = poly[(i + 1) % poly.length];
    const cr = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
    if (cr < 0) inside = false;
    const ab = [b[0] - a[0], b[1] - a[1]], ap = [p[0] - a[0], p[1] - a[1]];
    const t = clamp((ap[0] * ab[0] + ap[1] * ab[1]) / (ab[0] * ab[0] + ab[1] * ab[1] || 1e-9), 0, 1);
    best = Math.min(best, Math.hypot(ap[0] - ab[0] * t, ap[1] - ab[1] * t));
  }
  return inside ? best : -best;
}
function support(k) {
  const z0 = -FD.fig.pelvis_to_platform_mm;
  const contact = [], feet = {};
  ['L', 'R'].forEach(s => {
    const sole = k['sole_' + s];
    const touch = sole.filter(q => q[2] <= z0 + 2.0);
    const heel = Math.min(sole[0][2], sole[2][2]) - z0;
    feet[s] = { touch: touch.length, heel: heel };
    touch.forEach(q => contact.push(q));
  });
  const hull = hull2(contact);
  return { contact, hull, feet, n: contact.length };
}
function stability(k) {
  const c = com(k);
  const sup = support(k);
  const margin = polyDist([c[0], c[1]], sup.hull);
  return {
    com: c, margin, hull: sup.hull, contact: sup.contact, n: sup.n,
    comH: c[2] - (-FD.fig.pelvis_to_platform_mm),
    heel: Math.max(sup.feet.L.heel, sup.feet.R.heel),
    pelvisH: k.pelvis[2] - (-FD.fig.pelvis_to_platform_mm)
  };
}

/* ------------------------------------------------------------------ 相机 */
const cam = { az: -52 * D2R, el: 14 * D2R, zoom: 1.0 };
const cv = document.getElementById('cv');
const ctx = cv.getContext('2d');
let W = 0, H = 0, SCALE = 1, CX = 0, CY = 0;

function resize() {
  const r = cv.parentElement.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  W = r.width; H = r.height;
  cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  SCALE = Math.min(W / 330, H / 300) * cam.zoom;
  CX = W / 2; CY = H * 0.58;
  draw();
}
function prj(p) {
  const ca = Math.cos(cam.az), sa = Math.sin(cam.az);
  const x = p[0] * ca + p[1] * sa;
  const y = -p[0] * sa + p[1] * ca;
  const ce = Math.cos(cam.el), se = Math.sin(cam.el);
  const y2 = y * ce - p[2] * se;
  const z2 = y * se + p[2] * ce;
  return { x: CX + x * SCALE, y: CY - z2 * SCALE, d: y2 };
}

/* ------------------------------------------------------------------ 状态 */
let mode = 'pose';
let curPose = Object.assign({}, HOME);
let poseIdx = 0;
let manual = false;
let playing = false;
let tDance = 0;           // ms
let lastTs = 0;
let hoverKey = null, dragKey = null;
const shown = { ghost: true };

/* ------------------------------------------------------------------ 绘制 */
function line(a, b, color, w) {
  const A = prj(a), B = prj(b);
  return { t: 'l', A, B, color, w, d: (A.d + B.d) / 2 };
}
function dot(p, color, r) {
  const P = prj(p);
  return { t: 'd', P, color, r, d: P.d };
}
function buildItems(k, st, showMarkers) {
  const it = [];
  const f = FD.fig;
  // 台面
  const z0 = -f.pelvis_to_platform_mm;
  const ring = (r, z, color, w, dash) => {
    const pts = [];
    for (let i = 0; i <= 64; i++) {
      const t = i / 64 * Math.PI * 2;
      pts.push([r * Math.cos(t), r * Math.sin(t), z]);
    }
    let dsum = 0;
    const P = pts.map(p => { const q = prj(p); dsum += q.d; return q; });
    it.push({ t: 'p', P, color, w, dash, d: dsum / pts.length });
  };
  ring(f.platform_r_mm, z0, C.plat, 1.1);
  ring(f.platform_r_mm - f.platform_rim_mm, z0 + f.platform_rim_mm, C.plat, 0.8);
  // 背后立柱（平移后的圆）
  const colx = 0, coly = f.column_y_mm, cr = f.column_r_mm;
  const ringAt = (cx, cy, r, z, color, w) => {
    const pts = [];
    for (let i = 0; i <= 40; i++) {
      const t = i / 40 * Math.PI * 2;
      pts.push([cx + r * Math.cos(t), cy + r * Math.sin(t), z]);
    }
    let dsum = 0;
    const P = pts.map(p => { const q = prj(p); dsum += q.d; return q; });
    it.push({ t: 'p', P, color, w, d: dsum / pts.length });
  };
  ringAt(colx, coly, cr, z0, C.col, 0.9);
  ringAt(colx, coly, cr, z0 + 70, C.col, 0.9);
  for (let i = 0; i < 6; i++) {
    const t = i / 6 * Math.PI * 2;
    it.push(line([colx + cr * Math.cos(t), coly + cr * Math.sin(t), z0],
                 [colx + cr * Math.cos(t), coly + cr * Math.sin(t), z0 + 70], C.col, 0.7));
  }
  // 支撑多边形
  if (st.hull.length >= 3) {
    let dsum = 0;
    const P = st.hull.map(q => { const r = prj([q[0], q[1], z0 + 0.6]); dsum += r.d; return r; });
    it.push({ t: 'p', P, color: C.hullLine, fill: C.hull, w: 1.3, close: true, d: dsum / P.length - 0.5 });
  }
  // 骨骼
  const seg = (a, b, c, w) => it.push(line(a, b, c, w));
  seg(k.pelvis, k.neck, C.torso, 7.5);
  seg(k.neck, k.head_c, C.head, 4.0);
  ['L', 'R'].forEach(s => {
    seg(k.neck, k['S_' + s], C.arm, 4.2);
    seg(k['S_' + s], k['E_' + s], C.arm, 5.4);
    seg(k['E_' + s], k['W_' + s], C.arm, 4.4);
    seg(k['W_' + s], k['H_' + s], C.arm, 3.2);
    seg(k['hip_' + s], k['K_' + s], C.leg, 6.0);
    seg(k['K_' + s], k['A_' + s], C.leg, 5.0);
    seg(k['heel_' + s], k['toe_' + s], C.leg, 3.6);
    seg(k['A_' + s], k['toe_' + s], C.leg, 3.6);
    it.push(dot(k['A_' + s], C.leg, 2.6));
    it.push(dot(k['H_' + s], C.arm, 3.0));
  });
  // 头
  it.push({ t: 'd', P: prj(k.head_c), color: C.head, r: k.head_r * SCALE * 0.62, d: prj(k.head_c).d });
  it.push(dot(k.head_top, C.head, 1.6));
  it.push(dot(k.pelvis, C.torso, 4.0));
  // CoM
  it.push(dot(st.com, C.com, 5.5));
  const A = prj(st.com), B = prj([st.com[0], st.com[1], z0]);
  it.push({ t: 'l', A, B, color: 'rgba(209,73,91,.55)', w: 1.0, dash: [3, 3], d: Math.min(A.d, B.d) - 0.2 });
  it.push(dot([st.com[0], st.com[1], z0], C.com, 3.4));
  // 关节标记
  if (showMarkers) {
    markers(k).forEach(m => {
      const P = prj(m.p);
      const on = (dragKey === m.n || hoverKey === m.n);
      it.push({ t: 'm', P, n: m.n, on, d: P.d - 1.0 });
    });
  }
  return it;
}

function markers(k) {
  const f = FD.fig, z0 = -f.pelvis_to_platform_mm;
  const ms = [];
  const put = (n, p) => { if (J[n]) ms.push({ n, p }); };
  put('head_yaw', k.head_c); put('head_pitch', k.head_top);
  put('waist_yaw', mul(add(k.pelvis, k.neck), 0.62));
  put('waist_pitch', k.neck);
  ['L', 'R'].forEach(s => {
    put('sh_' + s + '_pitch', k['S_' + s]);
    put('sh_' + s + '_roll', mul(add(k['S_' + s], k['E_' + s]), 0.5));
    put('sh_' + s + '_yaw', k['S_' + s]);
    put('elbow_' + s, k['E_' + s]);
    put('wrist_' + s, k['W_' + s]);
    put('hip_' + s + '_pitch', k['hip_' + s]);
    put('hip_' + s + '_roll', mul(add(k['hip_' + s], k['K_' + s]), 0.45));
    put('hip_' + s + '_yaw', k['hip_' + s]);
    put('knee_' + s, k['K_' + s]);
    put('ankle_' + s, k['A_' + s]);
  });
  put('base_yaw', [f.platform_r_mm - 14, 0, z0]);
  // 同名锚点的多个关节（肩/髋）沿切向错开，便于点选
  const byAnchor = {};
  ms.forEach(m => {
    const key = m.p.map(v => v.toFixed(1)).join(',');
    (byAnchor[key] = byAnchor[key] || []).push(m);
  });
  Object.values(byAnchor).forEach(arr => {
    if (arr.length < 2) return;
    arr.forEach((m, i) => {
      const off = (i - (arr.length - 1) / 2) * 7;
      m.p = [m.p[0] + off, m.p[1], m.p[2] + off * 0.35];
    });
  });
  return ms;
}

let lastItems = [];
function draw() {
  if (!W) return;
  const k = currentFK();
  const st = stability(k);
  const items = buildItems(k, st, true);
  lastItems = items.filter(x => x.t === 'm');
  ctx.clearRect(0, 0, W, H);
  // 地面光晕
  const g = ctx.createRadialGradient(CX, CY + 40, 10, CX, CY + 40, Math.max(W, H) * 0.55);
  g.addColorStop(0, 'rgba(42,157,143,.10)'); g.addColorStop(1, 'rgba(0,0,0,0)');
  ctx.fillStyle = g; ctx.fillRect(0, 0, W, H);

  items.sort((a, b) => a.d - b.d);
  for (const o of items) {
    if (o.t === 'l') {
      ctx.strokeStyle = o.color; ctx.lineWidth = o.w; ctx.lineCap = 'round';
      ctx.setLineDash(o.dash || []);
      ctx.beginPath(); ctx.moveTo(o.A.x, o.A.y); ctx.lineTo(o.B.x, o.B.y); ctx.stroke();
      ctx.setLineDash([]);
    } else if (o.t === 'p') {
      ctx.beginPath();
      o.P.forEach((q, i) => i ? ctx.lineTo(q.x, q.y) : ctx.moveTo(q.x, q.y));
      if (o.close) ctx.closePath();
      if (o.fill) { ctx.fillStyle = o.fill; ctx.fill(); }
      ctx.strokeStyle = o.color; ctx.lineWidth = o.w; ctx.stroke();
    } else if (o.t === 'd') {
      ctx.beginPath(); ctx.arc(o.P.x, o.P.y, o.r, 0, 7); ctx.fillStyle = o.color; ctx.fill();
    } else if (o.t === 'm') {
      const r = o.on ? 7 : 4.5;
      ctx.beginPath(); ctx.arc(o.P.x, o.P.y, r, 0, 7);
      ctx.fillStyle = o.on ? 'rgba(42,157,143,.9)' : 'rgba(230,237,243,.22)';
      ctx.fill();
      ctx.strokeStyle = o.on ? '#eafffb' : 'rgba(230,237,243,.5)';
      ctx.lineWidth = 1; ctx.stroke();
    }
  }
  updateStrip(k, st);
}

/* ------------------------------------------------------------ 当前姿态 */
function currentFK() {
  if (mode === 'dance') return fk(dancePose(tDance));
  return fk(curPose);
}
function dancePose(t) {
  const d = FD.dance, i = clamp(Math.floor(t / (1000 / d.fps)), 0, d.n - 1);
  const p = {};
  ORDER.forEach(n => p[n] = d.tracks[n][i]);
  return p;
}
function danceIdx(t) {
  const d = FD.dance;
  return clamp(Math.floor(t / (1000 / d.fps)), 0, d.n - 1);
}

function updateStrip(k, st) {
  const p = mode === 'dance' ? dancePose(tDance) : curPose;
  document.getElementById('sMargin').textContent =
    st.margin < -999 ? '退化(线接触)' : st.margin.toFixed(1) + ' mm';
  document.getElementById('sCom').textContent =
    st.com[0].toFixed(1) + ', ' + st.com[1].toFixed(1) + ' mm';
  document.getElementById('sPelvis').textContent = st.pelvisH.toFixed(1) + ' mm';
  document.getElementById('sContact').textContent = st.n + ' / 8';
  document.getElementById('sTurn').textContent =
    (p.waist_yaw || 0).toFixed(0) + '° / ' + (p.base_yaw || 0).toFixed(0) + '°';
}

/* ---------------------------------------------------------------- 交互 */
function hitMarker(ev) {
  const r = cv.getBoundingClientRect();
  const x = ev.clientX - r.left, y = ev.clientY - r.top;
  hitXY = { x, y };
  let best = null, bd = 14;
  lastItems.forEach(m => {
    const d = Math.hypot(m.P.x - x, m.P.y - y);
    if (d < bd) { bd = d; best = m.n; }
  });
  return best;
}
let orbit = null, hitXY = null, dragLast = null;
cv.addEventListener('pointerdown', ev => {
  const n = hitMarker(ev);
  if (n && ev.button === 0) {
    dragKey = n; dragLast = { x: ev.clientX, y: ev.clientY };
    cv.setPointerCapture(ev.pointerId);
    if (mode === 'dance') {                       // 从舞蹈切到手动：冻结当前帧
      curPose = dancePose(tDance); setMode('manual');
    } else if (mode === 'pose') setMode('manual');
    return;
  }
  orbit = { x: ev.clientX, y: ev.clientY };
  cv.setPointerCapture(ev.pointerId);
});
cv.addEventListener('pointermove', ev => {
  if (dragKey) {
    const j = J[dragKey];
    const dx = ev.clientX - dragLast.x, dy = ev.clientY - dragLast.y;
    dragLast = { x: ev.clientX, y: ev.clientY };
    const axis = j.axis;
    const delta = (axis === 'x' ? -dy : dx) * 0.65;
    curPose[dragKey] = clamp((curPose[dragKey] || 0) + delta, j.lo, j.hi);
    syncSliders();
    draw(); refreshPoseInfo();
    return;
  }
  if (orbit) {
    cam.az -= (ev.clientX - orbit.x) * 0.008;
    cam.el = clamp(cam.el + (ev.clientY - orbit.y) * 0.005, -0.1, 1.15);
    orbit = { x: ev.clientX, y: ev.clientY };
    draw();
    return;
  }
  const n = hitMarker(ev);
  if (n !== hoverKey) { hoverKey = n; cv.style.cursor = n ? 'grab' : 'default'; draw(); }
});
cv.addEventListener('pointerup', () => { dragKey = null; orbit = null; dragLast = null; });
cv.addEventListener('contextmenu', e => e.preventDefault());
cv.addEventListener('wheel', ev => {
  ev.preventDefault();
  cam.zoom = clamp(cam.zoom * (ev.deltaY > 0 ? 0.94 : 1.06), 0.6, 2.2);
  resize();
}, { passive: false });

/* ---------------------------------------------------------------- 模式 */
function setMode(m) {
  mode = m;
  const b = document.getElementById('modeBadge');
  b.className = 'badge' + (m === 'dance' ? ' dance' : (m === 'manual' ? ' manual' : ''));
  b.textContent = m === 'dance' ? '舞蹈' : (m === 'manual' ? '手动' : '姿态');
  document.getElementById('hudPose').textContent =
    m === 'dance' ? '30 s 全身舞蹈' : (m === 'manual' ? '手动关节调节' : 'P01 静止站立');
}

function applyPose(i) {
  poseIdx = i;
  const p = FD.poses[i];
  curPose = Object.assign({}, HOME, p.joints);
  setMode('pose');
  document.getElementById('hudPose').textContent = p.id + ' ' + p.name;
  document.getElementById('hudSub').textContent =
    p.expect.note + ' · 裕度 ' + (p.metrics.stability_margin_mm < -999 ? '退化' : p.metrics.stability_margin_mm) + ' mm';
  document.querySelectorAll('#poseGrid button').forEach((b, k) => b.classList.toggle('on', k === i));
  syncSliders(); refreshPoseInfo(); draw();
}

function refreshPoseInfo() {
  const el = document.getElementById('poseInfo');
  if (mode === 'dance') {
    el.innerHTML = '<span class="ok">播放中</span>：目标轨迹来自 100 Hz 仿真（演示 50 Hz 抽样）。' +
      '<br>拖动任意关节可切到手动。';
    return;
  }
  if (mode === 'manual') {
    const k = fk(curPose), st = stability(k);
    const bad = [];
    ORDER.forEach(n => {
      const v = curPose[n] || 0, j = J[n];
      if (v < j.lo - 1e-6 || v > j.hi + 1e-6) bad.push(n + ' 超硬限位 ' + v.toFixed(1) + '°');
      else if (v < j.slo - 1e-6 || v > j.shi + 1e-6) bad.push(n + ' 进软限位 ' + v.toFixed(1) + '°');
    });
    el.innerHTML = '<b>手动</b> · ' + (bad.length ? '<span class="warn">' + bad.length + ' 项越界</span>' : '<span class="ok">25 轴均在限位内</span>') +
      '<br>裕度 <b>' + (st.margin < -999 ? '退化' : st.margin.toFixed(1) + ' mm') + '</b>' +
      ' · 接触 ' + st.n + '/8 · 抬跟 ' + st.heel.toFixed(1) + ' mm' +
      (bad.length ? '<ul>' + bad.slice(0, 6).map(s => '<li>' + s + '</li>').join('') + '</ul>' : '');
    return;
  }
  const p = FD.poses[poseIdx], m = p.metrics;
  const code = h => h.kind + (h.joint ? ':' + h.joint : '');
  el.innerHTML =
    '<b>' + p.id + ' ' + p.name + '</b> · ' +
    (p.result === 'PASS' ? '<span class="ok">PASS</span>' : '<span class="bad">FAIL</span>') +
    '<br><span style="color:#8b98a5">' + (p.expect.note || '') + '</span>' +
    '<br>裕度 <b>' + (m.stability_margin_mm < -999 ? '退化' : m.stability_margin_mm.toFixed(1) + ' mm') +
    '</b> · CoM (' + m.com_x_mm + ', ' + m.com_y_mm + ')' +
    '<br>手-手 ' + m.hand_gap_mm + ' · 手-头 ' + m.hand_head_mm + ' · 脚-脚 ' + m.foot_gap_mm +
    '<br>腰 ' + (p.turn.waist || 0).toFixed(0) + '° / 台 ' + (p.turn.base || 0).toFixed(0) +
    '° (' + (p.turn.turn_mode || '-') + ')' +
    (p.hard.length ? '<ul>' + p.hard.map(h => '<li class="bad">' + code(h) + ' = ' + h.value + '</li>').join('') + '</ul>' : '') +
    (p.soft.length ? '<ul>' + p.soft.slice(0, 4).map(h => '<li class="warn">软限 ' + h.joint + ' = ' + h.value + '</li>').join('') + '</ul>' : '');
}

/* ---------------------------------------------------------------- 滑块 */
function buildSliders() {
  const box = document.getElementById('sliders');
  const groups = [['头部', ['head_yaw', 'head_pitch']], ['腰', ['waist_yaw', 'waist_pitch']],
    ['左臂', ['sh_L_pitch', 'sh_L_roll', 'sh_L_yaw', 'elbow_L', 'wrist_L']],
    ['右臂', ['sh_R_pitch', 'sh_R_roll', 'sh_R_yaw', 'elbow_R', 'wrist_R']],
    ['左腿', ['hip_L_pitch', 'hip_L_roll', 'hip_L_yaw', 'knee_L', 'ankle_L']],
    ['右腿', ['hip_R_pitch', 'hip_R_roll', 'hip_R_yaw', 'knee_R', 'ankle_R']],
    ['底座', ['base_yaw']]];
  box.innerHTML = groups.map(([g, ns]) =>
    '<div class="card"><h4>' + g + '</h4>' + ns.map(n => {
      const j = J[n];
      return '<div class="sl"><label>' + n.replace(/_/g, ' ') + '</label>' +
        '<input type="range" data-j="' + n + '" min="' + j.lo + '" max="' + j.hi +
        '" step="0.5" value="' + j.home + '"><b data-v="' + n + '">' + j.home.toFixed(0) + '</b></div>';
    }).join('') + '</div>').join('');
  box.querySelectorAll('input[type=range]').forEach(inp => {
    inp.addEventListener('input', () => {
      const n = inp.dataset.j;
      if (mode === 'dance') { curPose = dancePose(tDance); setMode('manual'); }
      else if (mode === 'pose') setMode('manual');
      curPose[n] = parseFloat(inp.value);
      document.querySelector('[data-v="' + n + '"]').textContent = parseFloat(inp.value).toFixed(0);
      draw(); refreshPoseInfo();
    });
  });
}
function syncSliders() {
  document.querySelectorAll('#sliders input[type=range]').forEach(inp => {
    const n = inp.dataset.j;
    const v = (mode === 'dance' ? dancePose(tDance)[n] : curPose[n]);
    if (v === undefined) return;
    inp.value = v;
    const el = document.querySelector('[data-v="' + n + '"]');
    if (el) el.textContent = (+v).toFixed(0);
  });
}

/* ---------------------------------------------------------------- 舞蹈 */
function buildClipbar() {
  const box = document.getElementById('clipbar');
  box.innerHTML = FD.dance.windows.map((w, i) => {
    const pct = ((w.t1 - w.t0) / (FD.dance.n * 20) * 100).toFixed(2);
    return '<div style="flex:0 0 ' + pct + '%" data-i="' + i + '" title="' +
      w.clip + '">' + w.clip.replace(/_/g, ' ') + '</div>';
  }).join('');
}
function updateDanceUI() {
  const d = FD.dance, i = danceIdx(tDance);
  document.getElementById('danceTime').textContent = (tDance / 1000).toFixed(2) + ' s';
  document.getElementById('seek').value = Math.round(tDance / (d.n * 20) * 1000);
  const p = dancePose(tDance);
  const tot = d.turn.total[i], wa = d.turn.waist[i], ba = d.turn.base[i];
  const set = (id, v, cls) => {
    const el = document.getElementById(id);
    const w = Math.min(Math.abs(v) / 150, 1) * 50;
    el.style.width = w + '%';
    el.style.left = v >= 0 ? '50%' : (50 - w) + '%';
  };
  set('tbTotal', tot); set('tbWaist', wa); set('tbBase', ba);
  document.getElementById('tvTotal').textContent = tot.toFixed(0) + '°';
  document.getElementById('tvWaist').textContent = wa.toFixed(0) + '°';
  document.getElementById('tvBase').textContent = ba.toFixed(0) + '°';
  const modeNow = [...d.modes].reverse().find(m => m.t_ms <= tDance);
  document.getElementById('turnMode').textContent =
    '分配模式：' + (modeNow ? modeNow.mode : '-') +
    ' · 腰 ≤30° 全给腰，余量给台 · 台指令再过 τ=60 ms 一阶平滑';
  const w = d.windows.find(x => tDance >= x.t0 && tDance < x.t1);
  document.querySelectorAll('#clipbar div').forEach((el, k) =>
    el.classList.toggle('on', w && k === d.windows.indexOf(w)));
  const st = d.stability[i];
  document.getElementById('hudPose').textContent = '30 s 全身舞蹈';
  document.getElementById('hudSub').textContent =
    '片段 ' + (w ? w.clip : '-') + ' · 裕度 ' + st[1].toFixed(1) +
    ' mm · 腰 ' + wa.toFixed(0) + '° / 台 ' + ba.toFixed(0) + '°';
}
function buildDanceMetrics() {
  const m = FD.metrics, t = FD.tracking || {};
  const rows = [
    ['同步 p95（设计/前馈）', m.sync.design_p95 + ' ms'],
    ['同步 p95（反应式）', m.sync.naive_p95 + ' ms'],
    ['同步 p95（预测式）', m.sync.pred_p95 + ' ms'],
    ['跟踪 rms（无 FF）', (t.rms0 || 1.06) + '°'],
    ['跟踪 p95（无 FF）', (t.p95_0 || 2.2) + '°'],
    ['跟踪 rms（有 FF）', (t.rmsff || 0.53) + '°'],
    ['跟踪 p95（有 FF）', (t.p95ff || 1.18) + '°'],
    ['稳定裕度 min', m.margin_min + ' mm'],
    ['接触点 min', m.contact_min + ' / 8'],
    ['骨盆高度', m.pelvis_z_min + '…' + m.pelvis_z_max + ' mm'],
    ['限位命中', m.clamp_hits + ' 帧'],
    ['底座角速度 max', m.base_w_max + ' °/s']
  ];
  document.getElementById('danceMetrics').innerHTML = rows.map(r =>
    '<div><span>' + r[0] + '</span><b>' + r[1] + '</b></div>').join('');
}
function buildEvlog() {
  const int = FD.dance.events.map(e =>
    '<div><span class="t">' + (e.t_ms / 1000).toFixed(2) + 's</span><b>' + e.type +
    '</b> → ' + e.joints.slice(0, 3).join(', ') + '</div>');
  document.getElementById('evlog').innerHTML = int.join('');
}

/* ---------------------------------------------------------------- 安全 */
const SCEN = [
  { k: 'stall', t: '① 关节受阻（肘 + 膝卡住 3 s）' },
  { k: 'loss', t: '② 丢包 12% + 220 ms 突发' },
  { k: 'link', t: '③ 断连 → 稳定性回 home' },
  { k: 'fall', t: '④ 倾倒 → 冻结/展臂/屈膝' }
];
let scenNow = 'stall';
function buildScenBtns() {
  const box = document.getElementById('scenBtns');
  box.innerHTML = SCEN.map(s =>
    '<button class="scen-btn' + (s.k === scenNow ? ' on' : '') + '" data-k="' + s.k + '">' +
    s.t + '</button>').join('') +
    '<span class="kv">⑤ 包络：脚掌最大半径 ' + FD.envelope.worst.foot_r.toFixed(1) +
    ' mm / 台面 ' + FD.envelope.platform_r + ' mm；与立柱最小间隙 ' +
    FD.envelope.worst.column_gap.toFixed(1) + ' mm</span>';
  box.querySelectorAll('button').forEach(b => b.onclick = () => {
    scenNow = b.dataset.k;
    box.querySelectorAll('button').forEach(x => x.classList.toggle('on', x === b));
    drawScen();
  });
}
function drawScen() {
  const d = FD.scen[scenNow];
  const rows = d.rows;
  const svg = document.getElementById('scenPlot');
  const ttl = document.getElementById('scenTitle');
  const log = document.getElementById('scenLog');
  ttl.textContent = SCEN.find(s => s.k === scenNow).t;
  const t0 = rows[0].t_ms, t1 = rows[rows.length - 1].t_ms;
  const X = t => 8 + (t - t0) / (t1 - t0) * 464;
  let series = [], ymin = 1e9, ymax = -1e9;
  const addS = (vals, color, name) => {
    const pts = rows.map((r, i) => [X(r.t_ms), vals[i]])
      .filter(p => p[1] !== null && p[1] !== undefined);
    series.push({ pts, color, name });
  };
  if (scenNow === 'stall') {
    addS(rows.map(r => r.q_elbow_L), '#3d5a80', '肘 实际');
    addS(rows.map(r => r.cmd_elbow_L), '#8b98a5', '肘 指令');
  } else if (scenNow === 'loss') {
    addS(rows.map(r => r.err_sh_L), '#3d5a80', '肩误差(续播)');
    addS(rows.map(r => r.err_knee_L), '#8d5b4c', '膝误差');
  } else if (scenNow === 'link') {
    addS(rows.map(r => r.margin), '#2a9d8f', '稳定裕度');
    addS(rows.map(r => r.knee_L / 5), '#8d5b4c', '膝/5');
  } else {
    addS(rows.map(r => r.tilt), '#8d5b4c', '倾角');
    addS(rows.map(r => (r.margin === null ? null : r.margin)), '#2a9d8f', '裕度');
  }
  series.forEach(s => s.pts.forEach(p => { ymin = Math.min(ymin, p[1]); ymax = Math.max(ymax, p[1]); }));
  if (!isFinite(ymin)) { ymin = -1; ymax = 1; }
  const pad = (ymax - ymin) * 0.12 + 1;
  ymin -= pad; ymax += pad;
  const Y = v => 142 - (v - ymin) / (ymax - ymin) * 128;
  let html = '<rect x="0" y="0" width="480" height="150" fill="#0e1319"/>';
  html += '<line x1="8" y1="' + Y(0) + '" x2="472" y2="' + Y(0) + '" stroke="#33404f" stroke-width="1"/>';
  series.forEach((s, i) => {
    if (!s.pts.length) return;
    html += '<polyline fill="none" stroke="' + s.color + '" stroke-width="1.4" points="' +
      s.pts.map(p => p[0].toFixed(1) + ',' + Y(p[1]).toFixed(1)).join(' ') + '"/>';
    html += '<text x="12" y="' + (12 + i * 12) + '" fill="' + s.color + '" font-size="9">' + s.name + '</text>';
  });
  html += '<text x="12" y="146" fill="#5b6875" font-size="8.5">' + (t0 / 1000).toFixed(1) + ' s</text>';
  html += '<text x="440" y="146" fill="#5b6875" font-size="8.5">' + (t1 / 1000).toFixed(1) + ' s</text>';
  svg.innerHTML = html;
  log.innerHTML = (d.events || []).map(e =>
    '<div><span class="t">' + (e.t_ms / 1000).toFixed(2) + 's</span><b>' + e.type + '</b> ' + e.msg + '</div>')
    .join('') || '<div>无事件</div>';
}

/* ---------------------------------------------------------------- 接口 */
function buildTable() {
  const cols = ['#', '关节', '型号', '范围', 'home', 'vmax', '力矩', 'counts min/home/max', '脉宽 min/max', '正方向'];
  let html = '<thead><tr>' + cols.map(c => '<th>' + c + '</th>').join('') + '</tr></thead><tbody>';
  FD.joints.forEach(j => {
    html += '<tr><td>' + j.id + '</td><td>' + j.n + '</td><td>' + j.model + '</td>' +
      '<td>' + j.lo + ' ~ ' + j.hi + '</td><td>' + j.home + '</td>' +
      '<td>' + j.v + '</td><td>' + j.tq + '</td>' +
      '<td>' + j.cmin + '/' + j.chome + '/' + j.cmax + '</td>' +
      '<td>' + j.pmin + ' ~ ' + j.pmax + '</td><td style="text-align:left;white-space:normal">' + j.sign + '</td></tr>';
  });
  document.getElementById('jointTable').innerHTML = html + '</tbody>';
  document.getElementById('proto').textContent =
    `广播帧 @100 Hz（单帧 SYNC_WRITE，64 B 负载）
  [0xAA][ver:1][seq:2][t_ms:4][n:1=25][25×{id:1, pos:2(小端)}][crc16:2]
  · pos 为 12 bit 计数（2048 中位，0.0879°/count），装配方向/减速比在 rig 表里折算
  · 一帧 64 B → 100 Hz = 6.4 KB/s；500 kbps 半双工占用 12%（留重传余量）

反馈帧 @50 Hz（状态回传）
  [0x55][ver:1][seq:2][t_ms:4][n:1]
  [25×{id:1, pos:2, cur:2, temp:1, err:1}][flags:2][crc16:2]
  · err: 0=OK 1=软限位 2=堵转 3=过温 4=编码器异常 5=校准丢失
  · flags: bit0 断流 / bit1 失联 / bit2 跌倒 / bit3 电源欠压

事件帧（异步，最高优先级）
  [0x5A][code:1][id:1][t_ms:4][val:2][crc16:2]
  code: E01 转身超行程 / E02 软限位 / E03 堵转 / E04 公转未实现
        E05 髋站位钳位 / E06 失稳 / E07 跌倒 / E08 断流 / E09 失联

同步约定
  · 主机在每帧头写 t_ms（播放时间轴），固件按 t_ms 做"到点执行"，不按接收时刻
  · 强调脉冲提前 90 ms 下发（峰速落拍点）；底座指令再过 τ=60 ms 一阶平滑`;
}

/* ---------------------------------------------------------------- 播放 */
function tick(ts) {
  if (playing) {
    const dt = lastTs ? ts - lastTs : 16;
    tDance += dt;
    const total = FD.dance.n * 20;
    if (tDance >= total) { tDance = 0; }
    mode = 'dance';
    updateDanceUI();
    draw();
  }
  lastTs = ts;
  requestAnimationFrame(tick);
}

/* ---------------------------------------------------------------- 启动 */
function boot() {
  setMode('pose');
  buildSliders(); buildClipbar(); buildDanceMetrics(); buildEvlog();
  buildScenBtns(); drawScen(); buildTable();
  applyPose(0);
  document.querySelectorAll('.tabs button').forEach(b => b.onclick = () => {
    document.querySelectorAll('.tabs button').forEach(x => x.classList.toggle('on', x === b));
    ['pose', 'dance', 'safety', 'iface'].forEach(k =>
      document.getElementById('tab-' + k).classList.toggle('hide', k !== b.dataset.tab));
  });
  document.querySelectorAll('#poseGrid button').forEach((b, i) => b.onclick = () => applyPose(i));
  document.getElementById('btnHome').onclick = () => {
    curPose = Object.assign({}, HOME); setMode('pose'); poseIdx = -1;
    document.querySelectorAll('#poseGrid button').forEach(b => b.classList.remove('on'));
    syncSliders(); refreshPoseInfo(); draw();
  };
  document.getElementById('btnRandom').onclick = () => {
    const p = {};
    ORDER.forEach(n => {
      const j = J[n], r = Math.random();
      p[n] = j.home + (r - 0.5) * (j.hi - j.lo) * (n === 'base_yaw' ? 0.2 : 0.5);
    });
    curPose = p; setMode('manual');
    document.querySelectorAll('#poseGrid button').forEach(b => b.classList.remove('on'));
    syncSliders(); refreshPoseInfo(); draw();
  };
  document.getElementById('chkGhost').onchange = e => { shown.ghost = e.target.checked; draw(); };
  document.getElementById('btnPlay').onclick = () => {
    playing = true; mode = 'dance'; setMode('dance'); lastTs = 0;
  };
  document.getElementById('btnStop').onclick = () => { playing = false; setMode('pose'); };
  document.getElementById('seek').oninput = e => {
    playing = false;
    tDance = e.target.value / 1000 * FD.dance.n * 20;
    setMode('dance'); updateDanceUI(); draw();
  };
  window.addEventListener('resize', resize);
  resize();
  requestAnimationFrame(tick);
  // 便于截图/分享：用 hash 直接打开某个页签
  const h = (location.hash || '').replace('#', '');
  if (h && ['pose', 'dance', 'safety', 'iface'].includes(h)) {
    document.querySelector('.tabs button[data-tab="' + h + '"]').click();
    if (h === 'dance') { playing = true; mode = 'dance'; setMode('dance'); lastTs = 0; }
  }
}

// 姿态网格先建好（applyPose 依赖）
document.getElementById('poseGrid').innerHTML = FD.poses.map(p =>
  '<button class="' + (p.result === 'PASS' ? '' : 'bad') + '"><b>' + p.id + '</b> ' + p.name +
  '<small>' + p.result + (p.result === 'PASS' ? '' : ' · ' + p.hard.map(h => h.kind).join('/')) + '</small></button>'
).join('');
boot();
