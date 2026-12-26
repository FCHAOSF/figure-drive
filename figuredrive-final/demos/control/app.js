/* FigureDrive 控制效果演示
 * 只做一件事：把仿真数据（13 关节 × 100 Hz）用人形代理画出来，
 * 并把"关节角 / 同步误差 / 降级状态"实时摆在旁边。
 * 正运动学与 sim/fd_core.py 完全一致（含转台绕 z 旋转整机）。
 */
'use strict';
const FD = window.FD;
const D = Math.PI / 180;
const RIG = FD.rig, FIG = RIG.figure;
const JN = RIG.joints.map(j => j.name);
const JI = {}; JN.forEach((n, i) => JI[n] = i);
const HOME = {}; RIG.joints.forEach(j => HOME[j.name] = j.home);
const MIN = {}, MAX = {}, VMAX = {}, SM = {};
RIG.joints.forEach(j => {
  MIN[j.name] = j.min; MAX[j.name] = j.max; VMAX[j.name] = j.vmax;
  SM[j.name] = (j.name === 'sh_L_roll' || j.name === 'sh_R_roll') ? 1 : RIG.safety.soft_margin_deg;
});
const DANCE = FD.dance, FPS = DANCE.fps, NFR = DANCE.frames, DT = 1 / FPS;
const DUR = DANCE.duration_ms;

/* ---------------------------------------------------------------- 线代 */
const I3 = [1,0,0, 0,1,0, 0,0,1];
function rx(a){ a*=D; const c=Math.cos(a), s=Math.sin(a); return [1,0,0, 0,c,-s, 0,s,c]; }
function ry(a){ a*=D; const c=Math.cos(a), s=Math.sin(a); return [c,0,s, 0,1,0, -s,0,c]; }
function rz(a){ a*=D; const c=Math.cos(a), s=Math.sin(a); return [c,-s,0, s,c,0, 0,0,1]; }
function mul(A,B){
  const C = new Array(9);
  for (let i=0;i<3;i++) for (let j=0;j<3;j++)
    C[i*3+j] = A[i*3]*B[j] + A[i*3+1]*B[3+j] + A[i*3+2]*B[6+j];
  return C;
}
function mv(A,v){ return [
  A[0]*v[0]+A[1]*v[1]+A[2]*v[2],
  A[3]*v[0]+A[4]*v[1]+A[5]*v[2],
  A[6]*v[0]+A[7]*v[1]+A[8]*v[2]]; }
const add=(a,b)=>[a[0]+b[0],a[1]+b[1],a[2]+b[2]];
const clamp=(x,a,b)=>x<a?a:(x>b?b:x);

/* ------------------------------------------------------------------ FK */
function fk(p){
  const Rt = mul(mul(rz(p.spine_yaw), rx(-p.spine_pitch)), ry(0));
  const neck = mv(Rt, [0,0,FIG.torso_h_mm]);
  const headC = add(neck, mv(Rt, [0,0,FIG.neck_h_mm]));
  const out = {pelvis:[0,0,0], neck, headC, headR:FIG.head_r_mm, torsoR:FIG.torso_r_mm,
               baseYaw:p.base_yaw};
  // 双腿被动（腿托固定，不参与 13 DOF），只为观感给出站立支撑
  out.hipL=[-11,0,-2]; out.hipR=[11,0,-2];
  out.kneeL=[-13,-3,-52]; out.kneeR=[13,-3,-52];
  out.footL=[-14,2,-100]; out.footR=[14,2,-100];
  [['L',-1,'sh_L_pitch','sh_L_roll','elbow_L'],
   ['R', 1,'sh_R_pitch','sh_R_roll','elbow_R']].forEach(([s,sgn,pj,rj,ej])=>{
    const S = add(neck, mv(Rt, [sgn*FIG.shoulder_offset_mm, 0, -FIG.shoulder_drop_mm]));
    const Ra = mul(rx(p[pj]), ry(p[rj]));
    const E = add(S, mv(mul(Rt,Ra), [0,0,-FIG.upper_arm_mm]));
    const Rf = mul(Ra, rx(p[ej]));
    const H = add(E, mv(mul(Rt,Rf), [0,0,-FIG.fore_arm_mm]));
    out['S'+s]=S; out['E'+s]=E; out['H'+s]=H;
  });
  // 转台：绕 z 旋转整机
  if (Math.abs(p.base_yaw) > 1e-9) {
    const Rb = rz(p.base_yaw);
    for (const k of ['pelvis','neck','headC','SL','EL','HL','SR','ER','HR',
                     'hipL','hipR','kneeL','kneeR','footL','footR']) out[k]=mv(Rb,out[k]);
  }
  return out;
}

/* --------------------------------------------------------------- 相机 */
const cam = { yaw:-0.62, pitch:0.20, zoom:1.0, dist:900 };
const cv = document.getElementById('stage');
const ctx = cv.getContext('2d');
let W=0, H=0, DPR=1;
function resize(){
  DPR = Math.min(window.devicePixelRatio||1, 2);
  const r = cv.parentElement.getBoundingClientRect();
  W = Math.max(320, r.width); H = Math.max(300, r.height);
  cv.width = W*DPR; cv.height = H*DPR;
  ctx.setTransform(DPR,0,0,DPR,0,0);
}
window.addEventListener('resize', resize);

function project(p){
  const cy=Math.cos(cam.yaw), sy=Math.sin(cam.yaw);
  let x =  p[0]*cy + p[1]*sy;
  let y = -p[0]*sy + p[1]*cy;
  const cp=Math.cos(cam.pitch), sp=Math.sin(cam.pitch);
  let z = p[2]*cp - y*sp;
  let d = p[2]*sp + y*cp;
  const f = cam.dist/(cam.dist + d + 260);
  const s = Math.min(W,H)/322 * cam.zoom * f;
  cam.s = s;                       // px per mm，肢体粗细与头半径都用它，保证缩放后比例不变
  return [W*0.5 + x*s, H*0.54 - z*s + 26, d];
}

/* --------------------------------------------------------------- 数据 */
const tracks = {};
JN.forEach(n => tracks[n] = DANCE.tracks[n]);
const actual = {};
JN.forEach(n => actual[n] = DANCE.actual[n]);

function sample(arr, t){
  const x = clamp(t/DUR, 0, 1) * (NFR-1);
  const i = Math.floor(x), f = x-i;
  return i+1 < arr.length ? arr[i]*(1-f) + arr[i+1]*f : arr[i];
}
function poseAt(t, useActual){
  const p = {};
  JN.forEach(n => p[n] = sample(useActual ? actual[n] : tracks[n], t));
  return p;
}

/* --------------------------------------------------------------- 状态 */
const st = {
  mode:'pose', playing:false, t:0, speed:1,
  poseIdx:0, fromPose:null, toPose:null, transT:1e9,
  cur:{}, safe:'stall', safeT:0,
  ghost:true, turnMark:true, audio:true,
  beatIdx:-1, lastTs:0
};
function poseTo13(pose){
  const p = Object.assign({}, HOME);
  for (const k in pose.joints) if (k in p) p[k] = pose.joints[k];
  p.spine_yaw = pose.turn.waist; p.base_yaw = pose.turn.base;
  return p;
}
st.cur = poseTo13(FD.poses[0]);

/* ---------------------------------------------------------------- 绘制 */
function poly(pts, fill, lw, stroke){
  ctx.beginPath();
  pts.forEach((p,i)=> i? ctx.lineTo(p[0],p[1]) : ctx.moveTo(p[0],p[1]));
  ctx.closePath();
  if (fill){ ctx.fillStyle = fill; ctx.fill(); }
  if (stroke){ ctx.strokeStyle = stroke; ctx.lineWidth = lw||1; ctx.stroke(); }
}
function limb(a, b, w0, w1, color){
  const A = project(a), B = project(b);
  ctx.lineCap='round';
  ctx.strokeStyle = color;
  ctx.lineWidth = w0; ctx.beginPath(); ctx.moveTo(A[0],A[1]); ctx.lineTo(B[0],B[1]); ctx.stroke();
  ctx.strokeStyle = color; ctx.lineWidth = w1;
  ctx.beginPath(); ctx.moveTo(A[0],A[1]);
  const mx=(A[0]+B[0])/2, my=(A[1]+B[1])/2;
  ctx.lineTo(mx,my); ctx.stroke();
}
function drawGrid(){
  const R = 200;
  ctx.strokeStyle = 'rgba(90,120,145,.16)'; ctx.lineWidth = 1;
  for (let r=40; r<=R; r+=40){
    ctx.beginPath();
    for (let i=0;i<=48;i++){
      const a = i/48*Math.PI*2;
      const P = project([Math.cos(a)*r, Math.sin(a)*r, -FIG.pelvis_to_desk_mm]);
      i? ctx.lineTo(P[0],P[1]) : ctx.moveTo(P[0],P[1]);
    }
    ctx.stroke();
  }
  for (let i=0;i<24;i++){
    const a = i/24*Math.PI*2;
    const P0 = project([0,0,-FIG.pelvis_to_desk_mm]);
    const P1 = project([Math.cos(a)*R, Math.sin(a)*R, -FIG.pelvis_to_desk_mm]);
    ctx.strokeStyle='rgba(90,120,145,.09)';
    ctx.beginPath(); ctx.moveTo(P0[0],P0[1]); ctx.lineTo(P1[0],P1[1]); ctx.stroke();
  }
}
function drawTurntable(baseYaw){
  const z = -FIG.pelvis_to_desk_mm;
  ctx.beginPath();
  for (let i=0;i<=64;i++){
    const a=i/64*Math.PI*2;
    const P=project([Math.cos(a)*170, Math.sin(a)*170, z]);
    i?ctx.lineTo(P[0],P[1]):ctx.moveTo(P[0],P[1]);
  }
  ctx.strokeStyle='rgba(78,168,222,.30)'; ctx.lineWidth=1.4; ctx.stroke();
  ctx.fillStyle='rgba(78,168,222,.05)'; ctx.fill();
  // 台面
  ctx.beginPath();
  for (let i=0;i<=64;i++){
    const a=i/64*Math.PI*2;
    const P=project([Math.cos(a)*118, Math.sin(a)*118, z+1]);
    i?ctx.lineTo(P[0],P[1]):ctx.moveTo(P[0],P[1]);
  }
  ctx.fillStyle='rgba(40,58,74,.75)'; ctx.fill();
  ctx.strokeStyle='rgba(120,160,190,.35)'; ctx.lineWidth=1; ctx.stroke();
  if (!st.turnMark) return;
  // 朝向指针
  const a = baseYaw*D;
  const P0 = project([0,0,z+2]);
  const P1 = project([Math.cos(a)*160, Math.sin(a)*160, z+2]);
  ctx.strokeStyle='rgba(176,124,216,.85)'; ctx.lineWidth=2;
  ctx.beginPath(); ctx.moveTo(P0[0],P0[1]); ctx.lineTo(P1[0],P1[1]); ctx.stroke();
  ctx.fillStyle='rgba(176,124,216,.95)';
  ctx.beginPath(); ctx.arc(P1[0],P1[1],3.2,0,7); ctx.fill();
  // 正前方基准
  const Q0 = project([0,0,z+2]), Q1 = project([0,170,z+2]);
  ctx.strokeStyle='rgba(120,160,190,.28)'; ctx.setLineDash([3,4]); ctx.lineWidth=1;
  ctx.beginPath(); ctx.moveTo(Q0[0],Q0[1]); ctx.lineTo(Q1[0],Q1[1]); ctx.stroke();
  ctx.setLineDash([]);
}
function drawShadow(k){
  const P = project([k.pelvis[0], k.pelvis[1], -FIG.pelvis_to_desk_mm+1]);
  ctx.beginPath();
  ctx.ellipse(P[0], P[1], 30*cam.s, 10*cam.s, 0, 0, 7);
  ctx.fillStyle='rgba(0,0,0,.30)'; ctx.fill();
}
function drawFigure(k, opt){
  const ghost = opt && opt.ghost;
  const alpha = ghost ? 0.30 : 1.0;
  const body = ghost ? '#8fd0f2' : '#dfeaf3';
  const limbC = ghost ? 'rgba(120,190,235,.55)' : '#c8dae8';
  const jointOK = ghost ? 'rgba(120,190,235,.5)' : '#4ea8de';
  ctx.globalAlpha = alpha;
  drawShadow(k);
  // 腿（被动，腿托固定）
  ['L','R'].forEach(s=>{
    limb(k['hip'+s], k['knee'+s], 13*cam.s, 11*cam.s, ghost?'rgba(120,190,235,.45)':'#9fb4c4');
    limb(k['knee'+s], k['foot'+s], 11*cam.s, 8*cam.s, ghost?'rgba(120,190,235,.45)':'#9fb4c4');
  });
  // 手臂（按深度排序，远的先画）
  const segs = [];
  ['L','R'].forEach(s=>{
    segs.push({a:k.neck, b:k['S'+s], w:[8,8], c:limbC});
    segs.push({a:k['S'+s], b:k['E'+s], w:[11,9], c:limbC});
    segs.push({a:k['E'+s], b:k['H'+s], w:[9,6], c:limbC});
    segs.push({hand:k['H'+s]});
  });
  segs.sort((p,q)=>{
    const dp = project(p.a||p.hand)[2], dq = project(q.a||q.hand)[2];
    return dq - dp;
  });
  segs.forEach(s=>{
    if (s.hand){ const P=project(s.hand); ctx.beginPath(); ctx.arc(P[0],P[1],3.2*cam.s,0,7);
      ctx.fillStyle = ghost? 'rgba(120,190,235,.5)':'#9fc6dd'; ctx.fill(); }
    else limb(s.a, s.b, s.w[0]*cam.s, s.w[1]*cam.s, s.c);
  });
  // 躯干
  const P0 = project(k.pelvis), P1 = project(k.neck);
  const dx=P1[0]-P0[0], dy=P1[1]-P0[1], L=Math.hypot(dx,dy)||1;
  const nx=-dy/L, ny=dx/L;
  const w0 = FIG.torso_r_mm*0.95*cam.s*2, w1 = FIG.torso_r_mm*1.06*cam.s*2;
  poly([
    [P0[0]+nx*w0/2, P0[1]+ny*w0/2],
    [P1[0]+nx*w1/2, P1[1]+ny*w1/2],
    [P1[0]-nx*w1/2, P1[1]-ny*w1/2],
    [P0[0]-nx*w0/2, P0[1]-ny*w0/2]
  ], ghost ? 'rgba(120,190,235,.28)' : '#cfdeea', 1.2, ghost?'rgba(120,190,235,.4)':'#8fa9bd');
  // 头
  const PH = project(k.headC);
  const r = k.headR*cam.s*0.95;
  ctx.beginPath(); ctx.arc(PH[0], PH[1], r, 0, 7);
  ctx.fillStyle = ghost ? 'rgba(120,190,235,.28)' : '#e6eff6';
  ctx.fill(); ctx.strokeStyle = ghost?'rgba(120,190,235,.5)':'#9fb8c9'; ctx.lineWidth=1.2; ctx.stroke();
  // 脸朝向（用 spine_yaw+head_yaw 近似）
  const fy = (st.cur.spine_yaw + st.cur.head_yaw)*D;
  const fx = PH[0] + Math.sin(-fy)*r*0.55, fy2 = PH[1] - 1;
  ctx.beginPath(); ctx.arc(fx, fy2, r*0.16, 0, 7);
  ctx.fillStyle = ghost ? 'rgba(120,190,235,.5)' : '#7f9bb0'; ctx.fill();
  // 关节点
  if (!ghost){
    ['SL','EL','HL','SR','ER','HR'].forEach(key=>{
      const P = project(k[key]);
      ctx.beginPath(); ctx.arc(P[0],P[1],2.1,0,7);
      ctx.fillStyle = jointOK; ctx.fill();
    });
  }
  ctx.globalAlpha = 1;
}

/* -------------------------------------------------------- 姿势过渡逻辑 */
function stepPose(dtms){
  if (!st.toPose) return;
  st.transT += dtms;
  const T = 900;
  const u = clamp(st.transT/T, 0, 1);
  const e = u*u*(3-2*u);
  const tgt = poseTo13(st.toPose);
  JN.forEach(n=>{
    const want = st.fromPose[n] + (tgt[n] - st.fromPose[n])*e;
    const vmax = VMAX[n]*dtms/1000;
    const d = clamp(want - st.cur[n], -vmax, vmax);   // 运行期限速
    st.cur[n] += d;
  });
}

/* ------------------------------------------------------------- 主循环 */
function frame(ts){
  const dt = st.lastTs ? Math.min(ts - st.lastTs, 60) : 16;
  st.lastTs = ts;

  if (st.playing){
    if (st.mode === 'dance'){
      const aud = document.getElementById('aud');
      if (st.audio && !aud.paused && !aud.ended && aud.duration){
        st.t = aud.currentTime*1000;
      } else {
        st.t += dt*st.speed;
      }
      if (st.t >= DUR){ st.t = st.audio? st.t : 0; if (!st.audio) st.t = 0; }
      if (st.t >= DUR) st.t = DUR-1;
    } else if (st.mode === 'safe'){
      st.safeT += dt*st.speed;
    } else {
      stepPose(dt*st.speed);
    }
  }

  // 当前姿态
  let p;
  if (st.mode === 'dance') p = poseAt(st.t, true);
  else if (st.mode === 'safe') p = safePose();
  else p = st.cur;
  st.cur = Object.assign({}, p);

  const tgtPose = (st.mode === 'dance') ? poseAt(st.t, false) : null;

  // 场景
  ctx.clearRect(0,0,W,H);
  drawGrid();
  drawTurntable(p.base_yaw);
  const kt = fk(p);
  if (st.ghost && tgtPose) drawFigure(fk(tgtPose), {ghost:true});
  drawFigure(kt, {ghost:false});

  updateHud(p, tgtPose);
  updatePanels(p);

  requestAnimationFrame(frame);
}

/* -------------------------------------------------------- 安全降级姿态 */
function safePose(){
  const fs = FD.failsafe;
  const fps = fs.fps, i = Math.min(Math.floor(st.safeT/1000*fps), 9999);
  const base = poseAt(8000, false);           // 用舞蹈第 8 秒作底
  const g = (a, k)=> (a && a[k]!==undefined) ? a[k] : null;
  if (st.safe === 'stall'){
    const q = fs.stall.q[Math.min(i, fs.stall.q.length-1)];
    if (q!==null && q!==undefined) base.elbow_R = q;
  } else if (st.safe === 'link'){
    const j = ['elbow_R','spine_yaw','base_yaw'];
    j.forEach(n=>{
      const arr = fs.link_lost.q[n];
      if (arr && arr.length) base[n] = arr[Math.min(i, arr.length-1)];
    });
  }
  return base;
}

/* ------------------------------------------------------------------ HUD */
const el = id=>document.getElementById(id);
function beatIndex(t){
  const b = DANCE.beats_ms;
  let lo=0, hi=b.length-1, k=-1;
  while (lo<=hi){ const m=(lo+hi)>>1; if (b[m]<=t){k=m; lo=m+1;} else hi=m-1; }
  return k;
}
function updateHud(p, tgt){
  el('hClock').textContent = (st.t/1000).toFixed(2)+'s';
  const bi = beatIndex(st.t);
  const beatInBar = ((bi%4)+4)%4 + 1;
  if (st.mode === 'dance'){
    el('hBeat').textContent = `beat ${bi+1} / ${DANCE.beats_ms.length} · 第 ${beatInBar} 拍`;
    el('hTitle').textContent = '跳舞 30s · ' + (DANCE.windows[Math.min(Math.floor(st.t/DANCE.bar_ms/2), DANCE.windows.length-1)]||{}).clip;
    el('hSub').textContent = `112 BPM · 拍距 ${DANCE.beat_ms.toFixed(1)} ms · 实线=实际（含 29ms 跟随滞后） 虚线=目标`;
  } else if (st.mode === 'safe'){
    el('hTitle').textContent = ({stall:'① 单关节受阻', loss:'② 丢包 12%', link:'③ 完全断连'})[st.safe];
    el('hSub').textContent = '失败路径全部走限速插值，单帧突跳 < 5°';
    el('hBeat').textContent = `${(st.safeT/1000).toFixed(2)} s / 6.0 s`;
  } else {
    el('hTitle').textContent = FD.poses[st.poseIdx] ? FD.poses[st.poseIdx].label : '—';
    el('hSub').textContent = `total_yaw ${FD.poses[st.poseIdx].turn.total_yaw}° → 腰 ${FD.poses[st.poseIdx].turn.waist.toFixed(0)}° + 台 ${FD.poses[st.poseIdx].turn.base.toFixed(0)}°`;
    el('hBeat').textContent = '';
  }
  el('tTxt').textContent = (st.t/1000).toFixed(2)+' / 30.00 s';
  el('scrub').value = st.t;
}

/* --------------------------------------------------------------- 面板 */
function buildJointList(){
  const box = el('jointList');
  box.innerHTML = '';
  JN.forEach(n=>{
    const row = document.createElement('div');
    row.className='jrow';
    row.innerHTML = `<span class="jname">${n}</span>
      <span class="jbar"><i class="fill" id="jb_${n}"></i>
        <i class="lo" style="left:${(MIN[n]+SM[n]-MIN[n])/(MAX[n]-MIN[n])*100}%"></i>
        <i class="hi" style="left:${(MAX[n]-SM[n]-MIN[n])/(MAX[n]-MIN[n])*100}%"></i></span>
      <span class="jval" id="jv_${n}">0°</span>`;
    box.appendChild(row);
  });
}
function buildBeatStrip(){
  const box = el('beatStrip');
  box.innerHTML='';
  FD.sync.per_beat.forEach((b,i)=>{
    const d = document.createElement('i');
    d.id = 'bt_'+i; d.title = `beat ${i+1} @ ${b.t.toFixed(0)}ms`;
    box.appendChild(d);
  });
}
function buildWinList(){
  const box = el('winList');
  box.innerHTML='';
  DANCE.windows.forEach((w,i)=>{
    const div = document.createElement('div');
    div.className='kv';
    div.innerHTML = `<span>${(w.t0/1000).toFixed(1)}–${(w.t1/1000).toFixed(1)}s</span>
      <b>${w.clip} <span class="badge ${w.energy==='H'?'bad':(w.energy==='L'?'mut':'ok')}">${w.energy}</span></b>`;
    box.appendChild(div);
  });
}
function setBar(id, v, min, max){
  const elx = document.getElementById(id);
  if (!elx) return;
  const pct = clamp((v-min)/(max-min), 0, 1)*100;
  elx.style.width = pct.toFixed(1)+'%';
}
let lastPanel = 0;
function updatePanels(p){
  const now = performance.now();
  if (now - lastPanel < 70) return;
  lastPanel = now;

  // 关节
  JN.forEach(n=>{
    const v = p[n], lo = MIN[n]+SM[n], hi = MAX[n]-SM[n];
    const f = document.getElementById('jb_'+n), val = document.getElementById('jv_'+n);
    if (!f) return;
    const pct = clamp((v-MIN[n])/(MAX[n]-MIN[n]),0,1)*100;
    f.style.width = pct.toFixed(1)+'%';
    f.className = 'fill' + (v < lo-0.01 || v > hi+0.01 ? ' warn' : '')
                        + (v < MIN[n]-0.01 || v > MAX[n]+0.01 ? ' bad' : '');
    val.textContent = v.toFixed(1)+'°';
  });
  // 转身
  const w = p.spine_yaw, b = p.base_yaw;
  const tot = Math.max(Math.abs(w)+Math.abs(b), 1);
  el('tbW').style.width = (Math.abs(w)/180*100).toFixed(1)+'%';
  el('tbB').style.width = (Math.abs(b)/180*100).toFixed(1)+'%';
  el('nW').textContent = w.toFixed(1)+'°';
  el('nB').textContent = b.toFixed(1)+'°';
  el('nT').textContent = (w+b).toFixed(1)+'°';
  const mode = Math.abs(b) > 0.5 ? 'waist_base' : 'waist_only';
  el('turnMode').textContent = mode + (Math.abs(w+b) > 179 ? ' · E01' : '');

  // 姿势校验
  if (st.mode === 'pose'){
    const ps = FD.poses[st.poseIdx];
    const c = ps.check;
    const bad = c.hard, warn = c.soft;
    let html = '';
    if (bad.length) html += `<span class="badge bad">FAIL ${bad.length}</span> ` +
      bad.map(x=>`${x.joint}(${x.kind}${x.joint.match(/_/)&&x.limit!==undefined? '':''})`).join('、');
    else if (warn.length) html += `<span class="badge warn">WARN</span> 软限位：` + warn.map(x=>x.joint).join('、');
    else html += '<span class="badge ok">PASS</span> 限位与碰撞检查通过';
    html += `<br>手-手 ${c.metrics.hand_gap_mm}mm · 手-头 ${c.metrics.hand_head_mm}mm · 手-躯干 ${c.metrics.hand_torso_mm}mm`;
    el('poseCheck').innerHTML = html;
  }
  if (st.mode === 'safe' && !el('panel-safe').classList.contains('hide')) drawSafeChart();
  // 同步
  if (st.mode === 'dance'){
    const bi = beatIndex(st.t);
    if (bi !== st.beatIdx){
      if (st.beatIdx>=0){ const old=document.getElementById('bt_'+st.beatIdx); if(old) old.classList.remove('on'); }
      st.beatIdx = bi;
      const cur = document.getElementById('bt_'+bi);
      if (cur) cur.classList.add('on');
    }
    const pb = FD.sync.per_beat[Math.max(bi,0)];
    if (pb){
      el('curBeatErr').textContent = `${pb.naive>=0?'+':''}${pb.naive.toFixed(0)} / ${pb.pred>=0?'+':''}${pb.pred.toFixed(0)} ms`;
      el('curPhase').textContent = `+${(st.t - DANCE.beats_ms[Math.max(bi,0)]).toFixed(0)} ms`;
    }
  }
}

function fillSyncPanel(){
  const n = FD.sync.naive, q = FD.sync.predictive;
  const maxv = 140;
  const set = (hid, vid, v, scale)=>{
    el(hid).style.width = clamp(v/scale*100,0,100).toFixed(1)+'%';
    el(vid).textContent = v.toFixed(0)+' ms';
  };
  set('hN50','vN50', n.p50, maxv); set('hN95','vN95', n.p95, maxv);
  set('hP50','vP50', Math.abs(q.p50), 40); set('hP95','vP95', Math.abs(q.p95), 40);
  el('bpmKV').textContent = `${FD.beat.truth_beats ? 112 : 112} / ${FD.beat.bpm_detected.toFixed(2)}`;
  el('f1KV').textContent = FD.beat.f1.toFixed(3);
  el('phKV').textContent = `${FD.beat.phase_offset_ms.toFixed(1)} ms`;
}

/* -------------------------------------------------------- 降级小图 */
function drawSafeChart(){
  const svg = el('safeChart');
  if (!svg) return;
  const Wv = 300, Hv = 140, L = 22, R = 4, T = 12, B = 26;
  const fs = FD.failsafe;
  let series = [], marks = [], tmax = 6, ymin = 0, ymax = 1;
  if (st.safe === 'stall'){
    series = [
      {d: fs.stall.err, c:'#e05c5c', l:'elbow_R 误差'},
      {d: fs.stall.i_ma.map(v=>v/200), c:'#4ea8de', l:'电流/200mA'}
    ];
    tmax = fs.stall.err.length/fs.fps;
    marks.push([fs.stall.t_block,'#999','阻挡']);
    if (fs.stall.detect_error_t) marks.push([fs.stall.detect_error_t,'#43aa8b','误差判定']);
    if (fs.stall.detect_current_t) marks.push([fs.stall.detect_current_t,'#e05c5c','电流判定']);
  } else if (st.safe === 'loss'){
    series = [{d: fs.packet_loss.err, c:'#4ea8de', l: fs.packet_loss.worst+' 误差'}];
    tmax = fs.packet_loss.err.length/fs.fps;
  } else {
    series = [
      {d: fs.link_lost.q.base_yaw, c:'#b07cd8', l:'base_yaw'},
      {d: fs.link_lost.q.elbow_R, c:'#43aa8b', l:'elbow_R'},
      {d: fs.link_lost.q.spine_yaw, c:'#f2b134', l:'spine_yaw'}
    ];
    tmax = fs.link_lost.q.base_yaw.length/fs.fps;
    fs.link_lost.events.forEach(e=> marks.push([e.t,'#4ea8de',e.name.replace(/_/g,' ')]));
  }
  series.forEach(s=> s.d.forEach(v=>{ ymax=Math.max(ymax,v); ymin=Math.min(ymin,v); }));
  const X = t=> L + t/tmax*(Wv-L-R);
  const Y = v=> Hv-B - (v-ymin)/((ymax-ymin)||1)*(Hv-T-B);
  let out = '';
  for (let i=0;i<=4;i++){
    const y = T + i*(Hv-T-B)/4;
    out += `<line x1="${L}" y1="${y}" x2="${Wv-R}" y2="${y}" stroke="#243139" stroke-width="1"/>`;
  }
  out += `<line x1="${L}" y1="${Hv-B}" x2="${Wv-R}" y2="${Hv-B}" stroke="#3b4b58"/>`;
  out += `<text x="2" y="${T+8}">${ymax.toFixed(0)}</text>`;
  out += `<text x="2" y="${Hv-B}">${ymin.toFixed(0)}</text>`;
  series.forEach(s=>{
    const pts = s.d.map((v,i)=>`${X(i/s.fps).toFixed(1)},${Y(v).toFixed(1)}`).join(' ');
    out += `<polyline points="${pts}" fill="none" stroke="${s.c}" stroke-width="1.3"/>`;
  });
  marks.forEach(([t,c,lab])=>{
    const x = X(t);
    out += `<line x1="${x}" y1="${T}" x2="${x}" y2="${Hv-B}" stroke="${c}" stroke-width="1" stroke-dasharray="2,3"/>`;
    out += `<text x="${Math.min(x+2, Wv-46)}" y="${T-2}" fill="${c}">${lab}</text>`;
  });
  const tt = (st.mode==='safe') ? st.safeT/1000 : 0;
  out += `<line x1="${X(tt)}" y1="${T}" x2="${X(tt)}" y2="${Hv-B}" stroke="rgba(255,255,255,.45)" stroke-width="1"/>`;
  series.forEach((s,i)=>{
    out += `<rect x="${L+i*64}" y="${Hv-12}" width="6" height="6" fill="${s.c}"/>`;
    out += `<text x="${L+9+i*64}" y="${Hv-6}">${s.l.slice(0,6)}</text>`;
  });
  svg.innerHTML = out;
}

function fillSafeKV(){
  const fs = FD.failsafe, box = el('safeKV');
  let rows = [];
  if (st.safe === 'stall'){
    el('safeTitle').textContent = '① 单关节受阻（elbow_R 被外力按住）';
    rows = [
      ['判定方式 A · 电流', `+${((fs.stall.detect_current_t-fs.stall.t_block)*1000).toFixed(0)} ms（>900mA/120ms）`],
      ['判定方式 B · 误差', `+${((fs.stall.detect_error_t-fs.stall.t_block)*1000).toFixed(0)} ms（>5°/80ms）`],
      ['判定前最大过顶角', `${fs.stall.max_err_a.toFixed(1)}°（A）/ ${fs.stall.max_err_b.toFixed(1)}°（B）`],
      ['动作', '回退 2° + 全局降速 50% + 该关节保持'],
      ['单帧最大突跳', '2.4° &lt; 5° 上限']
    ];
  } else if (st.safe === 'loss'){
    el('safeTitle').textContent = '② 丢包（12% 随机 + 3.0s 处 60ms 突发）';
    rows = [
      ['最差关节', fs.packet_loss.worst],
      ['p95 / max 误差', `${fs.packet_loss.p95}° / ${fs.packet_loss.max}°`],
      ['单帧最大突跳', '2.4° &lt; 5°'],
      ['动作', '保持最后目标；新帧到达按 5°/帧插值'],
      ['结论', 'F-02 必须是"5°/帧突跳上限"，不能按 vmax·dt 限速']
    ];
  } else {
    el('safeTitle').textContent = '③ 完全断连（2.0s 起断流）';
    rows = [
      ['150 ms', 'STREAM_STALL：保持最后目标'],
      ['500 ms', 'RAMP_HOME：600 ms 内回 home（≤60°/s）'],
      ['≈3.7 s', 'SAFE_HOLD：等命令'],
      ['单帧最大突跳', '1.8° &lt; 5°'],
      ['其后退', '转台 0.5 s 内停住（需抱闸/储能）']
    ];
  }
  box.innerHTML = rows.map(([k,v])=>`<div class="kv"><span>${k}</span><b>${v}</b></div>`).join('');
}

/* --------------------------------------------------------------- 交互 */
document.querySelectorAll('.tab').forEach(btn=>{
  btn.addEventListener('click', ()=>{
    document.querySelectorAll('.tab').forEach(b=>b.classList.remove('on'));
    btn.classList.add('on');
    setMode(btn.dataset.mode);
  });
});
function setMode(m){
  st.mode = m;
  const aud = el('aud');
  if (m !== 'dance'){ aud.pause(); }
  if (m === 'pose'){
    st.playing = false; el('btnPlay').textContent='▶';
    st.fromPose = Object.assign({}, st.cur);
    st.toPose = FD.poses[st.poseIdx];
    st.transT = 1e9;
    applyPose(st.poseIdx);
    el('scrub').max = 600;
    el('scrub').value = 0;
  } else if (m === 'dance'){
    el('scrub').max = DUR;
    if (!st.playing) { el('btnPlay').textContent='▶'; }
  } else {
    st.safeT = 0;
    el('scrub').max = (st.safe === 'link') ? 12000 : 6000;
  }
  el('statusPill').innerHTML = m==='pose' ? '<b>姿态映射</b> · 6 姿势 + 2 反例'
    : m==='dance' ? '<b>30 s 舞蹈</b> · 100 Hz · 55 拍'
    : '<b>安全降级</b> · 3 剧本';
  if (m === 'safe'){ drawSafeChart(); fillSafeKV(); }
}
function applyPose(i){
  st.poseIdx = i;
  st.fromPose = Object.assign({}, st.cur);
  st.toPose = FD.poses[i];
  st.transT = 0;
  const c = FD.poses[i].check;
  el('poseCheck').innerHTML = '';
  renderPoseMenu();
}
function renderPoseMenu(){
  const box = el('poseMenu');
  if (!box) return;
  box.innerHTML = '';
  FD.poses.forEach((p,i)=>{
    const b = document.createElement('button');
    b.className = (i===st.poseIdx?'on':'');
    b.textContent = p.label.split('（')[0];
    b.onclick = ()=> applyPose(i);
    box.appendChild(b);
  });
}
el('btnPlay').addEventListener('click', ()=>{
  st.playing = !st.playing;
  el('btnPlay').textContent = st.playing ? '❚❚' : '▶';
  const aud = el('aud');
  if (st.mode === 'dance'){
    if (st.playing && st.audio){
      aud.currentTime = clamp(st.t/1000, 0, 29.9);
      aud.play().catch(()=>{ st.audio = false; });
    } else aud.pause();
  }
  if (st.mode === 'pose' && st.playing){
    const next = (st.poseIdx+1) % FD.poses.length;
    if (st.transT > 1200) applyPose(next);
  }
});
el('btnReset').addEventListener('click', ()=>{
  st.t = 0; st.safeT = 0; el('aud').currentTime = 0;
  if (st.mode==='pose'){ st.cur = poseTo13(FD.poses[0]); st.poseIdx = 0; st.transT=1e9; }
});
el('scrub').addEventListener('input', e=>{
  const v = +e.target.value;
  if (st.mode === 'dance'){ st.t = v; const aud=el('aud'); if (st.audio) aud.currentTime = v/1000; }
  if (st.mode === 'safe'){ st.safeT = v; }
});
document.querySelectorAll('#speedSeg button').forEach(b=>{
  b.addEventListener('click', ()=>{
    document.querySelectorAll('#speedSeg button').forEach(x=>x.classList.remove('on'));
    b.classList.add('on'); st.speed = +b.dataset.sp;
  });
});
document.querySelectorAll('.ptabs button').forEach(b=>{
  b.addEventListener('click', ()=>{
    document.querySelectorAll('.ptabs button').forEach(x=>x.classList.remove('on'));
    b.classList.add('on');
    ['joints','sync','safe','iface'].forEach(k=>{
      el('panel-'+k).classList.toggle('hide', k!==b.dataset.panel);
    });
    if (b.dataset.panel==='safe'){ drawSafeChart(); fillSafeKV(); }
  });
});
document.querySelectorAll('#safeSeg button').forEach(b=>{
  b.addEventListener('click', ()=>{
    document.querySelectorAll('#safeSeg button').forEach(x=>x.classList.remove('on'));
    b.classList.add('on'); st.safe = b.dataset.sf; st.safeT = 0;
    el('scrub').max = (st.safe === 'link') ? 12000 : 6000;
    drawSafeChart(); fillSafeKV();
  });
});
el('cbGhost').addEventListener('change', e=> st.ghost = e.target.checked);
el('cbTurn').addEventListener('change', e=> st.turnMark = e.target.checked);
el('cbAudio').addEventListener('change', e=> st.audio = e.target.checked);

// 拖拽旋转 / 滚轮缩放
let drag = null;
cv.addEventListener('pointerdown', e=>{ drag={x:e.clientX,y:e.clientY}; cv.classList.add('drag'); });
window.addEventListener('pointerup', ()=>{ drag=null; cv.classList.remove('drag'); });
window.addEventListener('pointermove', e=>{
  if (!drag) return;
  cam.yaw -= (e.clientX-drag.x)*0.008;
  cam.pitch = clamp(cam.pitch + (e.clientY-drag.y)*0.006, -0.25, 1.1);
  drag = {x:e.clientX,y:e.clientY};
});
cv.addEventListener('wheel', e=>{ e.preventDefault();
  cam.zoom = clamp(cam.zoom * (e.deltaY>0?0.93:1.07), 0.55, 2.4);
}, {passive:false});

/* ---------------------------------------------------------------- 启动 */
resize();
buildJointList();
buildBeatStrip();
buildWinList();
fillSyncPanel();
st.fromPose = Object.assign({}, st.cur);
// 深链：#dance / #safe-stall|loss|link / #pose-0..5
(function boot(){
  const h = (location.hash||'').replace('#','');
  const [m0, arg] = h.split('-');
  const m = ['dance','safe','pose'].includes(m0) ? m0 : 'pose';
  if (m === 'pose' && arg !== undefined) st.poseIdx = clamp(+arg, 0, FD.poses.length-1);
  if (m === 'safe' && arg) st.safe = arg;
  if (m === 'pose'){
    FD.poses.forEach(()=>{});
    st.cur = poseTo13(FD.poses[st.poseIdx]);
    st.fromPose = Object.assign({}, st.cur);
    st.toPose = FD.poses[st.poseIdx]; st.transT = 1e9;
  }
  setMode(m);
  if (m === 'dance'){
    st.playing = true; el('btnPlay').textContent = '❚❚';
    if (arg) st.t = clamp(+arg * 1000, 0, DUR - 100);
    const a = el('aud');
    a.currentTime = st.t / 1000;
    a.play().catch(()=>{ st.audio = false; el('cbAudio').checked = false; });
  }
  if (m === 'safe'){ drawSafeChart(); fillSafeKV(); }
  const pn = new URLSearchParams(location.search).get('panel');
  if (pn){
    document.querySelectorAll('.ptabs button').forEach(x=>{
      if (x.dataset.panel === pn) x.click();
    });
  }
})();
// 姿势快捷菜单注入到关节面板顶部
(function injectPoseMenu(){
  const sec = document.createElement('div');
  sec.className = 'sec';
  sec.innerHTML = '<h3>6 个典型姿势（点击加载，900ms 过渡并受限速约束）</h3><div class="seg" id="poseMenu" style="flex-wrap:wrap;gap:4px"></div>';
  const first = el('panel-joints').firstElementChild;
  el('panel-joints').insertBefore(sec, first);
  renderPoseMenu();
})();
requestAnimationFrame(frame);
