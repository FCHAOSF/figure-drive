"""SIM-M · 生成自包含 HTML 交互动画（无外部依赖，canvas 2D + 手写正交投影）"""
import os
import json
import numpy as np
from . import config as C
from . import kinematics as K
from . import poses as P


_HTML = r"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<title>FigureDrive · 外骨骼 + 转台 13DOF 舞蹈仿真</title>
<style>
 :root{--ink:#1b2227;--mut:#5d6a73;--line:#dfe5ea;--acc:#0b5c8a}
 *{box-sizing:border-box}
 body{margin:0;background:#eef1f4;color:var(--ink);font:14px/1.7 "Noto Sans CJK SC","PingFang SC","Microsoft YaHei",sans-serif}
 .wrap{max-width:1080px;margin:0 auto;background:#fff;box-shadow:0 1px 4px rgba(0,0,0,.1)}
 header{padding:18px 26px 12px;border-bottom:3px solid #1b2227}
 h1{margin:0 0 4px;font-size:20px}
 .sub{color:var(--mut);font-size:12.5px}
 .stage{display:flex;gap:8px;padding:14px 18px}
 #cv{flex:1;background:#fafbfc;border:1px solid var(--line);border-radius:4px;touch-action:none;cursor:grab}
 .side{width:250px;display:flex;flex-direction:column;gap:8px}
 .card{border:1px solid var(--line);border-radius:4px;padding:8px 10px;font-size:12.5px;background:#fcfdfe}
 .card b{display:block;font-size:11px;color:var(--mut);font-weight:600;letter-spacing:.06em}
 .bar{height:7px;background:#e6ebef;border-radius:4px;overflow:hidden;margin-top:4px}
 .bar i{display:block;height:100%;background:var(--acc);width:0}
 .ctrl{display:flex;align-items:center;gap:10px;padding:10px 18px 16px}
 button{font:inherit;font-size:12.5px;padding:5px 14px;border-radius:4px;border:1px solid #b9c6cf;background:#fff;cursor:pointer}
 button:hover{background:#f2f6f9}
 input[type=range]{flex:1}
 .tag{display:inline-block;padding:1px 7px;border-radius:3px;font-size:11.5px;background:#eef3f7;color:#4a5a66}
 .ok{background:#e6f5ec;color:#1c6b3c}.warn{background:#fff6e0;color:#8a4b00}.bad{background:#fbeaea;color:#a12622}
 footer{padding:12px 26px;background:#151a1e;color:#93a3ae;font-size:11.5px}
</style></head><body><div class="wrap">
<header>
 <h1>FigureDrive · 外骨骼贴身驱动 + 可旋转底盘 · 13 DOF 舞蹈仿真</h1>
 <div class="sub">名义手办 1/10、200 mm / 260 g ｜ 20 s / 100 BPM ｜ 12 关节 + 转台 ｜ 正交投影，可拖动旋转视角</div>
</header>
<div class="stage">
 <canvas id="cv" width="720" height="540"></canvas>
 <div class="side">
  <div class="card"><b>当前时刻</b><span id="t" style="font-size:18px;font-variant-numeric:tabular-nums">0.00</span> s
    <div style="margin-top:2px"><span class="tag" id="phase">A 基础律动</span></div></div>
  <div class="card"><b>最大需求扭矩</b><div id="tq" style="font-weight:600"></div>
    <div class="bar"><i id="tqb"></i></div>
    <div id="tqv" style="font-size:11.5px;color:#5d6a73;margin-top:3px"></div></div>
  <div class="card"><b>重心偏心（转台）</b><div id="com" style="font-weight:600"></div>
    <div class="bar"><i id="comb" style="background:#c62828"></i></div></div>
  <div class="card"><b>说明</b>灰=手办本体；深灰块=外骨骼舵机；橙=夹口。
    肩 pitch 拖到底部是"贴线"关节，见 report §5。</div>
 </div>
</div>
<div class="ctrl">
 <button id="pp">暂停</button>
 <input id="sc" type="range" min="0" max="100" value="0" step="0.1">
 <span class="tag" id="sp">1.0×</span>
 <button id="spd">变速</button>
</div>
<footer>数据由 sim/（Python + numpy）离线计算：正运动学 · 雅可比转置动力学 · 胶囊体干涉 · 支撑多边形校核。本页无外部依赖。</footer>
</div>
<script>
const GEO = __GEO__;
const Q = __Q__;          // [帧][13]
const DT = 1/__FPS__;
const EV = __EV__;
const cv = document.getElementById('cv'), ctx = cv.getContext('2d');
let yaw = -40*Math.PI/180, pitch = 15*Math.PI/180, frame = 0, playing = true, speed = 1;
const W = cv.width, H = cv.height, SC = 1000, CX = W*0.5, CY = H*0.60;

function mul(a,b){return [a[0]*b[0]+a[1]*b[3]+a[2]*b[6],a[0]*b[1]+a[1]*b[4]+a[2]*b[7],a[0]*b[2]+a[1]*b[5]+a[2]*b[8],
 a[3]*b[0]+a[4]*b[3]+a[5]*b[6],a[3]*b[1]+a[4]*b[4]+a[5]*b[7],a[3]*b[2]+a[4]*b[5]+a[5]*b[8],
 a[6]*b[0]+a[7]*b[3]+a[8]*b[6],a[6]*b[1]+a[7]*b[4]+a[8]*b[7],a[6]*b[2]+a[7]*b[5]+a[8]*b[8]];}
function mv(m,v){return [m[0]*v[0]+m[1]*v[1]+m[2]*v[2], m[3]*v[0]+m[4]*v[1]+m[5]*v[2], m[6]*v[0]+m[7]*v[1]+m[8]*v[2]];}
function Rx(a){const c=Math.cos(a),s=Math.sin(a);return [1,0,0,0,c,-s,0,s,c];}
function Ry(a){const c=Math.cos(a),s=Math.sin(a);return [c,0,s,0,1,0,-s,0,c];}
function Rz(a){const c=Math.cos(a),s=Math.sin(a);return [c,-s,0,s,c,0,0,0,1];}
function add(a,b){return [a[0]+b[0],a[1]+b[1],a[2]+b[2]];}
function scl(v,s){return [v[0]*s,v[1]*s,v[2]*s];}
function zAxisX(R){return [R[1],R[4],R[7], R[2],R[5],R[8], R[0],R[3],R[6]];} // 让局部 z 对齐该系的 x 轴
function proj(p){
  const r=[Math.cos(yaw),-Math.sin(yaw),0], up=[-Math.sin(pitch)*Math.sin(yaw),-Math.sin(pitch)*Math.cos(yaw),Math.cos(pitch)];
  const x=(p[0])*r[0]+(p[1])*r[1]+(p[2])*r[2];
  const y=(p[0])*up[0]+(p[1])*up[1]+(p[2])*up[2];
  return [CX + x*SC, CY - (y-0.21)*SC];
}
const GEO2 = GEO;
function fk(qd){
  const d=Math.PI/180, g=GEO2, P={}, q=qd.map(v=>v*d);
  const Rb=Rz(q[12]), zt=g.zt;
  const T=p=>add(mv(Rb,p),[0,0,zt]);
  P.table=[0,0,zt];
  P.colb=T([0,g.coly,0]); P.colt=T([0,g.coly,g.coltop]);
  P.ebox=T([0,g.eboxY,g.eboxZ]);
  P.waist=T([0,0,g.zw]);
  const Rt=mul(Rb,mul(Rz(q[0]),Rx(q[1])));
  P.shc=add(P.waist,mv(Rt,[0,0,g.ltor]));
  P.neck=add(P.waist,mv(Rt,[0,0,g.znk-g.zw]));
  const Rh=mul(Rt,mul(Rz(q[2]),Rx(q[3])));
  P.head=add(P.neck,mv(Rh,[0,0,g.zhd-g.znk]));
  P.headtop=add(P.head,mv(Rh,[0,0,g.rhead]));
  P.arm={};
  [['L',4,-1],['R',8,1]].forEach(([s,b0,sd])=>{
    const sh=add(P.shc,mv(Rt,[sd*g.wsh,0,0]));
    const Ru=mul(Rt,mul(Rx(q[b0]),Ry(-sd*q[b0+1])));
    const el=add(sh,mv(Ru,[0,0,-g.lup]));
    const Rf=mul(Ru,Rx(q[b0+2]));
    const wr=add(el,mv(Rf,[0,0,-g.lfo]));
    const Rh2=mul(Rf,Rx(q[b0+3]));
    const hd=add(wr,mv(Rh2,[0,0,-g.lhd]));
    P.arm[s]={sh,el,wr,hd,Ru,Rf,Rt,sd};
  });
  return {P,Rb,Rt};
}
function seg(a,b,w,col,cap){
  const A=proj(a),B=proj(b);
  ctx.strokeStyle=col; ctx.lineWidth=w; ctx.lineCap=cap||'round';
  ctx.beginPath(); ctx.moveTo(A[0],A[1]); ctx.lineTo(B[0],B[1]); ctx.stroke();
}
function poly(pts,col,edge){
  ctx.beginPath(); pts.forEach((p,i)=>{const s=proj(p); i?ctx.lineTo(s[0],s[1]):ctx.moveTo(s[0],s[1]);});
  ctx.closePath(); ctx.fillStyle=col; ctx.fill();
  if(edge){ctx.strokeStyle=edge;ctx.lineWidth=1;ctx.stroke();}
}
function boxAt(c,h,R,col,edge){
  const cr=[];[-1,1].forEach(a=>[-1,1].forEach(b=>[-1,1].forEach(d=>cr.push(add(c,mv(R,[a*h[0],b*h[1],d*h[2]]))))));
  const F=[[0,1,3,2],[4,5,7,6],[0,1,5,4],[2,3,7,6],[0,2,6,4],[1,3,7,5]];
  const up=[-Math.sin(pitch)*Math.sin(yaw),-Math.sin(pitch)*Math.cos(yaw),Math.cos(pitch)];
  const dep=f=>{const q=f.map(i=>cr[i]);const mx=q.reduce((a,p)=>add(a,p),[0,0,0]);return (mx[0]/4-c[0])*up[0]+(mx[1]/4-c[1])*up[1]+(mx[2]/4-c[2])*up[2];};
  F.map((f,i)=>[f,dep(f)]).sort((A,B)=>A[1]-B[1]).forEach(([f])=>poly(f.map(i=>cr[i]),col,edge));
}
function discAt(c,r,t,R,col,edge){
  const pts=[];for(let i=0;i<24;i++){const a=i/24*Math.PI*2;pts.push(add(c,mv(R,[Math.cos(a)*r,Math.sin(a)*r,-t/2])));}
  poly(pts,col,edge);
}
function draw(){
  ctx.clearRect(0,0,W,H);
  const sc=fk(Q[frame]), P=sc.P, g=GEO2, Rb=sc.Rb;
  // 地面网格
  ctx.strokeStyle='#e3e8ec'; ctx.lineWidth=1;
  for(let i=-4;i<=4;i++){const a=i*0.055; seg([a,-0.3,0],[a,0.3,0],1,'#e3e8ec','butt'); seg([-0.3,a,0],[0.3,a,0],1,'#e3e8ec','butt');}
  // 底座
  boxAt([0,0,g.bh/2],[g.bw/2,g.bw/2,g.bh/2],[1,0,0,0,1,0,0,0,1],'#eff2f4','#a8b6bf');
  boxAt([0,0,(g.bh+g.zt-g.tt)/2],[0.05,0.05,(g.zt-g.tt-g.bh)/2],[1,0,0,0,1,0,0,0,1],'#cfd8dc','#8b9aa4');
  discAt([0,0,g.zt-g.tt/2],g.td/2,g.tt,Rb,'#b4c2ca','#6b7c86');
  // 立柱 + 电控舱 + 腰托 / 肩轭
  boxAt(add([0,0,g.zt],mv(Rb,[0,g.coly,g.coltop/2])),[g.colw/2,g.colw/2,g.coltop/2],Rb,'#d7dee3','#8b9aa4');
  boxAt(P.ebox,[0.045,0.023,0.05],Rb,'#8d9aa3','#455a64');
  seg(add(P.waist,mv(Rb,[0,g.coly,-0.06])),add(P.waist,[0,-g.rtor,0]),7,'#cfd8dc');
  // 手办
  const fig='#b9c7d1', fe='#6f8290';
  const hip=[0,0,g.zt+0.53*g.H];
  [-1,1].forEach(sx=>{seg(add(hip,mv(Rb,[sx*0.032,0,0])),add([0,0,g.zt+0.004],mv(Rb,[sx*0.034,0.004,0.010])),0.030*g.H*2*SC,'#c6d2da');});
  seg(P.waist,P.shc,g.rtor*2*SC,'#b9c7d1');
  seg(P.shc,P.neck,g.rtor*1.1*SC,'#b9c7d1');
  ctx.beginPath();const hc=proj(P.head);ctx.arc(hc[0],hc[1],g.rhead*SC,0,7);ctx.fillStyle=fig;ctx.fill();ctx.strokeStyle=fe;ctx.lineWidth=1;ctx.stroke();
  ['L','R'].forEach(s=>{const a=P.arm[s];
    seg(a.sh,a.el,g.rarm*2*SC,'#b9c7d1'); seg(a.el,a.wr,g.rfo*2*SC,'#b9c7d1'); seg(a.wr,a.hd,g.rfo*1.7*SC,'#b9c7d1');
  });
  // 外骨骼舵机
  ['L','R'].forEach(s=>{const a=P.arm[s], sd=a.sd;
    const uS=mv(a.Rt,[sd,0,0]), uE=mv(a.Ru,[sd,0,0]), uW=mv(a.Rf,[sd,0,0]);
    const b0=add(a.sh,scl(uS,g.rarm+0.012));
    boxAt(add(b0,scl(uS,0.0125)),[0.010,0.010,0.0225],zAxisX(a.Rt),'#37474f','#1c2529');
    const y0=add(a.el,scl(uE,g.rarm+0.012));
    boxAt(add(y0,scl(uE,0.005)),[0.010,0.010,0.015],zAxisX(a.Ru),'#37474f','#1c2529');
    const w0=add(a.wr,scl(uW,g.rfo+0.012));
    boxAt(add(w0,scl(uW,0.005)),[0.010,0.010,0.015],zAxisX(a.Rf),'#37474f','#1c2529');
    ctx.beginPath();const h=proj(a.hd);ctx.arc(h[0],h[1],0.009*SC,0,7);ctx.fillStyle='#f0a030';ctx.fill();
  });
  // 重心投影
  const cm=comOf(Q[frame]);
  const cp=proj([cm[0],cm[1],0.002]);
  ctx.strokeStyle='#c62828';ctx.lineWidth=1.6;
  ctx.beginPath();ctx.arc(cp[0],cp[1],5,0,7);ctx.stroke();
  ctx.beginPath();ctx.moveTo(cp[0]-8,cp[1]);ctx.lineTo(cp[0]+8,cp[1]);ctx.moveTo(cp[0],cp[1]-8);ctx.lineTo(cp[0],cp[1]+8);ctx.stroke();
}
// 重心：用固定质量表近似（与 Python 同一套参数）
function comOf(q){
  const sc=fk(q), P=sc.P, g=GEO2, m=g.mass;
  let sx=0,sy=0,sz=0,M=0;
  const put=(p,mm)=>{sx+=p[0]*mm;sy+=p[1]*mm;sz+=p[2]*mm;M+=mm;};
  put([0,0,g.bh/2], m.base);
  put([0,0,g.zt-g.tt/2], m.plate);
  put(mv(sc.Rb,[0,g.coly,g.zt+0.14]), m.hh);
  put(P.ebox, m.ebox);
  put([0,0,g.zt+0.33*g.H], m.mlower);
  put(add(P.waist,mv(sc.Rt,[0,0,0.55*g.ltor])), m.mtor+0.01);
  put(P.head, m.mhd+0.008);
  ['L','R'].forEach(s=>{const a=P.arm[s];
    put(add(a.sh,mv(a.Rt,[a.sd*(g.rarm+0.0225),0,0])), m.srv+0.006);
    put([(a.sh[0]+a.el[0])/2,(a.sh[1]+a.el[1])/2,(a.sh[2]+a.el[2])/2], m.uarm+0.006);
    put(a.el, m.srv+0.005);
    put([(a.el[0]+a.wr[0])/2,(a.el[1]+a.wr[1])/2,(a.el[2]+a.wr[2])/2], m.farm+0.005);
    put(a.wr, m.srv+0.004);
    put(a.hd, m.hand+0.004);
  });
  return [sx/M,sy/M,sz/M];
}
function ui(){
  const t=frame*DT;
  document.getElementById('t').textContent=t.toFixed(2);
  let lab=EV[0][1]; EV.forEach(e=>{if(t>=e[0])lab=e[1];});
  document.getElementById('phase').textContent=lab;
  const q=Q[frame];
  const FRIC=[0.1,0.1,0.06,0.06,0.08,0.08,0.08,0.04,0.08,0.08,0.08,0.04,0.1];
  const NM=['腰yaw','腰pitch','头yaw','头pitch','左肩p','左肩r','左肘','左腕','右肩p','右肩r','右肘','右腕','转台'];
  const TQ=__TAU__;
  let jm=0,mx=-1; for(let j=0;j<13;j++){if(TQ[frame][j]>mx){mx=TQ[frame][j];jm=j;}}
  document.getElementById('tq').textContent=NM[jm]+'  '+mx.toFixed(3)+' N·m';
  document.getElementById('tqb').style.width=(mx/0.15*100).toFixed(0)+'%';
  document.getElementById('tqv').innerHTML=(jm==4||jm==8)?'<span class="tag warn">贴线：余量 1.34×</span>':'<span class="tag ok">余量 ≥1.6×</span>';
  const cm=comOf(q); const r=Math.hypot(cm[0],cm[1])*1000;
  document.getElementById('com').textContent=r.toFixed(1)+' mm';
  document.getElementById('comb').style.width=(r/15*100).toFixed(0)+'%';
  document.getElementById('sc').value=(frame/(Q.length-1)*100).toFixed(1);
}
let last=performance.now();
function loop(now){
  const dt=(now-last)/1000; last=now;
  if(playing){ frame=(frame+Math.round(dt/DT*speed))%Q.length; }
  draw(); ui();
  requestAnimationFrame(loop);
}
document.getElementById('pp').onclick=e=>{playing=!playing;e.target.textContent=playing?'暂停':'播放';};
document.getElementById('spd').onclick=e=>{speed=speed>=2?0.5:(speed*2);document.getElementById('sp').textContent=speed.toFixed(1)+'×';};
document.getElementById('sc').oninput=e=>{frame=Math.round(e.target.value/100*(Q.length-1));};
let drag=null;
cv.addEventListener('pointerdown',e=>{drag=[e.clientX,e.clientY];cv.style.cursor='grabbing';});
cv.addEventListener('pointermove',e=>{ if(!drag)return;
  yaw+=(e.clientX-drag[0])*0.008; pitch=Math.max(-0.1,Math.min(0.9,pitch+(e.clientY-drag[1])*0.004));
  drag=[e.clientX,e.clientY];});
window.addEventListener('pointerup',()=>{drag=null;cv.style.cursor='grab';});
requestAnimationFrame(loop);
</script></body></html>
"""


def make(d, path, fps_out=50):
    """把轨迹抽稀到 fps_out，连同几何常量内嵌进 HTML。"""
    t, Q, tau = d['t'], d['Q'], d['tau']
    step = max(1, int(round(1.0 / (t[1] - t[0]) / fps_out)))
    Qs = Q[::step]
    Ts = np.array([[float(abs(tau[k, j]) + C.JOINTS[j]['fric']) for j in range(13)]
                   for k in range(0, len(t), step)])
    g = C.link_geometry(C.H_NOM)
    masses = C.mass_of(C.H_NOM, C.M_NOM)
    rev = dict(shoulder_extra=0.0, waist_br_dz=0.0, stack_len=C.SHOULDER_STACK)
    geo = dict(
        zt=C.Z_TABLE, bh=C.BASE_H, bw=C.BASE_W, td=C.TURNTABLE_D, tt=C.TURNTABLE_T,
        coly=C.COLUMN_Y, colw=C.COLUMN_W, coltop=C.COLUMN_TOP,
        eboxY=(C.EBOX_Y0 + C.EBOX_Y1) / 2, eboxZ=(C.EBOX_Z0 + C.EBOX_Z1) / 2,
        H=g['H'], zw=g['z_waist'], ltor=g['l_torso'], znk=g['z_neck'], zhd=g['z_head'],
        lup=g['l_upper'], lfo=g['l_fore'], lhd=g['l_hand'], wsh=g['w_shoulder'],
        rtor=g['r_torso'], rhead=g['r_head'], rarm=g['r_arm'], rfo=g['r_fore'],
        mass=dict(base=C.M_FIX_BASE, plate=C.M_ROT_PLATE, hh=C.M_ROT_FRAME,
                  ebox=C.M_ROT_EBOX, mlower=masses['lower'], mtor=masses['torso_up'],
                  mhd=masses['head'], uarm=masses['upper_arm'], farm=masses['forearm'],
                  hand=masses['hand'], srv=C.SERVO['SCS0009']['mass']),
    )
    html = (_HTML.replace('__GEO__', json.dumps(geo))
                .replace('__Q__', json.dumps(np.round(Qs, 2).tolist()))
                .replace('__TAU__', json.dumps(np.round(Ts, 4).tolist()))
                .replace('__FPS__', str(fps_out))
                .replace('__EV__', json.dumps([list(e) for e in
                                               [(float(a), b) for a, b in P.dance_events()]])))
    with open(path, 'w', encoding='utf-8') as f:
        f.write(html)
    print('  ->', os.path.basename(path), f'{len(html)/1024:.0f} KB')
