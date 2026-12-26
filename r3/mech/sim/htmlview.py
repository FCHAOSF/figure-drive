"""SIM-M r3 · 自包含交互 HTML（canvas 2D + 手写正交投影，无外部依赖）"""
import os
import json
import numpy as np
from . import config as C
from . import poses as P

_HTML = r"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<title>FigureDrive · 全身外骨骼 25 执行器 · 26 s 仿真</title>
<style>
:root{--ink:#1b2227;--mut:#5d6a73;--line:#dfe5ea;--acc:#0b5c8a;--bad:#b3261e;--warn:#d9901a}
*{box-sizing:border-box}
body{margin:0;background:#eef1f4;color:var(--ink);font:14px/1.65 "Noto Sans CJK SC","PingFang SC","Microsoft YaHei",sans-serif}
.wrap{max-width:1140px;margin:0 auto;background:#fff;box-shadow:0 1px 4px rgba(0,0,0,.1)}
header{padding:16px 24px 10px;border-bottom:3px solid #1b2227}
h1{margin:0 0 3px;font-size:19px}
.sub{color:var(--mut);font-size:12.5px}
.stage{display:flex;gap:10px;padding:12px 16px}
#cv{flex:1;background:#fafbfc;border:1px solid var(--line);border-radius:4px;touch-action:none;cursor:grab}
.side{width:246px;display:flex;flex-direction:column;gap:7px}
.card{border:1px solid var(--line);border-radius:4px;padding:7px 9px;font-size:12.5px;background:#fcfdfe}
.card b{display:block;font-size:10.5px;color:var(--mut);font-weight:600;letter-spacing:.06em;margin-bottom:2px}
.bar{height:6px;background:#e6ebef;border-radius:3px;overflow:hidden;margin-top:3px}
.bar i{display:block;height:100%;background:var(--acc);width:0%}
.grp{display:flex;align-items:center;gap:5px;margin:2px 0;font-size:11px}
.grp span:first-child{width:34px;color:var(--mut)}
.grp .bar{flex:1;margin:0}
.ctrl{display:flex;align-items:center;gap:9px;padding:8px 16px 14px}
button{font:inherit;font-size:12.5px;padding:4px 13px;border-radius:4px;border:1px solid #b9c6cf;background:#fff;cursor:pointer}
button:hover{background:#f2f6f9}
input[type=range]{flex:1}
.tag{display:inline-block;padding:0 6px;border-radius:3px;font-size:11px;background:#eef3f7;color:#4a5a66}
.ok{background:#e6f5ec;color:#1c6b3c}.warn{background:#fff6e0;color:#8a4b00}.bad{background:#fbeaea;color:#a12622}
footer{padding:10px 24px;background:#151a1e;color:#93a3ae;font-size:11.5px}
</style></head><body><div class="wrap">
<header>
 <h1>FigureDrive · 全身外骨骼贴身驱动 + 自转底盘 · 25 执行器</h1>
 <div class="sub">1/10 手办 200 mm / 260 g ｜ 24 个手办关节 + 1 自转 ｜ 26 s ｜ 可拖动旋转视角、拖时间轴</div>
</header>
<div class="stage">
 <canvas id="cv" width="740" height="560"></canvas>
 <div class="side">
  <div class="card"><b>当前时刻</b><span id="t" style="font-size:17px;font-variant-numeric:tabular-nums">0.00</span> s
    <div><span class="tag" id="phase">A 站立律动</span></div></div>
  <div class="card"><b>最大需求扭矩</b><div id="tq" style="font-weight:600;font-size:12px"></div>
    <div class="bar"><i id="tqb"></i></div><div id="tqv" style="font-size:11px;color:#5d6a73"></div></div>
  <div class="card"><b>闭链 / 骨盆</b><div id="cl" style="font-size:12px"></div>
    <div class="bar"><i id="clb" style="background:#b3261e"></i></div></div>
  <div class="card"><b>各组活动度</b><div id="grps"></div></div>
  <div class="card" style="font-size:11px;color:#5d6a73">灰=手办本体；深色块=舵机模块；橙=夹口；
   棕色=脚垫；灰线=线缆。脚始终夹在台面上，骨盆位姿由闭链解出。</div>
 </div>
</div>
<div class="ctrl">
 <button id="pp">暂停</button>
 <input id="sc" type="range" min="0" max="100" value="0" step="0.1">
 <span class="tag" id="sp">1.0×</span>
 <button id="spd">变速</button>
 <button id="vw">视角</button>
</div>
<footer>数据由 sim/（Python + numpy）离线计算：25 关节正运动学 · 脚端闭链最小二乘 · 雅可比转置动力学 + 闭链载荷 · 胶囊体干涉。本页无外部依赖。</footer>
</div>
<script>
const GEO=__GEO__, Q=__Q__, TAU=__TAU__, PEL=__PEL__, RES=__RES__, EV=__EV__, DT=1/__FPS__;
const cv=document.getElementById('cv'),ctx=cv.getContext('2d');
let yaw=-0.62,pitch=0.26,frame=0,playing=true,speed=1;
const W=cv.width,H=cv.height,SC=1050,CX=W*0.50,CY=H*0.66;
const GN=['头','腰','左臂','右臂','左腿','右腿','自转'];
const GI=[[3,4],[1,2],[5,6,7,8,9],[10,11,12,13,14],[15,16,17,18,19],[20,21,22,23,24],[0]];
const GMAX=[[60,52],[35,36],[35,150,45,135,45],[35,150,45,135,45],[25,120,22,115,55],[25,120,22,115,55],[300]];
function mul(a,b){return [a[0]*b[0]+a[1]*b[3]+a[2]*b[6],a[0]*b[1]+a[1]*b[4]+a[2]*b[7],a[0]*b[2]+a[1]*b[5]+a[2]*b[8],
 a[3]*b[0]+a[4]*b[3]+a[5]*b[6],a[3]*b[1]+a[4]*b[4]+a[5]*b[7],a[3]*b[2]+a[4]*b[5]+a[5]*b[8],
 a[6]*b[0]+a[7]*b[3]+a[8]*b[6],a[6]*b[1]+a[7]*b[4]+a[8]*b[7],a[6]*b[2]+a[7]*b[5]+a[8]*b[8]];}
function mv(m,v){return [m[0]*v[0]+m[1]*v[1]+m[2]*v[2],m[3]*v[0]+m[4]*v[1]+m[5]*v[2],m[6]*v[0]+m[7]*v[1]+m[8]*v[2]];}
function Rx(a){const c=Math.cos(a),s=Math.sin(a);return [1,0,0,0,c,-s,0,s,c];}
function Ry(a){const c=Math.cos(a),s=Math.sin(a);return [c,0,s,0,1,0,-s,0,c];}
function Rz(a){const c=Math.cos(a),s=Math.sin(a);return [c,-s,0,s,c,0,0,0,1];}
function add(a,b){return [a[0]+b[0],a[1]+b[1],a[2]+b[2]];}
function sub(a,b){return [a[0]-b[0],a[1]-b[1],a[2]-b[2]];}
function scl(v,s){return [v[0]*s,v[1]*s,v[2]*s];}
function proj(p){const r=[Math.cos(yaw),-Math.sin(yaw),0],
 up=[-Math.sin(pitch)*Math.sin(yaw),-Math.sin(pitch)*Math.cos(yaw),Math.cos(pitch)];
 return [CX+(p[0]*r[0]+p[1]*r[1]+p[2]*r[2])*SC, CY-((p[0]*up[0]+p[1]*up[1]+p[2]*up[2])-0.205)*SC];}
function fk(qd){
 const d=Math.PI/180,g=GEO,P={},q=qd.map(v=>v*d);
 const Rb=Rz(q[0]);
 const pel=[PEL[frame][0]/1000,PEL[frame][1]/1000,PEL[frame][2]/1000];
 const Rpel=mul(Rx(pel[3]),Ry(pel[4]));
 P.pel=add([0,0,g.zh],pel);
 P.waist=add(P.pel,mv(Rpel,[0,0,g.lpel]));
 const Rt=mul(Rpel,mul(Rz(q[1]),Rx(q[2])));
 P.shc=add(P.waist,mv(Rt,[0,0,g.ltor]));
 P.neck=add(P.waist,mv(Rt,[0,0,g.znk-g.zw]));
 const Rh=mul(Rt,mul(Rz(q[3]),Rx(q[4])));
 P.head=add(P.neck,mv(Rh,[0,0,g.zhd-g.znk]));
 P.A={};P.L={};
 [['L',5,-1],['R',10,1]].forEach(([s,b0,sd])=>{
  const sh=add(P.shc,mv(Rt,[sd*(g.wsh+g.shout),0,0]));
  const Ru=mul(Rt,mul(Rz(q[b0]),mul(Rx(q[b0+1]),Ry(-sd*q[b0+2]))));
  const el=add(sh,mv(Ru,[0,0,-g.lup]));
  const Rf=mul(Ru,Rx(q[b0+3]));
  const wr=add(el,mv(Rf,[0,0,-g.lfo]));
  const Rha=mul(Rf,Rx(q[b0+4]));
  const hd=add(wr,mv(Rha,[0,0,-g.lhd]));
  P.A[s]={sh,el,wr,hd,Ru,Rf,Rt,sd};
 });
 [['L',15,-1],['R',20,1]].forEach(([s,b0,sd])=>{
  const hip=add(P.pel,mv(Rpel,[sd*(g.whp+g.hipout),0,0]));
  const Rth=mul(Rpel,mul(Rz(q[b0]),mul(Rx(q[b0+1]),Ry(-sd*q[b0+2]))));
  const kn=add(hip,mv(Rth,[0,0,-g.lth]));
  const Rsh=mul(Rth,Rx(-q[b0+3]));
  const an=add(kn,mv(Rsh,[0,0,-g.lsh]));
  const Rft=mul(Rsh,Rx(-q[b0+4]));
  const heel=add(an,mv(Rft,[-sd*g.pad,-g.fheel,-g.zank]));
  const toe=add(an,mv(Rft,[-sd*g.pad,g.ftoe,-g.zank]));
  P.L[s]={hip,kn,an,heel,toe,Rth,Rsh,Rft,sd};
 });
 return {P,Rb,Rpel,Rt};
}
function boxAt(c,h,R,col,edge){
 const cr=[];[-1,1].forEach(a=>[-1,1].forEach(b=>[-1,1].forEach(d=>cr.push(add(c,mv(R,[a*h[0],b*h[1],d*h[2]]))))));
 const F=[[0,1,3,2],[4,5,7,6],[0,1,5,4],[2,3,7,6],[0,2,6,4],[1,3,7,5]];
 const up=[-Math.sin(pitch)*Math.sin(yaw),-Math.sin(pitch)*Math.cos(yaw),Math.cos(pitch)];
 const dep=f=>{const q=f.map(i=>cr[i]);const m=[0,0,0];q.forEach(p=>{m[0]+=p[0]/4;m[1]+=p[1]/4;m[2]+=p[2]/4;});
   return (m[0]-c[0])*up[0]+(m[1]-c[1])*up[1]+(m[2]-c[2])*up[2];};
 F.map((f,i)=>[f,dep(f)]).sort((A,B)=>A[1]-B[1]).forEach(([f])=>poly(f.map(i=>cr[i]),col,edge));
}
function poly(pts,col,edge){ctx.beginPath();pts.forEach((p,i)=>{const s=proj(p);i?ctx.lineTo(s[0],s[1]):ctx.moveTo(s[0],s[1]);});
 ctx.closePath();ctx.fillStyle=col;ctx.fill();if(edge){ctx.strokeStyle=edge;ctx.lineWidth=0.8;ctx.stroke();}}
function seg(a,b,w,col,cap,z){ctx.strokeStyle=col;ctx.lineWidth=w;ctx.lineCap=cap||'round';
 ctx.beginPath();const A=proj(a),B=proj(b);ctx.moveTo(A[0],A[1]);ctx.lineTo(B[0],B[1]);ctx.stroke();}
function ballAt(p,r,col){const s=proj(p);ctx.beginPath();ctx.arc(s[0],s[1],r*SC,0,7);ctx.fillStyle=col;ctx.fill();}
function discAt(c,r,t,R,col,edge){const pts=[];for(let i=0;i<40;i++){const a=i/40*Math.PI*2;
 pts.push(add(c,mv(R,[Math.cos(a)*r,Math.sin(a)*r,-t/2])));}poly(pts,col,edge);}
function axBox(p0,p1,rad,col){
 const a=sub(p1,p0),L=Math.hypot(a[0],a[1],a[2]);if(L<1e-9){ballAt(p0,rad,col);return;}
 const u=scl(a,1/L);let t=[0,0,1];if(Math.abs(u[2])>0.9)t=[1,0,0];
 let v=[u[1]*t[2]-u[2]*t[1],u[2]*t[0]-u[0]*t[2],u[0]*t[1]-u[1]*t[0]];
 const n=Math.hypot(v[0],v[1],v[2]);v=scl(v,1/n);
 const w=[u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]];
 const R=[v[0],w[0],u[0],v[1],w[1],u[1],v[2],w[2],u[2]];
 boxAt(add(p0,scl(a,0.5)),[rad*1.15,rad*1.15,L/2+rad*0.6],R,col,'#141c21');
}
function draw(){
 ctx.clearRect(0,0,W,H);
 const q=Q[frame], sc=fk(q), P=sc.P, g=GEO, Rb=sc.Rb;
 // 桌面网格
 ctx.strokeStyle='#e5eaee';ctx.lineWidth=1;
 for(let i=-5;i<=5;i++){const a=i*0.06;
  seg([a,-0.30,-g.zt],[a,0.30,-g.zt],1,'#e5eaee','butt');seg([-0.30,a,-g.zt],[0.30,a,-g.zt],1,'#e5eaee','butt');}
 // 底座（不随自转）
 boxAt([0,0,-g.zt+g.bh/2],[g.bw/2,g.bw/2,g.bh/2],[1,0,0,0,1,0,0,0,1],'#eef1f3','#93a4ae');
 boxAt([0,0,(-g.zt+g.bh-g.tt)/2],[0.048,0.048,(-g.tt+g.zt-g.bh)/2],[1,0,0,0,1,0,0,0,1],'#cfd8dc','#7a8b95');
 discAt([0,0,-g.tt/2],g.td/2,g.tt,Rb,'#aebcc4','#546e7a');
 // 立柱 / 电控舱
 const ct=mv(Rb,[0,g.coly,g.coltop/2]);
 boxAt(ct,[g.colw/2,g.colw/2,g.coltop/2],Rb,'#c9d4db','#4e6472');
 boxAt(mv(Rb,[0,g.eby,g.ebz]),[g.ebx,g.ebdy,g.ebdz],Rb,'#8d9aa3','#3f5560');
 // 线缆
 const cab=(a,b)=>{seg(mv(Rb,a),mv(Rb,b),1.6,'#7f8c8d','round');};
 const pe=P.pel;
 ['L','R'].forEach(s=>{const a=P.A[s],l=P.L[s],sd=a.sd;
  const uS=mv(a.Rt,[sd,0,0]),uE=mv(a.Ru,[sd,0,0]),uF=mv(a.Rf,[sd,0,0]);
  // 手办肢体
  seg(mv(Rb,P.waist),mv(Rb,P.shc),g.rtor*2*SC,'#b7c5d0');
  seg(mv(Rb,P.shc),mv(Rb,P.neck),g.rtor*1.2*SC,'#b7c5d0');
  seg(mv(Rb,P.pel),mv(Rb,P.waist),0.024*SC,'#b7c5d0');
  seg(mv(Rb,a.sh),mv(Rb,a.el),g.ruar*2*SC,'#b7c5d0');
  seg(mv(Rb,a.el),mv(Rb,a.wr),g.rfar*2*SC,'#b7c5d0');
  seg(mv(Rb,a.wr),mv(Rb,a.hd),g.rfar*1.7*SC,'#b7c5d0');
  seg(mv(Rb,l.hip),mv(Rb,l.kn),g.rthi*2*SC,'#b7c5d0');
  seg(mv(Rb,l.kn),mv(Rb,l.an),g.rsha*2*SC,'#b7c5d0');
  seg(mv(Rb,l.heel),mv(Rb,l.toe),g.fwid*2*SC,'#b7c5d0');
  // 髋
  axBox(add(mv(Rb,l.hip),scl(mv(sc.Rpel,[sd,0,0]),0.010)),add(mv(Rb,l.hip),scl(mv(sc.Rpel,[sd,0,0]),0.010)),0.008*SC,'#2f3d45');
  axBox(mv(Rb,add(pe,mv(sc.Rpel,[sd*(0.030),-0.014,0.006]))),mv(Rb,add(pe,mv(sc.Rpel,[sd*(0.030),-0.014,0.028]))),0.008*SC,'#2f3d45');
  axBox(add(mv(Rb,l.hip),mv(sc.Rpel,[sd*0.010,-0.014,0.014])),add(mv(Rb,l.hip),mv(sc.Rpel,[sd*0.010,-0.014,-0.022])),0.008*SC,'#2f3d45');
  // 膝 / 踝 / 脚垫
  axBox(add(mv(Rb,l.kn),scl(mv(l.Rth,[sd,0,0]),g.rthi+0.010)),add(add(mv(Rb,l.kn),scl(mv(l.Rth,[sd,0,0]),g.rthi+0.010)),scl(mv(l.Rth,[sd,0,0]),0.020)),0.0095*SC,'#2f3d45');
  const anup=0.022;
  axBox(add(mv(Rb,l.an),add(scl(mv(l.Rsh,[sd,0,0]),g.rsha+0.009),mv(l.Rsh,[0,0,anup]))),
        add(add(mv(Rb,l.an),add(scl(mv(l.Rsh,[sd,0,0]),g.rsha+0.009),mv(l.Rsh,[0,0,anup]))),scl(mv(l.Rsh,[sd,0,0]),0.018)),0.0090*SC,'#2f3d45');
  seg(add(mv(Rb,l.heel),[0,0,0.006]),add(mv(Rb,l.toe),[0,0,0.006]),0.012*SC,'#5d4037');
  // 肩簇 / 肘 / 腕 / 手夹
  axBox(add(mv(Rb,a.sh),scl(mv(a.Rt,[sd,0,0]),0.006)),add(mv(Rb,a.sh),scl(mv(a.Rt,[sd,0,0]),0.032)),0.0095*SC,'#2f3d45');
  axBox(add(add(mv(Rb,a.el),scl(uE,g.ruar+0.004)),mv(a.Ru,[0,-0.004,0])),add(add(add(mv(Rb,a.el),scl(uE,g.ruar+0.004)),mv(a.Ru,[0,-0.004,0])),scl(uE,0.016)),0.0090*SC,'#2f3d45');
  axBox(add(mv(Rb,a.wr),scl(uF,g.rfar+0.009)),add(add(mv(Rb,a.wr),scl(uF,g.rfar+0.009)),scl(uF,0.016)),0.0085*SC,'#2f3d45');
  ballAt(mv(Rb,a.hd),0.0085*SC,'#e8963a');
  // 线缆
  cab(add(a.sh,scl(uS,0.006)),add(a.el,mv(a.Ru,[sd*0.011,-0.006,-0.004])));
  cab(add(a.el,mv(a.Ru,[sd*0.011,-0.006,-0.004])),add(a.wr,mv(a.Rf,[sd*0.010,-0.006,-0.002])));
  cab(add(l.hip,mv(sc.Rpel,[sd*0.010,-0.010,0.004])),add(l.kn,mv(l.Rth,[sd*0.011,-0.008,-0.003])));
  cab(add(l.kn,mv(l.Rth,[sd*0.011,-0.008,-0.003])),add(l.an,mv(l.Rsh,[sd*0.010,-0.007,-0.002])));
 });
 ballAt(mv(Rb,P.head),g.rhea*SC,'#b7c5d0');
 // 头模块（yaw 上置）
 const hy=add(mv(Rb,P.shc),mv(sc.Rt,[0,-0.014,0.028]));
 axBox(add(mv(Rb,P.neck),mv(sc.Rt,[0,-0.008,-0.004])),add(mv(Rb,P.neck),mv(sc.Rt,[0,-0.008,0.020])),0.0085*SC,'#2f3d45');
 // 腰托
 const zb=pe[2]+0.012;
 seg(mv(Rb,[0,g.coly,zb]),mv(Rb,[0,Math.min(g.coly+0.045,pe[1]-0.040),zb]),0.016*SC,'#c9d4db');
 seg(mv(Rb,[0,Math.min(g.coly+0.045,pe[1]-0.040),zb]),mv(Rb,[pe[0],pe[1]-0.014,pe[2]+0.002]),0.019*SC,'#c9d4db');
 // 背包架
 seg(mv(Rb,add(P.waist,mv(sc.Rt,[0,-g.rtor-0.009,0.024]))),mv(Rb,add(P.shc,mv(sc.Rt,[0,-g.rtor-0.009,-0.004]))),0.015*SC,'#c9d4db');
 // 重心
 const cm=comOf(q,sc);
 const cp=proj(add(mv(Rb,cm),[0,0,0]));
 ctx.strokeStyle='#c62828';ctx.lineWidth=1.4;ctx.beginPath();ctx.arc(cp[0],cp[1],4.5,0,7);ctx.stroke();
}
function montage(u){const t=Math.abs(u[2])>0.9?[1,0,0]:[0,0,1];
 const v=[u[1]*t[2]-u[2]*t[1],u[2]*t[0]-u[0]*t[2],u[0]*t[1]-u[1]*t[0]];
 const n=Math.hypot(v[0],v[1],v[2])||1;const w=[u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]];
 return [u[0],w[0],v[0],u[1],w[1],v[1],u[2],w[2],v[2]];}
function comOf(q,sc){
 const P=sc.P,g=GEO,m=g.mass;let s=[0,0,0],M=0;
 const put=(p,mm)=>{s[0]+=p[0]*mm;s[1]+=p[1]*mm;s[2]+=p[2]*mm;M+=mm;};
 put([0,0,-g.zt+g.bh/2],m.base);
 put([0,0,-g.tt/2],m.plate);
 put(mv(sc.Rb,[0,g.coly,g.coltop/2]),m.col);
 put(mv(sc.Rb,[0,g.eby,g.ebz]),m.ebox);
 put(P.pel,m.mpel);put(add(P.waist,mv(sc.Rt,[0,0,0.45*g.ltor])),m.mtor);
 put(P.head,m.mhd);
 ['L','R'].forEach(s2=>{const a=P.A[s2],l=P.L[s2],sd=a.sd;
  put(a.sh,m.msh);put(add(a.sh,scl(sub(a.el,a.sh),0.45)),m.mua);put(a.el,m.msv);
  put(add(a.el,scl(sub(a.wr,a.el),0.4)),m.mfa);put(a.wr,m.msv);put(a.hd,m.mha);
  put(add(l.hip,mv(sc.Rpel,[sd*0.018,0.010,0.012])),m.mhip);
  put(add(l.hip,scl(sub(l.kn,l.hip),0.45)),m.mth);put(l.kn,m.msv);
  put(add(l.kn,scl(sub(l.an,l.kn),0.42)),m.msh2);
  put(add(l.heel,scl(sub(l.toe,l.heel),0.5)),m.mft);
 });
 return [s[0]/M,s[1]/M,s[2]/M];
}
function ui(){
 const t=frame*DT, q=Q[frame];
 document.getElementById('t').textContent=t.toFixed(2);
 let lab=EV[0][1];EV.forEach(e=>{if(t>=e[0])lab=e[1];});
 document.getElementById('phase').textContent=lab;
 const tr=TAU[frame];let jm=0,mx=-1;
 for(let j=0;j<25;j++){if(tr[j]>mx){mx=tr[j];jm=j;}}
 const stall=[...Array(25)].map((_,j)=>j==0?3.0:(j==1||j==2?1.5:0.15));
 document.getElementById('tq').textContent=__NAMES__[jm]+'  '+mx.toFixed(3)+' N·m';
 document.getElementById('tqb').style.width=Math.min(100,mx/0.15*100).toFixed(0)+'%';
 const mg=stall[jm]/mx;
 document.getElementById('tqv').innerHTML= mg>=1.5?'<span class="tag ok">余量 '+mg.toFixed(2)+'×</span>':
   (mg>=1.2?'<span class="tag warn">贴线 '+mg.toFixed(2)+'×</span>':'<span class="tag bad">不足 '+mg.toFixed(2)+'×</span>');
 const r=RES[frame];
 document.getElementById('cl').textContent='残差 '+r.toFixed(1)+' mm ｜ 骨盆 z '+PEL[frame][2].toFixed(0)+' mm';
 document.getElementById('clb').style.width=Math.min(100,r/10*100).toFixed(0)+'%';
 let h='';
 for(let i=0;i<7;i++){
  let a=0;GI[i].forEach((j,k)=>{a=Math.max(a,Math.abs(q[j])/GMAX[i][k]);});
  h+='<div class="grp"><span>'+GN[i]+'</span><span class="bar"><i style="width:'+Math.min(100,a*100).toFixed(0)+'%'+
     (a>0.25?'':' background:#90a4ae')+'"></i></span></div>';
 }
 document.getElementById('grps').innerHTML=h;
 document.getElementById('sc').value=(frame/(Q.length-1)*100).toFixed(1);
}
let last=performance.now();
function loop(now){const dt=(now-last)/1000;last=now;
 if(playing){frame=(frame+Math.max(1,Math.round(dt/DT*speed)))%Q.length;}
 draw();ui();requestAnimationFrame(loop);}
document.getElementById('pp').onclick=e=>{playing=!playing;e.target.textContent=playing?'暂停':'播放';};
document.getElementById('spd').onclick=e=>{speed=speed>=2?0.5:speed*2;document.getElementById('sp').textContent=speed.toFixed(1)+'×';};
document.getElementById('sc').oninput=e=>{frame=Math.round(e.target.value/100*(Q.length-1));};
document.getElementById('vw').onclick=()=>{yaw=-0.62;pitch=0.26;};
let drag=null;
cv.addEventListener('pointerdown',e=>{drag=[e.clientX,e.clientY];cv.style.cursor='grabbing';});
cv.addEventListener('pointermove',e=>{if(!drag)return;
 yaw+=(e.clientX-drag[0])*0.008;pitch=Math.max(-0.05,Math.min(0.95,pitch+(e.clientY-drag[1])*0.004));
 drag=[e.clientX,e.clientY];});
window.addEventListener('pointerup',()=>{drag=null;cv.style.cursor='grab';});
requestAnimationFrame(loop);
</script></body></html>
"""


def make(d, path, fps_out=30):
    t, Q, tau = d['t'], d['Q'], d['tau']
    step = max(1, int(round(1.0 / (t[1] - t[0]) / fps_out)))
    Qs = np.round(Q[::step], 1)
    Ts = np.array([[float(abs(tau[k, j]) + C.FRIC[j]) for j in range(C.NJ)]
                   for k in range(0, len(t), step)])
    g = C.link_geometry(C.H_NOM)
    ms = C.mass_of(C.H_NOM, C.M_NOM)
    srv = C.SERVO['SCS0009']['mass']
    geo = dict(
        zt=C.Z_TABLE, bh=C.BASE_H, bw=C.BASE_W, td=C.TT_D, tt=C.TT_T,
        coly=C.COLUMN_Y, colw=C.COLUMN_W, coltop=C.COLUMN_TOP,
        eby=(C.EB_Y0 + C.EB_Y1) / 2, ebz=(C.EB_Z0 + C.EB_Z1) / 2,
        ebdy=(C.EB_Y0 - C.EB_Y1) / 2, ebz_=None, ebdz=(C.EB_Z1 - C.EB_Z0) / 2,
        ebx=C.EB_X,
        zh=g['z_hip'], zw=g['z_waist'], znk=g['z_neck'], zhd=g['z_head'], zank=g['z_ankle'],
        lpel=g['l_pelvis'], ltor=g['l_torso'], lup=g['l_upper'], lfo=g['l_fore'],
        lhd=g['l_hand'], lth=g['l_thigh'], lsh=g['l_shank'],
        whp=g['hip_half'], wsh=g['sh_half'], rtor=g['r_torso'], rhea=g['r_head'],
        ruar=g['r_uarm'], rfar=g['r_farm'], rthi=g['r_thigh'], rsha=g['r_shank'],
        fheel=g['foot_heel'], ftoe=g['foot_toe'], fwid=g['foot_w'],
        pad=C.PAD_OFF, hipout=C.REV['hip_out'], shout=C.REV['sh_out'],
        mass=dict(base=C.MASS['base'], plate=C.MASS['plate'], col=C.MASS['frame'],
                  ebox=C.MASS['ebox'], mpel=ms['pelvis'] + C.MASS['m4_pelvis'],
                  mtor=ms['torso'] + C.MASS['m6_thorax'], mhd=ms['head'],
                  mua=ms['uarm'], mfa=ms['farm'], mha=ms['hand'],
                  mth=ms['thigh'], msh2=ms['shank'], mft=ms['foot'] + C.MASS['m10_pad'],
                  msh=3 * srv, msv=srv, mhip=3 * srv),
    )
    geo.pop('ebz_', None)
    pel = np.round(np.column_stack([d['pel'][:, :3] * 1000,
                                    d['pel'][:, 3], d['pel'][:, 4]])[::step], 3)
    html = (_HTML.replace('__GEO__', json.dumps(geo))
                 .replace('__Q__', json.dumps(Qs.tolist()))
                 .replace('__TAU__', json.dumps(np.round(Ts, 4).tolist()))
                 .replace('__PEL__', json.dumps(pel.tolist()))
                 .replace('__RES__', json.dumps(np.round(d['resid'][::step] * 1000, 2).tolist()))
                 .replace('__NAMES__', json.dumps([n.replace('J.', '') for n in C.JNAMES],
                                                  ensure_ascii=False))
                 .replace('__FPS__', str(fps_out))
                 .replace('__EV__', json.dumps([[float(a), b] for a, b in P.dance_events()],
                                               ensure_ascii=False)))
    with open(path, 'w', encoding='utf-8') as f:
        f.write(html)
    print('  ->', os.path.basename(path), f'{len(html) / 1024:.0f} KB')
