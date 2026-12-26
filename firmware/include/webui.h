// 内嵌控制页（>=5KB，直接放在 flash，不依赖 LittleFS / 外部 CDN）
#pragma once

#include <Arduino.h>

static const char INDEX_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>FigureDrive 05 控制台</title>
<style>
:root{--bg:#0e1116;--card:#171c24;--line:#28313d;--fg:#e6edf3;--dim:#8b98a8;--acc:#4da3ff;--warn:#ffb020;--bad:#ff4d4f}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.5 system-ui,-apple-system,"Segoe UI",Roboto,"Helvetica Neue",sans-serif}
header{display:flex;align-items:center;justify-content:space-between;padding:12px 16px;border-bottom:1px solid var(--line);gap:12px;flex-wrap:wrap}
h1{font-size:16px;margin:0;letter-spacing:.5px}
.badge{font-size:12px;padding:2px 8px;border-radius:999px;border:1px solid var(--line);color:var(--dim)}
.badge.ok{color:#3ddc84;border-color:#1f6f45}
.badge.bad{color:#fff;background:var(--bad);border-color:var(--bad)}
main{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:12px;padding:12px;max-width:1080px;margin:0 auto}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:12px}
.card h2{font-size:13px;margin:0 0 10px;color:var(--dim);font-weight:600;text-transform:uppercase;letter-spacing:.08em}
.row{display:flex;align-items:center;gap:8px;margin:6px 0}
.row label{width:44px;color:var(--dim);font-size:12px}
input[type=range]{flex:1;accent-color:var(--acc)}
.val{font-variant-numeric:tabular-nums;min-width:64px;text-align:right;font-size:13px}
button{background:#222b36;color:var(--fg);border:1px solid var(--line);border-radius:8px;padding:8px 10px;cursor:pointer;font-size:13px}
button:hover{border-color:var(--acc)}
button.on{background:var(--acc);color:#04121f;border-color:var(--acc);font-weight:600}
button.estop{background:var(--bad);border-color:var(--bad);color:#fff;font-size:16px;font-weight:700;width:100%;padding:14px}
button.clear{width:100%;margin-top:8px;background:#222b36}
.grid3{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.bar{height:6px;background:#0b0f14;border-radius:4px;overflow:hidden;border:1px solid var(--line)}
.bar>i{display:block;height:100%;background:linear-gradient(90deg,#3ddc84,#ffb020,#ff4d4f);width:0}
details{margin-top:10px;border-top:1px solid var(--line);padding-top:8px}
summary{cursor:pointer;color:var(--dim);font-size:12px}
.calhead,.calrow{display:grid;grid-template-columns:52px repeat(4,1fr);gap:6px;align-items:center;margin:6px 0;font-size:12px}
.calhead span{color:var(--dim);font-size:11px}
.calrow b{font-weight:600;font-size:12px;color:var(--fg)}
.calrow input{width:100%;background:#0b0f14;border:1px solid var(--line);color:var(--fg);border-radius:6px;padding:6px;font:inherit}
#log{font:12px/1.4 ui-monospace,Menlo,monospace;color:var(--dim);height:84px;overflow:auto;background:#0b0f14;border:1px solid var(--line);border-radius:8px;padding:8px;margin-top:8px}
.dot{width:10px;height:10px;border-radius:50%;background:#2a3441;display:inline-block;vertical-align:middle}
.dot.beat{background:var(--acc);box-shadow:0 0 10px var(--acc)}
</style></head><body>
<header>
  <h1>FigureDrive 05 <span class="badge" id="fw">v0.5.0</span></h1>
  <div class="row" style="margin:0">
    <span class="badge" id="net">连接中</span>
    <span class="badge" id="stateBadge">运行</span>
  </div>
</header>
<main>
  <section class="card">
    <h2>急停 / 运行状态</h2>
    <button class="estop" id="btnStop">■ 急停（切断动作）</button>
    <button class="clear" id="btnClear">解除急停（保持当前位置）</button>
    <div class="row" style="margin-top:10px"><label>热度</label><div class="bar" style="flex:1"><i id="heatBar"></i></div><span class="val" id="heatTxt">0.00</span></div>
    <div class="row"><label>节拍</label><span class="dot" id="beat"></span><span class="val" id="bpmTxt">90 BPM</span></div>
    <button class="clear" id="btnHome">回零（两轴慢速到 0°）</button>
  </section>

  <section class="card">
    <h2>手动 / 跟随</h2>
    <div class="row"><label>水平</label><input type="range" id="slPan" min="-60" max="60" step="0.5"><span class="val" id="vPan">0.0°</span></div>
    <div class="row"><label>俯仰</label><input type="range" id="slPitch" min="-12" max="32" step="0.5"><span class="val" id="vPitch">0.0°</span></div>
    <div class="row"><label>速度</label><input type="range" id="slSpeed" min="5" max="100" step="1" value="40"><span class="val" id="vSpeed">40°/s</span></div>
    <div class="grid3">
      <button data-jog="pan,-5">水平 −5°</button>
      <button data-jog="pan,5">水平 +5°</button>
      <button data-jog="pitch,3">俯仰 +3°</button>
      <button data-jog="pitch,-3">俯仰 −3°</button>
      <button id="btnCenter">回中</button>
      <button id="btnRefresh">刷新</button>
    </div>
  </section>

  <section class="card">
    <h2>预设动作</h2>
    <div class="grid3" id="presets">
      <button data-preset="idle">待机呼吸</button>
      <button data-preset="center">静止回中</button>
      <button data-preset="sway">摇摆 8 字</button>
      <button data-preset="dance">节拍舞蹈</button>
      <button data-preset="greet">打招呼</button>
    </div>
    <div class="row" style="margin-top:10px"><label>BPM</label><input type="range" id="slBpm" min="40" max="160" step="1" value="90"><span class="val" id="vBpm">90</span></div>
  </section>

  <section class="card" style="grid-column:1/-1">
    <h2>标定（出厂 / 维修用）</h2>
    <details open>
      <summary>脉宽端点与软限位（改完点保存，写入 NVS；越界会被拒绝）</summary>
      <div class="calhead"><span>关节</span><span>pmin µs</span><span>pmax µs</span><span>smin °</span><span>smax °</span></div>
      <div class="calrow"><b>水平</b><input id="panPmin" value="500"><input id="panPmax" value="2500"><input id="panSmin" value="-60"><input id="panSmax" value="60"></div>
      <div class="calrow"><b>俯仰</b><input id="pitPmin" value="500"><input id="pitPmax" value="2500"><input id="pitSmin" value="-12"><input id="pitSmax" value="32"></div>
      <div class="grid3" style="margin-top:10px">
        <button id="btnSaveCal">保存标定</button>
        <button id="btnResetCal">恢复出厂</button>
        <button id="btnDump">载入当前</button>
      </div>
    </details>
    <div id="log"></div>
  </section>
</main>
<script>
const $=s=>document.querySelector(s);
let st=null, dragging=0, lastPoseSent=0, logLines=[];
function log(m){logLines.push(new Date().toLocaleTimeString()+'  '+m);if(logLines.length>60)logLines.shift();$('#log').textContent=logLines.join('\n');$('#log').scrollTop=1e6;}
async function api(path,body){
  const o={method:body?'POST':'GET'};
  if(body)o.headers={'Content-Type':'application/x-www-form-urlencoded'},o.body=body;
  const r=await fetch(path,o);
  if(!r.ok) throw new Error(path+' '+r.status);
  return await r.json();
}
function setBadge(el,text,cls){el.textContent=text;el.className='badge'+(cls?' '+cls:'');}
function syncInputs(s){
  $('#fw').textContent='v'+s.fw;
  const p=s.joints[0],q=s.joints[1];
  $('#slPan').min=p.softMin;$('#slPan').max=p.softMax;
  $('#slPitch').min=q.softMin;$('#slPitch').max=q.softMax;
  if(!dragging){
    $('#slPan').value=p.target.toFixed(1);$('#vPan').textContent=p.target.toFixed(1)+'°';
    $('#slPitch').value=q.target.toFixed(1);$('#vPitch').textContent=q.target.toFixed(1)+'°';
  }
  $('#heatBar').style.width=Math.min(100,(p.heat/1.6)*100).toFixed(0)+'%';
  $('#heatTxt').textContent=Math.max(p.heat,q.heat).toFixed(2);
  $('#slBpm').value=Math.round(s.bpm);$('#vBpm').textContent=Math.round(s.bpm);
  $('#bpmTxt').textContent=Math.round(s.bpm)+' BPM';
  $('#beat').className='dot'+(s.beatPhase<0.18?' beat':'');
  setBadge($('#stateBadge'),s.estop?'急停锁存':(s.preset==='center'&&s.manual?'手动':'运行 '+(s.manual?'手动':s.preset)),s.estop?'bad':'ok');
  document.querySelectorAll('#presets button').forEach(b=>b.classList.toggle('on',b.dataset.preset===s.preset&&!s.manual));
  $('#btnStop').disabled=s.estop;$('#btnClear').disabled=!s.estop;
}
async function poll(){
  try{
    st=await api('/api/state');syncInputs(st);
    setBadge($('#net'),st.net.mode.toUpperCase()+' '+st.net.ip+'  '+st.net.rssi+'dBm','ok');
  }catch(e){setBadge($('#net'),'离线','');}
  setTimeout(poll,250);
}
['slPan','slPitch'].forEach(id=>{
  const el=$('#'+id);
  el.addEventListener('pointerdown',()=>dragging=1);
  el.addEventListener('pointerup',()=>{dragging=0;sendPose(1);});
  el.addEventListener('input',()=>{
    if(id==='slPan')$('#vPan').textContent=(+el.value).toFixed(1)+'°';
    else $('#vPitch').textContent=(+el.value).toFixed(1)+'°';
    sendPose(0);
  });
});
function sendPose(final){
  const now=Date.now();if(!final&&now-lastPoseSent<70)return;lastPoseSent=now;
  const body='pan='+$('#slPan').value+'&pitch='+$('#slPitch').value+'&speed='+$('#slSpeed').value+(final?'':'&stream=1');
  api('/api/pose',body).catch(e=>log('pose 失败 '+e.message));
}
$('#slSpeed').addEventListener('input',e=>$('#vSpeed').textContent=e.target.value+'°/s');
$('#slBpm').addEventListener('change',e=>{api('/api/bpm','v='+e.target.value).then(r=>{log('BPM → '+e.target.value);syncInputs(r);}).catch(e=>log('BPM 失败'));});
document.querySelectorAll('[data-jog]').forEach(b=>b.addEventListener('click',()=>{
  const [a,d]=b.dataset.jog.split(',');
  api('/api/jog','axis='+a+'&delta='+d).then(syncInputs).catch(e=>log('jog 失败'));
}));
document.querySelectorAll('[data-preset]').forEach(b=>b.addEventListener('click',()=>{
  api('/api/preset','name='+b.dataset.preset).then(r=>{log('预设 → '+b.dataset.preset);syncInputs(r);}).catch(e=>log('预设失败'));
}));
$('#btnCenter').onclick=()=>api('/api/preset','name=center').then(syncInputs).catch(()=>{});
$('#btnRefresh').onclick=()=>poll();
$('#btnStop').onclick=()=>api('/api/estop','e=1').then(r=>{log('急停已锁存');syncInputs(r);}).catch(e=>log('急停失败'));
$('#btnClear').onclick=()=>api('/api/estop/clear','e=0').then(r=>{log('急停已解除');syncInputs(r);}).catch(e=>log('解除失败'));
$('#btnHome').onclick=()=>api('/api/home','h=1').then(r=>{log('开始回零');syncInputs(r);}).catch(e=>log('回零失败'));
$('#btnDump').onclick=()=>{if(!st)return;const p=st.joints[0],q=st.joints[1];
  $('#panPmin').value=p.pulseMinUs;$('#panPmax').value=p.pulseMaxUs;$('#panSmin').value=p.softMin;$('#panSmax').value=p.softMax;
  $('#pitPmin').value=q.pulseMinUs;$('#pitPmax').value=q.pulseMaxUs;$('#pitSmin').value=q.softMin;$('#pitSmax').value=q.softMax;log('已载入当前标定');};
$('#btnSaveCal').onclick=()=>{
  const a='axis=pan&pmin='+$('#panPmin').value+'&pmax='+$('#panPmax').value+'&smin='+$('#panSmin').value+'&smax='+$('#panSmax').value;
  const b='axis=pitch&pmin='+$('#pitPmin').value+'&pmax='+$('#pitPmax').value+'&smin='+$('#pitSmin').value+'&smax='+$('#pitSmax').value;
  Promise.all([api('/api/calib',a),api('/api/calib',b)]).then(rs=>{log('标定已保存');syncInputs(rs[1]);}).catch(e=>log('标定被拒：'+e.message));
};
$('#btnResetCal').onclick=()=>Promise.all([api('/api/calib/reset','axis=pan'),api('/api/calib/reset','axis=pitch')]).then(rs=>{log('已恢复出厂标定');syncInputs(rs[1]);}).catch(()=>{});
poll();
</script></body></html>)HTML";
