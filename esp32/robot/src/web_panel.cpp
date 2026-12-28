#include "../include/web_panel.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

static const char* const kNvsNamespace = "robot_tune";

TelemetryRecord_t WebPanel::log_buf_[TELEMETRY_LOG_CAPACITY] = {};

static const char kWebPanelHtml[] PROGMEM = R"rawhtml(<!DOCTYPE html>
<html lang="tr">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Denge Robotu Kontrol Paneli</title>
<style>
:root{--bg:#0f172a;--card:#1e293b;--border:#334155;--txt:#f1f5f9;--muted:#94a3b8;--ok:#16a34a;--err:#dc2626;--accent:#3b82f6;--warn:#f59e0b}
*{box-sizing:border-box;margin:0;padding:0;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
body{background:var(--bg);color:var(--txt);padding:12px;max-width:980px;margin:0 auto}
.hdr{display:flex;flex-wrap:wrap;gap:8px;align-items:center;justify-content:space-between;background:var(--card);border:1px solid var(--border);border-radius:12px;padding:10px 14px;margin-bottom:10px}
.title{font-size:1.05rem;font-weight:700}
.badges{display:flex;gap:6px;flex-wrap:wrap;align-items:center}
.pill{padding:4px 10px;border-radius:999px;font-size:.76rem;font-weight:700;background:#334155}
.pill.disarmed{background:#475569}.pill.active{background:var(--ok)}.pill.estop{background:var(--err)}.pill.warn{background:#b45309}
.msg{background:#0b1220;border:1px solid var(--border);border-radius:8px;padding:7px 12px;font-size:.82rem;color:#cbd5e1;margin-bottom:10px;min-height:32px;display:flex;align-items:center}
.row2{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:10px}
.bigbtn{border:none;border-radius:12px;padding:16px 10px;font-size:1.05rem;font-weight:800;color:#fff;cursor:pointer;letter-spacing:.4px}
.bigbtn:active{transform:scale(.98)}
.arm{background:linear-gradient(135deg,#15803d,#22c55e)}
.stop{background:linear-gradient(135deg,#b91c1c,#ef4444)}
.card{background:var(--card);border:1px solid var(--border);border-radius:12px;padding:12px;margin-bottom:10px}
.ctitle{font-size:.84rem;font-weight:700;color:var(--muted);text-transform:uppercase;letter-spacing:.6px;margin-bottom:8px;display:flex;justify-content:space-between;align-items:center}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(125px,1fr));gap:8px}
.kpi{background:#0f172a;border:1px solid var(--border);border-radius:8px;padding:8px 10px}
.klbl{font-size:.7rem;color:var(--muted)}.kval{font-size:1.08rem;font-weight:700;font-variant-numeric:tabular-nums;margin-top:2px}
canvas{width:100%;height:130px;background:#0b1220;border:1px solid var(--border);border-radius:8px;margin-top:8px;display:block}
.dpad{display:grid;grid-template-columns:72px 72px 72px;grid-template-rows:52px 52px;gap:6px;justify-content:center;margin-top:6px}
.dbtn{background:#334155;color:#fff;border:1px solid #475569;border-radius:10px;font-size:1.05rem;font-weight:700;cursor:pointer;touch-action:none;user-select:none}
.dbtn:active,.dbtn.on{background:var(--accent)}
.dbtn.brk{background:#991b1b;font-size:.78rem}
.btnbar{display:flex;flex-wrap:wrap;gap:6px;align-items:center}
.btn{background:#334155;color:#f8fafc;border:1px solid #475569;border-radius:8px;padding:8px 12px;font-size:.84rem;font-weight:700;cursor:pointer;text-decoration:none;display:inline-flex;align-items:center;gap:4px}
.btn:hover{filter:brightness(1.12)}
.btn.sel{background:var(--accent);border-color:#60a5fa}
.btn.ok{background:#15803d;border-color:#22c55e}
.btn.warn{background:#b45309;border-color:#f59e0b}
.btn.err{background:#b91c1c;border-color:#ef4444}
.fgrid{display:grid;grid-template-columns:repeat(auto-fit,minmax(135px,1fr));gap:8px;margin-bottom:8px}
.fld label{display:block;font-size:.72rem;color:var(--muted);margin-bottom:3px;font-weight:600}
.fld input{width:100%;background:#0b1220;color:#fff;border:1px solid var(--border);border-radius:6px;padding:7px 8px;font-size:.9rem;font-variant-numeric:tabular-nums}
.fld input:focus{outline:none;border-color:var(--accent)}
.small{font-size:.75rem;color:var(--muted)}
</style>
</head>
<body>
<div class="hdr">
  <div class="title">⚖️ Denge Robotu — Canlı Kontrol &amp; Tuning</div>
  <div class="badges">
    <span id="imuBadge" class="pill warn">IMU: ?</span>
    <span id="ctrlBadge" class="pill">PID</span>
    <span id="dobBadge" class="pill">DOB: OFF</span>
    <span id="modeBadge" class="pill disarmed">BEKLEMEDE</span>
  </div>
</div>
<div id="statusMsg" class="msg">Bağlanıyor...</div>

<div class="row2">
  <button class="bigbtn arm" onclick="post('/api/arm')">▶ BAŞLAT (ARM)</button>
  <button class="bigbtn stop" onclick="post('/api/stop')">■ DURDUR (STOP)</button>
</div>

<div class="card">
  <div class="ctitle">
    <span>Canlı Telemetri</span>
    <span class="small" id="connTxt">Offline</span>
  </div>
  <div class="grid">
    <div class="kpi"><div class="klbl">Batarya</div><div class="kval" id="vBat">-- V (--%)</div></div>
    <div class="kpi"><div class="klbl">Eğim (Pitch)</div><div class="kval" id="vPitch">0.00°</div></div>
    <div class="kpi"><div class="klbl">Hedef Açı</div><div class="kval" id="vTgt">0.00°</div></div>
    <div class="kpi"><div class="klbl">Açı Hızı</div><div class="kval" id="vRate">0.0 °/s</div></div>
    <div class="kpi"><div class="klbl">Gyro Ofset</div><div class="kval" id="vGbias">0.00 °/s</div></div>
    <div class="kpi"><div class="klbl">Öğrenilen Trim</div><div class="kval" id="vTrim">0.00°</div></div>
    <div class="kpi"><div class="klbl">Hız (m/s)</div><div class="kval" id="vVel">0.00</div></div>
    <div class="kpi"><div class="klbl">Konum (m)</div><div class="kval" id="vPos">0.000</div></div>
    <div class="kpi"><div class="klbl">Tekerlek L/R (rad/s)</div><div class="kval" id="vOmg">0.0 / 0.0</div></div>
    <div class="kpi"><div class="klbl">Voltaj L/R (V)</div><div class="kval" id="vVolt">0.0 / 0.0</div></div>
    <div class="kpi"><div class="klbl">PWM L/R</div><div class="kval" id="vPwm">0 / 0</div></div>
    <div class="kpi"><div class="klbl">Ham ay / az (m/s²)</div><div class="kval" id="vAcc">0.0 / 0.0</div></div>
    <div class="kpi"><div class="klbl">Sol TSOP (GPIO18)</div><div class="kval" id="vIrL" style="color:#94a3b8">YOK</div><div class="small" id="vIrLD" style="margin-top:2px">w:0us • dt:0us • 0/s</div></div>
    <div class="kpi"><div class="klbl">Sağ TSOP (GPIO33)</div><div class="kval" id="vIrR" style="color:#94a3b8">YOK</div><div class="small" id="vIrRD" style="margin-top:2px">w:0us • dt:0us • 0/s</div></div>
    <div class="kpi"><div class="klbl">TCRT5000 (2.5cm)</div><div class="kval" id="vTcrt" style="color:#94a3b8">UZAK</div></div>
  </div>
  <canvas id="plot" width="900" height="130"></canvas>
  <div class="small" style="margin-top:4px">Grafik: <span style="color:#38bdf8">■ Pitch (°)</span> &nbsp; <span style="color:#f59e0b">■ Hedef (°)</span></div>
</div>

<div class="card">
  <div class="ctitle"><span>Sürüş Kontrolü (Klavye: Ok Tuşları / WASD / Space=Fren / Esc=STOP)</span></div>
  <div class="dpad">
    <div></div>
    <button class="dbtn" id="btnF" onpointerdown="holdDrive(0.20,0,'btnF')" onpointerup="relDrive()" onpointerleave="relDrive()" onpointercancel="relDrive()">▲</button>
    <div></div>
    <button class="dbtn" id="btnL" onpointerdown="holdDrive(0,-1.20,'btnL')" onpointerup="relDrive()" onpointerleave="relDrive()" onpointercancel="relDrive()">◀</button>
    <button class="dbtn brk" id="btnS" onclick="sendDrive(0,0)">DUR</button>
    <button class="dbtn" id="btnR" onpointerdown="holdDrive(0,1.20,'btnR')" onpointerup="relDrive()" onpointerleave="relDrive()" onpointercancel="relDrive()">▶</button>
    <div></div>
    <button class="dbtn" id="btnB" onpointerdown="holdDrive(-0.20,0,'btnB')" onpointerup="relDrive()" onpointerleave="relDrive()" onpointercancel="relDrive()">▼</button>
    <div></div>
  </div>
</div>

<div class="card">
  <div class="ctitle"><span>Kontrolcü &amp; Statik Eğim Trim (Ofset)</span></div>
  <div class="btnbar">
    <button class="btn" id="bPid" onclick="post('/api/mode','ctrl=0')">PID</button>
    <button class="btn" id="bLqi" onclick="post('/api/mode','ctrl=1')">LQI</button>
    <button class="btn" id="bDob" onclick="toggleDob()">DOB: OFF</button>
    <span style="width:8px"></span>
    <button class="btn" onclick="stepTrim(-0.2)">-0.2°</button>
    <input id="inTrim" type="number" step="0.1" value="0.0" style="width:78px;background:#0b1220;color:#fff;border:1px solid var(--border);border-radius:6px;padding:7px">
    <button class="btn sel" onclick="applyTrim()">Trim Uygula</button>
    <button class="btn" onclick="stepTrim(0.2)">+0.2°</button>
    <button class="btn" onclick="setTrim(0)">0°</button>
    <span style="width:8px"></span>
    <button class="btn warn" onclick="post('/api/calibrate')">Jiroskop Kalibre Et</button>
  </div>
</div>

<div class="row2">
  <div class="card" style="margin-bottom:0">
    <div class="ctitle"><span>PID Katsayıları (Canlı)</span><button class="btn ok" onclick="applyPid()">PID Uygula</button></div>
    <div class="fgrid">
      <div class="fld"><label>KP_VOLT (V/rad)</label><input id="p_kp_v" type="number" step="0.5"></div>
      <div class="fld"><label>KD_VOLT (V/(rad/s))</label><input id="p_kd_v" type="number" step="0.05"></div>
      <div class="fld"><label>KP_POS (rad/m)</label><input id="p_kp_p" type="number" step="0.02"></div>
      <div class="fld"><label>KV_VEL (rad/(m/s))</label><input id="p_kv_v" type="number" step="0.02"></div>
      <div class="fld"><label>KP_VEL_DRIVE</label><input id="p_kp_vd" type="number" step="0.02"></div>
      <div class="fld"><label>KI_VEL_TRIM</label><input id="p_ki_t" type="number" step="0.005"></div>
    </div>
  </div>
  <div class="card" style="margin-bottom:0">
    <div class="ctitle"><span>LQI Katsayıları (Canlı)</span><button class="btn ok" onclick="applyLqi()">LQI Uygula</button></div>
    <div class="fgrid">
      <div class="fld"><label>k_x (V/m)</label><input id="l_x" type="number" step="0.5"></div>
      <div class="fld"><label>k_v (V/(m/s))</label><input id="l_v" type="number" step="0.5"></div>
      <div class="fld"><label>k_theta (V/rad)</label><input id="l_th" type="number" step="0.5"></div>
      <div class="fld"><label>k_theta_dot</label><input id="l_thd" type="number" step="0.05"></div>
      <div class="fld"><label>k_i (V/(m·s))</label><input id="l_i" type="number" step="0.1"></div>
    </div>
  </div>
</div>

<div class="card" style="margin-top:10px">
  <div class="ctitle">
    <span>Hafıza &amp; 50 Hz Telemetri Kaydı (CSV)</span>
    <span id="logBadge" class="pill disarmed">0 / 1500</span>
  </div>
  <div class="btnbar">
    <button class="btn ok" onclick="post('/api/save')">💾 Flash'a Kaydet</button>
    <button class="btn warn" onclick="resetDefaults()">↺ Varsayılana Dön</button>
    <span style="flex:1"></span>
    <button class="btn" onclick="post('/api/log','action=start')">● Kayıt Başlat</button>
    <button class="btn" onclick="post('/api/log','action=stop')">⏸ Durdur</button>
    <button class="btn err" onclick="post('/api/log','action=clear')">✕ Temizle</button>
    <a class="btn sel" href="/telemetry.csv" download="robot_telemetry.csv">⬇ Telemetri CSV İndir</a>
  </div>
</div>

<script>
let dobState=false, staticTrim=0, pidDirty=false, lqiDirty=false, trimDirty=false, initDone=false;
let driveTimer=null, activeKeys=new Set(), pHist=[], tHist=[];
let prevIrLc=null, prevIrRc=null, prevIrTs=0;
const maxHist=100;

const pidIds=['p_kp_v','p_kd_v','p_kp_p','p_kv_v','p_kp_vd','p_ki_t'];
const lqiIds=['l_x','l_v','l_th','l_thd','l_i'];
pidIds.forEach(id=>document.getElementById(id).addEventListener('input',()=>pidDirty=true));
lqiIds.forEach(id=>document.getElementById(id).addEventListener('input',()=>lqiDirty=true));
document.getElementById('inTrim').addEventListener('input',()=>trimDirty=true);

function post(url,body=''){
  return fetch(url,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body})
    .then(r=>r.json().catch(()=>({}))).then(j=>{if(j&&j.msg)showMsg(j.msg);return j}).catch(()=>{});
}
function showMsg(m){document.getElementById('statusMsg').textContent=m}

function sendDrive(v,t){post('/api/drive','v='+v.toFixed(3)+'&t='+t.toFixed(3))}
function holdDrive(v,t,id){
  relDrive();
  if(id)document.getElementById(id).classList.add('on');
  sendDrive(v,t);
  driveTimer=setInterval(()=>sendDrive(v,t),150);
}
function relDrive(){
  if(driveTimer){clearInterval(driveTimer);driveTimer=null;sendDrive(0,0)}
  ['btnF','btnB','btnL','btnR'].forEach(i=>document.getElementById(i).classList.remove('on'));
}

function isTyping(){
  const el=document.activeElement;
  return el && (el.tagName==='INPUT'||el.tagName==='TEXTAREA'||el.tagName==='SELECT');
}
function computeKeyDrive(){
  let v=0,t=0;
  if(activeKeys.has('arrowup')||activeKeys.has('w'))v+=0.20;
  if(activeKeys.has('arrowdown')||activeKeys.has('s'))v-=0.20;
  if(activeKeys.has('arrowleft')||activeKeys.has('a'))t-=1.20;
  if(activeKeys.has('arrowright')||activeKeys.has('d'))t+=1.20;
  return [v,t];
}
window.addEventListener('keydown',e=>{
  if(e.key==='Escape'){activeKeys.clear();relDrive();post('/api/stop');return}
  if(isTyping())return;
  const k=e.key.toLowerCase();
  if(k===' '){e.preventDefault();activeKeys.clear();relDrive();sendDrive(0,0);return}
  if(['arrowup','arrowdown','arrowleft','arrowright','w','a','s','d'].includes(k)){
    e.preventDefault();
    if(activeKeys.has(k))return;
    activeKeys.add(k);
    const [v,t]=computeKeyDrive();
    if(driveTimer)clearInterval(driveTimer);
    sendDrive(v,t);
    driveTimer=setInterval(()=>{const[vv,tt]=computeKeyDrive();sendDrive(vv,tt)},150);
  }
});
window.addEventListener('keyup',e=>{
  const k=e.key.toLowerCase();
  if(!activeKeys.delete(k))return;
  if(activeKeys.size===0){relDrive()}
  else{const[v,t]=computeKeyDrive();sendDrive(v,t)}
});
window.addEventListener('blur',()=>{activeKeys.clear();relDrive()});

function toggleDob(){post('/api/mode','dob='+(dobState?'0':'1'))}
function applyPid(){
  const b=`kp_v=${p_kp_v.value}&kd_v=${p_kd_v.value}&kp_p=${p_kp_p.value}&kv_v=${p_kv_v.value}&kp_vd=${p_kp_vd.value}&ki_t=${p_ki_t.value}`;
  pidDirty=false;post('/api/pid',b);
}
function applyLqi(){
  const b=`k_x=${l_x.value}&k_v=${l_v.value}&k_th=${l_th.value}&k_thd=${l_thd.value}&k_i=${l_i.value}`;
  lqiDirty=false;post('/api/lqi',b);
}
function applyTrim(){trimDirty=false;post('/api/trim','val='+inTrim.value)}
function stepTrim(d){trimDirty=false;setTrim(+(staticTrim+d).toFixed(2))}
function setTrim(v){trimDirty=false;inTrim.value=v.toFixed(2);post('/api/trim','val='+v.toFixed(2))}
function resetDefaults(){pidDirty=false;lqiDirty=false;trimDirty=false;initDone=false;post('/api/reset_defaults')}

function drawPlot(){
  const c=document.getElementById('plot'),ctx=c.getContext('2d'),W=c.width,H=c.height;
  ctx.clearRect(0,0,W,H);
  const mid=H/2,scale=H/32;
  ctx.strokeStyle='#1e293b';ctx.lineWidth=1;
  ctx.beginPath();ctx.moveTo(0,mid);ctx.lineTo(W,mid);ctx.stroke();
  const draw=(arr,col)=>{
    if(arr.length<2)return;
    ctx.strokeStyle=col;ctx.lineWidth=2;ctx.beginPath();
    for(let i=0;i<arr.length;i++){
      const x=(i/(maxHist-1))*W;
      const y=Math.max(2,Math.min(H-2,mid-arr[i]*scale));
      if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);
    }
    ctx.stroke();
  };
  draw(tHist,'#f59e0b');
  draw(pHist,'#38bdf8');
}

function poll(){
  fetch('/api/state').then(r=>r.json()).then(d=>{
    document.getElementById('connTxt').textContent='Online • 10 Hz';
    const mb=document.getElementById('modeBadge');
    const modeMap={DISARMED:['BEKLEMEDE','disarmed'],BALANCING:['DENGEDE','active'],DRIVING:['SÜRÜŞ','active'],TURNING:['DÖNÜŞ','active'],HOMING:['HOMING','warn'],DOCKED:['DOCKED','active'],ESTOP:['ACİL STOP','estop']};
    const mi=modeMap[d.mode]||[d.mode,'disarmed'];
    mb.textContent=mi[0];mb.className='pill '+mi[1];

    const ib=document.getElementById('imuBadge');
    if(!d.imu_ok){ib.textContent='IMU: HATA';ib.className='pill estop';}
    else if(!d.imu_cal){ib.textContent='IMU: KALİBRE GEREK';ib.className='pill warn';}
    else{ib.textContent='IMU: OK';ib.className='pill active';}

    document.getElementById('ctrlBadge').textContent=d.ctrl===1?'LQI':'PID';
    document.getElementById('bPid').className='btn'+(d.ctrl===0?' sel':'');
    document.getElementById('bLqi').className='btn'+(d.ctrl===1?' sel':'');
    dobState=!!d.dob;
    document.getElementById('dobBadge').textContent='DOB: '+(dobState?'ON':'OFF');
    document.getElementById('bDob').textContent='DOB: '+(dobState?'AÇIK':'KAPALI');
    document.getElementById('bDob').className='btn'+(dobState?' sel':'');

    document.getElementById('vBat').textContent=d.vbat.toFixed(2)+' V ('+d.bat+'%)';
    document.getElementById('vPitch').textContent=d.pitch.toFixed(2)+'°';
    document.getElementById('vTgt').textContent=d.ptgt.toFixed(2)+'°';
    document.getElementById('vRate').textContent=d.prate.toFixed(1)+' °/s';
    document.getElementById('vGbias').textContent=d.gbias.toFixed(2)+' °/s';
    document.getElementById('vTrim').textContent=d.ptrim.toFixed(2)+'°';
    document.getElementById('vVel').textContent=d.vel.toFixed(2);
    document.getElementById('vPos').textContent=d.pos.toFixed(3);
    document.getElementById('vOmg').textContent=d.ol.toFixed(1)+' / '+d.or.toFixed(1);
    document.getElementById('vVolt').textContent=d.vl.toFixed(1)+' / '+d.vr.toFixed(1);
    document.getElementById('vPwm').textContent=d.pl+' / '+d.pr;
    document.getElementById('vAcc').textContent=d.ay.toFixed(2)+' / '+d.az.toFixed(2);
    const ir=d.ir||0;
    const fmtEye=(l,r)=>l&&r?['L+R (MERKEZ)','#22c55e']:l?['SOL LED','#38bdf8']:r?['SAĞ LED','#f59e0b']:['YOK','#94a3b8'];
    const [lTxt,lCol]=fmtEye(ir&1,ir&2);
    const [rTxt,rCol]=fmtEye(ir&4,ir&8);
    const elIrL=document.getElementById('vIrL');elIrL.textContent=lTxt;elIrL.style.color=lCol;
    const elIrR=document.getElementById('vIrR');elIrR.textContent=rTxt;elIrR.style.color=rCol;
    const ird=d.ird||[0,0,0,0,0,0];
    const nowTs=Date.now();
    const dtSec=(prevIrTs>0)?((nowTs-prevIrTs)/1000):0;
    const lRate=(prevIrLc===null||dtSec<0.05)?0:Math.round(((ird[2]-prevIrLc)&65535)/dtSec);
    const rRate=(prevIrRc===null||dtSec<0.05)?0:Math.round(((ird[5]-prevIrRc)&65535)/dtSec);
    if(prevIrTs===0||dtSec>=0.05){prevIrLc=ird[2];prevIrRc=ird[5];prevIrTs=nowTs;}
    document.getElementById('vIrLD').textContent='w:'+ird[0]+'us • dt:'+ird[1]+'us • '+lRate+'/s';
    document.getElementById('vIrRD').textContent='w:'+ird[3]+'us • dt:'+ird[4]+'us • '+rRate+'/s';
    const elTcrt=document.getElementById('vTcrt');
    if(ir&16){elTcrt.textContent='YAKIN (LOW)';elTcrt.style.color='#22c55e';}
    else{elTcrt.textContent='UZAK';elTcrt.style.color='#94a3b8';}

    staticTrim=d.strim;
    if(!trimDirty)inTrim.value=d.strim.toFixed(2);
    if(!initDone || !pidDirty){
      p_kp_v.value=d.pid[0].toFixed(4);p_kd_v.value=d.pid[1].toFixed(4);
      p_kp_p.value=d.pid[2].toFixed(4);p_kv_v.value=d.pid[3].toFixed(4);
      p_kp_vd.value=d.pid[4].toFixed(4);p_ki_t.value=d.pid[5].toFixed(4);
    }
    if(!initDone || !lqiDirty){
      l_x.value=d.lqi[0].toFixed(4);l_v.value=d.lqi[1].toFixed(4);
      l_th.value=d.lqi[2].toFixed(4);l_thd.value=d.lqi[3].toFixed(4);
      l_i.value=d.lqi[4].toFixed(4);
    }
    initDone=true;

    const lb=document.getElementById('logBadge');
    lb.textContent=d.log_n+' / '+d.log_cap+(d.log_rec?' • KAYITTA':' • DURDU');
    lb.className='pill '+(d.log_rec?'active':'disarmed');
    if(d.msg)showMsg(d.msg);

    pHist.push(d.pitch);tHist.push(d.ptgt);
    if(pHist.length>maxHist){pHist.shift();tHist.shift();}
    drawPlot();
  }).catch(()=>{document.getElementById('connTxt').textContent='Bağlantı yok'}).finally(()=>setTimeout(poll,100));
}
poll();
</script>
</body>
</html>)rawhtml";

WebPanel::WebPanel()
    : server_(WEB_SERVER_PORT),
      comm_(nullptr),
      mux_(portMUX_INITIALIZER_UNLOCKED),
      snap_imu_{},
      snap_odo_{},
      snap_ctrl_{},
      snap_mode_(MODE_DISARMED),
      snap_pid_{KP_VOLT, KD_VOLT, KP_POS, KV_VEL, KP_VEL_DRIVE, KI_VEL_TRIM},
      snap_lqi_{LQI_K_X, LQI_K_V, LQI_K_THETA, LQI_K_THETA_DOT, LQI_K_I},
      snap_static_trim_deg_(PITCH_TRIM_STATIC_DEG),
      snap_imu_boot_ok_(false),
      snap_imu_cal_ok_(false),
      snap_gyro_bias_dps_(0.0f),
      snap_ir_mask_(0),
      snap_ir_diag_{},
      snap_v_batt_(V_BATTERY_NOMINAL),
      pending_pid_valid_(false),
      pending_pid_{KP_VOLT, KD_VOLT, KP_POS, KV_VEL, KP_VEL_DRIVE, KI_VEL_TRIM},
      pending_lqi_valid_(false),
      pending_lqi_{LQI_K_X, LQI_K_V, LQI_K_THETA, LQI_K_THETA_DOT, LQI_K_I},
      log_head_(0),
      log_count_(0),
      log_div_counter_(0),
      log_recording_(false),
      log_auto_mode_(true),
      post_estop_countdown_(0),
      prev_log_mode_(MODE_DISARMED) {
    strncpy(snap_status_msg_, "Hazir (BASLAT bekleniyor)", sizeof(snap_status_msg_) - 1);
    snap_status_msg_[sizeof(snap_status_msg_) - 1] = '\0';
}

float WebPanel::clampf(float val, float lo, float hi) {
    if (!isfinite(val)) return lo;
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

const char* WebPanel::modeToStr(RobotMode_t mode) {
    switch (mode) {
        case MODE_BALANCING: return "BALANCING";
        case MODE_DRIVING:   return "DRIVING";
        case MODE_TURNING:   return "TURNING";
        case MODE_HOMING:    return "HOMING";
        case MODE_DOCKED:    return "DOCKED";
        case MODE_ESTOP:     return "ESTOP";
        default:             return "DISARMED";
    }
}

void WebPanel::begin(RobotComm* comm) {
    comm_ = comm;
    setupRoutes();
    server_.begin();
    Serial.printf("[WEB-PANEL] HTTP sunucusu baslatildi (Port %d): http://%s\n",
                  WEB_SERVER_PORT, WiFi.softAPIP().toString().c_str());
}

void WebPanel::handleClient() {
    server_.handleClient();
}

void WebPanel::setStatusMessage(const char* msg) {
    if (!msg) return;
    portENTER_CRITICAL(&mux_);
    strncpy(snap_status_msg_, msg, sizeof(snap_status_msg_) - 1);
    snap_status_msg_[sizeof(snap_status_msg_) - 1] = '\0';
    portEXIT_CRITICAL(&mux_);
}

bool WebPanel::loadFromNvs(PIDGains_t* pid,
                           LQIGains_t* lqi,
                           float* trim_deg,
                           ControllerType_t* ctrl,
                           bool* dob_en) {
    Preferences prefs;
    if (!prefs.begin(kNvsNamespace, true)) {
        return false;
    }
    const uint8_t valid = prefs.getUChar("valid", 0);
    if (valid != 1) {
        prefs.end();
        return false;
    }

    if (pid) {
        pid->kp_volt = clampf(prefs.getFloat("p_kpv", KP_VOLT), 0.0f, 150.0f);
        pid->kd_volt = clampf(prefs.getFloat("p_kdv", KD_VOLT), 0.0f, 15.0f);
        pid->kp_pos = clampf(prefs.getFloat("p_kpp", KP_POS), 0.0f, 5.0f);
        pid->kv_vel = clampf(prefs.getFloat("p_kvv", KV_VEL), 0.0f, 5.0f);
        pid->kp_vel_drive = clampf(prefs.getFloat("p_kpvd", KP_VEL_DRIVE), 0.0f, 5.0f);
        pid->ki_vel_trim = clampf(prefs.getFloat("p_kit", KI_VEL_TRIM), 0.0f, 2.0f);
    }
    if (lqi) {
        lqi->k_x = clampf(prefs.getFloat("l_x", LQI_K_X), 0.0f, 80.0f);
        lqi->k_v = clampf(prefs.getFloat("l_v", LQI_K_V), 0.0f, 100.0f);
        lqi->k_theta = clampf(prefs.getFloat("l_th", LQI_K_THETA), 0.0f, 200.0f);
        lqi->k_theta_dot = clampf(prefs.getFloat("l_thd", LQI_K_THETA_DOT), 0.0f, 15.0f);
        lqi->k_i = clampf(prefs.getFloat("l_i", LQI_K_I), 0.0f, 30.0f);
    }
    if (trim_deg) {
        *trim_deg = clampf(prefs.getFloat("trim", PITCH_TRIM_STATIC_DEG),
                           -PITCH_TRIM_STATIC_LIMIT_DEG,
                           PITCH_TRIM_STATIC_LIMIT_DEG);
    }
    if (ctrl) {
        const uint8_t c = prefs.getUChar("ctrl", (uint8_t)CTRL_PID);
        *ctrl = (c == (uint8_t)CTRL_LQI) ? CTRL_LQI : CTRL_PID;
    }
    if (dob_en) {
        *dob_en = (prefs.getUChar("dob", ENABLE_DOB_DEFAULT ? 1 : 0) != 0);
    }
    prefs.end();
    Serial.println("[NVS] Kayitli PID/LQI/Trim kazanclari Flash'tan yuklendi.");
    return true;
}

bool WebPanel::saveToNvs(const PIDGains_t& pid,
                         const LQIGains_t& lqi,
                         float trim_deg,
                         ControllerType_t ctrl,
                         bool dob_en) {
    Preferences prefs;
    if (!prefs.begin(kNvsNamespace, false)) {
        return false;
    }
    prefs.putFloat("p_kpv", pid.kp_volt);
    prefs.putFloat("p_kdv", pid.kd_volt);
    prefs.putFloat("p_kpp", pid.kp_pos);
    prefs.putFloat("p_kvv", pid.kv_vel);
    prefs.putFloat("p_kpvd", pid.kp_vel_drive);
    prefs.putFloat("p_kit", pid.ki_vel_trim);
    prefs.putFloat("l_x", lqi.k_x);
    prefs.putFloat("l_v", lqi.k_v);
    prefs.putFloat("l_th", lqi.k_theta);
    prefs.putFloat("l_thd", lqi.k_theta_dot);
    prefs.putFloat("l_i", lqi.k_i);
    prefs.putFloat("trim", trim_deg);
    prefs.putUChar("ctrl", (uint8_t)ctrl);
    prefs.putUChar("dob", dob_en ? 1 : 0);
    prefs.putUChar("valid", 1);
    prefs.end();
    return true;
}

void WebPanel::clearNvs() {
    Preferences prefs;
    if (prefs.begin(kNvsNamespace, false)) {
        prefs.clear();
        prefs.end();
    }
}

void WebPanel::clearLogLocked() {
    log_head_ = 0;
    log_count_ = 0;
    post_estop_countdown_ = 0;
}

void WebPanel::recordSample(const IMUState_t& imu,
                            const OdometryState_t& odo,
                            const ControllerOutput_t& ctrl,
                            float target_v_mps,
                            RobotMode_t mode) {
    log_div_counter_++;
    if (log_div_counter_ < TELEMETRY_LOG_DIVIDER) {
        return;
    }
    log_div_counter_ = 0;

    const bool is_active = (mode == MODE_BALANCING || mode == MODE_DRIVING ||
                            mode == MODE_TURNING || mode == MODE_HOMING || mode == MODE_DOCKED);
    const bool was_active = (prev_log_mode_ == MODE_BALANCING || prev_log_mode_ == MODE_DRIVING ||
                             prev_log_mode_ == MODE_TURNING || prev_log_mode_ == MODE_HOMING ||
                             prev_log_mode_ == MODE_DOCKED);

    portENTER_CRITICAL(&mux_);
    if (log_auto_mode_) {
        if (!was_active && is_active) {
            clearLogLocked();
            log_recording_ = true;
        } else if (was_active && mode == MODE_ESTOP) {
            // Devrilme anindan sonraki 0.5 saniyeyi de kaydedip dondur
            post_estop_countdown_ = 25;
        } else if (was_active && mode == MODE_DISARMED) {
            log_recording_ = false;
            post_estop_countdown_ = 0;
        }
    }
    prev_log_mode_ = mode;

    if (!log_recording_) {
        portEXIT_CRITICAL(&mux_);
        return;
    }

    auto toI16 = [](float val, float scale) -> int16_t {
        if (!isfinite(val)) return 0;
        const float s = val * scale;
        if (s >= 32767.0f) return 32767;
        if (s <= -32768.0f) return -32768;
        return (int16_t)lroundf(s);
    };

    TelemetryRecord_t& rec = log_buf_[log_head_];
    rec.t_ms = millis();
    rec.pitch_deg_x100 = toI16(imu.pitch_deg, 100.0f);
    rec.pitch_target_deg_x100 = toI16(ctrl.pitch_target_rad * 57.2957795f, 100.0f);
    rec.pitch_rate_dps_x20 = toI16(imu.pitch_rate_rads * 57.2957795f, 20.0f);
    rec.pitch_trim_deg_x100 = toI16(ctrl.pitch_trim_rad * 57.2957795f, 100.0f);
    rec.vel_mps_x1000 = toI16(odo.filtered_vel_mps, 1000.0f);
    rec.target_vel_mps_x1000 = toI16(target_v_mps, 1000.0f);
    rec.pos_m_x1000 = toI16(odo.linear_position_m, 1000.0f);
    rec.omega_l_rads_x100 = toI16(odo.omega_left_rads, 100.0f);
    rec.omega_r_rads_x100 = toI16(odo.omega_right_rads, 100.0f);
    rec.u_bal_v_x100 = toI16(ctrl.u_balance_volts, 100.0f);
    rec.v_left_v_x100 = toI16(ctrl.v_left_volts, 100.0f);
    rec.v_right_v_x100 = toI16(ctrl.v_right_volts, 100.0f);
    rec.raw_ay_x100 = toI16(imu.raw_ay_mps2, 100.0f);
    rec.raw_az_x100 = toI16(imu.raw_az_mps2, 100.0f);
    rec.pwm_l = ctrl.pwm_left;
    rec.pwm_r = ctrl.pwm_right;
    rec.mode = (uint8_t)mode;
    rec.flags = (uint8_t)(
        ((ctrl.controller_type == CTRL_LQI) ? 1U : 0U) |
        (ctrl.dob_enabled ? 2U : 0U) |
        (ctrl.is_holding_position ? 4U : 0U) |
        (imu.imu_healthy ? 8U : 0U)
    );

    log_head_ = (uint16_t)((log_head_ + 1U) % TELEMETRY_LOG_CAPACITY);
    if (log_count_ < TELEMETRY_LOG_CAPACITY) {
        log_count_++;
    }

    if (post_estop_countdown_ > 0) {
        post_estop_countdown_--;
        if (post_estop_countdown_ == 0) {
            log_recording_ = false;
        }
    }
    portEXIT_CRITICAL(&mux_);
}

bool WebPanel::consumePendingPidGains(PIDGains_t* out) {
    bool pending = false;
    portENTER_CRITICAL(&mux_);
    if (pending_pid_valid_) {
        if (out) *out = pending_pid_;
        pending_pid_valid_ = false;
        pending = true;
    }
    portEXIT_CRITICAL(&mux_);
    return pending;
}

bool WebPanel::consumePendingLqiGains(LQIGains_t* out) {
    bool pending = false;
    portENTER_CRITICAL(&mux_);
    if (pending_lqi_valid_) {
        if (out) *out = pending_lqi_;
        pending_lqi_valid_ = false;
        pending = true;
    }
    portEXIT_CRITICAL(&mux_);
    return pending;
}

void WebPanel::updateLiveSnapshot(const IMUState_t& imu,
                                  const OdometryState_t& odo,
                                  const ControllerOutput_t& ctrl,
                                  RobotMode_t mode,
                                  const PIDGains_t& pid_gains,
                                  const LQIGains_t& lqi_gains,
                                  float static_trim_deg,
                                  bool imu_boot_ok,
                                  const char* status_msg,
                                  float v_batt,
                                  bool imu_cal_ok,
                                  float gyro_bias_dps,
                                  uint8_t ir_mask,
                                  const IRDiag_t* ir_diag) {
    portENTER_CRITICAL(&mux_);
    snap_imu_ = imu;
    snap_odo_ = odo;
    snap_ctrl_ = ctrl;
    snap_mode_ = mode;
    if (!pending_pid_valid_) {
        snap_pid_ = pid_gains;
    }
    if (!pending_lqi_valid_) {
        snap_lqi_ = lqi_gains;
    }
    snap_static_trim_deg_ = static_trim_deg;
    snap_imu_boot_ok_ = imu_boot_ok;
    snap_imu_cal_ok_ = imu_cal_ok;
    snap_gyro_bias_dps_ = isfinite(gyro_bias_dps) ? gyro_bias_dps : 0.0f;
    snap_ir_mask_ = ir_mask;
    if (ir_diag != nullptr) {
        snap_ir_diag_ = *ir_diag;
    }
    snap_v_batt_ = isfinite(v_batt) ? v_batt : V_BATTERY_NOMINAL;
    if (status_msg && status_msg[0] != '\0') {
        strncpy(snap_status_msg_, status_msg, sizeof(snap_status_msg_) - 1);
        snap_status_msg_[sizeof(snap_status_msg_) - 1] = '\0';
    }
    portEXIT_CRITICAL(&mux_);
}

bool WebPanel::parseFloatArg(const char* name, float* out) {
    if (!server_.hasArg(name)) return false;
    String s = server_.arg(name);
    if (s.length() == 0) return false;
    char* endp = nullptr;
    float v = strtof(s.c_str(), &endp);
    if (endp == s.c_str() || !isfinite(v)) return false;
    if (out) *out = v;
    return true;
}

void WebPanel::setupRoutes() {
    server_.on("/", HTTP_GET, [this]() { handleRoot(); });
    server_.on("/api/state", HTTP_GET, [this]() { handleApiState(); });
    server_.on("/api/arm", HTTP_POST, [this]() { handleApiArm(); });
    server_.on("/api/stop", HTTP_POST, [this]() { handleApiStop(); });
    server_.on("/api/calibrate", HTTP_POST, [this]() { handleApiCalibrate(); });
    server_.on("/api/drive", HTTP_POST, [this]() { handleApiDrive(); });
    server_.on("/api/mode", HTTP_POST, [this]() { handleApiMode(); });
    server_.on("/api/pid", HTTP_POST, [this]() { handleApiPid(); });
    server_.on("/api/lqi", HTTP_POST, [this]() { handleApiLqi(); });
    server_.on("/api/trim", HTTP_POST, [this]() { handleApiTrim(); });
    server_.on("/api/save", HTTP_POST, [this]() { handleApiSave(); });
    server_.on("/api/reset_defaults", HTTP_POST, [this]() { handleApiResetDefaults(); });
    server_.on("/api/log", HTTP_POST, [this]() { handleApiLog(); });
    server_.on("/telemetry.csv", HTTP_GET, [this]() { handleTelemetryCsv(); });
    server_.onNotFound([this]() { server_.send(404, "text/plain", "Bulunamadi"); });
}

void WebPanel::handleRoot() {
    server_.send_P(200, "text/html; charset=utf-8", kWebPanelHtml);
}

void WebPanel::handleApiState() {
    IMUState_t imu;
    OdometryState_t odo;
    ControllerOutput_t ctrl;
    RobotMode_t mode;
    PIDGains_t pid;
    LQIGains_t lqi;
    float strim;
    float vbat;
    bool imu_boot_ok;
    bool imu_cal_ok;
    float gbias_dps;
    uint8_t ir_mask;
    IRDiag_t ird;
    bool log_rec;
    uint16_t log_n;
    char msg[96];

    portENTER_CRITICAL(&mux_);
    imu = snap_imu_;
    odo = snap_odo_;
    ctrl = snap_ctrl_;
    mode = snap_mode_;
    pid = snap_pid_;
    lqi = snap_lqi_;
    strim = snap_static_trim_deg_;
    vbat = snap_v_batt_;
    imu_boot_ok = snap_imu_boot_ok_;
    imu_cal_ok = snap_imu_cal_ok_;
    gbias_dps = snap_gyro_bias_dps_;
    ir_mask = snap_ir_mask_;
    ird = snap_ir_diag_;
    log_rec = log_recording_;
    log_n = log_count_;
    strncpy(msg, snap_status_msg_, sizeof(msg));
    msg[sizeof(msg) - 1] = '\0';
    portEXIT_CRITICAL(&mux_);

    const float denom = VBAT_FULL_VOLTS - VBAT_EMPTY_VOLTS;
    float pct = (denom > 0.0f) ? ((vbat - VBAT_EMPTY_VOLTS) / denom) * 100.0f : 0.0f;
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;
    const int bat = (int)lroundf(pct);

    // JSON icinde tirnak/ters bolu karakterlerini temizle
    for (size_t i = 0; msg[i] != '\0'; ++i) {
        if (msg[i] == '"' || msg[i] == '\\' || msg[i] == '\n' || msg[i] == '\r') {
            msg[i] = ' ';
        }
    }

    char buf[960];
    snprintf(
        buf,
        sizeof(buf),
        "{\"mode\":\"%s\",\"ctrl\":%d,\"dob\":%d,\"imu_ok\":%d,\"imu_cal\":%d,\"gbias\":%.2f,\"ir\":%u,"
        "\"ird\":[%u,%u,%u,%u,%u,%u],"
        "\"vbat\":%.2f,\"bat\":%d,"
        "\"pitch\":%.2f,\"ptgt\":%.2f,\"prate\":%.2f,\"ptrim\":%.2f,\"strim\":%.2f,"
        "\"vel\":%.3f,\"pos\":%.3f,\"ol\":%.2f,\"or\":%.2f,"
        "\"vl\":%.2f,\"vr\":%.2f,\"pl\":%d,\"pr\":%d,"
        "\"ay\":%.2f,\"az\":%.2f,"
        "\"pid\":[%.4f,%.4f,%.4f,%.4f,%.4f,%.4f],"
        "\"lqi\":[%.4f,%.4f,%.4f,%.4f,%.4f],"
        "\"log_n\":%u,\"log_cap\":%u,\"log_rec\":%d,\"msg\":\"%s\"}",
        modeToStr(mode),
        (ctrl.controller_type == CTRL_LQI) ? 1 : 0,
        ctrl.dob_enabled ? 1 : 0,
        (imu_boot_ok && imu.imu_healthy) ? 1 : 0,
        imu_cal_ok ? 1 : 0,
        gbias_dps,
        (unsigned)ir_mask,
        (unsigned)ird.l_width_us, (unsigned)ird.l_dt_us, (unsigned)ird.l_cnt,
        (unsigned)ird.r_width_us, (unsigned)ird.r_dt_us, (unsigned)ird.r_cnt,
        vbat,
        bat,
        imu.pitch_deg,
        ctrl.pitch_target_rad * 57.2957795f,
        imu.pitch_rate_rads * 57.2957795f,
        ctrl.pitch_trim_rad * 57.2957795f,
        strim,
        odo.filtered_vel_mps,
        odo.linear_position_m,
        odo.omega_left_rads,
        odo.omega_right_rads,
        ctrl.v_left_volts,
        ctrl.v_right_volts,
        (int)ctrl.pwm_left,
        (int)ctrl.pwm_right,
        imu.raw_ay_mps2,
        imu.raw_az_mps2,
        pid.kp_volt, pid.kd_volt, pid.kp_pos, pid.kv_vel, pid.kp_vel_drive, pid.ki_vel_trim,
        lqi.k_x, lqi.k_v, lqi.k_theta, lqi.k_theta_dot, lqi.k_i,
        (unsigned)log_n,
        (unsigned)TELEMETRY_LOG_CAPACITY,
        log_rec ? 1 : 0,
        msg
    );
    server_.sendHeader("Cache-Control", "no-store");
    server_.send(200, "application/json", buf);
}

void WebPanel::handleApiArm() {
    if (comm_) comm_->requestStartArm();
    setStatusMessage("BASLAT talebi gonderildi (robot <=15 deg dik olmali)...");
    server_.send(200, "application/json", "{\"ok\":1,\"msg\":\"BASLAT talebi gonderildi\"}");
}

void WebPanel::handleApiStop() {
    if (comm_) comm_->requestStopDisarm();
    setStatusMessage("DURDURULDU (Motorlar kapali - BEKLEMEDE)");
    server_.send(200, "application/json", "{\"ok\":1,\"msg\":\"Motorlar durduruldu\"}");
}

void WebPanel::handleApiCalibrate() {
    if (comm_) comm_->requestGyroCalibrate();
    setStatusMessage("Jiroskop kalibre ediliyor... Robotu 1 sn sabit tutun.");
    server_.send(200, "application/json", "{\"ok\":1,\"msg\":\"Kalibrasyon baslatildi (robotu sabit tutun)\"}");
}

void WebPanel::handleApiDrive() {
    float v = 0.0f;
    float t = 0.0f;
    parseFloatArg("v", &v);
    parseFloatArg("t", &t);
    if (comm_) comm_->setRemoteDrive(v, t);
    server_.send(200, "application/json", "{\"ok\":1}");
}

void WebPanel::handleApiMode() {
    if (!comm_) {
        server_.send(500, "application/json", "{\"ok\":0}");
        return;
    }
    if (server_.hasArg("ctrl")) {
        const int c = server_.arg("ctrl").toInt();
        comm_->requestControllerSelect(c == 1 ? CTRL_LQI : CTRL_PID);
        const char* m = (c == 1) ? "Kontrolcu: LQI secildi" : "Kontrolcu: PID secildi";
        setStatusMessage(m);
        server_.send(200, "application/json", c == 1 ? "{\"ok\":1,\"msg\":\"LQI aktif\"}" : "{\"ok\":1,\"msg\":\"PID aktif\"}");
        return;
    }
    if (server_.hasArg("dob")) {
        const bool en = (server_.arg("dob").toInt() != 0);
        comm_->requestDobSelect(en);
        setStatusMessage(en ? "DOB acildi" : "DOB kapatildi");
        server_.send(200, "application/json", en ? "{\"ok\":1,\"msg\":\"DOB acildi\"}" : "{\"ok\":1,\"msg\":\"DOB kapatildi\"}");
        return;
    }
    server_.send(400, "application/json", "{\"ok\":0}");
}

void WebPanel::handleApiPid() {
    PIDGains_t g;
    portENTER_CRITICAL(&mux_);
    g = snap_pid_;
    portEXIT_CRITICAL(&mux_);

    parseFloatArg("kp_v", &g.kp_volt);
    parseFloatArg("kd_v", &g.kd_volt);
    parseFloatArg("kp_p", &g.kp_pos);
    parseFloatArg("kv_v", &g.kv_vel);
    parseFloatArg("kp_vd", &g.kp_vel_drive);
    parseFloatArg("ki_t", &g.ki_vel_trim);

    g.kp_volt = clampf(g.kp_volt, 0.0f, 150.0f);
    g.kd_volt = clampf(g.kd_volt, 0.0f, 15.0f);
    g.kp_pos = clampf(g.kp_pos, 0.0f, 5.0f);
    g.kv_vel = clampf(g.kv_vel, 0.0f, 5.0f);
    g.kp_vel_drive = clampf(g.kp_vel_drive, 0.0f, 5.0f);
    g.ki_vel_trim = clampf(g.ki_vel_trim, 0.0f, 2.0f);

    portENTER_CRITICAL(&mux_);
    pending_pid_ = g;
    pending_pid_valid_ = true;
    snap_pid_ = g;
    portEXIT_CRITICAL(&mux_);

    setStatusMessage("Yeni PID katsayilari canli uygulandi!");
    server_.send(200, "application/json", "{\"ok\":1,\"msg\":\"Yeni PID katsayilari uygulandi\"}");
}

void WebPanel::handleApiLqi() {
    LQIGains_t g;
    portENTER_CRITICAL(&mux_);
    g = snap_lqi_;
    portEXIT_CRITICAL(&mux_);

    parseFloatArg("k_x", &g.k_x);
    parseFloatArg("k_v", &g.k_v);
    parseFloatArg("k_th", &g.k_theta);
    parseFloatArg("k_thd", &g.k_theta_dot);
    parseFloatArg("k_i", &g.k_i);

    g.k_x = clampf(g.k_x, 0.0f, 80.0f);
    g.k_v = clampf(g.k_v, 0.0f, 100.0f);
    g.k_theta = clampf(g.k_theta, 0.0f, 200.0f);
    g.k_theta_dot = clampf(g.k_theta_dot, 0.0f, 15.0f);
    g.k_i = clampf(g.k_i, 0.0f, 30.0f);

    portENTER_CRITICAL(&mux_);
    pending_lqi_ = g;
    pending_lqi_valid_ = true;
    snap_lqi_ = g;
    portEXIT_CRITICAL(&mux_);

    setStatusMessage("Yeni LQI katsayilari canli uygulandi!");
    server_.send(200, "application/json", "{\"ok\":1,\"msg\":\"Yeni LQI katsayilari uygulandi\"}");
}

void WebPanel::handleApiTrim() {
    float val = 0.0f;
    if (!parseFloatArg("val", &val)) {
        server_.send(400, "application/json", "{\"ok\":0}");
        return;
    }
    val = clampf(val, -PITCH_TRIM_STATIC_LIMIT_DEG, PITCH_TRIM_STATIC_LIMIT_DEG);
    if (comm_) comm_->setPitchTrimStaticDeg(val);
    portENTER_CRITICAL(&mux_);
    snap_static_trim_deg_ = val;
    portEXIT_CRITICAL(&mux_);
    char msg[64];
    snprintf(msg, sizeof(msg), "Statik Trim = %.2f deg", val);
    setStatusMessage(msg);
    char buf[96];
    snprintf(buf, sizeof(buf), "{\"ok\":1,\"msg\":\"%s\"}", msg);
    server_.send(200, "application/json", buf);
}

void WebPanel::handleApiSave() {
    PIDGains_t pid;
    LQIGains_t lqi;
    float trim;
    ControllerType_t ctrl;
    bool dob_en;
    portENTER_CRITICAL(&mux_);
    pid = snap_pid_;
    lqi = snap_lqi_;
    trim = snap_static_trim_deg_;
    ctrl = snap_ctrl_.controller_type;
    dob_en = snap_ctrl_.dob_enabled;
    portEXIT_CRITICAL(&mux_);

    const bool ok = saveToNvs(pid, lqi, trim, ctrl, dob_en);
    if (ok) {
        setStatusMessage("Tum katsayilar NVS Flash hafizasina kaydedildi!");
        server_.send(200, "application/json", "{\"ok\":1,\"msg\":\"Flash'a kaydedildi!\"}");
    } else {
        setStatusMessage("HATA: NVS kaydi basarisiz!");
        server_.send(500, "application/json", "{\"ok\":0,\"msg\":\"NVS kayit hatasi!\"}");
    }
}

void WebPanel::handleApiResetDefaults() {
    clearNvs();
    const PIDGains_t def_pid = {KP_VOLT, KD_VOLT, KP_POS, KV_VEL, KP_VEL_DRIVE, KI_VEL_TRIM};
    const LQIGains_t def_lqi = {LQI_K_X, LQI_K_V, LQI_K_THETA, LQI_K_THETA_DOT, LQI_K_I};

    portENTER_CRITICAL(&mux_);
    pending_pid_ = def_pid;
    pending_pid_valid_ = true;
    snap_pid_ = def_pid;
    pending_lqi_ = def_lqi;
    pending_lqi_valid_ = true;
    snap_lqi_ = def_lqi;
    snap_static_trim_deg_ = PITCH_TRIM_STATIC_DEG;
    portEXIT_CRITICAL(&mux_);

    if (comm_) {
        comm_->setPitchTrimStaticDeg(PITCH_TRIM_STATIC_DEG);
        comm_->requestControllerSelect(CTRL_PID);
        comm_->requestDobSelect(ENABLE_DOB_DEFAULT);
    }
    setStatusMessage("Varsayilan SSOT katsayilara donuldu (Flash temizlendi).");
    server_.send(200, "application/json", "{\"ok\":1,\"msg\":\"Varsayilana donuldu\"}");
}

void WebPanel::handleApiLog() {
    const String action = server_.arg("action");
    portENTER_CRITICAL(&mux_);
    if (action == "start") {
        log_auto_mode_ = false;
        log_recording_ = true;
        post_estop_countdown_ = 0;
    } else if (action == "stop") {
        log_auto_mode_ = false;
        log_recording_ = false;
        post_estop_countdown_ = 0;
    } else if (action == "clear") {
        clearLogLocked();
        log_auto_mode_ = true;
        log_recording_ = false;
    }
    portEXIT_CRITICAL(&mux_);

    if (action == "start") {
        setStatusMessage("Manuel telemetri kaydi BASLATILDI.");
    } else if (action == "stop") {
        setStatusMessage("Telemetri kaydi DURDURULDU (CSV indirilebilir).");
    } else if (action == "clear") {
        setStatusMessage("Telemetri tamponu temizlendi (otomatik kayit hazir).");
    }
    server_.send(200, "application/json", "{\"ok\":1}");
}

void WebPanel::handleTelemetryCsv() {
    uint16_t head, count;
    PIDGains_t pid;
    LQIGains_t lqi;
    float strim;
    ControllerType_t ctrl;
    bool dob_en;
    bool was_rec;

    portENTER_CRITICAL(&mux_);
    was_rec = log_recording_;
    log_recording_ = false; // Indirme sirasinda indeks kaymasin
    head = log_head_;
    count = log_count_;
    pid = snap_pid_;
    lqi = snap_lqi_;
    strim = snap_static_trim_deg_;
    ctrl = snap_ctrl_.controller_type;
    dob_en = snap_ctrl_.dob_enabled;
    portEXIT_CRITICAL(&mux_);

    server_.sendHeader("Content-Disposition", "attachment; filename=\"robot_telemetry.csv\"");
    server_.sendHeader("Cache-Control", "no-store");
    server_.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server_.send(200, "text/csv; charset=utf-8", "");

    char meta[384];
    snprintf(
        meta,
        sizeof(meta),
        "# ctrl=%s,dob=%d,trim_deg=%.3f,"
        "kp_v=%.4f,kd_v=%.4f,kp_p=%.4f,kv_v=%.4f,kp_vd=%.4f,ki_t=%.4f,"
        "lqi_x=%.4f,lqi_v=%.4f,lqi_th=%.4f,lqi_thd=%.4f,lqi_i=%.4f\n"
        "t_ms,mode,ctrl,dob,holding,imu_ok,pitch_deg,pitch_target_deg,pitch_rate_dps,"
        "pitch_trim_deg,vel_mps,target_vel_mps,pos_m,omega_l_rads,omega_r_rads,"
        "u_bal_v,v_left_v,v_right_v,pwm_l,pwm_r,raw_ay,raw_az\n",
        (ctrl == CTRL_LQI) ? "LQI" : "PID",
        dob_en ? 1 : 0,
        strim,
        pid.kp_volt, pid.kd_volt, pid.kp_pos, pid.kv_vel, pid.kp_vel_drive, pid.ki_vel_trim,
        lqi.k_x, lqi.k_v, lqi.k_theta, lqi.k_theta_dot, lqi.k_i
    );
    server_.sendContent(meta);

    const uint16_t start_idx = (uint16_t)((head + TELEMETRY_LOG_CAPACITY - count) % TELEMETRY_LOG_CAPACITY);
    char chunk[1024];
    size_t used = 0;

    for (uint16_t i = 0; i < count; ++i) {
        const TelemetryRecord_t& r = log_buf_[(start_idx + i) % TELEMETRY_LOG_CAPACITY];
        char line[192];
        const int n = snprintf(
            line,
            sizeof(line),
            "%lu,%s,%s,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%.2f,%.2f\n",
            (unsigned long)r.t_ms,
            modeToStr((RobotMode_t)r.mode),
            (r.flags & 1U) ? "LQI" : "PID",
            (r.flags & 2U) ? 1 : 0,
            (r.flags & 4U) ? 1 : 0,
            (r.flags & 8U) ? 1 : 0,
            (float)r.pitch_deg_x100 * 0.01f,
            (float)r.pitch_target_deg_x100 * 0.01f,
            (float)r.pitch_rate_dps_x20 * 0.05f,
            (float)r.pitch_trim_deg_x100 * 0.01f,
            (float)r.vel_mps_x1000 * 0.001f,
            (float)r.target_vel_mps_x1000 * 0.001f,
            (float)r.pos_m_x1000 * 0.001f,
            (float)r.omega_l_rads_x100 * 0.01f,
            (float)r.omega_r_rads_x100 * 0.01f,
            (float)r.u_bal_v_x100 * 0.01f,
            (float)r.v_left_v_x100 * 0.01f,
            (float)r.v_right_v_x100 * 0.01f,
            (int)r.pwm_l,
            (int)r.pwm_r,
            (float)r.raw_ay_x100 * 0.01f,
            (float)r.raw_az_x100 * 0.01f
        );
        if (n > 0 && (size_t)n < sizeof(line)) {
            if (used + (size_t)n >= sizeof(chunk)) {
                chunk[used] = '\0';
                server_.sendContent(chunk);
                used = 0;
            }
            memcpy(chunk + used, line, (size_t)n);
            used += (size_t)n;
        }
    }
    if (used > 0) {
        chunk[used] = '\0';
        server_.sendContent(chunk);
    }
    server_.sendContent("");

    portENTER_CRITICAL(&mux_);
    if (was_rec) {
        log_recording_ = true;
    }
    portEXIT_CRITICAL(&mux_);
}
