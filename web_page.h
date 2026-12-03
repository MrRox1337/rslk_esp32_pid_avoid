#pragma once
// The control page served at "/". Plain HTML/CSS/JS, no external resources
// (the phone has no internet while joined to the robot's own WiFi).
// Laptop: three columns (status + driving | live graphs | settings + console).
// Narrower screens fall back to two columns, then one.
#include <Arduino.h>

static const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>RSLK Control</title>
<style>
:root{--bg:#f4f5f7;--card:#fff;--fg:#1d2330;--mut:#6b7280;--line:#d9dce3;--grid:#eceef2;--acc:#2563eb;
--go:#16a34a;--stop:#dc2626;--warn:#b45309;--l:#2a78d6;--r:#eb6834;--y:#7c3aed}
@media(prefers-color-scheme:dark){:root{--bg:#111318;--card:#1b1e25;--fg:#e6e8ee;--mut:#9aa1ad;--line:#2c313b;
--grid:#242832;--acc:#60a5fa;--go:#22c55e;--stop:#ef4444;--warn:#f59e0b;--l:#3987e5;--r:#d95926;--y:#a78bfa}}
*{box-sizing:border-box}html,body{overflow-x:hidden;margin:0;background:var(--bg);color:var(--fg);font:14px system-ui,sans-serif}
header{position:sticky;top:0;z-index:5;display:flex;align-items:center;gap:10px;flex-wrap:wrap;padding:10px 16px;
background:var(--card);border-bottom:1px solid var(--line)}
header h1{font-size:17px;margin:0 6px 0 0}
.pill{padding:3px 10px;border-radius:99px;font-weight:600;font-size:13px;background:var(--grid)}
.pill.auto{background:var(--go);color:#fff}.pill.manual{background:var(--acc);color:#fff}
#link{font-size:12px;color:var(--mut)}#link.bad{color:var(--stop);font-weight:600}
.sp{flex:1}
main{display:grid;gap:12px;padding:12px 16px;max-width:1900px;margin:0 auto;
grid-template-columns:280px minmax(0,1fr) 380px;grid-template-areas:"left mid right"}
@media(max-width:1180px){main{grid-template-columns:minmax(0,1fr) minmax(0,1fr);grid-template-areas:"mid mid" "left right"}}
@media(max-width:720px){main{grid-template-columns:minmax(0,1fr);padding:10px;grid-template-areas:"left" "mid" "right"}}
#left{grid-area:left}#mid{grid-area:mid}#right{grid-area:right}
.col{display:flex;flex-direction:column;gap:12px;min-width:0}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:12px}
.card h2{font-size:13px;margin:0 0 8px;color:var(--mut);text-transform:uppercase;letter-spacing:.04em;
display:flex;align-items:center;gap:8px}
.stat{display:grid;grid-template-columns:1fr 1fr;gap:8px 10px}.stat div{font-size:12px;color:var(--mut)}
.stat b{display:block;font-size:16px;color:var(--fg);font-variant-numeric:tabular-nums}
.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center}
button,.btn{padding:9px 12px;font:inherit;font-weight:600;border:1px solid var(--line);border-radius:8px;
background:var(--card);color:var(--fg);cursor:pointer;touch-action:none;user-select:none;text-decoration:none;
display:inline-flex;align-items:center;justify-content:center;gap:6px}
button:hover,.btn:hover{border-color:var(--acc)}button:active,button.on{background:var(--acc);color:#fff;border-color:var(--acc)}
.go{background:var(--go);color:#fff;border:0;min-width:110px}.stop{background:var(--stop);color:#fff;border:0;min-width:110px}
.hot{border-color:var(--warn);color:var(--warn)}
.pad{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:8px}.pad button{padding:14px 0;font-size:20px;min-width:0}
label{display:flex;align-items:center;gap:8px}.mut{color:var(--mut);font-size:12px}
input[type=range]{flex:1}
fieldset{border:1px solid var(--line);border-radius:8px;margin:0 0 8px;padding:6px 10px 8px}
legend{font-size:12px;color:var(--mut);padding:0 4px}
.fields{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:6px 8px}.f4{grid-template-columns:repeat(4,minmax(0,1fr))}.f3{grid-template-columns:repeat(3,minmax(0,1fr))}
.fields label{flex-direction:column;align-items:stretch;gap:3px;font-size:12px;color:var(--mut)}
input[type=number],input[type=text]{width:100%;min-width:0;padding:7px 8px;font:13px ui-monospace,monospace;
border:1px solid var(--line);border-radius:6px;background:var(--bg);color:var(--fg)}
input:focus{outline:2px solid var(--acc);outline-offset:-1px}
.radios{display:flex;gap:12px;flex-wrap:wrap;font-size:13px}.radios label{gap:4px}
.lg{display:flex;gap:14px;flex-wrap:wrap;font-size:12px;color:var(--mut);margin-left:auto;text-transform:none;letter-spacing:0}
.lg span{display:inline-flex;align-items:center;gap:5px;font-variant-numeric:tabular-nums}
.sw{width:16px;height:0;border-top:2px solid}.sw.d{border-top-style:dashed}
canvas{display:block;width:100%;height:230px}.small canvas{height:150px}
.two{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr);gap:12px}@media(max-width:900px){.two{grid-template-columns:minmax(0,1fr)}}
.big{font-size:28px;font-weight:700;font-variant-numeric:tabular-nums}
form{display:flex;gap:8px}pre{margin:8px 0 0;height:190px;overflow:auto;font:12px/1.4 ui-monospace,monospace;
background:var(--bg);border-radius:8px;padding:8px;white-space:pre-wrap}
dialog{border:1px solid var(--line);border-radius:12px;background:var(--card);color:var(--fg);max-width:440px;padding:18px}
dialog::backdrop{background:rgba(0,0,0,.45)}dialog h3{margin:0 0 8px;font-size:16px}dialog p{margin:0 0 14px;line-height:1.45}
</style></head><body>
<header>
 <h1>RSLK Control</h1><span id="mode" class="pill">–</span><span id="link">connecting…</span><span class="sp"></span>
 <label title="Stream live graphs, and remind me to download the log before a new AUTO run clears it">
  <input type="checkbox" id="tel"> Telemetry</label>
 <a class="btn" id="dl" href="/rec" download="rslk_run.csv">Download log</a><button id="clr">Clear log</button>
 <button id="setst" title="Make the robot's current position and heading the start point: offset, distance and heading become 0">Set start point</button>
 <button class="go" id="goBtn">GO (auto)</button><button class="stop" data-c="stop">STOP</button>
</header>
<main>
<section id="left" class="col">
 <div class="card"><h2>Status</h2><div class="stat">
  <div>Distance ahead<b id="dist">–</b></div><div>Offset from start line<b id="lane">–</b></div>
  <div>Heading (IMU)<b id="hdg">–</b></div><div>Sync error<b id="sync">–</b></div>
  <div>Left tgt / meas<b id="l">–</b></div><div>Right tgt / meas<b id="r">–</b></div>
  <div>PWM L / R<b id="pwm">–</b></div><div>Log<b id="recs">–</b></div>
 </div></div>
 <div class="card"><h2>Manual drive</h2><div class="pad" id="pad">
  <button data-s="1" data-t="-.5">↖</button><button data-s="1" data-t="0">↑</button><button data-s="1" data-t=".5">↗</button>
  <button data-s="0" data-t="-1">⟲</button><button class="stop" data-c="stop">■</button><button data-s="0" data-t="1">⟳</button>
  <button data-s="-1" data-t="-.5">↙</button><button data-s="-1" data-t="0">↓</button><button data-s="-1" data-t=".5">↘</button>
 </div>
 <label style="margin-top:12px">Speed <input type="range" id="spd" min="60" max="230" value="150"><b id="spdv">150</b></label>
 <div class="mut" style="margin-top:6px">Hold a button to drive, release to stop. The speed is also the AUTO cruise speed and is saved. Space or Esc stops.</div></div>
</section>
<section id="mid" class="col">
 <div class="card"><h2>Wheel speeds, ticks/s
  <span class="lg"><span><i class="sw" style="color:var(--l)"></i>L meas <b id="vL">–</b></span>
  <span><i class="sw d" style="color:var(--l)"></i>L target <b id="tL">–</b></span>
  <span><i class="sw" style="color:var(--r)"></i>R meas <b id="vR">–</b></span>
  <span><i class="sw d" style="color:var(--r)"></i>R target <b id="tR">–</b></span></span></h2>
  <canvas id="cBoth"></canvas>
  <div class="row" style="margin-top:8px"><span class="mut">Window</span><div class="radios" id="win">
   <label><input type="radio" name="win" value="10">10 s</label><label><input type="radio" name="win" value="30" checked>30 s</label>
   <label><input type="radio" name="win" value="0">Whole log</label></div></div></div>
 <div class="two small">
  <div class="card"><h2>Left wheel <span class="lg"><span><i class="sw" style="color:var(--l)"></i>meas</span>
   <span><i class="sw d" style="color:var(--l)"></i>target</span></span></h2><canvas id="cL"></canvas></div>
  <div class="card"><h2>Right wheel <span class="lg"><span><i class="sw" style="color:var(--r)"></i>meas</span>
   <span><i class="sw d" style="color:var(--r)"></i>target</span></span></h2><canvas id="cR"></canvas></div>
 </div>
 <div class="card small"><h2>Offset from start line<span class="lg"><span><i class="sw" style="color:var(--y)"></i>offset</span>
  <span><i class="sw d" style="color:var(--mut)"></i>start line / passing lane</span></span></h2>
  <div class="row" style="align-items:flex-end;gap:24px;margin-bottom:4px">
   <div><div class="mut">Offset (+ = right)</div><div class="big" id="laneBig">–</div></div>
   <div><div class="mut">Along the line</div><div class="big" id="along" style="font-size:18px">–</div></div>
   <div><div class="mut">Heading</div><div class="big" id="psi" style="font-size:18px">–</div></div>
   <div><div class="mut">Phase</div><div class="big" id="phase" style="font-size:18px">–</div></div>
   <button id="setst2" style="margin-left:auto">Set start point</button></div>
  <canvas id="cLane"></canvas></div>
</section>
<section id="right" class="col">
 <div class="card"><h2>Settings <span id="dirty" class="pill" style="background:var(--warn);color:#fff" hidden>unsaved</span></h2>
  <fieldset><legend>Wheel speed PID</legend><div class="fields f4">
   <label>kp<input type="number" id="kp" data-k="kp" step="0.01" min="0"></label>
   <label>ki<input type="number" id="ki" data-k="ki" step="0.05" min="0"></label>
   <label>kd<input type="number" id="kd" data-k="kd" step="0.001" min="0"></label>
   <label title="Integral zone, ticks/s: the integrator only runs while the error is below this">i-zone<input type="number" id="iz" data-k="iz" step="10" min="0"></label></div></fieldset>
  <fieldset><legend><label><input type="checkbox" id="syncOn"> Wheel sync PID (keeps wheels in step)</label></legend><div class="fields f3">
   <label>sp<input type="number" id="sp" data-k="sp" step="1" min="0"></label>
   <label>si<input type="number" id="si" data-k="si" step="0.1" min="0"></label>
   <label>sd<input type="number" id="sd" data-k="sd" step="0.1" min="0"></label></div></fieldset>
  <fieldset><legend>Motion</legend><div class="fields">
   <label>Acceleration (ticks/s²)<input type="number" id="acc" data-k="acc" step="250" min="0"></label>
   <label>Top speed (from cal)<input type="text" id="maxTps" readonly></label></div></fieldset>
  <fieldset><legend>Serial telemetry (USB)</legend><div class="radios" id="tele">
   <label><input type="radio" name="tele" value="0">Off</label><label><input type="radio" name="tele" value="200">5 Hz</label>
   <label><input type="radio" name="tele" value="100">10 Hz</label><label><input type="radio" name="tele" value="50">20 Hz</label></div></fieldset>
  <div class="row"><button id="save">Save to flash</button><button data-c="load">Reload saved</button>
   <button id="cal">Calibrate…</button><button id="defs">Factory defaults…</button></div>
  <div class="mut" style="margin-top:8px">Changes apply at once. Save keeps them after a restart.</div></div>
 <div class="card"><h2>Console</h2>
  <form id="f"><input type="text" id="c" placeholder="command, e.g. m 120 0  |  imu  |  help" autocomplete="off" autocapitalize="off"><button>Send</button></form>
  <pre id="log"></pre></div>
</section>
</main>
<dialog id="dlg"><h3 id="dlgT"></h3><p id="dlgP"></p><div class="row" id="dlgB" style="justify-content:flex-end"></div></dialog>
<script>
const $=id=>document.getElementById(id),log=$('log'),LS={get(k){try{return localStorage.getItem(k)}catch(e){return null}},
 set(k,v){try{localStorage.setItem(k,v)}catch(e){}}};
let st=null,cfg=null;
// ---------- console ----------
function out(t){log.textContent+=t;if(log.textContent.length>30000)log.textContent=log.textContent.slice(-20000);log.scrollTop=log.scrollHeight}
async function cmd(c){out('> '+c+'\n');let t='';try{t=await (await fetch('/cmd?c='+encodeURIComponent(c))).text();out(t)}
 catch(e){out('(no reply)\n')}loadCfg();return t}
$('f').onsubmit=e=>{e.preventDefault();const c=$('c').value.trim();if(c)cmd(c);$('c').value=''};
document.querySelectorAll('[data-c]').forEach(b=>b.addEventListener('click',()=>{stopPad();cmd(b.dataset.c)}));
// ---------- dialog ----------
function ask(title,text,btns){return new Promise(res=>{const d=$('dlg');$('dlgT').textContent=title;$('dlgP').textContent=text;
 const B=$('dlgB');B.innerHTML='';btns.forEach(([k,lab,cls])=>{const b=document.createElement('button');b.textContent=lab;
 if(cls)b.className=cls;b.onclick=()=>{d.close();res(k)};B.appendChild(b)});d.onclose=()=>res(d.returnValue||null);d.showModal()})}
// ---------- GO, with the log reminder ----------
const logKey=()=>st?st.boot+':'+st.run:'';
$('dl').addEventListener('click',()=>LS.set('rslkDownloaded',logKey()));
const notSaved=()=>st&&st.recN>0&&LS.get('rslkDownloaded')!==logKey();
$('clr').onclick=async()=>{if(notSaved()&&await ask('Clear the log?','The log holds '+st.recS.toFixed(1)+' s that you haven\'t downloaded.',
 [['no','Cancel'],['yes','Clear it','stop']])!=='yes')return;cmd('clearlog')};
const setStart=()=>cmd('setstart');$('setst').onclick=setStart;$('setst2').onclick=setStart;
$('goBtn').onclick=async()=>{stopPad();
 if($('tel').checked&&notSaved()){
  const a=await ask('Download the last log first?','The log holds '+st.recS.toFixed(1)+' s that you haven\'t downloaded. Starting AUTO clears it.',
   [['cancel','Cancel'],['go','Start anyway','hot'],['dl','Download, then start','go']]);
  if(a==='dl'){$('dl').click();await new Promise(r=>setTimeout(r,1500))}else if(a!=='go')return}
 cmd('go')};
// ---------- settings ----------
async function loadCfg(){try{cfg=await (await fetch('/config')).json()}catch(e){return}
 document.querySelectorAll('[data-k]').forEach(i=>{if(document.activeElement!==i)i.value=cfg[i.dataset.k]});
 $('syncOn').checked=!!cfg.sync;$('maxTps').value=cfg.maxTps+' ticks/s';
 const tv=cfg.tele?String(cfg.teleMs):'0';document.querySelectorAll('[name=tele]').forEach(r=>r.checked=r.value===tv);
 $('dirty').hidden=!cfg.dirty;$('save').classList.toggle('hot',!!cfg.dirty)}
document.querySelectorAll('[data-k]').forEach(i=>i.addEventListener('change',()=>{if(i.value!=='')cmd(i.dataset.k+' '+i.value)}));
$('syncOn').onchange=e=>cmd('sync '+(e.target.checked?1:0));
document.querySelectorAll('[name=tele]').forEach(r=>r.onchange=()=>cmd('tele '+r.value));
$('save').onclick=()=>cmd('save');
$('cal').onclick=async()=>{if(await ask('Calibrate?','Lift the wheels off the ground first. Both wheels spin at full speed for about 3 s to measure top speed and encoder directions.',
 [['no','Cancel'],['yes','Wheels are lifted, calibrate','go']])==='yes'){stopPad();cmd('cal')}};
$('defs').onclick=async()=>{if(await ask('Factory defaults?','This erases every saved setting and restarts the robot with the config.h defaults.',
 [['no','Cancel'],['yes','Erase and restart','stop']])==='yes')cmd('defaults')};
// ---------- manual drive pad ----------
const spd=$('spd');let spdSynced=false;spd.oninput=()=>{spdSynced=true;$('spdv').textContent=spd.value};
spd.onchange=()=>fetch('/speed?v='+spd.value).catch(()=>{});
let timer=null,held=null;
function send(){const v=+spd.value;fetch('/drive?s='+Math.round(held.dataset.s*v)+'&t='+Math.round(held.dataset.t*v)).catch(()=>{})}
function stopPad(){if(!held)return;clearInterval(timer);held.classList.remove('on');held=null;fetch('/cmd?c=stop').catch(()=>{})}
document.querySelectorAll('#pad [data-s]').forEach(b=>{
 b.addEventListener('pointerdown',e=>{e.preventDefault();stopPad();held=b;b.classList.add('on');send();timer=setInterval(send,150)});
 ['pointerup','pointerleave','pointercancel'].forEach(ev=>b.addEventListener(ev,stopPad))});
document.addEventListener('visibilitychange',stopPad);
document.addEventListener('keydown',e=>{if((e.key===' '||e.key==='Escape')&&!/INPUT/.test(document.activeElement.tagName)){e.preventDefault();stopPad();cmd('stop')}});
// ---------- status ----------
const PH={cruise:'cruise',overtake:'overtake',merge:'merge'};
let busy=false;setInterval(async()=>{if(busy)return;busy=true;try{const s=await (await fetch('/status')).json();st=s;
 const m=s.mode.split('/');$('mode').textContent=s.mode;$('mode').className='pill '+m[0].toLowerCase();
 $('dist').textContent=s.dist.toFixed(0)+' cm';$('sync').textContent=s.sync.toFixed(0)+' ticks';
 $('l').textContent=s.tgtL.toFixed(0)+' / '+s.velL.toFixed(0);$('r').textContent=s.tgtR.toFixed(0)+' / '+s.velR.toFixed(0);
 $('pwm').textContent=s.outL+' / '+s.outR;$('lane').textContent=s.lane.toFixed(1)+' cm';
 $('hdg').textContent=s.imu?s.hdg.toFixed(1)+'°':'no IMU';$('recs').textContent=s.recS.toFixed(1)+' s';
 $('dl').textContent='Download log ('+s.recS.toFixed(1)+' s)';
 const auto=m[0]==='AUTO';$('laneBig').textContent=(s.lane>=0?'+':'')+s.lane.toFixed(1)+' cm';
 $('along').textContent=s.x.toFixed(1)+' cm';$('psi').textContent=s.psi.toFixed(1)+'°';
 $('phase').textContent=auto?(m[1]||'cruise'):s.moving?'moving':m[0].toLowerCase();
 if(!spdSynced){spdSynced=true;spd.value=s.cruise;$('spdv').textContent=spd.value}
 $('dirty').hidden=!s.dirty;$('save').classList.toggle('hot',!!s.dirty);
 $('link').textContent='connected';$('link').className=''}catch(e){$('link').textContent='no link';$('link').className='bad'}busy=false},300);
// ---------- live graphs ----------
// rows from /live: [t_ms, mode, tgtL, velL, tgtR, velR, outL, outR, y_mm, x_mm]; mode 1-3 = AUTO phases, 4 = manual
let S=[],next=0,runKey='',livebusy=false;
$('tel').checked=LS.get('rslkTel')!=='0';$('tel').onchange=()=>{LS.set('rslkTel',$('tel').checked?'1':'0');drawAll()};
document.querySelectorAll('[name=win]').forEach(r=>r.onchange=drawAll);
async function pollLive(){if(livebusy||!$('tel').checked)return;livebusy=true;
 try{for(let i=0;i<10;i++){const r=await (await fetch('/live?from='+next)).json(),k=r.boot+':'+r.run;
  if(k!==runKey){runKey=k;S=[]}
  for(const a of r.s)S.push({t:a[0]/1000,m:a[1],tl:a[2],vl:a[3],tr:a[4],vr:a[5],y:a[8]/10});
  next=r.next;if(!r.more)break}
  if(S.length>4000)S=S.slice(-3000);drawAll()}catch(e){}livebusy=false}
setInterval(pollLive,250);
function css(v){return getComputedStyle(document.documentElement).getPropertyValue(v).trim()}
function ticks(lo,hi,n){const raw=(hi-lo)/n,m=Math.pow(10,Math.floor(Math.log10(raw))),st=[1,2,2.5,5,10].map(x=>x*m).find(x=>x>=raw);
 const a=[];for(let v=Math.ceil(lo/st)*st;v<=hi+1e-9;v+=st)a.push(+v.toFixed(6));return a}
function chart(id,lines,o){const cv=$(id),d=devicePixelRatio||1,W=cv.clientWidth,H=cv.clientHeight;
 if(cv.width!==Math.round(W*d)||cv.height!==Math.round(H*d)){cv.width=Math.round(W*d);cv.height=Math.round(H*d)}
 const g=cv.getContext('2d');g.setTransform(d,0,0,d,0,0);g.clearRect(0,0,W,H);
 const L=48,R=10,T=8,B=22,pw=W-L-R,ph=H-T-B,mut=css('--mut'),grid=css('--grid');
 g.font='11px system-ui,sans-serif';
 if(o.msg){g.fillStyle=mut;g.textAlign='center';g.fillText(o.msg,W/2,H/2);return}
 const t1=o.t1,t0=o.t0;let lo=o.lo,hi=o.hi;
 for(const ln of lines)for(const p of o.pts){const v=ln.f(p);if(v==null)continue;if(v<lo)lo=v;if(v>hi)hi=v}
 const pad=(hi-lo)*.06;lo-=pad;hi+=pad;
 const X=t=>L+(t-t0)/Math.max(t1-t0,1e-3)*pw,Y=v=>T+ph-(v-lo)/(hi-lo)*ph;
 g.lineWidth=1;g.strokeStyle=grid;g.fillStyle=mut;g.textAlign='right';
 for(const v of ticks(lo,hi,4)){const y=Math.round(Y(v))+.5;g.beginPath();g.moveTo(L,y);g.lineTo(L+pw,y);g.stroke();g.fillText(v,L-6,y+4)}
 g.textAlign='center';for(const v of ticks(t0,t1,6)){g.fillText(v+' s',X(v),H-6)}
 for(const r of o.refs||[]){g.strokeStyle=mut;g.setLineDash([4,4]);g.beginPath();g.moveTo(L,Y(r));g.lineTo(L+pw,Y(r));g.stroke()}
 g.save();g.beginPath();g.rect(L,T,pw,ph);g.clip();
 for(const ln of lines){g.strokeStyle=ln.c;g.lineWidth=ln.dash?1.5:2;g.setLineDash(ln.dash?[6,4]:[]);g.lineJoin='round';g.beginPath();
  let pen=false,pt=-1;for(const p of o.pts){const v=ln.f(p);if(v==null||p.t-pt>.3)pen=false;pt=p.t;if(v==null)continue;
   if(pen)g.lineTo(X(p.t),Y(v));else{g.moveTo(X(p.t),Y(v));pen=true}}g.stroke()}
 g.restore();g.setLineDash([])}
function drawAll(){const tel=$('tel').checked,w=+document.querySelector('[name=win]:checked').value;
 const lc=css('--l'),rc=css('--r'),yc=css('--y');
 let msg=!tel?'Telemetry is off: tick Telemetry at the top to see live graphs':!S.length?'No data yet: graphs fill while the robot drives':null;
 const tEnd=S.length?S[S.length-1].t:0,t0=w&&tEnd>w?tEnd-w:(S.length?S[0].t:0),t1=w?Math.max(tEnd,t0+w):Math.max(tEnd,t0+1);
 const pts=S.filter(p=>p.t>=t0),o={pts,t0,t1,lo:0,hi:400,msg};
 chart('cBoth',[{f:p=>p.tl,c:lc,dash:1},{f:p=>p.tr,c:rc,dash:1},{f:p=>p.vl,c:lc},{f:p=>p.vr,c:rc}],o);
 chart('cL',[{f:p=>p.tl,c:lc,dash:1},{f:p=>p.vl,c:lc}],o);
 chart('cR',[{f:p=>p.tr,c:rc,dash:1},{f:p=>p.vr,c:rc}],o);
 const lane=cfg?cfg.laneCm*cfg.side:30;
 chart('cLane',[{f:p=>p.y,c:yc}],{pts,t0,t1,lo:Math.min(0,lane)-5,hi:Math.max(0,lane)+5,refs:[0,lane],msg});
 const last=S[S.length-1];['vL','tL','vR','tR'].forEach((id,i)=>$(id).textContent=last?[last.vl,last.tl,last.vr,last.tr][i]:'–')}
addEventListener('resize',drawAll);matchMedia('(prefers-color-scheme:dark)').addEventListener('change',drawAll);
loadCfg();drawAll();
</script></body></html>)HTML";
