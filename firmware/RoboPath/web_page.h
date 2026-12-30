#pragma once
#include <Arduino.h>

// Tuning page, served by the ESP32 at http://192.168.4.1 (works with no internet).
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>RoboPath Tuner</title>
<style>
:root{--bg:#f3f4f1;--card:#fff;--ink:#1b1f1d;--mut:#5e6863;--line:#d5dad6;--acc:#0b6e5b;--bad:#b3261e}
@media(prefers-color-scheme:dark){:root{--bg:#141816;--card:#1e2421;--ink:#e9eeeb;--mut:#9caaa3;--line:#37413c;--acc:#4fc3a8;--bad:#ff8a80}}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.4 system-ui,sans-serif}
header{position:sticky;top:0;z-index:2;background:var(--card);border-bottom:1px solid var(--line);padding:10px 14px}
.in{max-width:1000px;margin:auto}
.top{display:flex;gap:8px;align-items:center}
.stat{flex:1;min-width:0}
#st{font-weight:700}
#msg{color:var(--mut);font-size:13px}
button{font:inherit;font-weight:600;min-height:44px;padding:0 14px;border-radius:8px;border:1px solid var(--line);background:var(--card);color:var(--ink);cursor:pointer}
button:focus-visible,input:focus-visible{outline:3px solid var(--acc);outline-offset:2px}
#go{background:#0b6e5b;color:#fff;border-color:#0b6e5b}
.all{display:flex;gap:6px;align-items:center;font-weight:600;min-height:44px}
@media(max-width:480px){.top{flex-wrap:wrap}.stat{flex-basis:100%}.top button{flex:1}}
#stop{background:#b3261e;color:#fff;border-color:#b3261e;min-width:84px}
main{max-width:1000px;margin:auto;padding:14px;display:grid;gap:14px;grid-template-columns:repeat(auto-fit,minmax(300px,1fr))}
section{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px;min-width:0}
h2{font-size:16px;margin:0 0 10px}
.wide{grid-column:1/-1}
.bars{display:grid;grid-template-columns:repeat(7,1fr);gap:6px;text-align:center;font-size:12px;font-variant-numeric:tabular-nums}
.tube{height:90px;border:1px solid var(--line);border-radius:5px;position:relative;overflow:hidden}
.fill{position:absolute;left:0;right:0;bottom:0;background:var(--mut)}
.on .fill{background:var(--acc)}
.badS{color:var(--bad);font-weight:700}
.mut{color:var(--mut)}
canvas{width:100%;height:130px;display:block;margin-top:12px;border:1px solid var(--line);border-radius:5px}
#map{height:min(70vh,460px);margin-top:0}
.nums{display:flex;flex-wrap:wrap;gap:4px 18px;margin-top:8px;font-size:13px;font-variant-numeric:tabular-nums}
.row{display:grid;grid-template-columns:1fr 84px;gap:2px 10px;align-items:center;padding:6px 0}
.row input[type=range]{grid-column:1/-1;width:100%;accent-color:var(--acc);height:26px;margin:0}
input[type=number]{font:inherit;width:100%;padding:6px;border:1px solid var(--line);border-radius:6px;background:var(--bg);color:var(--ink)}
#wf .row{grid-template-columns:110px 1fr;gap:8px 10px}
#wf input{font:inherit;width:100%;min-width:0;padding:9px;border:1px solid var(--line);border-radius:6px;background:var(--bg);color:var(--ink)}
input[type=checkbox]{width:24px;height:24px;justify-self:end;accent-color:var(--acc)}
.btns{display:flex;flex-wrap:wrap;gap:8px;margin-top:12px}
</style>
</head>
<body>
<header><div class="in top">
  <div class="stat"><div id="st">Connecting</div><div id="msg" role="status"></div></div>
  <label class="all"><input type="checkbox" id="all">All tasks</label><button id="go">Start</button><button id="stop">STOP</button>
</div></header>
<main id="main">
<section class="wide">
  <h2>Live map</h2>
  <canvas id="map" aria-label="Map of the line seen by the robot"></canvas>
  <div class="mut" style="font-size:12px">Dark = line seen by the IR sensors. Junction exits: green = driven, orange = not tried yet, red = no line found. S = start, B = box square, D = drop square, x = line end, M = maze entrance.</div>
  <div class="nums"><span>ToF left <b id="t0">-</b></span><span>front <b id="t1">-</b></span><span>right <b id="t2">-</b> mm</span><span>Carrying box <b id="box">-</b></span></div>
  <div class="btns">
    <button data-c="gOpen">Grip open</button><button data-c="gClose">Grip close</button>
    <button data-c="gUp">Arm up</button><button data-c="gDown">Arm down</button>
  </div>
</section>
<section class="wide">
  <h2>Sensors</h2>
  <div class="bars" id="bars"></div>
  <canvas id="cv" aria-label="Line position over the last 10 seconds"></canvas>
  <div class="mut" style="font-size:12px">Line position, last 10 s. Top = line at robot's right, bottom = left.</div>
  <div class="nums"><span>Position <b id="pos">-</b></span><span>Left PWM <b id="l">-</b></span><span>Right PWM <b id="r">-</b></span><span>Speed <b id="sl">-</b> / <b id="sr">-</b> mm/s</span><span>Encoder counts <b id="el">-</b> / <b id="er">-</b></span><span>Loop work <b id="us">-</b> of 5.0 ms</span></div>
  <div class="btns">
    <button data-c="cal">Calibrate (6 s)</button>
    <button data-c="testL">Test left wheel</button>
    <button data-c="testR">Test right wheel</button>
    <button data-c="encA">Encoder: start</button>
    <button data-c="encB">Encoder: 1 m done</button>
    <button data-c="metre">Drive 1 m</button>
    <button data-c="spin">Turn 5 times</button>
    <button data-c="wall">Wall following</button>
    <button data-c="save">Save settings</button>
    <button data-c="defaults">Load defaults</button>
  </div>
  <div id="note" class="mut" role="status" style="margin-top:8px;min-height:21px">Changes apply immediately. Press Save settings to keep them after power off.</div>
</section>
<section class="wide">
  <h2>Wi-Fi</h2>
  <div id="net" class="mut">-</div>
  <form id="wf">
    <div class="row"><label for="wn">Network name</label><input id="wn" maxlength="32" autocapitalize="none" autocomplete="off" spellcheck="false">
    <label for="wp">Password</label><input id="wp" type="password" maxlength="63" autocomplete="off"></div>
    <div class="btns"><button>Save and join</button><button type="button" id="wx">Forget network</button></div>
  </form>
  <div id="wnote" class="mut" role="status" style="margin-top:8px;min-height:21px">Your home Wi-Fi or phone hotspot. It must be 2.4 GHz.</div>
</section>
</main>
<script>
const $=id=>document.getElementById(id);
let thr=450,trace=[];
const note=(t,bad)=>{$('note').textContent=t;$('note').className=bad?'badS':'mut'};

async function req(url,post){
  const c=new AbortController(),t=setTimeout(()=>c.abort(),2000);
  try{
    const r=await fetch(url,{method:post?'POST':'GET',signal:c.signal,cache:'no-store'});
    const b=await r.text();
    if(!r.ok)throw new Error(b);
    return b;
  }catch(e){throw e.name==='AbortError'||e instanceof TypeError?new Error('No reply from robot'):e}
  finally{clearTimeout(t)}
}

for(let i=0;i<7;i++){
  const d=document.createElement('div');
  d.innerHTML='<div class="nm">'+(i==0?'L':i==6?'R':i+1)+'</div><div class="tube"><div class="fill"></div></div><b class="n">-</b><div class="mut f">-</div><div class="mut w">-</div>';
  $('bars').append(d);
}
$('bars').insertAdjacentHTML('afterend','<div class="mut" style="font-size:12px;margin-top:4px">Under each bar: blackness 0-1000, filtered ADC, raw ADC.</div>');

function addParam(p,sec){
  const row=document.createElement('div');row.className='row';
  const id='p_'+p.k,sw=p.mn==0&&p.mx==1&&p.st==1;
  const lab=document.createElement('label');lab.htmlFor=id;lab.textContent=p.l;
  const num=document.createElement('input');num.id=id;
  row.append(lab,num);
  let rng,last=p.v;
  const show=v=>{last=v;if(sw)num.checked=v>0.5;else{num.value=v;rng.value=v}if(p.k=='lineThr')thr=v;if(p.k=='allTasks')$('all').checked=v>0.5};
  const send=async v=>{
    try{
      show(parseFloat(await req('/set?k='+p.k+'&v='+encodeURIComponent(v),1)));
      note(p.l+' set. Not saved yet.');
    }catch(e){show(last);note(p.l+' not changed: '+e.message,1)}
  };
  if(sw){num.type='checkbox';num.onchange=()=>send(num.checked?1:0)}
  else{
    num.type='number';num.inputMode='decimal';
    rng=document.createElement('input');rng.type='range';rng.setAttribute('aria-label',p.l);
    for(const e of[num,rng]){e.min=p.mn;e.max=p.mx;e.step=p.st}
    num.step='any';
    rng.oninput=()=>num.value=rng.value;
    rng.onchange=()=>send(rng.value);
    num.onchange=()=>send(num.value);
    row.append(rng);
  }
  show(p.v);sec.append(row);
}

async function loadParams(){
  const ps=JSON.parse(await req('/params'));
  document.querySelectorAll('.grp').forEach(e=>e.remove());
  const secs={};
  for(const p of ps){
    if(!secs[p.g]){
      const s=secs[p.g]=document.createElement('section');s.className='grp';
      const h=document.createElement('h2');h.textContent=p.g;s.append(h);$('main').append(s);
    }
    addParam(p,secs[p.g]);
  }
}

async function cmd(c){
  try{
    const t=await req('/cmd?c='+c,1);
    if(t!='OK')note(t);
    if(c=='defaults'||c=='encB')await loadParams();
  }catch(e){note(e.message,1)}
}
document.querySelectorAll('[data-c]').forEach(b=>b.onclick=()=>cmd(b.dataset.c));
async function wifi(n,p){
  const say=(t,bad)=>{$('wnote').textContent=t;$('wnote').className=bad?'badS':'mut'};
  try{say(await req('/wifi?n='+encodeURIComponent(n)+'&p='+encodeURIComponent(p),1));$('wp').value=''}catch(e){say(e.message,1)}
}
$('wf').onsubmit=e=>{e.preventDefault();const n=$('wn').value.trim();n?wifi(n,$('wp').value):$('wn').focus()};
$('wx').onclick=()=>{if(confirm('Forget the saved network?'))wifi('','')};
$('all').onchange=async()=>{const e=$('all');
  try{e.checked=parseFloat(await req('/set?k=allTasks&v='+(e.checked?1:0),1))>0.5;const p=$('p_allTasks');if(p)p.checked=e.checked;
    note(e.checked?'Start runs every task up to the finish.':'Start stops after placing the box.')}
  catch(x){e.checked=!e.checked;note('Not changed: '+x.message,1)}};
$('go').onclick=()=>cmd('start');
$('stop').onclick=()=>cmd('stop');

function draw(){
  const c=$('cv'),k=devicePixelRatio||1,w=c.clientWidth,h=c.clientHeight;
  if(c.width!=Math.round(w*k)||c.height!=Math.round(h*k)){c.width=Math.round(w*k);c.height=Math.round(h*k)}
  const g=c.getContext('2d'),css=getComputedStyle(document.documentElement);
  g.setTransform(k,0,0,k,0,0);g.clearRect(0,0,w,h);
  g.strokeStyle=css.getPropertyValue('--line');g.lineWidth=1;
  g.beginPath();g.moveTo(0,h/2);g.lineTo(w,h/2);g.stroke();
  const now=performance.now();
  while(trace.length&&now-trace[0][0]>10000)trace.shift();
  g.strokeStyle=css.getPropertyValue('--acc');g.lineWidth=2;g.beginPath();
  trace.forEach(([t,p],i)=>{const x=w-(now-t)/10000*w,y=h/2-p/45*(h/2-6);i?g.lineTo(x,y):g.moveTo(x,y)});
  g.stroke();
}

const M={run:-1,p:[],n:[],r:null};
function drawMap(){
  const c=$('map'),k=devicePixelRatio||1,w=c.clientWidth,h=c.clientHeight;
  c.width=Math.round(w*k);c.height=Math.round(h*k);
  const g=c.getContext('2d'),css=getComputedStyle(document.documentElement),r=M.r;
  if(!r)return;
  // robot x (forward at the start) goes up on the screen, robot y (left) goes left
  let x0=r.x-200,x1=r.x+200,y0=r.y-200,y1=r.y+200;
  for(const p of M.p){x0=Math.min(x0,p[0]-160);x1=Math.max(x1,p[0]+160);y0=Math.min(y0,p[1]-160);y1=Math.max(y1,p[1]+160)}
  const z=Math.min(w/(y1-y0),h/(x1-x0)),X=y=>w/2-(y-(y0+y1)/2)*z,Y=x=>h/2-(x-(x0+x1)/2)*z;
  g.setTransform(k,0,0,k,0,0);
  g.fillStyle=css.getPropertyValue('--ink');
  const q=Math.max(2,r.pitch*z);
  for(const p of M.p){const C=Math.cos(p[2]),S=Math.sin(p[2]);
    for(let i=0;i<7;i++)if(p[3]>>i&1){const l=(3-i)*r.pitch;g.fillRect(X(p[1]+r.ax*S+l*C)-q/2,Y(p[0]+r.ax*C-l*S)-q/2,q,q)}}
  g.strokeStyle=css.getPropertyValue('--acc');g.lineWidth=1.5;g.beginPath();
  M.p.forEach((p,i)=>i?g.lineTo(X(p[1]),Y(p[0])):g.moveTo(X(p[1]),Y(p[0])));g.stroke();
  g.font='bold 13px system-ui';g.textAlign='center';g.textBaseline='middle';
  for(const n of M.n){const a=X(n[2]),b=Y(n[1]);
    for(let i=0;i<n[3].length;i+=2){g.strokeStyle=['#f39c12','#1fa971','#d63a2f'][n[3][i+1]];g.lineWidth=4;
      g.beginPath();g.moveTo(a,b);g.lineTo(a-Math.sin(n[3][i])*18,b-Math.cos(n[3][i])*18);g.stroke()}
    g.fillStyle='#2457a6';g.beginPath();g.arc(a,b,n[0]==1?5:9,0,7);g.fill();
    g.fillStyle='#fff';g.fillText(['S','','x','D','B','M'][n[0]],a,b+1)}
  g.save();g.translate(X(r.y),Y(r.x));g.rotate(-r.th);g.fillStyle='#d6336c';
  g.beginPath();g.moveTo(0,-14);g.lineTo(9,9);g.lineTo(-9,9);g.fill();g.restore();
}
async function pollMap(){
  let more=false;
  try{
    const d=JSON.parse(await req('/map?run='+M.run+'&from='+M.p.length));
    if(d.run!=M.run||d.from!=M.p.length){M.p=[];M.run=d.run}
    if(d.from==M.p.length)for(let i=0;i+4<d.p.length;i+=5)M.p.push([d.p[i],d.p[i+1],d.p[i+2]/10*Math.PI/180,d.p[i+3],d.p[i+4]]);
    M.n=d.n;M.r=d;more=M.p.length<d.total;drawMap();
  }catch(e){}
  setTimeout(pollMap,more?20:250);
}

async function poll(){
  try{
    const d=JSON.parse(await req('/data'));
    if(!document.querySelector('.grp'))await loadParams();
    $('st').textContent=d.st;$('msg').textContent=d.msg;
    $('net').textContent=d.net==2?'Joined. On that network open http://robopath.local or http://'+d.ip:d.net==1?'Not joined yet: network not found, or wrong password.':'No network saved. Using RoboPath-Tuner only.';
    $('pos').textContent=d.pos.toFixed(0)+' mm';
    for(let i=0;i<3;i++)$('t'+i).textContent=!(d.tok>>i&1)?'no sensor':d.tof[i]<0?'-':d.tof[i];
    $('box').textContent=d.box?'yes':'no';for(const k of['sl','sr','el','er'])$(k).textContent=d[k];$('l').textContent=d.l;$('r').textContent=d.r;
    $('us').textContent=(d.us/1000).toFixed(1);
    [...$('bars').children].forEach((e,i)=>{
      e.classList.toggle('on',d.norm[i]>thr);
      e.querySelector('.fill').style.height=d.norm[i]/10+'%';
      e.querySelector('.n').textContent=d.cal?d.norm[i]:'-';
      e.querySelector('.f').textContent=d.filt[i];
      e.querySelector('.w').textContent=d.raw[i];
    });
    if(d.bad){
      const b=[];for(let i=0;i<7;i++)if(d.bad>>i&1)b.push('IR'+(i+1));
      $('msg').textContent+=' ('+b.join(', ')+')';
    }
    if(d.run)trace.push([performance.now(),d.pos]);
    draw();
  }catch(e){$('st').textContent='DISCONNECTED';$('msg').textContent=e.message}
  setTimeout(poll,100);
}
poll();pollMap();
</script>
</body>
</html>)HTML";
