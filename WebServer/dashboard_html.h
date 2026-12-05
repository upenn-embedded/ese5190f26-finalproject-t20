// Live pose page served at /dashboard by handleDashboard() in WebServer.ino.
// The page fetches /pose every 100 ms and shows the pose that handlePose() returns.
// Include this file only from WebServer.ino, since each include adds another copy of the page.
#pragma once

#include <Arduino.h>

const char dashboardHtml[] PROGMEM = R"HTML(
<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>DeskDozer live pose</title><style>
body{margin:0;background:#0b0c0e;color:#f4f4f6;font:16px system-ui,sans-serif}main{max-width:900px;margin:auto;padding:28px 20px}
h1{margin:0 0 5px;font-size:30px}.muted{color:#aeb0b6}#status{display:inline-block;margin:18px 0;padding:7px 12px;border-radius:20px;background:#423a1a;color:#ffd878}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:12px;margin:8px 0 24px}.card{background:#191b20;border:1px solid #33363d;border-radius:12px;padding:16px}
.label{color:#aeb0b6;font-size:13px}.value{font-size:27px;font-weight:700;margin-top:8px}svg{width:100%;height:auto;background:#17191d;border:1px solid #33363d;border-radius:12px}
#trail{fill:none;stroke:#4a91ff;stroke-width:.7;opacity:.65}#robot{fill:#5cadff;stroke:white;stroke-width:.5}#nose{stroke:white;stroke-width:1.4;stroke-linecap:round}
#goalMarker{stroke:#ffce70;stroke-width:1;fill:none}#goalLine{stroke:#ffce70;stroke-width:.5;stroke-dasharray:2 1}
.chart{width:100%;height:220px;display:block;background:#17191d;border:1px solid #33363d;border-radius:12px;margin:8px 0 22px;box-sizing:border-box}
.legend{font-size:13px;color:#aeb0b6}.legend span{margin-right:16px}select{background:#191b20;color:#f4f4f6;border:1px solid #555b66;border-radius:7px;padding:7px}
@media(max-width:500px){.grid{gap:6px}.card{padding:10px}.value{font-size:19px}}
</style></head><body><main><h1>DeskDozer live pose</h1><div class="muted">AVR wheel odometry · board coordinates in cm</div>
<div id="status">Waiting for AVR telemetry</div><div class="grid"><div class="card"><div class="label">X</div><div id="x" class="value">—</div></div>
<div class="card"><div class="label">Y</div><div id="y" class="value">—</div></div><div class="card"><div class="label">Heading</div><div id="heading" class="value">—</div></div></div>
<div class="grid"><div class="card"><div class="label">Active goal</div><div id="goal" class="value">—</div></div>
<div class="card"><div class="label">Distance error</div><div id="distanceError" class="value">—</div></div>
<div class="card"><div class="label">Heading error</div><div id="headingError" class="value">—</div></div></div>
<p id="goalDetail" class="muted">No active goal.</p>
<svg viewBox="-5 -5 130 110" role="img" aria-label="Robot position on the 120 by 100 centimeter board">
<rect x="0" y="0" width="120" height="100" fill="#22262d" stroke="#68707c" stroke-width=".5"/>
<path d="M 0 25 H 120 M 0 50 H 120 M 0 75 H 120 M 30 0 V 100 M 60 0 V 100 M 90 0 V 100" stroke="#414650" stroke-width=".3"/>
<polyline id="trail" points=""/><line id="goalLine" visibility="hidden"/><g id="goalMarker" visibility="hidden"><circle r="3"/><path d="M -5 0 H 5 M 0 -5 V 5"/></g><g id="marker"><circle id="robot" r="2.5"/><line id="nose" x1="0" y1="0" x2="5" y2="0"/></g></svg>
<p class="muted">Origin: top left · X right · Y down · 0° right · positive clockwise. Blue line is this browser session’s trail.</p>
<h2>Goal errors</h2><label for="goalSelect">Command history </label><select id="goalSelect"><option value="">Waiting for a goal</option></select>
<p class="legend"><span style="color:#ffce70">● Distance</span><span style="color:#5cadff">● |X error|</span><span style="color:#ba9bff">● |Y error|</span></p>
<canvas id="positionChart" class="chart" aria-label="Position errors in centimeters over time"></canvas>
<p class="legend"><span style="color:#f18c91">● Heading error to travel direction</span></p>
<canvas id="headingChart" class="chart" aria-label="Absolute heading error in degrees over time"></canvas>
<p id="detail" class="muted">Open this page while the robot is running the PID route.</p></main><script>
const trail=[],goals=[];let lastSequence=null,activeGoal=null,selectedGoal=null;
const byId=id=>document.getElementById(id);
const angleError=rad=>Math.atan2(Math.sin(rad),Math.cos(rad))*180/Math.PI;
function drawChart(id,samples,fields,unit){
const canvas=byId(id),ratio=window.devicePixelRatio||1,w=canvas.clientWidth,h=canvas.clientHeight;
canvas.width=Math.round(w*ratio);canvas.height=Math.round(h*ratio);const ctx=canvas.getContext('2d');ctx.scale(ratio,ratio);
const left=48,right=w-12,top=14,bottom=h-28,plotW=right-left,plotH=bottom-top;
ctx.font='12px system-ui';ctx.strokeStyle='#3d424b';ctx.fillStyle='#aeb0b6';ctx.lineWidth=1;
const maxY=Math.max(unit==='cm'?5:10,...samples.flatMap(s=>fields.map(f=>s[f.key])))*1.1;
for(let i=0;i<=4;i++){const y=bottom-plotH*i/4;ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(right,y);ctx.stroke();ctx.fillText((maxY*i/4).toFixed(0),4,y+4)}
const duration=samples.length?Math.max(1,(samples[samples.length-1].time-samples[0].time)/1000):1;
ctx.fillText(unit,4,12);ctx.fillText('0',left,bottom+17);ctx.fillText(duration.toFixed(1)+' s',Math.max(left,right-42),bottom+17);
if(samples.length<2){ctx.fillText(samples.length?'Collecting samples…':'No samples yet',left+12,top+25);return}
for(const field of fields){ctx.strokeStyle=field.color;ctx.lineWidth=2;ctx.beginPath();samples.forEach((s,i)=>{const x=left+plotW*((s.time-samples[0].time)/1000)/duration,y=bottom-plotH*s[field.key]/maxY;i?ctx.lineTo(x,y):ctx.moveTo(x,y)});ctx.stroke()}
}
function drawHistory(){const goal=goals[selectedGoal];const samples=goal?goal.samples:[];
drawChart('positionChart',samples,[{key:'distance',color:'#ffce70'},{key:'x',color:'#5cadff'},{key:'y',color:'#ba9bff'}],'cm');
drawChart('headingChart',samples,[{key:'heading',color:'#f18c91'}],'deg')}
byId('goalSelect').addEventListener('change',e=>{selectedGoal=Number(e.target.value);drawHistory()});window.addEventListener('resize',drawHistory);
async function refresh(){try{const response=await fetch('/pose',{cache:'no-store'});if(!response.ok)throw Error('No AVR pose received yet');const p=await response.json();
document.getElementById('x').textContent=p.xCm.toFixed(2)+' cm';document.getElementById('y').textContent=p.yCm.toFixed(2)+' cm';
document.getElementById('heading').textContent=(p.headingRad*180/Math.PI).toFixed(1)+'°';
const status=document.getElementById('status');status.textContent=p.stale?'Telemetry stale':p.operation===1?'Seeking target':p.operation===2?'Pushing':'Waiting';
status.style.background=p.stale?'#50302e':'#1b493b';status.style.color=p.stale?'#ffb0a8':'#9bedcc';
document.getElementById('detail').textContent='Packet '+p.sequence+' · received '+(p.ageMs/1000).toFixed(1)+' s ago';
if(p.goal){const g=p.goal,dx=g.xCm-p.xCm,dy=g.yCm-p.yCm,distance=Math.hypot(dx,dy),heading=Math.abs(angleError(g.headingRad-p.headingRad));
byId('goal').textContent='#'+(g.index+1);byId('distanceError').textContent=distance.toFixed(2)+' cm';byId('headingError').textContent=heading.toFixed(1)+'°';
byId('goalDetail').textContent='Goal #'+(g.index+1)+': ('+g.xCm.toFixed(2)+', '+g.yCm.toFixed(2)+') cm · heading '+(g.headingRad*180/Math.PI).toFixed(1)+'°';
byId('goalMarker').setAttribute('transform','translate('+g.xCm+' '+g.yCm+')');byId('goalMarker').setAttribute('visibility','visible');
byId('goalLine').setAttribute('x1',p.xCm);byId('goalLine').setAttribute('y1',p.yCm);byId('goalLine').setAttribute('x2',g.xCm);byId('goalLine').setAttribute('y2',g.yCm);byId('goalLine').setAttribute('visibility','visible');
if(!activeGoal||activeGoal.index!==g.index||activeGoal.x!==g.xCm||activeGoal.y!==g.yCm){
activeGoal={index:g.index,x:g.xCm,y:g.yCm,heading:g.headingRad,samples:[]};goals.push(activeGoal);selectedGoal=goals.length-1;
const option=document.createElement('option');option.value=selectedGoal;option.textContent='Goal #'+(g.index+1)+' · ('+g.xCm.toFixed(1)+', '+g.yCm.toFixed(1)+')';byId('goalSelect').add(option);byId('goalSelect').value=selectedGoal}
if(lastSequence!==p.sequence&&!p.stale){activeGoal.samples.push({time:Date.now(),x:Math.abs(dx),y:Math.abs(dy),distance,heading});drawHistory()}
}else{activeGoal=null;byId('goal').textContent='—';byId('distanceError').textContent='—';byId('headingError').textContent='—';byId('goalDetail').textContent='No active goal.';byId('goalMarker').setAttribute('visibility','hidden');byId('goalLine').setAttribute('visibility','hidden')}
if(lastSequence!==p.sequence){lastSequence=p.sequence;trail.push(p.xCm+','+p.yCm);if(trail.length>500)trail.shift();document.getElementById('trail').setAttribute('points',trail.join(' '));}
document.getElementById('marker').setAttribute('transform','translate('+p.xCm+' '+p.yCm+') rotate('+(p.headingRad*180/Math.PI)+')');
}catch(e){document.getElementById('status').textContent=e.message;document.getElementById('status').style.background='#50302e';document.getElementById('status').style.color='#ffb0a8';}}
drawHistory();refresh();setInterval(refresh,100);
</script></body></html>
)HTML";
