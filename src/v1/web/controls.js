'use strict';
const $=id=>document.getElementById(id), buttons=[...document.querySelectorAll('[data-k]')];
let ws,secret='',state='',pending='',timer,deadline,seq=null,error='',session=0;
const held=new Map();
function showKeys(){
 for(const b of buttons){
  b.disabled=state!=='ARMED'||!!pending;
  b.classList.toggle('on',[...held.values()].includes(b.dataset.k));
 }
}
function clear(){held.clear();showKeys()}
function offline(reason){
 session++;clearTimeout(timer);clearTimeout(deadline);
 ws?.close();ws=null;secret='';state='';pending='';seq=null;window.snapshot=null;clear();
 $('enable').disabled=true;$('login').hidden=false;$('mode').textContent='OFFLINE';
 $('state').textContent='Stop unconfirmed';$('reason').textContent=reason;
 $('data').textContent='Telemetry unavailable';
 for(const id of ['front','material']) removeFrame($(id));
}
function send(){
 if(seq===null||ws?.readyState!==1)return;
 clearTimeout(timer);
 const op=pending||(state==='ARMED'?'drive':'status');
 const msg={id:seq,op};
 if(op==='drive')msg.keys=[...new Set(held.values())].join('');
 seq=null;pending='';ws.send(JSON.stringify(msg));
}
function action(op){
 if(!ws)return;
 if(pending==='estop'&&op!=='estop')return;
 pending=op;clear();$('enable').disabled=true;send();
}
$('stop').onclick=()=>action('estop');
$('enable').onclick=()=>action(state==='ARMED'?'disarm':state==='DISARMED'?'arm':'reset');
function display(s){
 window.snapshot=s;state=s.state;
 if(state!=='ARMED')clear();
 $('mode').textContent=s.mode.toUpperCase();$('state').textContent=state;
 $('reason').textContent=[s.reason,s.interlock,s.esp32_error,...s.diagnostics.map(d=>d.summary)].filter(Boolean).join(' · ');
 $('enable').disabled=!!pending||!!(state==='DISARMED'&&(s.interlock||s.esp32==='offline'));
 $('enable').textContent=state==='ARMED'?'Disable':state==='DISARMED'?'Enable':'Reset stop';
 const n=v=>Number.isFinite(v)?v.toFixed(1):'—';
 $('data').textContent=['ESP32  '+s.esp32,'Battery  '+n(s.battery_v)+' V    '+n(s.temp_c)+' °C',
  'Tracks L / R   '+s.rpm.map(n).join(' / ')+' RPM'+(s.has_encoders?'':' (est.)'),
  'Belt / lift    '+n(s.conveyor_rpm)+' / '+n(s.elevator_rpm)+' RPM',
  'Actuator       '+n(s.actuator_mm)+' mm'].join('\n');showKeys();
}
$('login').onsubmit=e=>{
 e.preventDefault();if(ws)return;
 secret=$('token').value;$('token').value='';error='';
 const sock=ws=new WebSocket('ws://'+location.host+'/ws');
 const id=++session;
 sock.onopen=()=>{if(ws===sock)sock.send(JSON.stringify({token:secret}))};
 sock.onclose=()=>{if(ws===sock)offline(error||'Link lost. Check physical stop before reconnecting.')};
 sock.onmessage=e=>{
  if(ws!==sock)return;
  const s=JSON.parse(e.data);
  if(s.session){
    secret=s.session;
    return;
  }
  if(s.error){error=s.error;offline(error);return}
  if(!$('login').hidden){$('login').hidden=true;for(const name of ['front','material'])camera(name,id)}
  clearTimeout(deadline);deadline=setTimeout(()=>offline('Telemetry timed out'),350);
  seq=s.seq;display(s);if(pending)send();else timer=setTimeout(send,60);
 };
};
function removeFrame(img){if(img.hasAttribute('src')){URL.revokeObjectURL(img.src);img.removeAttribute('src')}}
async function camera(name,id){
 const img=$(name);
 while(session===id){
  let wait=120;
  try{
   const response=await fetch('/camera/'+name,{headers:{'X-Rover-Token':secret},signal:AbortSignal.timeout(900)});
   if(!response.ok)throw Error();
   const blob=await response.blob();if(session!==id)return;
   removeFrame(img);img.src=URL.createObjectURL(blob);
  }catch{if(session===id)removeFrame(img);wait=1500}
  await new Promise(r=>setTimeout(r,wait));
 }
}
function press(id,key){if(state==='ARMED'&&!pending){held.set(id,key);showKeys();send()}}
function release(id){if(held.delete(id)){showKeys();send()}}
for(const b of buttons){
 b.onpointerdown=e=>{if(e.button===0){b.setPointerCapture(e.pointerId);press(e.pointerId,b.dataset.k)}};
 b.onlostpointercapture=b.onpointercancel=b.onpointerup=e=>release(e.pointerId);
}
window.addEventListener('keydown',e=>{
 if(e.code==='Escape'||e.code==='Space'){e.preventDefault();if(!e.repeat)action('estop');return}
 if(e.repeat||e.ctrlKey||e.altKey||e.metaKey||e.target.tagName==='INPUT')return;
 if(/^Key[WASDCRF]$/.test(e.code))press(e.code,e.code.slice(-1).toLowerCase());
});
window.addEventListener('keyup',e=>release(e.code));
function leave(){if(ws)offline('Focus lost. Reconnect and check controller state.')}
window.addEventListener('blur',leave);window.addEventListener('pagehide',leave);
document.addEventListener('visibilitychange',()=>{if(document.hidden)leave()});
showKeys();
