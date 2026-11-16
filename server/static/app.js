'use strict';
const $ = id => document.getElementById(id);
const labels = {FORWARD:'TIẾN',BACKWARD:'LÙI',STRAFE_LEFT:'TRÁI',STRAFE_RIGHT:'PHẢI',ROTATE_LEFT:'XOAY TRÁI',ROTATE_RIGHT:'XOAY PHẢI',STOP:'DỪNG'};
let active='STOP', heldKey=null, heldPointer=null, timer=null, connected=false;
let epoch=null, hold=null, sending=false, pending=null, stopPending=false;
let socket=null, lastFrame=0, lastErrorAt=0;
const speed=()=>Number($('speed').value);
function label(){
 $('movement').textContent=labels[active];
 document.querySelectorAll('[data-direction]').forEach(b=>b.classList.toggle('pressed',b.dataset.direction===active));
}
function clearHold(){clearInterval(timer);timer=null;heldKey=null;heldPointer=null;hold=null;active='STOP';label();}
async function post(path, body){
 const controller=new AbortController(),deadline=setTimeout(()=>controller.abort(),250);
 try {
  const response=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:body?JSON.stringify(body):undefined,signal:controller.signal,cache:'no-store'});
  if(!response.ok)throw new Error('HTTP '+response.status);
  return await response.json();
 }finally{clearTimeout(deadline);}
}
// One in-flight HTTP command, STOP ahead of any queued heartbeat.
async function command(direction){
 if(direction==='STOP'){stopPending=true;pending=null;}
 else {
  if(!connected || !hold)return;
  pending={direction,speed:speed(),control_epoch:hold.epoch,hold_id:hold.id,client_seq:++hold.seq};
 }
 if(sending)return;
 sending=true;
 try {
  while(stopPending || pending){
   const stopping=stopPending,body=stopping?null:pending;
   if(stopping)stopPending=false;else pending=null;
   try {
    const result=await post(stopping?'/api/stop':'/api/move',body);
    if(stopping)epoch=result.control_epoch;
   }catch(error){
    clearHold();pending=null;connected=false;
    lastErrorAt=Date.now();
    $('message').textContent='Lệnh thất bại: '+error.message+'. Thả và nhấn lại khi kết nối sẵn sàng.';
    if(!stopping)stopPending=true;
   }
  }
 }finally{sending=false;}
}
function stop(){clearHold();command('STOP');}
function uuid(){
 // crypto.randomUUID is not available on plain HTTP LAN origins in all browsers.
 const b=crypto.getRandomValues(new Uint8Array(16));b[6]=(b[6]&15)|64;b[8]=(b[8]&63)|128;
 const s=Array.from(b,v=>v.toString(16).padStart(2,'0')).join('');
 return `${s.slice(0,8)}-${s.slice(8,12)}-${s.slice(12,16)}-${s.slice(16,20)}-${s.slice(20)}`;
}
function start(direction){
 // A new hold must use the epoch returned by the preceding STOP.
 if(!connected || !epoch || sending || stopPending || document.hidden)return false;
 hold={id:uuid(),epoch,seq:0};active=direction;label();command(direction);
 timer=setInterval(()=>{if(active!=='STOP')command(active);},100);
 return true;
}
for(const button of document.querySelectorAll('[data-direction]')){
 button.addEventListener('contextmenu',e=>e.preventDefault());
 button.addEventListener('pointerdown',e=>{
  e.preventDefault();if(!connected || heldKey!==null || heldPointer!==null || (e.pointerType==='mouse' && e.button!==0))return;
  if(start(button.dataset.direction)){heldPointer=e.pointerId;try{button.setPointerCapture(e.pointerId)}catch{}}
 });
 for(const name of ['pointerup','pointercancel','lostpointercapture'])button.addEventListener(name,e=>{if(e.pointerId===heldPointer)stop();});
}
$('stop').addEventListener('pointerdown',e=>{e.preventDefault();stop();});
$('stop').addEventListener('click',stop);
$('speed').addEventListener('input',()=>{$('speedLabel').textContent=speed()+'%';});
const keys={ArrowUp:'FORWARD',ArrowDown:'BACKWARD',ArrowLeft:'STRAFE_LEFT',ArrowRight:'STRAFE_RIGHT',w:'FORWARD',s:'BACKWARD',a:'STRAFE_LEFT',d:'STRAFE_RIGHT',q:'ROTATE_LEFT',e:'ROTATE_RIGHT'};
document.addEventListener('keydown',e=>{
 if(e.code==='Space'){e.preventDefault();stop();return;}
 const key=e.key.length===1?e.key.toLowerCase():e.key;
 if(keys[key]){e.preventDefault();if(!e.repeat && connected && heldKey===null && heldPointer===null && start(keys[key]))heldKey=key;}
});
document.addEventListener('keyup',e=>{const key=e.key.length===1?e.key.toLowerCase():e.key;if(key===heldKey)stop();});
window.addEventListener('blur',stop);
document.addEventListener('visibilitychange',()=>{if(document.hidden)stop();});
window.addEventListener('pagehide',()=>{clearHold();fetch('/api/stop',{method:'POST',keepalive:true}).catch(()=>{});});
function value(id,v){$(id).textContent=typeof v==='number'&&Number.isFinite(v)?v.toFixed(2):'—';}
function render(frame){
 const s=frame.status,i=frame.imu,m=frame.motors;
 if(hold && (hold.epoch!==s.control_epoch || !s.device_online))stop();
 epoch=s.control_epoch;connected=Boolean(s.device_online);
 $('connection').textContent=connected?'● ESP32 online':'● ESP32 offline';$('connection').className=connected?'pill good':'pill bad';
 $('deviceOnline').textContent=connected?'Đã kết nối LAN':'Offline';$('deviceIp').textContent=s.ip||'—';
 const stale=s.telemetry_fresh===false,age=s.telemetry_age_ms;
 $('robotState').textContent=(s.state||'—')+(stale&&age!=null?` (dữ liệu cũ ${age} ms)`:'');
 $('uptime').textContent=s.device_uptime_ms==null?'—':(s.device_uptime_ms/1000).toFixed(1)+' s'+(stale?' (cũ)':'');
 $('systemError').textContent=s.error||s.stop_reason||'Không có lỗi được báo.';
 $('imuStatus').textContent=i.valid?(i.read_error?'Mẫu cuối còn mới · lỗi đọc IMU':'Sẵn sàng'):
  i.reason==='TELEMETRY_LOST'||(!i.reason&&stale)?'Mất dữ liệu telemetry IMU':
  i.reason==='READ_ERROR'?'Lỗi đọc IMU':i.reason==='STALE'?(i.read_error?'Dữ liệu quá hạn · lỗi đọc IMU':'Dữ liệu quá hạn'):
  i.reason==='UNAVAILABLE'?'Lỗi kết nối/khởi tạo IMU':
  i.reason==='NO_SAMPLE'?'Chưa có dữ liệu':
  i.age_ms!=null?'Dữ liệu quá hạn':i.connected?'Chưa có dữ liệu':'Lỗi kết nối/khởi tạo IMU';
 $('updated').textContent=i.age_ms==null?'—':`Tuổi mẫu: ${i.age_ms} ms`;
 for(const field of ['ax','ay','az','gx','gy','gz'])value(field,i.valid?i[field]:null);
 for(const field of ['mx','my','mz'])value(field,i.mag_valid?i[field]:null);
 for(const w of ['FL','FR','RL','RR']){value('pwm'+w,m.ok?m[w].applied_pwm:null);value('rpm'+w,m.ok&&m[w].encoder_valid?m[w].rpm:null);}
 if(Date.now()-lastErrorAt>=3000)$('message').textContent=connected?'Đang nhận dữ liệu qua Ubuntu.':'Đang chờ ESP32 kết nối Ubuntu.';
}
function offline(){
 if(active!=='STOP')stop();connected=false;
 $('connection').textContent='● Mất kết nối Ubuntu';$('connection').className='pill bad';
 $('deviceOnline').textContent='Không có dữ liệu';$('deviceIp').textContent='—';$('robotState').textContent='—';$('uptime').textContent='—';
 $('imuStatus').textContent='Không có dữ liệu';$('updated').textContent='—';
 for(const field of ['ax','ay','az','gx','gy','gz','mx','my','mz'])value(field,null);
 for(const w of ['FL','FR','RL','RR']){value('pwm'+w,null);value('rpm'+w,null);}
 $('systemError').textContent='Mất dashboard; watchdog thiết bị phải tự dừng.';
}
function connect(){
 socket=new WebSocket(`${location.protocol==='https:'?'wss':'ws'}://${location.host}/ws/telemetry`);
 socket.addEventListener('message',event=>{try{render(JSON.parse(event.data));lastFrame=Date.now();}catch{socket.close();}});
 socket.addEventListener('close',()=>{offline();setTimeout(connect,1000);});
 socket.addEventListener('error',()=>socket.close());
}
setInterval(()=>{if(connected && Date.now()-lastFrame>750){offline();socket.close();}},200);
label();connect();
