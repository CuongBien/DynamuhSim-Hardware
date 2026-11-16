const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const {webcrypto:crypto}=require('node:crypto');
const elements=new Map(),intervals=new Map(),requests=[],sockets=[];
let nextId=1;
function el(id){
 if(!elements.has(id))elements.set(id,{value:'25',dataset:{},handlers:{},classList:{toggle(){}},
  addEventListener(type,handler){this.handlers[type]=handler},setPointerCapture(){}});
 return elements.get(id);
}
const buttons=['FORWARD','BACKWARD','STRAFE_LEFT','STRAFE_RIGHT','ROTATE_LEFT','ROTATE_RIGHT'].map(id=>{
 const button=el(id);button.dataset.direction=id;return button;
});
const document={handlers:{},hidden:false,getElementById:el,querySelectorAll:()=>buttons,
 addEventListener(type,handler){this.handlers[type]=handler}};
class WebSocket {
 constructor(){this.handlers={};sockets.push(this)}
 addEventListener(type,handler){this.handlers[type]=handler}
 close(){this.handlers.close?.()}
}
const window={handlers:{},addEventListener(type,handler){this.handlers[type]=handler}};
const context=vm.createContext({document,window,location:{protocol:'http:',host:'localhost:8000'},
 crypto,WebSocket,AbortController,Date,Number,JSON,Error,Uint8Array,
 setInterval(f,ms){const id=nextId++;intervals.set(id,{f,ms});return id},clearInterval(id){intervals.delete(id)},
 setTimeout:()=>nextId++,clearTimeout(){},
 fetch(path,options){return new Promise((resolve,reject)=>requests.push({path,body:options.body?JSON.parse(options.body):null,
  resolve(epoch){resolve({ok:true,json:async()=>({direction:path==='/api/stop'?'STOP':'FORWARD',control_epoch:epoch})})},reject}));}
});
vm.runInContext(fs.readFileSync('server/static/app.js','utf8'),context);
const run=s=>vm.runInContext(s,context);
const flush=async()=>{for(let i=0;i<30;i++)await Promise.resolve()};
const event=key=>({key,code:'',repeat:false,preventDefault(){}});
function frame(epoch,online=true,metadata={},motors={}){
 sockets.at(-1).handlers.message({data:JSON.stringify({
  status:{device_online:online,control_epoch:epoch,state:'STOPPED',...metadata},
  imu:{valid:false,connected:false,mag_valid:false},
  motors:{ok:false,...Object.fromEntries(['FL','FR','RL','RR'].map(w=>[w,{}])),...motors}
 })});
}
(async()=>{
 assert.equal(requests.length,0,'load must not send motion');
 let epoch=crypto.randomUUID();frame(epoch);
 document.handlers.keydown(event('W'));
 assert.equal(requests[0].body.direction,'FORWARD');
 assert.equal(requests[0].body.control_epoch,epoch);
 for(const timer of intervals.values())if(timer.ms===100)timer.f();
 document.handlers.keyup(event('W'));
 requests[0].resolve(epoch);await flush();
 assert.equal(requests[1].path,'/api/stop','release must discard queued heartbeat');
 epoch=crypto.randomUUID();requests[1].resolve(epoch);await flush();frame(epoch);
 assert.equal(run('active'),'STOP');
 document.handlers.keydown(event('q'));assert.equal(requests[2].body.direction,'ROTATE_LEFT');
 const newerEpoch=crypto.randomUUID();frame(newerEpoch); // Backend STOP/reconnect revokes old hold.
 assert.equal(run('active'),'STOP');requests[2].resolve(epoch);await flush();
 assert.equal(requests[3].path,'/api/stop');requests[3].resolve(newerEpoch);await flush();frame(newerEpoch);
 assert.equal(run('active'),'STOP','new epoch must not resume old hold');
 const pointer={pointerId:9,pointerType:'touch',preventDefault(){}};
 el('ROTATE_RIGHT').handlers.pointerdown(pointer);
 assert.equal(requests[4].body.direction,'ROTATE_RIGHT');
 el('ROTATE_RIGHT').handlers.pointercancel(pointer);
 requests[4].resolve(newerEpoch);await flush();assert.equal(requests[5].path,'/api/stop');requests[5].resolve(newerEpoch);await flush();
 document.handlers.keydown(event('ArrowUp'));requests[6].reject(new Error('HTTP 409'));await flush();
 assert.equal(run('active'),'STOP');assert.equal(run('hold'),null);assert.equal(requests[7].path,'/api/stop');
 requests[7].resolve(newerEpoch);await flush();frame(newerEpoch);
 assert.equal(run('active'),'STOP','restored connection must not resume motion');
 document.handlers.keydown(event('w'));
 requests[8].resolve(newerEpoch);await flush();
 for(const timer of intervals.values())if(timer.ms===100)timer.f();
 assert.equal(requests[9].body.hold_id,requests[8].body.hold_id);
 assert.equal(requests[9].body.client_seq,2,'held button must send real increasing heartbeats');
 document.handlers.keyup(event('w'));
 document.handlers.keydown(event('d'));
 assert.equal(run('active'),'STOP','new hold must wait for pending STOP and its new epoch');
 assert.equal(run('heldKey'),null,'ignored key must not latch control');
 requests[9].resolve(newerEpoch);await flush();
 assert.equal(requests[10].path,'/api/stop');
 document.handlers.keydown(event('d'));
 assert.equal(requests.length,11,'new MOVE cannot race in-flight STOP');
 const finalEpoch=crypto.randomUUID();requests[10].resolve(finalEpoch);await flush();frame(finalEpoch);
 document.handlers.keydown(event('d'));
 assert.equal(requests[11].body.control_epoch,finalEpoch);
 document.handlers.keyup(event('d'));requests[11].resolve(finalEpoch);await flush();
 requests[12].resolve(finalEpoch);await flush();
 frame(finalEpoch,true,{ip:'192.168.1.10',device_uptime_ms:12345,telemetry_fresh:false,telemetry_age_ms:600});
 assert.equal(el('deviceIp').textContent,'192.168.1.10');
 assert.match(el('robotState').textContent,/dữ liệu cũ 600 ms/);
 assert.match(el('uptime').textContent,/12.3 s.*cũ/);
 assert.equal(el('ax').textContent,'—','stale metadata must not invent IMU data');
 frame(finalEpoch,true,{state:'STOPPED',stop_reason:'Command STOP'},
       {ok:true,FL:{commanded_speed:63,applied_pwm:0},FR:{commanded_speed:63,applied_pwm:-63}});
 assert.equal(el('pwmFL').textContent,'0.00','show applied PWM, not requested target');
 assert.equal(el('pwmFR').textContent,'-63.00');
 assert.equal(el('systemError').textContent,'Command STOP');
 for(const cancellation of ['pointerup','lostpointercapture','blur','visibilitychange']){
  const index=requests.length;
  el('FORWARD').handlers.pointerdown(pointer);
  assert.equal(requests[index].path,'/api/move');
  assert.equal(el('robotState').textContent,'STOPPED','press alone must not report MOVING');
  if(cancellation==='blur')window.handlers.blur();
  else if(cancellation==='visibilitychange'){
   document.hidden=true;document.handlers.visibilitychange();
  }else el('FORWARD').handlers[cancellation](pointer);
  assert.equal(run('active'),'STOP');assert.equal(run('hold'),null);
  requests[index].resolve(finalEpoch);await flush();
  assert.equal(requests.at(-1).path,'/api/stop');requests.at(-1).resolve(finalEpoch);await flush();
  if(document.hidden){
   const before=requests.length;document.handlers.keydown(event('w'));
   assert.equal(requests.length,before,'hidden tab cannot start a new hold');
   document.hidden=false;
  }
  frame(finalEpoch);
 }
 window.handlers.pagehide();
 assert.equal(requests.at(-1).path,'/api/stop','pagehide sends best-effort keepalive STOP');
 requests.at(-1).resolve(finalEpoch);await flush();
 el('ax').textContent='9.8';el('pwmFR').textContent='25';sockets.at(-1).close();
 assert.equal(el('ax').textContent,'—');assert.equal(el('pwmFR').textContent,'—');
 console.log('PASS: hold heartbeats; STOP priority; no new MOVE during STOP; epoch revocation; no auto-resume; aged metadata; stale measurements cleared');
})().catch(error=>{console.error(error);process.exitCode=1});
