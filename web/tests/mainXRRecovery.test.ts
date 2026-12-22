// @vitest-environment jsdom
// Actual app composition and controls; only WebGL and network are replaced.
import {afterEach,expect,it,vi} from 'vitest';
import fixture from '../../schemas/fixtures/robot-state-valid.json';
import type {VRFrame} from '../src/protocol/messages';

const driver=vi.hoisted(()=>({loop:null as XRFrameRequestCallback|null,frame:null as null|((frame:VRFrame,source:'manual')=>void),startFails:false,stopFails:false}));
vi.mock('../src/scenes/simulationScene',async importOriginal=>{
 const actual=await importOriginal<typeof import('../src/scenes/simulationScene')>();
 return {...actual,SimulationScene:class {
  constructor(_root:HTMLElement,options:any){driver.frame=options.onFrame;}
  start(){} dispose(){} resetConnection(){} setArmSafetyState(){} setRuntimeSummary(){}
  setQuestControllerSupport(){} applyRobotState(){} resetCameraView(){}
  setArClawPreview(){}
  async startXR(_session:XRSession,loop:XRFrameRequestCallback){
   if(driver.startFails)throw Error('renderer unavailable');
   driver.loop=loop;
  }
  async stopXR(){if(driver.stopFails)throw Error('renderer teardown failed');}
  updateXRPresentation(){} renderXR(){}
 }};
});

class MemorySocket {
 static current:MemorySocket;
 readyState=0;sent:any[]=[];onopen:(()=>void)|null=null;onclose:(()=>void)|null=null;
 onmessage:((event:{data:string})=>void)|null=null;
 constructor(){MemorySocket.current=this;}
 send(value:string){this.sent.push(JSON.parse(value));}
 close(){this.readyState=3;}
 receive(value:unknown){this.onmessage?.({data:JSON.stringify(value)});}
 open(){this.readyState=1;this.onopen?.();}
}
const originalXR=Object.getOwnPropertyDescriptor(navigator,'xr');
afterEach(()=>{window.dispatchEvent(new Event('pagehide'));vi.unstubAllGlobals();vi.restoreAllMocks();vi.resetModules();
 driver.startFails=driver.stopFails=false;driver.loop=null;driver.frame=null;document.body.innerHTML='';
 if(originalXR)Object.defineProperty(navigator,'xr',originalXR);else Reflect.deleteProperty(navigator,'xr');});

it.each(['unsupported','support-query','denied','reference-space','renderer','teardown'])(
 'restores desktop after VR %s failure only after stop acknowledgement and fresh preparation',async failure=>{
 let now=1;vi.spyOn(performance,'now').mockImplementation(()=>now);
 vi.stubGlobal('WebSocket',MemorySocket);
 driver.startFails=failure==='renderer';driver.stopFails=failure==='teardown';
 const session=Object.assign(new EventTarget(),{visibilityState:'visible',inputSources:[],
  requestReferenceSpace:async()=>{if(failure==='reference-space')throw Error('reference unavailable');return {};},
  end:async()=>{session.dispatchEvent(new Event('end'));}});
 Object.defineProperty(navigator,'xr',{configurable:true,value:{
  isSessionSupported:async()=>{if(failure==='support-query')throw Error('query failed');return failure!=='unsupported';},
  requestSession:async()=>{if(failure==='denied')throw Error('permission denied');return session;}}});
 document.body.innerHTML='<div id="app"></div>';
 await import('../src/main');const wire=MemorySocket.current;wire.open();
 let seq=0;
 function feedback(mode='READY',extra:Record<string,unknown>={}){wire.receive({...fixture,backend:'LEBAI_FAKE',mode,
  preparation_required:true,preparation_unlocked:false,manual_input_ready:false,
  finite_position:{policy:'finite_position_offline',phase:'ready',generation:1,entered_steps:0,
   motion_id:null,reason:null,hardware_verified:false,vr_enabled:true,pitch_enabled:true},...extra});}
 function frame(){now+=20;driver.frame!({v:1,type:'vr_frame',session_id:'manual',seq:++seq,client_mono_ms:performance.now(),
  tracking_valid:true,visibility:'visible',right:{p:[.3,0,.3],q:[0,0,0,1],grip:false,trigger:0}},'manual');}
 const button=(selector:string)=>document.querySelector<HTMLButtonElement>(selector)!;
 feedback();frame();
 button('.command-button--vr').click();
 if(failure==='teardown'){
  await vi.waitFor(()=>expect(button('.command-button--vr').dataset.state).toBe('active'));
  expect(button('[data-hold="z+"]').disabled).toBe(true);
  button('.command-button--vr').click();
 }
 await vi.waitFor(()=>expect(button('.command-button--vr').dataset.state).toBe('error'));
 const stopCount=wire.sent.filter(m=>m.type==='disarm').length;
 const stop=wire.sent.filter(m=>m.type==='disarm').at(-1);expect(stop).toBeDefined();
 feedback();frame();expect(button('.command-button--arm').disabled).toBe(true);
 expect(button('[data-hold="z+"]').disabled).toBe(true);
 wire.receive({v:1,type:'disarm_ack',request_id:stop.request_id});
 expect(button('.command-button--arm').disabled).toBe(true);
 feedback('ARMED',{manual_input_ready:true});frame();
 expect(button('[data-hold="z+"]').disabled).toBe(true);
 expect(button('.command-button--arm').disabled).toBe(true);
 feedback();frame();
 expect(button('.command-button--arm').disabled).toBe(false);
 button('.command-button--arm').click();const arm=wire.sent.at(-1);
 wire.receive({v:1,type:'arm_ack',request_id:arm.request_id});
 button('.command-button--prepare').click();const prepare=wire.sent.at(-1);
 expect(prepare.type).toBe('prepare_request');
 wire.receive({v:1,type:'prepare_ack',request_id:prepare.request_id});
 feedback('ARMED',{manual_input_ready:true});frame();
 const up=button('[data-hold="z+"]');expect(up.disabled).toBe(false);
 up.setPointerCapture=()=>{};up.hasPointerCapture=()=>false;
 const pointer=(type:string)=>{const event=new Event(type,{bubbles:true});Object.assign(event,{pointerId:7,button:0});up.dispatchEvent(event);};
 pointer('pointerdown');frame();
 expect(wire.sent.filter(m=>m.type==='finite_position_input').at(-1)).toMatchObject({kind:'held',vector:[0,0,1]});
 pointer('pointerup');expect(wire.sent.at(-1)).toMatchObject({type:'finite_position_input',kind:'release'});
 expect(wire.sent.filter(m=>m.type==='disarm')).toHaveLength(stopCount);
 feedback('FAULT',{fault:'stop_unverified'});frame();
 expect(up.disabled).toBe(true);expect(button('.command-button--arm').disabled).toBe(true);
},15000);
it('allows closing the real connection even when a fault cannot be reset',async ()=>{
 const url=window.location.pathname;
 window.history.replaceState(null,'','/teleop/real/');
 vi.stubGlobal('isSecureContext',true);
 vi.stubGlobal('WebSocket',MemorySocket);
 Object.defineProperty(navigator,'xr',{configurable:true,value:{}});
 document.body.innerHTML='<div id="app"></div>';
 try {
  await import('../src/main');
  const connection=document.querySelector<HTMLButtonElement>('.console-entry-button')!;
  expect(connection.textContent).toBe('连接真机');
  connection.click();
  const wire=MemorySocket.current;
  wire.open();
  wire.receive({...fixture,backend:'LEBAI',real_robot_mode:'control',mode:'FAULT',
   fault:'position_tcp_outside_startup_envelope',preparation_required:true,
   preparation_unlocked:false,manual_input_ready:false,
   finite_position:{policy:'finite_position_web',phase:'fault',generation:1,entered_steps:2,motion_id:2,
    continuous_sweep:true,arm_sweep:true,vr_enabled:true,pitch_enabled:false,hardware_verified:false,
    reason:'position_tcp_outside_startup_envelope'}});
  expect(connection.textContent).toBe('断开真机');
  expect(connection.hidden).toBe(false);
  expect(connection.disabled).toBe(false);
  const sent=wire.sent.length;
  connection.click();
  expect(wire.readyState).toBe(3);
  expect(wire.sent).toHaveLength(sent);
  expect(connection.textContent).toBe('连接真机');
  expect(document.querySelector('.entry-status')?.textContent).toContain('已断开');
  expect(connection.disabled).toBe(true);
  connection.click();
  expect(MemorySocket.current).toBe(wire);
 } finally {window.history.replaceState(null,'',url);}
});

it.each(['occupied','timeout','mismatch'])('allows manual retry after %s, ignores the retired connection',async problem=>{
 const path=window.location.pathname;
 window.history.replaceState(null,'','/teleop/real/');
 vi.stubGlobal('isSecureContext',true);
 vi.stubGlobal('WebSocket',MemorySocket);
 Object.defineProperty(navigator,'xr',{configurable:true,value:{}});
 document.body.innerHTML='<div id="app"></div>';
 try {
  await import('../src/main');
  vi.useFakeTimers();
  const button=document.querySelector<HTMLButtonElement>('.console-entry-button')!;
  const status=document.querySelector('.entry-status')!;
  button.click();
  const first=MemorySocket.current;
  if(problem!=='timeout') first.open();
  if(problem==='occupied'){
   first.receive({v:1,type:'connection_rejected',reason:'controller_occupied',message:'已有控制端'});
   expect(status.textContent).toContain('占用');
  }else if(problem==='mismatch'){
   first.receive({...fixture,backend:'LEBAI_FAKE'});
  }else{
   vi.advanceTimersByTime(10_000);
   expect(status.textContent).toContain('不可达');
  }
  expect(first.readyState).toBe(3);
  vi.advanceTimersByTime(30_000);
  expect(MemorySocket.current).toBe(first);
  expect(button.disabled).toBe(false);
  button.click();
  const retry=MemorySocket.current;
  expect(retry).not.toBe(first);
  retry.open();
  first.onopen?.();
  first.onclose?.();
  first.receive({v:1,type:'connection_rejected',reason:'backend_fault',message:'old'});
  vi.advanceTimersByTime(20_000);
  expect(retry.readyState).toBe(1);
  expect(button.textContent).toBe('断开真机');
  expect(retry.sent.map(m=>m.type)).toEqual(['hello']);
  expect(document.querySelector<HTMLButtonElement>('.command-button--arm')!.disabled).toBe(true);
 }finally{
  vi.useRealTimers();
  window.history.replaceState(null,'',path);
 }
});

it('keeps one AR owner through B, stale feedback, re-unlock, prepare and a new neutral Grip',async()=>{
 const path=window.location.pathname;
 window.history.replaceState(null,'','/teleop/real/');
 vi.stubGlobal('isSecureContext',true);
 vi.stubGlobal('WebSocket',MemorySocket);
 let t=0;
 vi.spyOn(performance,'now').mockImplementation(()=>t);
 const buttons=Array.from({length:7},()=>({value:0,pressed:false}));
 const input={handedness:'right',profiles:['meta-quest-touch-plus'],gripSpace:{},gamepad:{buttons}};
 const session=Object.assign(new EventTarget(),{visibilityState:'visible',environmentBlendMode:'alpha-blend',
  requestReferenceSpace:async()=>({}),inputSources:[input],end:async()=>session.dispatchEvent(new Event('end'))});
 Object.defineProperty(navigator,'xr',{configurable:true,value:{requestSession:async()=>session}});
 document.body.innerHTML='<div id="app"></div>';
 try {
  await import('../src/main');
  const button=(selector:string)=>document.querySelector<HTMLButtonElement>(selector)!;
  button('.console-entry-button').click();
  const wire=MemorySocket.current;wire.open();
  const feedback=(mode:string,generation=1)=>{
   wire.receive({...fixture,mode,backend:'LEBAI',real_robot_mode:'control',preparation_required:true,
    preparation_unlocked:false,manual_input_ready:mode==='ARMED',robot_state:'IDLE',fault:null,
    finite_position:{policy:'finite_position_web',phase:'ready',generation,entered_steps:0,motion_id:null,
     continuous_sweep:true,arm_sweep:true,vr_enabled:true,pitch_enabled:false,hardware_verified:false,
     grasp_pose:'side',spin_enabled:true,reason:null}});
  };
  feedback('READY');
  const ar=button('.command-button--ar');
  expect(ar.disabled).toBe(false);ar.click();
  await vi.waitFor(()=>expect(ar.dataset.state).toBe('active'));
  const pose=(x:number,y:number,z:number)=>({transform:{position:{x,y,z},orientation:{x:0,y:0,z:0,w:1}}});
  const frame=(keys:number[]=[],dt=20,x=0)=>{
   t+=dt;
   buttons.forEach((b,i)=>{b.pressed=keys.includes(i);b.value=Number(b.pressed);});
   driver.loop!(t,{getViewerPose:()=>pose(0,1.6,0),getPose:()=>pose(x,1.2,-.4)} as unknown as XRFrame);
  };
  const messages=(type:string)=>wire.sent.filter(m=>m.type===type);
  const ackStop=()=>{
   const stop=messages('disarm').at(-1);
   if(stop)wire.receive({v:1,type:'disarm_ack',request_id:stop.request_id});
  };
  const prepare=(generation:number)=>{
   feedback('READY',generation);frame();frame([4]);
   const arm=messages('arm_request').at(-1);
   expect(arm).toBeDefined();
   wire.receive({v:1,type:'arm_ack',request_id:arm.request_id});
   frame();frame([4]);
   const prepare=messages('prepare_request').at(-1);
   expect(prepare).toBeDefined();
   wire.receive({v:1,type:'prepare_ack',request_id:prepare.request_id});
   feedback('ARMED',generation);frame();frame([1],20,.12);
   expect(messages('finite_position_input').at(-1)).toMatchObject({generation,kind:'held',relative_sweep:[0,0,0]});
  };
  ackStop();prepare(1);
  frame([1],20,.05);
  const count=messages('finite_position_input').length;
  const stops=messages('disarm').length;
  frame([1,5],6);
  expect(messages('disarm')).toHaveLength(stops+1);
  feedback('ARMED');frame();frame([1]);
  ackStop();feedback('ARMED');frame();frame([1]);
  expect(messages('finite_position_input')).toHaveLength(count);
  prepare(2);
  expect(messages('arm_request')).toHaveLength(2);
  expect(messages('prepare_request')).toHaveLength(2);
  expect(messages('disarm')).toHaveLength(stops+1);
  expect(messages('gripper_request')).toHaveLength(0);
  expect(MemorySocket.current).toBe(wire);
 }finally{window.history.replaceState(null,'',path);}
});
