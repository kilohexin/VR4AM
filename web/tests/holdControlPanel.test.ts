// @vitest-environment jsdom
import {afterEach,describe,it,expect,vi} from 'vitest';
import {HoldControlPanel} from '../src/ui/holdControlPanel';
import type {RobotStateMessage,VRFrame} from '../src/protocol/messages';
const state:RobotStateMessage={v:1,type:'robot_state',server_mono_ns:1,mode:'ARMED',robot_state:'IDLE',
 manual_input_ready:true,actual_tcp:{p:[.3,0,.4],q:[0,0,0,1]},actual_q:[0,0,0,0,0,0],
 gripper:.5,backend:'LEBAI_FAKE',target_control:{policy:'segmented_experimental',phase:'ready',
 samples_observed:0,samples_required:3,hardware_verified:false,tool_spin_supported:true}};
function frame(t:number):VRFrame{return {v:1,type:'vr_frame',session_id:'manual',seq:t,client_mono_ms:t,
 tracking_valid:true,visibility:'visible',right:{p:[.56,.42,.18],q:[0,0,0,1],grip:false,trigger:0}};}
function pointer(type:string,x=100,y=100,id=7):Event{const e=new Event(type,{bubbles:true});Object.assign(e,{pointerId:id,button:0,clientX:x,clientY:y});return e;}
const cleanup:Array<()=>void>=[];
afterEach(()=>{cleanup.splice(0).forEach(f=>f());Object.defineProperty(document,'visibilityState',{configurable:true,value:'visible'});});
function rig(candidate:boolean|'real'=false){const root=document.createElement('div');document.body.append(root);let now=0;
 const base:RobotStateMessage=candidate?{...state,backend:candidate==='real'?'LEBAI':'LEBAI_FAKE',finite_position:{policy:candidate==='real'?'finite_position_web':'finite_position_offline',phase:'ready',generation:1,entered_steps:0,motion_id:null,reason:null,hardware_verified:false,pitch_enabled:true}}:state;
 const send=vi.fn(),release=vi.fn(),cancel=vi.fn();
 const position=vi.fn();
 const panel=new HoldControlPanel(root,send,()=>now,release,cancel,position);
 const find=(selector:string)=>root.querySelector<HTMLButtonElement>(selector)!;
 for(const b of root.querySelectorAll<HTMLButtonElement>('button')){
  b.setPointerCapture=vi.fn();b.hasPointerCapture=vi.fn(()=>false);b.releasePointerCapture=vi.fn();
  b.getBoundingClientRect=()=>({x:0,y:0,left:0,top:0,right:200,bottom:200,width:200,height:200,toJSON:()=>({})});
 }
 const step=(t:number,mode:RobotStateMessage['mode']='ACTIVE')=>{now=t;panel.update({...base,mode},true,t);return panel.applyFrame(frame(t));};
 panel.update(base,true);cleanup.push(()=>{panel.dispose();root.remove();});
 return {root,panel,send,release,cancel,position,find,step,clock:(t:number)=>{now=t;}};
}

it('sends finite Docker spin only when advertised and releases without a translation target',()=>{
 const r=rig(true);
 r.panel.update({...state,backend:'LEBAI_DOCKER',finite_position:{policy:'finite_position_docker',phase:'ready',generation:1,
  entered_steps:0,motion_id:null,reason:null,hardware_verified:false,pitch_enabled:true,spin_enabled:true}},true,0);
 const button=r.find('[data-hold="spin+"]');expect(button.disabled).toBe(false);
 button.dispatchEvent(pointer('pointerdown'));r.panel.applyFrame(frame(0));
 expect(r.position.mock.calls.at(-1)).toEqual([[0,0,0],'held',undefined,0,1]);
 button.dispatchEvent(pointer('pointerup'));expect(r.position.mock.calls.at(-1)?.[1]).toBe('release');
 expect(r.root.textContent).toContain('8 mm');
});

it('shows the real sweep as headset-only and disables desktop motion and claw',()=>{
 const r=rig('real');
 r.panel.update({...state,backend:'LEBAI',finite_position:{policy:'finite_position_web',
  phase:'ready',generation:1,entered_steps:0,motion_id:null,reason:null,
  hardware_verified:false,arm_sweep:true}},true,0);
 expect(r.find('[data-joystick]').disabled).toBe(true);
 expect(r.find('[data-claw="open"]').disabled).toBe(true);
 expect(r.root.textContent).toContain('在头显中按住右 Grip 操作');
});

it('uses a visible progressive Docker opening rate and holds the selected opening on release',()=>{
 const r=rig(true);const s:RobotStateMessage={...state,backend:'LEBAI_DOCKER',finite_position:{policy:'finite_position_docker',phase:'ready',generation:1,
  entered_steps:0,motion_id:null,reason:null,hardware_verified:false}};
 r.panel.update(s,true,0);const button=r.find('[data-claw="open"]');button.dispatchEvent(pointer('pointerdown'));
 r.panel.applyFrame(frame(0));r.clock(20);r.panel.update(s,true,20);r.panel.applyFrame(frame(20));
 expect(r.send.mock.calls.at(-1)?.[0].value).toBeCloseTo(.476);
 button.dispatchEvent(pointer('pointerup'));r.clock(40);r.panel.update(s,true,40);r.panel.applyFrame(frame(40));
 expect(r.send).toHaveBeenCalledTimes(1);expect(r.cancel).not.toHaveBeenCalled();
});

it.each([
 [{manual_input_ready:false,preparation_required:true,preparation_unlocked:true},'已解锁，请点击'],
 [{manual_input_ready:false,recovery_phase:'homing'},'正在前往准备位'],
 [{manual_input_ready:false,recovery_phase:'stabilizing'},'正在确认到位'],
 [{fault:'stop_unverified'},'控制故障，操纵已锁定'],
] as const)('distinguishes preparation and fault instead of asking to unlock again: %j',(patch,text)=>{
 const r=rig(true);r.panel.update({...state,...patch},true,0);
 expect(r.root.querySelector('[data-field="hold-status"]')!.textContent).toContain(text);
 expect(r.find('[data-hold="z+"]').disabled).toBe(true);
 expect(r.send).not.toHaveBeenCalled();
});

it.each([['planning','正在规划下一小步'],['executing','正在执行当前小步'],['draining','松开后正在完成当前小步']] as const)(
 'shows the authoritative finite %s phase without needing a held mouse gesture',(phase,text)=>{
 const r=rig(true);r.panel.update({...state,finite_position:{policy:'finite_position_offline',phase,generation:1,
  entered_steps:1,motion_id:1,reason:null,hardware_verified:false}},true,0);
 expect(r.root.querySelector('[data-field="hold-status"]')!.textContent).toContain(text);
 expect(r.send).not.toHaveBeenCalled();
});

it('shows missing feedback instead of an instruction to unlock',()=>{
 const r=rig(true);r.panel.update(null,false);
 expect(r.root.querySelector('[data-field="hold-status"]')!.textContent).toContain('等待后端连接');
 expect(r.find('[data-hold="z+"]').disabled).toBe(true);
});

it('holds tool pitch through the finite intent and keeps the TCP translation zero',()=>{
 const r=rig(true),button=r.find('[data-hold="pitch+"]');expect(button).not.toBeNull();
 expect(button.disabled).toBe(false);button.dispatchEvent(pointer('pointerdown'));
 const f=r.panel.applyFrame(frame(0));expect(f.right.grip).toBe(false);
 expect(r.position.mock.calls.at(-1)).toEqual([[0,0,0],'held',undefined,-1]);
 button.dispatchEvent(pointer('pointerup'));expect(r.position.mock.calls.at(-1)?.[1]).toBe('release');
 expect(r.release).not.toHaveBeenCalled();
});

it.each([true,'real'] as const)('finite %s releases on delayed display feedback without disarming or replaying',candidate=>{
 const r=rig(candidate),button=r.find('[data-hold="z+"]');
 button.dispatchEvent(pointer('pointerdown'));r.panel.applyFrame(frame(0));
 r.clock(20);r.panel.applyFrame(frame(20));r.position.mockClear();
 r.clock(110);r.panel.applyFrame(frame(110));
 expect(r.position.mock.calls.map(c=>c[1])).toEqual(['release']);
 expect(r.root.textContent).toContain('反馈暂缓');
 r.step(130,'ARMED');expect(r.position).toHaveBeenCalledTimes(1);
 button.dispatchEvent(pointer('pointerdown'));r.step(150,'ARMED');
 expect(r.position.mock.calls.at(-1)?.[1]).toBe('held');
});

it('releases a boundary-blocked gesture without aborting or replaying it after fresh feedback',()=>{
 const r=rig(true),stick=r.find('[data-joystick]');stick.dispatchEvent(pointer('pointerdown',180,100));
 r.panel.applyFrame(frame(0));r.position.mockClear();
 const blocked:RobotStateMessage={...state,finite_position:{policy:'finite_position_offline',phase:'hold',
  generation:1,entered_steps:0,motion_id:null,reason:'position_workspace',hardware_verified:false}};
 r.panel.update(blocked,true,0);
 expect(r.position.mock.calls.map(c=>c[1])).toEqual(['release']);
 expect(r.root.textContent).toContain('工作区边界');
 r.panel.applyFrame(frame(20));r.clock(40);r.panel.update(blocked,true,40);r.panel.applyFrame(frame(40));
 expect(r.position).toHaveBeenCalledTimes(1);
 const down=r.find('[data-hold="z-"]');down.dispatchEvent(pointer('pointerdown'));
 r.clock(60);r.panel.update(blocked,true,60);r.panel.applyFrame(frame(60));
 expect(r.position.mock.calls.at(-1)?.slice(0,2)).toEqual([[0,0,-1],'held']);
 expect(r.release).not.toHaveBeenCalled();
});

it('releases a second rejected gesture when the intervening planning state was not published',()=>{
 const r=rig(true),stick=r.find('[data-joystick]');
 const held:RobotStateMessage={...state,finite_position:{policy:'finite_position_offline',phase:'hold',generation:1,
 entered_steps:0,motion_id:null,reason:'position_workspace',hardware_verified:false,blocked_input_seq:1}};
 r.panel.update(held,true,0);stick.dispatchEvent(pointer('pointerdown',180,100));r.panel.applyFrame(frame(0));
 r.position.mockClear();
 r.panel.update({...held,finite_position:{...held.finite_position!,blocked_input_seq:3}},true,20);
 expect(r.position.mock.calls.map(c=>c[1])).toEqual(['release']);
});

it('does not advertise or send pitch when the backend capability is absent',()=>{
 const r=rig('real');r.panel.update({...state,backend:'LEBAI',finite_position:{policy:'finite_position_web',
 phase:'ready',generation:1,entered_steps:0,motion_id:null,reason:null,hardware_verified:false}},true);
 expect(r.find('[data-hold="pitch+"]').disabled).toBe(true);
});

it('real web uses finite intents and natural release, never legacy grip translation',()=>{
 const r=rig('real'),stick=r.find('[data-joystick]');
 stick.dispatchEvent(pointer('pointerdown',180,100));
 expect(r.panel.applyFrame(frame(0)).right.grip).toBe(false);
 expect(r.position.mock.calls.at(-1)?.[1]).toBe('held');
 expect(r.root.textContent).toContain('2 mm');
 stick.dispatchEvent(pointer('pointerup'));
 expect(r.position.mock.calls.at(-1)?.[1]).toBe('release');
 expect(r.release).not.toHaveBeenCalled();
 expect(r.find('[data-hold="spin+"]').disabled).toBe(true);
});

it.each(['pointerup','pointercancel','lostpointercapture','blur'])('finite candidate separates %s from normal release',event=>{
 const r=rig(true),stick=r.find('[data-joystick]');stick.dispatchEvent(pointer('pointerdown',180,100));
 const output=r.panel.applyFrame(frame(0));expect(output.right.grip).toBe(false);
 expect(r.position.mock.calls[0][1]).toBe('held');
 if(event==='blur')window.dispatchEvent(new Event('blur'));else stick.dispatchEvent(pointer(event));
 expect(r.position.mock.calls.at(-1)![1]).toBe(event==='pointerup'?'release':'abort');
 expect(r.release).not.toHaveBeenCalled();
});
describe('joystick and progressive claw',()=>{
 it('finite candidate preserves the 15 percent geometric deadzone without double scaling',()=>{
  const r=rig(true),stick=r.find('[data-joystick]');
  stick.dispatchEvent(pointer('pointerdown',115,100));r.panel.applyFrame(frame(0));
  expect(r.position).not.toHaveBeenCalled();
  stick.dispatchEvent(pointer('pointermove',116,100));r.step(20,'ARMED');
  expect(r.position.mock.calls.at(-1)![0][0]).toBeCloseTo(.16);
  expect(r.root.textContent).toContain('2 mm');
  stick.dispatchEvent(pointer('pointermove',100,100));
  expect(r.position.mock.calls.at(-1)![1]).toBe('release');
 });
 it('aborts on blur after normal release while the current step drains',()=>{
  const r=rig(true),stick=r.find('[data-joystick]');stick.dispatchEvent(pointer('pointerdown',180,100));r.panel.applyFrame(frame(0));
  stick.dispatchEvent(pointer('pointerup'));r.position.mockClear();window.dispatchEvent(new Event('blur'));
  expect(r.position.mock.calls.at(-1)?.[1]).toBe('abort');
 });
 it('uses proportional XY, waits for ACTIVE and releases immediately',()=>{
  const r=rig(),stick=r.find('[data-joystick]');expect(stick).not.toBeNull();
  stick.dispatchEvent(pointer('pointerdown',180,100));expect(r.panel.applyFrame(frame(0)).right.grip).toBe(true);
  expect(r.step(20,'ARMED').right.p).toEqual([.56,.42,.18]);
  const moved=r.step(40);expect(moved.right.p[0]).toBeGreaterThan(.56);expect(moved.right.p[1]).toBe(.42);
  stick.dispatchEvent(pointer('pointerup'));expect(r.release).toHaveBeenCalledTimes(1);
  expect(r.step(60,'HOLD').right.grip).toBe(false);
 });
 it('has a dead zone, maps up to +Y and caps diagonal magnitude',()=>{
  const r=rig(),stick=r.find('[data-joystick]');stick.dispatchEvent(pointer('pointerdown'));
  expect(r.panel.applyFrame(frame(0)).right.grip).toBe(false);
  stick.dispatchEvent(pointer('pointermove',200,0));const a=r.step(20);
  expect(a.right.p[0]).toBeGreaterThan(.56);expect(a.right.p[1]).toBeGreaterThan(.42);
  expect(Math.hypot(a.right.p[0]-.56,a.right.p[1]-.42)).toBeLessThanOrEqual(.000400001);
  stick.dispatchEvent(pointer('pointermove'));expect(r.step(40).right.grip).toBe(false);
 });
 it.each(['blur','hidden','disabled','stale','gap','pointercancel','lostpointercapture'])('cancels %s without resuming',reason=>{
  const r=rig(),stick=r.find('[data-joystick]');stick.dispatchEvent(pointer('pointerdown',180,100));r.panel.applyFrame(frame(0));
  if(reason==='blur')window.dispatchEvent(new Event('blur'));
  if(reason==='hidden'){Object.defineProperty(document,'visibilityState',{configurable:true,value:'hidden'});document.dispatchEvent(new Event('visibilitychange'));}
  if(reason==='disabled')r.panel.update(state,false);
  if(reason==='pointercancel'||reason==='lostpointercapture')stick.dispatchEvent(pointer(reason));
  if(reason==='stale')r.clock(101);
  expect(r.panel.applyFrame(frame(reason==='gap'?150:20)).right.grip).toBe(false);
  expect(r.step(160,'HOLD').right.grip).toBe(false);
 });
 it.each(['open','close'])('ramps claw %s through intermediate values and holds on release',action=>{
  const r=rig(),b=r.find(`[data-claw="${action}"]`);b.dispatchEvent(pointer('pointerdown'));
  r.panel.applyFrame(frame(0));r.step(40,'HOLD');expect(r.send).toHaveBeenCalledTimes(1);
  const first=r.send.mock.calls[0][0];expect(first.value).toBeGreaterThan(0);expect(first.value).toBeLessThan(1);
  expect(action==='open'?first.value<.5:first.value>.5).toBe(true);
  r.panel.onGripperResult({v:1,type:'gripper_result',request_id:first.request_id,accepted:true,message:'returned'});
  r.step(140,'HOLD');expect(r.send).toHaveBeenCalledTimes(2);
  b.dispatchEvent(pointer('pointerup'));expect(r.cancel).not.toHaveBeenCalled();
  const count=r.send.mock.calls.length;r.step(160,'HOLD');r.step(180,'HOLD');expect(r.send).toHaveBeenCalledTimes(count);
  expect(r.panel.applyFrame(frame(200)).right.grip).toBe(false);
 });
 it('real finite claw release lets the selected target finish without cancelling its RPC',()=>{
  const r=rig('real'),b=r.find('[data-claw="close"]');
  b.dispatchEvent(pointer('pointerdown'));r.panel.applyFrame(frame(0));r.step(40,'HOLD');
  const request=r.send.mock.calls[0][0];
  b.dispatchEvent(pointer('pointerup'));
  expect(r.cancel).not.toHaveBeenCalled();
  r.step(80,'HOLD');r.step(120,'HOLD');expect(r.send).toHaveBeenCalledTimes(1);
  r.panel.onGripperResult({v:1,type:'gripper_result',request_id:request.request_id,accepted:true,message:'returned'});
  r.step(160,'HOLD');expect(r.send).toHaveBeenCalledTimes(1);
 });
 it('does not cancel a released claw RPC just because its SDK lock delays ordinary feedback',()=>{
  const r=rig('real'),b=r.find('[data-claw="close"]');
  b.dispatchEvent(pointer('pointerdown'));r.panel.applyFrame(frame(0));r.step(40,'HOLD');
  b.dispatchEvent(pointer('pointerup'));r.clock(141);r.panel.applyFrame(frame(120));
  expect(r.cancel).not.toHaveBeenCalled();expect(r.send).toHaveBeenCalledTimes(1);
  window.dispatchEvent(new Event('blur'));expect(r.cancel).toHaveBeenCalledTimes(1);
 });
 it('never queues increments while waiting for one claw reply',()=>{
  const r=rig(),b=r.find('[data-claw="close"]');b.dispatchEvent(pointer('pointerdown'));r.panel.applyFrame(frame(0));
  for(let t=40;t<=1000;t+=40)r.step(t,'HOLD');expect(r.send).toHaveBeenCalledTimes(1);
  window.dispatchEvent(new Event('blur'));expect(r.cancel).toHaveBeenCalledTimes(1);
  const m=r.send.mock.calls[0][0];r.panel.onGripperResult({v:1,type:'gripper_result',request_id:m.request_id,accepted:true,message:'late'});
  r.step(1040,'HOLD');expect(r.send).toHaveBeenCalledTimes(1);
 });
 it('refuses claw during motion and spin without backend capability',()=>{
  const r=rig();r.panel.update({...state,mode:'ACTIVE',robot_state:'MOVING',target_control:{...state.target_control!,tool_spin_supported:false}},true);
  expect(r.find('[data-claw="close"]').disabled).toBe(true);expect(r.find('[data-hold="spin+"]').disabled).toBe(true);
 });
 it('rotates about the tool axis rather than world Z',()=>{
  const r=rig(),button=r.find('[data-hold="spin+"]');
  r.panel.update({...state,actual_tcp:{...state.actual_tcp,q:[0,Math.SQRT1_2,0,Math.SQRT1_2]}},true);
  button.dispatchEvent(pointer('pointerdown'));r.panel.applyFrame(frame(0));
  const f=r.step(20);expect(Math.abs(f.right.q[0])).toBeGreaterThan(0);expect(Math.abs(f.right.q[2])).toBeLessThan(1e-8);
 });
 it('does not let an unrelated pointer release the held stick',()=>{
  const r=rig(),b=r.find('[data-joystick]');b.dispatchEvent(pointer('pointerdown',180,100));
  b.dispatchEvent(pointer('pointerup',100,100,8));expect(r.panel.applyFrame(frame(0)).right.grip).toBe(true);
  b.dispatchEvent(pointer('pointerup'));expect(r.panel.applyFrame(frame(20)).right.grip).toBe(false);
 });
 it('cannot refresh stale telemetry by redrawing the UI',()=>{
  const r=rig(),b=r.find('[data-joystick]');b.dispatchEvent(pointer('pointerdown',180,100));r.panel.applyFrame(frame(0));
  r.clock(101);r.panel.update(state,true,0);expect(r.panel.applyFrame(frame(20)).right.grip).toBe(false);
  r.step(120,'HOLD');expect(r.panel.applyFrame(frame(140)).right.grip).toBe(false);
 });
});


it('shows the real startup workspace rejection instead of a generic unlock instruction',()=>{
 const r=rig('real');
 const blocked:RobotStateMessage={...state,backend:'LEBAI',mode:'READY',manual_input_ready:false,
  preflight_ready:false,preflight_reason:'tcp_outside_startup_envelope',
  finite_position:{policy:'finite_position_web',phase:'inactive',generation:1,entered_steps:0,
   motion_id:null,reason:null,hardware_verified:false}};
 r.panel.update(blocked,true,0);
 expect(r.root.textContent).toContain('当前 TCP 超出操作区');
 expect(r.root.textContent).toContain('不会自动回位');
 expect(r.find('[data-hold="z+"]').disabled).toBe(true);
 expect(r.position.mock.calls).toEqual([[[0,0,0],'abort','unavailable']]);
 r.panel.update({...blocked,preflight_ready:true,preflight_reason:null},true,20);
 expect(r.root.textContent).not.toContain('当前 TCP 超出操作区');
});
