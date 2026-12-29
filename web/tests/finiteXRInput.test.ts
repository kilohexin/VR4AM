import {it,expect} from 'vitest';
import {Quaternion,Vector3} from 'three';
import {FinitePositionInput} from '../src/ui/finitePositionInput';
import {FiniteXRInput,finiteXRTransportFrame,relativeToolPitch} from '../src/xr/finiteInput';
import type {RobotStateMessage,VRFrame} from '../src/protocol/messages';
import {graspSceneYaw} from '../src/xr/graspSceneYaw';

const state:RobotStateMessage={v:1,type:'robot_state',server_mono_ns:1,mode:'ARMED',robot_state:'IDLE',
 actual_tcp:{p:[.3,0,.4],q:[0,0,0,1]},actual_q:[0,0,0,0,0,0],gripper:.5,backend:'LEBAI_FAKE',manual_input_ready:true,
 translation_scale:1,finite_position:{policy:'finite_position_offline',phase:'ready',generation:1,entered_steps:0,
 motion_id:null,reason:null,hardware_verified:false,vr_enabled:true}};

it('aligns ready tool forward to the initial view and applies the same frame during held XYZ',()=>{
 const r=rig();
 const s:RobotStateMessage={...state,backend:'LEBAI_DOCKER',finite_position:{...state.finite_position!,
  policy:'finite_position_docker',grip_xyz:true,grasp_pose:'side',pose_follow_enabled:true,parallel_virtual_claw:true}};
 const headQ:[number,number,number,number]=[0,0,0,1];
 const yaw=graspSceneYaw(headQ)!;
 expect(new Vector3(-1,0,0).applyAxisAngle(new Vector3(0,1,0),yaw).z).toBeCloseTo(-1);
 const apply=(t:number,grip:boolean,p:[number,number,number],frameYaw:number|null=yaw)=>{
  r.setNow(t);r.xr.update(s,t);
  r.xr.apply({v:1,type:'vr_frame',session_id:'quest',seq:t,client_mono_ms:t,tracking_valid:true,
   visibility:'visible',right:{p,q:[0,0,0,1],grip,trigger:0}},null,frameYaw);
 };
 apply(0,true,[0,0,0]);expect(r.inputs).toHaveLength(0);
 apply(20,false,[0,0,0]);apply(40,true,[0,0,0]);
 apply(60,true,[0,.06,0]);expect(r.inputs.at(-1).hand_pose.p).toEqual([0,.06,0]);
 apply(80,true,[0,-.06,0]);expect(r.inputs.at(-1).hand_pose.p).toEqual([0,-.06,0]);
 apply(100,true,[0,0,-.02]);expect(r.inputs.at(-1).hand_pose.p[0]).toBeCloseTo(-.02);
 apply(120,false,[0,0,-.02]);expect(r.inputs.at(-1).kind).toBe('release');
 const count=r.inputs.length;apply(140,false,[.2,0,0]);expect(r.inputs).toHaveLength(count);
 apply(160,true,[.2,0,0],null);expect(r.inputs).toHaveLength(count);
});
it.each(['LEBAI_DOCKER','LEBAI'] as const)('zeros each %s grip and sends relative sweep, extension and lift together',(backend)=>{
 const r=rig();
 const docker=backend==='LEBAI_DOCKER';
 const s:RobotStateMessage={...state,backend,finite_position:{...state.finite_position!,
  policy:docker?'finite_position_docker':'finite_position_web',arm_sweep:true,
  grasp_pose:docker?'side':null,parallel_virtual_claw:docker}};
 const apply=(t:number,grip:boolean,p:[number,number,number],headX=0)=>{
  r.setNow(t);r.xr.update(s,t);
  r.xr.apply({v:1,type:'vr_frame',session_id:'quest',seq:t,client_mono_ms:t,tracking_valid:true,
   visibility:'visible',right:{p,q:[0,0,0,1],grip,trigger:0}},
   {p:[headX,1.6,0],q:[0,0,0,1]});
 };
 apply(0,true,[-.45,1.2,0]);expect(r.inputs).toHaveLength(0);
 apply(20,false,[-.45,1.2,0]);
 apply(40,true,[-.45,1.2,0]);expect(r.inputs.at(-1).relative_sweep).toEqual([0,0,0]);
 apply(60,true,[0,1.27,-.51],.15);expect(r.inputs.at(-1).relative_sweep[0]).toBeCloseTo(-Math.PI/2);
 expect(r.inputs.at(-1).relative_sweep[1]).toBeCloseTo(.06);
 expect(r.inputs.at(-1).relative_sweep[2]).toBeCloseTo(.07);
 apply(80,true,[.45,1.2,0]);expect(r.inputs.at(-1).relative_sweep[0]).toBeCloseTo(-Math.PI);
 apply(100,false,[.45,1.2,0]);expect(r.inputs.at(-1).kind).toBe('release');
 const n=r.inputs.length;apply(120,false,[0,1.2,-.45]);expect(r.inputs).toHaveLength(n);
 apply(140,true,[0,1.2,-.45]);expect(r.inputs.at(-1).relative_sweep).toEqual([0,0,0]);
});

it('regrips only after physically releasing a real swipe at a finite hold',()=>{
 const r=rig();
 const s:RobotStateMessage={...state,backend:'LEBAI',finite_position:{...state.finite_position!,
  policy:'finite_position_web',arm_sweep:true}};
 const apply=(t:number,grip:boolean,phase:'ready'|'hold')=>{
  r.setNow(t);r.xr.update({...s,finite_position:{...s.finite_position!,phase}},t);
  r.xr.apply({v:1,type:'vr_frame',session_id:'quest',seq:t,client_mono_ms:t,tracking_valid:true,
   visibility:'visible',right:{p:[0,1.2,-.45],q:[0,0,0,1],grip,trigger:0}},
   {p:[0,1.6,0],q:[0,0,0,1]});
 };
 apply(0,false,'ready');apply(20,true,'ready');apply(40,true,'hold');
 expect(r.inputs.at(-1).kind).toBe('release');
 const count=r.inputs.length;
 apply(60,true,'hold');expect(r.inputs).toHaveLength(count);
 apply(80,false,'hold');apply(100,true,'hold');
 expect(r.inputs.at(-1)).toMatchObject({kind:'held',relative_sweep:[0,0,0]});
});

it('routes real AR tool controls on the existing buttons and waits for an idle arm',()=>{
 const r=rig();
 const candidate:RobotStateMessage={...state,backend:'LEBAI',finite_position:{...state.finite_position!,
  policy:'finite_position_web',arm_sweep:true,continuous_sweep:true,grasp_pose:'side',spin_enabled:true}};
 const apply=(t:number,grip=false,trigger=0,claw:-1|0|1=0,phase:'ready'|'draining'='ready')=>{
  r.setNow(t);r.xr.update({...candidate,finite_position:{...candidate.finite_position!,phase}},t);
  const f:VRFrame={v:1,type:'vr_frame',session_id:'quest-test',seq:t,client_mono_ms:t,tracking_valid:true,
   visibility:'visible',right:{p:[0,1.2,-.45],q:[0,0,0,1],grip,trigger}};
  r.xr.holdClaw(claw,t);
  r.xr.apply(f,{p:[0,1.6,0],q:[0,0,0,1]});
  expect(finiteXRTransportFrame(f,true).right).toMatchObject({grip:false,trigger});
 };
 apply(0);
 r.xr.graspButton(false);r.xr.graspButton(true);
 expect(r.inputs.at(-1)).toMatchObject({grasp_pose:'top'});
 apply(20,true);expect(r.inputs.at(-1)).toMatchObject({relative_sweep:[0,0,0]});
 apply(40,true,0,1);expect(r.claws).toHaveLength(0);
 apply(60,false,0,1,'draining');expect(r.inputs.at(-1).kind).toBe('release');
 apply(80,false,0,1,'draining');expect(r.claws).toHaveLength(0);
 apply(100);
 apply(120,false,0,1);apply(140,false,0,1);apply(160,false,0,1);
 expect(r.claws).toHaveLength(0);
 expect(r.xr.clawPreview).toMatchObject({actual:.5,pending:false});
 expect(r.xr.clawPreview.target).toBeGreaterThan(.5);
 apply(180);
 expect(r.claws).toHaveLength(1);
 expect(r.claws[0].value).toBeGreaterThan(.5);
 const count=r.inputs.length;
 apply(200,true,0,1);expect(r.inputs).toHaveLength(count);
 r.xr.onGripperResult({v:1,type:'gripper_result',request_id:r.claws[0].request_id,accepted:true,message:'returned'});
 apply(300);apply(320,false,.8);apply(380,false,.8);apply(440,false,.8);apply(480,false,.8);
 expect(r.inputs.at(-1)).toMatchObject({relative_sweep:[0,0,0],spin:1});
 expect(r.claws).toHaveLength(1);
 apply(500);expect(r.inputs.at(-1).kind).toBe('release');
 apply(520,true);expect(r.inputs.at(-1)).toMatchObject({relative_sweep:[0,0,0]});
 expect(r.inputs.at(-1).spin).toBeUndefined();
});

const realClawState:RobotStateMessage={...state,backend:'LEBAI',finite_position:{...state.finite_position!,
 policy:'finite_position_web',arm_sweep:true,continuous_sweep:true,grasp_pose:'side',spin_enabled:true}};

function realClawRig(){
 const r=rig();
 const apply=(t:number,direction:-1|0|1,options:{left?:boolean;tracking?:boolean;gripper?:number;fresh?:boolean;age?:number}={})=>{
  r.setNow(t);r.xr.update({...realClawState,gripper:options.gripper??.5},t-(options.age??(options.fresh===false?110:0)));
  r.xr.holdClaw(direction,t,options.left!==false);
  r.xr.apply({v:1,type:'vr_frame',session_id:'quest-test',seq:t,client_mono_ms:t,
   tracking_valid:options.tracking!==false,visibility:'visible',
   right:{p:[0,1.2,-.45],q:[0,0,0,1],grip:false,trigger:0}});
 };
 const acknowledge=()=>r.xr.onGripperResult({v:1,type:'gripper_result',request_id:r.claws.at(-1).request_id,
  accepted:true,message:'returned'});
 return {...r,apply,acknowledge};
}

it('keeps a tracked release across a short display gap and commits once on fresh idle feedback',()=>{
 const r=realClawRig();
 r.apply(0,0);r.apply(20,1);r.apply(60,1);
 r.apply(100,1,{fresh:false});r.apply(140,0,{fresh:false});
 expect(r.claws).toHaveLength(0);
 r.apply(160,0);r.apply(180,0);
 expect(r.claws.map(c=>c.value)).toEqual([.55]);
});

it.each([139.16,178.22,787.01,1120.73])('replays a %d ms display interruption with a tracked release',gap=>{
 const r=realClawRig();
 r.apply(0,0);r.apply(20,1);
 for(let t=40;t<gap+20;t+=20)r.apply(t,t>=140?0:1,{age:t-20});
 expect(r.claws).toHaveLength(0);
 r.apply(Math.ceil(gap+20),0);
 expect(r.claws).toHaveLength(gap<200?1:0);
});

it.each(['repress','tracking','disconnect'])('drops deferred release on %s',reason=>{
 const r=realClawRig();
 r.apply(0,0);r.apply(20,1);r.apply(60,1);
 r.apply(80,0,{fresh:false});
 if(reason==='disconnect')r.xr.reset('xr_disconnected');
 r.apply(100,reason==='repress'?1:0,{tracking:reason!=='tracking'});
 r.apply(120,0);
 expect(r.claws).toHaveLength(0);
});

it('previews proportional closed percentages and commits only once on a tracked release',()=>{
 const r=realClawRig();
 r.apply(0,0);
 for(let t=20;t<=1020;t+=20)r.apply(t,1);
 expect(r.xr.clawPreview).toMatchObject({actual:.5,target:expect.closeTo(.95),pending:false});
 expect(r.claws).toHaveLength(0);
 r.apply(1040,0);r.apply(1060,0);
 expect(r.claws.map(x=>x.value)).toEqual([.96]);
 expect(r.xr.clawPreview).toMatchObject({actual:.5,target:.96,pending:true});
 r.acknowledge();r.apply(1080,0,{gripper:.8});
 expect(r.xr.clawPreview).toMatchObject({actual:.8,target:.96,pending:false});
 for(let t=1100;t<=1500;t+=20)r.apply(t,-1,{gripper:.8});
 expect(r.xr.clawPreview.target).toBeCloseTo(.629);
 r.apply(1520,0,{gripper:.8});
 expect(r.claws.map(x=>x.value)).toEqual([.96,.62]);
 expect(r.inputs).toEqual([]);
});

it.each(['left','right','disconnect','stale','opposing','gap'] as const)(
 'cancels a real AR claw preview after %s without treating recovery as release',(kind)=>{
 const r=realClawRig();
 r.apply(0,0);r.apply(20,1);r.apply(60,1);
 expect(r.xr.clawPreview.target).not.toBeNull();
 if(kind==='left')r.apply(80,0,{left:false});
 if(kind==='right')r.apply(80,0,{tracking:false});
 if(kind==='disconnect'){r.xr.reset('xr_disconnected');r.xr.update(null,80);}
 if(kind==='stale')r.apply(80,0,{fresh:false});
 if(kind==='opposing')r.apply(80,-1);
 if(kind==='gap')r.apply(180,0);
 r.apply(200,1);r.apply(220,1);r.apply(240,0);
 expect(r.claws).toHaveLength(0);
 expect(r.xr.clawPreview.target).toBeNull();
 r.apply(260,1);r.apply(300,1);r.apply(320,0);
 expect(r.claws).toHaveLength(1);
});

it('preserves one tracked release between two transport frames without queueing the next press',()=>{
 const r=realClawRig();
 r.apply(0,0);r.apply(20,1);r.apply(60,1);
 r.xr.holdClaw(0,70,true);
 r.apply(80,1);
 expect(r.claws.map(x=>x.value)).toEqual([.52]);
 r.acknowledge();r.apply(100,1);r.apply(120,0);
 expect(r.claws).toHaveLength(1);
});

it('rejects a second AR claw preview while its one target is pending',()=>{
 const r=realClawRig();
 r.apply(0,0);r.apply(20,1);r.apply(60,1);r.apply(80,0);
 r.apply(100,-1);r.apply(140,-1);
 r.acknowledge();r.apply(160,-1);r.apply(180,0);
 expect(r.claws).toHaveLength(1);
});

it.each(['position_input_expired','grasp_workspace_limit'])(
 'keeps the continuous-sweep hold %s until both Grip and wrist are released',(reason)=>{
 const r=rig();
 let s:RobotStateMessage={...state,backend:'LEBAI',finite_position:{...state.finite_position!,
  policy:'finite_position_web',arm_sweep:true,continuous_sweep:true}};
 const apply=(t:number,grip:boolean,trigger=0)=>{
  r.setNow(t);r.xr.update(s,t);
  r.xr.apply({v:1,type:'vr_frame',session_id:'quest-test',seq:t,client_mono_ms:t,tracking_valid:true,
   visibility:'visible',right:{p:[0,1.2,-.45],q:[0,0,0,1],grip,trigger}},
   {p:[0,1.6,0],q:[0,0,0,1]});
 };
 apply(0,false);apply(20,true);apply(40,true);
 const heldCount=r.inputs.length;
 apply(181,true);apply(200,true);
 expect(r.stops).toHaveLength(0);
 expect(r.inputs).toHaveLength(heldCount);
 r.input.reset('xr-finite-recovered',2);
 s={...s,finite_position:{...s.finite_position!,phase:'hold',generation:2,reason}};
 apply(220,true);expect(r.inputs).toHaveLength(heldCount);
 apply(230,false,1);expect(r.inputs).toHaveLength(heldCount);
 apply(240,false);expect(r.inputs.at(-1)).toMatchObject({kind:'release',generation:2});
 s={...s,finite_position:{...s.finite_position!,phase:'ready',reason:null}};
 apply(260,true);expect(r.inputs.at(-1)).toMatchObject({kind:'held',generation:2,relative_sweep:[0,0,0]});
});

it('keeps an existing real sweep alive through a display gap without starting a new one',()=>{
 const r=rig();
 const s:RobotStateMessage={...state,backend:'LEBAI',finite_position:{...state.finite_position!,
  policy:'finite_position_web',arm_sweep:true}};
 const apply=(t:number,grip:boolean)=>{
  r.setNow(t);
  r.xr.apply({v:1,type:'vr_frame',session_id:'quest-test',seq:t,client_mono_ms:t,tracking_valid:true,
   visibility:'visible',right:{p:[0,1.2+t/1000,-.45],q:[0,0,0,1],grip,trigger:0}},
   {p:[0,1.6,0],q:[0,0,0,1]});
 };
 r.xr.update(s,0);
 apply(0,false);apply(40,true);apply(80,true);apply(120,true);
 expect(r.inputs.at(-1)).toMatchObject({kind:'held'});
 expect(r.inputs.at(-1).relative_sweep[2]).toBeCloseTo(.08);
 apply(140,false);
 expect(r.inputs.at(-1).kind).toBe('release');
 const count=r.inputs.length;
 apply(160,true);
 r.xr.update(s,170);
 apply(180,true);
 expect(r.inputs).toHaveLength(count);
 apply(190,false);apply(200,true);
 expect(r.inputs.at(-1)).toMatchObject({kind:'held',relative_sweep:[0,0,0]});
});

it('holds the right trigger for tool roll without changing the Grip release behavior',()=>{
 const r=rig();
 const s:RobotStateMessage={...state,backend:'LEBAI_DOCKER',finite_position:{...state.finite_position!,
  policy:'finite_position_docker',arm_sweep:true,grasp_pose:'side',parallel_virtual_claw:true}};
 const apply=(t:number,grip:boolean,trigger:number,p:[number,number,number]=[0,1.2,-.45])=>{
  r.setNow(t);r.xr.update(s,t);
  r.xr.apply({v:1,type:'vr_frame',session_id:'quest',seq:t,client_mono_ms:t,tracking_valid:true,
   visibility:'visible',right:{p,q:[0,0,0,1],grip,trigger}},
   {p:[0,1.6,0],q:[0,0,0,1]});
 };
 apply(0,false,0);apply(20,false,.8);apply(80,false,.8);apply(140,false,.8);
 expect(r.inputs).toHaveLength(0);
 apply(180,false,.8);
 expect(r.inputs.at(-1)).toMatchObject({kind:'held',relative_sweep:[0,0,0],spin:1});
 apply(200,true,.8,[.3,1.2,-.45]);
 expect(r.inputs.at(-1).kind).toBe('release');
 const count=r.inputs.length;
 apply(220,true,0,[.3,1.23,-.45]);
 expect(r.inputs).toHaveLength(count);
 apply(240,false,0);
 apply(260,true,0,[.3,1.23,-.45]);
 expect(r.inputs.at(-1).relative_sweep).toEqual([0,0,0]);
 expect(r.inputs.at(-1).spin).toBeUndefined();
 expect(r.claws).toHaveLength(0);
});
it('full-pose capability sends stationary and rotated hand poses, with normal release and parallel claw',()=>{
 const r=rig();const s:RobotStateMessage={...state,backend:'LEBAI_DOCKER',finite_position:{...state.finite_position!,
  policy:'finite_position_docker',pose_follow_enabled:true,parallel_virtual_claw:true}};
 const apply=(t:number,grip:boolean,p:[number,number,number],q:[number,number,number,number],claw:-1|0|1=0)=>{
  r.setNow(t);r.xr.update(s,t);r.xr.holdClaw(claw,t);
  r.xr.apply({v:1,type:'vr_frame',session_id:'quest-pose',seq:t,client_mono_ms:t,tracking_valid:true,
   visibility:'visible',right:{p,q,grip,trigger:0}});
 };
 apply(0,false,[0,0,0],[0,0,0,1]);apply(20,true,[0,0,0],[0,0,0,1]);
 expect(r.inputs.at(-1)).toMatchObject({kind:'held',vector:[0,0,0],hand_pose:{p:[0,0,0],q:[0,0,0,1]}});
 const q:[number,number,number,number]=[0,Math.sin(35*Math.PI/180),0,Math.cos(35*Math.PI/180)];
 apply(40,true,[.01,.02,.03],q,-1);apply(60,true,[.01,.02,.03],q,-1);
 expect(r.inputs.at(-1).hand_pose).toEqual({p:[.01,.02,.03],q});expect(r.claws.length).toBeGreaterThan(0);
 apply(80,false,[.01,.02,.03],q);expect(r.inputs.at(-1).kind).toBe('held');
 apply(100,true,[.01,.02,.03],q);expect(r.inputs.at(-1)).toMatchObject({kind:'release',vector:[0,0,0]});
 expect(r.inputs.at(-1).hand_pose).toBeUndefined();expect(r.stops).toEqual([]);
});
it('pose toggle streams past ten seconds after button release and resets after tracking loss',()=>{
 const r=rig();const s:RobotStateMessage={...state,backend:'LEBAI_DOCKER',finite_position:{...state.finite_position!,
  policy:'finite_position_docker',pose_follow_enabled:true,parallel_virtual_claw:true}};
 const apply=(t:number,grip:boolean,tracked=true)=>{
  r.setNow(t);r.xr.update(s,t);r.xr.apply({v:1,type:'vr_frame',session_id:'toggle',seq:t,client_mono_ms:t,
   tracking_valid:tracked,visibility:'visible',right:{p:[.01,0,0],q:[0,0,0,1],grip,trigger:.5}});
 };
 apply(0,true);expect(r.inputs).toHaveLength(0); // No press replay on entry.
 apply(20,false);apply(40,true);apply(60,true);
 for(let t=80;t<=15000;t+=20)apply(t,false);
 expect(r.inputs.at(-1)).toMatchObject({kind:'held',hand_pose:{p:[.01,0,0]}});
 apply(15020,true);expect(r.inputs.at(-1).kind).toBe('release');
 const stopped=r.inputs.length;apply(15040,true);expect(r.inputs).toHaveLength(stopped);
 apply(15060,false);apply(15080,true);expect(r.inputs.at(-1).kind).toBe('held');
 apply(15100,false,false);expect(r.stops).toContain('xr_input_unavailable');
 const revoked=r.inputs.length;apply(15120,true);expect(r.inputs).toHaveLength(revoked);
 apply(15140,false);apply(15160,true);expect(r.inputs.at(-1).kind).toBe('held');
});
it('keeps XR Grip and Trigger out of legacy transport without mutating controller input',()=>{
 const f:VRFrame={v:1,type:'vr_frame',session_id:'quest-test',seq:1,client_mono_ms:1,tracking_valid:true,
  visibility:'visible',right:{p:[0,0,0],q:[0,0,0,1],grip:true,trigger:.8}};
 expect(finiteXRTransportFrame(f).right).toMatchObject({grip:false,trigger:0});
 expect(f.right).toMatchObject({grip:true,trigger:.8});
});
it.each(['hold','generation'] as const)('pose toggle is cleared by %s and cannot resume with an already down button',change=>{
 const r=rig();let s:RobotStateMessage={...state,backend:'LEBAI_DOCKER',finite_position:{...state.finite_position!,
  policy:'finite_position_docker',pose_follow_enabled:true,parallel_virtual_claw:true}};
 const apply=(t:number,grip:boolean)=>{
  r.setNow(t);r.xr.update(s,t);r.xr.apply({v:1,type:'vr_frame',session_id:'toggle',seq:t,client_mono_ms:t,
   tracking_valid:true,visibility:'visible',right:{p:[0,0,0],q:[0,0,0,1],grip,trigger:.5}});
 };
 apply(0,false);apply(20,true);apply(40,false);
 s={...s,finite_position:{...s.finite_position!,...(change==='hold'?{phase:'hold',reason:'position_input_expired'}:{generation:2})}};
 apply(60,true);const n=r.inputs.length;apply(80,true);expect(r.inputs).toHaveLength(n);
 apply(100,false);apply(120,true);expect(r.inputs.at(-1).kind).toBe('held');
});

it('held left buttons progress the virtual claw while Grip keeps streaming and Trigger is ignored',()=>{
 const r=rig();const s={...state,backend:'LEBAI_DOCKER' as const,robot_state:'MOVING' as const,
  finite_position:{...state.finite_position!,policy:'finite_position_docker' as const,parallel_virtual_claw:true}};
 const apply=(t:number,dir:-1|0|1,grip:boolean,x:number,trigger=0)=>{
  r.setNow(t);r.xr.update(s,t);r.xr.holdClaw(dir,t);
  r.xr.apply({v:1,type:'vr_frame',session_id:'test',seq:t,client_mono_ms:t,tracking_valid:true,visibility:'visible',right:{p:[x,0,0],q:[0,0,0,1],grip,trigger}});
 };
 apply(0,0,false,0);apply(20,0,true,0);apply(40,-1,true,.02,1);
 apply(60,-1,true,.02,1);apply(80,-1,true,.02,1);
 expect(r.claws[0].value).toBeLessThan(.5);expect(r.claws[0].value).toBeGreaterThan(0);
 expect(r.inputs.at(-1).kind).toBe('held');
 const count=r.claws.length;apply(100,-1,true,.02);expect(r.claws.length).toBe(count);
 r.xr.onGripperResult({v:1,type:'gripper_result',request_id:r.claws[0].request_id,accepted:true,message:'ok'});
 apply(120,0,true,.02);const selected=r.claws.at(-1).value;
 r.xr.onGripperResult({v:1,type:'gripper_result',request_id:r.claws.at(-1).request_id,accepted:true,message:'ok'});
 apply(180,0,true,.02,0);expect(r.claws.at(-1).value).toBe(selected);
 expect(r.inputs.at(-1).kind).toBe('held');expect(r.stops).toEqual([]);
});
function rig(){
 let now=0;const inputs:any[]=[],claws:any[]=[],cancelled:string[]=[],stops:string[]=[];
 const input=new FinitePositionInput(m=>inputs.push(m),r=>stops.push(r??'stop'));input.reset('xr-finite-test',1);
 const xr=new FiniteXRInput(input,m=>claws.push(m),id=>cancelled.push(id),()=>now);
 function frame(t:number,grip=false,p:[number,number,number]=[0,0,0],trigger=0,tracked=true){now=t;xr.update(state,t);
  xr.apply({v:1,type:'vr_frame',session_id:'quest-test',seq:t,client_mono_ms:t,tracking_valid:tracked,visibility:'visible',
   right:{p,q:[0,0,0,1],grip,trigger}} as VRFrame);}
 return {xr,input,inputs,claws,cancelled,stops,frame,setNow:(t:number)=>{now=t;}};
}

it.each([-1,1] as const)('RC uses a single tracked trigger for signed roll %i and cancels on conflict',sign=>{
 const r=rig();
 const s:RobotStateMessage={...state,backend:'LEBAI',finite_position:{...state.finite_position!,
  policy:'finite_position_web',continuous_sweep:true,arm_sweep:true,spin_enabled:true,bidirectional_spin:true,grasp_pose:'side'}};
 function apply(t:number,left:number|null,right:number){
  r.setNow(t);r.xr.update(s,t);
  const f:VRFrame={v:1,type:'vr_frame',session_id:'quest-test',seq:t,client_mono_ms:t,
   tracking_valid:true,visibility:'visible',left_trigger:left,right:{p:[0,0,-.4],q:[0,0,0,1],grip:false,trigger:right}};
  expect(finiteXRTransportFrame(f,true,true).left_trigger).toBe(left);
  expect(finiteXRTransportFrame(f,true)).not.toHaveProperty('left_trigger');
  r.xr.apply(f);
 }
 const hold=(t:number)=>apply(t,sign<0?1:0,sign>0?1:0);
 apply(0,0,0);
 for(let t=20;t<=160;t+=20)hold(t);
 expect(r.inputs).toHaveLength(0);
 hold(180);
 expect(r.inputs.at(-1)).toMatchObject({spin:sign,relative_sweep:[0,0,0]});
 apply(200,1,1);
 expect(r.inputs.at(-1).kind).toBe('release');
 const count=r.inputs.length;
 for(let t=220;t<=420;t+=20)hold(t);
 expect(r.inputs).toHaveLength(count);
 apply(440,0,0);
 for(let t=460;t<=640;t+=20)hold(t);
 expect(r.inputs.at(-1).spin).toBe(sign);
 apply(660,null,1);
 expect(r.inputs.at(-1).kind).toBe('release');
 expect(r.claws).toHaveLength(0);
});

it('keeps the last acknowledged claw goal separate from stale physical feedback',()=>{
 const r=rig();r.xr.update({...state,claw_target:.7,claw_hold_on:true,claw_sample_age_ms:10},0);
 expect(r.xr.clawPreview).toMatchObject({actual:.5,holdOn:true,target:.7});
 r.setNow(91);expect(r.xr.clawPreview).toMatchObject({actual:null,holdOn:null,target:.7});
});

it('does not start a sweep on combined Grip and Trigger until both release',()=>{
 const r=rig();
 const s:RobotStateMessage={...state,backend:'LEBAI',finite_position:{...state.finite_position!,
  policy:'finite_position_web',continuous_sweep:true,arm_sweep:true,spin_enabled:true,bidirectional_spin:true,grasp_pose:'side'}};
 const apply=(t:number,grip:boolean,left:number)=>{
  r.setNow(t);r.xr.update(s,t);r.xr.apply({v:1,type:'vr_frame',session_id:'quest-test',seq:t,
   client_mono_ms:t,tracking_valid:true,visibility:'visible',left_trigger:left,
   right:{p:[0,0,-.4],q:[0,0,0,1],grip,trigger:0}},{p:[0,0,0],q:[0,0,0,1]});
 };
 apply(0,false,0);apply(20,true,.9);apply(40,true,0);
 expect(r.inputs).toHaveLength(0);
 apply(60,false,0);apply(80,true,0);
 expect(r.inputs.at(-1)).toMatchObject({kind:'held',relative_sweep:[0,0,0]});
});

it('Docker Trigger drains arm, grasps with Grip held, then recaptures without chasing queued hand motion',()=>{
 const r=rig();let s:RobotStateMessage={...state,backend:'LEBAI_DOCKER',finite_position:{...state.finite_position!,policy:'finite_position_docker'}};
 const apply=(t:number,grip:boolean,x:number,trigger:number)=>{
  r.setNow(t);r.xr.update(s,t);r.xr.apply({v:1,type:'vr_frame',session_id:'test',seq:t,client_mono_ms:t,
   tracking_valid:true,visibility:'visible',right:{p:[x,0,0],q:[0,0,0,1],grip,trigger}});
 };
 apply(0,false,0,0);apply(20,true,0,0);apply(40,true,.01,0);
 s={...s,robot_state:'MOVING',finite_position:{...s.finite_position!,phase:'executing'}};
 apply(60,true,.02,.6);expect(r.inputs.at(-1).kind).toBe('release');expect(r.claws).toHaveLength(0);
 s={...s,robot_state:'IDLE',finite_position:{...s.finite_position!,phase:'ready'}};
 apply(100,true,.2,.6);expect(r.claws).toHaveLength(1);expect(r.claws[0].value).toBe(.6);
 const count=r.inputs.length;apply(120,true,.3,.6);expect(r.inputs).toHaveLength(count);
 r.xr.onGripperResult({v:1,type:'gripper_result',request_id:r.claws[0].request_id,accepted:true,message:'returned'});
 apply(200,true,.3,.6);apply(220,true,.3,.6);expect(r.inputs).toHaveLength(count);
 apply(240,true,.31,.6);expect(r.inputs.at(-1)).toMatchObject({kind:'held',vector:[1,0,0]});
 expect(r.stops).toEqual([]);
});

it('Docker ignores robot endpoint error and all wrist rotations',()=>{
 const r=rig();let s:RobotStateMessage={...state,backend:'LEBAI_DOCKER',finite_position:{...state.finite_position!,policy:'finite_position_docker',pitch_enabled:true,spin_enabled:true}};
 const apply=(t:number,grip:boolean,p:[number,number,number],q:[number,number,number,number]=[0,0,0,1])=>{
  r.setNow(t);r.xr.update(s,t);r.xr.apply({v:1,type:'vr_frame',session_id:'test',seq:t,client_mono_ms:t,
   tracking_valid:true,visibility:'visible',right:{p,q,grip,trigger:0}});
 };
 apply(0,false,[0,0,0]);apply(20,true,[0,0,0]);apply(40,true,[.012,0,0]);
 expect(r.inputs.at(-1)).toMatchObject({kind:'held',vector:[1,0,0]});
 s={...s,actual_tcp:{...s.actual_tcp,p:[.308,0,.4]}};
 for(let t=60;t<=140;t+=20)apply(t,true,[.012,0,0]);
 expect(r.inputs.at(-1)).toMatchObject({kind:'held',vector:[1,0,0]});
 apply(160,true,[.003,0,0]);
 expect(r.inputs.at(-1).kind).toBe('release');
 apply(180,false,[0,0,0]);apply(200,true,[0,0,0]);
 apply(240,true,[0,0,0],[0,-Math.sin(.02),0,Math.cos(.02)]);
 expect(r.inputs.at(-1).kind).toBe('release');
});
it('follows relative hand pitch while keeping pure pitch translation zero and holds on release',()=>{
 const r=rig();const s={...state,finite_position:{...state.finite_position!,pitch_enabled:true}};
 function apply(t:number,grip:boolean,q:[number,number,number,number]){
  r.setNow(t);r.xr.update(s,t);r.xr.apply({v:1,type:'vr_frame',session_id:'quest',seq:t,client_mono_ms:t,
   tracking_valid:true,visibility:'visible',right:{p:[0,0,0],q,grip,trigger:0}});
 }
 apply(0,false,[0,0,0,1]);apply(20,true,[0,0,0,1]);
 const q=new Quaternion().setFromAxisAngle(new Vector3(1,0,0),Math.PI/90).toArray() as [number,number,number,number];
 apply(40,true,q);expect(r.inputs.at(-1)).toMatchObject({kind:'held',vector:[0,0,0],pitch:1});
 apply(60,false,q);expect(r.inputs.at(-1).kind).toBe('release');expect(r.stops).toEqual([]);
});

it('extracts pitch in the captured hand frame and is invariant to quaternion signs',()=>{
 const anchor=new Quaternion().setFromAxisAngle(new Vector3(0,1,0),1.2);
 const target=anchor.clone().multiply(new Quaternion().setFromAxisAngle(new Vector3(1,0,0),.05));
 const a=anchor.toArray() as [number,number,number,number],b=target.toArray() as typeof a;
 expect(relativeToolPitch(a,b)).toBeCloseTo(.05);
 expect(relativeToolPitch(a,b.map(x=>-x) as typeof a)).toBeCloseTo(.05);
 expect(relativeToolPitch(a,anchor.clone().multiply(new Quaternion().setFromAxisAngle(new Vector3(0,1,0),.05)).toArray() as typeof a)).toBeCloseTo(0);
});

it.each([[NaN,0,0,1],[0,0,0,0],[0,0,0,2]])('revokes an invalid hand quaternion %s without replaying the held gesture',(...q)=>{
 const r=rig();r.frame(0);r.frame(20,true);r.frame(40,true,[.01,0,0]);const count=r.inputs.length;
 r.xr.apply({v:1,type:'vr_frame',session_id:'quest',seq:60,client_mono_ms:60,tracking_valid:true,
  visibility:'visible',right:{p:[.1,0,0],q:q as [number,number,number,number],grip:true,trigger:0}});
 expect(r.stops).toHaveLength(1);r.frame(80,true,[.1,0,0]);expect(r.inputs).toHaveLength(count);
});
it('maps a released-then-gripped hand into finite directions and releases without disarming',()=>{
 const r=rig();r.frame(0);r.frame(20,true);r.frame(40,true,[.01,0,0]);
 expect(r.inputs.at(-1)).toMatchObject({kind:'held',vector:[1,0,0]});
 r.frame(60,false,[.01,0,0]);expect(r.inputs.at(-1).kind).toBe('release');expect(r.stops).toEqual([]);
});

it('releases on delayed display feedback and requires regrip without disarming',()=>{
 const r=rig();r.frame(0);r.frame(20,true);r.frame(40,true,[.01,0,0]);
 r.xr.update(state,20);r.setNow(130);
 r.xr.apply({v:1,type:'vr_frame',session_id:'quest-test',seq:130,client_mono_ms:130,
  tracking_valid:true,visibility:'visible',right:{p:[.01,0,0],q:[0,0,0,1],grip:true,trigger:0}});
 expect(r.inputs.at(-1).kind).toBe('release');expect(r.stops).toEqual([]);
 const count=r.inputs.length;r.frame(140,true,[.1,0,0]);expect(r.inputs).toHaveLength(count);
 r.frame(160,false);r.frame(180,true);r.frame(200,true,[-.01,0,0]);
 expect(r.inputs.at(-1)).toMatchObject({kind:'held',vector:[-1,0,0]});
});

it('uses the Docker display window only while live XR samples remain fresh',()=>{
 const r=rig();const docker:RobotStateMessage={...state,backend:'LEBAI_DOCKER',
  finite_position:{...state.finite_position!,policy:'finite_position_docker'}};
 function apply(t:number,grip:boolean,p:[number,number,number]){
  r.setNow(t);r.xr.apply({v:1,type:'vr_frame',session_id:'quest-docker',seq:t,client_mono_ms:t,
   tracking_valid:true,visibility:'visible',right:{p,q:[0,0,0,1],grip,trigger:0}});
 }
 r.xr.update(docker,0);apply(0,false,[0,0,0]);apply(20,true,[0,0,0]);
 for(let t=40;t<=520;t+=20){apply(t,true,[t*.00005,0,0]);if(t===200)expect(r.inputs.at(-1).kind).toBe('held');}
 expect(r.inputs.at(-1).kind).toBe('release');expect(r.stops).toEqual([]);
 const n=r.inputs.length;r.xr.update(docker,540);apply(540,true,[.01,0,0]);expect(r.inputs).toHaveLength(n);
});

it('does not dispatch or replay a new Docker claw target across a 100ms display gap',()=>{
 const r=rig();const docker:RobotStateMessage={...state,backend:'LEBAI_DOCKER',
  finite_position:{...state.finite_position!,policy:'finite_position_docker'}};
 function apply(t:number,trigger:number){
  r.setNow(t);r.xr.apply({v:1,type:'vr_frame',session_id:'quest-docker',seq:t,client_mono_ms:t,
   tracking_valid:true,visibility:'visible',right:{p:[0,0,0],q:[0,0,0,1],grip:false,trigger}});
 }
 r.xr.update(docker,0);apply(0,0);apply(80,0);apply(120,.7);expect(r.claws).toHaveLength(0);
 r.xr.update(docker,140);apply(140,.7);expect(r.claws).toHaveLength(0);
 apply(160,.2);expect(r.claws).toHaveLength(1);expect(r.claws[0].value).toBe(.2);
});
it('uses reported TCP to stop following a reached target instead of accumulating goals',()=>{
 const r=rig();r.frame(0);r.frame(20,true);r.frame(40,true,[.002,0,0]);
 r.xr.update({...state,actual_tcp:{p:[.302,0,.4],q:[0,0,0,1]}},40);
 r.xr.apply({v:1,type:'vr_frame',session_id:'quest-test',seq:41,client_mono_ms:40,tracking_valid:true,
  visibility:'visible',right:{p:[.002,0,0],q:[0,0,0,1],grip:true,trigger:0}});
 expect(r.inputs.at(-1).kind).toBe('release');
});

it('recaptures the latest TCP and orientation after moving the released hand without a jump',()=>{
 const r=rig();r.frame(0);r.frame(20,true);r.frame(40,true,[.01,0,0]);r.frame(60,false,[.01,0,0]);
 const current:RobotStateMessage={...state,actual_tcp:{p:[.308,.002,.4],q:[Math.sin(.02),0,0,Math.cos(.02)]},
  finite_position:{...state.finite_position!,pitch_enabled:true}};
 const handQ:[number,number,number,number]=[0,Math.sin(.4),0,Math.cos(.4)];
 function apply(t:number,grip:boolean,p:[number,number,number]){
  r.setNow(t);r.xr.update(current,t);r.xr.apply({v:1,type:'vr_frame',session_id:'quest',seq:t,client_mono_ms:t,
   tracking_valid:true,visibility:'visible',right:{p,q:handQ,grip,trigger:0}});
 }
 apply(80,false,[.4,.2,.3]);const held=r.inputs.filter(m=>m.kind==='held').length;
 apply(100,true,[.4,.2,.3]);apply(120,true,[.4,.2,.3]);
 expect(r.inputs.filter(m=>m.kind==='held')).toHaveLength(held);
 apply(140,true,[.4,.19,.3]);
 expect(r.inputs.at(-1)).toMatchObject({kind:'held',vector:[0,-1,0]});
 expect(r.inputs.at(-1).pitch??0).toBe(0);
 expect(r.stops).toEqual([]);
});
it('requires release after tracking loss and never resumes an old held gesture',()=>{
 const r=rig();r.frame(0);r.frame(20,true);r.frame(40,true,[.01,0,0]);r.frame(60,true,[.01,0,0],0,false);
 const count=r.inputs.length;r.frame(80,true,[.1,0,0]);expect(r.inputs).toHaveLength(count);
 expect(r.stops).toHaveLength(1);r.frame(100);r.frame(120,true);r.frame(140,true,[0,.01,0]);
 expect(r.inputs.at(-1).vector).toEqual([0,1,0]);
});

it('retires a boundary-held gesture and requires physical release before recapturing',()=>{
 const r=rig();r.frame(0);r.frame(20,true);r.frame(40,true,[.01,0,0]);
 const heldState:RobotStateMessage={...state,finite_position:{...state.finite_position!,phase:'hold',reason:'position_workspace'}};
 r.xr.update(heldState,40);
 expect(r.inputs.at(-1).kind).toBe('release');
 function apply(t:number,grip:boolean,p:[number,number,number]=[0,0,0]){
  r.setNow(t);r.xr.update(heldState,t);r.xr.apply({v:1,type:'vr_frame',session_id:'quest',seq:t,client_mono_ms:t,
   tracking_valid:true,visibility:'visible',right:{p,q:[0,0,0,1],grip,trigger:0}});
 }
 const count=r.inputs.length;apply(60,true,[.1,0,0]);expect(r.inputs).toHaveLength(count);
 expect(r.stops).toEqual([]);apply(80,false);apply(100,true);apply(120,true,[-.01,0,0]);
 expect(r.inputs.at(-1)).toMatchObject({kind:'held',vector:[-1,0,0]});
});
it('keeps one claw target in flight and does not cancel it when Trigger is released',()=>{
 const r=rig();r.frame(0);r.frame(20,false,[0,0,0],.7);expect(r.claws).toHaveLength(1);
 r.frame(40);expect(r.claws).toHaveLength(1);expect(r.cancelled).toEqual([]);
 r.xr.onGripperResult({v:1,type:'gripper_result',request_id:r.claws[0].request_id,accepted:true,message:'returned'});
 r.frame(140);expect(r.claws).toHaveLength(2);expect(r.claws[1].value).toBe(0);
});
it('rejects unprepared, stale and VR-disabled states without commands',()=>{
 for(const patch of [{manual_input_ready:false},{finite_position:{...state.finite_position!,vr_enabled:false}}]){
  const r=rig();r.xr.update({...state,...patch},0);
  r.xr.apply({v:1,type:'vr_frame',session_id:'quest-test',seq:1,client_mono_ms:1,tracking_valid:true,
   visibility:'visible',right:{p:[1,0,0],q:[0,0,0,1],grip:true,trigger:1}});
  expect(r.inputs).toEqual([]);expect(r.claws).toEqual([]);
 }
 const r=rig();r.frame(0);r.setNow(101);r.xr.apply({v:1,type:'vr_frame',session_id:'quest-test',seq:1,
  client_mono_ms:101,tracking_valid:true,visibility:'visible',right:{p:[1,0,0],q:[0,0,0,1],grip:true,trigger:1}});
 expect(r.inputs).toEqual([]);expect(r.claws).toEqual([]);
});
it('revokes the old hand anchor on authority generation changes',()=>{
 const r=rig();r.frame(0);r.frame(20,true);r.frame(40,true,[.01,0,0]);
 r.xr.update({...state,finite_position:{...state.finite_position!,generation:2}},40);
 const count=r.inputs.length;
 r.xr.apply({v:1,type:'vr_frame',session_id:'quest-test',seq:60,client_mono_ms:60,tracking_valid:true,
  visibility:'visible',right:{p:[.1,0,0],q:[0,0,0,1],grip:true,trigger:0}});
 expect(r.inputs).toHaveLength(count);expect(r.stops).toContain('xr_generation_changed');
});
it('waits for a selected claw result across feedback latency and blocks a competing Grip',()=>{
 const r=rig();r.frame(0);r.frame(20,false,[0,0,0],.7);
 r.setNow(121);r.xr.apply({v:1,type:'vr_frame',session_id:'quest-test',seq:121,client_mono_ms:100,
  tracking_valid:true,visibility:'visible',right:{p:[.01,0,0],q:[0,0,0,1],grip:true,trigger:0}});
 expect(r.cancelled).toEqual([]);expect(r.inputs).toEqual([]);expect(r.claws).toHaveLength(1);
});

it('requires release and a fresh Grip after grasp was blocked by an in-flight claw',()=>{
 const r=rig();r.frame(0);r.frame(20,false,[0,0,0],.7);
 r.frame(40,true,[.01,0,0],.7);
 r.xr.onGripperResult({v:1,type:'gripper_result',request_id:r.claws[0].request_id,accepted:true,message:'returned'});
 r.frame(60,true,[.02,0,0],.7);expect(r.inputs).toEqual([]);
 r.frame(80,false,[0,0,0],.7);r.frame(100,true,[0,0,0],.7);
 r.frame(120,true,[.01,0,0],.7);
 expect(r.inputs.at(-1)).toMatchObject({kind:'held',vector:[1,0,0]});
 expect(r.cancelled).toEqual([]);expect(r.stops).toEqual([]);
});

it('does not replay Trigger release after a pending claw crosses a display gap',()=>{
 const r=rig();r.frame(0);r.frame(20,false,[0,0,0],.7);
 r.setNow(130);r.xr.apply({v:1,type:'vr_frame',session_id:'quest-test',seq:130,client_mono_ms:100,
  tracking_valid:true,visibility:'visible',right:{p:[0,0,0],q:[0,0,0,1],grip:false,trigger:0}});
 r.xr.onGripperResult({v:1,type:'gripper_result',request_id:r.claws[0].request_id,accepted:true,message:'returned'});
 r.frame(140,false,[0,0,0],0);r.frame(160,false,[0,0,0],0);
 expect(r.claws).toHaveLength(1);expect(r.cancelled).toEqual([]);
});

it('Docker clutch displacement keeps moving without repeated Grip and stops at the clutch centre',()=>{
 const r=rig();const s:RobotStateMessage={...state,backend:'LEBAI_DOCKER',finite_position:{...state.finite_position!,policy:'finite_position_docker',pitch_enabled:true,spin_enabled:true}};
 const apply=(t:number,grip:boolean,x:number)=>{r.setNow(t);r.xr.update(s,t);r.xr.apply({v:1,type:'vr_frame',session_id:'test',seq:t,client_mono_ms:t,tracking_valid:true,visibility:'visible',right:{p:[x,0,0],q:[0,0,0,1],grip,trigger:0}});};
 apply(0,false,0);apply(20,true,0);
 for(let t=40;t<=160;t+=20)apply(t,true,.012);
 expect(r.inputs.filter(m=>m.kind==='held').length).toBeGreaterThan(3);
 apply(180,true,.003);
 expect(r.inputs.at(-1).kind).toBe('release');
 apply(200,true,-.012);expect(r.inputs.at(-1)).toMatchObject({kind:'held',vector:[-1,0,0]});
 expect(r.stops).toEqual([]);
});

it('Docker Trigger preserves analogue values with 5 percent quantisation and coalesces jitter',()=>{
 const r=rig();const s:RobotStateMessage={...state,backend:'LEBAI_DOCKER',finite_position:{...state.finite_position!,policy:'finite_position_docker'}};
 const apply=(t:number,trigger:number)=>{r.setNow(t);r.xr.update(s,t);r.xr.apply({v:1,type:'vr_frame',session_id:'test',seq:t,client_mono_ms:t,tracking_valid:true,visibility:'visible',right:{p:[0,0,0],q:[0,0,0,1],grip:true,trigger}});};
 apply(0,0);apply(20,.61);expect(r.claws[0].value).toBe(.6);
 r.xr.onGripperResult({v:1,type:'gripper_result',request_id:r.claws[0].request_id,accepted:true,message:'returned'});
 for(let t=40;t<=240;t+=20)apply(t,t%40?.608:.612);
 expect(r.claws).toHaveLength(1);
 apply(260,.33);expect(r.claws).toHaveLength(2);expect(r.claws[1].value).toBe(.35);
});
