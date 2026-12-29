// Explicit Docker-only acceptance client. Close other control pages before running.
import {FinitePositionInput} from '../src/ui/finitePositionInput';
import {FiniteXRInput,finiteXRTransportFrame,relativeToolPitch,relativeToolSpin} from '../src/xr/finiteInput';
import {graspSceneYaw} from '../src/xr/graspSceneYaw';
import {constants,setPriority} from 'node:os';

const port=process.argv[2]??'8773';
if(!/^\d{4,5}$/.test(port)||Number(port)<1024||Number(port)>65535)throw Error('invalid_local_port');
const origin=`http://127.0.0.1:${port}`;
const admitted=await(await fetch(origin+'/simulation/status')).json() as any;
const fixedGrasp=process.argv.includes('--fixed-grasp');
const sweepOnly=process.argv.includes('--top-sweep');
const reversal=process.argv.includes('--grasp-reversal');
const cartesian=process.argv.includes('--grasp-cartesian');
const armSweep=process.argv.includes('--arm-sweep');
const directChain=process.argv.includes('--direct-chain')||process.argv.includes('--direct-rejoin');
const rcTools=directChain&&process.argv.includes('--rc-tools');
let leftTrigger=0;
let clawCount=0;
const gripXYZ=process.argv.includes('--grip-xyz');
if((sweepOnly||reversal||armSweep||gripXYZ)&&process.platform==='win32')setPriority(constants.priority.PRIORITY_ABOVE_NORMAL);
if(armSweep&&(!fixedGrasp||admitted.arm_sweep_vr!==true))throw Error('wrong_arm_sweep_profile');
if(gripXYZ&&(!fixedGrasp||admitted.grip_xyz_vr!==true))throw Error('wrong_grip_xyz_profile');
const xyzYaw=gripXYZ?graspSceneYaw([0,0,0,1]):undefined;
if(admitted.runtime!=='LEBAI_DOCKER'||admitted.joint_speed_cap_radps!==.6
  ||(fixedGrasp
    ?admitted.sdk_target!=='127.0.0.1:13030'||admitted.isolated_test!==true||admitted.fixed_grasp_vr!==true
    :admitted.sdk_target!=='127.0.0.1:3030'))throw Error('wrong_simulator');
const ws=new WebSocket(`ws://127.0.0.1:${port}/ws/v1/teleop`);
let state:any=null,generation=-1,seq=0,timer:any=null,closed=false;
let continuous=false;
let noisyDirection=false;
let directInput=false;
let mixedInput=false;
let liveHand:((dt:number)=>void)|null=null;
const timing={maxFrameGapMs:0,maxStateGapMs:0,inputRejections:0};
let lastFrameAt:number|null=null,lastStateAt:number|null=null;
const replies=new Map<string,any>();
const pendingClaws=new Set<string>();
const hand={p:[0,0,0],q:[0,0,0,1],grip:false,trigger:0,tracked:true};
const send=(m:any)=>{if(ws.readyState===1){
 if(m.type==='gripper_request'){pendingClaws.add(m.request_id);clawCount++;}
 ws.send(JSON.stringify(m));
}};
const input=new FinitePositionInput(send,reason=>send({v:1,type:'disarm',request_id:`xr-abort-${reason}-${Date.now()}`}));
const xr=new FiniteXRInput(input,send,id=>send({v:1,type:'gripper_cancel',request_id:id}));
ws.onmessage=e=>{
 const m=JSON.parse(String(e.data));
 if(m.type==='robot_state'){
  const received=performance.now();
  if(lastStateAt!==null)timing.maxStateGapMs=Math.max(timing.maxStateGapMs,received-lastStateAt);
  lastStateAt=received;
  if(m.backend!=='LEBAI_DOCKER')throw Error('not_Docker');
  if(m.finite_position.generation!==generation){generation=m.finite_position.generation;input.reset('xr-finite-synthetic',generation);}
  state=m;input.observe(m.finite_position.phase);// Only the local XR input fixture takes the field X/Y and release paths.
  // The server, wire identity checks, and every actuator remain Docker-only.
  if(!directInput)xr.update(directChain?{...m,backend:'LEBAI',finite_position:{
   ...m.finite_position,continuous_sweep:true,parallel_virtual_claw:false,policy:'finite_position_web',
   bidirectional_spin:rcTools,spin_enabled:rcTools||m.finite_position.spin_enabled
  }}:m,performance.now());
 }else{
  if(m.request_id)replies.set(m.request_id,m);
  if(m.type==='position_input_rejected'){timing.inputRejections++;if(timing.inputRejections<4)console.log('rejected',m.reason);}
  if(m.type==='gripper_result'){pendingClaws.delete(m.request_id);xr.onGripperResult(m);}
  if(m.type==='connection_rejected')throw Error('connection_rejected:'+m.reason);
 }
};
const sleep=(ms:number)=>new Promise(r=>setTimeout(r,ms));
async function wait(p:()=>boolean,label:string,ms=8000){
 const end=performance.now()+ms;
 while(!p()){
  if(state?.fault)throw Error(label+':'+state.fault);
  if(performance.now()>end)throw Error(label+':timeout:'+JSON.stringify(state?.finite_position));
  await sleep(15);
 }
}
async function command(type:string,id:string){
 send({v:1,type,request_id:id});await wait(()=>replies.has(id),id,type==='prepare_request'?65000:5000);
 if(replies.get(id).type.endsWith('rejected'))throw Error(JSON.stringify(replies.get(id)));
}
async function prepare(id:string){
 await wait(()=>state?.mode==='READY'&&state.ack_seq>0,'ready_with_released_frame');
 await command('arm_request','arm-'+id);await command('prepare_request','prepare-'+id);
 await wait(()=>state?.manual_input_ready===true,'prepared');
 await sleep(100); // Real released XR frames establish the new generation's release barrier.
 console.log('PASS',id,'prepare');
}
async function status(){return await(await fetch(origin+'/simulation/status')).json() as any;}

async function checkAccelerationAB(){
 const baseline=await status();
 const acceleration=baseline.arm_sweep_acceleration_radps2;
 if(![.10,.20,.30,.60,5,9.42].includes(acceleration))throw Error('missing_sweep_acceleration');
 const profile=await(await fetch(origin+'/simulation/sweep-settings')).json();
 if(profile.motion_scale!==1||profile.acceleration_radps2!==acceleration
    ||profile.joint_speed_radps!==baseline.arm_sweep_joint_speed_radps)throw Error('unexpected_ab_profile');
 console.log('AB_PROFILE',JSON.stringify({acceleration,jointSpeed:profile.joint_speed_radps,motionScale:profile.motion_scale,
  alignedFeedback:baseline.arm_sweep_aligned_feedback===true,sidewaysLeadMm:baseline.arm_sweep_sideways_lead_mm}));
 // Replay the same mapped XR samples to compare controller behavior without
 // letting independent synthetic render-frame gaps reset either trial.
 directInput=true;
 type Point=[number,number,number,number]; // 20 ms frame, yaw, extension, height
 const radius=(s:any)=>Math.hypot(...s.actual_tcp.p.slice(0,2));
 const capture=()=>({at:performance.now(),q:state.actual_q[0],p:[...state.actual_tcp.p],radius:radius(state)});
 const round=(n:number)=>Math.round(n*1000)/1000;
 async function play(label:string,points:Point[]){
  await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE',label+'_ready');
  hand.p=[0,1.2,-.45];hand.grip=false;await sleep(200);
  const start=capture(),observed:Array<ReturnType<typeof capture>&{frame:number;yaw:number}>=[];
  let n=0,segment=0,lastSample=-1;
  const last=points.at(-1)![0];
  hand.grip=true;
  liveHand=()=>{
   const frame=Math.min(n,last);
   while(segment+1<points.length-1&&frame>points[segment+1][0])segment++;
   const a=points[segment],b=points[segment+1];
   const f=(frame-a[0])/(b[0]-a[0]);
   const [yaw,extension,lift]=a.slice(1).map((x,i)=>x+(b[i+1]-x)*f);
   const reach=.45+extension;
   hand.p=[reach*Math.sin(yaw),1.2+lift,-reach*Math.cos(yaw)];
   input.offerSweep([-yaw,extension,lift]);
   if(state.robot_sample_mono_ns!==lastSample){
    lastSample=state.robot_sample_mono_ns;
    observed.push({...capture(),frame,yaw});
   }
   n++;
  };
  await wait(()=>n>last,label+'_playback',(last+1)*30+4000);
  liveHand=null;
  const released=capture();
  hand.grip=false;
  input.release();
  await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE',label+'_settle',7500);
  const settled=capture();
  const steps=state.finite_position.entered_steps;
  await sleep(250);
  if(state.finite_position.entered_steps!==steps||Math.hypot(...settled.p.map((x,i)=>x-state.actual_tcp.p[i]))>.001)
   throw Error(label+'_release_appended_motion');
  const residual=1000*Math.hypot(...settled.p.map((x,i)=>x-released.p[i]));
  return {start,observed,released,settled,residual};
 }
 const reversalFrame=156;
 const track=await play('ab_reverse',[[0,0,0,0],[13,0,0,0],[116,-.5,0,0],
  [reversalFrame,-.5,0,0],[226,-.10,0,0],[235,-.10,0,0]]);
 const errors=track.observed.filter(p=>p.frame>=25&&p.frame<reversalFrame)
  .map(p=>Math.abs(p.q-track.start.q+p.yaw)*180/Math.PI).sort((a,b)=>a-b);
 const reverse=track.observed.find(p=>p.frame>=reversalFrame);
 let peak=reverse?.q??0;
 const response=track.observed.find(p=>{
  if(p.frame<reversalFrame)return false;
  peak=Math.max(peak,p.q);
  return peak-p.q>=.004;
 });
 if(!reverse||!response||!errors.length)throw Error('ab_reverse_no_response');
 console.log('AB_TRACK',JSON.stringify({acceleration,trackMedianDeg:round(errors[Math.floor(errors.length/2)]),
  reverseResponseMs:round(response.at-reverse.at),releaseTravelMm:round(track.residual),
  releaseToStableMs:round(track.settled.at-track.released.at)}));

 const slideStart=390,retreatStart=567;
 const edge=await play('ab_edge',[[0,0,0,0],[13,0,0,0],[183,-.40,.052,-.12],
  [slideStart,-.40,.052,-.12],[515,-.15,.012,-.136],[retreatStart,-.15,.012,-.136],
  [650,-.15,.012,-.102],[792,-.15,.012,-.102]]);
 const beforeSlide=edge.observed.find(p=>p.frame>=slideStart)!;
 const afterSlide=edge.observed.find(p=>p.frame>=retreatStart)!;
 const lowest=Math.min(...edge.observed.map(p=>p.p[2]));
 const nominalFloor=edge.start.p[2]-.100;
 const down=1000*(nominalFloor-lowest);
 const slideMm=1000*(beforeSlide.radius-afterSlide.radius);
 const slideDeg=(beforeSlide.q-afterSlide.q)*180/Math.PI;
 const retreatMm=1000*(edge.settled.p[2]-afterSlide.p[2]);
 console.log('AB_EDGE',JSON.stringify({acceleration,floorOvershootMm:round(Math.max(0,down)),
  slideMm:round(slideMm),slideDeg:round(slideDeg),retreatMm:round(retreatMm),releaseTravelMm:round(edge.residual)}));
 if(down>6||lowest>nominalFloor+.006||slideMm<20||slideDeg<5||retreatMm<15||timing.inputRejections)
  throw Error('ab_edge_acceptance_failed');
 if(track.residual>22||edge.residual>22)
  throw Error('ab_release_residual_mm:'+round(Math.max(track.residual,edge.residual)));
}

async function checkGripXYZ(){
 for(const pose of ['side','top']){
  if(pose==='top'){
   xr.graspButton(false);xr.graspButton(true);
   await wait(()=>state.finite_position.grasp_pose==='top'&&state.finite_position.phase==='ready','xyz_top_preset',28000);
  }
  const center=[...state.actual_tcp.p];
  const before=state.finite_position.entered_steps;
  const anchor=[.15,1.2,-.38];
  hand.p=[...anchor];await sleep(150);hand.grip=true;await sleep(260);
  if(state.finite_position.entered_steps!==before)throw Error('grip_press_caused_motion');
  const go=async(offset:number[],label:string)=>{
   const target=anchor.map((x,i)=>x+offset[i]);
   const expected=[center[0]+offset[2],center[1]+offset[0],center[2]+offset[1]];
   liveHand=dt=>{
    const error=target.map((x,i)=>x-hand.p[i]);
    const ratio=Math.min(1,.065*dt/Math.max(1e-9,Math.hypot(...error)));
    hand.p=hand.p.map((x,i)=>x+error[i]*ratio);
   };
   await wait(()=>Math.hypot(...hand.p.map((x,i)=>x-target[i]))<1e-6&&
    Math.hypot(...state.actual_tcp.p.map((x:number,i:number)=>x-expected[i]))<.0025,label,9500);
   liveHand=null;
  };
  await go([0,.036,0],pose+'_raise');
  await go([0,-.036,0],pose+'_lower');
  await go([0,0,0],pose+'_center');
  await go([.028,0,0],pose+'_right');
  await go([.028,0,-.008],pose+'_forward');
  await go([0,0,0],pose+'_return');
  hand.grip=false;
  await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','xyz_release_hold');
  const steps=state.finite_position.entered_steps;
  const held=[...state.actual_tcp.p];
  hand.p=[.3,1.35,-.25];await sleep(260);
  hand.grip=true;await sleep(260);
  if(state.finite_position.entered_steps!==steps||Math.hypot(...state.actual_tcp.p.map((x:number,i:number)=>x-held[i]))>.001)
   throw Error('xyz_regrip_jump');
  hand.grip=false;
  await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','xyz_regrip_release');
  console.log('PASS',pose,'lift/lower 72mm span, right, forward, stationary regrip');
 }
 xr.holdClaw(0,performance.now());
 const opening=state.gripper;
 liveHand=()=>xr.holdClaw(opening>.5?-1:1,performance.now());
 await wait(()=>Math.abs(state.gripper-opening)>.15,'xyz_virtual_claw');
 liveHand=null;xr.holdClaw(0,performance.now());
 await wait(()=>pendingClaws.size===0,'xyz_claw_released');
 if(timing.inputRejections)throw Error('grip_xyz_input_rejected:'+timing.inputRejections);
}

async function checkDirectChain(){
 const profile=await(await fetch(origin+'/simulation/sweep-settings')).json();
 if(profile.motion_scale!==1||profile.acceleration_radps2!==9||profile.joint_speed_radps!==1.5)throw Error('wrong B profile');
 const rad=(deg:number)=>deg*Math.PI/180;
 const place=(deg:number,dr=0,dz=0)=>{hand.p=[-(.45+dr)*Math.sin(rad(deg)),1.2+dz,-(.45+dr)*Math.cos(rad(deg))];};
 const up=async(label:string)=>{
  const old=generation;
  hand.grip=false;
  await wait(()=>generation>old&&state.finite_position.phase==='ready'&&state.robot_state==='IDLE',label);
  const m=(await status()).moves;
  await sleep(240);
  if((await status()).moves!==m)throw Error('late_motion_after_release');
  console.log('PASS',label,'generation',generation,'moves',m);
 };
 const down=async()=>{
  hand.grip=false;place(0);await sleep(200);
  const before=(await status()).moves;
  hand.grip=true;await sleep(220);
  if((await status()).moves!==before)throw Error('regrip_jump');
 };
 await down();
 const begin=state.actual_q[0];
 place(72);
 await wait(()=>state.actual_q[0]>begin+.35,'sweep_started');
 place(68);
 await wait(()=>Math.abs(state.actual_q[0]-begin-rad(68))<.015,'held_endpoint');
 console.log('PASS locked zero, stationary hand pursuit',state.actual_q[0]);
 place(-30);
 await wait(()=>state.actual_q[0]<begin+.74,'reversal');
 await up('reverse_stop');
 await down();
 const p=state.actual_tcp.p, r=Math.hypot(...p.slice(0,2));
 const lift=()=>state.actual_tcp.p[2]-p[2],dr=()=>Math.hypot(...state.actual_tcp.p.slice(0,2))-r;
 place(0,-.032,.044);
 await wait(()=>lift()>.038&&dr()<-.026,'extend_lift',16000);
 // A continuous hand descent, followed by sustained pressure and sliding.
 let height=.044;
 liveHand=dt=>{height=Math.max(-.135,height-.065*dt);place(0,-.032,height);};
 await wait(()=>height<=-.135&&lift()<-.095,'edge',18000);
 liveHand=null;
 const q=state.actual_q[0];
 place(12,-.032,-.135);
 await wait(()=>state.actual_q[0]>q+.185&&lift()<-.095,'slide',15000);
 place(12,-.032,-.045);
 await wait(()=>lift()>-.055,'retreat');
 console.log('PASS reach lift slide retreat',dr(),lift());
 await up('mixed_release');
 const opening=state.gripper;
 let direction:-1|0|1=0;
 liveHand=()=>xr.holdClaw(direction,lastFrameAt!);
 await sleep(300);
 direction=opening>.5?-1:1;
 await wait(()=>Math.abs((xr.clawPreview.target??opening)-opening)>.17,'preview');
 if(clawCount!==0)throw Error('claw_before_release');
 direction=0;
 await wait(()=>Math.abs(state.gripper-opening)>.16&&pendingClaws.size===0,'virtual_claw');
 await sleep(150);liveHand=null;
 if(Number(clawCount)!==1)throw Error('claw_count:'+clawCount);
 console.log('PASS X/Y preview then one virtual claw',opening,state.gripper);
 await down();place(-40);
 await wait(()=>state.finite_position.entered_steps>0,'fresh_grip');
 await up('quick_release');
 await command('disarm','B');
 await wait(()=>['DISARMED','READY'].includes(state.mode),'B_disarm');
 await prepare('again');
 if(rcTools){
  await sleep(320);
  const ref=[...state.actual_tcp.p];
  const err=()=>Math.hypot(...state.actual_tcp.p.map((x:number,i:number)=>x-ref[i]));
  for(const dir of [-1,1]){
   const begin=state.actual_q[5];
   leftTrigger=dir<0?.9:0;hand.trigger=dir>0?.9:0;
   await wait(()=>(state.actual_q[5]-begin)*dir>.025,'signed_turn_'+dir,6500);
   leftTrigger=hand.trigger=0;
   await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','signed_settle');
   if(err()>.001)throw Error('tool_origin_moved');
   console.log('PASS signed roll',dir,state.actual_q[5]-begin,'TCP distance',err());
   await sleep(250);
  }
  for(const pose of ['top','side']){
   xr.graspButton(false);xr.graspButton(true);
   await wait(()=>state.finite_position.grasp_pose===pose&&state.finite_position.phase==='ready','fixed_'+pose,28000);
   if(err()>.001)throw Error('pose_origin_moved');
   console.log('PASS in-place switch',pose,'TCP distance',err());
   await sleep(250);
  }
 }
 if(timing.inputRejections)throw Error('input_rejected:'+timing.inputRejections);
}
async function checkArmSweep(){
 const reach=.45, handHeight=1.2;
 const initial=[...state.actual_tcp.p];
 const radius=Math.hypot(initial[0],initial[1]);
 const rad=(degrees:number)=>degrees*Math.PI/180;
 let handYaw=0,extension=0,lift=0;
 const handAt=()=>[(reach+extension)*Math.sin(handYaw),handHeight+lift,-(reach+extension)*Math.cos(handYaw)];
 const approach=(current:number,goal:number,max:number)=>current+Math.sign(goal-current)*Math.min(Math.abs(goal-current),max);
 const go=async(mark:string,handGoal:number[],tcpGoal:number[],mixed=false)=>{
  const [yaw,extend,rise]=handGoal;
  const [turn,radial,height]=tcpGoal;
  const x=-Math.sqrt((radius+radial)**2-initial[1]**2),y=initial[1];
  const expected=[x*Math.cos(turn)-y*Math.sin(turn),x*Math.sin(turn)+y*Math.cos(turn),initial[2]+height];
  let previous=state;
  let simultaneous=false;
  liveHand=dt=>{
   handYaw=approach(handYaw,yaw,dt*.55);
   extension=approach(extension,extend,dt*.025);
   lift=approach(lift,rise,dt*.025);
   hand.p=handAt();
   if(state.robot_sample_mono_ns!==previous.robot_sample_mono_ns){
    const p=state.actual_tcp.p;
    const before=previous.actual_tcp.p;
    if(state.actual_q[0]-previous.actual_q[0]>rad(.03)&&p[2]-before[2]>.0001
       &&Math.hypot(...p.slice(0,2))-Math.hypot(...before.slice(0,2))>.0001
       &&Math.abs(handYaw-yaw)>rad(5))simultaneous=true;
    previous=state;
   }
  };
  await wait(()=>Math.abs(handYaw-yaw)<1e-6&&Math.abs(extension-extend)<1e-6&&Math.abs(lift-rise)<1e-6
   &&Math.hypot(...state.actual_tcp.p.map((v:number,i:number)=>v-expected[i]))<.004,mark,60000);
  liveHand=null;
  if(Math.abs(state.actual_q[0]-turn)>.025)throw Error(mark+':joint_1_wrong');
  if(mixed&&!simultaneous)throw Error(mark+':no_combined_motion_during_sweep');
  console.log('PASS',mark,JSON.stringify({joint1Deg:state.actual_q[0]*180/Math.PI,
   radialMm:1000*(Math.hypot(...state.actual_tcp.p.slice(0,2))-radius),
   heightMm:1000*(state.actual_tcp.p[2]-initial[2])}));
 };
 for(const pose of ['side','top']){
  if(pose==='top'){
   xr.graspButton(false);xr.graspButton(true);
   await wait(()=>state.finite_position.grasp_pose==='top'&&state.finite_position.phase==='ready','sweep_top_preset',28000);
  }
  const wristOnly=process.argv.includes('--wrist-only');
  handYaw=0;extension=0;lift=0;hand.grip=false;hand.p=handAt();
  if(!wristOnly){
   handYaw=0;extension=0;lift=0;hand.p=handAt();await sleep(150);hand.grip=true;
   await sleep(200);
   await go(pose+'_sweep_extend_raise',[rad(-110),.02,.025],[rad(90),.02,.025],true);
   await go(pose+'_slide_at_yaw_edge',[rad(-125),-.165,.16],[rad(90),-.13,.13]);
   await go(pose+'_retreat_while_hand_still_past_edges',[rad(-110),-.155,.15],[rad(75),-.12,.12]);
   await go(pose+'_opposite_edge',[rad(55),-.035,.03],[rad(-90),0,0]);
   hand.grip=false;
   await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','sweep_release_hold');
   const steps=state.finite_position.entered_steps;
   const held=[...state.actual_tcp.p];
   handYaw=rad(25);hand.p=handAt();await sleep(250);hand.grip=true;await sleep(350);
   if(state.finite_position.entered_steps!==steps||Math.hypot(...state.actual_tcp.p.map((v:number,i:number)=>v-held[i]))>.001)
    throw Error('sweep_regrip_jump');
   console.log('PASS',pose,'stationary noncenter regrip');
   await go(pose+'_return_center_after_regrip',[rad(-65),-.035,.03],[0,0,0]);
   const reachOut=pose==='side'?.055:.03;
   await go(pose+'_wider_reach_and_descent',[rad(-65),-.035+reachOut,-.045],[0,reachOut,-.075]);
   await go(pose+'_center_after_descent',[rad(-65),-.035,.03],[0,0,0]);
   if(pose==='side'){
    xr.holdClaw(0,performance.now());
    const opening=state.gripper;
    liveHand=()=>xr.holdClaw(opening>.2?-1:1,performance.now());
    await wait(()=>Math.abs(state.gripper-opening)>.2,'sweep_parallel_claw');
    liveHand=null;xr.holdClaw(0,performance.now());
   }
   hand.grip=false;
   await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','sweep_release_hold');
  }else await sleep(250);
  const beforeRoll=[...state.actual_q];
  const spinCenter=[...state.actual_tcp.p];
  const claw=state.gripper;
  hand.trigger=.9;
  await wait(()=>state.actual_q[5]-beforeRoll[5]>.15,pose+'_trigger_roll',9000);
  hand.trigger=0;
  await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE',pose+'_trigger_release');
  if(Math.max(...beforeRoll.slice(0,5).map((q,i)=>Math.abs(q-state.actual_q[i])))>.002
     ||Math.hypot(...spinCenter.map((p,i)=>p-state.actual_tcp.p[i]))>.001||state.gripper!==claw)
   throw Error(pose+'_roll_moved_other_axis_or_claw');
  const rolled=[...state.actual_q];
  const entered=state.finite_position.entered_steps;
  await sleep(300);
  if(Math.abs(state.actual_q[5]-rolled[5])>.001||state.finite_position.entered_steps!==entered)
   throw Error(pose+'_roll_did_not_hold');
  hand.grip=true;
  await sleep(250);
  if(state.finite_position.entered_steps!==entered)throw Error(pose+'_roll_regrip_jump');
  lift+=.012;hand.p=handAt();
  await wait(()=>state.actual_tcp.p[2]-spinCenter[2]>.009,pose+'_lift_after_roll');
  lift-=.012;hand.p=handAt();
  await wait(()=>Math.abs(state.actual_tcp.p[2]-spinCenter[2])<.0015,pose+'_return_after_roll_lift');
  hand.grip=false;
  await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE',pose+'_lift_after_roll_release');
  if(Math.abs(state.actual_q[5]-rolled[5])>.002)throw Error(pose+'_lift_changed_wrist_roll');
  console.log('PASS',pose,'trigger-only J6, release hold, grip lift keeps roll');
 }
 if(timing.inputRejections)throw Error('arm_sweep_input_rejected:'+timing.inputRejections);
}
async function checkFixedGrasp(){
 const assertLateralJaws=(toleranceDegrees=0.57)=>{
  const [x,,z]=state.actual_tcp.q;
  // World-space Y column of the controller orientation. The shipped fingers
  // spread along controller Y, and both presets point that axis along base -Y.
  if(1-2*(x*x+z*z)>-Math.cos(toleranceDegrees*Math.PI/180))throw Error('jaw_opening_not_lateral');
 };
 const center=[...state.actual_tcp.p];
 assertLateralJaws();
 const pressGrip=async()=>{hand.grip=true;await sleep(90);hand.grip=false;await sleep(90);};
 const ramp=async(goal:number[],speed=.12)=>{
  let done=false;
  liveHand=dt=>{
   const delta=goal.map((value,i)=>value-hand.p[i]);
   const remaining=Math.hypot(...delta);
   done=remaining<=speed*dt;
   hand.p=done?[...goal]:hand.p.map((value,i)=>value+delta[i]*speed*dt/remaining);
  };
  await wait(()=>done,'hand_ramp',5000);
  liveHand=null;
 };
 if(reversal){
  await pressGrip();
  await ramp([.085,.085,-.085]);
  await wait(()=>state.actual_tcp.p.every((v:number,i:number)=>v-center[i]>.046),'side_corner',4000);
  const edge=[...state.actual_tcp.p], reversed=performance.now();
  await ramp([.085,.06,-.085]);
  await wait(()=>state.actual_tcp.p[2]<edge[2]-.006,'side_inward',1000);
  console.log('PASS side corner and inward reversal; hand reversal to observed 6 mm retreat (ms)',Math.round(performance.now()-reversed));
  // Keep following throughout. A 5 cm return per axis leaves the hand offset
  // from its original zero because the outward displacement was discarded.
  await ramp([.035,.035,-.035]);
  await wait(()=>Math.hypot(...state.actual_tcp.p.map((v:number,i:number)=>v-center[i]))<.003,'side_return');
  await pressGrip();
  await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','side_drain');
 }
 const move=async(axis:number,handAxis:number,direction:number,handDirection:number)=>{
  const start=state.actual_tcp.p[axis], before=state.finite_position.entered_steps;
  const target=hand.p[handAxis]+handDirection*.018;
  await pressGrip();
  liveHand=dt=>{const error=target-hand.p[handAxis];hand.p[handAxis]+=Math.sign(error)*Math.min(Math.abs(error),.04*dt);};
  await wait(()=>direction*(state.actual_tcp.p[axis]-start)>.015,'fixed_grasp_axis_'+axis,10000);
  liveHand=null;await pressGrip();
  await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','fixed_grasp_hold');
  if(state.finite_position.entered_steps<before+2)throw Error('expected_continuous_updates');
  console.log('PASS fixed grasp translation / hold',axis,state.actual_tcp.p[axis]-start);
 };
 if(!sweepOnly&&!reversal){
  await move(0,0,1,1);
  await move(1,2,1,-1);
  await move(2,1,1,1);
  await pressGrip();
  const before=state.finite_position.entered_steps;
  hand.q=[Math.sin(.5),0,0,Math.cos(.5)];await sleep(300);
  if(state.finite_position.entered_steps!==before)throw Error('wrist_changed_target');
  await pressGrip();
  await wait(()=>state.finite_position.phase==='ready','wrist_hold');
 }
 for(const pose of ['top','side']){
  const position=[...state.actual_tcp.p];
  if(sweepOnly)input.selectGraspPose(pose as 'side'|'top');
  else{xr.graspButton(false);xr.graspButton(true);}
  await wait(()=>state.finite_position.phase==='ready'&&state.finite_position.grasp_pose===pose,'switch_'+pose,28000);
  if(Math.hypot(...state.actual_tcp.p.map((v:number,i:number)=>v-position[i]))>.001)throw Error('switch_position_changed');
  const [x,y,z]=state.actual_tcp.q;
  const toolZ=1-2*(x*x+y*y);
  if(pose==='top'?toolZ>-.999:Math.abs(toolZ)>.01)throw Error('switch_orientation_wrong');
  assertLateralJaws();
  console.log('PASS grasp preset',pose,toolZ);
  if(pose==='top'){
   if(reversal){
    const neutral=[...hand.p];
    const first=performance.now();
    await pressGrip();
    if(cartesian){
     const travel=async(offset:number[],name:string)=>{
      await ramp(neutral.map((v,i)=>v+offset[i]),.08);
      const wanted=[position[0]+offset[0],position[1]-offset[2],position[2]+offset[1]];
      await wait(()=>Math.hypot(...state.actual_tcp.p.map((v:number,i:number)=>v-wanted[i]))<.0025,name,5500);
      assertLateralJaws(1);
     };
     await travel([0,0,.060],'cartesian_top_negative_y');
     await travel([0,0,-.060],'cartesian_top_positive_y');
     await travel([.027,0,-.060],'cartesian_top_independent_x');
     await travel([.027,.018,-.060],'cartesian_top_independent_z');
     await travel([0,0,0],'cartesian_top_return');
     console.log('PASS top independent Cartesian axes, lateral span 120 mm, no regrip');
    }else{
     await ramp([neutral[0],neutral[1]+.012,neutral[2]-.06],.08);
     await wait(()=>state.actual_tcp.p[1]>position[1]+.05,'top_positive_y',2500);
     const edge=state.actual_tcp.p[1], reverseStarted=performance.now();
     await Promise.all([
      ramp([neutral[0],neutral[1],neutral[2]+.035],.08),
      wait(()=>state.actual_tcp.p[1]<edge-.003,'top_reversal_response',1450).then(()=>
       console.log('PASS top reversal response (ms to observed 3 mm)',Math.round(performance.now()-reverseStarted))),
     ]);
     await wait(()=>state.actual_tcp.p[1]<position[1]-.026,'top_negative_y',4500);
     await ramp(neutral,.08);
     await wait(()=>Math.hypot(...state.actual_tcp.p.map((v:number,i:number)=>v-position[i]))<.003,'top_reversal_return');
    }
    await pressGrip();
    await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','top_reversal_hold');
    assertLateralJaws(1);
    console.log('PASS top continuous lateral reversal and lift (ms)',Math.round(performance.now()-first));
   }
   if(!reversal){
   // Fixed world orientation across the half-ring, including both 90° edges.
   if(sweepOnly){
    directInput=true;
    liveHand=()=>input.offerPose({p:hand.p as [number,number,number],q:[0,0,0,1]});
    await sleep(170);
   }else await pressGrip();
   let previous=[...position];
   const nudge=(p:number[])=>{
    hand.p[0]+=p[0]-previous[0];
    hand.p[1]+=p[2]-previous[2];
    hand.p[2]-=p[1]-previous[1];
    previous=p;
   };
   const go=async(p:number[],label:string)=>{
    nudge(p);
    await wait(()=>Math.hypot(...state.actual_tcp.p.map((v:number,i:number)=>v-p[i]))<.0025,label,10000);
    assertLateralJaws(1);
    const [x,y]=state.actual_tcp.q;
    if(1-2*(x*x+y*y)>-.999)throw Error('downward_axis_drift');
   };
   const radius=Math.hypot(center[0],center[1])+.024;
   const height=center[2]+.018;
   const arc=(deg:number)=>[-radius*Math.cos(deg*Math.PI/180),radius*Math.sin(deg*Math.PI/180),height];
   const startAngle=Math.atan2(position[1],-position[0])*180/Math.PI;
   await go(arc(startAngle),'top_outer_rim');
   for(let degrees=Math.min(-20,Math.floor(startAngle/10)*10);degrees>=-90;degrees-=10)await go(arc(degrees),'top_left_'+degrees);
   console.log('PASS top grasp left edge',state.actual_tcp.p);
   nudge([.08,-radius,height]);
   await sleep(250);
   previous=[0,-radius,height];
   await go([0,-radius+.01,height+.003],'top_lateral_edge_slide');
   await go([-.015,-radius+.01,height+.003],'top_inward_edge_return');
   // Discarded outward input does not have to be unwound by the operator.
   await go(arc(-80),'top_rejoin_outer_rim');
   for(let degrees=-70;degrees<=90;degrees+=10)await go(arc(degrees),'top_right_'+degrees);
   console.log('PASS top grasp right edge',state.actual_tcp.p);
   for(let degrees=80;degrees>=-10;degrees-=10)await go(arc(degrees),'top_arc_return_'+degrees);
   await go(center,'top_return_to_side_zone');
   if(sweepOnly){liveHand=null;input.release();}
   else await pressGrip();
   await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','grasp_edge_hold');
   if(sweepOnly){
    // Rebase the synthetic XR frame clock only after the direct source drains.
    // Otherwise the wrapper correctly treats the intentional gap as a loss.
    xr.reset();
    xr.update(state,performance.now());
    directInput=false;
   }
   console.log('PASS top grasp 180 degree sweep, edge slide and inward return');
   if(!sweepOnly){
    await move(2,1,-1,-1);
    await move(0,0,-1,-1);
   }
   }
   xr.holdClaw(0,performance.now());
   liveHand=()=>xr.holdClaw(-1,performance.now());
   await wait(()=>state.gripper<.65,'virtual_claw_open');
   liveHand=null;xr.holdClaw(0,performance.now());
   await wait(()=>pendingClaws.size===0,'claw_open_settled');
   await sleep(150);
   const opened=state.gripper;
   liveHand=()=>xr.holdClaw(1,performance.now());
   await wait(()=>state.gripper>opened+.2,'virtual_claw_close');
   liveHand=null;xr.holdClaw(0,performance.now());
   await wait(()=>pendingClaws.size===0,'claw_close_settled');
   console.log('PASS progressive X/Y claw path',opened,state.gripper);
  }
 }
 if(timing.inputRejections!==0)throw Error('fixed_grasp_input_rejected:'+timing.inputRejections);
 console.log('PASS fixed grasp suite',JSON.stringify(timing));
}
try{
 await new Promise<void>((resolve,reject)=>{ws.onopen=()=>resolve();ws.onerror=()=>reject(Error('socket_error'));});
 send({v:1,type:'hello',request_id:'hello'});
 timer=setInterval(()=>{
  const now=performance.now();
  if(lastFrameAt!==null)timing.maxFrameGapMs=Math.max(timing.maxFrameGapMs,now-lastFrameAt);
  const dt=lastFrameAt===null?0:Math.min(.05,(now-lastFrameAt)/1000);
  lastFrameAt=now;liveHand?.(dt);
  const frame:any={v:1,type:'vr_frame',session_id:'quest-synthetic',seq:++seq,
   client_mono_ms:now,tracking_valid:hand.tracked,visibility:'visible',
   right:{p:[...hand.p],q:[...hand.q],grip:hand.grip,trigger:hand.trigger}};
  if(directChain){
   // Mirror main.ts continuous_sweep order: XR health first, then intent.
   if(rcTools)frame.left_trigger=leftTrigger;
   send(finiteXRTransportFrame(frame,rcTools,rcTools));
   xr.apply(frame,{p:[0,1.6,0],q:[0,0,0,1]},xyzYaw);
   return;
  }
  if(mixedInput)input.offer([.02*Math.sin(seq),0,1],.0,-1);
  else if(noisyDirection)input.offer([.025*Math.sin(seq),0,1]);
  else if(continuous)input.offer([0,0,0],0,Math.floor(state.finite_position.entered_steps/2)%2===0?1:-1);
  else if(!directInput)xr.apply(frame,armSweep?{p:[0,1.6,0],q:[0,0,0,1]}:undefined,xyzYaw);
  send(finiteXRTransportFrame(frame));
 },20);
 await prepare('initial');
 if(process.argv.includes('--direct-rejoin')){
  if(!armSweep||state.mode!=='ARMED'||state.finite_position.entered_steps!==0)throw Error('invalid_rejoin');
  const prior=(await status()).moves;
  await sleep(350);
  if((await status()).moves!==prior)throw Error('rejoin_resumed_motion');
  console.log('PASS new owner, fresh unlock, no resumed motion');
 }
 else if(gripXYZ)await checkGripXYZ();
 else if(armSweep&&process.argv.includes('--acceleration-ab'))await checkAccelerationAB();
 else if(armSweep&&process.argv.includes('--direct-chain'))await checkDirectChain();
 else if(armSweep)await checkArmSweep();
 else if(fixedGrasp)await checkFixedGrasp();
 else{
 const preparedGeneration=generation;
 if(process.argv.includes('--mixed-continuous')){
  const started=performance.now(),steps=state.finite_position.entered_steps;
  directInput=true;mixedInput=true;
  await wait(()=>state.finite_position.entered_steps>=steps+6,'mixed_blended_continuation',25000);
  // Keep live VR health frames but interrupt only motion intents, reproducing
  // a transport/input gap without fabricating timestamps or changing limits.
  mixedInput=false;
  await wait(()=>state.finite_position.phase==='hold','input_gap_natural_drain',10000);
  if(state.finite_position.reason!=='position_input_expired')throw Error('missing_input_gap_hold');
  const count=(await status()).moves;
  mixedInput=true;await sleep(250);mixedInput=false;
  if((await status()).moves!==count)throw Error('late_held_restarted');
  input.release();await sleep(120);
  const previous=state.finite_position.entered_steps;mixedInput=true;
  await wait(()=>state.finite_position.entered_steps>previous,'release_then_regrip',10000);
  mixedInput=false;input.release();
  await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','mixed_continuous_release');
  console.log('PASS mixed continuous / input gap drain / explicit regrip',JSON.stringify({steps:state.finite_position.entered_steps-steps,totalMs:performance.now()-started}));
  xr.reset();directInput=false;await sleep(100);
 }
 if(process.argv.includes('--grip-claw')){
  const baseline=await status(),baselineSteps=state.finite_position.entered_steps;hand.grip=true;await sleep(80);
  let handAngle=0;liveHand=dt=>{hand.p[0]+=.04*dt;handAngle+=.15*dt;hand.q=[Math.sin(handAngle/2),0,0,Math.cos(handAngle/2)];};
  const jitter=setInterval(()=>{hand.p[1]=.00015*Math.sin(performance.now()/40);},20);
  try{await wait(()=>state.finite_position.entered_steps>baselineSteps,'mixed_hand_motion',12000);}
  finally{clearInterval(jitter);liveHand=null;}
  for(let i=1;i<=20;i++){hand.trigger=.6*i/20;await sleep(20);}
  await wait(()=>state.gripper>.55&&pendingClaws.size===0,'grip_held_claw',10000);
  await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','grip_claw_drain');
  await sleep(250);
  const previous=state.finite_position.entered_steps;liveHand=dt=>{hand.p[1]+=.04*dt;};
  await wait(()=>state.finite_position.entered_steps>previous,'same_grip_move_after_claw',12000);
  liveHand=null;hand.grip=false;
  await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','mixed_release');
  console.log('PASS mixed noisy hand / Trigger during Grip / same-Grip movement',JSON.stringify({before:baseline.moves,after:(await status()).moves}));
  hand.p=[0,0,0];hand.q=[0,0,0,1];await sleep(120);
 }
 if(process.argv.includes('--direction-noise')){
  const started=performance.now(),steps=state.finite_position.entered_steps,z=state.actual_tcp.p[2];
  directInput=true;noisyDirection=true;
  await wait(()=>state.finite_position.entered_steps>=steps+6,'noisy_direction_continuation',20000);
  noisyDirection=false;input.release();const released=performance.now(),releaseZ=state.actual_tcp.p[2];
  await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','noisy_direction_release');
  console.log('PASS noisy direction continuation',JSON.stringify({steps:state.finite_position.entered_steps-steps,
   totalMs:performance.now()-started,releaseToReadyMs:performance.now()-released,
   reportedDistanceMm:(state.actual_tcp.p[2]-z)*1000,reportedReleaseResidualMm:(state.actual_tcp.p[2]-releaseZ)*1000}));
  xr.reset();directInput=false;await sleep(100);
 }
 if(process.argv.includes('--continuous')){
  const started=performance.now();directInput=true;continuous=true;
  await wait(()=>state.finite_position.entered_steps>=12&&performance.now()-started>11000,'continuous_gesture',45000);
  continuous=false;input.release();
  await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','continuous_release');
  console.log('PASS continuous gesture beyond 10s/10 steps',state.finite_position.entered_steps,performance.now()-started);
  xr.reset();directInput=false;await sleep(100);
 }
 for(const axis of [0,1,2])for(const sign of [1,-1]){
  hand.p=[0,0,0];hand.q=[0,0,0,1];hand.grip=false;await sleep(100);
  const x=state.actual_tcp.p[axis];hand.grip=true;await sleep(80);liveHand=dt=>{hand.p[[0,2,1][axis]]+=sign*(axis===1?-1:1)*.04*dt;};
  await wait(()=>sign*(state.actual_tcp.p[axis]-x)>.012,'XR_planar_continuation',12000);
  liveHand=null;hand.grip=false;
  await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','XR_planar_release');
  if(generation!==preparedGeneration)throw Error('unexpected_reprepare');
  console.log('PASS XR planar continuation/reversal',axis,sign,state.actual_tcp.p[axis]-x);
 }
 hand.p=[0,0,0];await sleep(100);
 const z=state.actual_tcp.p[2];hand.grip=true;await sleep(80);liveHand=dt=>{hand.p[1]+=.04*dt;};
 await wait(()=>state.actual_tcp.p[2]>z+.004,'XR_translation');liveHand=null;hand.grip=false;
 await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','XR_translation_arrival');
 console.log('PASS XR translation/release',state.actual_tcp.p[2]-z);
 // Wrist motion must not produce orientation targets in delivery mode.
 const rotationBaseline=await status();hand.p=[0,0,0];hand.q=[0,0,0,1];await sleep(100);
 hand.grip=true;await sleep(80);let angle=0;
 liveHand=dt=>{angle+=dt;hand.q=[Math.sin(angle/2),0,0,Math.cos(angle/2)];};
 await sleep(600);liveHand=null;hand.grip=false;
 if((await status()).moves!==rotationBaseline.moves)throw Error('wrist_rotated_arm');
 console.log('PASS fixed orientation ignores wrist rotation');
 // Reposition a released hand far away, then regrip without moving it.
 // Reacquisition must anchor to the current TCP, not replay the old hand target.
 hand.p=[.3,.2,.1];hand.q=[0,Math.sin(.2),0,Math.cos(.2)];await sleep(120);
 const beforeRegrip=await status();const regripTcp=[...state.actual_tcp.p];
 hand.grip=true;await sleep(350);hand.grip=false;
 const afterRegrip=await status();
 if(afterRegrip.moves!==beforeRegrip.moves||Math.hypot(...state.actual_tcp.p.map((v:number,i:number)=>v-regripTcp[i]))>.0001)
  throw Error('stationary_regrip_moved');
 console.log('PASS stationary regrip no jump');
 const clawStarted=performance.now();
 // Model an operator squeezing over fresh frames. The 40% waypoint proves
 // that Docker preserves analogue Trigger values instead of collapsing to
 // open/closed. A display gap still never replays an old target.
 for(let i=1;i<=30;i++){hand.trigger=.4*i/30;await sleep(20);}
 await wait(()=>state.gripper>.3&&state.gripper<.5&&pendingClaws.size===0,'XR_claw_analogue_40');
 for(let i=1;i<=30;i++){hand.trigger=.4+.6*i/30;await sleep(20);}
 await wait(()=>state.gripper>.95&&pendingClaws.size===0,'XR_claw_close');
 console.log('PASS XR Trigger analogue waypoint and close',state.gripper,'two gesture ramps and travel ms',performance.now()-clawStarted);
 // Same prepared generation: closed claw -> lift -> carry -> lower -> open.
 for(const [axis,sign] of [[2,1],[0,1],[2,-1]]){
  hand.grip=false;await sleep(120);hand.grip=true;await sleep(80);
  const before=state.actual_tcp.p[axis];
  liveHand=dt=>{hand.p[[0,2,1][axis]]+=sign*(axis===1?-1:1)*.04*dt;};
  await wait(()=>sign*(state.actual_tcp.p[axis]-before)>.004,'carry_segment');
  liveHand=null;hand.grip=false;
  await wait(()=>state.finite_position.phase==='ready'&&state.robot_state==='IDLE','carry_drain');
  if(state.gripper<.95||generation!==preparedGeneration)throw Error('carry_lost_grip');
 }
 hand.trigger=0;
 await wait(()=>state.gripper<.05&&pendingClaws.size===0,'place_open');
 console.log('PASS close / lift / carry / lower / open without reprepare (no contact physics)');
 await wait(()=>pendingClaws.size===0&&state.robot_state==='IDLE','XR_claw_returned');
 // A visible opening can precede the command reply. Keep sending released
 // frames until the claw owns no request before starting a fresh Grip.
 hand.grip=false;await sleep(120);
 hand.p=[0,0,0];await sleep(80);hand.grip=true;await sleep(80);liveHand=dt=>{hand.p[1]+=.04*dt;};
 await wait(()=>state.finite_position.phase==='executing','XR_loss_entry');liveHand=null;hand.tracked=false;
 await wait(()=>['DISARMED','READY'].includes(state.mode)&&state.robot_state==='IDLE','XR_tracking_stop',6000);
 hand.grip=false;hand.tracked=true;hand.p=[0,0,0];hand.q=[0,0,0,1];await sleep(100);
 await prepare('after_tracking_loss');console.log('PASS tracking loss/reprepare');
 }
 clearInterval(timer);timer=null;ws.close();closed=true;
 let s=await status();const end=performance.now()+6000;
 while(s.session_owned&&performance.now()<end){await sleep(50);s=await status();}
 if(s.session_owned||s.control_fault||s.unknown_reads.length||s.unknown_writes.length)throw Error('disconnect:'+JSON.stringify(s));
 console.log('PASS disconnect',JSON.stringify(s));
}finally{
 console.log('XR cadence',JSON.stringify(timing));
 if(timer)clearInterval(timer);if(!closed)ws.close();
}
