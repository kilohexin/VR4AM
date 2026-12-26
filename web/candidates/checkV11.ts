// Included in the isolated product XR driver by build_v11_offline.py.
let left=0,direction:-1|0|1=0;
async function checkV11(){
 if(!admitted.v11)throw Error('not_v11');
 const idle=()=>state.robot_state==='IDLE'&&state.finite_position.phase==='ready';
 const fresh=()=>idle()&&performance.now()-(lastStateAt??0)<55;
 async function rest(mark:string){
  await sleep(200);await wait(fresh,mark,12000);
 }
 async function sweep(turn:number,extension:number,lift:number,duration=500){
  const before=state.actual_q[0],p=state.actual_tcp.p;
  hand.p=[0,1.2,-.45];await sleep(160);hand.grip=true;await sleep(120);
  const start=performance.now();
  liveHand=()=>{
   const u=Math.min(1,(performance.now()-start)/duration);
   const r=.45+extension*u;
   hand.p=[-r*Math.sin(turn*u),1.2+lift*u,-r*Math.cos(turn*u)];
  };
  await wait(()=>Math.abs(state.actual_q[0]-before-turn)<.025&&
      Math.abs(state.actual_tcp.p[2]-p[2]-lift)<.004&&
      Math.abs(Math.hypot(...state.actual_tcp.p.slice(0,2))-Math.hypot(...p.slice(0,2))-extension)<.004,
      'sweep',12000);
  liveHand=null;hand.grip=false;await rest('grip_release');
  console.log('PASS sweep',turn,extension,lift,'actual',state.actual_q[0],state.actual_tcp.p);
 }
 async function roll(dir:number){
  const p=state.actual_tcp.p,q=state.actual_q[5];
  if(dir<0)left=1;else hand.trigger=1;
  await wait(()=>dir*(state.actual_q[5]-q)>.065,'roll_'+dir);
  left=hand.trigger=0;await rest('roll_release');
  const d=1000*Math.hypot(...state.actual_tcp.p.map((v:number,i:number)=>v-p[i]));
  if(d>1)throw Error('roll_drift:'+d);
  console.log('PASS roll',dir,state.actual_q[5]-q,'drift_mm',d);
 }
 async function switchTo(target:string,expectPreview:boolean){
  const count=(await status()).switches;
  await wait(fresh,'switch_ready');xr.graspButton(false);xr.graspButton(true);xr.graspButton(false);
  if(expectPreview){
   await wait(()=>fresh()&&state.finite_position.reason?.startsWith('grasp_switch_confirm_'),'preview');
   if((await status()).switches!==count)throw Error('unconfirmed_move');
   console.log('PASS withdrawal preview',state.finite_position.reason);
   await sleep(350);await wait(fresh,'confirm_ready');xr.graspButton(false);xr.graspButton(true);xr.graspButton(false);
  }
  await wait(()=>idle()&&state.finite_position.grasp_pose===target,'switch_'+target,30000);
  if((await status()).switches-count!==(expectPreview?2:1))throw Error('switch_count');
  console.log('PASS switch',target);await rest('switch_rest');
 }
 async function claw(d:1|-1){
  const count=(await status()).claws, before=state.gripper;
  await sleep(450);direction=d;await sleep(530);
  if((await status()).claws!==count||!xr.clawPreview.pending&&xr.clawPreview.target===null)throw Error('preview_error');
  direction=0;await wait(()=>d*(state.gripper-before)>.02&&!pendingClaws.size,'claw_return');
  await sleep(300);
  if((await status()).claws-count!==1)throw Error('claw_count');
  console.log('PASS claw',before,state.gripper);
 }
 await rest('initial_rest');
 await sweep(1.24,0,0);
 await sweep(-2.44,0,0,1100);
 await sweep(1.6,0,.015,800);
 const peak=(await status()).peak_mm;
 if(peak<150||peak>200.01)throw Error('peak_mm:'+peak);
 await roll(-1);await roll(1);
 const q=state.actual_q[5];left=hand.trigger=1;await sleep(310);
 left=hand.trigger=0;await rest('neutral');
 if(Math.abs(q-state.actual_q[5])>.001)throw Error('conflicting_roll');
 await sweep(0,.053,0);await switchTo('top',true);
 await roll(1);await roll(-1);
 await sweep(-.18,-.025,-.016);
 const first=state.gripper>.5?-1:1;
 await claw(first);await claw(first>0?-1:1);
 await switchTo('side',false);
 // Reverse within the same Grip, while the arm still owes considerable travel.
 hand.p=[0,1.2,-.45];await sleep(180);hand.grip=true;await sleep(120);
 const at=performance.now(),base=state.actual_q[0];
 let changed:number|null=null,far=base,front=base,recovered:number|null=null;
 liveHand=()=>{
  const t=performance.now()-at, angle=t<700?-2.1*t/1000:-1.47+Math.min(1.22,(t-700)*.002);
  hand.p=[-.45*Math.sin(angle),1.2,-.45*Math.cos(angle)];
  if(t>=700){
   if(changed===null){changed=t;front=far=state.actual_q[0];}
   far=Math.min(far,state.actual_q[0]);
   if(recovered===null&&state.actual_q[0]>far+.01)recovered=t-changed;
  }
 };
 await wait(()=>recovered!==null&&state.actual_q[0]>far+.24,'in_grip_reverse');
 liveHand=null;hand.grip=false;
 const released=state.actual_tcp.p;await sleep(120);
 const accepted=(await status()).writes;
 await rest('turn_release');
 if(front>base-.12||(await status()).writes!==accepted)throw Error('turn_release_invalid');
 console.log('PASS reverse',JSON.stringify({recoveredMs:recovered,forwardRad:front-far,
    displayResidualMm:1000*Math.hypot(...state.actual_tcp.p.map((v:number,i:number)=>v-released[i]))}));
 hand.p=[0,1.2,-.45];await sleep(150);hand.grip=true;await sleep(130);
 liveHand=dt=>{hand.p[1]+=.06*dt;};
 await wait(()=>state.finite_position.phase==='executing','tracking_entry');liveHand=null;hand.tracked=false;
 await wait(()=>['DISARMED','READY'].includes(state.mode)&&state.robot_state==='IDLE','tracking_stop',6500);
 hand.grip=false;hand.tracked=true;await sleep(1200);
 await prepare('after_loss');await rest('after_reset');
 if((await status()).idle_refreshes<1)throw Error('missing_idle_refresh');
 if(timing.inputRejections)throw Error('rejected');
 console.log('PASS V11 loss and reprepare',peak);
}
