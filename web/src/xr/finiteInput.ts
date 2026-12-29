import {Quaternion} from 'three';
import {DockerGesture} from './dockerGesture';
import type {GripperRequestMessage,GripperResultMessage,RobotStateMessage,Vec3,Quat,VRFrame,Pose} from '../protocol/messages';
import {FinitePositionInput} from '../ui/finitePositionInput';
import {enteredFiniteHold} from '../ui/finitePositionFeedback';

const REAL_CLAW_RATE=0.45;
const REAL_CLAW_MIN_INTERVAL_MS=80;

function isRealSweepReleaseHold(state:RobotStateMessage|null):boolean {
 return state?.backend==='LEBAI'&&state.finite_position?.continuous_sweep===true
  &&state.finite_position.phase==='hold'
  && (state.finite_position.reason==='position_input_expired'||state.finite_position.reason==='grasp_workspace_limit');
}

export function finiteXRTransportFrame(frame:VRFrame,includeToolTrigger=false,bidirectional=false):VRFrame {
 const {left_trigger,...base}=frame;
 return {...base,right:{...frame.right,grip:false,trigger:includeToolTrigger?frame.right.trigger:0},
  ...(bidirectional&&includeToolTrigger?{left_trigger:left_trigger??null}:{})};
}

export function relativeToolPitch(from:Quat,to:Quat):number {
 return relativeToolTwist(from,to,'x');
}
export function relativeToolSpin(from:Quat,to:Quat):number {
 return relativeToolTwist(from,to,'z');
}
function relativeToolTwist(from:Quat,to:Quat,axis:'x'|'z'):number {
 const q=new Quaternion(...from).invert().multiply(new Quaternion(...to));
 // q and -q describe the same pose; use the shortest signed local-X twist.
 const sign=q.w<0?-1:1;
 return Math.hypot(q[axis],q.w)<1e-10?0:2*Math.atan2(q[axis]*sign,q.w*sign);
}

/** XR samples feed the same finite goals as the desktop, without a goal queue. */
export class FiniteXRInput {
 private state:RobotStateMessage|null=null;private receivedAt=-Infinity;
 private anchor:{hand:Vec3;tcp:Vec3;handQ:Quat;tcpQ:Quat}|null=null;private mustRelease=true;
 private lastTime:number|null=null;private trigger:number|null=null;
 private pending:string|null=null;private lastClaw=-Infinity;private sequence=0;
 private clawPause=false;private gesture=new DockerGesture();
 private buttonClaw=false;private clawDirection:-1|0|1=0;private clawInputAt=-Infinity;
 private clawButtonsReleased=false;
 private clawTime:number|null=null;private clawTarget:number|null=null;
 private realClawButtonsValid=false;
 private realClawNeutralSeen=false;
 private realClawPreview:{direction:-1|1;baseline:number;target:number;stamp:number}|null=null;
 private realClawCommitted:number|null=null;
 private realClawReleaseAt:number|null=null;
 private waitingClawFeedback=false;
 private poseFollowing=false;private poseGripDown=true;
 private graspButtonDown=true;
 private sweepAnchor:{p:Vec3;reach:number;height:number;lastHeading:number;turn:number}|null=null;
 private wristSince:number|null=null;
 private wristFollowing=false;
 private wristDirection:-1|0|1=0;
 private spinNeutral=false;
 constructor(private position:FinitePositionInput,private sendClaw:(m:GripperRequestMessage)=>void,
  private cancelClaw:(id:string)=>void,private now:()=>number=()=>performance.now()){}
 update(state:RobotStateMessage|null,receivedAt:number):void {
  const enteredHold=enteredFiniteHold(this.state?.finite_position,state?.finite_position);
  if(this.wristDirection && (this.state?.finite_position?.bidirectional_spin!==state?.finite_position?.bidirectional_spin
    || this.state?.finite_position?.spin_enabled!==state?.finite_position?.spin_enabled)){
   this.position.release();this.clearSweep();this.mustRelease=true;
  }
  if(this.state?.finite_position?.generation!==state?.finite_position?.generation)this.reset('xr_generation_changed');
  this.state=state;this.receivedAt=receivedAt;
  if(enteredHold){
   this.cancelRealClawPreview();
   if(!isRealSweepReleaseHold(state))this.position.release();
   this.anchor=null;this.gesture.reset();this.mustRelease=true;this.poseFollowing=false;this.poseGripDown=true;this.clearSweep();
  }
 }
 reset(reason='xr_reset'):void {
  this.position.abort(reason);
  if(this.pending)this.cancelClaw(this.pending);
  this.pending=null;this.anchor=null;this.gesture.reset();this.mustRelease=true;this.lastTime=null;this.trigger=null;this.clawPause=false;
  this.clawDirection=0;this.clawTarget=null;this.clawTime=null;
  this.clawButtonsReleased=false;
  this.realClawButtonsValid=false;this.cancelRealClawPreview();this.realClawCommitted=null;
  this.poseFollowing=false;this.poseGripDown=true;this.graspButtonDown=true;
  this.clearSweep();
 }
 graspButton(pressed:boolean):void {
  const edge=pressed&&!this.graspButtonDown;
  this.graspButtonDown=pressed;
  const s=this.state,f=s?.finite_position,t=this.now();
  if(!edge||!f?.grasp_pose||f.bidirectional_spin&&!this.spinNeutral||this.poseFollowing||this.sweepAnchor||this.wristFollowing||this.wristSince!==null||f.phase!=='ready'||s?.robot_state!=='IDLE'
    ||s.backend==='LEBAI'&&(this.pending!==null||this.clawDirection!==0)
    ||s.manual_input_ready!==true||s.fault||s.recovery_phase||t<this.receivedAt||t-this.receivedAt>=100)return;
  this.position.selectGraspPose(f.grasp_pose==='side'?'top':'side');
 }
 get clawPreview(){
  const state=this.state;
  const age=state?.claw_sample_age_ms;
  const elapsed=this.now()-this.receivedAt;
  const live=!!state&&elapsed>=0&&elapsed<100&&(age===undefined||age!==null&&age+elapsed<100);
  const pending=this.pending!==null&&this.realClawCommitted!==null;
  return {actual:live?state.gripper:null,holdOn:live?state.claw_hold_on??null:null,
   target:this.realClawPreview?.target??(pending?this.realClawCommitted
    :state?.claw_target===undefined?this.realClawCommitted:state.claw_target),
   pending,preview:this.realClawPreview!==null,acknowledged:state?.claw_target??null};
 }
 holdClaw(direction:-1|0|1,stamp:number,tracked=true):void {
  this.buttonClaw=true;
  if(this.state?.backend==='LEBAI'&&this.state.finite_position?.grasp_pose!=null){
   const preview=this.realClawPreview;
   if(!tracked||this.waitingClawFeedback&&direction!==0||preview&&this.realClawReleaseAt===null&&direction!==0&&direction!==preview.direction){
    this.cancelRealClawPreview();
   }else if(preview&&direction===0&&this.clawDirection!==0){
    this.realClawReleaseAt??=stamp;
   }
   this.realClawButtonsValid=tracked;
   this.clawDirection=tracked?direction:0;
   this.clawInputAt=stamp;
   return;
  }
  if(direction===0)this.clawButtonsReleased=true;
  else if(!this.clawButtonsReleased)direction=0;
  if(direction&&this.clawDirection===0){
   this.clawTarget=this.state?.gripper??null;this.clawTime=stamp;
  }
  this.clawDirection=direction;this.clawInputAt=stamp;
 }
 apply(frame:VRFrame,head?:Pose|null,workspaceYaw?:number|null):void {
  const s=this.state,t=this.now();
  const ready=s?.finite_position?.vr_enabled===true&&s.manual_input_ready===true&&!s.fault&&!s.recovery_phase
   &&['ARMED','ACTIVE','HOLD'].includes(s.mode)&&['IDLE','MOVING'].includes(s.robot_state)
   &&frame.tracking_valid&&frame.visibility==='visible'
   &&frame.right.p.every(Number.isFinite)&&Number.isFinite(frame.client_mono_ms)
   &&Number.isFinite(frame.right.trigger)&&frame.right.trigger>=0&&frame.right.trigger<=1
   &&frame.right.q.every(Number.isFinite)&&Math.abs(Math.hypot(...frame.right.q)-1)<1e-3;
  if(!ready){this.reset('xr_input_unavailable');return;}
  const frameGap=this.lastTime===null?0:frame.client_mono_ms-this.lastTime;
  const dual=s.backend==='LEBAI'&&s.finite_position?.policy==='finite_position_web'
   &&s.finite_position.continuous_sweep===true&&s.finite_position.spin_enabled===true
   &&s.finite_position.grasp_pose!=null&&s.finite_position.bidirectional_spin===true;
  if(frameGap<0||frameGap>100||dual&&this.lastTime!==null&&(frameGap===0||frameGap===100)){
   this.cancelRealClawPreview();
   if(s.backend==='LEBAI'&&s.finite_position?.continuous_sweep===true&&frameGap>100&&frameGap<250){
    // Leave the stale intent for the backend to revoke and verify its stop.
    // A newly arrived held frame is not permission to restart the sweep.
    this.clearSweep();this.mustRelease=true;this.lastTime=frame.client_mono_ms;return;
   }
   this.reset('xr_frame_gap');return;
  }
  this.lastTime=frame.client_mono_ms;
  const displayWindow=s.backend==='LEBAI_DOCKER'&&s.finite_position?.policy==='finite_position_docker'?500:100;
  const feedbackFresh=t>=this.receivedAt&&t-this.receivedAt<displayWindow;
  const left=dual?frame.left_trigger:0;
  const right=frame.right.trigger;
  const valid=left!=null&&Number.isFinite(left)&&left>=0&&left<=1;
  const neutral=valid&&left<.2&&right<.2;
  const direction=valid&&left>=.65&&right<.2?-1:valid&&right>=.65&&left<.2?1:0;
  if(isRealSweepReleaseHold(s)){
   this.cancelRealClawPreview();
   if(!frame.right.grip&&(dual?neutral:right<.65)&&feedbackFresh&&s.robot_state==='IDLE'){
    this.position.release(true);this.mustRelease=false;
   }else this.mustRelease=true;
   return;
  }
  const clawFeedbackFresh=t>=this.receivedAt&&t-this.receivedAt<100;
  const docker=s.backend==='LEBAI_DOCKER'&&s.finite_position?.policy==='finite_position_docker';
  const realSweep=s.backend==='LEBAI'&&s.finite_position?.policy==='finite_position_web'
   &&s.finite_position.arm_sweep===true;
  const realGrasp=realSweep&&s.finite_position?.grasp_pose!=null;
  const rightTrigger=frame.right.trigger;
  if(dual){
   if(frame.right.grip&&(right>=.2||valid&&left>=.2)){
    this.position.release();this.clearSweep();this.cancelRealClawPreview();
    this.mustRelease=true;return;
   }
   // Only a fresh, exclusive press may start a turn. Opposite presses,
   // tracking loss and partial release cannot re-arm a held trigger.
   const blocked=!feedbackFresh||t-frame.client_mono_ms>=100||frame.right.grip||this.clawDirection!==0||this.pending!==null
    ||(!this.wristFollowing&&(s.robot_state!=='IDLE'||s.finite_position?.phase!=='ready'));
   if(blocked||!valid||left>=.2&&right>=.2||this.wristDirection&&direction!==this.wristDirection){
    if(this.wristDirection){
     this.position.release();this.clearSweep();this.mustRelease=true;
    }
    this.spinNeutral=false;
   }
   if(neutral&&!blocked)this.spinNeutral=true;
   if(!neutral&&!frame.right.grip){
    this.cancelRealClawPreview();
    if(this.sweepAnchor){this.position.release();this.clearSweep();this.mustRelease=true;}
    if(!this.spinNeutral||!direction)return;
   }
  }
  if(!docker&&this.pending&&(!clawFeedbackFresh||frame.right.grip)){
   this.cancelRealClawPreview();
   if(!clawFeedbackFresh)this.trigger=null;
   this.position.release();this.anchor=null;this.gesture.reset();this.mustRelease=true;return;
  }
  if(!feedbackFresh){
   // Only the local preview may bridge a delayed state message. Never
   // commit on stale feedback or carry a release into another gesture.
   if(realGrasp&&t>=this.receivedAt&&t-this.receivedAt<250&&!frame.right.grip
      &&rightTrigger<.65&&!this.sweepAnchor&&!this.wristFollowing
      &&s.robot_state==='IDLE'&&s.finite_position?.phase==='ready'){
    this.applyRealClawPreview(s.gripper,t,true,false);
   }else this.cancelRealClawPreview();
   if(realSweep&&(this.sweepAnchor||realGrasp&&this.wristFollowing)){
    // Status delivery can lag behind fresh XR input. Continue only the
    // existing gesture; entry and progress still require fresh SDK feedback.
    this.applyArmSweep(frame,head,false,realGrasp&&this.wristFollowing&&rightTrigger>=.65?1:0,t);
    return;
   }
   // Display latency cannot authorize another target. Release the finite
   // gesture; its owned step still runs the backend's fresh-feedback checks.
   this.position.release();this.anchor=null;this.gesture.reset();this.mustRelease=true;this.trigger=null;
   this.poseFollowing=false;this.poseGripDown=true;this.clearSweep();return;
  }
  const armSweep=realSweep||docker&&s.finite_position?.arm_sweep===true;
  const wristPressed=frame.right.grip?0:dual?direction:armSweep&&(docker||realGrasp&&s.finite_position?.spin_enabled===true)&&rightTrigger>=.65?1:0;
  const clawDirection=this.buttonClaw&&t>=this.clawInputAt&&t-this.clawInputAt<100?this.clawDirection:0;
  if(this.buttonClaw&&!realGrasp){
   const dt=this.clawTime===null?0:Math.max(0,Math.min(50,t-this.clawTime))/1000;
   this.clawTime=t;
   if(this.clawTarget===null)this.clawTarget=s.gripper;
   if(clawDirection){
    this.clawTarget=Math.max(0,Math.min(1,this.clawTarget+clawDirection*dt*(docker?1.2:.15)));
   }
   frame={...frame,right:{...frame.right,trigger:this.clawTarget}};
  }else if(armSweep){
   frame={...frame,right:{...frame.right,trigger:s.gripper}};
  }
  const parallel=docker&&s.finite_position?.parallel_virtual_claw===true;
  if(parallel){
   const value=Math.round(frame.right.trigger*100)/100;
   if(this.trigger===null)this.trigger=value;
   if(!this.pending&&Math.abs(value-this.trigger)>=.005&&t-this.lastClaw>=50){
    this.trigger=value;this.lastClaw=t;this.pending=`xr-claw-${++this.sequence}-${Date.now()}`;
    this.sendClaw({v:1,type:'gripper_request',request_id:this.pending,value});
   }
  }else if(docker){
   const raw=Math.max(0,Math.min(1,frame.right.trigger));
   // Preserve analogue grasp intent, but quantise it to stable 5% targets.
   // At most one request is in flight; later frames coalesce to the newest
   // live value instead of queueing every controller sample.
   const value=Math.round(raw*20)/20;
   if(!clawFeedbackFresh&&!this.clawPause&&!this.pending)this.trigger=value;
   if(this.trigger===null)this.trigger=value;
   if(Math.abs(value-this.trigger)>=.025)this.clawPause=true;
   if(this.clawPause||this.pending){
    this.poseFollowing=false;this.poseGripDown=true;
    // Trigger owns a pause, not a competing motion. Only current live input
    // may be sent after the existing arm segment naturally drains.
    this.position.release();this.anchor=null;this.gesture.reset();
    if(!frame.right.grip)this.mustRelease=false;
    if(!this.pending&&clawFeedbackFresh&&s.robot_state==='IDLE'
      &&['ready','hold'].includes(s.finite_position!.phase)&&t-this.lastClaw>=100){
     if(Math.abs(value-this.trigger)>=.025){
      this.trigger=value;this.lastClaw=t;this.pending=`xr-claw-${++this.sequence}-${Date.now()}`;
      this.sendClaw({v:1,type:'gripper_request',request_id:this.pending,value});
     }else this.clawPause=false;
    }
    return;
   }
  }
  if(docker&&s.finite_position?.grip_xyz===true){
   if(!frame.right.grip){
    this.position.release();this.poseFollowing=false;this.mustRelease=false;return;
   }
   if(workspaceYaw==null||!Number.isFinite(workspaceYaw)){
    this.position.release();this.poseFollowing=false;this.mustRelease=true;return;
   }
   if(this.mustRelease)return;
   if(!this.poseFollowing&&s.finite_position.phase!=='ready'){this.mustRelease=true;return;}
   this.poseFollowing=true;
   const [x,y,z]=frame.right.p;
   const c=Math.cos(workspaceYaw),sin=Math.sin(workspaceYaw);
   // Inverse of the scene transform. The backend then maps this local Y-up
   // frame to controller Z-up, so rendered and commanded axes coincide.
   this.position.offerPose({p:[c*x-sin*z,y,sin*x+c*z],q:[0,0,0,1]});
   return;
  }
  if(armSweep){
   const phase=s.finite_position!.phase;
   if(realGrasp){
    const eligible=!frame.right.grip&&!wristPressed&&!this.sweepAnchor&&!this.wristFollowing
     &&clawFeedbackFresh&&s.robot_state==='IDLE'&&phase==='ready';
    this.applyRealClawPreview(s.gripper,t,eligible);
   }
   if(realGrasp&&this.pending&&!frame.right.grip){
    this.position.release();this.clearSweep();return;
   }
   this.applyArmSweep(frame,head,phase==='ready'||(!docker&&phase==='hold'),wristPressed,t);
   return;
  }
  if(docker&&s.finite_position?.pose_follow_enabled===true){
   const pressed=frame.right.grip&&!this.poseGripDown;
   this.poseGripDown=frame.right.grip;
   if(!frame.right.grip)this.mustRelease=false;
   if(pressed){
    if(this.poseFollowing){
     this.poseFollowing=false;this.position.release();this.anchor=null;this.mustRelease=true;return;
    }
    if(!this.mustRelease){
     if(['planning','executing','draining'].includes(s.finite_position!.phase)){this.mustRelease=true;return;}
     this.poseFollowing=true;
    }
   }
   if(!this.poseFollowing)return;
   // The transport heartbeat still carries physical Grip=false. Only this
   // finite-input latch supplies fresh pose samples until the next press.
   frame={...frame,right:{...frame.right,grip:true}};
  }
  if(!frame.right.grip){this.position.release();this.anchor=null;this.gesture.reset();this.mustRelease=false;}
  else if(!this.mustRelease){
   if(!this.anchor){
    if(['planning','executing','draining'].includes(s.finite_position!.phase)){this.mustRelease=true;return;}
    this.anchor={hand:[...frame.right.p],tcp:[...s.actual_tcp.p],handQ:[...frame.right.q],tcpQ:[...s.actual_tcp.q]};
   }
   const scale=(s.translation_scale??1)*(docker&&s.finite_position?.parallel_virtual_claw?2:1);
   if(docker&&s.finite_position?.pose_follow_enabled===true){
    // Send the unscaled hand sample, including a stationary held pose. The
    // backend owns capture, calibrated axes and translation/orientation gain.
    this.position.offerPose({p:frame.right.p,q:frame.right.q});return;
   }
   if(docker){
    const intent=this.gesture.sample(frame.client_mono_ms,frame.right.p,frame.right.q,scale,parallel);
    const pitch=s.finite_position!.pitch_enabled?intent.pitch:0;
    const spin=s.finite_position!.spin_enabled?intent.spin:0;
    if(!intent.vector.some(Boolean)&&!pitch&&!spin)this.position.release();
    else this.position.offer(intent.vector,pitch,spin);
    return;
   }
   const error=this.anchor.tcp.map((v,i)=>v+(frame.right.p[i]-this.anchor!.hand[i])*scale-s.actual_tcp.p[i]) as Vec3;
   const distance=Math.hypot(...error);
   const handPitch=Math.max(-Math.PI/9,Math.min(Math.PI/9,relativeToolPitch(this.anchor.handQ,frame.right.q)));
   const pitchError=s.finite_position!.pitch_enabled?handPitch-relativeToolPitch(this.anchor.tcpQ,s.actual_tcp.q):0;
   const translationDeadband=.001;
   const angleDeadband=Math.PI/600;
   const handSpin=Math.max(-Math.PI/2,Math.min(Math.PI/2,relativeToolSpin(this.anchor.handQ,frame.right.q)));
   const spinError=s.finite_position!.spin_enabled?handSpin-relativeToolSpin(this.anchor.tcpQ,s.actual_tcp.q):0;
   const pitch=Math.abs(pitchError)>angleDeadband?Math.sign(pitchError):0;
   const spin=Math.abs(spinError)>angleDeadband?Math.sign(spinError):0;
   if(distance<=translationDeadband&&!pitch&&!spin)this.position.release();
   else this.position.offer(distance>translationDeadband?error.map(v=>v/distance) as Vec3:[0,0,0],pitch,spin);
  }
  // No default opening on preparation. Once Trigger changes, its analogue
  // value controls closure; a pending target finishes even on normal release.
  if(docker)return;
  if(!clawFeedbackFresh){this.trigger=null;return;}
  if(this.trigger===null){this.trigger=frame.right.trigger;return;}
  const value=Math.max(0,Math.min(1,frame.right.trigger));
  if(!frame.right.grip&&s.robot_state==='IDLE'&&!['planning','executing','draining'].includes(s.finite_position!.phase)
    &&this.pending===null&&Math.abs(value-this.trigger)>=.005&&t-this.lastClaw>=100){
   this.trigger=value;this.lastClaw=t;this.pending=`xr-claw-${++this.sequence}-${Date.now()}`;
   this.sendClaw({v:1,type:'gripper_request',request_id:this.pending,value});
  }
 }
 private cancelRealClawPreview():void {
  this.waitingClawFeedback=false;
  this.realClawPreview=null;
  this.realClawReleaseAt=null;
  this.realClawNeutralSeen=false;
 }
 private applyRealClawPreview(actual:number,now:number,eligible:boolean,canCommit=true):void {
  const stamp=this.realClawReleaseAt??this.clawInputAt;
  if(!eligible||this.pending||!this.realClawButtonsValid||!(now>=stamp&&now-stamp<100)){
   this.cancelRealClawPreview();
   return;
  }
  const direction=this.realClawReleaseAt===null?this.clawDirection:0;
  const preview=this.realClawPreview;
  if(!preview){
   if(direction===0)this.realClawNeutralSeen=true;
   else if(this.realClawNeutralSeen&&now-this.lastClaw>=REAL_CLAW_MIN_INTERVAL_MS){
    this.realClawPreview={direction,baseline:actual,target:actual,stamp};
    this.realClawNeutralSeen=false;
   }
   return;
  }
  const elapsed=stamp-preview.stamp;
  if(elapsed<0||elapsed>=100||direction!==0&&direction!==preview.direction){
   this.cancelRealClawPreview();
   return;
  }
  preview.target=Math.max(0,Math.min(1,preview.target+preview.direction*elapsed*REAL_CLAW_RATE/1000));
  preview.stamp=stamp;
  if(direction!==0)return;
  if(!canCommit){this.waitingClawFeedback=true;return;}
  this.cancelRealClawPreview();
  this.realClawNeutralSeen=this.clawDirection===0;
  const value=Math.round(preview.target*100)/100;
  if(value===Math.round(preview.baseline*100)/100||value===Math.round(actual*100)/100)return;
  this.realClawCommitted=value;
  this.lastClaw=now;
  this.pending=`xr-claw-${++this.sequence}-${Date.now()}`;
  this.sendClaw({v:1,type:'gripper_request',request_id:this.pending,value});
 }
 private clearSweep():void {
  this.sweepAnchor=null;this.wristSince=null;this.wristFollowing=false;this.wristDirection=0;this.spinNeutral=false;
 }
 private applyArmSweep(frame:VRFrame,head:Pose|null|undefined,canStart:boolean,wristPressed:-1|0|1,now:number):void {
  if(!frame.right.grip&&!wristPressed){
   this.position.release();this.sweepAnchor=null;this.wristDirection=0;this.wristSince=null;this.wristFollowing=false;this.mustRelease=false;return;
  }
  if(this.mustRelease)return;
  if(this.wristFollowing&&frame.right.grip){
   this.position.release();this.clearSweep();this.mustRelease=true;return;
  }
  if(!frame.right.grip){
   if(this.sweepAnchor){this.position.release();this.sweepAnchor=null;}
   this.wristDirection=wristPressed;
   this.wristSince??=now;
   if(this.wristFollowing||(now-this.wristSince>=150&&canStart&&this.state?.robot_state==='IDLE')){
    this.wristFollowing=true;
    this.position.offerSweep([0,0,0],wristPressed);
   }
   return;
  }
  this.wristSince=null;
  if(!head||!head.p.every(Number.isFinite)||!head.q.every(Number.isFinite)
    ||Math.abs(Math.hypot(...head.q)-1)>=1e-3){
   this.position.release();this.sweepAnchor=null;this.mustRelease=true;return;
  }
  const anchor=this.sweepAnchor;
  const origin=anchor?.p??head.p;
  const x=frame.right.p[0]-origin[0],z=frame.right.p[2]-origin[2];
  const reach=Math.hypot(x,z);
  if(reach<.15){
   this.position.release();this.sweepAnchor=null;this.mustRelease=true;return;
  }
  const heading=Math.atan2(-x,-z);
  if(!anchor){
   if(!canStart){this.mustRelease=true;return;}
   this.sweepAnchor={p:[...origin],reach,height:frame.right.p[1],lastHeading:heading,turn:0};
   this.position.offerSweep([0,0,0]);return;
  }
  const limit=(value:number,max:number)=>Math.max(-max,Math.min(max,value));
  // Unwrap the hand angle at the tracking-frame seam. Workspace clipping
  // belongs to the robot, where the last accepted position is known.
  const delta=heading-anchor.lastHeading;
  anchor.turn=limit(anchor.turn+Math.atan2(Math.sin(delta),Math.cos(delta)),2*Math.PI);
  anchor.lastHeading=heading;
  this.position.offerSweep([anchor.turn,limit(reach-anchor.reach,1),limit(frame.right.p[1]-anchor.height,1)]);
 }
 onGripperResult(result:GripperResultMessage):void {
  if(result.request_id!==this.pending)return;
  this.pending=null;
  if(!result.accepted)this.reset('xr_claw_rejected');
 }
}
