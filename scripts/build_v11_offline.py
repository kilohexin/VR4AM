"""Generate a loopback simulator overlay. Never patch the V1 release tree."""
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[1]
R = ROOT/'.tmp/v11'
W = ROOT/'web/.tmp/v11'


def edit(path,*pairs):
    s=path.read_text('utf-8')
    for old,new in pairs:
        if s.count(old)!=1:
            raise ValueError((path,old,s.count(old)))
        s=s.replace(old,new)
    path.write_text(s,encoding='utf-8')


def stage():
    for dst in (R,W):
        if dst.resolve()!=dst or dst.is_symlink():
            raise ValueError('unexpected staging path')
        dst.mkdir(parents=True,exist_ok=True)
    for folder in ('app','candidates'):
        shutil.copytree(ROOT/'backend'/folder,R/'backend'/folder,dirs_exist_ok=True,
                        ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
    for rel in ['config/default.yaml','config/fake-lebai.yaml',*[p.relative_to(ROOT) for p in ROOT.glob('scripts/*.lua')]]:
        (R/rel).parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(ROOT/rel,R/rel)
    a=R/'backend/app'
    edit(a/'control/robot_control.py',('from app.control.docker_grasp_session import DockerGraspSession',
                                       'from candidates.v11 import Session as DockerGraspSession'))
    edit(a/'schemas/messages.py',('self.spin!=1 or any(self.relative_sweep)','abs(self.spin)!=1 or any(self.relative_sweep)'))
    edit(a/'control/finite_position_types.py',('spin!=1 or any(sweep)','abs(spin)!=1 or any(sweep)'))
    edit(a/'control/docker_grasp_session.py',('intent.spin != 1','abs(intent.spin) != 1'),
         ('command = self.next_command(workspace, aim, orientation, sample)','self.slot_ns = now\n                            command = self.next_command(workspace, aim, orientation, sample)'),
         ('if command is None:\n                            self.reason = "grasp_kinematic_limit"', '''if command is None:
                            if not wrist and self.planner.reason in ('at_goal','stale_or_not_due'):
                                if self.planner.reason=='stale_or_not_due':
                                    self.reason='grasp_feedback_wait'
                                await asyncio.sleep(.005)
                                continue
                            self.reason = "grasp_kinematic_limit"'''),
         ('initial.spin == 1','abs(initial.spin) == 1'),('delta >= .001 if wrist','delta * initial.spin >= .001 if wrist'))
    edit(a/'robots/finite_position_docker.py',('    def _ensure_stop_transaction(self):','''    async def _stop_verified(self,reason,diagnostics):
        from candidates.v11_exit import refresh_required, refresh_rest
        if refresh_required(self):
            await refresh_rest(self,diagnostics)
            self.v11_idle_refreshes=getattr(self,'v11_idle_refreshes',0)+1
            return
        return await super()._stop_verified(reason,diagnostics)

    def _ensure_stop_transaction(self):'''))
    edit(a/'digital_twin/virtual_claw.py',('self._advance();self._target=float(amplitude);self._force=float(force)',
        'self._advance();self._target=float(amplitude);self._force=float(force)\n        self.v11_count=vars(self).get("v11_count",0)+1'))
    edit(a/'digital_twin/docker_runtime.py',("claws=getattr(client,'claw_entries',0)","claws=getattr(backend._docker_ready_client,'v11_count',0)"),
         ("return dict(runtime='LEBAI_DOCKER',provider=", """return dict(runtime='LEBAI_DOCKER',v11=True,
            idle_refreshes=getattr(backend,'v11_idle_refreshes',0),
            peak_mm=getattr(backend,'v11_peak',0),writes=getattr(backend,'v11_writes',0),
            switches=getattr(backend,'v11_switches',0),provider="""))
    for name in ['fake-offline-rehearsal.json','lm3_visual_kinematics_v1.json']:
        (W.parent/'config').mkdir(parents=True,exist_ok=True)
        shutil.copyfile(ROOT/'config'/name,W.parent/'config'/name)
        shutil.copyfile(ROOT/'config'/name,R/'config'/name)
    for folder in ('src','public'):
        shutil.copytree(ROOT/'web'/folder,W/folder,dirs_exist_ok=True)
    for rel in ['index.html','tsconfig.json','scripts/checkDockerXR.ts','scripts/checkDockerXR.mjs','candidates/rollTriggers.ts']:
        (W/rel).parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(ROOT/'web'/rel,W/rel)
    s=W/'src'
    (W/'tests').mkdir(exist_ok=True)
    shutil.copyfile(ROOT/'web/candidates/v11InputChecks.ts',W/'tests/v11Input.test.ts')
    main=s/'main.ts'
    original=main.read_text('utf-8')
    edit(main,(original[original.index('const unified ='):original.index('  : null;',original.index('const unified ='))+9],
               "const unified = true;\nlet environment: Environment | null = 'docker';"),
         ("const prefix = environment ? `/teleop/${environment}` : '';","const prefix = '';"),
         ("const runtimePrefix = environment ? `/teleop/${environment}` : '';","const runtimePrefix = '';"),
         ('import.meta.env.VITE_TELEOP_WS_URL','undefined'),
         ('button.disabled = !canSwitchEnvironment();',"button.disabled = target==='real'||!canSwitchEnvironment();"),
         ('if (environment === target || !canSwitchEnvironment()) return;', "if (target==='real'||environment === target || !canSwitchEnvironment()) return;"),
         ('  onGraspButton:', '  onLeftTrigger:(v,tracked,stop)=>finiteXR.leftTrigger(v,tracked,stop),\n  onGraspButton:'))
    edit(s/'xr/controllerInput.ts',('interface LeftControllerSample extends TrackedPoseSample {',
         'interface LeftControllerSample extends TrackedPoseSample {\n  trigger?:number;'),
         ('    openButton:supportsQuest','    trigger:normalizeButton(source.gamepad?.buttons?.[TRIGGER_BUTTON_INDEX]?.value),\n    openButton:supportsQuest'))
    edit(s/'xr/session.ts',('  onClawHold?', '  onLeftTrigger?(value:number,tracked:boolean,stop:boolean):void;\n  onClawHold?'),
         ('const left=pair.left;', 'const left=pair.left;\n    this.options.onLeftTrigger?.(left.trigger??0,left.trackingValid,pair.right.stopButton);'),
         ('else this.options.onClawHold?.(direction,nowMs);','else this.options.onClawHold?.(direction,nowMs,clawTracked&&context.clawReleasedSeen&&!pair.right.stopButton);'),
         ('else this.options.onClawHold?.(0,this.now());','else this.options.onClawHold?.(0,this.now(),false);'))
    edit(s/'ui/finitePositionInput.ts',('offerSweep(sweep:Vec3,spin=false)','offerSweep(sweep:Vec3,spin:boolean|-1|1=false)'),
         ('...(spin?{spin:1}:{})','...(spin?{spin:spin===-1?-1:1}:{})'))
    edit(s/'protocol/messages.ts',('value.spin===1&&value.relative_sweep','typeof value.spin==="number"&&Math.abs(value.spin)===1&&value.relative_sweep'))
    edit(s/'xr/finiteInput.ts',
         ('export class FiniteXRInput {',"""import {RollTriggers} from '../../candidates/rollTriggers';
export class FiniteXRInput {
 private roll=new RollTriggers();
 private left={v:0,tracked:false,stop:false,t:-Infinity};
 leftTrigger(v:number,tracked:boolean,stop:boolean){this.left={v,tracked,stop,t:this.now()};}"""),
         ("reset(reason='xr_reset'):void {","reset(reason='xr_reset'):void {\n  this.roll.reset();this.left.tracked=false;"),
         ("if(this.state?.backend==='LEBAI'&&this.state.finite_position?.grasp_pose!=null){","if(this.state?.finite_position?.grasp_pose!=null){"),
         ("||s.backend==='LEBAI'&&(this.pending!==null||this.clawDirection!==0)","||this.pending!==null||this.clawDirection!==0||this.left.v>=.2||this.left.stop"),
         ('  const wristPressed=armSweep',"""  if(docker&&armSweep){
   const tracked=this.left.tracked&&t>=this.left.t&&t-this.left.t<100;
   const idle=s.robot_state==='IDLE'&&s.finite_position?.phase==='ready';
   const pressed=rightTrigger>=.2||tracked&&this.left.v>=.2;
   const conflict=!!this.pending||this.clawDirection!==0;
   const dir=this.roll.sample({left:this.left.v,right:rightTrigger,tracked,ready:idle,
      grip:frame.right.grip||!!this.sweepAnchor,claw:conflict,stop:this.left.stop},t);
   this.applyRealClawPreview(s.gripper,t,tracked&&!this.left.stop&&!frame.right.grip&&!pressed&&
       !this.sweepAnchor&&!this.wristFollowing&&idle&&clawFeedbackFresh);
   if(this.left.stop||this.pending||this.wristFollowing&&!dir||pressed&&frame.right.grip){
    this.position.release();this.clearSweep();this.mustRelease=true;return;
   }
   if(dir&&!this.mustRelease){
    this.wristFollowing=true;this.position.offerSweep([0,0,0],dir);return;
   }
   if(pressed){
    if(this.sweepAnchor){this.position.release();this.clearSweep();this.mustRelease=true;}
    return;
   }
   this.applyArmSweep(frame,head,idle,false,t);return;
  }
  const wristPressed=armSweep"""))
    edit(W/'scripts/checkDockerXR.ts',('async function checkAccelerationAB()', (ROOT/'web/candidates/checkV11.ts').read_text('utf-8')+'\nasync function checkAccelerationAB()'),
         ('lastFrameAt=now;liveHand?.(dt);','lastFrameAt=now;liveHand?.(dt);xr.leftTrigger(left,true,false);xr.holdClaw(direction,now,true);xr.graspButton(false);'),
         ('if(gripXYZ)await checkGripXYZ();',"if(process.argv.includes('--v11'))await checkV11();else if(gripXYZ)await checkGripXYZ();"))


if __name__=='__main__':
    stage()
