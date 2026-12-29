"""Assemble a separate offline RC over the exact accepted V1.1 distribution."""
import json
from hashlib import sha256
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts import prepare_v11_field as base
from scripts.check_ar60_release import check,manifest_for,release_id

BASE='2fb74db8b14c2ed49d9cea49b646321916ef4e13b297b207668326a8a0ac56ae'
UI='index-za9YnEiC.js'
UI_HASH='59a097d7f129eb497777f8b4f4ba6deeab6cbd42b8055863f54393d5d2f30b9c'


def build(parent):
    stage=base.build(parent)
    manifest=manifest_for(stage)
    if release_id(manifest)!=BASE:
        raise ValueError('unexpected_v11_base')
    app='backend/app/'

    def store(path,data):
        if path.endswith('.py'):
            compile(data,path,'exec')
        (stage/path).write_bytes(data)
        manifest[path]=sha256(data).hexdigest()

    def edit(path,*edits):
        path=app+path
        code=(stage/path).read_text(encoding='utf8')
        for old,new in edits:
            code=base.change(code,old,new)
        store(path,code.encode('utf8'))

    for name in ('field_transition.py','field_tools.py'):
        store(app+'v11/'+name,(ROOT/'backend/candidates'/name).read_text(encoding='utf8').encode())
    # Mirror the field command inset on the isolated simulator. Leave
    # feedback bounds exactly where they are, even for tangential motion.
    edit('v11/direct_docker.py',
         ('import SweepHeartbeat, SiteArmSweepWorkspace',
          'import SweepHeartbeat, SiteArmSweepWorkspace, SWEEP_EDGE_RESERVE_M'),
         ('self.center,0.,sector.lower,sector.upper)',
          'self.center,0.,sector.lower,sector.upper,edge_reserve_m=SWEEP_EDGE_RESERVE_M)'))
    edit('v11/field_session.py',
         ('sync.eligible(active,beat,now)',"sync.eligible(active,beat,now,matching=self._incoming is not None and self._incoming.kind=='held')"),
         ('class DirectTracking(FieldTracking):',
          '''from app.v11.field_transition import TransitionGuard
from app.v11.field_tools import FieldTools


class DirectTracking(TransitionGuard, FieldTools, FieldTracking):'''))
    edit('v11/field_input.py',
         ('def eligible(self,active,beat,now):','def eligible(self,active,beat,now,*,matching=False):'),
         ('or f.right.grip or f.right.trigger>=.65):',
          "or f.right.grip or f.right.trigger>=.65 or (getattr(f,'left_trigger',0.) or 0.)>=.65):"),
         ('# The first new *matched* pair must arrive within the existing deadline.',
          '# A newly arrived consecutive heartbeat may bridge one final 20 ms render interval.'),
         ('        if now>=limit or now<active.received_ns:\n            return False\n',''),
         ('        self.deadline=limit','''        if (matching and self.allow_drain and self.pending is None and current!=ref
                and now-current.received<INPUT_NS):
            limit+=20_000_000
        if now>=limit or now<active.received_ns:
            return False
        self.deadline=limit'''),
         ('self.deadline+=PAIR_DRAIN_NS',
          'self.deadline=min(self.last.received,old.received_ns)+PAIR_DEADLINE_NS+PAIR_DRAIN_NS'))
    edit('v11/chase200.py',('        self.last_slot = slot',"""        if getattr(getattr(self,'endpoint',None),'retreating',False):
            budget=min(budget,.018)
        self.last_slot = slot"""))
    edit('schemas/messages.py',
         ('class VRFrame(StrictMessage):','class VRFrame(StrictMessage):\n    left_trigger: float | None = Field(default=0.,strict=True,ge=0,le=1)'),
         ('    spin_enabled: bool','    bidirectional_spin: bool = Field(default=False,strict=True)\n    spin_enabled: bool'),
         ('class RobotStateMessage(StrictMessage):','''class RobotStateMessage(StrictMessage):
    claw_target: float | None = Field(default=None,ge=0,le=1)
    claw_sample_age_ms: float | None = Field(default=None,ge=0)
    claw_hold_on: bool | None = Field(default=None,strict=True)'''),
         ('self.spin!=1 or any(self.relative_sweep)','abs(self.spin)!=1 or any(self.relative_sweep)'))
    edit('control/finite_position_types.py',('spin!=1 or any(sweep)','abs(spin)!=1 or any(sweep)'))
    edit('control/docker_grasp_session.py',
         ('intent.spin != 1 or intent.sweep','abs(intent.spin) != 1 or intent.sweep'),
         ('initial.spin == 1','abs(initial.spin) == 1'),
         ('delta >= .001 if wrist','delta * current.spin >= .001 if wrist'),
         ('timing["tool_spin"] = wrist','timing["tool_spin"] = wrist\n                            timing["tool_spin_direction"] = current.spin'),
         ('                    maximum = self.tracking_lead(workspace, aim, sample.actual_tcp.p)',"""                    if sweep and not wrist and hasattr(self,'defer_transfer') and self.defer_transfer(sample):
                        if blocks is not None:
                            blocks['mixed_transfer_pending']+=1
                        self.reason='mixed_transfer_pending'
                        await asyncio.sleep(.005)
                        continue
                    if self.reason=='mixed_transfer_pending':
                        self.reason=None
                    maximum = self.tracking_lead(workspace, aim, sample.actual_tcp.p)"""),
         ('                            target_joints = joints',"""                            target_joints = joints
                            if sweep and not wrist and hasattr(self,'defer_transfer'):
                                self._transition_goal=tuple(joints) if self.aim_kind in ('spatial','slide') else None"""))
    edit('control/real_arm_sweep.py',
         ('or abs(workspace.heading(start.actual_tcp.p)) > math.radians(5)):',
          "or (not getattr(self,'validated_field_turn',False) and abs(workspace.heading(start.actual_tcp.p)) > math.radians(5))):"))
    edit('control/robot_control.py',
         ("        status_message = getattr(self.target_strategy, 'status_message', None)",
          "        from app.v11.field_transition import claw_readout\n        status_message = getattr(self.target_strategy, 'status_message', None)"),
         ('"finite_position": self._position_status_message(),','"finite_position": self._position_status_message(),\n                **claw_readout(self.backend,server_mono_ns),'),
         ("            spin_enabled=getattr(self.backend,'position_spin_enabled',False),",
          """            spin_enabled=getattr(self.backend,'position_spin_enabled',False),
            bidirectional_spin=bool(getattr(self.backend,'position_real_grasp_controls',False)
                and getattr(self.backend,'position_real_continuous_sweep',False)
                and getattr(self.backend,'position_spin_enabled',False)),"""),
         ('and not received.frame.right.grip and received.frame.right.trigger<.65)',"""and not received.frame.right.grip and received.frame.right.trigger<.2
                    and received.frame.left_trigger is not None and received.frame.left_trigger<.2)"""))
    edit('robots/lebai_adapter.py',
         ('            self._claw_feedback_request_id = None','''            self._claw_feedback_request_id = None
            self._rc_claw_pending=False
            self._rc_claw_ack=None'''),
         ('self._claw_feedback_request_id = request_id','''self._claw_feedback_request_id = request_id
                self._rc_claw_pending=True
                self._rc_claw_ack=None'''),
         ("                    revoked=revoked, entered=lambda: sdk_entered)\n            except TimeoutError:\n                call = self._motion_calls.last.get('set_claw', {})",
          """                    revoked=revoked, entered=lambda: sdk_entered)
                if sdk_entered:
                    self._rc_claw_ack=(request_id,self._gripper_from_amplitude(amplitude))
                    self._rc_claw_pending=False
            except TimeoutError:
                call = self._motion_calls.last.get('set_claw', {})"""))
    ui=ROOT/'web/.tmp/v11-rc1-ui'
    bundle=(ui/'assets'/UI).read_bytes()
    entry=(stage/'web/dist/index.html').read_bytes().replace(base.UI_SCRIPT.encode(),UI.encode())
    if (sha256(bundle).hexdigest()!=UI_HASH or entry!=(ui/'index.html').read_bytes()
            or (stage/'web/dist/assets/index-D7TEJCFD.css').read_bytes()!=(ui/'assets/index-D7TEJCFD.css').read_bytes()):
        raise ValueError('rc_web_identity')
    old='web/dist/assets/'+base.UI_SCRIPT
    (stage/old).rename(stage/'web/dist/assets'/UI)
    del manifest[old]
    store('web/dist/assets/'+UI,bundle)
    store('web/dist/index.html',entry)
    (stage/'docs/ar60-release.json').write_text(json.dumps(manifest,sort_keys=True,indent=2),encoding='utf8')
    if check(stage,True)[1] or release_id(manifest)==BASE:
        raise ValueError('invalid_rc_package')
    return stage


if __name__=='__main__':
    path=build(ROOT/'web/.tmp')
    print(json.dumps(dict(package=path.relative_to(ROOT).as_posix(),release=release_id(manifest_for(path)),
                          approved=False,sdk_loaded='lebai_sdk' in sys.modules)))
