"""Packaged integration test adapter. No field command or SDK client selection."""
from app.control.ar60 import SweepGeometry
from app.control.ar60_smooth import SmoothGeometry
from app.control.real_arm_sweep import SweepHeartbeat, SiteArmSweepWorkspace
from app.control.docker_grasp_session import DockerGraspSession
from candidates.field_session import DirectTracking


class SimulatorTransport(SweepHeartbeat, DockerGraspSession):
    def __init__(self,adapter,binding,*,heartbeat,**kwargs):
        self.heartbeat=heartbeat
        self.short_input_gap=self.boundary_pause=False
        self.headset_session=None
        super().__init__(adapter,binding,**kwargs)
        if not (adapter._docker_test_container and adapter.position_arm_sweep_vr
                and adapter._docker_admission.get('port')==13030):
            raise ValueError('isolated_arm_sweep_required')
        for pose,sector in self.workspaces.items():
            w=SiteArmSweepWorkspace(self.center,0.,sector.lower,sector.upper)
            w.sector=sector
            self.workspaces[pose]=w

    def offer(self,item):
        if item.kind=='held':
            self.headset_session=self._headset()
        super().offer(item)

    def _motion_intent_current(self, planned):
        latest=self.gate.latest
        return latest is not None and latest.sweep==planned.sweep and latest.spin==planned.spin

    def inherit_grasp_after_verified_stop(self,previous,*,boundary=False):
        if not self.adapter.fixed_grasp_stop_confirmed():
            raise ValueError('grasp_recovery_motion_unverified')
        self.tool_roll=previous.tool_roll
        self.grasp_pose=previous.grasp_pose


class DirectDockerSession(DirectTracking, SmoothGeometry, SweepGeometry, SimulatorTransport):
    """Exactly the field planners, with only a simulator writer."""
