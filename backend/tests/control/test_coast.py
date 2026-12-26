"""Full-speed sweeps, phase-aligned release and reversal. No simulator imports."""
import math
import pytest
from candidates.chase_trials import scenarios, input_at, profiles_for


def test_same_approach_path_at_every_event():
    assert profiles_for("coast")==("medium","coast")
    cases=scenarios("coast")
    for sign in (-1,1):
        group=[c for c in cases if c.sign==sign]
        ref,=[c for c in group if c.case=="wide"]
        assert ref.span==2.4 and ref.start_yaw==-sign*1.2
        for c in group:
            if c.case!="turn":
                continue
            release,=[r for r in group if r.case=="peak_release" and r.end==c.onset]
            for i in range(round(c.onset/.02)+1):
                assert input_at(ref,i*.02)==pytest.approx(input_at(c,i*.02))
                assert input_at(ref,i*.02)==input_at(release,i*.02)
            assert sign*(input_at(c,c.onset+.02)[0]-input_at(c,c.onset)[0])<0
    assert len({c.onset for c in cases if c.case=="turn"})>=4


def test_feedback_limits_at_cruise_do_not_kill_full_acceleration():
    from candidates.coast import cruise_lead
    assert cruise_lead(.200,.65,.49,True)==pytest.approx(.200)
    assert .160<=cruise_lead(.200,.65,.600,True)<=.175
    assert cruise_lead(.060,.12,.6,False)==pytest.approx(.060)
    assert cruise_lead(.018,.8,-.50,False)==pytest.approx(.018)
    assert cruise_lead(.160,.7,.55,False)==pytest.approx(.160)
    for i in range(500):
        v=i*.002
        assert .160<=cruise_lead(.2,.61,v,True)<=.200
        assert abs(cruise_lead(.2,.61,v,True)-cruise_lead(.2,.61,v+.002,True))<.003


@pytest.mark.parametrize("sign",[1,-1])
def test_coast_plan_pure_sweep_then_reverse_and_release(sign):
    from app.commissioning.finite_position_site import MdhPositionModel
    from app.control.docker_grasp_session import ArmSweepWorkspace
    from app.digital_twin.docker_runtime import docker_settings
    from candidates.chase200 import SpatialChase
    settings=docker_settings(fixed_grasp_vr=True).lebai
    model=MdhPositionModel.from_settings(settings)
    q=list(settings.teleop_ready_q)
    p,orientation=model.forward(q)
    plan=SpatialChase(settings,model,ArmSweepWorkspace(p),orientation,profile="coast")
    q[0]=-1.20*sign
    start,_=model.forward(q)
    v=[sign*1.5,0,0,0,0,0]
    for i in range(41):
        plan.observe(i*.02,start,(sign*i*.056,0.,0.))
    fast=plan.plan(.8,.8,q,q,v)
    assert .160<=fast.lead<.18 and (fast.joints[0]-q[0])*sign>0
    for i in range(1,6):
        plan.observe(.80+i*.02,start,(sign*(2.24-i*.022),0.,0.))
    rev=plan.plan(.9,.9,q,q,v)
    assert rev.reversing and (rev.joints[0]-q[0])*sign<0 and rev.lead<=.018
    plan.release()
    assert plan.plan(1.,1.,q,q,v) is None


def test_turn_metrics_use_actual_onset_and_feedback_not_prior_half_second():
    from candidates.sweep_results import metrics
    row=dict(complete=True,case="turn",radius=.4,profile="medium",round=1,cap=.2,rebase=True,
             release=1.5,scenario=dict(onset=.8),series="coast",writes=[[.2],[.3]],
             samples=[[i*.01, min(i,90)*.01, 1 if i<91 else -1,0.,0.,0.] for i in range(160)])
    result=metrics(row)
    assert result["reverse_ms"]==110
    assert result["forward_mm"]==40.
