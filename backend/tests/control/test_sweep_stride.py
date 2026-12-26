import pytest
from candidates.sweep_stride import stride
from candidates.chase_trials import scenarios,profiles_for


def test_stride_same_input_and_no_past_due_catchup():
    assert scenarios('stride')==scenarios('near')
    assert profiles_for('stride')==('field','stride')
    assert stride(.087,.252,.069,.036,.1,.1)==pytest.approx(.093)
    assert stride(.087,.252,.069,.036,.1,.20)==.087
    assert stride(.087,.252,.069,-.036,.1,.1)==.087
    assert stride(.087,.252,-.069,.036,.1,.1)==.087
    assert stride(.20,.60,.10,.04,.1,.1)==.20
    assert stride(.04,.07,.01,.04,.1,.1)==.04
    assert stride(.08,.18,.05,.025,.1,.12)==pytest.approx(.08)
    assert .050<stride(.08,.18,.05,.01,.1,.1)<.08


@pytest.mark.parametrize("sign",[-1,1])
def test_j1_increment_and_arc_length_are_separate_limits(monkeypatch,sign):
    import math
    from app.commissioning.finite_position_site import MdhPositionModel
    from app.control.docker_grasp_session import ArmSweepWorkspace
    from app.control.real_arm_sweep import SiteArmSweepWorkspace
    from app.digital_twin.docker_runtime import docker_settings
    from candidates import field_glide
    settings=docker_settings(fixed_grasp_vr=True).lebai
    model=MdhPositionModel.from_settings(settings)
    q=tuple(settings.teleop_ready_q)
    center,o=model.forward(q)
    radius=math.hypot(*center[:2])
    box=ArmSweepWorkspace(center)
    w=SiteArmSweepWorkspace(center,0.,box.lower,box.upper)
    plan=field_glide.FieldPlanner(settings,model,w,o,acceleration=9.)
    def turn(delta):
        return (q[0]+sign*delta,*q[1:])
    assert field_glide.SITE_J1_CAP==.31
    assert plan.extended_arc(q,q,turn(.31))
    assert not plan.extended_arc(q,turn(-.02),turn(.30))
    assert not plan.extended_arc(q,q,turn(.200/radius))
    # Geometry probe only, never uses a client or changes the installed cap.
    monkeypatch.setattr(field_glide,'SITE_J1_CAP',.50)
    assert plan.extended_arc(q,q,turn(.200/radius))
    assert not plan.extended_arc(q,q,turn(.201/radius))


def test_stride_reverse_or_release_forgets_both_endpoints(monkeypatch):
    from candidates.field_glide import FieldPlanner
    from candidates.sweep_stride import StridePlanner
    monkeypatch.setattr(FieldPlanner,'release',lambda self: None)
    monkeypatch.setattr(FieldPlanner,'plan',lambda *args,**kw: None)
    planner=StridePlanner.__new__(StridePlanner)
    planner.release()
    planner.acknowledge(.1,.2)
    planner.acknowledge(.2,.3)
    planner.acknowledge(.3,.4)
    assert planner.accepted==[(.2,.3),(.3,.4)]
    planner.turn_pending=True
    planner.plan(.4,.39,(),(),())
    assert planner.accepted==[]
    planner.acknowledge(.4,.1)
    planner.release()
    assert planner.accepted==[]


def test_discarded_idle_feedback_requires_three_fresh_samples(monkeypatch):
    import asyncio
    from candidates import docker_chase200 as runner
    reads=iter([.01,.01,.11,.01,.01,.01])
    count=[]
    class Client:
        async def get_robot_state(self):
            return 'IDLE'
    async def feedback(client,*,observe_late):
        dt=next(reads)
        count.append(dt)
        return 0.,dt,[0.]*6,None,[0.]*6,(0.,0.,0.),0.
    monkeypatch.setattr(runner,'read',feedback)
    row={'series':'stride'}
    asyncio.run(runner.wait_fresh_idle(Client(),row))
    assert len(count)==6 and row['discarded_idle_reads']==[.11]
