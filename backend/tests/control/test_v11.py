"""V1.1 isolated Docker conformance checks, never import a client factory."""
from types import SimpleNamespace as NS
import math
import numpy as np
import pytest


def test_taper_only_changes_last_part_after_fast_catchup():
    from candidates.v11_motion import terminal_limit, still_current
    assert terminal_limit(.2,.65,.56)==.2
    assert terminal_limit(.018,.30,-.40)==.018
    assert terminal_limit(.14,.33,.50)<.14
    assert terminal_limit(.018,.020,.01)==.018
    assert still_current((.4,0,0),(.42,0,0),(.34,0,0),.4)
    assert not still_current((.4,0,0),(.36,0,0),(.34,0,0),.4)


def test_retire_only_clean_confirmed_old_stop():
    from candidates.v11_exit import refresh_required
    old=NS(confirmed=True,unresolved=False,closed=False,stable_anchor=NS(captured_ns=10))
    a=NS(_clock=lambda:102_000_000_010,_stop_transaction=old,_latched_fault=None,
         _motion_calls=NS(unknown_methods=set(),tasks=set()),_snapshot_calls=NS(unknown_methods=set()),
         _motion_accepted=False,_motion_write_stop_required=False,_gripper_active=False,
         position_busy=False,_pump=NS(has_pending=False))
    assert refresh_required(a)
    for key in ('unresolved','closed'):
        setattr(old,key,True)
        assert not refresh_required(a)
        setattr(old,key,False)
    for owner in (a._motion_calls,a._snapshot_calls):
        owner.unknown_methods.add("unknown")
        assert not refresh_required(a)
        owner.unknown_methods.clear()
    a._motion_accepted=True
    assert not refresh_required(a)
    a._motion_accepted=False
    old.confirmed=False
    assert not refresh_required(a)


def test_transition_is_previewed_and_revalidated_at_confirm():
    from candidates.v11 import Confirmation
    x=Confirmation()
    q=(0.,)*6
    assert not x.accept('top',q,100)
    x.preview('top',q,100)
    assert not x.accept('top',(.1,)+q[1:],200)
    assert not x.accept('top',q,300)
    x.preview('top',q,400)
    assert x.accept('top',q,500)
    assert not x.accept('top',q,600)
    x.preview('top',q,700)
    assert not x.accept('top',q,40_000_000_700)
    x.preview('top',q,100,.020)
    assert not x.accept('top',q,200,.030)


def test_top_at_yaw_and_real_tool_math_kept_out_of_transport():
    from candidates.v11 import transition
    from app.commissioning.finite_position_site import MdhPositionModel
    from app.control.docker_grasp_session import ArmSweepWorkspace,grasp_orientations
    from app.digital_twin.docker_runtime import docker_settings
    from candidates.chase200 import SpatialChase
    settings=docker_settings(fixed_grasp_vr=True).lebai
    model=MdhPositionModel.from_settings(settings)
    q=np.array(settings.teleop_ready_q)
    p,o=model.forward(q)
    side,top=grasp_orientations(o)
    w=ArmSweepWorkspace(p)
    top_w=ArmSweepWorkspace(p,top=True)
    ik=SpatialChase(settings,model,w,side,profile="glide").ik
    q[0]=.55
    goal=transition(model,ik,w,top_w,top,q)
    assert goal and goal.withdrawal_m<.001
    p2,o2=model.forward(goal.turn[-1])
    assert math.dist(p2,model.forward(q)[0])<.001
    assert top_w.contains_feedback(p2)
    # The outermost side point cannot be used as a down-grasp start.
    q2=ik.inverse(type_pose(w.point(.55,w.outer,p[2]),model.forward(q)[1]),q,local_limit=.8)
    route=transition(model,ik,w,top_w,top,q2)
    assert route and route.withdrawal_m>=.019


def type_pose(p,o):
    from app.schemas.messages import Pose
    return Pose(p=p,q=o)


@pytest.mark.parametrize('case',['ok','foreign','unknown','cancel','late','drift','moving'])
def test_refresh_requires_a_complete_new_rest_window(case):
    import asyncio
    from candidates.v11_exit import refresh_rest,refresh_required
    from app.robots.lebai_adapter import BackendCommandError
    t=[102_000_000_000]
    old=NS(confirmed=True,unresolved=False,closed=False,stable_anchor=NS(captured_ns=0,raw_running_motion=8))
    a=NS(_clock=lambda:t[0],_stop_transaction=old,_latched_fault=None,
         _motion_calls=NS(unknown_methods=set(),tasks=set()),_snapshot_calls=NS(unknown_methods=set()),
         _motion_accepted=False,_motion_write_stop_required=False,_gripper_active=False,
         position_busy=False,_pump=NS(has_pending=False,invalidate=lambda:None),_stop_verification_ns=2_000_000_000,
         _reset_pvat_history=lambda:None)
    diagnostics={'samples':[],'rpc_calls':[]}
    async def read(**kwargs):
        assert kwargs['read_purpose']=='stop_verification'
        if case=='cancel':raise asyncio.CancelledError
        if case=='late':t[0]+=2_000_000_000
        if case=='unknown':a._snapshot_calls.unknown_methods.add('get_motion_state')
        return NS(captured_ns=t[0],robot_state=NS(value='IDLE'),raw_robot_state="IDLE",estop=None,running_motion=None,
                  raw_running_motion=9 if case=='foreign' else 8,
                  actual_tcp=type_pose([0,0,0],[0,0,0,1]),actual_qd=(.2 if case=='moving' else 0.,)*6,
                  target_qd=(0.,)*6,actual_q=(.1 if case=='drift' and diagnostics['samples'] else 0.,)*6)
    async def tick(_):t[0]+=100_000_000
    async def fail(**kwargs):a._latched_fault='stop_unverified'
    a._read_snapshot=read
    a._wait_for_next_stop_sample=tick
    a._fail_unverified_stop=fail
    assert refresh_required(a)
    if case=='ok':
        asyncio.run(refresh_rest(a,diagnostics))
        assert old.confirmed and len(diagnostics['samples'])==4
        assert old.stable_anchor.captured_ns==102_000_000_000
    else:
        with pytest.raises((BackendCommandError,asyncio.CancelledError)):
            asyncio.run(refresh_rest(a,diagnostics))
        assert not old.confirmed and a._latched_fault=='stop_unverified'
    assert not diagnostics['rpc_calls'] and not refresh_required(a)
