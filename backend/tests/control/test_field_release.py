"""V1.1 release contract, no controller construction."""
import math

import pytest

from candidates.field_session import FieldGlideSession
from candidates.field_glide import ReleasePlanner
from candidates.chase200 import SLOT
from app.commissioning.finite_position_site import MdhPositionModel
from app.control.docker_grasp_session import ArmSweepWorkspace
from app.control.real_arm_sweep import SiteArmSweepWorkspace
from app.digital_twin.docker_runtime import docker_settings


def ready():
    settings=docker_settings(fixed_grasp_vr=True).lebai
    model=MdhPositionModel.from_settings(settings)
    q=tuple(settings.teleop_ready_q)
    center,o=model.forward(q)
    box=ArmSweepWorkspace(center)
    w=SiteArmSweepWorkspace(center,0.,box.lower,box.upper)
    plan=FieldGlideSession.planner_class(settings,model,w,o,acceleration=9.)
    return plan,q,center,math.hypot(*center[:2])


@pytest.mark.parametrize('sign',[-1,1])
def test_release_uses_full_arc_and_checks_both_origins(sign):
    plan,q,p,r=ready()
    assert isinstance(plan,ReleasePlanner)
    assert plan.j1_limit_rad==.50 and SLOT==.100
    def moved(angle):
        return (q[0]+sign*angle,*q[1:])
    for i in range(32):
        plan.observe(i*.020,p,(sign*.05*i,0.,0.))
    rate=(sign*.46/r,0.,0.,0.,0.,0.)
    cmd=plan.plan(.62,.61,q,q,rate)
    assert cmd and cmd.joints[1:]==q[1:]
    assert sign*(cmd.joints[0]-q[0])==pytest.approx(.2/r)
    assert not plan.extended_arc(q,q,moved(.201/r))
    assert not plan.extended_arc(q,moved(-.03),moved(.48))
    assert not plan.extended_arc(q,q,moved(.501))
    plan.release()
    assert plan.plan(.8,.79,q,q,rate) is None


@pytest.mark.parametrize('sign',[-1,1])
def test_angular_limit_is_enforced_even_when_both_arcs_fit_inside_200mm(sign):
    plan,q,_,_=ready()
    start=(q[0],q[1]-.08,q[2],q[3]+.08,*q[4:])
    radius=math.hypot(*plan._xyz(start)[:2])
    assert radius*.501<.200
    def rotated(delta):
        return (start[0]+sign*delta,*start[1:])
    assert plan.extended_arc(start,start,rotated(.50))
    assert not plan.extended_arc(start,start,rotated(.501))
    assert not plan.extended_arc(start,rotated(-.001),rotated(.50))


def test_high_speed_trim_cannot_dip_below_cruise_or_reopen_short_goals():
    plan,q,p,r=ready()
    plan.goal=p
    for v in (.1,.51,.535,.570,.60,.73,.85,1.1):
        budgets=[i/1000 for i in range(14,201)]
        values=[plan.sweep_horizon(b,.65,v,True) for b in budgets]
        assert all(min(b,.160)<=x<=b for x,b in zip(values,budgets))
        assert all(x<=y+1e-10 for x,y in zip(values,values[1:]))
    assert plan.sweep_horizon(.2,.70,.46,True)==.2
    assert plan.sweep_horizon(.16,.60,.58,False)==.16
    assert plan.sweep_horizon(.018,.14,-.57,False)==.018
    assert plan.sweep_horizon(.060,.16,.59,False)==.060
    # A high-speed hand stop must not shorten through 160 mm and
    # then extend the next endpoint again solely because the arm slowed.
    leads=[plan.sweep_horizon(b,.60,v,held) for b,v,held in
           ((.200,.48,True),(.199,.521,True),(.167,.576,True),
            (.160,.579,False),(.160,.513,False))]
    assert all(a>=b for a,b in zip(leads,leads[1:]))
    assert leads[-2:]==[.16,.16]
