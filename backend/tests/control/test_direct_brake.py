"""Fixed-origin yaw: changes to braking must not affect steady pursuit."""
import asyncio
import math

import pytest

from candidates.direct_brake import TurnBrakeYaw, BrakeYaw
from candidates.docker_direct_compare import DirectYaw
from candidates.docker_fixed_grip import planner, frame
from candidates.fixed_grip import ContinuousGrip


@pytest.mark.parametrize("sign",[-1.,1.])
@pytest.mark.parametrize("speed",[0.,.3,1.,1.5])
def test_uninterrupted_sweep_identical_to_direct(sign,speed):
    plans=[]
    for cls in (DirectYaw,TurnBrakeYaw):
        pl,q=planner(cls)
        p=pl.model.forward(q)[0]
        for t,a in [(0.,0.),(.02,.2),(.04,1.),(.06,1.)]:
            pl.observe(t,p,(sign*a,0.,0.))
        result=pl.plan(.07,.062,q,q,[sign*speed]+[0.]*5)
        assert result and result.distance<=.2
        plans.append(result.joints)
    assert plans[0]==plans[1]


@pytest.mark.parametrize("sign",[-1.,1.])
def test_confirmed_return_shortens_temporary_goal_only(sign):
    pl,q=planner(TurnBrakeYaw)
    p=pl.model.forward(q)[0]
    for t,a in [(0.,0.),(.02,.5),(.04,1.),(.06,.999)]:
        pl.observe(t,p,(sign*a,0.,0.))
    assert not pl.endpoint.retreating
    pl.observe(.08,p,(sign*.8,0.,0.))
    assert pl.endpoint.retreating
    result=pl.plan(.09,.081,q,q,[sign*1.35]+[0.]*5)
    assert result.joints[0]==pytest.approx(sign*1.35**2/18.)
    assert pl.w.heading(pl.goal)==pytest.approx(sign*.8)
    pl.observe(.12,p,(sign*.3,0.,0.))
    pl.observe(.16,p,(-sign*.35,0.,0.))
    assert not pl.endpoint.retreating
    result=pl.plan(.20,.19,q,q,[sign*.7]+[0.]*5)
    assert result.joints[0]==pytest.approx(-sign*.35)
    assert pl.endpoint.origin==pytest.approx(p)


def test_hand_still_after_small_pullback_keeps_endpoint():
    pl,q=planner(TurnBrakeYaw)
    p=pl.model.forward(q)[0]
    for t,a in [(0.,0.),(.02,.5),(.04,1.),(.06,.8),(.08,.8)]:
        pl.observe(t,p,(a,0.,0.))
    assert not pl.endpoint.retreating
    assert pl.w.heading(pl.goal)==pytest.approx(.8)
    assert pl.waypoint(.8,.4,1.2)==.8


def test_experimental_horizon_never_extends_a_goal():
    pl,_=planner(BrakeYaw)
    for d in [-1.,-.07,.07,1.]:
        for v in [-1.5,0.,1.5]:
            value=pl.waypoint(d,.4,v)
            assert abs(value)<=abs(d) and d*value>=0


def test_release_arriving_inside_plan_never_reaches_sdk():
    async def run():
        pl,q=planner(TurnBrakeYaw)
        p=pl.model.forward(q)[0]
        grip=ContinuousGrip(pl)
        grip.input(*frame(0,0,(0.,)*3,0),p)
        grip.input(*frame(1,20,(.3,0.,0.),20),p)
        grip.issued=True
        events=[]
        async def write(_):
            pytest.fail('late motion')
        async def stop():
            events.append('stop')
        async def verify():
            events.append('verified')
        def up():
            grip.release(stop,verify)
            return True
        await grip.dispatch(.02,q,q,[0.]*6,lambda:.025,write,released=up)
        await grip.release(stop,verify)
        assert grip.closed and grip.stop.ready and events==['stop','verified']
    asyncio.run(run())
