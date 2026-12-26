import math
import pytest
from candidates import field_glide
from candidates.chase_trials import profiles_for, scenarios
from candidates.sweep_ramp import ramp_lead, planner_class


def test_same_waveforms_independent_factors():
    assert scenarios('ramp')==scenarios('near')
    assert profiles_for('ramp')==('field','ramp','cap50')
    assert planner_class('field') is field_glide.FieldPlanner
    assert planner_class('ramp').extended_arc is field_glide.FieldPlanner.extended_arc
    with pytest.raises(ValueError):
        planner_class("combined")


def test_monotone_ramp_no_boost_at_launch_reverse_or_cruise():
    leads=[ramp_lead(.060,mm/1000,.31) for mm in range(120,181)]
    assert all(a<=b<=a+.0004 for a,b in zip(leads,leads[1:]))
    assert leads[0]==.060 and .070<leads[-1]<.075
    for gap in (.085,.120,.25,.56):
        assert ramp_lead(.060,gap,.4)==.060
    assert ramp_lead(.060,.170,-.4)==.060
    assert ramp_lead(.060,.170,.04)==.060
    assert ramp_lead(.2,.700,.52)==.2


@pytest.mark.parametrize('sign',[-1,1])
def test_large_cap_isolated_and_still_enforces_arc(sign):
    from app.commissioning.finite_position_site import MdhPositionModel
    from app.control.docker_grasp_session import ArmSweepWorkspace
    from app.control.real_arm_sweep import SiteArmSweepWorkspace
    from app.digital_twin.docker_runtime import docker_settings
    settings=docker_settings(fixed_grasp_vr=True).lebai
    model=MdhPositionModel.from_settings(settings)
    q=tuple(settings.teleop_ready_q)
    center,o=model.forward(q)
    radius=math.hypot(*center[:2])
    box=ArmSweepWorkspace(center)
    w=SiteArmSweepWorkspace(center,0.,box.lower,box.upper)
    for mode in ('field','cap50','ramp','field'):
        planner=planner_class(mode)(settings,model,w,o,acceleration=9.)
        def end(d):
            return (q[0]+sign*d/radius,*q[1:])
        assert bool(planner.extended_arc(q,q,end(.20)))==(mode=='cap50')
        assert not planner.extended_arc(q,q,end(.201))
        assert not planner.extended_arc(q,end(-.012),end(.195))
        assert field_glide.SITE_J1_CAP==.31


def test_measure_actual_arc_from_both_starts_not_requested_budget():
    from candidates.ramp_report import steps
    row=dict(profile='cap50',j1_cap=.50,radius=.4,
             writes=[[.14,.47,0.,.7,1,.2,.186]],
             plans=[[.12,2.,dict(joints=[.47],gap=.7,lead=.2)]],
             decisions=[dict(actual=[0.],prior=[.02])])
    assert list(steps(row))[0]==pytest.approx((.47,.45,0.))
    row['decisions'][0]['prior']=[-.04]
    with pytest.raises(ValueError,match='excess_travel'):
        list(steps(row))


@pytest.mark.parametrize('sign',[-1,1])
def test_shoulder_duration_and_rebound(sign):
    from candidates.ramp_report import shoulder
    row=dict(radius=.4,scenario=dict(sign=sign,start_yaw=-sign,span=2),
             samples=[(t,sign*(1-gap/.4),sign*v/.4) for t,gap,v in
                      [(0,.190,.3),(.1,.170,.2),(.2,.150,.1),(.3,.130,.15),(.4,.110,.15)]])
    assert shoulder(row)==pytest.approx((300,50,100))


def test_extra_variation_excludes_monotone_slowdown():
    from candidates.ramp_report import extra_variation
    row=dict(radius=.4,scenario=dict(sign=1,start_yaw=0,span=1),
             samples=[[i*.05,i*.05,1-i*.03] for i in range(21)])
    assert extra_variation(row)==pytest.approx(0)
    row['samples'][10][2]=.3
    assert extra_variation(row)>0


def test_release_distance_uses_last_command_not_latest_servo_point():
    from candidates.ramp_report import outstanding_at_release
    row=dict(radius=.4,release=.8,writes=[[.6,.1],[.75,.5]],
             samples=[(.7,.2),(.9,.4),(1.,.5)])
    assert outstanding_at_release(row)==(round(800*math.sin(.1),2),0.)
    row['writes'].append([.8,.6])
    with pytest.raises(ValueError,match='post_release_target'):
        outstanding_at_release(row)
