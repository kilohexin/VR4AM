import pytest
from pydantic import ValidationError
from app.api.teleop_ws import _parse_message


def message(**kwargs):
    return dict(v=1,type='finite_position_input',session_id='web',generation=1,seq=1,
        kind='held',vector=[1.,0.,0.],**kwargs)


def test_ar60_frame_gap_separates_client_interval_from_arrival_without_replaying():
    from types import SimpleNamespace as NS
    from app.api.teleop_ws import _publish_headset_frame
    from app.control.robot_control import LatestVRFrame
    events = []
    control = NS(backend=NS(ar60_enabled=True),
                 recorder=NS(try_write_event=lambda event, now: events.append(event) is None))
    latest = LatestVRFrame()
    def send(seq, timestamp, received, session='quest-one'):
        frame = _parse_message(dict(v=1, type='vr_frame', session_id=session, seq=seq,
            client_mono_ms=timestamp, tracking_valid=True, visibility='visible',
            right=dict(p=[0,0,0], q=[0,0,0,1], grip=False, trigger=0)))
        _publish_headset_frame(control, latest, frame, received*1_000_000)
    send(1, 1000, 0)
    send(2, 1020, 20)
    send(2, 1020, 121)  # duplicate cannot refresh the lease
    assert latest.snapshot().received_ns == 20_000_000
    send(3, 1040, 140)
    send(4, 1150, 250)
    send(1, 0, 450, 'quest-two')
    control.backend.ar60_enabled = False
    send(2, 120, 570, 'quest-two')
    assert [(e['previous_seq'], e['sequence'], e['arrival_gap_ms'], e['client_gap_ms'],
             e['delivery_excess_ms']) for e in events] == [(2,3,120,20,100), (3,4,110,110,0)]


def test_new_position_input_parses_without_reinterpreting_stop():
    parsed=_parse_message(message())
    assert parsed.type=='finite_position_input' and parsed.vector==(1.,0.,0.)
    assert _parse_message(dict(v=1,type='disarm',request_id='stop')).type=='disarm'

def test_full_pose_wire_is_separate_from_direction_and_release():
    row=message(hand_pose={'p':[.1,.2,.3],'q':[0,0,0,1]});row['vector']=[0,0,0]
    parsed=_parse_message(row)
    from app.control.finite_position_types import PositionIntent
    i=PositionIntent(parsed.session_id,1,1,1000,parsed.kind,parsed.vector,hand_pose=parsed.hand_pose)
    assert i.kind=='held' and i.hand_pose.p==(.1,.2,.3)
    for change in ({'vector':[1,0,0]},{'pitch':1},{'spin':1},{'kind':'release'}):
        with pytest.raises((ValueError,ValidationError)):_parse_message({**row,**change})

async def test_pose_wire_cannot_enable_fake_or_physical_executor():
    from app.control.robot_control import RobotControl,LatestVRFrame
    from app.recording.noop import NoopRecorder
    from app.schemas.messages import TeleopMode
    from tests.robots.test_finite_position_adapter import prepared
    a,c,clock,_=await prepared()
    control=RobotControl(backend=a,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder())
    try:
        control.machine.mode=TeleopMode.ARMED;control._install_position_session()
        row=message(hand_pose={'p':[0,0,0],'q':[0,0,0,1]});row['vector']=[0,0,0]
        row['generation']=control.control_generation
        a.position_pose_follow_vr=True
        with pytest.raises(ValueError,match='pose_follow_not_enabled'):
            control.accept_position_input(_parse_message(row),clock.now_ns())
        assert not c.write_calls
    finally:await control.stop();await a.disconnect()


@pytest.mark.parametrize('field',['pitch','spin'])
def test_optional_rotation_keeps_old_input_and_validates_release(field):
    assert getattr(_parse_message(message()),field)==0.
    row=message(**{field:1.});row['vector']=[0.,0.,0.]
    assert getattr(_parse_message(row),field)==1.
    for bad in (True,float('nan'),2.,'1'):
        row[field]=bad
        with pytest.raises((ValueError,ValidationError)):_parse_message(row)
    row.update({field:1.,'kind':'release'})
    with pytest.raises((ValueError,ValidationError)):_parse_message(row)


async def test_pitch_capability_is_explicit_and_not_client_selected():
    from app.control.robot_control import RobotControl,LatestVRFrame
    from app.recording.noop import NoopRecorder
    from app.schemas.messages import TeleopMode
    from tests.robots.test_finite_position_adapter import prepared
    a,c,clock,_=await prepared();control=RobotControl(backend=a,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder())
    try:
        control.machine.mode=TeleopMode.ARMED;control._install_position_session()
        assert control._position_status_message().pitch_enabled is True
        row=message(pitch=1.);row.update(generation=control.control_generation,vector=[0.,0.,0.])
        control.accept_position_input(_parse_message(row),clock.now_ns())
        assert control.finite_position_session.gate.latest.pitch==1.
        a.position_pitch_enabled=False
        row['seq']=2
        with pytest.raises(ValueError,match='pitch_not_authorized'):
            control.accept_position_input(_parse_message(row),clock.now_ns())
        assert not c.write_calls
    finally:await control.stop();await a.disconnect()

async def test_spin_requires_backend_capability_even_with_valid_wire_input():
    from app.control.robot_control import RobotControl,LatestVRFrame
    from app.recording.noop import NoopRecorder
    from app.schemas.messages import TeleopMode
    from tests.robots.test_finite_position_adapter import prepared
    a,c,clock,_=await prepared();control=RobotControl(backend=a,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder())
    try:
        control.machine.mode=TeleopMode.ARMED;control._install_position_session()
        row=message(spin=1.);row.update(generation=control.control_generation,vector=[0.,0.,0.])
        assert control._position_status_message().spin_enabled is False
        with pytest.raises(ValueError,match='spin_not_authorized'):
            control.accept_position_input(_parse_message(row),clock.now_ns())
        a.position_spin_enabled=True
        control.accept_position_input(_parse_message(row),clock.now_ns())
        assert control.finite_position_session.gate.latest.spin==1.
        assert not c.write_calls
    finally:await control.stop();await a.disconnect()


@pytest.mark.parametrize('field,value',[('vector',[True,0,0]),('generation',True),
    ('seq',2**53),('vector',[float('nan'),0,0]),('vector',[1,2]),('kind','stop')])
def test_new_input_rejects_unsafe_fields(field,value):
    row=message();row[field]=value
    with pytest.raises((ValueError,ValidationError)):_parse_message(row)


async def test_controller_candidate_requires_prepare_and_exposes_status():
    from app.control.robot_control import RobotControl,LatestVRFrame
    from app.recording.noop import NoopRecorder
    from app.schemas.messages import TeleopMode
    from tests.robots.test_finite_position_adapter import prepared
    a,c,clock,_=await prepared()
    control=RobotControl(backend=a,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder())
    try:
        with pytest.raises(ValueError):control.accept_position_input(_parse_message(message()),clock.now_ns())
        control.machine.mode=TeleopMode.ARMED;control._install_position_session()
        status=control._position_status_message()
        assert status.policy=='finite_position_offline' and status.phase=='ready'
        row=message();row['generation']=control.control_generation
        control.accept_position_input(_parse_message(row),clock.now_ns())
        assert control.finite_position_session.gate.latest.seq==1
        assert [x[0] for x in c.write_calls]==[]
    finally:await control.stop();await a.disconnect()


async def test_disconnect_retires_position_session_without_clearing_fault():
    from app.control.robot_control import RobotControl,LatestVRFrame
    from app.recording.noop import NoopRecorder
    from app.schemas.messages import TeleopMode
    from tests.robots.test_finite_position_adapter import prepared
    a,_,clock,_=await prepared();control=RobotControl(backend=a,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder())
    try:
        control.machine.mode=TeleopMode.ARMED;control._install_position_session()
        await control.on_disconnect()
        assert control.finite_position_session is None
        assert control._position_status_message().phase=='inactive'
    finally:await control.stop();await a.disconnect()


async def test_only_zero_motion_candidate_startup_can_rebase_idle_deadline():
    from app.control.robot_control import RobotControl,LatestVRFrame
    from app.recording.noop import NoopRecorder
    from app.schemas.messages import TeleopMode
    from tests.robots.test_finite_position_adapter import prepared
    a,_,clock,_=await prepared();control=RobotControl(backend=a,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder())
    try:
        control.machine.mode=TeleopMode.READY
        assert control._position_idle_deadline_rebase()
        control.machine.mode=TeleopMode.ACTIVE
        assert not control._position_idle_deadline_rebase()
        control.machine.mode=TeleopMode.READY;a._motion_write_stop_required=True
        assert not control._position_idle_deadline_rebase()
        a._motion_write_stop_required=False;control._stop_unverified=True
        assert not control._position_idle_deadline_rebase()
    finally:await control.stop();await a.disconnect()


async def test_finite_session_uses_its_input_watchdog_not_stream_catchup_deadline(monkeypatch):
    from app.control.robot_control import RobotControl,LatestVRFrame
    from app.recording.noop import NoopRecorder
    from app.schemas.messages import TeleopMode
    from tests.robots.test_finite_position_adapter import prepared
    a,_,clock,_=await prepared();control=RobotControl(backend=a,latest=LatestVRFrame(),clock=clock,recorder=NoopRecorder())
    control.machine.mode=TeleopMode.ARMED;control._install_position_session();control.machine.mode=TeleopMode.ACTIVE
    count=0
    async def tick():
        nonlocal count
        count+=1
        if count==1:await clock.sleep(.1)
        if count==3:control._running=False
    monkeypatch.setattr(control,'tick',tick);control._running=True
    try:
        await control.run()
        assert control._fault is None and count==3
    finally:await control.stop();await a.disconnect()


@pytest.mark.parametrize('visible,tracked',[(False,True),(True,False)])
async def test_hidden_or_untracked_frame_revokes_finite_authority(visible,tracked):
    from app.control.robot_control import RobotControl,LatestVRFrame
    from app.recording.noop import NoopRecorder
    from app.schemas.messages import TeleopMode,VRFrame
    from tests.robots.test_finite_position_adapter import prepared
    a,c,clock,_=await prepared();latest=LatestVRFrame()
    control=RobotControl(backend=a,latest=latest,clock=clock,recorder=NoopRecorder())
    try:
        control.machine.mode=TeleopMode.ARMED;control._install_position_session()
        latest.publish(VRFrame(v=1,type='vr_frame',session_id='desktop',seq=1,client_mono_ms=1,
            tracking_valid=tracked,visibility='visible' if visible else 'hidden',
            right=dict(p=[0,0,0],q=[0,0,0,1],grip=False,trigger=0)),clock.now_ns())
        with pytest.raises(ValueError,match='position_input_unavailable'):
            control.finite_position_session.authorize()
        assert c.write_calls==[]
    finally:await control.stop();await a.disconnect()
