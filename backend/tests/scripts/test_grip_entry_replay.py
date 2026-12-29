"""Characterize the archived field dispatch race. No SDK or motion calls."""
import asyncio
import os

import pytest
from tests.control.test_field_grip_sync import Drive


def test_replay_does_not_infer_grip_continuity_after_missing_pairs():
    from scripts.replay_v11_field import continuous_prefixes
    def row(seq,time,offset):
        return dict(generation=1,input_seq=seq,received_ns=time,
                    event='held' if offset is not None else 'release',
                    relative_sweep=(offset,0.,0.) if offset is not None else None)
    hands=[row(1,10,0.),row(2,20,.02),row(3,120,.05),row(4,140,.06),
           row(5,160,None),row(6,200,0.),row(8,230,.08),row(9,250,.09)]
    assert [r['input_seq'] for r in continuous_prefixes(hands,100)]==[1,2,5,6]

if os.environ.get('FIELD_TEST_PACKAGE'):
    from app.v11 import field_session
else:
    from candidates import field_session


@pytest.mark.asyncio
@pytest.mark.parametrize('arrival', ['unchanged','continued','reversed','released'])
async def test_mixed_solve_delivery_order(monkeypatch, arrival):
    """Compare visible input when the geometry returns, before any SDK lock.

    A result here is NOT a prediction that the final native write would pass.
    """
    cls = getattr(field_session, 'DirectFieldSession', field_session.FieldGlideSession)
    drive = Drive(cls)
    s = drive.s
    s._arc = False
    s.aim_kind = 'spatial'
    drive.sample.captured_ns = drive.c.now_ns()
    planned = s.gate.latest
    goal = drive.w.advance(drive.p, (0.,)*3, (.03,.001,0.))
    mock_geometry = (drive.sample.actual_tcp, tuple(drive.sample.actual_q))
    monkeypatch.setattr(s, 'next_command_at_slot', lambda *a: mock_geometry)
    initial = planned.sweep[0]
    change = {'unchanged': 0., 'continued': .001, 'reversed': -.001}
    def deliver():
        drive.packet(15, None if arrival=='released' else initial+change[arrival])
    # The next paired input is ready on the control loop as the solve begins.
    asyncio.get_running_loop().call_soon(deliver)
    args = (drive.w,goal,None,drive.sample,drive.c.now_ns())
    if hasattr(s,'plan_at_slot'):
        result = await s.plan_at_slot(*args)
        assert s.gate.latest.seq > planned.seq
        if arrival=='released':
            assert result is None
        else:
            assert result == mock_geometry
    else:
        result = s.next_command_at_slot(*args)
        assert result == mock_geometry and s.gate.latest is planned
        assert s._motion_intent_current(planned)
    await asyncio.sleep(0)
    assert s.gate.latest.seq > planned.seq
    assert s._motion_intent_current(planned) == (arrival=='unchanged')
    if arrival!='released':
        assert s._motion_intent_current(s.gate.latest)
    assert not s.steps
