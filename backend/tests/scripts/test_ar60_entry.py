"""Offline AR60 admission and identity tests."""
import json
from pathlib import Path
import pytest
from scripts import run_ar60_smooth as ar
from scripts import run_finite_position_web as web


@pytest.fixture
def inputs(tmp_path, monkeypatch):
    """Exercise the real preview parser and app without a private survey or SDK."""
    from tests.control.test_ar60 import rig
    import shutil
    mock, *_ = rig()
    assets = tmp_path / 'web/dist'
    assets.mkdir(parents=True)
    (assets/'index.html').write_text('offline', encoding='utf8')
    (tmp_path/'scripts').mkdir()
    shutil.copyfile(ar.ROOT/'scripts/run_ar60_smooth.py',tmp_path/'scripts/run_ar60_smooth.py')
    monkeypatch.setattr(web, 'ROOT', tmp_path)
    report = tmp_path/'survey.json'
    grant = tmp_path/'admission.json'
    report.write_text(json.dumps({'completed_utc':'2000-01-01T00:00:01Z'}),encoding='utf8')
    grant.write_text(json.dumps({'started_utc':'2000-01-01T00:00:00Z','scope':{}}),encoding='utf8')
    def plan(config, survey, ready, output, **opts):
        return dict(settings=mock.adapter.settings,model=mock.adapter.position_model,
                    output=output,reference_survey=report,reference_admission=grant,
                    input_hashes={},authorization_expires_utc=None,
                    runtime_hashes={f.relative_to(ar.ROOT).as_posix():web.single.sha(f)
                                    for f in (ar.ROOT/'backend/app').rglob('*.py')})
    monkeypatch.setattr(web.single,'prepare',plan)
    return ['--config','unused','--reference-survey',str(report),'--ready-pose','unused',
            '--output',str(tmp_path/'unused')]


def test_dry_profile_is_bound_and_not_accepted_for_execution(capsys,monkeypatch,inputs):
    monkeypatch.setattr(web.single,'load_sdk',lambda:pytest.fail('SDK load'))
    assert ar.main(inputs)==0
    row=json.loads(capsys.readouterr().out)
    assert len(row['ar60_release_id']) == 64
    from scripts.check_ar60_release import release_id
    public = {**row['runtime_hashes'], 'web/dist/index.html':next(iter(row['web_hashes'].values()))}
    assert row['ar60_release_id'] == release_id(public)
    assert row['ar60_release_id'] != release_id({**public, 'web/dist/index.html':'0'*64})
    assert row['ar60_release_id'] != release_id({**public, 'scripts/run_ar60_smooth.py':'0'*64})
    assert row['motion_authorized'] is False and row['max_connections']==1
    assert row['side_lead_mm']==60 and row['fine_side_lead_mm']==18 and row['translation_lead_mm']==60 and row['fine_translation_lead_mm']==14
    assert row['continuous_sweep'] and row['prepare_path_confirmation']=='operator_confirms_clearance_on_second_a'
    assert row['grasp_poses']==['side','top'] and 'kinematics_observer' not in row
    assert row['lead_profile']=='ar60-spatial-smooth-v1' and row['plan_period_ms']==100
    assert row['mixed_side_max_mm']==60 and row['smooth_transition']
    assert row['return_monitor_after_receipt_ms']==200
    assert row['input_freshness_ms']==row['feedback_freshness_ms']==100
    assert row['confirmed_stop_regrip_radps']==.02
    assert not row['short_reversal_window'] and not row['experimental_handoff']
    assert 'backend/app/control/ar60_smooth.py' in row['runtime_hashes']
    assert row['dynamic_60_survey_current'] is False
    assert 'backend/app/control/ar60.py' in row['runtime_hashes'] and 'scripts/run_ar60_smooth.py' in row['runtime_hashes']
    assert len(row['web_hashes'])==1 and not Path(row['output']).exists()
    with pytest.raises(ValueError,match='new_ar60_readonly_required'):
        ar.main(inputs+['--execute'])
    with pytest.raises(SystemExit):
        ar.main(inputs+['--record-kinematics'])

def test_offline_web_factory_no_native_connection(monkeypatch,inputs):
    from app.control.ar60_smooth import SmoothSweepSession as RealSweep60Session
    from app.schemas.messages import TeleopMode
    from app.control.robot_control import RobotControl
    from scripts.real_robot_finite_position import prepare
    args=web.parser().parse_args(inputs)
    p=prepare(args.config,args.reference_survey,args.ready_pose,args.output,continuous_sweep=True,arrival_policy='coarse_grasp')
    p.update(ar60=True,arm_sweep=True,continuous_sweep=True,allow_vr=True,grasp_controls=True,operator_confirmed_return=True)
    from fastapi.testclient import TestClient
    from dataclasses import asdict
    from tests.robots.fake_lebai import FakeLebaiClient
    from app.robots.lebai_codec import pose_to_lebai
    from app.schemas.messages import Pose
    from app import main
    from app.recording.noop import NoopRecorder
    monkeypatch.setattr(main,'build_recorder',lambda *a,**kw:NoopRecorder())
    cfg=p['settings']
    fake=FakeLebaiClient.idle(q=list(cfg.teleop_ready_q),tcp=asdict(cfg.expected_tcp))
    pos,ori=p['model'].forward(cfg.teleop_ready_q)
    for key in ('actual_tcp_pose','target_tcp_pose'):
        fake.kin_data[key]=pose_to_lebai(Pose(p=pos,q=ori))
    async def forbidden(*args):
        pytest.fail('write during startup')
    fake.towardj=fake.movel=forbidden
    async def factory(ip):return fake
    w=web.WebWindow(lambda:None,arm_sweep=True,continuous_sweep=True,grasp_controls=True)
    p['ar60_release_id']='a'*64
    app=web.create_web_app(p,web.ROOT/'web/dist',w,factory)
    with TestClient(app) as client:
        assert client.get('/').status_code==200
        identity=client.get('/control/identity').json()
        assert identity['ar60_release_id'] == 'a'*64
        assert identity['side_lead_mm']==60 and identity['return_monitor_after_receipt_ms']==200
        assert identity['confirmed_stop_regrip_radps']==.02 and not identity['kinematics_subscription']
        assert client.get('/control/identity').json()['lead_profile']=='ar60-spatial-smooth-v1'
        assert client.get('/control/sweep-settings').status_code==200
        a=app.state.backend
        c=app.state.control
        assert a.ar60_enabled and not fake.write_calls
        from types import SimpleNamespace as NS
        monkeypatch.setattr(a,'bind_position_generation',lambda generation:NS(generation=generation))
        c._install_position_session()
        session=c.finite_position_session
        assert type(session) is RealSweep60Session
        assert (session.sweep_scale,session.sweep_joint_speed,session.sweep_acceleration)==(1.,1.5,5.)
        assert not fake.write_calls
        c.finite_position_session=None

def test_ar60_release_id_rejects_other_builds_without_site_inputs(tmp_path):
    from scripts.check_ar60_release import release_id, require_release
    manifest = {'scripts/run_ar60_smooth.py':'b'*64,'web/dist/index.html':'a'*64,
                'web/scripts/ar60Proxy.mjs':'c'*64}
    (tmp_path/'docs').mkdir()
    (tmp_path/'docs/ar60-release.json').write_text(json.dumps(manifest),encoding='utf8')
    public = {k:v for k,v in manifest.items() if k!='web/scripts/ar60Proxy.mjs'}
    require_release(tmp_path, release_id(public))
    with pytest.raises(ValueError,match='ar60_release_mismatch'):
        require_release(tmp_path, release_id({**public, 'web/dist/index.html':'d'*64}))
