import importlib.util
from datetime import datetime,UTC,timedelta
from pathlib import Path
import pytest

SOURCE=Path(__file__).resolve().parents[3]/'scripts/run_finite_position_web.py'


def api():
    assert SOURCE.exists(),'explicit default-preview real web launcher missing'
    spec=importlib.util.spec_from_file_location('web_position_entry',SOURCE)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


def test_no_arguments_cannot_start_real_server():
    m=api()
    with pytest.raises(SystemExit):m.parser().parse_args([])
    assert m.parser().parse_args(['--config','a','--reference-survey','b',
        '--ready-pose','c','--output','d']).execute is False

def test_vr_opt_in_remains_default_off_in_preview_cli():
    m=api();args=['--config','a','--reference-survey','b','--ready-pose','c','--output','d']
    assert m.parser().parse_args(args).allow_vr is False
    assert m.parser().parse_args(args+['--allow-vr']).allow_vr is True


def test_arm_sweep_is_an_explicit_preview_only_selection():
    m=api();args=['--config','a','--reference-survey','b','--ready-pose','c','--output','d']
    assert m.parser().parse_args(args).arm_sweep is False
    selected=m.parser().parse_args(args+['--arm-sweep'])
    assert selected.arm_sweep is True and selected.execute is False


def test_real_grasp_controls_need_their_own_preview_and_write_scope(tmp_path):
    import json
    from tests.robots.real_settings import control_settings
    from app.commissioning.finite_position_site import MdhPositionModel

    m = api()
    web = tmp_path/'web'
    web.mkdir()
    (web/'index.html').write_text('synthetic', encoding='utf8')
    settings = control_settings(ip='192.0.2.10')
    expiry = (datetime.now(UTC)+timedelta(minutes=5)).isoformat()
    p = dict(settings=settings,model=MdhPositionModel.from_settings(settings),input_hashes={},
             runtime_hashes={},authorization_expires_utc=expiry,output=tmp_path/'unused',
             arm_sweep=True,continuous_sweep=True,grasp_controls=True)
    row = m.preview(p,web)
    assert row['max_connections']==1 and 'kinematics_observer' not in row
    assert row['tool_spin_enabled'] and row['progressive_gripper']
    assert row['grasp_poses']==['side','top'] and row['max_movel_entries']>0
    assert row['max_claw_entries']>0 and row['max_claw_force_percent']<=30
    approved = tmp_path/'approved.json'
    approved.write_text(json.dumps(row),encoding='utf8')
    with pytest.raises(ValueError,match='approval_expired'):
        m.approve(p,row,approved,m.single.sha(approved),expiry,m.CONFIRM_CONTINUOUS)
    m.approve(p,row,approved,m.single.sha(approved),expiry,m.CONFIRM_CONTINUOUS+m.GRASP_CONFIRM_SUFFIX)


def test_operator_confirmed_return_is_separately_approved_without_subscription(tmp_path):
    import json
    from app.commissioning.finite_position_site import MdhPositionModel
    from tests.robots.real_settings import control_settings

    m = api()
    (tmp_path/'index.html').write_text('synthetic', encoding='utf8')
    settings = control_settings(ip='192.0.2.10')
    expiry = (datetime.now(UTC)+timedelta(minutes=5)).isoformat()
    p = dict(settings=settings, model=MdhPositionModel.from_settings(settings),
             input_hashes={}, runtime_hashes={}, authorization_expires_utc=expiry,
             output=tmp_path/'unused', arm_sweep=True, continuous_sweep=True,
             operator_confirmed_return=True)
    row = m.preview(p, tmp_path)
    assert row['max_movej_per_prepare'] == 1 and row['max_stop_entries'] is None
    assert row['prepare_stop_verification_ms'] == 1000
    assert row['stop_limits_ms'] == [1000,300,500]
    assert row['prepare_path_confirmation'] == 'operator_confirms_clearance_on_second_a'
    assert row['prepare_path_planning'] == 'controller_joint_move_without_grip_tcp_box'
    assert row['max_connections'] == 1 and 'kinematics_observer' not in row
    assert row['startup_ready_pose_required'] is False
    approved = tmp_path/'approved.json'
    approved.write_text(json.dumps(row), encoding='utf8')
    digest = m.single.sha(approved)
    with pytest.raises(ValueError, match='approval_expired'):
        m.approve(p, row, approved, digest, expiry, m.CONFIRM_CONTINUOUS_RETURN+'_FROM_MEASURED_START')
    m.approve(p, row, approved, digest, expiry, m.OPERATOR_RETURN_CONFIRM)
    for conflict in ('record_kinematics', 'prepare_from_current'):
        with pytest.raises(ValueError, match='operator_confirmed_return_requires'):
            m.preview(dict(p, **{conflict: True}), tmp_path)
    assert not p['output'].exists()


def test_kinematics_observer_adds_one_explicitly_approved_read_only_connection(tmp_path):
    import json
    from tests.robots.real_settings import control_settings
    from app.commissioning.finite_position_site import MdhPositionModel

    m = api()
    web = tmp_path / 'web'
    web.mkdir()
    (web / 'index.html').write_text('synthetic', encoding='utf8')
    settings = control_settings(ip='192.0.2.10')
    expiry = (datetime.now(UTC) + timedelta(minutes=5)).isoformat()
    p = dict(settings=settings, model=MdhPositionModel.from_settings(settings),
             input_hashes={}, runtime_hashes={}, authorization_expires_utc=expiry,
             output=tmp_path/'unused', arm_sweep=True, continuous_sweep=True)
    original = m.preview(p, web)
    assert original['max_connections'] == 1 and 'kinematics_observer' not in original
    p['record_kinematics'] = True
    row = m.preview(p, web)
    assert row['max_connections'] == 2
    assert row['kinematics_observer']['max_actuator_writes'] == 0
    assert row['kinematics_observer']['source'] == 'kin_data_subscription'
    assert 'scripts/sweep_kinematics_capture.py' in row['runtime_hashes']
    approved = tmp_path / 'approved.json'
    approved.write_text(json.dumps(row), encoding='utf8')
    with pytest.raises(ValueError, match='approval_expired'):
        m.approve(p,row,approved,m.single.sha(approved),expiry,m.CONFIRM_CONTINUOUS)
    m.approve(p,row,approved,m.single.sha(approved),expiry,m.CONFIRM_CONTINUOUS+m.OBSERVER_CONFIRM_SUFFIX)


def test_bound_return_and_grasp_require_one_distinct_observer_free_scope(tmp_path):
    import json
    from app.commissioning.finite_position_site import MdhPositionModel
    from app.control.real_arm_sweep import ReadyReturnPath
    from tests.robots.real_settings import control_settings

    m = api()
    (tmp_path/'index.html').write_text('synthetic', encoding='utf8')
    settings = control_settings(ip='192.0.2.10')
    model = MdhPositionModel.from_settings(settings)
    start = (.1, *settings.teleop_ready_q[1:])
    path = ReadyReturnPath(start, settings.teleop_ready_q, model.model_sha256, (-1.,)*3, (1.,)*3)
    expiry = (datetime.now(UTC)+timedelta(minutes=5)).isoformat()
    p = dict(settings=settings, model=model, input_hashes={}, runtime_hashes={},
             authorization_expires_utc=expiry, output=tmp_path/'unused', arm_sweep=True,
             continuous_sweep=True, return_start_q=start, return_path=path, grasp_controls=True)
    row = m.preview(p,tmp_path)
    assert row['max_connections'] == 1 and 'kinematics_observer' not in row
    assert row['max_movej_entries'] == 1 and row['max_towardj_entries'] is None
    assert row['prepare_return_path']['start_q_rad'] == list(start)
    assert row['prepare_return_path']['target_q_rad'] == list(settings.teleop_ready_q)
    assert row['prepare_return_path']['model_sha256'] == model.model_sha256
    assert row['prepare_ready_policy'] == 'verify_without_move_if_already_at_ready'
    assert row['prepare_rearm_policy'] == 'read_only_after_first_native_return'
    assert row['stop_limits_ms'] == [1000,300,500]
    approved = tmp_path/'approved.json'
    approved.write_text(json.dumps(row),encoding='utf8')
    old_confirmation = m.CONFIRM_CONTINUOUS_RETURN + m.GRASP_CONFIRM_SUFFIX
    with pytest.raises(ValueError,match='approval_expired'):
        m.approve(p,row,approved,m.single.sha(approved),expiry,old_confirmation)
    m.approve(p,row,approved,m.single.sha(approved),expiry,
              m.CONFIRM_CONTINUOUS_RETURN+m.BOUND_RETURN_CONFIRM_SUFFIX+m.GRASP_CONFIRM_SUFFIX)
    with pytest.raises(ValueError,match='without_observer'):
        m.preview(dict(p,record_kinematics=True),tmp_path)
    with pytest.raises(ValueError,match='endpoint_mismatch'):
        m.WebWindow(lambda:None,arm_sweep=True,continuous_sweep=True,
                    prepare_return=(path.target,path.target),prepare_return_path=path)


def test_current_return_is_explicit_and_never_binds_the_boot_pose(tmp_path):
    import json
    from app.commissioning.finite_position_site import MdhPositionModel
    from tests.robots.real_settings import control_settings

    m = api()
    (tmp_path/'index.html').write_text('synthetic', encoding='utf8')
    settings = control_settings(ip='192.0.2.10')
    expiry = (datetime.now(UTC)+timedelta(minutes=5)).isoformat()
    p = dict(settings=settings, model=MdhPositionModel.from_settings(settings),
             input_hashes={}, runtime_hashes={}, authorization_expires_utc=expiry,
             output=tmp_path/'unused', arm_sweep=True, continuous_sweep=True,
             prepare_from_current=True, grasp_controls=True)
    row = m.preview(p, tmp_path)
    assert row['startup_ready_pose_required'] is False
    assert row['prepare_ready_policy'] == 'certify_measured_start_on_prepare'
    assert row['max_movej_entries'] == 1 and row['max_connections'] == 1
    assert 'prepare_start_q_rad' not in row and 'kinematics_observer' not in row
    approved = tmp_path/'approved.json'
    approved.write_text(json.dumps(row), encoding='utf8')
    previous = m.CONFIRM_CONTINUOUS_RETURN + m.BOUND_RETURN_CONFIRM_SUFFIX + m.GRASP_CONFIRM_SUFFIX
    with pytest.raises(ValueError, match='approval_expired'):
        m.approve(p, row, approved, m.single.sha(approved), expiry, previous)
    confirmation = m.CONFIRM_CONTINUOUS_RETURN + '_FROM_MEASURED_START' + m.GRASP_CONFIRM_SUFFIX
    m.approve(p, row, approved, m.single.sha(approved), expiry, confirmation)


@pytest.mark.parametrize('field', ['target_joint_speed','target_joint_acc'])
def test_frozen_return_requires_complete_target_rest_feedback(field):
    from app.commissioning.finite_position_site import MdhPositionModel
    from tests.robots.real_settings import control_settings

    settings = control_settings(ip='192.0.2.10')
    model = MdhPositionModel.from_settings(settings)
    start = settings.teleop_ready_q
    p,q = model.forward(start)
    observation = dict(state='IDLE',q=start,qd=(0.,)*6,qdd=(0.,)*6,tcp=dict(p=p,q=q))
    kin = dict(target_joint_pose=start,target_joint_speed=(0.,)*6,target_joint_acc=(0.,)*6)
    reference = dict(initial=observation,final=observation,calls=[
        dict(method='get_kin_data',raw=kin),dict(method='get_kin_data',raw=dict(kin,**{field: []}))])
    with pytest.raises(ValueError,match='ready_return_start_feedback'):
        api().single._ar_return_start(settings,model,reference)


def test_pitch_opt_in_is_default_off_and_does_not_select_execution():
    m=api();args=['--config','a','--reference-survey','b','--ready-pose','c','--output','d']
    assert m.parser().parse_args(args).allow_pitch is False
    parsed=m.parser().parse_args(args+['--allow-pitch'])
    assert parsed.allow_pitch is True and parsed.execute is False


def test_budget_scope_rejects_late_motion_but_reserves_stop_and_readonly_cleanup():
    m=api();now=[0];checked=[]
    guard=m.WebWindow(lambda:checked.append(True),clock=lambda:now[0])
    guard.check();guard.entry('connect');guard.entry('movej');guard.entry('set_claw')
    now[0]=m.DURATION_NS
    with pytest.raises(ValueError,match='expired'):guard.check()
    with pytest.raises(ValueError,match='expired'):guard.entry('movej')
    guard.entry('stop_move');guard.entry('get_kin_data')
    now[0]+=m.CLEANUP_NS
    with pytest.raises(ValueError):guard.entry('get_kin_data')


def test_no_reconnect_no_unlisted_write_and_no_auto_resume():
    m=api();guard=m.WebWindow(lambda:None,clock=lambda:0)
    guard.entry('connect')
    with pytest.raises(ValueError):guard.entry('connect')
    for method in ('stop_sys','resume_move','pause_move','move_pvat'):
        with pytest.raises(ValueError):guard.entry(method)
    for _ in range(m.MOVE_LIMIT):guard.entry('movej')
    with pytest.raises(ValueError):guard.entry('movej')
    guard.entry('stop_move')


def test_scope_expiry_during_identity_work_is_rejected():
    m=api();now=[m.DURATION_NS-1]
    def identity():now[0]=m.DURATION_NS
    guard=m.WebWindow(identity,clock=lambda:now[0]);guard.started=0
    with pytest.raises(ValueError,match='expired'):guard.entry('movej')
    assert guard.entries['movej']==0


async def test_stuck_server_cleanup_returns_unresolved_without_waiting_forever(monkeypatch):
    import asyncio,time
    m=api();monkeypatch.setattr(m,'DURATION_NS',20_000_000);monkeypatch.setattr(m,'CLEANUP_NS',40_000_000)
    release=asyncio.Event()
    class Stuck:
        should_exit=False
        async def serve(self):
            while not release.is_set():
                try:await release.wait()
                except asyncio.CancelledError:continue
    server=Stuck();start=time.perf_counter()
    report=await m.run_server_window(server,m.WebWindow(lambda:None))
    assert report['cleanup_unresolved'] and server.should_exit and time.perf_counter()-start<.5
    release.set();await asyncio.sleep(0)


def test_continuous_session_has_no_elapsed_or_dispatch_limit():
    m=api();now=[0]
    guard=m.WebWindow(lambda:None,clock=lambda:now[0],arm_sweep=True,continuous_sweep=True)
    guard.entry('connect')
    now[0]=m.DURATION_NS*4
    guard.entries.update(reads=m.READ_LIMIT,towardj=3000)
    guard.entry('get_kin_data')
    guard.entry('towardj')
    with pytest.raises(ValueError,match='action_budget'):guard.entry('connect')
    with pytest.raises(ValueError,match='action_budget'):guard.entry('movej')
    with pytest.raises(ValueError,match='action_budget'):guard.entry('set_claw')
    assert guard.entries['towardj']==3001


async def test_open_continuous_server_shuts_down_after_owner_cleanup(monkeypatch):
    import asyncio
    m=api();monkeypatch.setattr(m,'DURATION_NS',1)
    ended=asyncio.Event()
    class Server:
        should_exit=False
        async def serve(self):
            while not self.should_exit:
                await asyncio.sleep(.001)
    server=Server()
    guard=m.WebWindow(lambda:None,arm_sweep=True,continuous_sweep=True)
    task=asyncio.create_task(m.run_server_window(server,guard,session_ended=ended))
    await asyncio.sleep(.02)
    assert not task.done() and not server.should_exit
    ended.set()
    result=await asyncio.wait_for(task,1.)
    assert server.should_exit and not result['cleanup_unresolved']


async def test_native_counts_exclude_rejected_final_entry():
    m=api();calls=[]
    class Client:
        async def movej(self,*args):calls.append('movej')
    window=m.WebWindow(lambda:None,clock=lambda:0);client=m.WindowClient(Client(),window)
    def rejected():raise ValueError('position_snapshot_expired')
    with pytest.raises(ValueError):await client._position_guarded_movej(([],0,0,0,0),rejected)
    assert not calls and window.native_entries['movej']==0 and window.entries['movej']==1


async def test_proxy_latches_failed_native_write_and_never_retries():
    m=api();calls=[]
    class Client:
        async def movej(self,*args):calls.append('movej');raise TimeoutError()
        async def set_claw(self,*args):calls.append('set_claw')
        async def stop_move(self):calls.append('stop_move')
    guard=m.WebWindow(lambda:None,clock=lambda:0);client=m.WindowClient(Client(),guard)
    with pytest.raises(TimeoutError):await client.movej([],0,0,0,0)
    with pytest.raises(ValueError):await client.set_claw(10,20)
    await client.stop_move()
    assert calls==['movej','stop_move']


def test_preview_is_pure_and_binds_assets(tmp_path,monkeypatch,capsys):
    m=api();web=tmp_path/'web';web.mkdir();(web/'index.html').write_text('synthetic')
    output=tmp_path/'unused'
    from dataclasses import replace
    from app.config import Settings
    from tests.robots.real_settings import control_settings
    from app.commissioning.finite_position_site import MdhPositionModel
    s=control_settings(ip='192.168.42.10')
    p=dict(settings=s,model=MdhPositionModel.from_settings(s),input_hashes={},runtime_hashes={},
        authorization_expires_utc=None,output=output,arrival_policy='coarse_grasp')
    monkeypatch.setattr(m.single,'prepare',lambda *a,**kw:p)
    monkeypatch.setattr(m,'serve',lambda *a,**kw:pytest.fail('server forbidden in preview'))
    assert m.main(['--config','a','--reference-survey','b','--ready-pose','c','--output',str(output),
        '--web-directory',str(web)])==0
    import json
    row=json.loads(capsys.readouterr().out)
    assert row['scope']=='bounded_web_finite_position_and_gripper'
    assert row['snapshot_read_policy']=='owned_connection_and_six_fields_parallel'
    assert row['stop_snapshot_read_policy']=='connection_then_serial_fields'
    assert row['snapshot_total_timeout_ms']==300
    assert row['max_movej_entries']==m.MOVE_LIMIT and row['normal_release']=='finish_current_step_no_next_target'
    assert row['arrival_policy']['name']=='coarse_grasp' and row['home_enabled'] is False
    assert row['web_hashes'] and row['motion_authorized'] is False
    assert str(m.COMMON_CONFIG.resolve()) in row['input_hashes']
    assert row['application_settings_binding']['lebai']==row['settings_binding']
    assert row['pitch_enabled'] is False
    p['allow_pitch']=True
    enabled=m.preview(p,web)
    assert enabled['pitch_enabled'] is True and enabled['pitch_step_deg']==.5
    assert enabled['combined_step_m']==.001 and enabled['combined_pitch_step_deg']==.25
    assert enabled['pitch_range_deg']==20 and enabled['motion_authorized'] is False
    assert row!=enabled
    assert not output.exists()
    assert m.main(['--config','a','--reference-survey','b','--ready-pose','c','--output',str(output),
        '--web-directory',str(web),'--arm-sweep'])==0
    sweep=json.loads(capsys.readouterr().out)
    assert sweep['scope']=='bounded_real_xr_arm_sweep' and sweep['arm_sweep']
    assert sweep['vr_enabled'] and not sweep['pitch_enabled'] and sweep['sweep_gain']==1
    assert sweep['max_claw_entries']==0 and not sweep['motion_authorized']
    assert sweep['max_movej_entries']==7 and sweep['held_step_limit']==1
    assert sweep['prepare_preliminary_stop'] is False and sweep['prepare_moves'] is False
    assert sweep['stop_limits_ms']==[200,300,500]
    assert sweep['estimated_move_duration_s']==3.5 and sweep['completion_s']==5
    assert sweep['xr_session_modes']==['immersive-vr','immersive-ar']
    assert not output.exists()

    assert m.main(['--config','a','--reference-survey','b','--ready-pose','c','--output',str(output),
        '--web-directory',str(web),'--continuous-sweep'])==0
    continuous=json.loads(capsys.readouterr().out)
    assert continuous['scope']=='bounded_real_xr_towardj_sweep'
    assert continuous['sweep_execution']=='shared_towardj_latest_target'
    assert continuous['duration_s'] is None and continuous['max_read_entries'] is None
    assert continuous['max_towardj_entries'] is None and continuous['max_movej_entries']==0
    assert continuous['startup_ready_pose_required'] is False
    assert continuous['prepare_ready_policy']=='verify_saved_ready_on_prepare'
    assert continuous['max_claw_entries']==0 and continuous['held_step_limit'] is None
    assert continuous['normal_release']=='finish_last_accepted_target_no_next_target'
    assert continuous['stop_limits_ms']==[1000,300,500]
    assert continuous['towardj_reply_ms']==1000
    assert continuous['stop_snapshot_read_policy']=='connection_then_six_fields_parallel'
    assert continuous['control_clock']=='time.perf_counter_ns' and continuous['feedback_read_lead_ms']==25
    assert continuous['feedback_read_lead_limit_ms']==60
    assert continuous['sweep_target_min_delta_m']==.0008
    assert continuous['sweep_aligned_intent_min_delta_m']==.0004
    assert continuous['release_stationary_offset_max_m']==.005
    assert continuous['release_stationary_joint_max_deg']==pytest.approx(.35)
    assert continuous['sweep_workspace']=='site_tcp_box_and_front_half_circle'
    assert continuous['sweep_command_edge_reserve_mm']==4
    assert continuous['repeated_stop_policy']=='same_receipt_fresh_idle_window_after_confirmed_idle_shift'
    assert continuous['sweep_gain']==1 and continuous['xr_session_modes']==['immersive-vr','immersive-ar']
    assert not output.exists()


async def test_continuous_scope_authorizes_towardj_only_at_final_boundary():
    m=api();audit=[]
    class Native:
        async def towardj(self,*args):
            audit.append('native')
            return 1
    window=m.WebWindow(lambda:audit.append('identity'),clock=lambda:0,arm_sweep=True,continuous_sweep=True)
    client=m.WindowClient(Native(),window)
    for method in ('movej','set_claw'):
        with pytest.raises(ValueError,match='action_budget'):
            window.entry(method)
    assert await client._position_guarded_towardj(([],0,0,0,0),lambda:False) is None
    assert not window.native_entries['towardj']
    audit.clear()
    assert await client._position_guarded_towardj(([],0,0,0,0),lambda:audit.append('live') or True)==1
    assert audit==['identity','live','native'] and window.native_entries['towardj']==1


async def test_continuous_prepare_scope_admits_one_fixed_guarded_move():
    m=api()
    calls=[]
    target=(0.,)*6

    class Native:
        async def movej(self,*args):
            calls.append(args)
            return 7

    window=m.WebWindow(lambda:None,clock=lambda:0,arm_sweep=True,continuous_sweep=True,
                       prepare_return=((.01,*target[1:]),target))
    client=m.WindowClient(Native(),window)
    with pytest.raises(AttributeError):
        _=client.movej
    with pytest.raises(ValueError,match='fixed_movej_required'):
        await client._position_guarded_movej((list(target),1.,.05,0.,0.),lambda:None)
    assert not calls and window.entries['movej']==0
    args=(list(target),.2,.05,0.,0.)
    assert await client._position_guarded_movej(args,lambda:None)==7
    with pytest.raises(ValueError,match='action_budget'):
        await client._position_guarded_movej(args,lambda:None)
    assert calls==[args] and window.native_entries['movej']==1


def test_continuous_real_entry_exposes_shared_settings_and_checks_websocket_origin(tmp_path, monkeypatch):
    from dataclasses import replace
    from time import perf_counter_ns
    from fastapi.testclient import TestClient
    from starlette.websockets import WebSocketDisconnect
    from app import main
    from app.recording.noop import NoopRecorder
    from tests.robots.test_finite_position_web import profile

    m=api()
    settings, fake, _=profile()
    settings=replace(settings,control=replace(settings.control,
        max_joint_speed_radps=3.14,max_joint_acceleration_radps2=9.42))
    async def forbidden(*args):
        pytest.fail('simulated unit test must not send a motion')
    fake.towardj=forbidden
    async def factory(ip):
        assert ip==settings.ip
        return fake
    monkeypatch.setattr(main,'build_recorder',lambda *a,**kw:NoopRecorder())
    (tmp_path/'index.html').write_text('<html>Shared control</html>',encoding='utf-8')
    window=m.WebWindow(lambda:None,arm_sweep=True,continuous_sweep=True)
    app=m.create_web_app(dict(settings=settings,model=fake.model,arm_sweep=True,
        continuous_sweep=True,allow_vr=True),tmp_path,window,factory)
    with TestClient(app) as browser:
        before=perf_counter_ns()
        assert before<=app.state.backend._clock()<=perf_counter_ns()
        before=perf_counter_ns()
        assert before<=app.state.control.clock.now_ns()<=perf_counter_ns()
        path='/control/sweep-settings'
        assert browser.get('/control/identity').json()['continuous_sweep']
        settings_view=browser.get(path).json()
        bounds=settings_view['ar_tcp_bounds']
        assert bounds['min_m']==list(settings.startup_tcp_min_m)
        assert bounds['max_m']==list(settings.startup_tcp_max_m)
        from app.control.real_arm_sweep import make_real_sweep_workspace
        center,_=fake.model.forward(settings.teleop_ready_q)
        sector=make_real_sweep_workspace(settings,center)
        outer=bounds['sweep_xy_m'][:65]
        assert len(outer)==65
        for index,(x,y) in enumerate(outer):
            assert sector.heading((x,y,center[2]))==pytest.approx((index/64-.5)*3.141592653589793)
        assert len(bounds['sweep_xy_m']) in (66,130)
        assert settings_view['acceleration_radps2']==5 and settings_view['joint_speed_radps']==1.5
        assert settings_view['motion_scale']==1 and settings_view['available_scales']==[i/10 for i in range(5,21)]
        assert settings_view['available_joint_speeds'][-1]==3.14 and settings_view['available_accelerations'][-1]==9.42
        with pytest.raises(WebSocketDisconnect) as denied:
            with browser.websocket_connect('/ws/v1/teleop',headers={'origin':'https://other.test'}):
                pytest.fail('cross-origin connection granted')
        assert denied.value.code==1008 and app.state.teleop_owner is None
        assert browser.put(path,json=dict(acceleration_radps2=5,motion_scale=1.2),
            headers={'origin':'http://testserver'}).status_code==409
        assert not {k for k,v in window.native_entries.items() if k in ('towardj','movej','set_claw') and v}
        headers={'origin':'http://testserver'}
        with browser.websocket_connect('/ws/v1/teleop',headers=headers) as legacy:
            legacy.send_json(dict(v=1,type='vr_frame',session_id='desktop-old',seq=1,
                client_mono_ms=1,tracking_valid=True,visibility='visible',
                right=dict(p=[0,0,0],q=[0,0,0,1],grip=False,trigger=0)))
            assert legacy.receive_json().get('reason')=='backend_fault'
        assert app.state.teleop_owner is None and not app.state.real_control_session_ended.is_set()
        path='/ws/v1/teleop?control=operator'
        with browser.websocket_connect(path,headers=headers):
            assert not app.state.real_control_session_ended.is_set()
        assert app.state.real_control_session_ended.is_set()
        with browser.websocket_connect(path,headers=headers) as socket:
            notice=socket.receive_json()
            assert notice['type']=='connection_rejected' and notice['reason']=='session_ended'
        assert window.entries['connect']==1
        assert not any(window.native_entries.get(k) for k in ('towardj','movej','set_claw'))


def test_arm_sweep_sdk_wrapper_has_zero_claw_budget():
    m=api();window=m.WebWindow(lambda:None,clock=lambda:0,arm_sweep=True)
    window.entry('connect')
    with pytest.raises(ValueError,match='action_budget'):
        window.entry('set_claw')
    assert not window.native_entries and window.entries['set_claw']==0
    for _ in range(7):
        window.entry('movej')
    with pytest.raises(ValueError,match='action_budget'):
        window.entry('movej')


def test_common_config_change_after_preview_cannot_be_approved(tmp_path,monkeypatch):
    m=api()
    from tests.robots.real_settings import control_settings
    from app.commissioning.finite_position_site import MdhPositionModel
    import json
    common=tmp_path/'default.yaml';common.write_bytes(m.COMMON_CONFIG.read_bytes())
    monkeypatch.setattr(m,'COMMON_CONFIG',common)
    web=tmp_path/'web';web.mkdir();(web/'index.html').write_text('synthetic')
    s=control_settings(ip='192.168.42.10');expiry=(datetime.now(UTC)+timedelta(minutes=5)).isoformat()
    p=dict(settings=s,model=MdhPositionModel.from_settings(s),input_hashes={},runtime_hashes={},
        authorization_expires_utc=expiry,output=tmp_path/'unused',arrival_policy='coarse_grasp')
    row=m.preview(p,web);approved=tmp_path/'approved.json';approved.write_text(json.dumps(row))
    digest=m.single.sha(approved)
    m.approve(p,row,approved,digest,expiry,m.CONFIRM)
    p['allow_pitch']=True
    with pytest.raises(ValueError,match='preview_mismatch'):
        m.approve(p,m.preview(p,web),approved,digest,expiry,m.CONFIRM)
    p['allow_pitch']=False
    common.write_text(common.read_text()+'\n# changed after approval\n')
    with pytest.raises(ValueError,match='sources_changed'):m.approve(p,row,approved,digest,expiry,m.CONFIRM)


async def test_continuous_write_reuses_bound_paths_but_checks_fresh_metadata(tmp_path, monkeypatch):
    import json

    m = api()
    asset = tmp_path / 'index.html'
    asset.write_text('approved build', encoding='utf8')
    approved = tmp_path / 'approved.json'
    expiry = (datetime.now(UTC) + timedelta(minutes=5)).isoformat()
    row = dict(authorization_expires_utc=expiry, input_hashes={}, runtime_hashes={},
               web_hashes={asset.as_posix(): m.single.sha(asset)})
    approved.write_text(json.dumps(row), encoding='utf8')
    scanned = []
    metadata = m.single.metadata

    def record_scan(paths):
        scanned.append(paths)
        return metadata(paths)

    monkeypatch.setattr(m.single, 'metadata', record_scan)
    check = m.approve(dict(continuous_sweep=True), row, approved, m.single.sha(approved),
                      expiry, m.CONFIRM_CONTINUOUS)
    calls = []

    class Native:
        async def towardj(self, *args):
            calls.append(args)
            return 1

    window = m.WebWindow(check, arm_sweep=True, continuous_sweep=True)
    client = m.WindowClient(Native(), window)
    args = ([], 5., 1.5, 0., 0.)
    assert await client._position_guarded_towardj(args, lambda: True) == 1

    asset.write_text('changed build after first write', encoding='utf8')
    with pytest.raises(ValueError, match='position_web_identity_changed'):
        await client._position_guarded_towardj(args, lambda: True)
    assert calls == [args] and window.native_entries['towardj'] == 1
    assert len(scanned) == 4 and scanned[-1] is scanned[0]
    assert all(isinstance(path, Path) for path in scanned[0])
