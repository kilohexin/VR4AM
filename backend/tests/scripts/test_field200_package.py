"""Only build and inspect an isolated package. Do not serve or load the SDK."""
import pytest
from scripts import prepare_v11_field as pack
from scripts.check_ar60_release import check,manifest_for,release_id


def test_separate_profile_binding_and_readonly_required(tmp_path):
    base=manifest_for(pack.ROOT)
    stage=pack.build(tmp_path)
    assert check(stage,True)[1]==[]
    assert release_id(manifest_for(stage))!=release_id(base)==pack.FROZEN_ID
    for name in base:
        if name.startswith('web/dist/') and not name.endswith(('.js','index.html')):
            assert base[name]==manifest_for(stage)[name]
    assert manifest_for(stage)['web/dist/assets/'+pack.UI_SCRIPT]==pack.UI_SHA
    assert (stage/'web/dist/index.html').read_bytes().replace(pack.UI_SCRIPT.encode(),b'index-BkeMLYme.js')==(
        pack.ROOT/'web/dist/index.html').read_bytes()
    assert not (stage/'.tmp').exists()
    assert not list(stage.rglob('admission.json'))
    assert (stage/'scripts/run_v11_field.py').is_file()
    assert (stage/'config/lm3_visual_kinematics_v1.json').is_file()
    assert (stage/'.venv/Scripts/python.exe').is_file()
    assert 'repository_venv_required' in (stage/'scripts/real_robot_readonly_kinematics.py').read_text(encoding='utf8')
    assert not (stage/'scripts/run_ar60_smooth.py').exists()
    source=(stage/'scripts/run_finite_position_web.py').read_text(encoding='utf8')
    assert 'require_release(ROOT' in source and 'new_v11_readonly_required' in source
    assert 'side_lead_mm=200' in source and 'translation_lead_mm=60' in source
    assert 'extended_j1_limit_rad=FieldGlideSession.planner_class.j1_limit_rad' in source
    assert "'extended_j1_limit_rad':FieldGlideSession.planner_class.j1_limit_rad" in source
    assert "'stop_verification_ms':1000" in source and '300,1000]' in source
    assert 'kinematics_subscription' in source and 'V11_J1_SPRINT_200' in source
    assert 'same_browser_after_verified_disconnect' in source
    assert 'owner_disconnect_with_existing_stop_cleanup' not in source
    assert 'watch_console' in source and 'operator_end_or_unverified_cleanup' in source
    assert 'finish_owner' in (stage/'backend/app/api/teleop_ws.py').read_text(encoding='utf8')
    assert 'allows_browser' in (stage/'backend/app/api/sweep_settings.py').read_text(encoding='utf8')
    assert 'from app.v11.field_session import DirectFieldSession' in (
        stage/'backend/app/control/robot_control.py').read_text(encoding='utf8')
    assert 'self.next_command_at_slot(workspace, aim, orientation, sample, last_dispatch)' in (
        stage/'backend/app/control/docker_grasp_session.py').read_text(encoding='utf8')
    proxy=(stage/'web/scripts/ar60Proxy.mjs').read_text(encoding='utf8')
    assert 'v11-step-fixed-200-050' in proxy and 'id.side_lead_mm===200' in proxy
    assert 'self.step_current(current, sample, goal.p, timing)' in (
        stage/'backend/app/control/docker_grasp_session.py').read_text(encoding='utf8')
    assert 'id.extended_j1_limit_rad===0.5' in proxy
    assert 'id.kinematics_subscription===false' in proxy
    assert 'id.stop_verification_ms===1000' in proxy
    module=stage/'backend/app/v11/field_glide.py'
    module.write_text('# changed',encoding='utf8')
    assert check(stage,True)[1]==['changed: backend/app/v11/field_glide.py']
    assert not check(pack.ROOT,True)[1]


def test_build_rejects_unexpected_source():
    with pytest.raises(ValueError):
        pack.change('a a','a','b')
    with pytest.raises(ValueError):
        pack.change('untouched','a','b')


def test_field_motion_identity_binds_packaged_lua_files_from_disk(tmp_path):
    import importlib.util
    stage=pack.build(tmp_path)
    path=stage/'scripts/real_robot_native_jog_window.py'
    spec=importlib.util.spec_from_file_location('field_motion_identity',path)
    identity=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(identity)
    manifest=manifest_for(stage)
    scripts={k:v for k,v in manifest.items() if k.endswith('.lua')}
    assert len(scripts)==5
    original=identity.runtime_hashes()
    assert {k:v for k,v in original.items() if k.endswith('.lua')}==scripts
    name=next(iter(scripts))
    (stage/name).write_bytes(b'-- changed in test')
    assert identity.runtime_hashes()[name]!=original[name]
    (stage/name).unlink()
    with pytest.raises(FileNotFoundError):
        identity.runtime_hashes()


def test_restore_only_exact_release_and_keep_existing_evidence(tmp_path):
    from scripts.ar200_console import RELEASE,APP
    path=pack.install(tmp_path,RELEASE)
    assert path.name==APP.name
    record=path/'session-evidence'
    record.write_text('kept')
    assert pack.install(tmp_path,RELEASE)==path
    (path/'backend/app/v11/field_rejoin.py').write_text('changed')
    with pytest.raises(ValueError,match='field_install_changed'):
        pack.install(tmp_path,RELEASE)
    assert record.read_text()=='kept'
