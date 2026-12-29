"""Exercise the assembled preflight with synthetic data only, without the SDK."""
import importlib.util
import json
import os
from datetime import UTC, datetime, timedelta
from time import perf_counter
from unittest.mock import AsyncMock

import pytest
import yaml
from scripts import prepare_v11_field as pack
from tests.commissioning.test_readonly_jog_jacobian import JacobianClient
from tests.config.test_real_robot_config import REAL_CONFIG_TEMPLATE

pytestmark = pytest.mark.skipif(os.name != 'nt', reason='Windows share-mode checks')


@pytest.fixture(scope='module')
def entry(tmp_path_factory):
    stage = pack.build(tmp_path_factory.mktemp('preflight'))
    spec = importlib.util.spec_from_file_location('v11_survey', stage/'scripts/real_robot_readonly_kinematics.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def scope(entry, tmp_path, monkeypatch):
    config = tmp_path/'readonly.yaml'
    data = yaml.safe_load(REAL_CONFIG_TEMPLATE.format(mode='readonly'))
    data['real_robot']['control'].update(max_joint_speed_radps=.05, max_joint_acceleration_radps2=.2)
    config.write_text(yaml.safe_dump(data),encoding='utf8')
    output = entry.ROOT/'.tmp'/tmp_path.name
    expires = (datetime.now(UTC)+timedelta(minutes=5)).isoformat()
    plan = entry.prepare(config,output,expires=expires,survey='jog-jacobian')
    approval = tmp_path/'preview.json'
    approval.write_text(json.dumps(entry.preview(plan)),encoding='utf8')
    monkeypatch.setattr(entry,'existing_rpc_connections',lambda:0)
    return plan,dict(approved=approval,expected_hash=entry.sha(approval),
                     expires=expires,confirm=entry.CONFIRM_JOG)


def test_bound_files_locked_for_scope_and_inventory_still_checked(entry,scope):
    plan,_ = scope
    sample = entry.ROOT/'backend/app/v11/field_session.py'
    extra = sample.with_name('unexpected.py')
    with entry.locked_runtime(entry.ROOT,plan) as locked:
        assert entry.runtime_hashes(locked)==plan['runtime_hashes']
        with pytest.raises(PermissionError):
            sample.open('r+b').close()
        with pytest.raises(PermissionError):
            sample.rename(sample.with_suffix('.moved'))
        try:
            extra.write_text('# unexpected')
            with pytest.raises(ValueError,match='inventory'):
                entry.runtime_hashes(locked)
        finally:
            extra.unlink(missing_ok=True)
    sample.open('r+b').close()
    with sample.open('r+b'), pytest.raises(OSError):
        with entry.locked_runtime(entry.ROOT,plan):
            pytest.fail('existing writer must prevent entry')


@pytest.mark.parametrize('change',['approval','config','expired','none'])
async def test_full_size_preflight(entry,scope,change):
    plan,kwargs = scope
    client = JacobianClient()
    original = client.is_connected
    async def connected():
        if change=='approval':
            kwargs['approved'].write_text('{}')
        elif change=='config':
            with plan['config'].open('ab') as f:
                f.write(b'\n')
        elif change=='expired':
            plan['authorization_expires_utc']='2000-01-01T00:00:00Z'
        return await original()
    client.is_connected = connected
    factory = AsyncMock(return_value=client)
    start = perf_counter()
    r = await entry.execute(plan,**kwargs,client_factory=factory)
    elapsed = perf_counter()-start
    assert factory.await_count==1 and not client.write_calls
    assert not r['pending_remote_result_unknown'] and not r['motion_authorized']
    if change=='none':
        print(f"full-size simulation {len(plan['runtime_hashes'])} files, {elapsed:.3f}s")
        assert r['complete'] and r['jacobian_collected'] and r['feedback_fk_consistent'],r.get('error')
        assert len(r['calls'])==29 and len(client.fk_inputs)==13
    else:
        assert not r['complete'] and len(r['calls'])==2 and not client.fk_inputs
    (entry.ROOT/'backend/app/v11/field_session.py').open('r+b').close()


async def test_final_rehash_failure_invalidates_saved_result(entry,scope,monkeypatch):
    plan,kwargs = scope
    client = JacobianClient()
    sha = entry.sha
    def changed(path):
        if len(client.fk_inputs)==13 and str(path).endswith('field_session.py'):
            return '0'*64
        return sha(path)
    monkeypatch.setattr(entry,'sha',changed)
    with pytest.raises(ValueError,match='kinematics_inputs_changed'):
        await entry.execute(plan,**kwargs,client_factory=AsyncMock(return_value=client))
    report = json.loads((plan['output']/'result.json').read_bytes())
    assert not report['complete'] and not report['jacobian_collected']
    assert report['error']=='final_verification_failed' and not client.write_calls
