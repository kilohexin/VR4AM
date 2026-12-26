"""No port checks, SDK, shell launch, or device access."""
import pytest
from scripts import ar200_console as console


def test_private_shell_when_double_click_has_no_pwsh(tmp_path,monkeypatch):
    shell=tmp_path/'pwsh.exe'
    shell.touch()
    monkeypatch.setattr(console,'PRIVATE_PWSH',shell)
    monkeypatch.setattr(console.shutil,'which',lambda *args:None)
    assert console.proxy_env()['PATH'].split(';')[0]==str(tmp_path)
    monkeypatch.setattr(console,'PRIVATE_PWSH',tmp_path/'missing')
    with pytest.raises(ValueError,match='PowerShell 7'):
        console.proxy_env()


def test_offline_startup_failure_aborts_before_device(tmp_path,monkeypatch):
    monkeypatch.setattr(console,'APP',tmp_path)
    monkeypatch.setattr(console.sys,'stdin',type('Input',(),{'isatty':lambda self:True})())
    monkeypatch.setattr(console,'check',lambda:None)
    monkeypatch.setattr(console,'files',lambda:({},None))
    monkeypatch.setattr(console,'choose_lan',lambda:'10.0.0.1')
    monkeypatch.setattr(console,'read_once',lambda *a:pytest.fail('must not reach device'))
    monkeypatch.setattr(console,'proxy_env',lambda:{})
    def broken(*args,**kwargs):
        assert '--lab' not in args[0]
        return console.subprocess.CompletedProcess(args[0],1,b'')
    monkeypatch.setattr(console.subprocess,'run',broken)
    with pytest.raises(ValueError,match='HTTPS'):
        console.manual()


@pytest.mark.parametrize('field,value',[
    ('pending_tasks_at_process_exit',None),('latched_fault','stop_unverified'),
    ('snapshot_unknown',['get_motion_state']),('motion_unknown',['set_claw']),
    ('write_failed',True),('native_connection_release_verified',False)])
def test_bad_shutdown_cannot_report_success(field,value):
    state=report()
    if value is None: del state[field]
    else: state[field]=value
    with pytest.raises(ValueError):
        console.verify_close(state,0)


def report():
    return dict(owner_cleanup_failed=False,cleanup_unresolved=False,control_fault=None,
        latched_fault=None,write_failed=False,motion_unknown=[],snapshot_unknown=[],
        pending_tasks_at_process_exit=0,native_entries={'connect':1})


def test_network_selection_filters_virtual_and_non_lan():
    rows = {'Wi-Fi':['192.168.2.8','fe80::1','169.254.3.3','192.168.2.8'],
            'vEthernet (Default Switch)':['172.18.0.1'], 'Loopback':['127.0.0.1'],
            'Ethernet':['0.0.0.0','8.8.8.8','224.1.2.3']}
    assert console.lan_choices(rows)==['192.168.2.8']
    rows['Ethernet'].append('10.0.0.2')
    assert set(console.lan_choices(rows))=={'192.168.2.8','10.0.0.2'}


def test_lock_rejects_double_click_and_releases_after_failure(tmp_path):
    path=tmp_path/'run.lock'
    with console.launch_lock(path):
        with pytest.raises(ValueError,match='已有'):
            with console.launch_lock(path):
                pytest.fail('second owner')
    with console.launch_lock(path):
        assert path.exists()


def test_missing_proxy_stops_backend_via_pipe(tmp_path,monkeypatch):
    class Backend:
        pid=1
        ended=False
        def poll(self): return 0 if self.ended else None
        def wait(self,timeout): assert self.ended
        def close(self): self.ended=True
    backend=Backend()
    backend.stdin=backend
    monkeypatch.setattr(console.subprocess,'Popen',lambda *a,**kw:backend)
    monkeypatch.setattr(console,'verify_backend',lambda *a:None)
    def failed(*args,**kw): raise OSError('no proxy')
    monkeypatch.setattr(console,'start_proxy',failed)
    with pytest.raises(ValueError,match='未能核实完整收尾'):
        console.supervise(tmp_path,[],None)
    assert backend.ended


@pytest.mark.parametrize('bad_close',[False,True])
@pytest.mark.parametrize('proxy_error',[False,True])
def test_console_shutdown_checks_evidence_and_closes_both_pipes(tmp_path,monkeypatch,bad_close,proxy_error):
    import json
    order=[]
    class Child:
        pid=12
        def __init__(self,name):
            self.name=name
            self.stdin=self
        def close(self):order.append(self.name)
        def wait(self,timeout):
            assert self.name in order
            return 0
    server=Child('backend')
    proxy=Child('https')
    monkeypatch.setattr(console.subprocess,'Popen',lambda *a,**kw:server)
    monkeypatch.setattr(console,'start_proxy',lambda *args:proxy)
    monkeypatch.setattr(console,'verify_backend',lambda *args:None)
    def wait(*args):
        if proxy_error:raise OSError('proxy exited')
    monkeypatch.setattr(console,'wait_console',wait)
    monkeypatch.setattr(console,'capture',lambda *args:'0')
    (tmp_path/'ar').mkdir()
    (tmp_path/'ar/web-result.json').write_text(json.dumps(dict(
        report(),owner_cleanup_failed=bad_close)))
    if bad_close:
        with pytest.raises(ValueError,match='会话结束异常'):
            console.supervise(tmp_path,[],None)
    elif proxy_error:
        with pytest.raises(OSError,match='proxy exited'):
            console.supervise(tmp_path,[],None)
    else:
        console.supervise(tmp_path,[],None)
    assert order==['backend','https']
