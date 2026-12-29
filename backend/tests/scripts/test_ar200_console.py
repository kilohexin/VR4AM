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


@pytest.mark.parametrize('port,state,rpc',[
    (8769,'LISTENING','0'),(8446,'LISTENING','0'),(3031,'ESTABLISHED','1')])
def test_busy_port_names_owner_without_printing_remote(monkeypatch,port,state,rpc):
    monkeypatch.setattr(console,'capture',lambda cmd:rpc if 'local_rpc' in str(cmd) else console.RELEASE)
    monkeypatch.setattr(console,'NODE',console.ROOT/'AR200-start.cmd')
    local,remote=(57000,3031) if port==3031 else (port,0)
    row=f'TCP 127.0.0.1:{local} 10.55.66.77:{remote} {state} 4121'
    monkeypatch.setattr(console.subprocess,'check_output',lambda *a,**kw:row.encode())
    with pytest.raises(ValueError) as error:
        console.check()
    text=str(error.value)
    assert str(port) in text and 'PID 4121' in text and '任务管理器' in text
    assert '10.55.66.77' not in text


@pytest.mark.parametrize('log,contents,expected',[
    ('backend.log','Accept failed on a socket\n[WinError 64]',('8769','WinError 64')),
    ('https.log','Error: spawnSync pwsh.exe ENOENT',('PowerShell 7','pwsh.exe')),
    ('https.log','Error: listen EADDRINUSE',('8446','占用')),
    ('https.log','Error: listen EADDRNOTAVAIL',('地址','Wi-Fi')),
    ('backend.log','sdk_timeout:get_motion_state',('get_motion_state','控制器')),
    ('backend.log','unknown',('backend.log','未定位')),
])
def test_diagnose_exit_before_waiting_for_cleanup(tmp_path,monkeypatch,capsys,log,contents,expected):
    class Child:
        pid=100
        def close(self): pass
        def wait(self,timeout):
            out=capsys.readouterr().out
            assert all(token in out for token in expected)
            assert 'secret-token' not in out and '排查' in out
            raise console.subprocess.TimeoutExpired('mock',timeout)
    child=Child()
    child.stdin=child
    monkeypatch.setattr(console.subprocess,'Popen',lambda *a,**kw:child)
    def failure(*args):
        (tmp_path/log).write_text(contents+' secret-token',encoding='utf8')
        raise ValueError('启动中断')
    monkeypatch.setattr(console,'verify_backend',failure if log=='backend.log' else lambda *a:None)
    monkeypatch.setattr(console,'start_proxy',failure)
    with pytest.raises(ValueError,match='未确认退出'):
        console.supervise(tmp_path,[],None)


def test_proxy_wait_does_not_announce_ready_early(tmp_path,monkeypatch,capsys):
    import msvcrt
    class Child:
        pid=42
        def poll(self):return None
    (tmp_path/'https.log').write_bytes(b'listening')
    monkeypatch.setattr(console.time,'sleep',lambda _:None)
    monkeypatch.setattr(msvcrt,'kbhit',lambda:pytest.fail('not ready'))
    with pytest.raises(ValueError,match='8446'):
        console.wait_console(tmp_path,Child(),Child(),'127.0.0.1')
    out=capsys.readouterr().out
    assert '已等待' in out and '自检就绪' not in out


@pytest.mark.parametrize('failure,expected',[
    (None,None),('timeout','等待响应超时'),('owned','控制权已被占用'),
    ('fault','后端报告故障'),('wrong_version','后端版本或参数不符')])
def test_manual_stages_use_one_backend_check_and_wait_for_verified(tmp_path,monkeypatch,capsys,failure,expected):
    import io,json,msvcrt,urllib.request
    from types import SimpleNamespace
    child=SimpleNamespace(pid=123,poll=lambda:None)
    identity=dict(ar60_release_id=console.RELEASE,lead_profile=console.PROFILE,
        browser_rejoin=console.REJOIN,extended_j1_limit_rad=.50,stop_verification_ms=1000,
        plan_period_ms=100,session_owned=failure=='owned',kinematics_subscription=False,
        latched_fault='stop_unverified' if failure=='fault' else None,control_fault=None)
    if failure=='wrong_version':
        identity['ar60_release_id']='old'
    hits=[]
    def read(url,timeout):
        hits.append((url,timeout))
        if failure=='timeout':
            raise TimeoutError()
        return io.BytesIO(json.dumps(identity).encode())
    monkeypatch.setattr(urllib.request,'build_opener',lambda *a:SimpleNamespace(open=read))
    monkeypatch.setattr(console,'APP',tmp_path)
    monkeypatch.setattr(console.sys,'stdin',SimpleNamespace(isatty=lambda:True))
    monkeypatch.setattr(console,'check',lambda:None)
    monkeypatch.setattr(console,'files',lambda:({},None))
    monkeypatch.setattr(console,'choose_lan',lambda:'127.0.0.1')
    monkeypatch.setattr(console,'check_https',lambda:None)
    monkeypatch.setattr(console,'read_once',lambda *a:None)
    monkeypatch.setattr(console,'review',lambda *a:([],console.ROOT/'AR200-start.cmd'))
    monkeypatch.setattr(console,'consent',lambda text:print('confirmed',text))
    monkeypatch.setattr(console.time,'sleep',lambda _:None)
    monkeypatch.setattr(msvcrt,'kbhit',lambda:True)
    monkeypatch.setattr(msvcrt,'getwch',lambda:'Q')
    def mock_supervise(d,args,lan):
        (d/'backend.log').write_text('Uvicorn running on')
        (d/'https.log').write_bytes(b' verified')
        console.verify_backend(d,child)
        console.wait_console(d,child,child,lan)
    monkeypatch.setattr(console,'supervise',mock_supervise)
    if expected:
        with pytest.raises(ValueError,match=expected):
            console.manual()
    else:
        console.manual()
    out=capsys.readouterr().out.split('confirmed AR200')[1]
    if expected:
        assert '[3/5]' in out and '[4/5]' not in out and '[5/5]' not in out
    else:
        markers=[out.index(f'[{i}/5]') for i in range(1,6)]
        assert markers==sorted(markers) and 'https://127.0.0.1:8446/' in out[markers[-1]:]
    assert hits==[('http://127.0.0.1:8769/control/identity',5)]


def test_timeout_waiting_for_backend_never_probes_before_listening(tmp_path,monkeypatch,capsys):
    from types import SimpleNamespace
    (tmp_path/'backend.log').write_text('Waiting for application startup.')
    clock=[0.]
    monkeypatch.setattr(console.time,'monotonic',lambda:clock[0])
    monkeypatch.setattr(console.time,'sleep',lambda seconds:clock.__setitem__(0,clock[0]+seconds))
    with pytest.raises(ValueError,match='30 秒内未看到 8769'):
        console.verify_backend(tmp_path,SimpleNamespace(pid=321,poll=lambda:None))
    assert '[3/5]' not in capsys.readouterr().out
    assert 30<=clock[0]<30.3


@pytest.mark.parametrize('second,first,expected',[
    ('TCP [::1]:40961 [::1]:3031 ESTABLISHED 712', '0', 'PID 712'),
    ('TCP 127.0.0.1:40961 10.2.3.4:3031 SYN_SENT 81', '0', 'PID 81'),
    ('TCP 127.0.0.1:40961 10.2.3.4:3031 CLOSE_WAIT 82', '0', 'PID 82'),
    ('TCP [::]:8446 [::]:0 LISTENING 123', '0', 'PID 123'),
    ('TCP [::1]:40961 [::1]:3031 TIME_WAIT 0', '1', '复查未取得 PID'),
    ('', '0', '连接表不完整'),
    ('TCP [::1]:40961 [::1]:3031 ESTABLISHED', '0', 'TCP 表不完整'),
])
def test_check_catches_new_owners_and_incomplete_table(monkeypatch,second,first,expected):
    monkeypatch.setattr(console,'capture',lambda cmd:first if 'local_rpc' in str(cmd) else console.RELEASE)
    monkeypatch.setattr(console,'NODE',console.ROOT/'AR200-start.cmd')
    monkeypatch.setattr(console.subprocess,'check_output',lambda *a,**kw:second.encode())
    with pytest.raises(ValueError,match=expected) as failure:
        console.check()
    assert '10.2.3.4' not in str(failure.value)


@pytest.mark.parametrize('output', ['not-json','[]','{"test":["private"]}','{"VPN":["10.0.0.1"]}'])
def test_unavailable_network_has_local_hint_without_dump(monkeypatch,output):
    monkeypatch.setattr(console,'capture',lambda args:output)
    with pytest.raises(ValueError,match='ipconfig') as failure:
        console.local_lans()
    assert output not in str(failure.value)


@pytest.mark.parametrize('code,expected',[
    ('CERT_HAS_EXPIRED','有效期'),('CERT_NOT_YET_VALID','时间'),
    ('ERR_TLS_CERT_ALTNAME_INVALID','地址'),('CreateSelfSigned','证书生成'),
    ('ERR_OSSL_PEM_NO_START_LINE','证书生成'),('tls-error','TLS'),
])
def test_certificate_failures_are_redacted(monkeypatch,code,expected):
    monkeypatch.setattr(console,'proxy_env',lambda:{})
    def failed(args,**kwargs):
        assert '--lab' not in args
        return console.subprocess.CompletedProcess(args,1,(code+' private').encode())
    monkeypatch.setattr(console.subprocess,'run',failed)
    with pytest.raises(ValueError,match=expected) as failure:
        console.check_https()
    assert 'private' not in str(failure.value)


def test_verified_proxy_prints_only_certificate_digest(tmp_path,monkeypatch,capsys):
    import msvcrt
    from types import SimpleNamespace
    child=SimpleNamespace(pid=42,poll=lambda:None)
    digest=':'.join(['AB']*32)
    (tmp_path/'https.log').write_bytes(
        f't listening {{ address: secret }} {digest}\r\nt verified\r\n'.encode())
    monkeypatch.setattr(msvcrt,'kbhit',lambda:True)
    monkeypatch.setattr(msvcrt,'getwch',lambda:'q')
    console.wait_console(tmp_path,child,child,'127.0.0.1')
    text=capsys.readouterr().out
    assert digest in text and 'SHA-256' in text and 'secret' not in text
