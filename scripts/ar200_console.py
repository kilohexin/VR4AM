"""Operator console for the independent field package. No live action by default."""
from datetime import datetime, timedelta, UTC
from contextlib import contextmanager
from pathlib import Path
import argparse
import hashlib
import ipaddress
import json
import math
import os
import re
import shutil
import subprocess
import sys
import threading
import time

ROOT=Path(__file__).resolve().parents[1]
RELEASE='2fb74db8b14c2ed49d9cea49b646321916ef4e13b297b207668326a8a0ac56ae'
APP=ROOT/'web/.tmp'/('field200-'+RELEASE[:12])
PY=APP/'.venv/Scripts/python.exe'
RO_CONFIG_SHA='08b3094d911c7b9fffe058904a81be0d691dec3e48f09dd53998dce5f3150143'
PROFILE='v11-step-fixed-200-050'
J1_CAP=.50
V11_CONFIRM=('I_APPROVE_REAL_TOWARDJ_GRIP_SESSION_ONE_READY_MOVEJ_PER_OPERATOR_CONFIRMED_PREPARE'
             '_V11_J1_SPRINT_200_050_REJOIN_WITH_CLAW_TOOL_SPIN_AND_GRASP_POSES_AR60_SPATIAL_SMOOTH_V1')
NODE=Path('D:/nodejs/node.exe')
PRIVATE_PWSH=Path.home()/'.cache/codex-runtimes/codex-primary-runtime/dependencies/native/powershell/pwsh.exe'
REJOIN='same_browser_after_verified_disconnect'


@contextmanager
def launch_lock(path):
    import msvcrt
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('a+b') as f:
        f.seek(0)
        try:
            msvcrt.locking(f.fileno(),msvcrt.LK_NBLCK,1)
        except OSError as e:
            raise ValueError('已有启动窗口，请返回原窗口查看地址或按 Q 退出') from e
        try:
            yield
        finally:
            f.seek(0)
            msvcrt.locking(f.fileno(),msvcrt.LK_UNLCK,1)


def lan_choices(interfaces):
    valid=set()
    ranges=[ipaddress.ip_network(t) for t in ('10.0.0.0/8','172.16.0.0/12','192.168.0.0/16')]
    for name, addresses in interfaces.items():
        if any(t in name.lower() for t in ('vethernet','virtual','vmware','docker','loopback','wsl','vpn')):
            continue
        for address in addresses:
            ip=ipaddress.ip_address(address)
            if ip.version==4 and any(ip in block for block in ranges):
                valid.add(str(ip))
    return sorted(valid)


def local_lans():
    try:
        interfaces=json.loads(capture([NODE,'-p',
            "JSON.stringify(Object.fromEntries(Object.entries(require('os').networkInterfaces()).map("
            "([name,ips])=>[name,ips.filter(a=>!a.internal&&a.family==='IPv4').map(a=>a.address)])))"]))
        choices=lan_choices(interfaces)
    except (OSError,subprocess.SubprocessError,ValueError,TypeError,AttributeError) as e:
        raise ValueError('无法读取本机网卡，请检查 Node，用 ipconfig 核对 Wi-Fi 的 IPv4 地址。') from e
    require(choices,'未发现可用的实验室局域网地址。用 ipconfig 核对 Wi-Fi 私有 IPv4，排除虚拟网卡、VPN 和 169.254 自分配地址。')
    return choices


def choose_lan():
    choices=local_lans()
    if len(choices)==1:
        lan=choices[0]
    else:
        print('可选地址', '  '.join(f'{i}. {addr}' for i,addr in enumerate(choices,1)))
        i=input('输入头显所在 Wi-Fi 对应的序号 > ').strip()
        require(i in {str(n) for n in range(1,len(choices)+1)},'已取消')
        lan=choices[int(i)-1]
    print(f'本次将使用 https://{lan}:8446/ ，请核对头显和电脑在同一可信局域网。')
    print('如头显打不开，核对 Wi-Fi 客户端隔离和防火墙的 8446 入站规则。8769 仅供本机使用。')
    return lan


def require(ok,why):
    if not ok:
        raise ValueError(why)


def status(*parts):
    # Losing the terminal must never interrupt the normal shutdown handshake.
    try:
        print(*parts,flush=True)
    except (OSError,ValueError):
        pass


@contextmanager
def waiting(label):
    """Report blocking local checks without polling the device or changing timeouts."""
    started=time.monotonic()
    done=threading.Event()
    def tick():
        while not done.wait(5):
            status(f'  {label}，已等待 {time.monotonic()-started:.0f} 秒…')
    try:
        threading.Thread(target=tick,daemon=True).start()
    except RuntimeError:
        pass  # Progress output is optional. In particular, never skip backend.wait.
    try:
        yield
    finally:
        done.set()


def log_hint(name,text):
    """Print only recognised symptoms, never an SDK traceback or key material."""
    port='8446' if name=='https.log' else '8769'
    if 'WinError 64' in text and 'Accept failed on a socket' in text:
        return '8769 接收连接失败（WinError 64）。检查 backend.log 中监听后的报错，核对本机回环网络及安全软件记录。'
    if 'pwsh.exe' in text and 'ENOENT' in text:
        return '找不到 PowerShell 7（pwsh.exe）。检查安装路径和启动器的备用路径，Windows PowerShell 5 不能替代。'
    if any(code in text for code in ('CERT_HAS_EXPIRED','CERT_NOT_YET_VALID','ERR_CERT_DATE_INVALID')):
        return '8446 证书有效期异常。请核对电脑和头显时间，勿忽略证书错误。'
    if 'ERR_TLS_CERT_ALTNAME_INVALID' in text or 'cert.checkIP' in text:
        return '8446 证书与地址不匹配。请核对当前 Wi-Fi 地址和本轮网址，勿沿用旧书签。'
    if any(code in text for code in ('CreateSelfSigned','CertificateRequest','PrivateKeyPem','ERR_OSSL_')):
        return '8446 临时证书生成或加载失败。请核对 PowerShell 7、Node 和本机证书策略。'
    if any(code in text for code in ('SELF_SIGNED_CERT','ERR_SSL_','tls-error','ERR_TLS_')):
        return '8446 TLS 握手失败。请核对本轮网址、证书指纹、头显信任状态和系统时间。'
    if any(code in text for code in ('EADDRINUSE','10048','address already in use','already in use by another')):
        return f'{port} 端口被占用。用 netstat -ano 查监听 PID，在任务管理器核对进程，勿强杀控制程序。'
    if 'EADDRNOTAVAIL' in text or 'Object.values(networkInterfaces())' in text:
        return '所选地址可能已失效。用 ipconfig 核对电脑当前 Wi-Fi 地址和头显网络。'
    if 'EACCES' in text or 'WinError 10013' in text:
        return f'访问被拒绝。检查 {port} 的系统保留端口和安全软件记录。'
    if 'sdk_timeout:get_motion_state' in text:
        return 'get_motion_state 读取超时，状态未知。核对控制器状态和设备网络，勿复位或重试。'
    if 'ECONNREFUSED' in text and '8769' in text:
        return '网页访问本机 8769 被拒绝。核对 backend.log 中的后端退出或监听异常。'
    if 'ERR_MODULE_NOT_FOUND' in text or 'MODULE_NOT_FOUND' in text:
        return '网页依赖缺失。核对 Node 和 web/node_modules 中的 Vite 安装。'
    return ''


def report_problem(d,problem):
    status('【启动或运行中断】',problem)
    status('本轮记录目录',d)
    for name in ('backend.log','https.log'):
        try:
            with (d/name).open('rb') as log:
                log.seek(max(0,log.seek(0,2)-32768))
                hint=log_hint(name,log.read().decode('utf8','replace'))
        except OSError:
            continue
        if hint:
            status('排查',name,hint)
            return
    status('排查　日志未定位具体原因。先看 backend.log 的 8769 监听和身份请求，再看 https.log 的 8446 证书及监听记录。')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def ensure_package():
    # Check bytes with the project interpreter before invoking the staged one.
    sys.path.insert(0,str(ROOT))
    from scripts.prepare_v11_field import install
    APP.parent.mkdir(parents=True,exist_ok=True)
    require(install(APP.parent,RELEASE)==APP,'现场包校验失败')
    print('版本文件已核验',APP)


def capture(args):
    return subprocess.check_output(args,cwd=APP,encoding='utf8',stdin=subprocess.DEVNULL,timeout=45).strip()


def proxy_env():
    env=os.environ.copy()
    shell=shutil.which('pwsh.exe')
    exe=Path(shell) if shell else PRIVATE_PWSH
    require(exe.is_file(),'找不到 PowerShell 7，无法生成 8446 证书，请先检查本机运行环境')
    env['PATH']=str(exe.parent)+os.pathsep+env.get('PATH','')
    return env


def check_https():
    # Without --lab the pinned proxy serves the UI only on an ephemeral
    # loopback port. It checks its own certificate and closes before READ.
    print('正在本机自检证书和网页，不访问设备…')
    try:
        result=subprocess.run([NODE,APP/'web/scripts/ar60Proxy.mjs'],cwd=APP,
            env=proxy_env(),stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,timeout=40)
    except (OSError,subprocess.SubprocessError) as e:
        raise ValueError('本地 HTTPS 自检无法启动或超时，尚未开始设备预检。检查 Node、PowerShell 7 和临时证书生成。') from e
    if result.returncode or b' verified' not in result.stdout:
        hint=log_hint('https.log',result.stdout.decode('utf8','replace'))
        raise ValueError('本地 HTTPS 自检失败，尚未开始设备预检。'+(hint or '请检查 Node、PowerShell 7、Vite 和网页文件。'))
    print('本地 HTTPS 自检通过，临时端口已关闭。头显证书信任与网络可达性仍需现场确认。')


def cmd(name):
    return [PY,'-I','-X','utf8',APP/'scripts'/name]


def check():
    step='核对冻结包文件，请检查本机运行包及 Python 环境'
    try:
        require(capture(cmd('check_ar60_release.py')+['--release-id'])==RELEASE,
                '独立包版本不符，请核对启动目录和版本号，勿混用旧包。')
        step='读取本机 3031 设备连接表，请检查 netstat 是否可用'
        rpc=capture(cmd('local_rpc_connections.py'))
        require(NODE.is_file(),f'找不到 Node，请核对 {NODE}')
        step='检查本机监听端口，请检查 netstat 是否可用'
        table=subprocess.check_output(['netstat.exe','-ano'],cwd=APP,timeout=5).decode('ascii','ignore')
    except (OSError,subprocess.SubprocessError) as e:
        raise ValueError(f'本机检查失败或超时。{step}。') from e
    require(rpc.isascii() and rpc.isdecimal() and table.strip(),'本机连接表不完整，无法确认 SDK 与端口占用，请检查 netstat。')
    busy=[]
    for row in map(str.split,table.splitlines()):
        if not row or row[0]!='TCP':
            continue
        require(len(row)==5 and row[4].isdigit(),'本机 TCP 表不完整，无法确认 SDK 与端口占用。')
        local,remote=row[1].split(':')[-1],row[2].split(':')[-1]
        pid=row[4] if len(row)>4 and row[4].isdigit() else '未知'
        if row[3] in ('LISTEN','LISTENING') and local in ('8769','8446'):
            busy.append(f'本机 {local} 已被占用（PID {pid}）')
        if row[3] in ('ESTABLISHED','SYN_SENT','SYN_SEND','CLOSE_WAIT') and remote=='3031':
            busy.append(f'疑似 SDK 占用，远端 3031 连接尚未释放（PID {pid}）')
    # The earlier RPC check remains authoritative even if the owner just exited.
    if rpc!='0' and not any('远端 3031' in item for item in busy):
        busy.append('首次检查发现远端 3031 连接，疑似 SDK 占用，复查未取得 PID')
    if busy:
        raise ValueError('，'.join(busy)+'。请在任务管理器「详细信息」核对 PID，确认停稳后从原控制端正常退出，勿强杀进程。')
    status('本机未发现 8769 / 8446 监听或远端 3031 SDK 连接。此检查不覆盖其他电脑。')


def files():
    locations=json.loads((ROOT/'.tmp/ar200-site.json').read_bytes())
    paths={}
    for name in ('readonly','control','ready'):
        config=locations[name]
        path=Path(config['file']).resolve(strict=True)
        require(path.is_relative_to(ROOT.parent) and sha(path)==config['sha256'],'本机配置已变化')
        paths[name]=path
    require(sha(paths['readonly'])==RO_CONFIG_SHA,'只读配置不符')
    return paths,locations['device']


def expires():
    return (datetime.now(UTC)+timedelta(minutes=9)).strftime('%Y-%m-%dT%H:%M:%SZ')


def preview(argv,path):
    raw=capture(argv)
    result=json.loads(raw)
    if path:
        with path.open('x',encoding='utf8') as f:
            f.write(raw)
    return result


def consent(text):
    require(sys.stdin.isatty() and input('输入 '+text+' 确认，其他输入退出 > ').strip()==text,'已取消')


def read_once(d,p,device):
    argv=cmd('real_robot_readonly_kinematics.py')+['--config',p['readonly'],'--survey','jog-jacobian',
          '--output',d/'readonly','--authorization-expires-utc',expires()]
    path=d/'readonly-preview.json'
    row=preview(argv,path)
    require(row['target_ip']==device and row['scope']=='one_readonly_jog_jacobian_no_robot_writes'
            and row['allowed_writes']==[] and row['max_connections']==1 and row['max_fk_calls']==13
            and row['max_ik_calls']==0 and row['max_total_calls_including_connect']==29,'只读范围不符')
    print('目标',device,'请确认设备 IDLE、空载静止、工具未变、无其他控制端、现场净空且掌握急停。')
    print('本次预检范围',path)
    print('一次只读连接，最多 29 次调用，13 次 FK，零写入。异常不重试。')
    consent('READ')
    check()
    subprocess.run(argv+['--execute-once','--approved-preview',path,'--approved-preview-sha256',sha(path),
        '--confirm','I_APPROVE_ONE_READONLY_JOG_JACOBIAN_SURVEY_NO_ROBOT_WRITES'],cwd=APP,check=True)


def review(d,p,device,save=False):
    check()
    report=d/'readonly/result.json'
    r=json.loads(report.read_bytes())
    a=json.loads((d/'readonly/admission.json').read_bytes())['scope']
    require(a['target_ip']==device and a['allowed_writes']==[] and a['config_sha256']==RO_CONFIG_SHA
            and r['complete'] and r['feedback_fk_consistent'] and r['jacobian_collected']
            and not r['pending_remote_result_unknown'] and not r['motion_authorized']
            and r['initial']['state']==r['final']['state']=='IDLE'
            and all(x['outcome']=='returned' for x in r['calls']),'预检未通过')
    path=d/'ar-preview.json'
    argv=cmd('run_v11_field.py')+['--config',p['control'],'--reference-survey',report,
            '--ready-pose',p['ready'],'--output',d/'ar','--expires-utc',expires()]
    row=preview(argv,path if save else None)
    require(row['ar60_release_id']==RELEASE,'启动预览与发行包版本不一致，请核对运行文件清单，勿重试连接。')
    require(row['lead_profile']==PROFILE and row['v11_survey_current']
            and row['plan_period_ms']==100 and not row.get('kinematics_observer')
            and row['stop_limits_ms']==[3000,300,1000]
            and row['stop_pending_ms']==1000 and row['release_policy']=='single_verified_stop'
            and row['reverse_policy']=='fixed_origin_step_brake'
            and row['pair_wait_ms']==180 and row['pair_drain_ms']==60
            and row['connection_task_timeout_ms']==1000
            and row['stop_task_timeout_ms']==1000
            and row['extended_j1_limit_rad']==J1_CAP
            and row['side_lead_mm']==200 and row['translation_lead_mm']==60
            and row['max_movej_per_prepare']==1 and row['max_control_sessions']==1
            and row['browser_rejoin']==REJOIN and row['max_browser_owners_at_once']==1
            and row['session_end']=='operator_end_or_unverified_cleanup'
            and row['automatic_browser_reconnect'] is False
            and row['max_joint_acceleration_radps2']>=9 and not (d/'ar').exists(),'预检或版本不适用')
    q=row['settings_binding']['teleop_ready_q']
    err=max(abs(x-y) for x,y in zip(q,r['final']['q'],strict=True))
    print('IDLE，预检通过。与准备位最大关节差 %.2f°。'%math.degrees(err))
    print('J1 单次上限 0.50 rad 且弧长不超过 200 mm，其他轴 60 mm，100 ms，35 ms 订阅关闭。')
    print('B 组请在网页连接后、解锁前选择 1.5 rad/s、9 rad/s²、1×，核对已生效。')
    return argv,path


def manual():
    require(sys.stdin.isatty(),'仅允许现场交互运行')
    check()
    p,device=files()
    check_https()
    lan=choose_lan()
    d=APP/'.tmp'/datetime.now(UTC).strftime('manual-%Y%m%dT%H%M%S%fZ')
    d.mkdir(parents=True,exist_ok=False)
    print('本轮记录',d)
    read_once(d,p,device)
    argv,path=review(d,p,device,True)
    print('准备启动一次完整入口，本轮仅做空载 B 组跟随。请核对预览',path)
    print('仅在可信隔离实验室网络使用。确认静止、回位和扫动全程净空，操作者掌握急停。')
    print('A 解锁，再按 A 确认回位。B 为软件停止。松手可继续运动，仿真余程曾超过 17 cm。')
    print('仅按当次授权测试，夹爪限已确认的空载开合，不自转、不切姿。退出后关闭控制标签页。')
    print('仅限同一操作者和同一浏览器。正常断开后保留设备连接，可刷新再连接，每次重新解锁。')
    print('按 Q 结束本轮。现场条件改变请立即结束。请确认预检全程静止、无异常，授权本轮使用。')
    consent('AR200')
    status('[1/5] 已收到 AR200，复核冻结包、设备连接占用和 8769 / 8446 端口。')
    status('本轮记录目录',d)
    with waiting('正在核对本机版本与端口'):
        check()
    args=argv+['--approved-preview',path,'--expected-preview-sha256',sha(path),'--confirm',V11_CONFIRM,'--execute']
    status('请保持窗口打开，等本机 HTTPS 自检就绪后再连接头显。')
    supervise(d,args,lan)


def verify_backend(d,backend):
    from urllib.request import build_opener,ProxyHandler
    opener=build_opener(ProxyHandler({}))
    # 先等 uvicorn 自己打印监听并让监听稳定下来再连：刚绑定就接入的连接会让 proactor 的
    # accept 报 WinError 64，而 CPython 随后直接关掉监听 socket，后端从此不再接受连接。
    status(f'[2/5] 后端 PID {backend.pid}，等待本机 8769 监听，最长 30 秒。')
    with waiting('等待 8769 监听，详见 backend.log'):
        deadline=time.monotonic()+30
        while time.monotonic()<deadline:
            code=backend.poll()
            require(code is None,f'后端在监听 8769 前退出，退出码 {code}，请查看 backend.log。')
            if 'Uvicorn running on' in (d/'backend.log').read_text(encoding='utf8',errors='replace'):
                break
            time.sleep(.2)
        else:
            raise ValueError('30 秒内未看到 8769 监听记录。请检查 backend.log 的应用初始化和绑定信息。')
    status('[3/5] 后端已报告监听。等待 2 秒后核对版本及会话状态，请求超时为 5 秒。')
    time.sleep(2.)
    try:
        with opener.open('http://127.0.0.1:8769/control/identity',timeout=5) as f:
            identity=json.load(f)
    except OSError as e:
        reason=getattr(e,'reason',e)
        detail='等待响应超时' if isinstance(reason,TimeoutError) else (
            '连接被拒绝' if isinstance(reason,ConnectionRefusedError) else type(e).__name__)
        raise ValueError(f'8769 身份请求失败（{detail}）。请核对 backend.log 中的监听和 /control/identity 响应。') from e
    except ValueError as e:
        raise ValueError('8769 未返回有效的身份信息。请核对本机后端和端口。') from e
    require(isinstance(identity,dict) and all(k in identity for k in (
            'ar60_release_id','lead_profile','browser_rejoin','extended_j1_limit_rad',
            'stop_verification_ms','plan_period_ms','session_owned','kinematics_subscription',
            'latched_fault','control_fault')),'8769 返回的身份字段不完整，请核对后端版本。')
    require(not identity['latched_fault'] and not identity['control_fault'],
            '后端报告故障。请确认现场静止，保留记录，勿复位或重试。')
    require(not identity['session_owned'],'控制权已被占用。请检查头显中原控制标签页和连接状态。')
    require(identity['ar60_release_id']==RELEASE and identity['lead_profile']==PROFILE
            and identity['browser_rejoin']==REJOIN
            and identity['extended_j1_limit_rad']==J1_CAP
            and identity['stop_verification_ms']==1000 and identity['plan_period_ms']==100
            and not identity['kinematics_subscription'],'后端版本或参数不符，请核对冻结包 '+RELEASE[:12]+'。')
    status('[4/5] 后端核验通过，启动 8446 网页、生成证书并进行本机 HTTPS 自检。')


def start_proxy(d,lan):
    with (d/'https.log').open('xb') as log:
        return subprocess.Popen([NODE,APP/'web/scripts/ar60Proxy.mjs','--lab',str(lan)],
                             cwd=APP,env=proxy_env(),stdin=subprocess.PIPE,stdout=log,stderr=subprocess.STDOUT)


def wait_console(d,backend,proxy,lan):
    import msvcrt
    status(f'  网页 PID {proxy.pid}，等待上限约 20 秒，详见 https.log。')
    started=time.monotonic()
    for i in range(100):
        code=proxy.poll()
        require(code is None,f'8446 网页进程退出，退出码 {code}。请检查 https.log。')
        require(backend.poll() is None,'网页启动时 8769 后端已退出，请检查 backend.log。')
        log=(d/'https.log').read_bytes()
        if b' verified' in log:
            status(f'[5/5] 本机 HTTPS 自检就绪 https://{lan}:8446/  请用同一网络的头显打开，保持此窗口开启。')
            fingerprint=re.search(rb' listening [^\r\n]* ((?:[A-F0-9]{2}:){31}[A-F0-9]{2})\r?$',log,re.M)
            if fingerprint:
                status('本轮临时证书 SHA-256',fingerprint[1].decode('ascii'))
            status('证书每次启动重新生成。指纹不符或无法核实时请勿继续，勿关闭浏览器证书检查。')
            break
        if i and i%25==0:
            phase='已监听，等待本机 HTTPS 响应' if b' listening ' in log else '等待网页进程报告监听'
            status(f'  8446 {phase}，已等待 {time.monotonic()-started:.0f} 秒…')
        time.sleep(.2)
    else:
        raise ValueError('8446 自检超时。'+('已报告监听，请核对证书和本机 HTTPS 响应。'
                         if b' listening ' in log else '未看到监听记录，请检查网络地址和网页依赖。'))
    print('仅退出 AR 不会释放网页占用。正常断开后，同一浏览器可刷新再连接。结束时先断开，再在此按 Q。')
    while backend.poll() is None:
        require(proxy.poll() is None,'网页服务已退出，正在结束本轮')
        if msvcrt.kbhit() and msvcrt.getwch().lower()=='q':
            break
        time.sleep(.2)


def verify_close(state,code):
    if (state.get('latched_fault') or state.get('control_fault') or state.get('snapshot_unknown')
            or state.get('motion_unknown') or state.get('write_failed')):
        raise ValueError('会话结束异常，设备故障或读写未确认。请现场确认静止并查阅 ar/web-result.json，勿重试。')
    require(code==0 and state.get('owner_cleanup_failed') is False
        and state.get('cleanup_unresolved') is False and state.get('write_failed') is False
        and state.get('motion_unknown')==[] and state.get('snapshot_unknown')==[]
        and state.get('native_entries',{}).get('connect')==1
        and state.get('native_connection_release_verified',True) is True
        and state.get('pending_tasks_at_process_exit')==0
        and 'control_fault' in state and 'latched_fault' in state,
        '会话结束异常，收尾记录不完整或任务未结束。请按现场流程确认静止，不要重试。')
    require(capture(cmd('local_rpc_connections.py'))=='0','仍有设备连接占用，请查明来源，不要重启。')


def supervise(d,args,lan):
    status('  端口检查通过，正在创建后端进程…')
    try:
        with (d/'backend.log').open('xb') as log:
            backend=subprocess.Popen(args,cwd=APP,stdin=subprocess.PIPE,stdout=log,stderr=subprocess.STDOUT)
    except OSError as e:
        raise ValueError(f'创建后端失败（{type(e).__name__}），请检查冻结包 Python 和记录目录写权限 {d}') from e
    proxy=problem=None
    try:
        verify_backend(d,backend)
        proxy=start_proxy(d,lan)
        wait_console(d,backend,proxy,lan)
    except (Exception,KeyboardInterrupt) as error:
        problem=error
    finally:
        # Closing the pipe requests the ordinary recorded close even on failed
        # startup. Never force-kill the control process or silently relaunch it.
        backend.stdin.close()
        try:
            if problem is not None:
                report_problem(d,problem)
            status('【收尾】已请求后端退出，最多等待 40 秒。请勿关窗或重复启动。')
            try:
                with waiting('等待后端退出'):
                    code=backend.wait(timeout=40)
            except subprocess.TimeoutExpired as e:
                raise ValueError(f'后端 PID {backend.pid} 未确认退出。请核对设备和进程，勿重新启动。') from e
        finally:
            if proxy is not None:
                proxy.stdin.close()
                try:
                    proxy.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proxy.terminate()
                    proxy.wait(timeout=5)
    # Even a failed proxy or an interrupted launch may have reached the SDK.
    try:
        state=json.loads((d/'ar/web-result.json').read_bytes())
        require(isinstance(state,dict),'退出记录格式异常')
        verify_close(state,code)
    except (OSError,ValueError,subprocess.SubprocessError) as e:
        raise ValueError(f'未能核实完整收尾，请确认设备静止，勿重试。记录目录 {d}。{e}') from e
    if problem is not None:
        print('退出记录完整，设备连接已释放，请目视确认停稳。')
        raise problem
    print('后端已退出，请目视确认机械臂及夹爪停稳。')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    group=parser.add_mutually_exclusive_group()
    group.add_argument('--manual',action='store_true')
    group.add_argument('--verify-package',action='store_true',help='Verify or restore offline, no server or SDK')
    group.add_argument('--check-startup',action='store_true',help='Local files and ephemeral HTTPS test only, no SDK')
    group.add_argument('--review',type=Path,help='Read existing evidence only, no connection or server')
    args=parser.parse_args()
    try:
        print('V1.1 · J1 0.50 rad · 200 mm ·',PROFILE,RELEASE[:12])
        if args.manual or args.verify_package or args.check_startup:
            with launch_lock(ROOT/'.tmp/ar200-launch.lock'):
                ensure_package()
                if args.check_startup:
                    check()
                    files()
                    status('本机可选局域网 IPv4',*local_lans())
                    check_https()
                    print('配置及启动依赖已核对，未连接设备。')
                if args.manual:
                    manual()
        elif args.review:
            review(args.review.resolve(),*files())
        else:
            check()
            files()
            print('本机检查通过，未连接设备。')
    except (Exception,KeyboardInterrupt) as e:
        print('流程中止',e)
        print('若已启动服务，请先确认设备静止与连接状态，保留日志，不要自动重启。')
        sys.exit(1)
