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
import shutil
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
RELEASE='aa26b268842233742a6024d1fb62e7d1e5c5faa9cf08cac4d59d8ec0d9d8b340'
APP=ROOT/'web/.tmp'/('field200-'+RELEASE[:12])
PY=APP/'.venv/Scripts/python.exe'
RO_CONFIG_SHA='08b3094d911c7b9fffe058904a81be0d691dec3e48f09dd53998dce5f3150143'
PROFILE='v11-glide-j1-sprint-050'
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


def choose_lan():
    interfaces=json.loads(capture([NODE,'-p',
        "JSON.stringify(Object.fromEntries(Object.entries(require('os').networkInterfaces()).map("
        "([name,ips])=>[name,ips.filter(a=>!a.internal&&a.family==='IPv4').map(a=>a.address)])))"]))
    choices=lan_choices(interfaces)
    require(choices,'未发现可用的实验室局域网地址，请先检查电脑网络')
    if len(choices)==1:
        lan=choices[0]
    else:
        print('可选地址', '  '.join(f'{i}. {addr}' for i,addr in enumerate(choices,1)))
        i=input('输入头显所在 Wi-Fi 对应的序号 > ').strip()
        require(i in {str(n) for n in range(1,len(choices)+1)},'已取消')
        lan=choices[int(i)-1]
    print(f'本次将使用 https://{lan}:8446/ ，请核对头显所在网络。')
    return lan


def require(ok,why):
    if not ok:
        raise ValueError(why)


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
    result=subprocess.run([NODE,APP/'web/scripts/ar60Proxy.mjs'],cwd=APP,
        env=proxy_env(),stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,timeout=40)
    require(result.returncode==0 and b' verified' in result.stdout,
            '本地 HTTPS 自检失败，请检查 Node、PowerShell 7、Vite 和网页文件。尚未开始设备预检。')
    print('本地 HTTPS 自检通过，临时端口已关闭。')


def cmd(name):
    return [PY,'-I','-X','utf8',APP/'scripts'/name]


def check():
    require(capture(cmd('check_ar60_release.py')+['--release-id'])==RELEASE,'独立包版本不符')
    require(capture(cmd('local_rpc_connections.py'))=='0','已有机器人连接，请先核对占用')
    require(NODE.is_file(),'找不到 Node')
    table=subprocess.check_output(['netstat.exe','-ano','-p','TCP'],cwd=APP,timeout=5).decode('ascii','ignore')
    require(not any(len(x)>3 and x[3]=='LISTENING' and x[1].split(':')[-1] in ('8769','8446')
                    for x in map(str.split,table.splitlines())), '8769 或 8446 已被占用')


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
    require(row['ar60_release_id']==RELEASE and row['lead_profile']==PROFILE and row['v11_survey_current']
            and row['plan_period_ms']==100 and not row.get('kinematics_observer')
            and row['stop_limits_ms']==[1000,300,1000]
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
    check()
    args=argv+['--approved-preview',path,'--expected-preview-sha256',sha(path),'--confirm',V11_CONFIRM,'--execute']
    print('启动期间请保持控制台打开，未显示就绪前请勿连接。')
    supervise(d,args,lan)


def verify_backend(d,backend):
    from urllib.request import build_opener,ProxyHandler
    opener=build_opener(ProxyHandler({}))
    # 先等 uvicorn 自己打印监听并让监听稳定下来再连：刚绑定就接入的连接会让 proactor 的
    # accept 报 WinError 64，而 CPython 随后直接关掉监听 socket，后端从此不再接受连接。
    deadline=time.monotonic()+30
    while time.monotonic()<deadline:
        require(backend.poll() is None,'后端退出，请查看本轮 backend.log')
        if 'Uvicorn running on' in (d/'backend.log').read_text(encoding='utf8',errors='replace'):
            time.sleep(2.)
            break
        time.sleep(.2)
    else:
        raise ValueError('后端未就绪，请保留现场并核对进程')
    with opener.open('http://127.0.0.1:8769/control/identity',timeout=5) as f:
        identity=json.load(f)
    require(identity['ar60_release_id']==RELEASE and identity['lead_profile']==PROFILE
            and identity['browser_rejoin']==REJOIN
            and identity['extended_j1_limit_rad']==J1_CAP
            and identity['stop_verification_ms']==1000 and identity['plan_period_ms']==100
            and not identity['session_owned'] and not identity['kinematics_subscription']
            and not identity['latched_fault'] and not identity['control_fault'],'后端身份或占用异常')


def start_proxy(d,lan):
    with (d/'https.log').open('xb') as log:
        return subprocess.Popen([NODE,APP/'web/scripts/ar60Proxy.mjs','--lab',str(lan)],
                             cwd=APP,env=proxy_env(),stdin=subprocess.PIPE,stdout=log,stderr=subprocess.STDOUT)


def wait_console(d,backend,proxy,lan):
    import msvcrt
    print('网页 PID',proxy.pid)
    for _ in range(100):
        require(proxy.poll() is None and backend.poll() is None,'启动中断，请核对记录及进程')
        if b' verified' in (d/'https.log').read_bytes():
            print(f'本机 HTTPS 自检就绪 https://{lan}:8446/  请及时连接，保持此窗口打开。')
            break
        time.sleep(.2)
    else:
        raise ValueError('网页未就绪，请核对记录及进程')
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
    with (d/'backend.log').open('xb') as log:
        backend=subprocess.Popen(args,cwd=APP,stdin=subprocess.PIPE,stdout=log,stderr=subprocess.STDOUT)
    proxy=problem=None
    try:
        print('后端 PID',backend.pid)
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
            try:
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
        if problem is not None:
            print('启动或运行异常',problem)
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
                    files()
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
