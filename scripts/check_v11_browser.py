"""Offline Edge exercise of the pinned UI. Only random loopback ports and a fake client."""
import asyncio
import json
import os
from pathlib import Path
import runpy
import socket
import sys
import tempfile

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts import ar200_console as console
from scripts.prepare_v11_field import change


def offline_only(event,args):
    if event=='import' and args[0].split('.')[0]=='lebai_sdk':
        raise AssertionError('real SDK forbidden')
    if event in ('socket.connect','socket.bind','socket.sendto','socket.getaddrinfo'):
        host=args[0] if event=='socket.getaddrinfo' else args[1][0]
        if host not in ('127.0.0.1','::1'):
            raise AssertionError('loopback only')


def proxy_fixture(port):
    # Derive from the proxy's self-test branch. Its lab branch is never selected.
    proxy=(console.APP/'web/scripts/ar60Proxy.mjs').read_text(encoding='utf8')
    proxy=change(proxy,"const dir=fileURLToPath(new URL('../..',import.meta.url));",
                 'const dir='+json.dumps(str(console.APP))+';')
    proxy=change(proxy,"const live=process.argv[2]==='--lab';",'const live=false;')
    proxy=change(proxy,'const server=await preview(',f"""
for(const [path,p] of Object.entries(config.preview.proxy))
  if(path.startsWith('/teleop/real/'))p.target='http://127.0.0.1:{port}';
const server=await preview(""")
    proxy=change(proxy,"live?'http://127.0.0.1:8769':'http://127.0.0.1:1'",
                 f"'http://127.0.0.1:{port}'")
    return change(proxy,'if(!live)server.close();',
                  "console.log('BROWSER_TEST_PORT',s.address().port);process.stdin.once('end',()=>process.exit(0));process.stdin.resume();")


async def main():
    if sys.argv[1:]==['--rc']:
        from scripts.prepare_v11_rc import build
        console.APP=build(ROOT/'web/.tmp')
    elif sys.argv[1:]:
        raise ValueError('unexpected argument')
    else:
        console.ensure_package()
    os.environ['FIELD_TEST_PACKAGE']=str(console.APP)
    sys.path[:0]=[str(console.APP/'backend'),str(ROOT/'backend')]
    from fastapi import FastAPI
    import uvicorn
    from app.api import teleop_ws
    from app.api.sweep_settings import install_sweep_settings
    from app.v11.field_rejoin import OperatorRun
    checks=runpy.run_path(str(ROOT/'scripts/v11_idle_checks.py'))
    control,a,c,clock=await checks['rig'](at_ready=True)
    original_disconnect=control.on_disconnect
    closed=0
    async def slow_close():
        nonlocal closed
        closed+=1
        # Make the next explicit browser click race with an unfinished close.
        # No live SDK, no change to the controller's timeouts.
        if closed in (7,13,19):
            await asyncio.sleep(.45)
        await original_disconnect()
    control.on_disconnect=slow_close
    run=OperatorRun(c.window)
    app=FastAPI()
    app.include_router(teleop_ws.router)
    app.state.control=control
    app.state.backend=a
    app.state.latest=control.latest
    app.state.teleop_owner_lock=asyncio.Lock()
    app.state.teleop_owner=None
    app.state.teleop_sender_tasks=set()
    app.state.operator_run=app.state.real_control_session_ended=run
    install_sweep_settings(app,'/control/sweep-settings',lambda a:(a.sweep_accelerations,a.sweep_joint_speeds))
    srv=uvicorn.Server(uvicorn.Config(app,host='127.0.0.1',port=0,log_level='warning',lifespan='off'))
    with socket.socket() as sock, tempfile.TemporaryDirectory(dir=console.APP.parent) as directory:
        sock.bind(('127.0.0.1',0))
        port=sock.getsockname()[1]
        assert port not in (8769,8446)
        path=Path(directory)/'loopback.mjs'
        path.write_text(proxy_fixture(port),encoding='utf8')
        serving=asyncio.create_task(srv.serve(sockets=[sock]))
        proxy=browser=None
        try:
            async with asyncio.timeout(100):
                while not srv.started:
                    if serving.done():await serving
                    await asyncio.sleep(.01)
                proxy=await asyncio.create_subprocess_exec(console.NODE,path,cwd=directory,env=console.proxy_env(),
                    stdin=asyncio.subprocess.PIPE,stdout=asyncio.subprocess.PIPE)
                while line:=await proxy.stdout.readline():
                    if line.startswith(b'BROWSER_TEST_PORT '):
                        https_port=int(line.split()[1])
                        break
                else:raise RuntimeError('offline HTTPS unavailable')
                browser=await asyncio.create_subprocess_exec(console.NODE,ROOT/'scripts/v11_browser_flow.mjs',str(https_port))
                if await browser.wait():raise RuntimeError('browser rehearsal failed')
                while app.state.teleop_owner is not None:await asyncio.sleep(.01)
                assert not run.is_set() and run.releases==26 and c.window.native_entries['connect']==1
                assert not any(n for k,n in c.window.native_entries.items()
                               if k not in c.window.READS|{'connect','stop_move'})
                print('releases=26 mock_connections=1 sdk_loaded=', 'lebai_sdk' in sys.modules)
        finally:
            if browser and browser.returncode is None:
                browser.terminate()
                await browser.wait()
            if proxy:
                proxy.stdin.close()
                try: await asyncio.wait_for(proxy.wait(),5)
                except TimeoutError:
                    proxy.terminate()
                    await proxy.wait()
            srv.should_exit=True
            await serving
            await a.disconnect()


if __name__=='__main__':
    sys.addaudithook(offline_only)
    asyncio.run(main())
