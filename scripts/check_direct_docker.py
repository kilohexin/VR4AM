"""Offline-only complete XR/WS chain for a freshly assembled V1.1 package."""
import argparse
import os
import asyncio
from pathlib import Path
import shutil
import socket
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
HOST='127.0.0.1'
PORT=8791


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--container',required=True)
    parser.add_argument('--rc',action='store_true')
    args=parser.parse_args()
    # Avoid CPU oversubscription on the small 6x6 Jacobian solves.
    os.environ['OPENBLAS_NUM_THREADS']='1'
    if sys.platform=='win32':
        # Same process-only priority as the synthetic XR sender on this host.
        import ctypes
        k=ctypes.windll.kernel32
        if not k.SetPriorityClass(ctypes.c_void_p(-1),0x8000):
            raise ctypes.WinError()
    sys.path.insert(0,str(ROOT))
    if args.rc:
        from scripts.prepare_v11_rc import build
    else:
        from scripts.prepare_v11_field import build
    package=build(ROOT/'web/.tmp')
    print('PACKAGE',package,flush=True)
    BACK=package/'backend'
    WEB=ROOT/'web'
    sys.path[:0]=[str(BACK),str(ROOT/'backend')]
    os.environ['VR4ARM_CONFIG']=str(ROOT/'config/default.yaml')
    from candidates.docker_sweep import check
    from app.digital_twin.docker_runtime import create_docker_app
    from app.control.docker_grasp_session import SWEEP_MAX_ACCELERATION
    from app.commissioning.qpc_event_loop import new_qpc_loop
    import uvicorn
    identity=check(args.container)
    print('V11 Docker only',identity['container_id'],HOST,PORT,flush=True)
    node=shutil.which('node')
    if not node:
        raise ValueError('node_missing')
    async def serve(listener):
        app=create_docker_app(package/'web/dist',fixed_grasp_vr=True,arm_sweep_vr=True,
            arm_sweep_acceleration_radps2=9.,arm_sweep_acceleration_cap=SWEEP_MAX_ACCELERATION,
            arm_sweep_aligned_feedback=True,arm_sweep_joint_speed_radps=1.5,
            arm_sweep_sideways_lead_mm=18,docker_test_container=identity['container_id'])
        server=uvicorn.Server(uvicorn.Config(app,host=HOST,port=PORT,log_level='warning'))
        runner=asyncio.create_task(server.serve(sockets=[listener]))
        try:
            while not server.started:
                if runner.done():
                    await runner
                    raise RuntimeError('startup_failed')
                await asyncio.sleep(.02)
            a=app.state.backend
            if not a._docker_native or a._docker_admission['container_id']!=identity['container_id']:
                raise ValueError('wrong_docker_identity')
            a.direct_docker=True
            import time
            checks=[]
            health=a._position_health
            def timed_health(binding):
                start=time.perf_counter_ns()
                try:
                    health(binding)
                finally:
                    checks.append((time.perf_counter_ns()-start)/1e6)
            a._position_health=timed_health
            a._stop_rpc_timeout_s=3.
            a._stop_verification_ns=1_000_000_000
            for scenario in ('--direct-chain','--direct-rejoin'):
                await asyncio.to_thread(subprocess.run,[node,'scripts/checkDockerXR.mjs',str(PORT),
                    '--fixed-grasp','--arm-sweep',scenario,*(['--rc-tools'] if args.rc else [])],
                    cwd=WEB,timeout=180,check=True)
                if (app.state.teleop_owner is not None or a._latched_fault
                        or a._motion_calls.unknown_methods or a._snapshot_calls.unknown_methods):
                    raise RuntimeError('cannot_rejoin')

        finally:
            if 'checks' in locals() and checks:
                checks.sort()
                print('HEALTH count median p95 max total_ms',len(checks),checks[len(checks)//2],
                      checks[int(.95*len(checks))],checks[-1],sum(checks))
            server.should_exit=True
            await runner
            a=app.state.backend
            print('CLOSED',app.state.teleop_owner is None,a._latched_fault,
                  a._motion_calls.unknown_methods,a._snapshot_calls.unknown_methods)
            if (app.state.teleop_owner is not None or a._latched_fault or a._motion_calls.unknown_methods
                    or a._snapshot_calls.unknown_methods or a._motion_calls.tasks or a._snapshot_calls.tasks):
                raise RuntimeError('final_status_unverified')
    with socket.socket() as listener,asyncio.Runner(loop_factory=new_qpc_loop) as loop:
        listener.bind((HOST,PORT))
        listener.listen(8)
        loop.run(serve(listener))


if __name__=='__main__':
    main()
