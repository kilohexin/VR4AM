"""V1.1 Docker only. Run build_v11_offline.py and build its web stage first."""
import argparse
import os
import asyncio
from pathlib import Path
import shutil
import socket
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
BACK=ROOT/'.tmp/v11/backend'
WEB=ROOT/'web/.tmp/v11'
HOST='127.0.0.1'
PORT=8791


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--container',required=True)
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--verify',action='store_true')
    mode.add_argument('--run',action='store_true')
    args=parser.parse_args()
    if not (BACK/'candidates/v11.py').is_file() or not (WEB/'dist/index.html').is_file():
        raise ValueError('build_required')
    sys.path.insert(0,str(BACK))
    os.environ['VR4ARM_CONFIG']=str(BACK.parent/'config/default.yaml')
    from candidates.docker_sweep import check
    from app.digital_twin.docker_runtime import create_docker_app
    from app.control.docker_grasp_session import SWEEP_MAX_ACCELERATION
    from app.commissioning.qpc_event_loop import new_qpc_loop
    import uvicorn
    identity=check(args.container)
    print('V11 Docker only',identity['container_id'],HOST,PORT,flush=True)
    if not (args.verify or args.run):
        return
    node=shutil.which('node')
    if args.verify and not node:
        raise ValueError('node_missing')
    async def serve(listener):
        app=create_docker_app(WEB/'dist',fixed_grasp_vr=True,arm_sweep_vr=True,
            arm_sweep_acceleration_radps2=5.,arm_sweep_acceleration_cap=SWEEP_MAX_ACCELERATION,
            arm_sweep_aligned_feedback=True,arm_sweep_joint_speed_radps=1.5,
            arm_sweep_sideways_lead_mm=18,docker_test_container=identity['container_id'])
        server=uvicorn.Server(uvicorn.Config(app,host=HOST,port=PORT,log_level='warning'))
        runner=asyncio.create_task(server.serve(sockets=[listener]))
        try:
            if args.verify:
                while not server.started:
                    if runner.done():
                        await runner
                        raise RuntimeError('startup_failed')
                    await asyncio.sleep(.02)
                await asyncio.to_thread(subprocess.run,[node,'scripts/checkDockerXR.mjs',str(PORT),
                    '--fixed-grasp','--arm-sweep','--v11'],cwd=WEB,timeout=180,check=True)
            else:
                await runner
        finally:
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
