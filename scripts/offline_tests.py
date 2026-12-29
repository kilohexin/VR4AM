"""Only in-memory clients and local files for this test runner."""
import sys,os,socket
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
os.chdir(ROOT)
sys.path.insert(0,str(ROOT/'backend'))
def deny(event,args):
    if event in ('socket.bind','socket.connect') and args[1][0] in ('127.0.0.1','::1'):
        frame=sys._getframe(1)
        if frame.f_code is not socket.socketpair.__code__:
            frame=frame.f_back  # A site-mock test wraps socket.connect to reject non-loopback.
        if frame and frame.f_code is socket.socketpair.__code__:
            listener=frame.f_locals['lsock']
            if event=='socket.bind' and args[0] is listener and args[1][1]==0:
                return
            if event=='socket.connect' and args[1]==listener.getsockname()[:2]:
                return
    if event in ('socket.connect','socket.bind','socket.getaddrinfo','socket.sendto') or (
        event=='import' and args[0].split('.')[0]=='lebai_sdk'):
        raise AssertionError('no socket or native SDK in offline tests')
sys.addaudithook(deny)
if sys.argv[1:2]==['--v11-package']:
    # Run the assembled control code in this process, never the live launcher.
    package=Path(sys.argv[2]).resolve(strict=True)
    if (package.parent!=(ROOT/'web/.tmp').resolve() or not package.name.startswith('field200-')
            or not (package/'backend/app/v11/field_session.py').is_file()):
        raise ValueError('expected local V1.1 package')
    sys.path.insert(0,str(package/'backend'))
    # pytest's pythonpath=["."] can put the original backend ahead of the
    # assembled copy. Bind the package before pytest changes sys.path.
    import app
    if Path(app.__file__).resolve()!=(package/'backend/app/__init__.py'):
        raise RuntimeError('wrong offline test package')
    os.environ['FIELD_TEST_PACKAGE']=str(package)
    del sys.argv[1:3]
else:
    os.environ.pop('FIELD_TEST_PACKAGE',None)
import pytest

targets = sys.argv[1:] or [
    "backend/tests/control/test_real_arm_sweep.py",
    "backend/tests/control/test_ar60_smooth.py",
    "backend/tests/control/test_ar60.py",
    "backend/tests/control/test_real_grasp_controls.py",
    "backend/tests/api/test_finite_position_ws.py",
    "backend/tests/api/test_operator_jobs.py",
    "backend/tests/scripts/test_ar60_entry.py",
    "backend/tests/scripts/test_finite_position_web_entry.py",
    "backend/tests/robots/test_finite_position_web.py",
    "backend/tests/control/test_prepare_before_arm.py",
    "backend/tests/control/test_offline_position_prepare_scheduler.py",
    "backend/tests/control/test_robot_control.py",
    "backend/tests/scripts/test_ar60_audit.py"
]
raise SystemExit(pytest.main(['-p','no:cacheprovider','-q','--tb=short',*targets]))
