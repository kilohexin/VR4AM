"""AR60 spatial smooth isolated field trial. No server, SDK initialization or connection in preview."""
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts import run_finite_position_web as web

def main(argv=None):
    args=list(sys.argv[1:] if argv is None else argv)
    return web.main(['--continuous-sweep','--operator-confirmed-ready-return','--grasp-controls',*args],ar60=True)

if __name__=='__main__':
    raise SystemExit(main())
