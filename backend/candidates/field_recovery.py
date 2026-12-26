"""V1.1-only recovery policy. No I/O or movement authorization."""
import math

from app.robots.finite_position_plan import angle

RECOVERY_RAD = math.radians(3)
TASK_BUDGET_NS = 1_000_000_000
INDEPENDENT_READS = frozenset(('connection', 'stop_completion', 'stop_verification'))


def recovery_error(session, sample):
    return max(angle(pose.q,session.orientation_at(session.grasp_pose,pose.p))
               for pose in (sample.actual_tcp,sample.target_tcp))


def correction_path_ok(errors, normal_limit):
    # Two five-point branches, from actual and target joints. Neither may
    # widen the initial error outside normal tolerance. Both end inside it.
    if len(errors)!=10 or not all(math.isfinite(e) and 0<=e<=RECOVERY_RAD for e in errors):
        return False
    for branch in (errors[:5],errors[5:]):
        if branch[-1]>normal_limit:
            return False
        if any(new>max(old,normal_limit)+1e-9 for old,new in zip(branch,branch[1:])):
            return False
    return True
