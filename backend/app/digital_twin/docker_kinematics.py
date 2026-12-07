"""Nominal FK for the admitted official simulator; controller IK stays native."""
import math
import numpy as np
from scipy.spatial.transform import Rotation

from app.commissioning.native_jog_mdh import MdhTool, _A, _ALPHA, _D
from app.robots.lebai_codec import pose_from_lebai,pose_to_lebai,joint_vector
from app.schemas.messages import Pose

PROBES=((0.,-.7853981633974483,1.5707963267948966,-.7853981633974483,1.5707963267948966,0.),
    (.2,-.6,1.2,-.7,1.3,.1),(-.3,-.8,1.4,-.4,1.5,-.2))


def nominal_forward_batch(joints, tool):
    """Match the scalar nominal MDH transform for each Docker path sample."""
    q = np.asarray(joints, dtype=float)
    if (q.ndim != 2 or q.shape[1] != 6 or not len(q) or not np.isfinite(q).all()
            or type(tool) is not MdhTool):
        raise ValueError("invalid_docker_fk_batch")
    transforms = np.broadcast_to(np.eye(4), (len(q), 4, 4))
    for theta, d, a, alpha in zip(q.T, _D, _A, _ALPHA, strict=True):
        ct, st = np.cos(theta), np.sin(theta)
        ca, sa = math.cos(alpha), math.sin(alpha)
        link = np.zeros_like(transforms)
        link[:, 0, 0], link[:, 0, 1], link[:, 0, 3] = ct, -st, a
        link[:, 1, 0], link[:, 1, 1], link[:, 1, 2], link[:, 1, 3] = st*ca, ct*ca, -sa, -d*sa
        link[:, 2, 0], link[:, 2, 1], link[:, 2, 2], link[:, 2, 3] = st*sa, ct*sa, ca, d*ca
        link[:, 3, 3] = 1.
        transforms = transforms @ link
    tcp = np.eye(4)
    tcp[:3, 3] = tool.translation_m
    tcp[:3, :3] = Rotation.from_quat(tool.rotation_xyzw).as_matrix()
    transforms = transforms @ tcp
    if not np.isfinite(transforms).all():
        raise ValueError("invalid_docker_fk_batch")
    return zip(transforms[:, :3, 3], Rotation.from_matrix(transforms[:, :3, :3]).as_quat(), strict=True)


class _VerifiedLocalFK:
    def __init__(self,native,model):self.native=native;self.model=model
    def __getattr__(self,name):return getattr(self.native,name)
    async def kinematics_forward(self,q):
        p,r=self.model.forward(joint_vector(q,'local_fk'))
        return pose_to_lebai(Pose(p=p,q=r))


async def admit_local_fk(native,model,*,check=lambda:None):
    # These are mathematical queries only. A disagreement never changes the
    # controller model/tool or falls back to a different endpoint.
    for q in PROBES:
        check()
        reported=pose_from_lebai(await native.kinematics_forward(list(q)))
        check()
        p,r=model.forward(q)
        dot=min(1.,abs(sum(a*b for a,b in zip(reported.q,r))))
        if math.dist(reported.p,p)>1e-6 or 2*math.acos(dot)>1e-5:
            raise ValueError('docker_local_fk_model_mismatch')
    return _VerifiedLocalFK(native,model)
