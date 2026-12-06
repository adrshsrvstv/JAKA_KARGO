"""Study B IK for the Kargo 50 right arm with Pinocchio (robot model) + Pink (QP differential IK).
TCP (arm_r_tcp, flange face centre) at a target point, its z axis (flange normal) along +x of base_link
(straight into the rack). roll_free=False also fixes the rotation about that axis (R_LEVEL: gripper level,
upright or upside down). Moving joints: torso (body_j1, body_j2) and arm_rj1..7."""
import numpy as np
import pinocchio as pin
import pink
from pink.tasks import FrameTask, PostureTask

ACTIVE = ["body_j1", "body_j2"] + [f"arm_rj{i}" for i in range(1, 8)]
TIP = "arm_r_tcp"
R_GOAL = np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])   # columns x, y, z; z = +x of base_link
# Gripper level (fingers in line with the flange arm, joint-7 axis vertical as at the zero pose), upright or upside down.
# TCP z = +x (into the rack); TCP x = -link7 z (the joint-7 axis) = +z (upright) or -z (upside down) of base_link.
R_LEVEL = [np.array([[0., 0., 1.], [0., -1., 0.], [1., 0., 0.]]),
           np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])]

class FlangeIK:
    def __init__(self, urdf_path, roll_free=True):
        self.roll_free = roll_free
        full = pin.buildModelFromUrdf(str(urdf_path))
        lock = [full.getJointId(n) for n in full.names[1:] if n not in ACTIVE]
        self.model = pin.buildReducedModel(full, lock, pin.neutral(full))
        self.data = self.model.createData()
        assert [n for n in self.model.names[1:]] == ACTIVE, list(self.model.names)
        self.fid = self.model.getFrameId(TIP)
        self.lo, self.hi = self.model.lowerPositionLimit.copy(), self.model.upperPositionLimit.copy()
        self.task = FrameTask(TIP, position_cost=1.0,
                              orientation_cost=np.array([1.0, 1.0, 0.0]) if roll_free else 1.0)
        self.posture = PostureTask(cost=1e-3)

    def tip(self, q):
        pin.framesForwardKinematics(self.model, self.data, q)
        return self.data.oMf[self.fid]

    def solve(self, target, q0, iters=200, dt=0.1, pos_tol=0.002, ang_tol=np.radians(0.5), R=R_GOAL):
        """-> (q, ok). q0: start configuration (joint order ACTIVE)."""
        q = np.clip(np.asarray(q0, float), self.lo, self.hi)
        conf = pink.Configuration(self.model, self.data, q)
        self.task.set_target(pin.SE3(R, np.asarray(target, float)))
        self.posture.set_target(q)
        for _ in range(iters):
            v = pink.solve_ik(conf, [self.task, self.posture], dt, solver="daqp", safety_break=False)
            conf.integrate_inplace(v, dt)
            M = conf.get_transform_frame_to_world(TIP)
            pe = np.linalg.norm(M.translation - target)
            ang = (np.arccos(np.clip(M.rotation[0, 2], -1, 1)) if self.roll_free else
                   np.arccos(np.clip((np.trace(R.T @ M.rotation) - 1) / 2, -1, 1)))
            if pe < pos_tol and ang < ang_tol:
                return conf.q.copy(), True
        return conf.q.copy(), False
