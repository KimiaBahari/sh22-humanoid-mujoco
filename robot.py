"""Thin wrapper around the MuJoCo model of the SH-22 humanoid (22 actuated joints)
+ a small numerical inverse-kinematics solver for the two legs."""
import numpy as np
import mujoco
import config as C


class Robot:
    def __init__(self, xml=C.SCENE_XML):
        self.m = mujoco.MjModel.from_xml_path(xml)
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.nu = m.nu
        self.names = [m.actuator(i).name for i in range(m.nu)]
        jid = m.actuator_trnid[:, 0]
        self.qadr = m.jnt_qposadr[jid]          # index of each joint in qpos
        self.vadr = m.jnt_dofadr[jid]           # index of each joint in qvel
        self.tau_max = m.actuator_ctrlrange[:, 1].copy()
        self.leg_idx = {"L": np.arange(0, 5), "R": np.arange(5, 10)}
        self.arm_idx = {"L": np.arange(10, 15), "R": np.arange(15, 20)}
        self.neck_idx = np.arange(20, 22)
        self.foot_body = {"L": m.body("left_foot").id, "R": m.body("right_foot").id}
        self.pelvis_body = m.body("pelvis").id
        self.mass = m.body_mass.sum()
        self.leg_dofs = {s: self.vadr[self.leg_idx[s]] for s in "LR"}
        for s in "LR":                      # extra viscous damping on the legs (integrated implicitly by MuJoCo)
            m.dof_damping[self.leg_dofs[s]] += C.LEG_DAMPING
        self.q_lo = m.jnt_range[jid, 0].copy()
        self.q_hi = m.jnt_range[jid, 1].copy()

    def joint_pos(self):  return self.d.qpos[self.qadr].copy()
    def joint_vel(self):  return self.d.qvel[self.vadr].copy()
    def com(self):        return self.d.subtree_com[0].copy()

    def com_vel(self):
        mujoco.mj_subtreeVel(self.m, self.d)
        return self.d.subtree_linvel[0].copy()

    def pelvis_rpy(self):
        w, x, y, z = self.d.qpos[3:7]
        roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
        yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        return roll, pitch, yaw

    def foot_force(self):
        f = {"L": 0.0, "R": 0.0}
        buf = np.zeros(6)
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            b1, b2 = self.m.geom_bodyid[c.geom1], self.m.geom_bodyid[c.geom2]
            for s in "LR":
                if self.foot_body[s] in (b1, b2):
                    mujoco.mj_contactForce(self.m, self.d, i, buf)
                    f[s] += buf[0]
        return f

    def set_pose(self, pelvis_pos, q_joints, quat=(1, 0, 0, 0)):
        self.d.qpos[0:3] = pelvis_pos
        self.d.qpos[3:7] = quat
        self.d.qpos[self.qadr] = q_joints
        self.d.qvel[:] = 0
        mujoco.mj_forward(self.m, self.d)


class LegIK:
    """Damped-least-squares IK: given the pelvis pose, find the 10 leg joint angles that put both
    ankles at the requested pose (position + orientation).  Works on its own MjData copy."""

    def __init__(self, robot):
        self.r = robot
        self.dk = mujoco.MjData(robot.m)

    def solve(self, pelvis_pos, targets, q_init, pelvis_pitch=0.0, iters=12, lam=1e-3):
        r, dk, m = self.r, self.dk, self.r.m
        q = q_init.copy()
        dk.qpos[0:3] = pelvis_pos
        dk.qpos[3:7] = [np.cos(pelvis_pitch / 2), 0, np.sin(pelvis_pitch / 2), 0]
        for _ in range(iters):
            dk.qpos[r.qadr] = q
            mujoco.mj_kinematics(m, dk)
            mujoco.mj_comPos(m, dk)
            max_err = 0.0
            for side in "LR":
                pos_t, R_t = targets[side]
                b = r.foot_body[side]
                e_p = pos_t - dk.xpos[b]
                R_c = dk.xmat[b].reshape(3, 3)
                e_r = 0.5 * sum(np.cross(R_c[:, i], R_t[:, i]) for i in range(3))
                e = np.concatenate([e_p, e_r])
                max_err = max(max_err, np.abs(e).max())
                jp = np.zeros((3, m.nv)); jr = np.zeros((3, m.nv))
                mujoco.mj_jacBody(m, dk, jp, jr, b)
                J = np.vstack([jp, jr])[:, r.leg_dofs[side]]            # 6 x 5
                dq = J.T @ np.linalg.solve(J @ J.T + lam * np.eye(6), e)
                idx = r.leg_idx[side]
                q[idx] = np.clip(q[idx] + dq, r.q_lo[idx], r.q_hi[idx])
            if max_err < 1e-5:
                break
        dk.qpos[r.qadr] = q
        mujoco.mj_kinematics(m, dk)
        mujoco.mj_comPos(m, dk)
        return q, dk.subtree_com[0].copy()
