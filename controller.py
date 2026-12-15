"""Joint torque controller.

Arms + waist (no ground contact):  computed torque / inverse dynamics
    tau = M_aa(q) * a_cmd + h(q, qdot)          a_cmd = qdd_ref + Kp e + Kd edot
Legs (they carry the whole robot):  stiff PD + physics feed-forward  (blended with computed torque
                                    for a leg that is in the air)
    tau = Kp e + Kd edot + h(q, qdot) - J_c^T f_c
    (the inertia seen by an ankle is only the foot, so inertia-scaled gains would make the
     ankle almost limp -> fixed stiffness in Nm/rad is used instead)

h          : Coriolis + centrifugal + gravity torques   (d.qfrc_bias)
J_c^T f_c  : torque the ground pushes into the joints.  f_c is *planned*, not measured: the robot weight
             m*g is shared between the feet by the weights w_L, w_R given by the gait generator
             (feeding back the measured contact force would remove the stiffness of the ankle).
"""
import numpy as np
import mujoco
import config as C


class ComputedTorque:
    def __init__(self, robot):
        self.r = robot
        n = robot.nu
        # computed-torque part (acceleration gains)
        wn = np.full(n, C.WN_ARM)
        for s in "LR":
            wn[robot.leg_idx[s]] = C.WN_SWING
        self.Kp_a = wn ** 2
        self.Kd_a = 2 * C.ZETA * wn
        # PD part for the legs (Nm/rad, Nm s/rad)  order: hip_p, hip_r, hip_y, knee, ankle_p, ankle_r
        self.Kp = np.zeros(n); self.Kd = np.zeros(n)
        for s in "LR":
            self.Kp[robot.leg_idx[s]] = C.LEG_KP
            self.Kd[robot.leg_idx[s]] = C.LEG_KD
        self.is_leg = np.zeros(n, bool)
        for s in "LR":
            self.is_leg[robot.leg_idx[s]] = True
        self.M = np.zeros((robot.m.nv, robot.m.nv))

    def ground_torque(self, w):
        """J_c^T f_c for a vertical force w_s*m*g applied at the middle of each sole."""
        r = self.r
        m, d = r.m, r.d
        tau = np.zeros(r.nu)
        f = np.array([0.0, 0.0, 1.0]) * r.mass * C.G
        for s in "LR":
            if w[s] <= 0:
                continue
            b = r.foot_body[s]
            p = d.xpos[b] + d.xmat[b].reshape(3, 3) @ np.array(C.SOLE_OFFSET)
            jp = np.zeros((3, m.nv))
            mujoco.mj_jac(m, d, jp, None, p, b)
            tau += w[s] * (jp[:, r.vadr].T @ f)
        return tau

    def __call__(self, q_ref, qd_ref=None, qdd_ref=None, w=None, k=None):
        r = self.r
        m, d = r.m, r.d
        qd_ref = np.zeros(r.nu) if qd_ref is None else qd_ref
        qdd_ref = np.zeros(r.nu) if qdd_ref is None else qdd_ref
        q, qd = r.joint_pos(), r.joint_vel()
        e, ed = q_ref - q, qd_ref - qd
        v = r.vadr
        try:                                   # newer MuJoCo: mj_fullM(m, d, dst)
            mujoco.mj_fullM(m, d, self.M)
        except TypeError:                      # older MuJoCo (3.0-3.4): mj_fullM(m, dst, qM)
            mujoco.mj_fullM(m, self.M, d.qM)
        h = d.qfrc_bias[v]
        w = {"L": 0.5, "R": 0.5} if w is None else w
        k = {"L": 1.0, "R": 1.0} if k is None else k
        tau_c = self.ground_torque(w)
        a_cmd = qdd_ref + self.Kp_a * e + self.Kd_a * ed
        damp = r.m.dof_damping[v] * qd                            # cancel the model's viscous damping
        tau_ct = self.M[np.ix_(v, v)] @ a_cmd + h + damp          # computed torque (arms, waist, swing leg)
        tau_leg = self.Kp * e + self.Kd * ed + h - tau_c          # stiff PD + feed-forward (legs)
        # loaded leg -> stiff PD + feed-forward ;  free (swing) leg -> computed torque.  Blend by load share.
        wv = np.zeros(r.nu)
        for s in "LR":
            wv[r.leg_idx[s]] = k[s]                      # 1 = foot on the ground, 0 = foot in the air
        wv = np.where(self.is_leg, wv, 0.0)
        tau = wv * tau_leg + (1 - wv) * tau_ct
        return np.clip(tau, -r.tau_max, r.tau_max)
