"""Whole-body torque controller (task-space inverse dynamics, solved as a small QP every control tick).

Unknowns : joint/base accelerations  a (28)  and one contact wrench w=(F,M) (6) per foot on the ground.
Physics  : M(q) a + h(q,qdot) - passive = S^T tau + sum_k J_k^T w_k       (equation of motion, h = Coriolis+gravity)
Hard constraints:
    * the 6 un-actuated base rows of the equation of motion
    * a foot that is on the ground does not accelerate        J_k a + Jdot_k qdot = 0
    * friction pyramid, Fz >= 0, centre of pressure inside the sole, |tau| <= tau_max
Soft tasks (weighted least squares):
    * COM acceleration, pelvis orientation, swing-foot pose, joint posture (arms, neck, legs)
Afterwards   tau = S ( M a + h - passive - sum J_k^T w_k )   is applied to the 22 motors.
"""
import numpy as np
import mujoco
import osqp
import scipy.sparse as sp
import config as C


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_err(R, R_d):
    return 0.5 * sum(np.cross(R[:, i], R_d[:, i]) for i in range(3))


class WholeBodyController:
    def __init__(self, robot, mu=0.6, margin=0.7):
        self.r = robot
        m = robot.m
        self.nv = m.nv
        self.dk = mujoco.MjData(m)
        self.sole = np.array(C.SOLE_OFFSET)
        self.reach_max = 0.80                      # swing-foot targets are kept within 0.80 m of the hip (leg length 0.86 m)
        self.hip_jid = {s: int(m.actuator_trnid[robot.leg_idx[s][0], 0]) for s in "LR"}
        self.mu = mu
        self.a_half = 0.14 * margin
        self.b_half = 0.05 * margin
        self.M = np.zeros((m.nv, m.nv))
        self.va = robot.vadr
        self.na = robot.nu
        self.g = dict(com=(120.0, 22.0), pel=(150.0, 24.0), foot=(500.0, 45.0), foot_ori=(300.0, 35.0),
                      post=(150.0, 24.0))
        self.w = dict(com=2000.0, pel=300.0, foot=2000.0, foot_ori=300.0, post_arm=20.0, post_leg=0.5, reg_a=1e-4, reg_w=1e-5)
        self.last_tau = np.zeros(self.na)
        self.fail = 0
        self.info = {}

    # ---------------------------------------------------------------- kinematics helpers
    def _jacs(self, data):
        r, m = self.r, self.r.m
        out = {}
        jp = np.zeros((3, m.nv))
        mujoco.mj_jacSubtreeCom(m, data, jp, 0)
        out["com"] = jp.copy()
        jr = np.zeros((3, m.nv)); jp2 = np.zeros((3, m.nv))
        mujoco.mj_jacBody(m, data, jp2, jr, r.pelvis_body)
        out["pel"] = jr.copy()
        for s in "LR":
            b = r.foot_body[s]
            p = data.xpos[b] + data.xmat[b].reshape(3, 3) @ self.sole
            jp = np.zeros((3, m.nv)); jr = np.zeros((3, m.nv))
            mujoco.mj_jacBody(m, data, jp, jr, b)           # rotational part
            mujoco.mj_jac(m, data, jp, None, p, b)          # translational part at the sole centre
            out[s] = np.vstack([jp, jr])
        return out

    def _foot_state(self, s):
        d, r = self.r.d, self.r
        b = r.foot_body[s]
        R = d.xmat[b].reshape(3, 3)
        return d.xpos[b] + R @ self.sole, R

    # ---------------------------------------------------------------- main entry
    def compute(self, ref):
        """ref keys: com=(p,v,a) or None (flight) ; contacts={'L':bool,'R':bool};
        foot={'L':(p,v,a) , ...} for feet that are not in contact; pel_pitch ; q,qd,qdd (22) ; tilt (rad, ground slope)"""
        r = self.r
        m, d, dk = r.m, r.d, self.dk
        nv, va = self.nv, self.va
        v = d.qvel.copy()
        # --- dynamics terms at the current state (mj_step1 has been called)
        try:
            mujoco.mj_fullM(m, d, self.M)
        except TypeError:
            mujoco.mj_fullM(m, self.M, d.qM)
        M = self.M
        h = d.qfrc_bias - d.qfrc_passive                 # M a + h = actuation + contact
        J1 = self._jacs(d)
        # --- Jdot*v by finite difference on a scratch data
        hh = 1e-6
        dk.qpos[:] = d.qpos
        mujoco.mj_integratePos(m, dk.qpos, v, hh)
        mujoco.mj_kinematics(m, dk); mujoco.mj_comPos(m, dk)
        J2 = self._jacs(dk)
        Jdv = {k: ((J2[k] - J1[k]) / hh) @ v for k in J1}

        contacts = [s for s in "LR" if ref["contacts"][s]]
        gated = []
        if ref.get("gate_contacts"):
            # Planned touchdown is time-based.  If the foot is physically still in the air, treating it as a support foot makes the QP
            # "push" against a ground that is not there (seen in the log: 973 N and a 1.6 m/s upward kick on the first landing with straight legs).
            # So such a foot stays a swing foot, descending below the ground, until the simulator reports real contact force.
            fzm = r.foot_force()
            ref = dict(ref); ref["foot"] = dict(ref.get("foot", {}))
            for s in list(contacts):
                p_f, _ = self._foot_state(s)
                if fzm[s] < 3.0 and p_f[2] > 0.008:
                    contacts.remove(s); gated.append(s)
                    ref["foot"][s] = (np.array([p_f[0], p_f[1], -0.03]), np.array([0.0, 0.0, -0.6]), np.zeros(3))
            if gated and not contacts:
                ref["com"] = None                      # no support at all: the COM cannot be commanded
        nc = len(contacts)
        nx = nv + 6 * nc
        rows, rhs, wts = [], [], []          # soft tasks   A x ~ b

        def add(A, b, w):
            rows.append(A); rhs.append(b); wts.append(np.full(len(b), w))

        def Aa(J):                           # task matrix acting on a only
            A = np.zeros((J.shape[0], nx)); A[:, :nv] = J; return A

        # COM
        if ref.get("com") is not None:
            p_r, v_r, a_r = ref["com"]
            p = d.subtree_com[0]; vv = J1["com"] @ v
            kp, kd = self.g["com"]
            acc = a_r + kp * (p_r - p) + kd * (v_r - vv)
            add(Aa(J1["com"]), acc - Jdv["com"], self.w["com"])
        # pelvis orientation
        Rp = d.xmat[r.pelvis_body].reshape(3, 3)
        Rd = rot_y(ref.get("pel_pitch", 0.0))
        e = rot_err(Rp, Rd); om = J1["pel"] @ v
        kp, kd = self.g["pel"]
        add(Aa(J1["pel"]), kp * e - kd * om - Jdv["pel"], self.w["pel"])
        # swing feet (feet not in contact)
        eq_rows, eq_rhs = [], []
        for s in "LR":
            p, R = self._foot_state(s)
            if s in contacts:
                continue
            fr = ref["foot"][s]
            vv = J1[s][:3] @ v
            kp, kd = self.g["foot"]
            fpos = fr[0]
            if ref.get("reach_clamp"):                  # never ask for a foot position the straightened leg cannot reach
                hip = self.r.d.xanchor[self.hip_jid[s]]
                ank = fpos - R @ self.sole
                vec = ank - hip; n_ = float(np.linalg.norm(vec))
                if n_ > self.reach_max:
                    fpos = hip + vec * (self.reach_max / n_) + R @ self.sole
            acc = fr[2] + kp * (fpos - p) + kd * (fr[1] - vv)
            add(Aa(J1[s][:3]), acc - Jdv[s][:3], self.w["foot"])
            Rd = rot_y(ref.get("tilt", 0.0))
            e = rot_err(R, Rd); om = J1[s][3:] @ v
            kp, kd = self.g["foot_ori"]
            add(Aa(J1[s][3:]), kp * e - kd * om - Jdv[s][3:], self.w["foot_ori"])
        # posture (joint space, only actuated joints)
        q, qd = r.joint_pos(), r.joint_vel()
        kp, kd = self.g["post"]
        acc = ref["qdd"] + kp * (ref["q"] - q) + kd * (ref["qd"] - qd)
        Jp = np.zeros((self.na, nv)); Jp[np.arange(self.na), va] = 1.0
        wj = np.full(self.na, self.w["post_arm"])
        for s in "LR":
            wj[r.leg_idx[s]] = self.w["post_leg"]
        add(Aa(Jp), acc, wj[0] ** 0)  # placeholder, replaced below
        wts[-1] = wj
        # regularisation
        add(Aa(np.eye(nv)), np.zeros(nv), self.w["reg_a"])
        if nc:
            Aw = np.zeros((6 * nc, nx)); Aw[:, nv:] = np.eye(6 * nc)
            add(Aw, np.zeros(6 * nc), self.w["reg_w"])
        A = np.vstack(rows); b = np.concatenate(rhs); wv = np.concatenate(wts)
        Ws = np.sqrt(wv)[:, None]
        P = sp.csc_matrix(((A * Ws).T @ (A * Ws)))
        qv = -(A * Ws).T @ (b * Ws[:, 0])

        # --- equality constraints
        Eq = np.zeros((6 + 6 * nc, nx)); Er = np.zeros(6 + 6 * nc)
        Eq[:6, :nv] = M[:6, :]
        Er[:6] = -h[:6]
        for k, s in enumerate(contacts):
            Eq[:6, nv + 6 * k: nv + 6 * k + 6] = -J1[s][:, :6].T
            Eq[6 + 6 * k: 12 + 6 * k, :nv] = J1[s]
            Er[6 + 6 * k: 12 + 6 * k] = -Jdv[s]
        # --- inequality constraints
        Ti = np.zeros((self.na, nx)); Ti[:, :nv] = M[va, :]
        for k, s in enumerate(contacts):
            Ti[:, nv + 6 * k: nv + 6 * k + 6] = -J1[s][:, va].T
        t0 = h[va]
        Ai, lo, hi = [Ti], [-r.tau_max - t0], [r.tau_max - t0]
        mu, ah, bh = self.mu, self.a_half, self.b_half
        for k in range(nc):
            o = nv + 6 * k
            def row(coef):
                rr = np.zeros(nx)
                for idx, c in coef.items():
                    rr[o + idx] = c
                return rr
            # indices: 0 Fx,1 Fy,2 Fz,3 Mx,4 My,5 Mz
            cons = [row({2: 1.0}), row({2: mu, 0: -1.0}), row({2: mu, 0: 1.0}), row({2: mu, 1: -1.0}), row({2: mu, 1: 1.0}),
                    row({2: ah, 4: 1.0}), row({2: ah, 4: -1.0}), row({2: bh, 3: -1.0}), row({2: bh, 3: 1.0}),
                    row({2: 0.02, 5: -1.0}), row({2: 0.02, 5: 1.0})]
            Ai.append(np.array(cons)); lo.append(np.zeros(len(cons))); hi.append(np.full(len(cons), np.inf))
            Ai.append(row({2: 1.0})[None, :]); lo.append(np.array([-np.inf])); hi.append(np.array([6000.0]))
        if ref.get("reach_clamp"):
            # The QP knows torque limits but not joint position limits: with near-straight legs it pushed the stance knee through its
            # limit (knee -0.42 rad in diagnose_run.py) with saturated torque.  Keep the knees at >= 0.03 rad (look-ahead 20 ms).
            kn = [r.names.index("left_knee"), r.names.index("right_knee")]
            hh = 0.02
            a_lo = np.clip(2.0 * (0.03 - q[kn] - qd[kn] * hh) / hh ** 2, -2000.0, 150.0)
            Lk = np.zeros((2, nx)); Lk[0, va[kn[0]]] = 1.0; Lk[1, va[kn[1]]] = 1.0
            Ai.append(Lk); lo.append(a_lo); hi.append(np.full(2, np.inf))
        Aall = np.vstack([Eq] + Ai)
        lo_all = np.concatenate([Er] + lo); hi_all = np.concatenate([Er] + hi)
        prob = osqp.OSQP()
        prob.setup(P, qv, sp.csc_matrix(Aall), lo_all, hi_all, verbose=False, eps_abs=1e-3, eps_rel=1e-3,
                   max_iter=8000, polish=False, warm_starting=False)
        res = prob.solve()
        if res.x is None or res.info.status_val not in (1, 2):
            self.fail += 1
            self.status = res.info.status
            return self.last_tau
        x = res.x
        a = x[:nv]
        tau = Ti @ x + t0
        self.last_tau = np.clip(tau, -r.tau_max, r.tau_max)
        self.info = dict(F={s: x[nv + 6 * k: nv + 6 * k + 3] for k, s in enumerate(contacts)}, gated=gated)
        return self.last_tau
