"""PD-based whole-body show (the controller that kept the old arm-only show stable).

The robot stands on both feet with a nearly straight-knee posture and the stiff joint-PD controller of
controller.py holds the legs.  The choreography (show_wbc.SHOW: weight shifts, squat, bounce, sway, bow, arms, neck)
is turned into joint trajectories like this:

    for every 20 ms of the show
        arms / neck           <- choreography
        COM target            <- standing COM + choreography offset  (squat gain applied to the height)
        pelvis pitch          <- choreography (bow)
        legs                  <- inverse kinematics with both feet flat on the ground, the pelvis position being
                                 iterated until the COM sits at the target (quasi-static balance)

If a pose cannot be reached (joint limits, reach) the whole choreography amplitude is reduced (scale 1.0 -> 0.8 -> 0.6 -> 0.4)
and a message tells which scale was used.  Requires MuJoCo (uses LegIK).
"""
import numpy as np
import config as C
import show_wbc as SW


class ShowPD:
    def __init__(self, robot, ik, q_nom, pel_nom, squat_gain=1.6, dt_tab=0.02, scales=(1.0, 0.8, 0.6, 0.4), verbose=True, force_scale=None, ch=None, duration=None):
        self.r, self.ik = robot, ik
        self.q_nom, self.pel_nom = q_nom.copy(), pel_nom.copy()
        self.squat_gain, self.dt = squat_gain, dt_tab
        self.ch = ch if ch is not None else SW.ShowWBC(robot, None, q_nom)    # choreography functions only
        W = C.FOOT_WIDTH
        self.tg = {"L": (np.array([0, W / 2, C.ANKLE_Z]), np.eye(3)), "R": (np.array([0, -W / 2, C.ANKLE_Z]), np.eye(3))}
        self.leg_mask = np.zeros(robot.nu, bool)
        for s in "LR":
            self.leg_mask[robot.leg_idx[s]] = True
        _, self.com_nom = ik.solve(pel_nom, self.tg, q_nom, iters=40)
        self.duration = float(duration) if duration is not None else SW.show_duration()
        self.scale_used, self.com_err_mm, self.foot_err_mm = None, None, None
        if ch is None:
            self.seg_group = np.zeros(len(SW.SHOW), int); groups = SW.GROUPS
            for g, (a, b, _) in enumerate(groups):
                self.seg_group[a:b + 1] = g
        else:                                                   # custom choreography: one group
            self.seg_group = np.zeros(len(ch.starts) - 1, int); groups = [(0, 0, "all")]
        if force_scale is not None:                    # scalar -> same amplitude everywhere, list of 5 -> one amplitude per choreography group
            fs = [float(force_scale)] * len(groups) if np.isscalar(force_scale) else [float(x) for x in force_scale]
            scales = (fs,)
        else:
            scales = [[float(s)] * len(groups) for s in scales]
        for sc in scales:
            Q, Yc, e_com, e_foot = self._build(sc)
            if verbose:
                print(f"  show IK scale {sc}: max COM error {1000*e_com:.1f} mm, max foot error {1000*e_foot:.1f} mm")
            if force_scale is not None or (e_com < 0.006 and e_foot < 0.003):
                break
        else:
            if verbose:
                print("  WARNING: no scale reached the tolerances; using the smallest one.")
        self.scale_used, self.com_err_mm, self.foot_err_mm = sc, 1000 * e_com, 1000 * e_foot
        self.Q, self.Yc = Q, Yc
        QD = np.gradient(Q, self.dt, axis=0)
        k = np.ones(5) / 5.0
        sm = lambda A: np.column_stack([np.convolve(A[:, j], k, mode="same") for j in range(A.shape[1])])
        QD = sm(QD)
        QDD = np.clip(sm(np.gradient(QD, self.dt, axis=0)), -50, 50)
        self.QD, self.QDD = QD, QDD
        self.n = len(Q)

    def _build(self, scale):
        r, ik, K = self.r, self.ik, SW.TIME_SCALE
        n = int(np.ceil(self.duration / self.dt)) + 1
        gs = np.asarray(scale, float)
        q, pel = self.q_nom.copy(), self.pel_nom.copy()
        Q = np.zeros((n, r.nu)); Yc = np.zeros(n)
        worst_com = worst_foot = 0.0
        for k in range(n):
            t = k * self.dt
            qa = self.ch.q_ref(t * K)
            q[~self.leg_mask] = qa[~self.leg_mask]
            kseg = int(np.clip(np.searchsorted(self.ch.starts, t * K, side="right") - 1, 0, len(self.seg_group) - 1))
            sg = gs[self.seg_group[kseg]]                # groups start and end at zero offset, so switching scale is continuous
            o = self.ch.com_offset(t * K) * np.array([sg, sg, sg * self.squat_gain])
            pitch = sg * float(self.ch.pel_pitch(t * K)[0])
            com_t = self.com_nom + o
            for _ in range(4):
                q, com = ik.solve(pel, self.tg, q, pelvis_pitch=pitch, iters=30)
                pel = pel + (com_t - com)
            q, com = ik.solve(pel, self.tg, q, pelvis_pitch=pitch, iters=30)
            worst_com = max(worst_com, float(np.linalg.norm(com - com_t)))
            for s in "LR":
                worst_foot = max(worst_foot, float(np.linalg.norm(ik.dk.xpos[r.foot_body[s]] - self.tg[s][0])))
            Q[k] = q; Yc[k] = com_t[1]
        return Q, Yc, worst_com, worst_foot

    def ref(self, t):
        """(q, qd, qdd, w) at show time t (seconds, 0 = start of the choreography)"""
        x = np.clip(t / self.dt, 0, self.n - 1.001)
        i = int(x); f = x - i
        lerp = lambda A: A[i] * (1 - f) + A[i + 1] * f
        wL = float(np.clip(0.5 + lerp(self.Yc[:, None])[0] / C.FOOT_WIDTH, 0.2, 0.8))
        return lerp(self.Q), lerp(self.QD), lerp(self.QDD), {"L": wL, "R": 1.0 - wL}


class SquatChoreo:
    """Stand -> squat down (3 s) -> hold (2 s) -> stand up (3 s); arms and neck stay in the nominal pose.  Same interface as ShowWBC."""

    def __init__(self, q_nom, depth=0.20, T=(1.0, 3.0, 2.0, 3.0, 1.0)):
        self.q_nom, self.depth = q_nom.copy(), depth
        self.starts = np.concatenate([[0.0], np.cumsum(T)])
        self.T = T

    def total(self):
        return float(self.starts[-1])

    def _s(self, t):                       # 0 standing .. 1 full depth, minimum-jerk
        from planner import minjerk
        a = self.starts
        if t < a[1]: return 0.0
        if t < a[2]: return float(minjerk((t - a[1]) / self.T[1])[0])
        if t < a[3]: return 1.0
        if t < a[4]: return 1.0 - float(minjerk((t - a[3]) / self.T[3])[0])
        return 0.0

    def q_ref(self, t):
        return self.q_nom.copy()

    def com_offset(self, t):
        return np.array([0.0, 0.0, -self.depth * self._s(t)])

    def pel_pitch(self, t):
        return np.zeros(1)
