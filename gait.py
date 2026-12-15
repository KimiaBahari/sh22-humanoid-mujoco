"""Walking pattern generator: LIPM + capture-point foot placement.

Physics used (Linear Inverted Pendulum, height z_c, w = sqrt(g/z_c)):
    x(t)  = x0 cosh(w t) + v0/w sinh(w t)
    v(t)  = x0 w sinh(w t) + v0 cosh(w t)
    capture point  xi = x + v/w
Every step the next foot is placed at   xi_end - b   where b is the offset that
makes the desired speed v_des a periodic orbit  (b = v_des/w (1 - tanh(wT/2)) ).
Lateral direction uses the same law with the desired step width.
"""
import numpy as np
import config as C
from robot import Robot, LegIK


def fb_pad(fb):
    return np.array([fb[0], fb[1], 0.0])


def minjerk(s):
    s = np.clip(s, 0.0, 1.0)
    return 10 * s**3 - 15 * s**4 + 6 * s**5


class Walker:
    def __init__(self, robot, ik, q_stand, pelvis0, params=None):
        self.r, self.ik = robot, ik
        self.p = dict(C.WALK if params is None else params)
        self.q = q_stand.copy()
        self.q_nom = q_stand.copy()
        self.pelvis_off = pelvis0 - robot.com()      # pelvis - COM (updated from IK)
        W = C.FOOT_WIDTH
        self.foot = {"L": np.array([0.0, W / 2]), "R": np.array([0.0, -W / 2])}   # ankle xy (world)
        self.sw_z = 0.0
        self.v_cmd = 0.0
        self.stance = "L"
        self.state = "shift"          # shift -> walk
        self.t = 0.0                  # time inside current phase
        self.T_shift = 1.6
        self.n_steps = 0
        self.w = {"L": 0.5, "R": 0.5}      # share of the robot weight carried by each foot
        self.k = {"L": 1.0, "R": 1.0}      # 1 = foot on the ground (stiff), 0 = in the air
        self.com_ref = robot.com()
        self.e_int = np.zeros(2)
        self.xb_adapt = 0.0          # integral correction of the foot placement (speed regulation)
        self.v_f = 0.0
        self.log = []

    # ------------------------------------------------------------------
    def _w(self):
        return np.sqrt(C.G / self.p["z_c"])

    def _sigma(self):
        return -1.0 if self.stance == "L" else 1.0

    def _plan(self, x_rel, v_rel, T_rem):
        """capture-point foot placement (ankle xy in world) from the COM state relative to the stance ZMP."""
        w, T = self._w(), self.p["T"]
        ch, sh = np.cosh(w * T_rem), np.sinh(w * T_rem)
        x_end = x_rel * ch + v_rel / w * sh
        v_end = x_rel * w * sh + v_rel * ch
        xi = x_end + v_end / w                       # capture point at the end of the step
        th = np.tanh(w * T / 2)
        px = xi[0] - self.v_cmd / w * (1 - th)       # sagittal: periodic orbit of speed v_cmd
        px = np.clip(px + self.p.get("xb", 0.0) + self.xb_adapt, -0.25, 0.40)
        sg = self._sigma()                           # lateral: u = sg*(y - y_stance)
        u_p = sg * xi[1] + self.p["width"] / 2 * (1 - th)
        u_p = np.clip(u_p, 0.14, self.p["max_width"])
        return self.zmp + np.array([px, sg * u_p]) - np.array([C.ZMP_X_OFF, 0.0])

    def _begin_step(self):
        """called when a new single-support phase starts."""
        r = self.r
        com, vel = r.com(), r.com_vel()
        if self.n_steps >= 2:        # integral speed regulation: too slow -> put the foot less far forward
            self.v_f = 0.6 * self.v_f + 0.4 * vel[0]
            self.xb_adapt = float(np.clip(self.xb_adapt + self.p.get("k_speed", 0.25) * (self.v_f - self.v_cmd), -0.08, 0.08))
        self.zmp = self.foot[self.stance] + np.array([C.ZMP_X_OFF, 0.0])
        self.x0 = com[:2] - self.zmp
        self.v0 = vel[:2].copy()
        self.swing = "R" if self.stance == "L" else "L"
        self.sw_start = self.foot[self.swing].copy()
        self.sw_target = self._plan(self.x0, self.v0, self.p["T"])
        self.t = 0.0

    # ------------------------------------------------------------------
    def update(self, dt, v_cmd):
        self.v_cmd = v_cmd
        r, p = self.r, self.p
        w, T = self._w(), p["T"]
        z_c = p["z_c"]
        if self.state == "shift":
            # move the COM over the stance foot (left), feet fixed
            s = minjerk(self.t / self.T_shift)
            zmp = self.foot["L"] + np.array([C.ZMP_X_OFF, 0.0])
            start = np.array([C.ZMP_X_OFF, 0.0])
            tgt = zmp + np.array([0.0, -p["init_u"]])
            com_xy = start * (1 - s) + tgt * s
            feet = {"L": self.foot["L"], "R": self.foot["R"]}
            zsw = {"L": 0.0, "R": 0.0}
            self.w = {"L": 0.5 + 0.5 * s, "R": 0.5 - 0.5 * s}
            self.t += dt
            if self.t >= self.T_shift:
                self.state = "walk"
                self._begin_step()
        if self.state == "walk":
            tau = self.t
            if tau < 0.6 * T:      # keep correcting the landing point with the measured state
                tgt = self._plan(r.com()[:2] - self.zmp, r.com_vel()[:2], T - tau)
                self.sw_target = 0.8 * self.sw_target + 0.2 * tgt
            ch, sh = np.cosh(w * tau), np.sinh(w * tau)
            com_xy = self.zmp + self.x0 * ch + self.v0 / w * sh
            # swing foot
            Tsw = p.get("sw_ratio", 0.82) * T
            s = tau / Tsw
            ms = minjerk(s)
            xy = self.sw_start * (1 - ms) + self.sw_target * ms
            z = p["swing_h"] * np.sin(np.pi * np.clip(s, 0, 1)) ** 1.0 if s < 1 else 0.0
            feet = {self.stance: self.foot[self.stance], self.swing: xy}
            zsw = {self.stance: 0.0, self.swing: z}
            self.foot[self.swing] = xy
            ds = np.clip((tau - Tsw) / (T - Tsw), 0, 1)           # weight moves to the landed foot
            w_sw = ds * ds * (3 - 2 * ds)
            self.w = {self.stance: 1 - w_sw, self.swing: w_sw}
            self.t += dt
            if self.t >= T:
                self.foot[self.swing] = self.sw_target.copy()
                self.stance = self.swing
                self.n_steps += 1
                self._begin_step()
        self.k = {s: float(np.clip(1.0 - zsw[s] / 0.015, 0.0, 1.0)) for s in "LR"}
        # ---- IK for the pelvis & feet
        com_ref = np.array([com_xy[0], com_xy[1], z_c])
        # ---- balance feedback: PID on the measured COM (acts like the 'ankle strategy')
        com_m, vel_m = r.com(), r.com_vel()
        v_ref = (com_ref[:2] - self.com_ref[:2]) / dt
        e = com_ref[:2] - com_m[:2]
        self.e_int = np.clip(self.e_int + e * dt, -0.05, 0.05)
        fb = p["kp_c"] * e + p["kd_c"] * (v_ref - vel_m[:2]) + p["ki_c"] * self.e_int
        pel = com_ref + self.pelvis_off
        pel[:2] += fb
        tg = {s: (np.array([feet[s][0], feet[s][1], C.ANKLE_Z + zsw[s]]), np.eye(3)) for s in "LR"}
        pitch_cmd = p.get("kpitch", 0.0) * r.pelvis_rpy()[1]
        self.q, com_dk = self.ik.solve(pel, tg, self.q, pelvis_pitch=pitch_cmd, iters=8)
        self.pelvis_off = pel - fb_pad(fb) - com_dk
        self.com_ref = com_ref
        # ---- arm swing (opposite arm moves with opposite leg)
        dx = self.foot["L"][0] - self.foot["R"][0]
        a = np.clip(1.6 * dx, -0.6, 0.6)
        qa = self.q.copy()
        qa[self.r.arm_idx["L"][0]] = self.q_nom[self.r.arm_idx["L"][0]] + a
        qa[self.r.arm_idx["R"][0]] = self.q_nom[self.r.arm_idx["R"][0]] - a
        self.q = qa
        return self.q
