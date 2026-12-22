"""Reference generators (what the whole-body controller must track).

WalkPlanner : linear inverted pendulum + capture-point foot placement (always one foot on the ground,
              short double support)
RunPlanner  : see below (added later)
Every update returns a `ref` dict for WholeBodyController.compute().
"""
import numpy as np
import config as C


def minjerk(s):
    s = np.clip(s, 0.0, 1.0)
    return 10 * s**3 - 15 * s**4 + 6 * s**5, 30 * s**2 - 60 * s**3 + 30 * s**4, 60 * s - 180 * s**2 + 120 * s**3


class WalkPlanner:
    def __init__(self, robot, wbc, q_nom, params):
        self.r, self.wbc = robot, wbc
        self.p = dict(params)
        self.q_nom = q_nom.copy()
        self.foot = {s: wbc._foot_state(s)[0][:2].copy() for s in "LR"}
        self.com0 = robot.com().copy()
        self.z_c = self.com0[2]
        self.stance = "L"
        self.state = "shift"
        self.t = 0.0
        self.T_shift = 1.2
        self.n_steps = 0
        self.xb_adapt = 0.0
        self.v_f = 0.0
        self.v_cmd = 0.0
        self.swing = "R"
        self.zmp = self.foot["L"].copy()
        self.x0 = np.zeros(2); self.v0 = np.zeros(2)
        self.sw_start = self.foot["R"].copy(); self.sw_target = self.foot["R"].copy()

    def _w(self):
        return np.sqrt(C.G / self.z_c)

    def _sigma(self):
        return -1.0 if self.stance == "L" else 1.0

    def _plan(self, x_rel, v_rel, T_rem):
        w, T = self._w(), self.p["T"]
        ch, sh = np.cosh(w * T_rem), np.sinh(w * T_rem)
        x_end = x_rel * ch + v_rel / w * sh
        v_end = x_rel * w * sh + v_rel * ch
        xi = x_end + v_end / w
        th = np.tanh(w * T / 2)
        px = xi[0] - self.v_cmd / w * (1 - th)
        px = np.clip(px + self.p.get("xb", 0.0) + self.xb_adapt, -0.35, 0.6)
        sg = self._sigma()
        u_p = sg * xi[1] + self.p["width"] / 2 * (1 - th)
        u_p = np.clip(u_p, self.p.get("min_width", 0.16), self.p["max_width"])
        return self.zmp + np.array([px, sg * u_p])

    def _begin_step(self):
        com, vel = self.r.com(), self.r.com_vel()
        if self.n_steps >= 2:
            self.v_f = 0.6 * self.v_f + 0.4 * vel[0]
            self.xb_adapt = float(np.clip(self.xb_adapt + self.p.get("k_speed", 0.08) * (self.v_f - self.v_cmd), -0.1, 0.1))
        self.zmp = self.foot[self.stance].copy()
        x_m, v_m = com[:2] - self.zmp, vel[:2].copy()
        g = self.p.get("gamma", 1.0)
        if getattr(self, "ref_end", None) is not None:       # blend open-loop reference with the measurement
            x_r, v_r = self.ref_end
            x_r = x_r + self.prev_zmp - self.zmp
            self.x0 = x_r + g * (x_m - x_r); self.v0 = v_r + g * (v_m - v_r)
        else:
            self.x0, self.v0 = x_m, v_m
        self.prev_zmp = self.zmp.copy()
        self.swing = "R" if self.stance == "L" else "L"
        self.sw_start = self.foot[self.swing].copy()
        self.sw_target = self._plan(self.x0, self.v0, self.p["T"])
        if self.p.get('verbose'):
            print(f'  [step {self.n_steps} t_com={com[:2].round(3)}] stance={self.stance} foot={self.foot[self.stance].round(3)} x0={self.x0.round(3)} v0={self.v0.round(3)} target={self.sw_target.round(3)} xb={self.xb_adapt:.3f}')
        self.t = 0.0

    def update(self, dt, v_cmd):
        r, p = self.r, self.p
        self.v_cmd = v_cmd
        w, T = self._w(), self.p["T"]
        zero3 = np.zeros(3)
        contacts = {"L": True, "R": True}
        footref = {}
        if self.state == "shift":
            s = self.t / self.T_shift
            m0, m1, m2 = minjerk(s)
            a0 = self.com0[:2]
            tgt = self.foot["L"] + np.array([0.0, -p["init_u"]])
            d = tgt - a0
            pxy = a0 + d * m0; vxy = d * m1 / self.T_shift; axy = d * m2 / self.T_shift**2
            com = (np.array([*pxy, self.z_c]), np.array([*vxy, 0.0]), np.array([*axy, 0.0]))
            self.t += dt
            if self.t >= self.T_shift:
                self.state = "walk"; self._begin_step()
        else:
            tau = self.t
            if tau < 0.6 * T:
                ch0, sh0 = np.cosh(w * tau), np.sinh(w * tau)
                xr = self.x0 * ch0 + self.v0 / w * sh0; vr = self.x0 * w * sh0 + self.v0 * ch0
                g = p.get("gamma", 1.0)
                xm, vm = r.com()[:2] - self.zmp, r.com_vel()[:2]
                tgt = self._plan(xr + g * (xm - xr), vr + g * (vm - vr), T - tau)
                self.sw_target = 0.8 * self.sw_target + 0.2 * tgt
            ch, sh = np.cosh(w * tau), np.sinh(w * tau)
            x = self.x0 * ch + self.v0 / w * sh
            v = self.x0 * w * sh + self.v0 * ch
            a = w * w * x
            com = (np.array([*(self.zmp + x), self.z_c]), np.array([*v, 0.0]), np.array([*a, 0.0]))
            Tsw = p["sw_ratio"] * T
            s = tau / Tsw
            if s < 1.0:
                m0, m1, m2 = minjerk(s)
                d = self.sw_target - self.sw_start
                pxy = self.sw_start + d * m0; vxy = d * m1 / Tsw; axy = d * m2 / Tsw**2
                h = p["swing_h"]
                z = h * np.sin(np.pi * s) ** 2
                vz = h * np.pi * np.sin(2 * np.pi * s) / Tsw
                az = 2 * h * np.pi**2 * np.cos(2 * np.pi * s) / Tsw**2
                footref[self.swing] = (np.array([*pxy, z]), np.array([*vxy, vz]), np.array([*axy, az]))
                contacts[self.swing] = False
                self.foot[self.swing] = pxy
            else:
                self.foot[self.swing] = self.sw_target.copy()
            self.t += dt
            if self.t >= T:
                self.ref_end = (self.x0 * np.cosh(w * T) + self.v0 / w * np.sinh(w * T),
                                self.x0 * w * np.sinh(w * T) + self.v0 * np.cosh(w * T))
                self.stance = self.swing
                self.n_steps += 1
                self._begin_step()
        contacts[self.stance] = True
        # arms swing opposite to the legs
        dx = self.foot["L"][0] - self.foot["R"][0]
        aa = np.clip(1.6 * dx, -0.6, 0.6)
        q = self.q_nom.copy()
        q[r.arm_idx["L"][0]] += aa
        q[r.arm_idx["R"][0]] -= aa
        return dict(com=com, contacts=contacts, foot=footref, q=q, qd=np.zeros(22), qdd=np.zeros(22), pel_pitch=0.0)


class RunPlanner:
    """Running with a flight phase.  Starts as a walk, then every step gets a bit more flight time
    (Tf ramps 0 -> Tf_run) and a bit shorter stance (Ts ramps Ts_walk -> Ts_run).
    Stance : COM follows a variable-height inverted pendulum, z is a parabola so that the vertical
             ground force is m(g+z'') and the COM leaves the ground with vz = g*Tf/2.
    Flight : ballistic COM (no COM task, no contacts); both feet follow min-jerk swing trajectories.
    Foot placement (Raibert style) is predicted once per step from the planned COM motion."""

    def __init__(self, robot, wbc, q_nom, params):
        self.r, self.wbc, self.p = robot, wbc, dict(params)
        self.q_nom = q_nom.copy()
        self.walker = WalkPlanner(robot, wbc, q_nom, C.WALK)
        self.com0, self.T_shift = self.walker.com0, self.walker.T_shift
        self.mode = "walk"
        self.n_steps = 0
        self.k = 0
        self.xb_adapt = 0.0
        self.v_f = 0.0

    # ---- helpers
    def _params(self, k):
        p = self.p
        ramp = min(1.0, k / p["ramp_steps"])
        Tf = p["Tf"] * ramp
        Ts = (1 - ramp) * C.WALK["T"] + ramp * p["Ts"]
        return Ts, Tf

    def _zpar(self, Ts, Tf, t):
        g = C.G
        z = self.zc - 0.5 * g * Tf * t + g * Tf / (2 * max(Ts, 1e-3)) * t * t
        vz = -0.5 * g * Tf + g * Tf / max(Ts, 1e-3) * t
        az = g * Tf / max(Ts, 1e-3)
        return z, vz, az

    def _simulate_to_touchdown(self, pxy, vxy, t_in, Ts, Tf, zmp):
        """integrate the planned COM motion from (t_in in stance) to the next touchdown"""
        dt, g = 0.005, C.G
        pxy, vxy = pxy.copy(), vxy.copy()
        t = t_in
        while t < Ts - 1e-9:
            z, vz, az = self._zpar(Ts, Tf, t)
            a = (g + az) / z * (pxy - zmp)
            vxy += a * dt; pxy += vxy * dt + 0.5 * a * dt * dt * 0  # semi-implicit
            t += dt
        pxy += vxy * Tf
        return pxy, vxy

    def _landing_goal(self, land, td_p, td_v, Ts_next):
        p = self.p
        sg = 1.0 if land == "L" else -1.0           # L foot is at +y
        x = td_p[0] + p["c_x"] * td_v[0] * Ts_next / 2 + self.xb_adapt + p["k_fb"] * (td_v[0] - self.v_cmd)
        y = td_p[1] * (1 + p.get("k_y", 0.0)) + p["k_vy"] * td_v[1] + sg * p["width"] / 2
        return np.array([x, y])

    def _make_swing(self, s, start, target, D):
        self.sw[s] = dict(start=start.copy(), target=target.copy(), goal=target.copy(), el=0.0, D=D)

    # ---- phase switching
    def _handoff(self):
        w = self.walker
        self.stance = w.stance
        self.other = "R" if self.stance == "L" else "L"
        self.foot = {s: w.foot[s].copy() for s in "LR"}
        self.zc = w.z_c
        self.sw = {}
        self.k = 0
        Ts, Tf = self._params(0)
        self.Ts, self.Tf = Ts, Tf
        self.Ts_n, self.Tf_n = self._params(1)
        self._make_swing(self.other, w.sw_start, w.sw_target, self.Ts + self.Tf)   # walking swing in progress
        self.sw[self.other]["target"] = w.sw_target.copy()
        self.state = "stance"
        self.t = 0.0
        com = self.r.com(); vel = self.r.com_vel()
        self.cp = np.array([com[0], com[1], self.zc]); self.cv = np.array([vel[0], vel[1], 0.0])
        self._plan_landing()
        self.mode = "run"

    def _plan_landing(self):
        zmp = self.foot[self.stance]
        td_p, td_v = self._simulate_to_touchdown(self.cp[:2], self.cv[:2], self.t, self.Ts, self.Tf, zmp)
        self.sw[self.other]["goal"] = self._landing_goal(self.other, td_p, td_v, self.Ts_n)

    def _begin_stance(self, new_stance):
        r, p = self.r, self.p
        self.stance = new_stance
        self.state = "stance"
        self.other = "R" if new_stance == "L" else "L"
        self.k += 1
        self.n_steps += 1
        self.Ts, self.Tf = self.Ts_n, self.Tf_n
        self.Ts_n, self.Tf_n = self._params(self.k + 1)
        # touchdown foot is where its swing ended
        land = self.sw[new_stance]
        self.foot[new_stance] = land["target"].copy()
        # speed integrator
        com, vel = r.com(), r.com_vel()
        self.v_f = 0.6 * self.v_f + 0.4 * vel[0]
        self.xb_adapt = float(np.clip(self.xb_adapt + p["k_speed"] * (self.v_f - self.v_cmd), -0.15, 0.15))
        g = p["gamma"]
        self.cp[:2] = self.cp[:2] + g * (com[:2] - self.cp[:2])
        self.cv[:2] = self.cv[:2] + g * (vel[:2] - self.cv[:2])
        self.cp[2], self.cv[2] = self.zc, -0.5 * C.G * self.Tf
        self.t = 0.0
        self._plan_landing()
        if p.get("verbose"):
            print(f"  [step {self.k} Ts={self.Ts:.2f} Tf={self.Tf:.2f}] stance={new_stance} foot={self.foot[new_stance].round(3)} "
                  f"com={com[:2].round(3)} v={vel[:2].round(2)} goal={self.sw[self.other]['goal'].round(3)}")

    # ---- main update
    def update(self, dt, v_cmd):
        self.v_cmd = v_cmd
        if self.mode == "walk":
            w = self.walker
            if w.state == "walk" and w.t == 0.0 and w.n_steps >= 2 and v_cmd >= self.p["v_switch"]:
                self._handoff()
            else:
                return w.update(dt, v_cmd)
        return self._run_update(dt)

    def _swing_ref(self, s, dt):
        p = self.p
        sw = self.sw[s]
        sw["target"] += (sw["goal"] - sw["target"]) * min(1.0, dt / p["tgt_tau"])
        sw["el"] += dt
        D = sw["D"]
        u = sw["el"] / D
        # Front-loaded swing: time warp ue = u**skew (skew = 1 -> original minimum-jerk swing).  Right after take-off the pelvis moves forward
        # at the running speed; a swing that starts slowly lets the foot lag behind until the trailing leg is fully straight
        # (seen in diagnose_run.py with COM 0.95 m: knee -0.14 rad, 1389 N landing force, 1.6 m/s upward kick).
        sk = p.get("swing_skew", 1.0)
        uc = max(min(u, 1.0), 1e-3)
        ue = uc ** sk
        du = sk * uc ** (sk - 1.0)
        ddu = sk * (sk - 1.0) * uc ** (sk - 2.0)
        m0, m1, m2 = minjerk(ue)
        d = sw["target"] - sw["start"]
        pxy = sw["start"] + d * m0
        vxy = d * m1 * du / D
        axy = d * (m2 * du ** 2 + m1 * ddu) / D ** 2
        h = p["swing_h"]
        z = h * np.sin(np.pi * ue) ** 2
        vz = h * np.pi * np.sin(2 * np.pi * ue) * du / D if u < 1 else 0.0
        az = h * np.pi * (2 * np.pi * np.cos(2 * np.pi * ue) * du ** 2 + np.sin(2 * np.pi * ue) * ddu) / D ** 2 if u < 1 else 0.0
        self.foot[s] = pxy
        return (np.array([*pxy, z]), np.array([*vxy, vz]), np.array([*axy, az]))

    def _run_update(self, dt):
        r, p, g = self.r, self.p, C.G
        footref = {}
        contacts = {"L": False, "R": False}
        com = None
        if self.state == "stance":
            contacts[self.stance] = True
            z, vz, az = self._zpar(self.Ts, self.Tf, self.t)
            zmp = self.foot[self.stance]
            a = (g + az) / max(z, 0.3) * (self.cp[:2] - zmp)
            com = (np.array([*self.cp[:2], z]), np.array([*self.cv[:2], vz]), np.array([*a, az]))
            self.cv[:2] += a * dt
            self.cp[:2] += self.cv[:2] * dt
            footref[self.other] = self._swing_ref(self.other, dt)
            self.t += dt
            if self.t >= self.Ts:
                if self.Tf > 1e-6:
                    self.state = "flight"; self.t = 0.0
                    self.cp[2], self.cv[2] = z, vz
                # takeoff of the stance foot: its swing lasts Tf + Ts_n + Tf_n
                s = self.stance
                D = self.Tf + self.Ts_n + self.Tf_n
                start = self.foot[s].copy()
                v = max(self.cv[0], 0.5)
                tgt = start + np.array([v * (self.Tf + self.Ts_n + self.Tf_n) , 0.0])
                tgt[1] = (0.5 if s == "R" else -0.5) * p["width"]
                self._make_swing(s, start, tgt, D)
                if self.Tf <= 1e-6:
                    self._begin_stance(self.other)
        else:  # flight
            self.cp += self.cv * dt
            self.cv[2] -= g * dt
            for s in "LR":
                footref[s] = self._swing_ref(s, dt)
            self.t += dt
            if self.t >= self.Tf:
                self._begin_stance(self.other)
        # arms / posture
        dx = self.foot["L"][0] - self.foot["R"][0]
        aa = np.clip(p["arm_gain"] * dx, -p["arm_max"], p["arm_max"])
        q = self.q_nom.copy()
        q[r.arm_idx["L"][0]] += aa
        q[r.arm_idx["R"][0]] -= aa
        lean = p["lean"] * float(np.clip(self.v_cmd, 0, 3))
        return dict(com=com, contacts=contacts, foot=footref, q=q, qd=np.zeros(22), qdd=np.zeros(22), pel_pitch=lean, gate_contacts=bool(self.p.get("gate", 0)),
                    reach_clamp=bool(self.p.get("reach_clamp", 0)), knee_limit=bool(self.p.get("knee_limit", 0)))
