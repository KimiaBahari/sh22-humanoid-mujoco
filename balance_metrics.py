"""Balance measurements for any simulation: CoM, CoP, DCM, support-polygon margins, contact forces, joint torques, power.

The logger only OBSERVES (it never changes the simulation).  Use it through the runners:
    python run.py stand --push --balance-log results/balance_stand.csv
    python run3.py walk --balance-log results/balance_walk.csv
or through   python balance_report.py   (all four behaviours + figures + table).

Definitions (flat ground z = 0, x forward, y left):
  CoM  c        total centre of mass            (MuJoCo subtree_com)
  CoP  p        centre of pressure              p = ( −τ_y / F_z ,  τ_x / F_z ),  F, τ = sum of the contact forces / their moments about the origin
  DCM  ξ        divergent component of motion   ξ = c_xy + ċ_xy / ω,   ω = sqrt(g / c_z)     (= instantaneous capture point)
  margin        signed distance of a point to the boundary of the support polygon (convex hull of the soles in contact), + inside, − outside
"""
import numpy as np

G = 9.81
SOLE_X = (-0.09, 0.19)       # sole extent in the foot frame (ankle origin), x
SOLE_Y = 0.05                # half width
SOLE_Z = -0.075              # sole bottom below the ankle


# ------------------------------------------------------------------ pure functions (unit-testable, no MuJoCo)
def cop_from_contacts(pos, f, fz_min=10.0):
    """pos (n,3) contact points, f (n,3) forces ON THE ROBOT.  Returns (F_total (3,), cop (2,)) ; cop = nan if F_z < fz_min."""
    pos, f = np.atleast_2d(pos), np.atleast_2d(f)
    F = f.sum(axis=0)
    if F[2] < fz_min:
        return F, np.array([np.nan, np.nan])
    tau = np.cross(pos, f).sum(axis=0)
    return F, np.array([-tau[1] / F[2], tau[0] / F[2]])


def polygon_margin(points_xy, p_xy):
    """signed distance (positive inside) from p to the convex hull of points_xy; nan if the hull is degenerate"""
    pts = np.asarray(points_xy, float)
    if len(pts) < 3 or np.any(np.isnan(p_xy)):
        return np.nan
    from scipy.spatial import ConvexHull
    try:
        hull = ConvexHull(pts)
    except Exception:
        return np.nan
    eq = hull.equations                       # n·x + b <= 0 inside, n unit
    return float(-np.max(eq[:, :2] @ np.asarray(p_xy) + eq[:, 2]))


def dcm(c, v, z=None):
    z = c[2] if z is None else z
    w = np.sqrt(G / max(z, 0.2))
    return np.asarray(c[:2]) + np.asarray(v[:2]) / w


COLUMNS = ["t", "c_x", "c_y", "c_z", "v_x", "v_y", "v_z", "a_x", "a_y", "a_z", "dcm_x", "dcm_y", "cop_x", "cop_y",
           "copL_x", "copL_y", "copR_x", "copR_y", "Fz", "FzL", "FzR", "Fx", "Fy", "poly_xmin", "poly_xmax", "poly_ymin", "poly_ymax",
           "margin_com", "margin_dcm", "margin_cop", "fric_util", "P_pos", "P_abs", "tau_peak_frac"]


class BalanceLogger:
    """Records every `every`-th simulation step.  Call .record(d, tau) after the step, .summary() at the end."""

    def __init__(self, robot, every=10):
        import mujoco
        self.mj = mujoco
        self.r, self.m = robot, robot.m
        self.every, self.n = every, 0
        self.floor = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        self.mass = float(self.m.body_mass.sum())
        self.lim = np.abs(self.m.actuator_ctrlrange[:, 1])
        self.rows, self.tau, self.dead = [], [], False
        self.dt = self.m.opt.timestep * every
        self.corners = np.array([[x, y, SOLE_Z] for x in SOLE_X for y in (-SOLE_Y, SOLE_Y)])

    def _contacts(self, d):
        r, m, mj = self.r, self.m, self.mj
        per = {"L": ([], []), "R": ([], [])}
        buf = np.zeros(6); fric = 0.0
        for i in range(d.ncon):
            c = d.contact[i]
            if self.floor not in (c.geom1, c.geom2):
                continue
            other = c.geom2 if c.geom1 == self.floor else c.geom1
            b = m.geom_bodyid[other]
            side = "L" if b == r.foot_body["L"] else "R" if b == r.foot_body["R"] else None
            if side is None:
                continue
            mj.mj_contactForce(m, d, i, buf)
            Rm = np.asarray(c.frame).reshape(3, 3)             # rows: normal, tangent 1, tangent 2 (world)
            sign = 1.0 if c.geom1 == self.floor else -1.0     # force acting on the robot
            f = sign * (Rm.T @ buf[:3])
            per[side][0].append(np.array(c.pos)); per[side][1].append(f)
            mu = max(float(c.friction[0]), 1e-6)
            if buf[0] > 30.0:                                   # ignore the first/last milliseconds of a contact (tiny normal force)
                fric = max(fric, float(np.hypot(buf[1], buf[2]) / (mu * buf[0])))
        return per, fric

    def record(self, d, tau):
        if self.dead:
            return
        self.n += 1
        if self.n % self.every:
            return
        try:
            self._record(d, tau)
        except Exception as e:                                  # never break a run because of the logger
            import traceback
            print("BalanceLogger disabled after an error:", e); traceback.print_exc()
            self.dead = True

    def _record(self, d, tau):
        r = self.r
        c, v = r.com(), r.com_vel()
        per, fric = self._contacts(d)
        pos_all, f_all, FzS, copS, corners = [], [], {}, {}, []
        for s in "LR":
            P, F = per[s]
            if P:
                Fs, cp = cop_from_contacts(np.array(P), np.array(F), fz_min=1.0)
                FzS[s], copS[s] = Fs[2], cp
                pos_all += P; f_all += F
                if Fs[2] > 5.0:
                    b = r.foot_body[s]
                    Rb = d.xmat[b].reshape(3, 3)
                    corners += [d.xpos[b] + Rb @ k for k in self.corners]
            else:
                FzS[s], copS[s] = 0.0, np.array([np.nan, np.nan])
        Ftot, cop = cop_from_contacts(np.array(pos_all), np.array(f_all)) if pos_all else (np.zeros(3), np.array([np.nan, np.nan]))
        poly = np.array(corners)[:, :2] if corners else np.zeros((0, 2))
        xi = dcm(c, v)
        m_com, m_dcm, m_cop = (polygon_margin(poly, c[:2]), polygon_margin(poly, xi), polygon_margin(poly, cop)) if len(poly) >= 3 else (np.nan,) * 3
        qd = r.joint_vel()
        pw = np.asarray(tau) * qd
        t = d.time
        prev = self.rows[-1] if self.rows else None
        a = (v - np.array(prev[4:7])) / self.dt if prev else np.zeros(3)
        bb = (poly[:, 0].min(), poly[:, 0].max(), poly[:, 1].min(), poly[:, 1].max()) if len(poly) else (np.nan,) * 4
        self.rows.append([t, *c, *v, *a, *xi, *cop, *copS["L"], *copS["R"], Ftot[2], FzS["L"], FzS["R"], Ftot[0], Ftot[1], *bb,
                          m_com, m_dcm, m_cop, fric, float(np.sum(np.maximum(pw, 0))), float(np.sum(np.abs(pw))),
                          float(np.max(np.abs(tau) / self.lim))])
        self.tau.append(np.asarray(tau, float).copy())

    # ---------------------------------------------------------------- output
    def save(self, path, joint_names=None):
        import os
        if not self.rows:
            return
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        names = list(joint_names) if joint_names is not None else [f"j{i}" for i in range(self.tau[0].size)]
        head = ",".join(COLUMNS + ["tau_" + n for n in names])
        np.savetxt(path, np.hstack([np.array(self.rows), np.array(self.tau)]), delimiter=",", comments="", header=head)

    def summary(self, distance=None, joint_names=None, t_from=0.5):
        if not self.rows:
            return {}
        A = np.array(self.rows); T = np.array(self.tau)
        col = {n: A[:, i] for i, n in enumerate(COLUMNS)}
        sel = col["t"] >= t_from
        mcop, mcom, mdcm = col["margin_cop"][sel], col["margin_com"][sel], col["margin_dcm"][sel]
        support = ~np.isnan(mcop)
        out = dict(samples=int(sel.sum()),
                   support_pct=round(100 * float(support.mean()), 1),
                   cop_inside_pct=round(100 * float(np.mean(mcop[support] >= -0.002)), 1) if support.any() else float("nan"),
                   min_margin_cop_cm=round(100 * float(np.nanmin(mcop)), 1) if support.any() else float("nan"),
                   min_margin_com_cm=round(100 * float(np.nanmin(mcom)), 1) if support.any() else float("nan"),
                   dcm_outside_pct=round(100 * float(np.mean(mdcm[support] < 0)), 1) if support.any() else float("nan"),
                   min_margin_dcm_cm=round(100 * float(np.nanmin(mdcm)), 1) if support.any() else float("nan"),
                   max_cop_minus_com_cm=round(100 * float(np.nanmax(np.hypot(col["cop_x"][sel] - col["c_x"][sel], col["cop_y"][sel] - col["c_y"][sel]))), 1),
                   peak_Fz_over_weight=round(float(np.nanmax(col["Fz"][sel])) / (self.mass * G), 2),
                   max_friction_util=round(float(np.nanmax(col["fric_util"][sel])), 2),
                   max_com_height_change_cm=round(100 * float(np.ptp(col["c_z"][sel])), 1),
                   peak_power_W=round(float(np.max(col["P_pos"][sel])), 0),
                   mean_power_W=round(float(np.mean(col["P_pos"][sel])), 0),
                   energy_J=round(float(np.sum(col["P_pos"][sel]) * self.dt), 0),
                   max_torque_fraction=round(float(np.max(col["tau_peak_frac"][sel])), 2),
                   pct_time_above_90pct_torque=round(100 * float(np.mean(col["tau_peak_frac"][sel] > 0.9)), 1))
        if distance and distance > 1.0:
            out["cost_of_transport"] = round(out["energy_J"] / (self.mass * G * distance), 2)
        if joint_names is not None:
            peak = np.max(np.abs(T[sel]), axis=0)
            top = np.argsort(-peak)[:3]
            out["top_joint_peaks_Nm"] = {joint_names[i]: round(float(peak[i]), 0) for i in top}
            for key in ("left_ankle_pitch", "left_knee", "left_hip_pitch"):
                if key in joint_names:
                    out[f"peak_{key}_Nm"] = round(float(peak[joint_names.index(key)]), 0)
        return out
