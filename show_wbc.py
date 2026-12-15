"""Show choreography for the SH-22 humanoid: the timeline (arms, neck, COM offsets, pelvis pitch) and helper functions.

The show is EXECUTED by show_pd.py (joint-PD controller + quasi-static leg IK, see run.py).  The whole-body-QP
class ShowWBC below was the first attempt (the robot slowly sank into a deep crouch at the end of every run) and is now only
used as a container of the choreography functions q_ref / com_offset / pel_pitch.

Each segment is
    (duration [s], arm_targets {joint: rad}, arm_oscillations {joint: (amp, Hz)},
     com_offset (dx, dy, dz) [m], com_oscillation (ax, ay, az, Hz), pelvis_pitch [rad] (optional), blend_time [s] (optional))
Targets are blended in with a minimum-jerk profile; every oscillating segment satisfies duration*Hz = integer or half-integer,
so the oscillation ends at zero.  `python show_wbc.py` self-tests this (no MuJoCo needed).
"""
import re
import numpy as np
from planner import minjerk

# COM offsets are relative to the standing COM.  Kept well inside the support polygon:
# lateral |dy| <= 0.06 m  (support half-width ~0.175 m), longitudinal |dx| <= 0.04 m, squat dz >= -0.10 m.
COM_SCALE = 1.0     # 0 -> arms/neck only, 1 -> full COM motion   (python run3.py show --set com_scale=0)
ARM_SCALE = 1.0     # 0 -> COM motion only                          (--set arm_scale=0)
TIME_SCALE = 1.0    # 1 = original speed, 1.5 = choreography runs 1.5x faster  (--set show_speed=1.5)
LIMITS = dict(dx=0.04, dy=0.06, dz_min=-0.10, dz_max=0.02)

SHOW = [
    # 1. wave with the right hand while shifting weight to the left foot
    (1.2, {"right_shoulder_roll": -1.1, "right_elbow": 1.5}, {}, (0.0, 0.03, 0.0), (0, 0, 0, 0)),
    (3.0, {"right_shoulder_roll": -1.1, "right_elbow": 1.5}, {"right_elbow": (0.4, 1.5), "right_wrist_roll": (0.5, 1.5)},
     (0.0, 0.03, 0.0), (0, 0, 0, 0)),
    (1.0, {}, {}, (0.0, 0.0, 0.0), (0, 0, 0, 0)),
    # 2. both hands up + slow squat
    (1.5, {"left_shoulder_pitch": -2.3, "right_shoulder_pitch": -2.3, "left_elbow": 0.3, "right_elbow": 0.3},
     {}, (0.0, 0.0, -0.08), (0, 0, 0, 0)),
    (1.5, {"left_shoulder_pitch": -2.3, "right_shoulder_pitch": -2.3, "left_elbow": 0.3, "right_elbow": 0.3},
     {}, (0.0, 0.0, -0.08), (0, 0, 0, 0)),
    (1.5, {}, {}, (0.0, 0.0, 0.0), (0, 0, 0, 0)),
    # 3. arms out, neck looks around, body sways side to side
    (1.2, {"left_shoulder_roll": 1.3, "right_shoulder_roll": -1.3, "left_elbow": 0.2, "right_elbow": 0.2},
     {}, (0.0, 0.0, 0.0), (0, 0, 0, 0)),
    (4.0, {"left_shoulder_roll": 1.3, "right_shoulder_roll": -1.3, "left_elbow": 0.2, "right_elbow": 0.2},
     {"neck_yaw": (0.9, 0.5), "neck_pitch": (0.3, 1.0)}, (0.0, 0.0, 0.0), (0.0, 0.04, 0.0, 0.5)),
    (1.0, {}, {}, (0.0, 0.0, 0.0), (0, 0, 0, 0)),
    # 4. dance: both arms swing together (in-phase; anti-phase fell in a test run), body bounces and sways while the body bounces (squat oscillation) and sways
    (1.0, {"left_shoulder_roll": 0.6, "right_shoulder_roll": -0.6, "left_elbow": 0.3, "right_elbow": 0.3},
     {}, (0.0, 0.0, -0.04), (0, 0, 0, 0)),
    (4.0, {"left_shoulder_roll": 0.6, "right_shoulder_roll": -0.6, "left_elbow": 0.3, "right_elbow": 0.3},
     {"left_shoulder_pitch": (0.9, 0.5), "right_shoulder_pitch": (0.9, 0.5)},
     (0.0, 0.0, -0.04), (0.0, 0.03, 0.025, 1.0)),
    (1.0, {}, {}, (0.0, 0.0, 0.0), (0, 0, 0, 0)),
    # 5. bow (تعظیم): the robot has no waist joint, so the whole upper body pitches forward at the hips
    #    (pelvis pitch reference 0.45 rad = 26 deg), head nods, arms stay near the sides; then comes back up slowly.
    (2.4, {"left_shoulder_pitch": -0.25, "right_shoulder_pitch": -0.25, "left_elbow": 0.5, "right_elbow": 0.5, "neck_pitch": 0.3},
     {}, (0.0, 0.0, -0.03), (0, 0, 0, 0), 0.45, 2.0),
    (1.2, {"left_shoulder_pitch": -0.25, "right_shoulder_pitch": -0.25, "left_elbow": 0.5, "right_elbow": 0.5, "neck_pitch": 0.3},
     {}, (0.0, 0.0, -0.03), (0, 0, 0, 0), 0.45, 1.2),
    (2.4, {}, {}, (0.0, 0.0, 0.0), (0, 0, 0, 0), 0.0, 2.0),
]


def _pel(seg):
    return seg[5] if len(seg) > 5 else 0.0


def _blend(seg):
    return seg[6] if len(seg) > 6 else 1.2


GROUPS = [(0, 2, "right-hand wave, weight shifted onto the left foot"),
          (3, 5, "both hands up + squat, then stand up"),
          (6, 8, "arms out, head looks left/right and nods, body sways side to side"),
          (9, 11, "dance: arms swing, body bounces and sways"),
          (12, 14, "bow (tazim): upper body tilts forward from the hips, head nods, comes back up")]


def show_duration():
    return float(sum(s[0] for s in SHOW)) / TIME_SCALE


def timeline(hold=0.5):
    """[(start_s, end_s, description)] in simulation time (the robot first stands still for `hold` seconds)."""
    out = []
    for a, b, lab in GROUPS:
        t0 = sum(s[0] for s in SHOW[:a]) / TIME_SCALE + hold
        t1 = sum(s[0] for s in SHOW[:b + 1]) / TIME_SCALE + hold
        out.append((t0, t1, lab))
    return out


class ShowWBC:
    """Reference generator with the same interface as WalkPlanner / RunPlanner."""

    def __init__(self, robot, wbc, q_nom, params=None):
        self.r, self.wbc = robot, wbc
        self.q_nom = q_nom.copy()
        self.com0 = robot.com().copy()
        self.T_shift = 0.0
        self.n_steps = 0
        self.t = 0.0
        self.idx = {n: i for i, n in enumerate(robot.names)}
        self.starts = np.cumsum([0.0] + [s[0] for s in SHOW])
        self.state = "show"
        self.stance = "both"

    # ---- pure functions of time (numpy only)
    def _arm_target(self, seg):
        q = self.q_nom.copy()
        for n, v in seg[1].items():
            q[self.idx[n]] = v
        return q

    def q_ref(self, t):
        if t >= self.starts[-1]:
            return self.q_nom.copy()
        k = int(np.searchsorted(self.starts, t, side="right") - 1)
        seg = SHOW[k]
        t0 = t - self.starts[k]
        q_start = self._arm_target(SHOW[k - 1]) if k > 0 else self.q_nom
        s = minjerk(t0 / min(seg[0], _blend(seg)))[0]
        q = q_start * (1 - s) + self._arm_target(seg) * s
        for n, (amp, f) in seg[2].items():
            q[self.idx[n]] += amp * np.sin(2 * np.pi * f * t0) * s
        return self.q_nom + ARM_SCALE * (q - self.q_nom)

    def com_offset(self, t):
        if t >= self.starts[-1]:
            return np.zeros(3)
        k = int(np.searchsorted(self.starts, t, side="right") - 1)
        seg = SHOW[k]
        t0 = t - self.starts[k]
        o_start = np.array(SHOW[k - 1][3]) if k > 0 else np.zeros(3)
        s = minjerk(t0 / min(seg[0], _blend(seg)))[0]
        o = o_start * (1 - s) + np.array(seg[3]) * s
        ax, ay, az, f = seg[4]
        if f > 0:
            o = o + np.array([ax, ay, az]) * np.sin(2 * np.pi * f * t0) * s
        return o * COM_SCALE

    def pel_pitch(self, t):
        if t >= self.starts[-1]:
            return np.zeros(1)
        k = int(np.searchsorted(self.starts, t, side="right") - 1)
        seg = SHOW[k]
        s = minjerk((t - self.starts[k]) / min(seg[0], _blend(seg)))[0]
        p0 = _pel(SHOW[k - 1]) if k > 0 else 0.0
        return np.array([p0 * (1 - s) + _pel(seg) * s])

    def _derivs(self, fun, t, h=0.01):
        f0, fp, fm = fun(t), fun(t + h), fun(max(t - h, 0.0))
        tm = max(t - h, 0.0)
        v = (fp - fm) / (t + h - tm)
        a = (fp - 2 * f0 + fm) / h**2 if t >= h else np.zeros_like(f0)
        return f0, v, a

    # ---- interface used by run3.py
    def update(self, dt, v_cmd=0.0):
        t = self.t
        K = TIME_SCALE                                   # play the choreography K times faster
        o, ov, oa = self._derivs(lambda x: self.com_offset(x * K), t)
        com = (self.com0 + o, ov, oa)
        q, qd, qdd = self._derivs(lambda x: self.q_ref(x * K), t)
        self.t += dt
        return dict(com=com, contacts={"L": True, "R": True}, foot={}, q=q, qd=qd,
                    qdd=np.clip(qdd, -120, 120), pel_pitch=float(self.pel_pitch(t * K)[0]))


def _joint_ranges(xml="model/sh22.xml"):
    txt = open(xml).read()
    return {m.group(1): (float(m.group(2)), float(m.group(3)))
            for m in re.finditer(r'<joint name="(\w+)"[^>]*?range="([-\d.]+) ([-\d.]+)"', txt)}


if __name__ == "__main__":
    # ---- self-test without MuJoCo
    names = ([f"{s}_{j}" for s in ("left", "right") for j in ("hip_pitch", "hip_roll", "knee", "ankle_pitch", "ankle_roll")]
             + [f"{s}_{j}" for s in ("left", "right") for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll")]
             + ["neck_yaw", "neck_pitch"])

    class _R:  # minimal stand-in
        pass
    r = _R(); r.names = names
    r.com = lambda: np.array([0.05, 0.0, 0.85])
    q_nom = np.zeros(22)
    for s in ("left", "right"):
        q_nom[names.index(f"{s}_elbow")] = 0.6
    q_nom[names.index("left_shoulder_roll")] = 0.15; q_nom[names.index("right_shoulder_roll")] = -0.15
    p = ShowWBC(r, None, q_nom)
    rng = _joint_ranges()
    ts = np.arange(0, show_duration() + 0.5, 0.002)
    Q = np.array([p.q_ref(t) for t in ts]); O = np.array([p.com_offset(t) for t in ts])
    jump_q = np.abs(np.diff(Q, axis=0)).max(); jump_o = np.abs(np.diff(O, axis=0)).max()
    print(f"duration = {show_duration():.1f} s")
    for a_, b_, lab in timeline():
        print(f"  {a_:5.1f} - {b_:5.1f} s   {lab}")
    print(f"max step change per 2 ms: joints {jump_q:.4f} rad, COM {jump_o:.5f} m  (should be small -> continuous)")
    lim_ok = True
    for n, (lo, hi) in rng.items():
        if n in p.idx:
            col = Q[:, p.idx[n]]
            if col.min() < lo - 1e-9 or col.max() > hi + 1e-9:
                lim_ok = False; print("JOINT LIMIT VIOLATION", n, col.min(), col.max(), (lo, hi))
    print("joint limits respected:", lim_ok)
    print("COM offset range  dx [%.3f, %.3f]  dy [%.3f, %.3f]  dz [%.3f, %.3f]" %
          (O[:, 0].min(), O[:, 0].max(), O[:, 1].min(), O[:, 1].max(), O[:, 2].min(), O[:, 2].max()))
    ok = (abs(O[:, 0]).max() <= LIMITS["dx"] + 1e-9 and abs(O[:, 1]).max() <= LIMITS["dy"] + 1e-9
          and O[:, 2].min() >= LIMITS["dz_min"] - 1e-9 and O[:, 2].max() <= LIMITS["dz_max"] + 1e-9)
    P = np.array([p.pel_pitch(t)[0] for t in ts])
    print("pelvis pitch reference: max %.2f rad (%.0f deg), starts/ends at 0: %s" % (P.max(), np.degrees(P.max()), abs(P[0]) < 1e-9 and abs(P[-1]) < 1e-9))
    print("COM bounds respected:", ok, "| end state returns to nominal:", np.allclose(Q[-1], q_nom) and np.allclose(O[-1], 0))
