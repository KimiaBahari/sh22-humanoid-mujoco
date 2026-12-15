"""Show routine: arm / neck choreography executed while the robot stands on both feet.
Each segment = (duration [s], {joint_name: target_angle (rad)}, {joint_name: (amplitude, frequency Hz)}).
Joints that are not listed go back to the nominal posture."""
import numpy as np
from gait import minjerk

SHOW = [
    # 1. wave with the right hand
    (1.2, {"right_shoulder_roll": -1.1, "right_elbow": 1.5}, {}),
    (3.0, {"right_shoulder_roll": -1.1, "right_elbow": 1.5}, {"right_elbow": (0.4, 1.5), "right_wrist_roll": (0.5, 1.5)}),
    (1.0, {}, {}),
    # 2. both hands up
    (1.5, {"left_shoulder_pitch": -2.3, "right_shoulder_pitch": -2.3, "left_elbow": 0.3, "right_elbow": 0.3}, {}),
    (1.5, {"left_shoulder_pitch": -2.3, "right_shoulder_pitch": -2.3, "left_elbow": 0.3, "right_elbow": 0.3}, {}),
    (1.0, {}, {}),
    # 3. arms out, waist twist
    (1.2, {"left_shoulder_roll": 1.3, "right_shoulder_roll": -1.3, "left_elbow": 0.2, "right_elbow": 0.2}, {}),
    (4.0, {"left_shoulder_roll": 1.3, "right_shoulder_roll": -1.3, "left_elbow": 0.2, "right_elbow": 0.2}, {"neck_yaw": (0.9, 0.5), "neck_pitch": (0.3, 1.0)}),
    (1.0, {}, {}),
    # 4. slow arm circles (shoulder pitch / roll in quadrature)
    (1.0, {"left_shoulder_roll": 0.6, "right_shoulder_roll": -0.6, "left_elbow": 0.3, "right_elbow": 0.3}, {}),
    (4.0, {"left_shoulder_roll": 0.6, "right_shoulder_roll": -0.6, "left_elbow": 0.3, "right_elbow": 0.3},
     {"left_shoulder_pitch": (0.9, 0.5), "right_shoulder_pitch": (0.9, 0.5)}),
    (1.5, {}, {}),
]


def show_duration():
    return sum(s[0] for s in SHOW)


class Show:
    def __init__(self, robot, q_nom):
        self.r = robot
        self.q_nom = q_nom.copy()
        self.idx = {n: i for i, n in enumerate(robot.names)}
        self.starts = np.cumsum([0.0] + [s[0] for s in SHOW])
        self.prev = q_nom.copy()

    def _target(self, seg):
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
        q_start = self._target(SHOW[k - 1]) if k > 0 else self.q_nom
        q_end = self._target(seg)
        s = minjerk(t0 / min(seg[0], 1.2))          # blend into the segment in <= 1.2 s
        q = q_start * (1 - s) + q_end * s
        for n, (amp, f) in seg[2].items():
            q[self.idx[n]] += amp * np.sin(2 * np.pi * f * t0) * s
        return q
