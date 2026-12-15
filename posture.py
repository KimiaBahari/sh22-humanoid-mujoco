"""Nominal crouched standing posture (used as the starting point of every behaviour)."""
import numpy as np
import config as C


def arm_vector(side, pose=C.ARM_POSE):
    sgn = 1.0 if side == "L" else -1.0
    a = pose
    return np.array([a["shoulder_pitch"], sgn * a["shoulder_roll"], sgn * a["shoulder_yaw"],
                     a["elbow"], sgn * a["wrist_roll"]])


def stand_pose(robot, ik):
    """returns (q_joints[29], pelvis_pos[3]) with the COM above the middle of both soles."""
    q = np.zeros(robot.nu)
    for s in "LR":
        q[robot.leg_idx[s]] = [-0.5, 0, 1.0, -0.5, 0]      # rough guess (knee bent the right way)
        q[robot.arm_idx[s]] = arm_vector(s)
    W = C.FOOT_WIDTH
    tg = {"L": (np.array([0, W / 2, C.ANKLE_Z]), np.eye(3)),
          "R": (np.array([0, -W / 2, C.ANKLE_Z]), np.eye(3))}
    com_t = np.array([C.ZMP_X_OFF, 0, C.COM_HEIGHT])
    pel = np.array([0, 0, 0.7])
    for _ in range(6):
        q, com = ik.solve(pel, tg, q, iters=40)
        pel = pel + (com_t - com)
    return q, pel
