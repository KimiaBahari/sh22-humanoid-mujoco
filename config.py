"""All tunable numbers of the SH-22 project in one place."""
import numpy as np

SCENE_XML = "model/sh22.xml"

G = 9.81
ANKLE_Z = 0.075            # height of the ankle origin when the foot is flat on the ground
ZMP_X_OFF = 0.05           # centre of the sole is 4 cm in front of the ankle
SOLE_OFFSET = (0.05, 0.0, -0.075)   # centre of the sole in the foot frame

COM_HEIGHT = 0.85          # LIPM height z_c (m above ground)
FOOT_WIDTH = 0.25          # distance between the two ankles while standing

# computed-torque bandwidth (rad/s) for arms / neck / swinging leg
WN_ARM = 25.0
WN_SWING = 30.0
ZETA = 1.0

# arm posture (left arm; right is mirrored):  pitch, roll, yaw, elbow, wrist
ARM_POSE = dict(shoulder_pitch=0.0, shoulder_roll=0.15, shoulder_yaw=0.0, elbow=0.6, wrist_roll=0.0)

# loaded (stance) leg: stiff PD   order: hip_pitch, hip_roll, knee, ankle_pitch, ankle_roll
LEG_KP = [5200.0, 5200.0, 5200.0, 5200.0, 3470.0]
LEG_KD = [25.0, 25.0, 25.0, 12.0, 8.0]
LEG_DAMPING_DEFAULT = [102.0, 102.0, 123.0, 255.0, 153.0]   # PD controller value (run3.py temporarily uses 0.5 for the WBC)
LEG_DAMPING = list(LEG_DAMPING_DEFAULT)   # extra joint damping added to the model (implicit in MuJoCo)

WALK = dict(T=0.32, width=0.24, init_u=0.035, gamma=0.3, max_width=0.40, min_width=0.16, swing_h=0.08, sw_ratio=0.75, xb=0.0, k_speed=0.08, v_des=0.4,
            z_c=COM_HEIGHT, kp_c=0.0, kd_c=0.0, ki_c=0.0)

RUN = dict(Ts=0.22, Tf=0.10, ramp_steps=10, v_switch=0.5, width=0.16, c_x=0.9, k_fb=0.10, k_vy=0.15, k_y=0.9,
           k_speed=0.05, gamma=0.5, swing_h=0.12, tgt_tau=0.05, arm_gain=1.8, arm_max=0.9, lean=0.05, swing_skew=1.0,
           gate=0, reach_clamp=0, knee_limit=0)      # optional run-mode extras of the straight-knee study; OFF = the validated gait (--set gate=1 ...)
