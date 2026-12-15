"""Generates model/sh22.xml : an original 22-joint humanoid ("SH-22", 1.7 m / 60 kg).

Joints (22 actuators):  per leg 5 : hip_pitch, hip_roll, knee, ankle_pitch, ankle_roll
                        per arm 5 : shoulder_pitch, shoulder_roll, shoulder_yaw, elbow, wrist_roll
                        head     2 : neck_yaw, neck_pitch
Design choices (all on purpose, to make balance / gait easy for a student project):
  * heavy torso, LIGHT legs      -> the robot behaves like the linear inverted pendulum used for planning
  * large flat feet (28 x 10 cm) -> big support polygon
  * 1.7 m tall, 60 kg (human-like proportions)
  * generous torque limits       -> the controller never has to fight saturation
"""
import numpy as np

P = dict(
    pelvis_m=9.0, torso_m=28.0, head_m=4.5,
    thigh_l=0.43, shank_l=0.43, thigh_m=4.0, shank_m=2.4, foot_m=1.2,
    hip_y=0.10, up_arm_l=0.31, fore_l=0.30, up_arm_m=2.2, fore_m=1.5, hand_m=0.6,
    shoulder_y=0.20,
)
# name: (axis, range, torque limit)
LEG = [("hip_pitch", "0 1 0", (-2.0, 1.0), 120), ("hip_roll", "1 0 0", (-0.6, 0.6), 80),
       ("knee", "0 1 0", (0.0, 2.4), 150), ("ankle_pitch", "0 1 0", (-1.0, 0.8), 80),
       ("ankle_roll", "1 0 0", (-0.5, 0.5), 50)]


def leg(side):
    s = 1 if side == "left" else -1
    p = P
    foot_half = "0.14 0.05 0.015"
    return f'''
        <body name="{side}_hip_pitch_link" pos="0 {s*p['hip_y']} -0.06">
          <inertial pos="0 0 0" mass="0.15" diaginertia="1e-4 1e-4 1e-4"/>
          <joint name="{side}_hip_pitch" axis="0 1 0" range="-2.0 1.0" damping="0.1" armature="0.05"/>
          <body name="{side}_hip_roll_link">
            <inertial pos="0 0 0" mass="0.15" diaginertia="1e-4 1e-4 1e-4"/>
            <joint name="{side}_hip_roll" axis="1 0 0" range="-0.6 0.6" damping="0.1" armature="0.05"/>
            <geom type="capsule" fromto="0 0 0 0 0 -{p['thigh_l']}" size="0.06" mass="{p['thigh_m']}" rgba="0.1 0.45 0.8 1"/>
            <body name="{side}_shank_link" pos="0 0 -{p['thigh_l']}">
              <joint name="{side}_knee" axis="0 1 0" range="0 2.4" damping="0.1" armature="0.05"/>
              <geom type="capsule" fromto="0 0 0 0 0 -{p['shank_l']}" size="0.05" mass="{p['shank_m']}" rgba="0.1 0.45 0.8 1"/>
              <body name="{side}_ankle_pitch_link" pos="0 0 -{p['shank_l']}">
                <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
                <joint name="{side}_ankle_pitch" axis="0 1 0" range="-1.0 0.8" damping="0.1" armature="0.03"/>
                <body name="{side}_foot">
                  <joint name="{side}_ankle_roll" axis="1 0 0" range="-0.5 0.5" damping="0.1" armature="0.01"/>
                  <geom name="{side}_sole" type="box" pos="0.05 0 -0.06" size="{foot_half}" mass="{p['foot_m']}"
                        contype="1" conaffinity="1" friction="1.0 0.005 0.0001" rgba="0.15 0.15 0.15 1"/>
                </body>
              </body>
            </body>
          </body>
        </body>'''


def arm(side):
    s = 1 if side == "left" else -1
    p = P
    roll_rng = "-0.3 3.0" if s == 1 else "-3.0 0.3"
    return f'''
        <body name="{side}_shoulder_pitch_link" pos="0 {s*p['shoulder_y']} 0.17">
          <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
          <joint name="{side}_shoulder_pitch" axis="0 1 0" range="-3.0 3.0" damping="0.05" armature="0.01"/>
          <body name="{side}_shoulder_roll_link">
            <inertial pos="0 0 0" mass="0.1" diaginertia="1e-4 1e-4 1e-4"/>
            <joint name="{side}_shoulder_roll" axis="1 0 0" range="{roll_rng}" damping="0.05" armature="0.01"/>
            <body name="{side}_upper_arm">
              <joint name="{side}_shoulder_yaw" axis="0 0 1" range="-1.6 1.6" damping="0.05" armature="0.01"/>
              <geom type="capsule" fromto="0 0 0 0 0 -{p['up_arm_l']}" size="0.045" mass="{p['up_arm_m']}" rgba="0.9 0.5 0.1 1"/>
              <body name="{side}_forearm" pos="0 0 -{p['up_arm_l']}">
                <joint name="{side}_elbow" axis="0 -1 0" range="0 2.5" damping="0.05" armature="0.01"/>
                <geom type="capsule" fromto="0 0 0 0 0 -{p['fore_l']}" size="0.037" mass="{p['fore_m']}" rgba="0.9 0.5 0.1 1"/>
                <body name="{side}_hand" pos="0 0 -{p['fore_l']}">
                  <joint name="{side}_wrist_roll" axis="0 0 1" range="-1.6 1.6" damping="0.02" armature="0.005"/>
                  <geom type="box" pos="0 0 -0.08" size="0.03 0.05 0.08" mass="{p['hand_m']}" rgba="0.9 0.5 0.1 1"/>
                </body>
              </body>
            </body>
          </body>
        </body>'''


def actuators():
    lim = {"hip_pitch": 300, "hip_roll": 200, "knee": 400, "ankle_pitch": 200, "ankle_roll": 120,
           "shoulder_pitch": 70, "shoulder_roll": 70, "shoulder_yaw": 50, "elbow": 50, "wrist_roll": 20}
    out = []
    for side in ("left", "right"):
        for j in ("hip_pitch", "hip_roll", "knee", "ankle_pitch", "ankle_roll"):
            out.append((f"{side}_{j}", lim[j]))
    for side in ("left", "right"):
        for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll"):
            out.append((f"{side}_{j}", lim[j]))
    out += [("neck_yaw", 15), ("neck_pitch", 15)]
    return "\n".join(f'    <motor name="{n}" joint="{n}" gear="1" ctrllimited="true" ctrlrange="-{t} {t}"/>' for n, t in out)


def build():
    p = P
    xml = f'''<mujoco model="sh22">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.002" gravity="0 0 -9.81"/>
  <default><geom contype="0" conaffinity="0"/></default>
  <visual><headlight diffuse="0.7 0.7 0.7" ambient="0.2 0.2 0.2"/><global azimuth="140" elevation="-15"/></visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.3 0.5 0.7" rgb2="0 0 0" width="512" height="512"/>
    <texture type="2d" name="grid" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3" markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="grid" texture="grid" texuniform="true" texrepeat="5 5" reflectance="0.15"/>
  </asset>
  <worldbody>
    <light pos="1 0 3.5" dir="0 0 -1" directional="true"/>
    <geom name="floor" type="plane" size="0 0 0.05" material="grid" contype="1" conaffinity="1" friction="1.0 0.005 0.0001"/>
    <body name="pelvis" pos="0 0 1.0">
      <freejoint name="root"/>
      <geom type="box" size="0.09 0.15 0.06" mass="{p['pelvis_m']}" rgba="0.3 0.3 0.35 1"/>
      <body name="torso" pos="0 0 0.27">
        <geom type="box" size="0.09 0.15 0.21" mass="{p['torso_m']}" rgba="0.1 0.45 0.8 1"/>
        <body name="neck_yaw_link" pos="0 0 0.21">
          <inertial pos="0 0 0" mass="0.05" diaginertia="1e-4 1e-4 1e-4"/>
          <joint name="neck_yaw" axis="0 0 1" range="-1.4 1.4" damping="0.05" armature="0.005"/>
          <body name="head" pos="0 0 0.0">
            <joint name="neck_pitch" axis="0 1 0" range="-0.6 0.6" damping="0.05" armature="0.005"/>
            <geom name="neck_visual" type="cylinder" fromto="0 0 -0.03 0 0 0.06" size="0.045" mass="0.001" contype="0" conaffinity="0" rgba="0.95 0.95 0.95 1"/>
            <geom type="sphere" pos="0 0 0.11" size="0.10" mass="{p['head_m']}" rgba="0.95 0.95 0.95 1"/>
          </body>
        </body>
{arm("left")}
{arm("right")}
      </body>
{leg("left")}
{leg("right")}
    </body>
  </worldbody>
  <actuator>
{actuators()}
  </actuator>
</mujoco>'''
    return xml


if __name__ == "__main__":
    open("model/sh22.xml", "w").write(build())
    import mujoco
    m = mujoco.MjModel.from_xml_path("model/sh22.xml")
    print("joints (actuated):", m.nu, " nq:", m.nq, " mass: %.1f kg" % m.body_mass.sum())
