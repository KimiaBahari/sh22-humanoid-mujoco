"""Fine-grained dump around the first violent landing of the run.

    python diagnose_run.py --com-height 0.95

Runs the run preset (2.5 m/s, actuators x1.5) and stops at the first moment the COM moves up faster than 1.0 m/s
(after t = 3 s) or the QP fails.  It prints the 30 rows (every 6 ms) before and the 12 rows after that moment:
planner state, planned vs measured COM height/velocity, MuJoCo's real contact force of each foot vs the QP's planned force,
foot heights, stance-leg joint angles and torques.  Send the whole output.
"""
import argparse, collections, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
from run3 import simulate

ap = argparse.ArgumentParser()
ap.add_argument("--com-height", type=float, default=0.95)
ap.add_argument("--speed", type=float, default=2.5)
ap.add_argument("--skew", type=float, default=1.0, help="swing_skew (1 = original swing, 0.6 = front-loaded)")
ap.add_argument("--extras", action="store_true", help="switch on contact gating, reach clamp and knee limit (off by default)")
a = ap.parse_args()
buf = collections.deque(maxlen=30)
state = dict(after=0, fails=0, triggered=False)


def row(d, r, wbc, ref, tau, plan):
    fz = r.foot_force(); com = r.com(); vel = r.com_vel()
    pz = ref["com"][0][2] if ref.get("com") is not None else float("nan")
    pv = ref["com"][1][2] if ref.get("com") is not None else float("nan")
    F = wbc.info.get("F", {})
    q = r.joint_pos()
    nm = r.names
    def ang(side):
        return [q[nm.index(f"{side}_{j}")] for j in ("hip_pitch", "knee", "ankle_pitch")]
    foot_z = {}
    for s in "LR":
        b = r.foot_body[s]
        foot_z[s] = float(r.d.xpos[b][2])
    tauk = {s: float(tau[nm.index(f"{'left' if s == 'L' else 'right'}_knee")]) for s in "LR"}
    return (f"t={d.time:6.3f} {getattr(plan, 'state', ''):6s} st={getattr(plan, 'stance', '')} tin={getattr(plan, 't', 0):.3f} "
            f"| comz={com[2]:.3f} (plan {pz:.3f}) vz={vel[2]:+.2f} (plan {pv:+.2f}) vx={vel[0]:.2f} "
            f"| Fz real L/R={fz['L']:6.0f}/{fz['R']:6.0f} QP-F={ {k: int(v[2]) for k, v in F.items()} } gated={wbc.info.get('gated')} "
            f"| ankle_z L/R={foot_z['L']:.3f}/{foot_z['R']:.3f} "
            f"| L hip/knee/ankle={np.round(ang('left'), 2)} R={np.round(ang('right'), 2)} knee_tau L/R={tauk['L']:.0f}/{tauk['R']:.0f} "
            f"| rpy={np.round(r.pelvis_rpy(), 2)} fails={wbc.fail}")


def trace(i, d, r, wbc, ref, tau, plan):
    if i % 3:
        return False
    line = row(d, r, wbc, ref, tau, plan)
    if not state["triggered"]:
        buf.append(line)
        if d.time > 3.0 and (r.com_vel()[2] > 1.0 or wbc.fail > state["fails"]):
            state["triggered"] = True
            print("---- 30 rows before the event ----")
            for l in buf:
                print(l)
            print("---- event and after ----")
        state["fails"] = wbc.fail
        return False
    print(line)
    state["after"] += 1
    return state["after"] >= 12


simulate("run", 12.0, a.speed, com_height=a.com_height, tau_scale=1.5, ramp=5.0, quiet=True, trace=trace, overrides=dict(swing_skew=a.skew, **(dict(gate=1, reach_clamp=1, knee_limit=1) if a.extras else {})))
if not state["triggered"]:
    print("No violent event in 12 s: the run is stable at this COM height.")
