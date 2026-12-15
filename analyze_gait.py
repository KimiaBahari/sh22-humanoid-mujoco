"""Objective 'does it run like a human?' check from a log written by run3.py --log.

    python run3.py run --speed 2.0 --time 30 --log results/run_check.csv
    python analyze_gait.py results/run_check.csv

Uses MEASURED vertical foot forces (fz_L, fz_R).  Steady state = last 50 % of the log (after the speed ramp).
Reference ranges are rough, commonly reported values for recreational running (not exact citations);
use them as a sanity check, not as a pass/fail test.
"""
import sys
import numpy as np

path = sys.argv[1] if len(sys.argv) > 1 else "results/run_1.5.csv"
D = np.genfromtxt(path, delimiter=",", names=True)
if "fz_L" not in D.dtype.names:
    sys.exit("This log has no measured foot forces: re-create it with the current run3.py (--log).")
fell = bool(D["z"][-1] < 0.5)
if fell:                                   # the log ends with a fall: drop the last second so the fall does not pollute the numbers
    keep = D["t"] < D["t"][-1] - 1.0
    print("WARNING: this run FELL, so the numbers below describe the gait before the fall and a falling gait is not a valid result.")
    D = D[keep]
n0 = len(D) // 2
S = D[n0:]
t = S["t"]; dt = t[1] - t[0]
thr = 20.0
cL, cR = S["fz_L"] > thr, S["fz_R"] > thr


def touchdowns(c, min_air=0.04):
    """rising edges of the contact signal, ignoring impact bounce (the foot must have been in the air >= 40 ms)"""
    out = []
    off = None
    for i in range(1, len(c)):
        if not c[i]:
            if off is None:
                off = i
        elif not c[i - 1] and off is not None:
            if (i - off) * dt >= min_air:
                out.append(i)
            off = None
    return np.array(out, dtype=int)


tdL, tdR = touchdowns(cL), touchdowns(cR)
events = sorted([(i, "L") for i in tdL] + [(i, "R") for i in tdR])
T = t[-1] - t[0]
cadence = 60.0 * len(events) / T
alt = np.mean([events[k][1] != events[k + 1][1] for k in range(len(events) - 1)]) if len(events) > 1 else float("nan")
flight = np.mean(~cL & ~cR) * 100
double = np.mean(cL & cR) * 100
stance = []
for c, td in ((cL, tdL), (cR, tdR)):
    for i in td:
        j = i
        while j < len(c) and c[j]:
            j += 1
        if j < len(c):
            stance.append((j - i) * dt)
speed = (S["x"][-1] - S["x"][0]) / T
step_len = speed / (cadence / 60.0) if cadence > 0 else float("nan")
vert = (S["com_z"].max() - S["com_z"].min()) * 100
lean = np.degrees(S["pitch"].mean())
roll_sd = np.degrees(S["roll"].std())
arm_corr = np.corrcoef(S["arm_L"], S["arm_R"])[0, 1]

print(f"file: {path}   steady-state window: {t[0]:.1f}-{t[-1]:.1f} s")
rows = [
    ("mean speed [m/s]", f"{speed:.2f}", "jogging ~2-3.5, sprint > 5"),
    ("cadence [steps/min]", f"{cadence:.0f}", "~150-190"),
    ("step length [m]", f"{step_len:.2f}", "~0.7-1.3 at jogging speeds"),
    ("feet alternate L/R [%]", f"{100*alt:.0f}", "~100"),
    ("flight time [% of time]", f"{flight:.0f}", "~15-35"),
    ("double-support time [%]", f"{double:.0f}", "~0 in running (only walking has it)"),
    ("mean stance time [s]", f"{np.mean(stance):.2f}" if stance else "n/a", "~0.2-0.3"),
    ("vertical COM oscillation [cm]", f"{vert:.1f}", "~6-10"),
    ("mean pelvis forward lean [deg]", f"{lean:.1f}", "~3-10"),
    ("roll std [deg]", f"{roll_sd:.1f}", "small (<3)"),
    ("arm swing correlation L vs R", f"{arm_corr:.2f}", "strongly negative (arms swing in anti-phase)"),
]
w = max(len(r[0]) for r in rows)
for a, b, c in rows:
    print(f"  {a:<{w}}  {b:>8}   (human-like: {c})")
