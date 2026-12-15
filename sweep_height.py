"""How straight can the RUN be?   python sweep_height.py

Runs 2.5 m/s with 1.5x actuators (the preset of `python run3.py run`) for several standing COM heights, 15 s each.
0.85 m = original deep crouch (knee ~93 deg).  Larger = straighter knees.  Pick the largest height that shows fell=None.
"""
import argparse, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
from run3 import simulate

ap = argparse.ArgumentParser()
ap.add_argument("--skew", type=float, default=0.6, help="swing_skew used for COM heights above 0.85 (1 = original)")
a = ap.parse_args()
print(f"{'height':>6} {'knee':>5} {'fell':>8} {'forward':>8} {'flight%':>8} {'cad':>5} {'step':>5} {'tilt':>5} {'peak':>5}")
for h in [0.85, 0.90, 0.95, 1.00, 1.03]:
    try:
        r = simulate("run", 15.0, 2.5, com_height=h, quiet=True, tau_scale=1.5, ramp=5.0, overrides=dict(swing_skew=(a.skew if h > 0.851 else 1.0)))
    except Exception as e:
        print(h, "exception", e); continue
    print(f"{h:6.2f} {r['knee_deg']:5.0f} {str(r['fell'])[:8]:>8} {r['forward_m']:8.1f} {r['flight_meas_pct']:8.1f} "
          f"{r['cadence_spm']:5.0f} {r['step_len_m']:5.2f} {r['max_tilt_deg']:5.1f} {r['peak_torque']:5.0f}")
