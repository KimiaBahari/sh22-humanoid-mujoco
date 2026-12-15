"""How fast and how straight can the show be?   python sweep_show.py

Runs the whole-body show (PD + quasi-static IK) for several standing COM heights and choreography speeds.
Columns: knee angle at stand, fell?, max pelvis tilt (the bow itself is ~26 deg), final pelvis height vs stand height,
choreography amplitude (1.0 = full).
"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
from run import simulate_pd

print(f"{'height':>6} {'speed':>5} {'knee':>5} {'fell':>6} {'tilt':>5} {'final_z/stand_z':>16} {'ik_scale':>8}")
for h in [1.075]:
    for v, sc in [(v, sc) for v in (1.0, 1.5, 1.75, 2.0) for sc in (1.0, 0.8, 0.6)]:
        try:
            r = simulate_pd("show", com_height=h, show_speed=v, quiet=True, show_scale=sc)
        except Exception as e:
            print(h, v, "exception", e); continue
        print(f"{h:6.3f} {v:5.1f} {r['knee_deg']:5.0f} {str(r['fell']):>6} {r['max_tilt_deg']:5.1f} "
              f"{r['final_pelvis_z']:7.3f}/{r['stand_pelvis_z']:.3f} {sc:>8}")
