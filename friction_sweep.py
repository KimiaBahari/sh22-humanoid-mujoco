"""How slippery a floor can the robot take?   python friction_sweep.py

Runs standing (with the 100 N push), walking (0.4 m/s) and running (preset) for several floor friction coefficients (default floor: 0.6)
and prints / writes  results/friction_sweep.md .  The QP uses 0.85 x the friction value in its friction pyramid.
"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
from run3 import simulate

os.makedirs("results", exist_ok=True)
rows = ["| friction | stand + 100 N push | walk 0.4 m/s (15 s) | run 2.5 m/s (15 s) |", "|---|---|---|---|"]
for mu in (1.0, 0.8, 0.6, 0.5, 0.4, 0.3):
    out = []
    for mode, kw in (("stand", dict(push=100.0)), ("walk", dict(time_s=15.0, speed=0.4)), ("run", dict(time_s=15.0, speed=2.5, tau_scale=1.5, ramp=5.0))):
        try:
            r = simulate(mode, friction=mu, quiet=True, **kw)
            out.append("stays up" if r["fell"] is None else f"falls at {r['fell']:.1f} s")
        except Exception as e:
            out.append(f"error: {e}")
    rows.append(f"| {mu} | " + " | ".join(out) + " |"); print(rows[-1])
open("results/friction_sweep.md", "w").write("\n".join(rows) + "\n")
