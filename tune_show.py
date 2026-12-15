"""Search for a stable show.

    python tune_show.py --stage 1     # pelvis/leg task weights x amplitude  (already done once; defaults in run3.py come from it)
    python tune_show.py --stage 2     # straighter legs x faster choreography, using the stage-1 winner

Stage 2 runs the full show for com_height in {0.85, 0.92, 0.98, 1.03} and show_speed in {1.0, 1.5, 2.0}.
A run is "ok" when: no fall, pelvis-attitude error < 8 deg, and the pelvis is back at its standing height (within 5 cm)
at the end.  Among ok runs the straightest legs (largest com_height) and then the fastest choreography win.
Output: results/tune_show.csv and results/best_show_params.json  (use:  python run3.py show --params results/best_show_params.json --viewer)
"""
import argparse, itertools, json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
from run3 import simulate

ap = argparse.ArgumentParser()
ap.add_argument("--stage", type=int, default=2)
a = ap.parse_args()
os.makedirs("results", exist_ok=True)
rows = []
if a.stage == 1:
    grid = [dict(pel_w=p, leg_w=l, show_scale=s) for p, l, s in itertools.product([300.0, 1500.0, 4000.0], [0.5, 5.0, 30.0], [1.0, 0.6])]
else:
    grid = [dict(pel_w=4000.0, leg_w=5.0, show_scale=0.6, com_height=h, show_speed=v)
            for h, v in itertools.product([0.85, 0.92, 0.98, 1.03], [1.0, 1.5, 2.0])]
for ov in grid:
    try:
        res = simulate("show", overrides=dict(ov), quiet=True)
    except Exception as e:
        print("exception", ov, e); continue
    ok = (res["fell"] is None and res["max_tilt_err_deg"] < 8.0 and res["final_pelvis_z"] >= res["stand_pelvis_z"] - 0.05)
    row = dict(ov, ok=ok, survived=res["fell"] is None, tilt_err_deg=res["max_tilt_err_deg"], min_pelvis_z=float(res["min_pelvis_z"]),
               final_pelvis_z=res["final_pelvis_z"], stand_pelvis_z=res["stand_pelvis_z"], knee_deg=res["knee_deg"])
    rows.append(row); print(row)
rows.sort(key=lambda r: (not r["ok"], not r["survived"], -r.get("com_height", 0), -r.get("show_speed", 0), r["tilt_err_deg"]))
keys = list(rows[0].keys())
with open("results/tune_show.csv", "w") as f:
    f.write(",".join(keys) + "\n")
    for r in rows:
        f.write(",".join(str(r[k]) for k in keys) + "\n")
b = rows[0]
params = {k: b[k] for k in ("pel_w", "leg_w", "show_scale", "com_height", "show_speed") if k in b}
json.dump(dict(params=params, result=b), open("results/best_show_params.json", "w"), indent=2)
print("best:", b)
if not b["ok"]:
    print("WARNING: no run met all criteria (see results/tune_show.csv); the 'best' entry is only the least bad one.")
