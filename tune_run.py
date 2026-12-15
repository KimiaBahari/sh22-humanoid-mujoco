"""Random-search tuning of the running controller (config.RUN).

    python tune_run.py --trials 30 --speed 2.0 --time 20 --seed 0

Every trial runs a headless simulation with randomly perturbed RUN parameters and is scored by DISTANCE:
    fell      -> score = forward distance before the fall [m]
    survived  -> score = 100 + 0.3*forward distance [m] - human-likeness penalty      (any survivor beats any faller)
    penalty   = 0.3*(cadence outside 140-200 steps/min) + 0.2*(measured flight outside 12-35 %) + 0.2*(100 - L/R alternation %)
Results: results/tune_run.csv (all trials) and results/best_run_params.json (best trial).
Use the best parameters with:   python run_all.py --params results/best_run_params.json
"""
import argparse, copy, csv, json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
import config as C
from run3 import simulate

RANGES = dict(Tf=(0.06, 0.14), Ts=(0.18, 0.28), k_fb=(0.05, 0.20), k_vy=(0.08, 0.25), k_y=(0.5, 1.2),
              c_x=(0.7, 1.1), swing_h=(0.08, 0.16), arm_gain=(1.0, 2.5), lean=(0.0, 0.12), width=(0.12, 0.22), swing_skew=(0.5, 1.0))


def score(res, T):
    if res["fell"] is not None:
        return float(res["forward_m"])
    cad, fl, alt = res["cadence_spm"], res["flight_meas_pct"], res["alternation_pct"]
    pen = 0.3 * max(0.0, 140 - cad, cad - 200) + 0.2 * max(0.0, 12 - fl, fl - 35) + 0.2 * (100 - alt)
    return 100.0 + 0.3 * float(res["forward_m"]) - pen


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=30)
    ap.add_argument("--speed", type=float, default=2.0)
    ap.add_argument("--time", type=float, default=20.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--tau-scale", type=float, default=1.0)
    ap.add_argument("--init", default=None, help="JSON with RUN parameters used as centre of the search")
    ap.add_argument("--ramp", type=float, default=None)
    ap.add_argument("--com-height", type=float, default=None)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    base = copy.deepcopy(C.RUN)
    if a.init:
        base.update(json.load(open(a.init))["params"])
    os.makedirs("results", exist_ok=True)
    best, best_s = None, -1e9
    with open("results/tune_run.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["trial", "score", "fell", "forward_m", "flight_pct", "peak_torque", *RANGES.keys()])
        for k in range(a.trials + 1):
            C.RUN.clear(); C.RUN.update(base)
            if k == 0:
                ov = {}                                          # trial 0 = current default parameters
            else:
                ov = {n: float(rng.uniform(*r)) for n, r in RANGES.items()}
                ov = {n: (0.5 * (v + base[n]) if rng.random() < 0.5 else v) for n, v in ov.items()}   # stay near the default
            try:
                res = simulate("run", a.time, a.speed, overrides=ov, quiet=True, tau_scale=a.tau_scale, ramp=a.ramp, com_height=a.com_height)
            except Exception as e:                               # a crashed trial is just a bad trial
                print(f"trial {k}: exception {e}"); continue
            s = score(res, a.time)
            row_params = {n: ov.get(n, base[n]) for n in RANGES}
            w.writerow([k, round(s, 2), res["fell"], res["forward_m"], res["flight_pct"], res["peak_torque"], *row_params.values()])
            f.flush()
            print(f"trial {k:3d} score={s:6.2f} fell={res['fell']} fwd={res['forward_m']} flight={res['flight_meas_pct']}% cad={res['cadence_spm']:.0f} step={res['step_len_m']} alt={res['alternation_pct']:.0f}% peak={res['peak_torque']}")
            if s > best_s:
                best_s, best = s, row_params
    if best is not None:
        json.dump(dict(score=best_s, speed=a.speed, tau_scale=a.tau_scale, com_height=a.com_height, params=best), open("results/best_run_params.json", "w"), indent=2)
        print("best score", round(best_s, 2), "->", "results/best_run_params.json")


if __name__ == "__main__":
    main()
