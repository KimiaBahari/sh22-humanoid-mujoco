"""Run every experiment of the project headless and write results/ (CSV logs, summary.json, summary.md).

    python run_all.py                     # all experiments, 3-5 minutes of simulation each at most
    python run_all.py --videos            # also record mp4 files (needs ffmpeg)
    python run_all.py --params results/best_run_params.json   # use tuned RUN parameters
    python run_all.py --only run_1.5 show
"""
import argparse, copy, json, os, subprocess, sys, re
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
import config as C
from run3 import simulate

EXPERIMENTS = {          # name: (mode, kwargs)
    "walk_0.4":       ("walk", dict(speed=0.4, time_s=30.0)),
    "walk_0.4_push":  ("walk", dict(speed=0.4, time_s=15.0, push=50.0)),
    "run_1.5":        ("run",  dict(speed=1.5, time_s=30.0)),
    "run_2.0":        ("run",  dict(speed=2.0, time_s=20.0)),
    "run_2.5_strong": ("run",  dict(speed=2.5, time_s=15.0, tau_scale=1.5, ramp=5.0)),   # 1.5x actuator limits (modelling assumption)
    "show":           ("show", dict()),
}


def stand_test(video=False):
    """Standing + sideways push with the computed-torque controller (run.py stand --push)."""
    out = subprocess.run([sys.executable, "run.py", "stand", "--push", "--log", "results/stand.csv"] + (["--video", "results/stand.mp4"] if video else []), capture_output=True, text=True).stdout.strip().splitlines()
    line = out[-1] if out else ""
    m = re.search(r"fell=(\S+).*min_pelvis_z=(\S+) max_tilt=(\S+)deg", line)
    return dict(mode="stand+push", raw=line, fell=None if (m and m.group(1) == "no") else (m.group(1) if m else "?"),
                min_pelvis_z=float(m.group(2)) if m else None, max_tilt_deg=float(m.group(3)) if m else None,
                knee_deg=float(re.search(r'knee_at_stand=(\d+)', line).group(1)) if re.search(r'knee_at_stand=(\d+)', line) else None,
                simulated=10.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--videos", action="store_true")
    ap.add_argument("--params", default=None)
    ap.add_argument("--only", nargs="*", default=None)
    a = ap.parse_args()
    os.makedirs("results", exist_ok=True)
    base_run, base_walk = copy.deepcopy(C.RUN), copy.deepcopy(C.WALK)
    tuned = json.load(open(a.params))["params"] if a.params else {}
    summary = {}
    if not a.only or "stand" in a.only:
        print("== stand + push"); summary["stand+push"] = stand_test(a.videos); print(summary["stand+push"]["raw"])
    for name, (mode, kw) in EXPERIMENTS.items():
        if a.only and name not in a.only:
            continue
        C.RUN.clear(); C.RUN.update(base_run); C.WALK.clear(); C.WALK.update(base_walk)
        print("==", name)
        extra = dict(video=f"results/{name}.mp4") if a.videos else {}
        try:
            res = simulate(mode, log=f"results/{name}.csv", overrides=tuned if mode == "run" else None, **kw, **extra)
        except SystemExit as e:                      # e.g. ffmpeg missing: say so and continue without video
            print("  skipped video:", e)
            res = simulate(mode, log=f"results/{name}.csv", overrides=tuned if mode == "run" else None, **kw)
        summary[name] = res
    json.dump(summary, open("results/summary.json", "w"), indent=2)
    with open("results/summary.md", "w") as f:
        f.write("| experiment | simulated [s] | fell | knee at stand [deg] | max tilt [deg] | forward [m] | measured flight [%] | cadence [steps/min] | step length [m] | peak torque [Nm] |\n")
        f.write("|---|---|---|---|---|---|---|---|---|---|\n")
        for n, r in summary.items():
            f.write(f"| {n} | {r.get('simulated', '-')} | {'no' if r.get('fell') is None else r['fell']} | {r.get('knee_deg', '-')} | {r.get('max_tilt_deg', '-')} | "
                    f"{r.get('forward_m', r.get('forward_distance', '-'))} | {r.get('flight_meas_pct', '-')} | {r.get('cadence_spm', '-')} | {r.get('step_len_m', '-')} | {r.get('peak_torque', '-')} |\n")
    print("wrote results/summary.json and results/summary.md")


if __name__ == "__main__":
    main()
