"""Push-recovery study with impulses (N·s) and the LIPM bound.

    python push_sweep.py                 # standing: 4 directions x 9 impulses, then walking (a few impulses) -> results/push_sweep.{csv,md}, results/figs/push_sweep_*.png
    python push_sweep.py --no-walk       # standing only
    python push_sweep.py --dur 0.1       # push duration in s (default 0.1: force = impulse / duration)

The push is a horizontal force on the pelvis.  For the standing robot the closed form J_max = M ω a (lipm_theory.py) is the reference value for the ankle strategy
(feet fixed, CoP limited to the sole, instantaneous push); the plots draw it as a dashed line. Measured on the author's machine: forward / backward survived up to 30 N·s
(theory 24.7), lateral up to 35 N·s (theory 30.9), i.e. 13–21 % above the reference value.
"""
import argparse, csv, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
from robot_spec import Model

G = 9.81
M = Model().com(Model().walk({}, (0, 0, 1.0)))[0]
ZC = 1.077                                  # straight stance used by `run.py stand`
A = {"x": 0.14, "-x": 0.14, "y": 0.175, "-y": 0.175}
simulate = None                             # imported lazily (needs MuJoCo); tests replace it


def jmax(direction):
    return M * np.sqrt(G / ZC) * A[direction]


def excursion(path, t_push):
    D = np.genfromtxt(path, delimiter=",", names=True)
    t = D["t"]; pre = t < t_push
    c0 = np.array([D["c_x"][pre][-1], D["c_y"][pre][-1]])
    sel = t >= t_push
    dev = np.hypot(D["c_x"][sel] - c0[0], D["c_y"][sel] - c0[1])
    return float(dev.max()), float(np.nanmin(D["margin_cop"][sel])), float(np.nanmin(D["margin_dcm"][sel]))


def run_stand(J, d, dur, t_push=3.0):
    tmp = "results/_push_tmp.csv"
    res = simulate("stand", time_s=8.0, push=J / dur, push_dir=d, push_dur=dur, push_t=t_push, balance_log=tmp, quiet=True)
    try:
        exc, mcop, mdcm = excursion(tmp, t_push)
    except Exception:
        exc, mcop, mdcm = float("nan"), float("nan"), float("nan")
    return dict(behaviour="stand", direction=d, J=J, force=J / dur, fell=res["fell"] is not None, fell_time=res["fell"], max_tilt_deg=res["max_tilt_deg"],
                com_excursion_cm=100 * exc, min_cop_margin_cm=100 * mcop, min_dcm_margin_cm=100 * mdcm)


def run_walk(J, d, dur, t_push=8.0):
    res = simulate("walk", time_s=16.0, speed=0.4, push=J / dur, push_dir=d, push_dur=dur, push_t=t_push, quiet=True)
    return dict(behaviour="walk", direction=d, J=J, force=J / dur, fell=res["fell"] is not None, fell_time=res["fell"], max_tilt_deg=res["max_tilt_deg"],
                com_excursion_cm=float("nan"), min_cop_margin_cm=float("nan"), min_dcm_margin_cm=float("nan"))


def plot(rows):
    os.makedirs("results/figs", exist_ok=True)
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.2), sharey=True)
    for ax, dirs, ttl in zip(axs, (("x", "-x"), ("y", "-y")), ("forward / backward push", "lateral push")):
        for d, mk in zip(dirs, ("o", "s")):
            R = [r for r in rows if r["behaviour"] == "stand" and r["direction"] == d]
            ok = [r for r in R if not r["fell"]]; bad = [r for r in R if r["fell"]]
            ax.plot([r["J"] for r in R], [r["com_excursion_cm"] for r in R], "-", color="gray", lw=0.8)
            ax.scatter([r["J"] for r in ok], [r["com_excursion_cm"] for r in ok], marker=mk, color="green", label=f"{d}: stays up")
            ax.scatter([r["J"] for r in bad], [r["com_excursion_cm"] for r in bad], marker="x", color="red", s=60, label=f"{d}: falls")
        ax.axvline(jmax(dirs[0]), color="k", ls="--", lw=1); ax.text(jmax(dirs[0]) + 0.4, 0.55, f"LIPM bound  M ω a = {jmax(dirs[0]):.1f} N·s", fontsize=8, rotation=90, transform=ax.get_xaxis_transform())
        ax.set_xlabel("impulse J [N·s]"); ax.set_title(ttl); ax.legend(fontsize=7)
    axs[0].set_ylabel("peak CoM excursion after the push [cm]")
    fig.suptitle("Standing push recovery: simulation vs. the CoP-limited LIPM bound"); fig.tight_layout(); fig.savefig("results/figs/push_sweep_stand.png", dpi=140); plt.close(fig)


def main():
    global simulate
    ap = argparse.ArgumentParser()
    ap.add_argument("--dur", type=float, default=0.1)
    ap.add_argument("--no-walk", action="store_true")
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    if simulate is None:
        from run3 import simulate as sim
        simulate = sim
    os.makedirs("results", exist_ok=True)
    Js = [10, 20, 30, 40] if a.quick else [5, 10, 15, 20, 25, 30, 35, 40, 50]
    rows = []
    for d in ("x", "-x", "y", "-y"):
        for J in Js:
            r = run_stand(J, d, a.dur); rows.append(r)
            print(f"stand {d:>2} J={J:>3} N·s F={r['force']:.0f} N  fell={r['fell']}  excursion={r['com_excursion_cm']:.1f} cm")
    if not a.no_walk:
        for d in ("y", "-y", "x", "-x"):
            for J in ([10, 20] if a.quick else [5, 10, 15, 20, 25, 30]):
                r = run_walk(J, d, a.dur); rows.append(r)
                print(f"walk  {d:>2} J={J:>3} N·s F={r['force']:.0f} N  fell={r['fell']}")
    with open("results/push_sweep.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    L = ["| behaviour | direction | J [N·s] | force [N] | fell | peak CoM excursion [cm] | min CoP margin [cm] |", "|---|---|---|---|---|---|---|"]
    for r in rows:
        L.append(f"| {r['behaviour']} | {r['direction']} | {r['J']} | {r['force']:.0f} | {'yes' if r['fell'] else 'no'} | {r['com_excursion_cm']:.1f} | {r['min_cop_margin_cm']:.1f} |")
    mx = {d: max([r['J'] for r in rows if r['behaviour'] == 'stand' and r['direction'] == d and not r['fell']] or [0]) for d in A}
    L.append("\nLargest impulse survived while standing [N·s]: " + ", ".join(f"{d}: {mx[d]} (LIPM bound {jmax(d):.1f})" for d in A))
    open("results/push_sweep.md", "w").write("\n".join(L) + "\n")
    plot(rows)
    print("\n".join(L[-1:])); print("wrote results/push_sweep.csv, results/push_sweep.md, results/figs/push_sweep_stand.png")


if __name__ == "__main__":
    main()
