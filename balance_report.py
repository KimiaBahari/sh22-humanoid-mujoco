"""CoM / CoP / DCM balance report of all four behaviours.

    python balance_report.py                 # stand+push, forward push, walk, run, show  ->  results/balance_*.csv, results/figs/balance_*.png, results/balance_summary.md
    python balance_report.py --only stand walk
    python balance_report.py --plots-only    # redraw figures/table from existing CSV logs

For every behaviour it measures (balance_metrics.py): CoM, CoP (from the MuJoCo contact forces), DCM (capture point), the support polygon and the signed
margins of CoM / DCM / CoP to its boundary, contact force, friction utilisation, joint torques, mechanical power, energy and cost of transport.
"""
import argparse, json, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)

SCENARIOS = {          # name: (mode, kwargs for simulate)
    "stand_push_lateral": ("stand", dict(push=100.0, push_dir="y", push_dur=0.2, push_t=5.0)),
    "stand_push_forward": ("stand", dict(push=100.0, push_dir="x", push_dur=0.2, push_t=5.0)),
    "walk": ("walk", dict(time_s=20.0, speed=0.4)),
    "run": ("run", dict(time_s=15.0, speed=2.5, tau_scale=1.5, ramp=5.0)),
    "show": ("show", dict()),
}


def load(name):
    p = f"results/balance_{name}.csv"
    return np.genfromtxt(p, delimiter=",", names=True) if os.path.exists(p) else None


def plot_time(name, D):
    t = D["t"]
    fig, ax = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    for k, (c, xi, cp, lo, hi, lab) in enumerate((("c_x", "dcm_x", "cop_x", "poly_xmin", "poly_xmax", "x (forward)"),
                                                 ("c_y", "dcm_y", "cop_y", "poly_ymin", "poly_ymax", "y (left)"))):
        a = ax[k]
        a.fill_between(t, D[lo], D[hi], color="#cfe3f5", label="support polygon extent")
        a.plot(t, D[c], label="CoM"); a.plot(t, D[xi], label="DCM (capture point)"); a.plot(t, D[cp], label="CoP", lw=1)
        a.set_ylabel(lab + " [m]")
        if name in ("walk", "run"):                           # keep the plot readable: the robot travels, so show relative to the CoM
            a.cla(); a.fill_between(t, D[lo] - D[c], D[hi] - D[c], color="#cfe3f5", label="support polygon extent")
            a.plot(t, D[xi] - D[c], label="DCM − CoM"); a.plot(t, D[cp] - D[c], label="CoP − CoM", lw=1); a.axhline(0, color="k", lw=0.5)
            a.set_ylabel(lab + " relative to the CoM [m]")
        a.legend(fontsize=7, ncol=4, loc="upper right")
    a = ax[2]
    a.plot(t, 100 * D["margin_cop"], label="CoP margin"); a.plot(t, 100 * D["margin_com"], label="CoM margin"); a.plot(t, 100 * D["margin_dcm"], label="DCM margin")
    a.axhline(0, color="r", lw=1); a.set_ylabel("margin to polygon edge [cm]"); a.set_xlabel("t [s]"); a.legend(fontsize=7, ncol=3)
    fig.suptitle(f"{name}: CoM, DCM, CoP and support polygon  (margin < 0 = outside)")
    fig.tight_layout(); os.makedirs("results/figs", exist_ok=True); fig.savefig(f"results/figs/balance_{name}.png", dpi=140); plt.close(fig)


def plot_top(name, D):
    fig, ax = plt.subplots(figsize=(5.5, 6))
    sel = D["t"] > 0.5
    x0, x1, y0, y1 = (np.nanmin(D["poly_xmin"][sel]), np.nanmax(D["poly_xmax"][sel]), np.nanmin(D["poly_ymin"][sel]), np.nanmax(D["poly_ymax"][sel]))
    ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec="#1f77b4", lw=2, label="support polygon (bounding box)"))
    ax.plot(D["c_x"][sel], D["c_y"][sel], label="CoM"); ax.plot(D["dcm_x"][sel], D["dcm_y"][sel], label="DCM"); ax.plot(D["cop_x"][sel], D["cop_y"][sel], ".", ms=2, label="CoP")
    ax.set_aspect("equal"); ax.set_xlabel("x forward [m]"); ax.set_ylabel("y left [m]"); ax.legend(fontsize=7); ax.set_title(f"{name}: top view")
    fig.tight_layout(); fig.savefig(f"results/figs/balance_{name}_top.png", dpi=140); plt.close(fig)


def table(summary):
    cols = [("support_pct", "support [%]"), ("cop_inside_pct", "CoP inside [%]"), ("min_margin_cop_cm", "min CoP margin [cm]"),
            ("min_margin_com_cm", "min CoM margin [cm]"), ("dcm_outside_pct", "DCM outside [%]"), ("peak_Fz_over_weight", "peak Fz / weight"),
            ("max_friction_util", "max friction use"), ("max_torque_fraction", "max torque / limit"), ("mean_power_W", "mean power [W]"),
            ("energy_J", "energy [J]"), ("cost_of_transport", "CoT")]
    L = ["| behaviour | " + " | ".join(c[1] for c in cols) + " |", "|---|" + "---|" * len(cols)]
    for n, s in summary.items():
        L.append(f"| {n} | " + " | ".join(str(s.get(k, "–")) for k, _ in cols) + " |")
    L.append("\nPeak joint torques [N·m]: " + "; ".join(f"{n}: knee {s.get('peak_left_knee_Nm', '–')}, ankle {s.get('peak_left_ankle_pitch_Nm', '–')}, hip {s.get('peak_left_hip_pitch_Nm', '–')}" for n, s in summary.items()))
    return "\n".join(L)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", nargs="*", default=None)
    ap.add_argument("--plots-only", action="store_true")
    a = ap.parse_args()
    os.makedirs("results", exist_ok=True)
    summary = json.load(open("results/balance_summary.json")) if (a.plots_only and os.path.exists("results/balance_summary.json")) else {}
    if not a.plots_only:
        from run3 import simulate
        for name, (mode, kw) in SCENARIOS.items():
            if a.only and name not in a.only:
                continue
            print("==", name)
            res = simulate(mode, balance_log=f"results/balance_{name}.csv", quiet=False, **kw)
            summary[name] = dict(res.get("balance", {}), fell=res.get("fell"), simulated=res.get("simulated"))
        json.dump(summary, open("results/balance_summary.json", "w"), indent=2)
    for name in SCENARIOS:
        D = load(name)
        if D is None or D.size < 5:
            continue
        plot_time(name, D)
        if name.startswith("stand") or name == "show":
            plot_top(name, D)
    open("results/balance_summary.md", "w").write(table(summary) + "\n")
    print(table(summary)); print("figures: results/figs/balance_*.png")


if __name__ == "__main__":
    main()
