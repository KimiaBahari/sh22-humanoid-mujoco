"""Create report figures from results/*.csv :   python make_figures.py"""
import glob, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)
os.makedirs("results/figs", exist_ok=True)


def load(path):
    return np.genfromtxt(path, delimiter=",", names=True)


for path in sorted(glob.glob("results/*.csv")):
    name = os.path.splitext(os.path.basename(path))[0]
    if name.startswith("tune_"):
        continue
    D = load(path)
    if D.size < 5:
        continue
    fig, ax = plt.subplots(2, 2, figsize=(11, 6.5))
    ax[0, 0].plot(D["t"], D["x"]); ax[0, 0].set_title("forward position x [m]"); ax[0, 0].set_xlabel("t [s]")
    ax[0, 1].plot(D["t"], D["vx"], label="COM vx"); ax[0, 1].set_title("forward COM velocity [m/s]"); ax[0, 1].set_xlabel("t [s]")
    ax[1, 0].plot(D["t"], D["z"], label="pelvis z"); ax[1, 0].plot(D["t"], D["com_z"], label="COM z")
    ax[1, 0].set_title("height [m]"); ax[1, 0].legend(); ax[1, 0].set_xlabel("t [s]")
    ax[1, 1].plot(D["t"], np.degrees(D["roll"]), label="roll"); ax[1, 1].plot(D["t"], np.degrees(D["pitch"]), label="pitch")
    ax[1, 1].set_title("pelvis tilt [deg]"); ax[1, 1].legend(); ax[1, 1].set_xlabel("t [s]")
    fig.suptitle(name); fig.tight_layout(); fig.savefig(f"results/figs/{name}_overview.png", dpi=140); plt.close(fig)
    # contact timeline (flight phase = both feet off the ground)
    fig, ax = plt.subplots(figsize=(11, 2.2))
    cl = (D["fz_L"] > 20) if "fz_L" in D.dtype.names else D["contact_L"]
    cr = (D["fz_R"] > 20) if "fz_R" in D.dtype.names else D["contact_R"]
    ax.fill_between(D["t"], 0, cl.astype(float), step="mid", alpha=0.6, label="left foot")
    ax.fill_between(D["t"], 1.2, 1.2 + cr.astype(float), step="mid", alpha=0.6, label="right foot")
    ax.set_yticks([]); ax.set_xlabel("t [s]"); ax.set_title(f"{name}: foot contact (measured)"); ax.legend(loc="upper right")
    fig.tight_layout(); fig.savefig(f"results/figs/{name}_contacts.png", dpi=140); plt.close(fig)
print("figures written to results/figs/")
