"""Build the `visuals/` folder (schematics, GIFs, montages) for the report and the slides.

    python make_visuals.py                 # schematics (always) + GIFs/montages of the videos that exist in results/
    python make_visuals.py --schematics    # only the schematics (no ffmpeg needed)

Schematics  : architecture, gait timelines (from config.py), leg singularity (from the leg lengths)  [+ the ones made by robot_spec.py / lipm_theory.py]
GIFs        : visuals/gifs/{stand,walk,run,show}.gif and hero.gif (2x2 grid)  — made from results/*.mp4 (run `python run_all.py --videos` first)
Montages    : visuals/montages/*.png  six frames per behaviour (static "movement strips" for slides and the report)
"""
import argparse, os, re, shutil, subprocess, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)
import config as C

SRC = {   # name: (source mp4, start s, length s, gif width, fps)
    "stand": ("results/stand.mp4", 0, 10, 480, 12),
    "walk": ("results/walk_0.4.mp4", 0, 12, 480, 12),
    "run": ("results/run_2.5_strong.mp4", 2, 9, 480, 15),
    "show": ("results/show.mp4", 0, 20, 400, 10),
}


# ----------------------------------------------------------------------------- schematics
def box(ax, xy, w, h, text, fc):
    ax.add_patch(FancyBboxPatch(xy, w, h, boxstyle="round,pad=0.02", fc=fc, ec="#333", lw=1.2))
    ax.text(xy[0] + w / 2, xy[1] + h / 2, text, ha="center", va="center", fontsize=9)


def arrow(ax, a, b, text=None):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=14, lw=1.3, color="#333"))
    if text:
        ax.text((a[0] + b[0]) / 2, (a[1] + b[1]) / 2 + 0.03, text, ha="center", fontsize=7.5)


def architecture():
    fig, ax = plt.subplots(figsize=(11.5, 5.4)); ax.axis("off"); ax.set_xlim(-0.03, 1.03); ax.set_ylim(0, 1)
    ax.text(0.5, 0.96, "SH-22 control architecture", ha="center", fontsize=13, weight="bold")
    W, H = 0.17, 0.15
    ax.text(0.0, 0.84, "Walk / run", fontsize=10, weight="bold", color="#1f77b4")
    top = [(0.0, "speed command\nv, direction", "#eef"), (0.215, "planner\nLIPM + capture point (walk)\nCoM parabola + Raibert (run)", "#cfe3f5"),
           (0.43, "reference\nCoM p, v, a · foot paths\ncontacts · pelvis pitch", "#fff2cc"), (0.645, "whole-body QP (OSQP)\ntasks + contact wrenches\nfriction · CoP · torque", "#cfe3f5")]
    for x, t, c in top:
        box(ax, (x, 0.66), W, H, t, c)
    for x in (0.0, 0.215, 0.43):
        arrow(ax, (x + W + 0.005, 0.735), (x + 0.215 - 0.005, 0.735))
    ax.text(0.0, 0.54, "Stand / show", fontsize=10, weight="bold", color="#2ca02c")
    bot = [(0.0, "choreography\narms · neck · CoM offsets\npelvis pitch (bow)", "#eef"), (0.215, "quasi-static leg IK\nfeet flat, pelvis moved so\nthe CoM is over the sole", "#d9f0d3"),
           (0.43, "joint trajectories\nq, q̇, q̈ (20 ms table)", "#fff2cc"), (0.645, "joint PD + feed-forward\ngravity and contact torque", "#d9f0d3")]
    for x, t, c in bot:
        box(ax, (x, 0.36), W, H, t, c)
    for x in (0.0, 0.215, 0.43):
        arrow(ax, (x + W + 0.005, 0.435), (x + 0.215 - 0.005, 0.435))
    box(ax, (0.87, 0.48), 0.14, 0.18, "MuJoCo\n2 ms step\ncontacts, friction", "#f4cccc")
    arrow(ax, (0.82, 0.735), (0.87, 0.61), "τ"); arrow(ax, (0.82, 0.435), (0.87, 0.53), "τ")
    box(ax, (0.215, 0.10), 0.60, 0.12, "measured state: q, q̇, CoM, CoM velocity, foot contact force\n→ fed back to the planner (walk/run) and to every controller", "#eee")
    arrow(ax, (0.94, 0.48), (0.82, 0.16))
    fig.tight_layout(); fig.savefig("visuals/schematics/architecture.png", dpi=160); plt.close(fig)


def gait_timeline():
    W, R = C.WALK, C.RUN
    T, Tsw = W["T"], W["sw_ratio"] * W["T"]
    fig, axs = plt.subplots(2, 1, figsize=(10, 4.2))
    # walk: two steps; each step: left support / swing overlapped by double support
    ax = axs[0]; ax.set_title(f"Walking: step period {T:.2f} s, swing {Tsw:.2f} s, double support {T - Tsw:.2f} s", fontsize=10)
    for row in (0, 1):
        ax.barh(row, 4 * T, color="#9dc3e0", height=0.6)                       # foot on the ground unless it swings
    for k in range(4):
        t0 = k * T; row = 1 - (k % 2)                                           # right foot swings first
        ax.barh(row, Tsw, left=t0 + (T - Tsw) / 2, color="#ff7f0e", height=0.6)
    ax.set_yticks([0, 1]); ax.set_yticklabels(["left foot", "right foot"]); ax.set_xlim(0, 4 * T); ax.set_xlabel("t [s]")
    # run: stance / flight
    ax = axs[1]; Ts, Tf = R["Ts"], R["Tf"]
    ax.set_title(f"Running: stance {Ts:.2f} s, flight {Tf:.2f} s  →  step period {Ts + Tf:.2f} s ({60 / (Ts + Tf):.0f} steps/min), flight fraction {100 * Tf / (Ts + Tf):.0f} %", fontsize=10)
    for k in range(4):
        t0 = k * (Ts + Tf); side = k % 2
        ax.barh(side * 1.0, Ts, left=t0, color="#1f77b4", height=0.6)
        ax.barh(0.5, Tf, left=t0 + Ts, color="#d62728", height=0.25, alpha=0.8)
    ax.set_yticks([0, 1]); ax.set_yticklabels(["left foot", "right foot"]); ax.set_xlim(0, 4 * (Ts + Tf)); ax.set_xlabel("t [s]")
    fig.text(0.5, 0.005, "walking: light blue = foot on the ground, orange = swinging · running: blue = stance, red = flight (both feet in the air) · from config.WALK / config.RUN", ha="center", fontsize=7.5)
    fig.tight_layout(rect=(0, 0.03, 1, 1)); fig.savefig("visuals/schematics/gait_timeline.png", dpi=160); plt.close(fig)


def leg_singularity():
    L1 = L2 = 0.43
    k = np.radians(np.linspace(0, 140, 300))
    d = np.sqrt(L1 ** 2 + L2 ** 2 + 2 * L1 * L2 * np.cos(np.pi - k))   # hip-ankle distance, k = knee flexion
    d = 2 * L1 * np.cos(k / 2)
    gain = L1 * np.sin(k / 2)                                              # |d(d)/dk| for the symmetric leg
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.8))
    axs[0].plot(np.degrees(k), d, lw=2); axs[0].set_xlabel("knee flexion [°]"); axs[0].set_ylabel("hip-to-ankle distance [m]")
    axs[0].axhline(0.86, color="gray", ls="--", lw=1); axs[0].text(60, 0.865, "leg length 0.86 m", fontsize=8)
    axs[1].plot(np.degrees(k), gain, lw=2, color="#d62728"); axs[1].set_xlabel("knee flexion [°]"); axs[1].set_ylabel("|d distance / d knee angle| [m/rad]")
    axs[1].set_title("authority of the knee to change the leg length", fontsize=9)
    cols = ["#9467bd", "#2ca02c", "#ff7f0e", "#d62728"]
    for (kd, lab), col in zip(((93, "run stance, COM 0.85 m (93°)"), (45, "walk, COM 1.03 m (45°)"), (21, "stand / show, COM 1.075 m (21°)"), (3, "toe-off of a run at COM 0.95 m (≈3°, from the log)")), cols):
        kk = np.radians(kd)
        axs[0].scatter(kd, 2 * L1 * np.cos(kk / 2), color=col, s=60, zorder=5, label=lab)
        axs[1].scatter(kd, L1 * np.sin(kk / 2), color=col, s=60, zorder=5)
    axs[0].legend(fontsize=7, loc="lower left")
    axs[1].annotate("straight leg = singularity:\nthe knee cannot push or absorb", (3, 0.01), (45, 0.06), arrowprops=dict(arrowstyle="->"), fontsize=8)
    fig.suptitle("Why a nearly straight leg cannot run: the knee loses its authority over the leg length", fontsize=11)
    fig.tight_layout(); fig.savefig("visuals/schematics/leg_singularity.png", dpi=160); plt.close(fig)


# ----------------------------------------------------------------------------- media
def ffmpeg_exe():
    exe = shutil.which("ffmpeg")
    if exe:
        return exe
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except Exception:
        sys.exit("ffmpeg not found: conda install -c conda-forge ffmpeg   or   pip install imageio-ffmpeg")


def duration(mp4):
    out = subprocess.run([ffmpeg_exe(), "-i", mp4], capture_output=True, text=True).stderr
    m = re.search(r"Duration: (\d+):(\d+):([\d.]+)", out)
    return int(m.group(1)) * 3600 + int(m.group(2)) * 60 + float(m.group(3)) if m else 10.0


def make_gif(src, dst, start, length, width, fps):
    vf = f"fps={fps},scale={width}:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=128[p];[s1][p]paletteuse=dither=bayer:bayer_scale=5"
    subprocess.run([ffmpeg_exe(), "-y", "-loglevel", "error", "-ss", str(start), "-t", str(length), "-i", src, "-vf", vf, dst], check=True)


def make_montage(src, dst, n=6):
    dur = duration(src)
    vf = f"fps={n / dur:.5f},scale=360:-1,tile=3x{int(np.ceil(n / 3))}"
    subprocess.run([ffmpeg_exe(), "-y", "-loglevel", "error", "-i", src, "-vf", vf, "-frames:v", "1", dst], check=True)


def make_hero(srcs, dst, secs=8):
    ins = []
    for s, st in srcs:
        ins += ["-ss", str(st), "-t", str(secs), "-i", s]
    fc = ";".join(f"[{i}:v]scale=320:240:force_original_aspect_ratio=decrease,pad=320:240:(ow-iw)/2:(oh-ih)/2,fps=10[v{i}]" for i in range(4))
    fc += ";[v0][v1]hstack[t];[v2][v3]hstack[b];[t][b]vstack,split[s0][s1];[s0]palettegen=max_colors=128[p];[s1][p]paletteuse=dither=bayer:bayer_scale=5"
    subprocess.run([ffmpeg_exe(), "-y", "-loglevel", "error"] + ins + ["-filter_complex", fc, dst], check=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--schematics", action="store_true")
    a = ap.parse_args()
    for d in ("schematics", "gifs", "montages", "videos"):
        os.makedirs(f"visuals/{d}", exist_ok=True)
    architecture(); gait_timeline(); leg_singularity()
    print("schematics written to visuals/schematics/")
    if a.schematics:
        return
    have = {}
    for name, (src, st, ln, w, fps) in SRC.items():
        if not os.path.exists(src):
            print(f"  (no {src}: run `python run_all.py --videos` first)"); continue
        have[name] = (src, st)
        shutil.copy(src, f"visuals/videos/{name}.mp4")
        make_gif(src, f"visuals/gifs/{name}.gif", st, ln, w, fps)
        make_montage(src, f"visuals/montages/{name}_montage.png")
        print(f"  {name}: gif + montage + video copy")
    if len(have) == 4:
        make_hero([have[n] for n in ("stand", "walk", "run", "show")], "visuals/gifs/hero.gif")
        print("  hero.gif (2x2)")


if __name__ == "__main__":
    main()
