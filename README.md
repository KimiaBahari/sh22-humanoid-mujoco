<div align="center">
  <img src="assets/sh22-social-preview.png" alt="SH-22 humanoid running in the MuJoCo simulation" width="1100">

  <h1>SH-22 — A Humanoid in MuJoCo</h1>
  <p><strong>Model-based balance, walking, flight-phase running, and a choreographed motion show.</strong></p>

  <p>
    <img src="https://img.shields.io/badge/Python-3.11%2B-3776AB?logo=python&logoColor=white" alt="Python 3.11+">
    <img src="https://img.shields.io/badge/Simulator-MuJoCo-2563EB" alt="MuJoCo">
    <img src="https://img.shields.io/badge/Control-Whole--Body%20QP-7C3AED" alt="Whole-body QP control">
    <img src="https://img.shields.io/badge/Policy-Model--Based-0F9D8A" alt="Model-based, no learned policy">
  </p>

  <p><b>22 DoF</b> &nbsp;·&nbsp; <b>1.70 m</b> &nbsp;·&nbsp; <b>58.6 kg</b> &nbsp;·&nbsp; Simulation only</p>
</div>

## 🎬 Watch SH-22 run

<p align="center">
  <a href="results/run_2.5_strong.mp4">
    <img src="assets/sh22-run-preview.gif" alt="Animated preview of the SH-22 2.5 m/s MuJoCo run — click to open the full video" width="640">
  </a>
  <br>
  <em>Click the animated preview to open the full MP4.</em>
</p>

**More simulation clips:** [0.4 m/s walk](results/walk_0.4.mp4) · [2.5 m/s run](results/run_2.5_strong.mp4) · [choreographed show](results/show.mp4)

> SH-22 is a 22-degree-of-freedom humanoid model built and controlled in [MuJoCo](https://mujoco.org/). The project explores classical, model-based robotics: it uses planners, inverse kinematics, joint control, and a whole-body quadratic program—not a learned locomotion policy.
>
> **Safety:** simulation project only. The results do not establish that the controller or model is safe for real hardware.

## ✨ What it can do

- **Stand and respond to a push** with a joint-level controller.
- **Walk at 0.4 m/s** using capture-point foot placement.
- **Run with a flight phase** using a run planner and whole-body control.
- **Perform a motion sequence:** wave, squat, sway, dance, and bow.
- **Log and inspect experiments:** CSV trajectories, foot-contact plots, and run summaries are included under [`results/`](results/).

## 📊 Results snapshot

Results below are from the committed [`results/summary.md`](results/summary.md) and its CSV logs. They are simulation measurements from this project’s current setup—not hardware benchmarks.

| Experiment | Simulated | Fell? | Forward distance | Max tilt | Notes |
|---|---:|:---:|---:|---:|---|
| Stand + push | 10.0 s | No | — | 0.9° | Standing knee angle: 21° |
| Walk · 0.4 m/s | 30.0 s | No | 10.51 m | 1.3° | Peak torque: 158 N·m |
| Walk · 0.4 m/s + 50 N push | 15.0 s | No | 4.72 m | 3.3° | Push-recovery test |
| Run · 2.5 m/s | 15.0 s | No | 26.46 m | 9.5° | **Actuator limits scaled ×1.5**; measured flight: 16.1% |
| Choreographed show | 20.1 s | No | 0.02 m | 29.1° | Includes the commanded 26° bow |

### Honest limits of the running tests

The fastest validated run above uses **1.5× actuator limits in simulation**; this is a modeling assumption, not the stock-actuator result. In the committed default-limit tests, the 1.5 m/s run fell at **18.57 s**, and the 2.0 m/s run fell at **15.93 s**. The run gait remains sensitive to parameters. See the CSV logs and plots rather than treating one successful preset as a general stability guarantee.

<p align="center">
  <img src="results/figs/run_2.5_strong_overview.png" alt="Speed, height, and pelvis-tilt metrics for the 2.5 m/s run" width="850">
</p>

<details>
  <summary>View measured foot contacts</summary>
  <p align="center">
    <img src="results/figs/run_2.5_strong_contacts.png" alt="Measured left and right foot contacts during the 2.5 m/s run" width="850">
  </p>
</details>

## 🧠 Control architecture

```mermaid
flowchart LR
    CLI[Run command: speed / push] --> PLAN[Walk or run planner]
    PLAN --> REF[COM, swing-foot, and contact references]
    REF --> QP[Whole-body QP · OSQP]
    QP --> SIM[MuJoCo simulation]

    SHOW[Show choreography] --> IK[Quasi-static leg IK]
    IK --> PD[Joint PD + physics feed-forward]
    PD --> SIM

    SIM --> STATE[Measured state, contacts, and forces]
    STATE --> PLAN
```

### Locomotion controller

At each control step, the whole-body controller solves a QP for generalized accelerations and contact wrenches. The formulation combines floating-base dynamics with contact and friction constraints, torque limits, and weighted tasks for the COM, pelvis attitude, swing feet, and joint posture. The run planner adds a parabolic stance-height profile, ballistic flight, foot placement, and arm counter-swing.

### Standing and show controller

The show is handled separately: a choreography is converted to leg targets with quasi-static inverse kinematics, then tracked with joint PD and physics feed-forward. This avoids asking the whole-body QP to satisfy an over-constrained static-show task.

## 🚀 Quick start

The commands below are written for Python 3.11 and work in Anaconda Prompt or PowerShell after Conda is installed.

```powershell
conda create -n humanoid python=3.11 -y
conda activate humanoid
python -m pip install -r requirements.txt
```

Run a behaviour in the live MuJoCo viewer:

```bash
# Walk at 0.4 m/s
python run3.py walk --speed 0.4 --viewer

# Reproduce the 2.5 m/s, 15-second run preset shown above
python run3.py run --speed 2.5 --tau-scale 1.5 --ramp 5 --time 15 --viewer

# Standing, standing with a push, or the choreographed show
python run.py stand --viewer
python run.py stand --push --viewer
python run.py show --viewer
```

To record a run and save a CSV for analysis:

```powershell
python run3.py run --speed 2.5 --tau-scale 1.5 --ramp 5 --time 15 --video results/my_run.mp4 --log results/my_run.csv
python make_figures.py
```

`--video` needs the video encoder available through the project’s video dependencies. The full benchmark script is `python run_all.py`; add `--videos` to record MP4s for the experiments as well.

## 🔬 Engineering lessons

<details>
  <summary>Selected failures and fixes</summary>

  <ul>
    <li><b>The first whole-body-QP show controller slowly sank.</b> The COM, pelvis-attitude, and fixed-foot objectives over-constrained the available leg motion. The show was moved to joint PD plus quasi-static IK.</li>
    <li><b>Straighter-knee running was not robust.</b> A parameter sweep exposed swing-leg reach and stance-leg length problems. The validated gait therefore keeps a crouched stance, and the controller includes a knee limit.</li>
    <li><b>Touchdown counting was fooled by impact bounce.</b> A minimum airborne-time check was added so brief contact chatter does not count as a new step.</li>
  </ul>
</details>

## ⚠️ Limitations

- The validated running posture is **crouched** (about 93° knee angle in the nominal stance).
- The 2.5 m/s result uses **scaled actuator limits**; default-limit tests at 1.5 and 2.0 m/s fell in the recorded runs.
- Flat ground only; the robot model has no hip-yaw joint, so turning and spins are not supported.
- Push recovery and parameter robustness are limited; results can vary with configuration and simulator versions.
- Nothing here is a real-robot deployment or safety claim.

## 🗂️ Repository map

| Path | Purpose |
|---|---|
| `model/sh22.xml` | MuJoCo MJCF model |
| `config.py`, `poses.py`, `posture.py` | Model and behaviour configuration |
| `planner.py`, `gait.py` | Walking/running references and gait logic |
| `wbc.py`, `controller.py`, `robot.py` | Whole-body QP, joint control, and robot interface |
| `run.py`, `run3.py`, `show_pd.py`, `show_wbc.py` | Simulation entry points and show control |
| `run_all.py`, `make_figures.py`, `analyze_gait.py` | Benchmarks, plots, and gait analysis |
| `results/` | CSV logs, summaries, videos, parameter files, and figures |

For the full benchmark table, see [`results/summary.md`](results/summary.md). The figure-generation script is [`make_figures.py`](make_figures.py).

## 📚 References

1. E. Todorov, T. Erez, and Y. Tassa, “MuJoCo: A physics engine for model-based control,” IROS, 2012.
2. S. Kajita et al., “Biped walking pattern generation by using preview control of zero-moment point,” ICRA, 2003.
3. J. Pratt et al., “Capture Point: A step toward humanoid push recovery,” Humanoids, 2006.
4. M. Raibert, *Legged Robots That Balance*, MIT Press, 1986.
5. L. Sentis and O. Khatib, “Synthesis of whole-body behaviors through hierarchical control of behavioral primitives,” *International Journal of Humanoid Robotics*, 2005.
6. B. Stellato et al., “OSQP: An operator splitting solver for quadratic programs,” *Mathematical Programming Computation*, 2020.

## 📄 License

There is currently no `LICENSE` file in this repository. Until a license is selected and added, please contact the author before reusing or redistributing the code or model.

---

<p align="center"><sub>Built as a course project in Autonomous Robots · MSc Artificial Intelligence · Simulation only</sub></p>
