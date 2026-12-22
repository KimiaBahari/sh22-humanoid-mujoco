# SH-22 — a humanoid that stands, walks, runs and performs, in MuJoCo

A 22-DoF, 1.70 m, 58.6 kg humanoid simulated in [MuJoCo](https://mujoco.org). It **stands and recovers from a push, walks, runs with a flight phase, and performs a
choreographed show** (wave, squat, sway, dance, bow). Everything is produced by model-based control — no learned policy.

> Course project, *Autonomous Robots* (MSc Artificial Intelligence). Simulation only: nothing here says anything about real-hardware safety.

## Watch it (four commands, live viewer, the camera follows the robot)

| Behaviour | Command | What you see |
|---|---|---|
| Standing | `python run.py stand --push --viewer` | straight-knee stance (knee 21°), 100 N sideways push at t = 5 s |
| Walking | `python run3.py walk --viewer` | 0.4 m/s, knees ≈ 45° |
| Running | `python run3.py run --viewer` | 2.5 m/s with a flight phase (preset: actuator limits × 1.5, see *Limitations*) |
| Show | `python run.py show --viewer` | prints its own timeline: wave → hands up + squat → sway → dance → bow |

Close the window to stop. Add `--video results/x.mp4` to record (needs ffmpeg, `pip install imageio-ffmpeg` is enough).

## Results (author's machine, `python run_all.py`)

| Experiment | Sim. time | Fell | Max tilt | Forward | Notes |
|---|---|---|---|---|---|
| stand + 100 N push | 10 s | no | 0.9° | 0.04 m | knee 21°, pelvis height unchanged by the push |
| walk 0.4 m/s | 30 s | no | 1.3° | 10.51 m | 88 steps, peak torque 158 N·m |
| walk 0.4 m/s + 50 N push | 15 s | no | 3.3° | 4.72 m | |
| run 1.5 m/s | 30 s | no | 8.6° | 35.9 m | measured flight 19 %, 188 steps/min, feet alternate 100 %, arm swing correlation −0.90 |
| run 2.5 m/s, actuators × 1.5 | 15 s | no | 10.0° | 26.28 m | 37 steps, measured flight 16 %, peak torque 374 N·m |
| run 2.0 m/s, default actuators | 15.1 s | **yes** | – | 16.45 m | the limit of the unmodified robot |
| show (amplitudes [1.0, 0.4, 0.8, 0.8, 1.0]) | 20 s | no | 29.1° (incl. 26° commanded bow) | 0.02 m | ends at the stand height (0.979 m) |

Figures (`python make_figures.py`): `results/figs/*_overview.png` (speed, height, tilt) and `*_contacts.png` (measured foot contact, flight phase).

## How it works

```
speed command ─► planner (walk / run) ─► reference: COM, foot paths, contacts ─► whole-body QP (OSQP) ─► torques ─► MuJoCo
choreography ──► quasi-static leg IK ──► joint trajectories ───────────────────► joint PD + gravity/contact feed-forward ─► torques
```

* **Standing and show — joint PD with physics feed-forward** (`controller.py`, `show_pd.py`). For the show, the choreography (`show_wbc.py`: arm/neck gestures, COM offsets,
  pelvis pitch for the bow) is turned into leg joint angles by inverse kinematics every 20 ms: both feet flat, the pelvis moved until the COM is over the soles
  (quasi-static balance). The amplitude of each of the five parts is calibrated automatically with headless dry runs (cached in `results/`).
* **Walking and running — whole-body controller** (`wbc.py`). One QP per control step (500 Hz): unknowns are generalised accelerations and one 6-D contact wrench per foot in contact;
  hard constraints are the floating-base dynamics, zero acceleration of grounded feet, friction pyramid, centre of pressure inside the sole and torque limits; weighted tasks are COM,
  pelvis attitude, swing-foot pose and joint posture. Run mode has three optional extras from the straight-knee study (contact gating, reach clamp, knee lower limit), **off by default** (`--set gate=1 --set reach_clamp=1 --set knee_limit=1`): with them on, `run 1.5 m/s` fell at 18.6 s instead of surviving 30 s, and they did not make straight-knee running work.
* **Walk planner** (`planner.WalkPlanner`): linear inverted pendulum with capture-point foot placement. **Run planner** (`planner.RunPlanner`): parabolic COM height in stance
  (so the COM leaves the ground with vertical velocity g·T_f/2), ballistic flight, Raibert-style foot placement, arm counter-swing, optional front-loaded swing (`swing_skew`).

## Balance analysis, theory and visuals (added after the review of the instructor's example package)

| Tool | What it gives | Needs MuJoCo |
|---|---|---|
| `python robot_spec.py` | mass table, joint ranges, CoM by the weighted-sum formula, CoM shift of movements, 3-D skeleton → `docs/robot_spec.md` | no |
| `python lipm_theory.py` | LIPM / DCM theory, largest absorbable push `J_max = M ω a` (24.7 N·s forward, 30.9 N·s lateral for the straight stance) | no |
| `python balance_report.py` | CoM, CoP (from contact forces), DCM, support-polygon margins, friction use, torques, power, cost of transport for stand / walk / run / show | yes |
| `python push_sweep.py` | impulse sweep (4 directions) vs. the LIPM bound; walking pushes | yes |
| `python run.py squat --balance-log …` | slow squat with joint torques vs. depth | yes |
| `python friction_sweep.py` | lowest friction at which each behaviour stays up | yes |
| `python make_visuals.py` | `visuals/` (schematics, GIFs, montages) | schematics: no |
| `python build_slides.py` | `SH22_presentation.pptx` (15 slides, English, GIFs animate in Slide Show mode) | no |
| `python build_slides_fa.py` | `SH22_presentation_fa.pptx` (18 slides, Persian, right-to-left, Vazirmatn font, English digits, GIFs, references) | no |

Theory notes with worked examples: `docs/BALANCE_THEORY_fa.md`; comparison with the instructor's example: `docs/GAP_ANALYSIS_fa.md`; references: `References.md`.

**Model audit.** `robot_spec.py` found that the XML lists 4 kg per thigh, but each thigh body also has an explicit `<inertial>` (0.15 kg), so MuJoCo ignores the geom mass: the simulated robot weighs 58.55 kg (XML geoms: 66.55 kg) and its thighs are almost massless. All controllers were tuned on this model.

## Engineering findings (negative results included)

1. **Show with the whole-body QP failed.** In every setting the robot slowly sank to 0.45–0.6 m pelvis height ("kneeling"): COM, pelvis-attitude and fixed-foot tasks over-constrain 5-DoF legs.
   Fix: stiff joint PD + quasi-static leg IK.
2. **Global-state bug.** `run3.py` set the leg damping to 0.5 (WBC) and a PD-controlled show started later in the same process inherited it and fell. Now restored from `config.LEG_DAMPING_DEFAULT`.
3. **Measurement artefact.** Impact bounce made touchdown counting report 299 steps/min and 62 % alternation; touchdowns are now counted only after ≥ 40 ms in the air.
4. **Straight-knee running was investigated and did not work.** With the COM at 0.90–1.03 m (knees 82°–45°) every run fell after 5.4–6.4 s, for 41 random parameter sets and after the fixes below.
   `diagnose_run.py` (6 ms resolution) showed (a) the trailing swing leg fully straight after take-off — fixed by a front-loaded swing and a reach clamp; (b) then the stance leg running out of length at toe-off
   (stance knee 1.3 → 0.05 → −0.23 rad, torque saturated at 600 N·m, push-off vz 0.1 instead of 0.29 m/s, next landing 2531 N), since the QP knew torque but not joint-position limits — a knee limit was added; (c) a shorter stance (T_s = 0.15 s) still fell.
   The validated run therefore keeps the original crouched stance (COM 0.85 m, knee 93°).

## Limitations

* **Running is crouched** (knee 93° in the nominal stance) and uses **actuator limits × 1.5** (`--tau-scale 1.0` removes this; then the robot runs at 1.5 m/s and falls at 2.0 m/s).
* The run gait is only marginally stable: tiny parameter changes decide between 25 s and a fall.
* **No turning**: legs have no hip-yaw joint. The show's squat is shallow (amplitude 0.4) and the choreography has no spins.
* Flat ground only, floor friction 0.6 by default; push recovery is limited (100 N / 0.2 s makes the walk fall).
* Hand-tuned parameters; `tune_run.py` is a local random search, not a guarantee.

## Install and reproduce

```bash
conda create -n humanoid python=3.11 -y && conda activate humanoid
pip install -r requirements.txt            # mujoco, numpy, scipy, osqp, matplotlib, imageio-ffmpeg
python run_all.py --videos                 # all experiments -> results/summary.md, CSV logs, mp4
python make_figures.py                     # -> results/figs/*.png
python analyze_gait.py results/run_2.5_strong.csv   # cadence, step length, flight, arm swing vs. human ranges
```

Other tools: `python show_wbc.py` (choreography self-test, no MuJoCo), `python sweep_height.py` (COM height study of running),
`python diagnose_run.py --com-height 0.95` (fine log around the first violent landing), `python tune_run.py` (random search), `python sweep_show.py`.
Please add the exact versions you used (`pip freeze | findstr /i "mujoco osqp numpy scipy"`) to `requirements.txt` before publishing.

## Repository layout

```
model/sh22.xml        MJCF model (generated by design_robot.py)     config.py       all tunable numbers
robot.py              MuJoCo wrapper + leg IK                       controller.py   joint PD / computed torque
wbc.py                whole-body QP                                 planner.py      walk and run references
show_wbc.py           show choreography                             show_pd.py      choreography -> leg IK trajectories
run.py                stand + show runner                           run3.py         walk + run runner (delegates stand/show)
run_all.py            all experiments + summary                     make_figures.py, analyze_gait.py   figures, gait statistics
tune_run.py, sweep_height.py, sweep_show.py, diagnose_run.py        experiments   REPORT_fa.md   report (Persian)
```

## References

1. E. Todorov, T. Erez, Y. Tassa, "MuJoCo: A physics engine for model-based control," IROS 2012.
2. S. Kajita et al., "Biped walking pattern generation by using preview control of zero-moment point," ICRA 2003.
3. J. Pratt et al., "Capture Point: A step toward humanoid push recovery," Humanoids 2006.
4. M. Raibert, *Legged Robots That Balance*, MIT Press, 1986.
5. L. Sentis, O. Khatib, "Synthesis of whole-body behaviors through hierarchical control of behavioral primitives," Int. J. Humanoid Robotics, 2005.
6. B. Stellato et al., "OSQP: An operator splitting solver for quadratic programs," Math. Programming Computation, 2020.
