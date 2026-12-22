"""Whole-body-control runner for the SH-22 humanoid.

    python run3.py walk --speed 0.4 --viewer
    python run3.py run  --speed 1.5 --viewer
    python run3.py show --viewer
    python run3.py run  --speed 1.5 --video results/run.mp4 --log results/run.csv
    python run3.py run  --set Tf=0.12 --set Ts=0.2      # override entries of config.RUN / config.WALK

--viewer : live MuJoCo window; the camera follows the robot (mouse zoom / rotate still works).
--video  : record an mp4 (needs ffmpeg in PATH).
--log    : write a CSV (50 Hz) used by make_figures.py.
"""
import argparse, os, subprocess, sys, time
if "--video" in sys.argv:
    # headless offscreen rendering; EGL is not available on Windows -> use GLFW there
    os.environ.setdefault("MUJOCO_GL", "glfw" if sys.platform.startswith("win") else "egl")
import numpy as np
import mujoco
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.chdir(HERE)
import config as C
from robot import Robot, LegIK
from posture import stand_pose
from wbc import WholeBodyController
from planner import WalkPlanner


def _parse_overrides(items):
    out = {}
    for it in items or []:
        k, v = it.split("=", 1)
        out[k] = float(v)
    return out


def simulate(mode, time_s=None, speed=0.4, friction=None, push=0.0, video=None, debug=False,
             viewer_on=False, log=None, overrides=None, quiet=False, tau_scale=1.0, ramp=None, com_height=None, trace=None,
             balance_log=None, push_dir="y", push_dur=0.2, push_t=5.0):
    """Run one experiment and return a dict of metrics."""
    if mode in ("show", "stand"):                      # PD / computed-torque controlled behaviours live in run.py
        import run as R
        ov = overrides or {}
        return R.simulate_pd(mode, time_s, push=push, friction=friction, video=video, viewer_on=viewer_on, log=log,
                             com_height=ov.get("com_height", com_height), show_speed=ov.get("show_speed", 1.5), quiet=quiet, show_scale=ov.get("show_scale"),
                             balance_log=balance_log, push_dir=push_dir, push_dur=push_dur, push_t=push_t)
    if com_height is None and mode == "walk":
        com_height = 1.03                              # knees ~45 deg instead of ~93 deg; validated by sweep_height.py
    C.LEG_DAMPING = [0.5] * 5          # WBC needs no artificial joint damping
    overrides = dict(overrides or {})
    wbc_ov = {}
    for k, v in overrides.items():     # config overrides
        if k in ("pel_w", "leg_w"):                  # WBC weights (pelvis orientation / leg posture)
            wbc_ov[k] = v
        elif k == "show_scale":
            import show_wbc
            show_wbc.COM_SCALE = show_wbc.ARM_SCALE = v
        elif k == "show_speed":                       # 1 = original speed, 1.5 = 50 % faster choreography
            import show_wbc
            show_wbc.TIME_SCALE = v
        elif k == "com_height":
            com_height = v
        elif k in ("com_scale", "arm_scale"):          # show-routine scaling (diagnosis): 0 = off, 1 = full
            import show_wbc
            setattr(show_wbc, k.upper(), v)
        elif mode == "run" and k in C.RUN:
            C.RUN[k] = v
        elif k in C.WALK:
            C.WALK[k] = v
        elif k in C.RUN:
            C.RUN[k] = v
        else:
            raise KeyError(f"unknown parameter {k}")
    r = Robot(); ik = LegIK(r)
    if tau_scale != 1.0:               # scale all actuator limits (a modelling assumption!)
        r.m.actuator_ctrlrange[:] *= tau_scale
        r.tau_max = r.m.actuator_ctrlrange[:, 1].copy()
    if friction is not None:
        r.m.geom_friction[:, 0] = friction
    C.COM_HEIGHT = float(com_height) if com_height is not None else 0.85   # standing COM height [m]; larger = straighter knees
    q0, pel = stand_pose(r, ik); r.set_pose(pel, q0)
    knee_deg = float(np.degrees(q0[r.names.index("left_knee")]))
    m, d = r.m, r.d
    wbc = WholeBodyController(r, mu=(0.85 * friction if friction is not None else 0.6))
    if "pel_w" in wbc_ov:
        wbc.w["pel"] = wbc_ov["pel_w"]
    if "leg_w" in wbc_ov:
        wbc.w["post_leg"] = wbc_ov["leg_w"]
    q_nom = r.joint_pos()
    if mode == "walk":
        C.WALK["verbose"] = debug
        plan = WalkPlanner(r, wbc, q_nom, C.WALK)
    elif mode == "run":
        from planner import RunPlanner
        C.RUN["verbose"] = debug
        plan = RunPlanner(r, wbc, q_nom, C.RUN)
    if time_s is None:
        time_s = 15.0

    ff = None
    if video:
        os.makedirs(os.path.dirname(os.path.abspath(video)), exist_ok=True)
        rend = mujoco.Renderer(m, 480, 640)
        cam = mujoco.MjvCamera(); cam.distance, cam.azimuth, cam.elevation = (3.0 if mode == "show" else 4.0), 140, -10
        ff = subprocess.Popen([__import__("run").ffmpeg_exe(), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "640x480",
                               "-r", "30", "-i", "-", "-pix_fmt", "yuv420p", video], stdin=subprocess.PIPE)
    viewer = None
    if viewer_on:
        from mujoco import viewer as mjviewer
        viewer = mjviewer.launch_passive(m, d)
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = (3.0 if mode == "show" else 4.0), 140, -10
        viewer.cam.lookat[:] = d.qpos[:3]

    bal = None
    if balance_log is not None:
        from balance_metrics import BalanceLogger
        bal = BalanceLogger(r)
    x_start = float(d.qpos[0])
    dt = m.opt.timestep
    hold = int(0.5 / dt)
    wall_start = time.perf_counter()
    fell, min_z, peak, max_tilt = None, 9.0, 0.0, 0.0
    n_fl = n_tot = 0
    rows = []
    log_every = int(0.02 / dt)
    ramp = ramp if ramp is not None else (3.0 if mode == "walk" else 8.0)
    t_min_z = t_max_tilt = 0.0
    max_tilt_err = 0.0
    prev_c = (True, True); events = []; x_mid = None; off_since = [None, None]
    n_fl_meas = 0
    iAL, iAR = r.names.index("left_shoulder_pitch"), r.names.index("right_shoulder_pitch")
    for i in range(int(time_s / dt)):
        t = d.time
        mujoco.mj_step1(m, d)
        if i < hold:
            ref = dict(com=(plan.com0, np.zeros(3), np.zeros(3)), contacts={"L": True, "R": True}, foot={},
                       q=q_nom, qd=np.zeros(22), qdd=np.zeros(22))
        else:
            v = speed * min(1.0, max(0.0, (t - 0.5 - plan.T_shift) / ramp)) if mode != "show" else 0.0
            ref = plan.update(dt, v)
        if i >= hold and not ref["contacts"]["L"] and not ref["contacts"]["R"]:
            n_fl += 1
        n_tot += 1
        tau = wbc.compute(ref)
        d.ctrl[:] = tau
        if trace is not None and trace(i, d, r, wbc, ref, tau, plan):      # debugging hook (diagnose_run.py)
            break
        d.xfrc_applied[r.pelvis_body, :] = 0
        if push and push_t <= t < push_t + push_dur:
            d.xfrc_applied[r.pelvis_body, 0 if push_dir.lstrip('-') == 'x' else 1] = push * (-1.0 if push_dir.startswith('-') else 1.0)
        mujoco.mj_step2(m, d)
        if bal is not None:
            bal.record(d, tau)
        rr, pp, _ = r.pelvis_rpy()
        fz = r.foot_force()
        if i >= hold:
            n_fl_meas += int(fz["L"] < 5.0 and fz["R"] < 5.0)
            c_now = (fz["L"] > 20.0, fz["R"] > 20.0)
            for k_, nm in enumerate("LR"):                       # a touchdown counts only after >= 40 ms in the air (ignores impact bounce)
                if not c_now[k_]:
                    if off_since[k_] is None:
                        off_since[k_] = d.time
                elif not prev_c[k_] and off_since[k_] is not None:
                    if d.time - off_since[k_] >= 0.04:
                        events.append((d.time, nm))
                    off_since[k_] = None
            prev_c = c_now
            if x_mid is None and d.time >= 0.5 * time_s:
                x_mid = (d.time, float(d.qpos[0]))
            max_tilt_err = max(max_tilt_err, abs(rr), abs(pp - ref.get("pel_pitch", 0.0)))   # deviation from the commanded pelvis attitude
        if max(abs(rr), abs(pp)) > max_tilt:
            max_tilt, t_max_tilt = max(abs(rr), abs(pp)), d.time
        if d.qpos[2] < min_z:
            t_min_z = d.time
        if viewer and i % 10 == 0:
            if not viewer.is_running():
                break
            with viewer.lock():
                viewer.cam.lookat[:] = d.qpos[:3] + np.array([0.0, 0.0, -0.2])      # keep the robot centred
            viewer.sync()
            delay = d.time - (time.perf_counter() - wall_start)                      # real-time pacing
            if delay > 0:
                time.sleep(delay)
        if debug and i >= hold and i % 50 == 0:
            F = wbc.info.get("F", {})
            print(f't={d.time:.2f} {getattr(plan,"state","")} st={getattr(plan,"stance","")} com={np.round(r.com(),3)} '
                  f'v={np.round(r.com_vel(),2)} rpy={np.round(r.pelvis_rpy(),3)} c={[k for k,v_ in ref["contacts"].items() if v_]} '
                  f'F={ {k:np.round(v_,0) for k,v_ in F.items()} } gated={wbc.info.get("gated")} tau_max={np.abs(tau).max():.0f}({r.names[int(np.abs(tau).argmax())]}) fails={wbc.fail}')
        min_z = min(min_z, d.qpos[2]); peak = max(peak, np.abs(tau).max())
        if log and i % log_every == 0:
            cv = r.com_vel(); cm = r.com()
            q_now = r.joint_pos()
            rows.append([d.time, *d.qpos[:3], rr, pp, *cm, *cv, int(ref["contacts"]["L"]), int(ref["contacts"]["R"]),
                         float(np.abs(tau).max()), fz["L"], fz["R"], q_now[iAL], q_now[iAR], ref.get("pel_pitch", 0.0)])
        if d.qpos[2] < 0.45:
            fell = d.time; break
        if ff and i % int(1 / 30 / dt) == 0:
            cam.lookat[:] = d.qpos[:3]; rend.update_scene(d, cam); ff.stdin.write(rend.render().tobytes())
    if ff:
        ff.stdin.close(); ff.wait()
    if log and rows:
        os.makedirs(os.path.dirname(os.path.abspath(log)), exist_ok=True)
        np.savetxt(log, np.array(rows), delimiter=",", comments="",
                   header="t,x,y,z,roll,pitch,com_x,com_y,com_z,vx,vy,vz,contact_L,contact_R,tau_peak,fz_L,fz_R,arm_L,arm_R,pel_pitch_ref")
    if viewer and viewer.is_running():
        viewer.sync()
        while viewer.is_running():               # keep the window open until the user closes it
            viewer.sync(); time.sleep(0.02)
    # gait statistics over the second half of the run
    t_mid, x_m = x_mid if x_mid else (d.time, float(d.qpos[0]))
    ev = [e for e in events if e[0] >= t_mid]
    Tw = max(d.time - t_mid, 1e-6)
    cadence = 60.0 * len(ev) / Tw
    alt = 100.0 * float(np.mean([ev[k][1] != ev[k + 1][1] for k in range(len(ev) - 1)])) if len(ev) > 1 else 0.0
    step_len = ((float(d.qpos[0]) - x_m) / Tw) / (cadence / 60.0) if cadence > 0 else 0.0
    res = dict(mode=mode, simulated=round(d.time, 2), fell=fell, min_pelvis_z=round(min_z, 3),
               max_tilt_deg=round(float(np.degrees(max_tilt)), 1), flight_pct=round(100 * n_fl / max(n_tot, 1), 1),
               forward_m=round(float(d.qpos[0]), 2), steps=int(getattr(plan, "n_steps", 0)),
               peak_torque=round(float(peak), 0), qp_fails=int(wbc.fail),
               mean_speed=round(float(d.qpos[0]) / max(d.time - 0.5, 1e-6), 2),
               t_min_z=round(t_min_z, 2), t_max_tilt=round(t_max_tilt, 2),
               max_tilt_err_deg=round(float(np.degrees(max_tilt_err)), 1), final_pelvis_z=round(float(d.qpos[2]), 3), stand_pelvis_z=round(float(pel[2]), 3),
               knee_deg=round(knee_deg, 0), cadence_spm=round(cadence, 0), step_len_m=round(step_len, 2), alternation_pct=round(alt, 0),
               flight_meas_pct=round(100 * n_fl_meas / max(n_tot - hold, 1), 1))
    if bal is not None:
        bal.save(balance_log, r.names)
        res["balance"] = bal.summary(distance=float(d.qpos[0]) - x_start, joint_names=r.names)
        if not quiet:
            print("balance:", res["balance"])
    if not quiet:
        print(f"mode={mode} simulated={res['simulated']}s fell={'no' if fell is None else f'yes at {fell:.2f}s'} "
              f"min_pelvis_z={res['min_pelvis_z']} max_tilt={res['max_tilt_deg']}deg flight_planned={res['flight_pct']:.0f}% flight_measured={res['flight_meas_pct']:.0f}% tilt_err={res['max_tilt_err_deg']}deg "
              f"(min_z at t={res['t_min_z']}s, max_tilt at t={res['t_max_tilt']}s) forward={res['forward_m']}m steps={res['steps']} peak_torque={res['peak_torque']:.0f}Nm qp_fails={res['qp_fails']}")
    return res


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["walk", "run", "show", "stand"])
    ap.add_argument("--time", type=float, default=None)
    ap.add_argument("--speed", type=float, default=None, help="walk: 0.4 m/s (default), run: 2.5 m/s (default)")
    ap.add_argument("--friction", type=float, default=None)
    ap.add_argument("--push", type=float, default=0.0, help="sideways push [N] for 0.2 s at t=5 s")
    ap.add_argument("--video", default=None)
    ap.add_argument("--log", default=None, help="CSV output path")
    ap.add_argument("--push-dir", default="y", choices=["x", "-x", "y", "-y"])
    ap.add_argument("--push-dur", type=float, default=0.2)
    ap.add_argument("--push-time", type=float, default=5.0)
    ap.add_argument("--balance-log", default=None, help="CSV with CoM, CoP, DCM, margins, forces, torques, power (balance_metrics.py)")
    ap.add_argument("--debug", action="store_true")
    ap.add_argument("--viewer", action="store_true", help="live MuJoCo viewer (camera follows the robot)")
    ap.add_argument("--set", action="append", help="override config value, e.g. --set Tf=0.12")
    ap.add_argument("--params", default=None, help="JSON from tune_run.py (RUN parameters)")
    ap.add_argument("--tau-scale", type=float, default=None, help="scale all actuator torque limits; default 1.5 for run (stronger actuators, state it in the report), 1.0 otherwise")
    ap.add_argument("--ramp", type=float, default=None, help="seconds to accelerate from 0 to --speed")
    ap.add_argument("--com-height", type=float, default=None, help="standing COM height [m]; 0.85 = deep crouch (default), 1.0 = much straighter knees")
    a = ap.parse_args(argv)
    if a.mode == "run":                        # preset that gave a stable, clearly visible run (flight phase, ~2.5 m/s)
        a.speed = 2.5 if a.speed is None else a.speed
        a.tau_scale = 1.5 if a.tau_scale is None else a.tau_scale
        a.ramp = 5.0 if a.ramp is None else a.ramp
        a.time = 15.0 if a.time is None else a.time
    else:
        a.speed = 0.4 if a.speed is None else a.speed
        a.tau_scale = 1.0 if a.tau_scale is None else a.tau_scale
    ov = {}
    if a.params:
        import json
        ov.update(json.load(open(a.params))["params"])
    ov.update(_parse_overrides(a.set))
    simulate(a.mode, a.time, a.speed, a.friction, a.push, a.video, a.debug, a.viewer, a.log, ov,
             tau_scale=a.tau_scale, ramp=a.ramp, com_height=a.com_height,
             balance_log=a.balance_log, push_dir=a.push_dir, push_dur=a.push_dur, push_t=a.push_time)


if __name__ == "__main__":
    main()
