"""Run the SH-22 humanoid with the joint-PD / computed-torque controller (standing and the show).

    python run.py stand --push --viewer            # straight-knee standing + 100 N sideways push at t = 5 s
    python run.py show  --viewer                   # whole-body show: squat, sway, dance, bow, arms, neck
    python run.py show  --show-speed 1.0 --viewer  # original (slower) speed; default is 1.5
    python run.py show  --show-scale 1.0 --viewer  # force full amplitude (default: largest stable one is chosen)
    python run.py squat --squat-depth 0.2 --viewer  # slow squat: knee, ankle and hip torque vs depth (with --balance-log)
    python run.py show_old                         # old arm-only show (crouched stance)
    python run.py walk  --speed 0.0                # legacy stepping controller (crouched stance)
    python run.py stand --com-height 0.85          # original deep-crouch stance

--com-height : standing COM height in m.  Default 1.075 (knees about 20 deg) for stand/show, 0.85 for the legacy modes.
Add  --video out.mp4  to record (needs ffmpeg) or  --viewer  to watch live (the camera follows the robot).
"""
import argparse, json, os, shutil, subprocess, sys, time
if "--video" in sys.argv:
    os.environ.setdefault("MUJOCO_GL", "glfw" if sys.platform.startswith("win") else "egl")   # must be set before importing mujoco
import numpy as np
import mujoco
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.chdir(os.path.dirname(os.path.abspath(__file__)))
import config as C
from robot import Robot, LegIK
from controller import ComputedTorque
from posture import stand_pose
from gait import Walker
from poses import Show, show_duration
import show_wbc as SW

STRAIGHT_COM_HEIGHT = 1.075


def ffmpeg_exe():
    """ffmpeg from PATH, else the one bundled with imageio-ffmpeg (pip install imageio-ffmpeg), else a clear error"""
    exe = shutil.which("ffmpeg")
    if exe:
        return exe
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except Exception:
        raise SystemExit("ffmpeg not found. Install it with:  conda install -c conda-forge ffmpeg   (or: pip install imageio-ffmpeg)")


def _auto_show_scales(time_s, push, friction, com_height, show_speed, speed, quiet, recalibrate):
    """Largest stable amplitude for every choreography group (greedy, headless dry runs); cached in results/."""
    h = com_height if com_height is not None else STRAIGHT_COM_HEIGHT
    cache = f"results/show_scales_v{show_speed}_h{h}.json"
    if not recalibrate and os.path.exists(cache):
        sc = json.load(open(cache))
        if not quiet:
            print(f"Using cached show amplitudes {sc}  (--recalibrate to redo)")
        return sc
    scales = [0.4] * len(SW.GROUPS)                  # all-0.4 was stable in every test so far
    for g, (_, _, label) in enumerate(SW.GROUPS):
        for sc in (1.0, 0.8, 0.6):
            trial = list(scales); trial[g] = sc
            res = simulate_pd("show", time_s, push, friction, None, False, None, com_height, show_speed, speed, quiet=True, show_scale=trial)
            ok = res["fell"] is None and res["final_pelvis_z"] >= res["stand_pelvis_z"] - 0.05 and res["max_tilt_deg"] < 35.0
            if not quiet:
                print(f"  group {g + 1} ({label[:38]}...) amplitude {sc:.1f}: {'stable' if ok else 'NOT stable'} "
                      f"(fell={res['fell']}, min_z={res['min_pelvis_z']}, tilt={res['max_tilt_deg']})")
            if ok:
                scales = trial
                break
    os.makedirs("results", exist_ok=True)
    json.dump(scales, open(cache, "w"))
    return scales


def _stand(r, ik, h):
    """stand pose at COM height h; if the legs cannot reach it (pose unreachable or knee locked) lower h by 1 cm and retry"""
    W = C.FOOT_WIDTH
    tg = {"L": (np.array([0, W / 2, C.ANKLE_Z]), np.eye(3)), "R": (np.array([0, -W / 2, C.ANKLE_Z]), np.eye(3))}
    while True:
        C.COM_HEIGHT = h
        q0, pel = stand_pose(r, ik)
        ik.solve(pel, tg, q0, iters=60)
        err = max(np.linalg.norm(ik.dk.xpos[r.foot_body[s]] - tg[s][0]) for s in "LR")
        knee = float(np.degrees(q0[r.names.index("left_knee")]))
        if (err < 0.002 and knee > 4.0) or h <= 0.86:
            return q0, pel, h
        h -= 0.01


def simulate_pd(mode, time_s=None, push=0.0, friction=None, video=None, viewer_on=False, log=None,
                com_height=None, show_speed=1.5, speed=0.0, quiet=False, show_scale=None, recalibrate=False,
                balance_log=None, push_dir="y", push_dur=0.2, push_t=5.0, squat_depth=0.20):
    """Run one PD-controlled experiment; returns a dict of metrics."""
    if mode == "show" and show_scale is None:
        if not quiet:
            print("Calibrating the show amplitude of each part (headless dry runs, only the first time) ...")
        show_scale = _auto_show_scales(time_s, push, friction, com_height, show_speed, speed, quiet, recalibrate)
    default_h = STRAIGHT_COM_HEIGHT if mode in ("stand", "show", "squat") else 0.85
    C.LEG_DAMPING = list(C.LEG_DAMPING_DEFAULT)          # run3.py's WBC runs set 0.5 globally; the PD controller needs the real damping
    h0 = float(com_height) if com_height is not None else default_h
    r = Robot(); ik = LegIK(r); ctl = ComputedTorque(r)
    if friction is not None:
        r.m.geom_friction[:, 0] = friction          # floor AND feet (MuJoCo uses the larger of the two)
    if mode in ("stand", "show", "squat"):
        q0, pel, h_used = _stand(r, ik, h0)
        if h_used < h0 - 1e-9 and not quiet:
            print(f"  stand COM height {h0:.3f} m was not reachable, using {h_used:.3f} m")
    else:
        C.COM_HEIGHT = h0
        q0, pel = stand_pose(r, ik)
    r.set_pose(pel, q0)
    knee_deg = float(np.degrees(q0[r.names.index("left_knee")]))
    m, d = r.m, r.d
    dt = m.opt.timestep
    walker = Walker(r, ik, q0, pel) if mode == "walk" else None
    show = None
    if mode == "show":
        import show_wbc as SW
        from show_pd import ShowPD
        SW.TIME_SCALE = float(show_speed)
        if not quiet:
            print("Show order (simulation time):")
            for a_, b_, lab in SW.timeline(hold=0.5):
                print(f"  {a_:5.1f} - {b_:5.1f} s   {lab}")
            print("Computing leg trajectories (inverse kinematics) ...")
        show = ShowPD(r, ik, q0, pel, verbose=not quiet, force_scale=show_scale)
        T_default = show.duration + 1.5
    elif mode == "squat":
        from show_pd import ShowPD, SquatChoreo
        import show_wbc as SW
        SW.TIME_SCALE = 1.0
        ch = SquatChoreo(q0, depth=squat_depth)
        show = ShowPD(r, ik, q0, pel, squat_gain=1.0, verbose=not quiet, force_scale=1.0, ch=ch, duration=ch.total())
        T_default = ch.total() + 1.5
    elif mode == "show_old":
        show = Show(r, q0); T_default = show_duration() + 1.0
    else:
        T_default = {"stand": 10.0, "walk": 10.0}[mode]
    T = time_s or T_default

    ff = None
    if video:
        os.makedirs(os.path.dirname(os.path.abspath(video)), exist_ok=True)
        rend = mujoco.Renderer(m, 480, 640)
        cam = mujoco.MjvCamera(); cam.distance, cam.azimuth, cam.elevation = 3.0, 140, -12
        ff = subprocess.Popen([ffmpeg_exe(), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "640x480",
                               "-r", "30", "-i", "-", "-pix_fmt", "yuv420p", video], stdin=subprocess.PIPE)
    viewer = None
    if viewer_on:
        from mujoco import viewer as mjviewer
        viewer = mjviewer.launch_passive(m, d)
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 3.0, 140, -10
        viewer.cam.lookat[:] = d.qpos[:3]

    bal = None
    if balance_log is not None:
        from balance_metrics import BalanceLogger
        bal = BalanceLogger(r)
    x_start = float(d.qpos[0])
    qref, qprev, qdref, qddref = q0.copy(), q0.copy(), np.zeros(r.nu), np.zeros(r.nu)
    w, k = {"L": 0.5, "R": 0.5}, {"L": 1.0, "R": 1.0}
    every = 5                                  # reference update every 5 sim steps (100 Hz)
    hold = int(0.5 / dt)                       # let the robot settle first
    min_z, max_tilt, fell = 9.0, 0.0, None
    wall_start = time.perf_counter()
    rows = []; log_every = int(0.02 / dt)
    iAL, iAR = r.names.index("left_shoulder_pitch"), r.names.index("right_shoulder_pitch")
    for i in range(int(T / dt)):
        t = d.time
        if i >= hold and i % every == 0:
            qprev, qd_old = qref.copy(), qdref.copy()
            if mode in ("show", "squat"):
                qref, qdref, qddref, w = show.ref(t - 0.5)
            elif mode == "show_old":
                qref = show.q_ref(t - 0.5)
                qdref = (qref - qprev) / (every * dt)
                qddref = np.clip((qdref - qd_old) / (every * dt), -50, 50)
            elif mode == "walk":
                v = speed * min(1.0, max(0.0, (t - 2.1) / 3.0))
                qref = walker.update(every * dt, v)
                w, k = walker.w, walker.k
                qdref = (qref - qprev) / (every * dt)
        d.xfrc_applied[r.pelvis_body, :] = 0
        if push and push_t <= t < push_t + push_dur:          # horizontal force on the pelvis, direction x / -x / y / -y
            d.xfrc_applied[r.pelvis_body, 0 if push_dir.lstrip('-') == 'x' else 1] = push * (-1.0 if push_dir.startswith('-') else 1.0)
        d.ctrl[:] = ctl(qref, qdref, qddref if mode in ("show", "show_old", "squat") else None, w=w, k=k)
        mujoco.mj_step(m, d)
        if bal is not None:
            bal.record(d, d.ctrl)
        rr, pp, _ = r.pelvis_rpy()
        min_z = min(min_z, d.qpos[2]); max_tilt = max(max_tilt, abs(rr), abs(pp))
        if log and i % log_every == 0:
            fz = r.foot_force(); q_now = r.joint_pos(); cm = r.com(); cv = r.com_vel()
            rows.append([d.time, *d.qpos[:3], rr, pp, *cm, *cv, 1, 1, float(np.abs(d.ctrl).max()), fz["L"], fz["R"],
                         q_now[iAL], q_now[iAR], 0.0])
        if d.qpos[2] < 0.45 and fell is None:
            fell = d.time; break
        if ff and i % int(1 / 30 / dt) == 0:
            cam.lookat[:] = d.qpos[:3]
            rend.update_scene(d, cam); ff.stdin.write(rend.render().tobytes())
        if viewer and i % 4 == 0:
            if not viewer.is_running():
                break
            with viewer.lock():
                viewer.cam.lookat[:] = d.qpos[:3] + np.array([0.0, 0.0, -0.2])   # camera follows the robot
            viewer.sync()
            delay = d.time - (time.perf_counter() - wall_start)                   # real-time pacing
            if delay > 0:
                time.sleep(delay)
    if ff:
        ff.stdin.close(); ff.wait()
    if log and rows:
        os.makedirs(os.path.dirname(os.path.abspath(log)), exist_ok=True)
        np.savetxt(log, np.array(rows), delimiter=",", comments="",
                   header="t,x,y,z,roll,pitch,com_x,com_y,com_z,vx,vy,vz,contact_L,contact_R,tau_peak,fz_L,fz_R,arm_L,arm_R,pel_pitch_ref")
    res = dict(mode=mode, simulated=round(d.time, 2), fell=fell, min_pelvis_z=round(min_z, 3),
               max_tilt_deg=round(float(np.degrees(max_tilt)), 1), forward_m=round(float(d.qpos[0]), 2),
               final_pelvis_z=round(float(d.qpos[2]), 3), stand_pelvis_z=round(float(pel[2]), 3), knee_deg=round(knee_deg, 0),
               steps=0, peak_torque=0.0, qp_fails=0, flight_pct=0.0, flight_meas_pct=0.0, mean_speed=0.0,
               max_tilt_err_deg=round(float(np.degrees(max_tilt)), 1))
    if show is not None and mode == "show":
        res.update(ik_scale=show.scale_used, ik_com_err_mm=round(show.com_err_mm, 1))
    if bal is not None:
        bal.save(balance_log, r.names)
        res["balance"] = bal.summary(distance=float(d.qpos[0]) - x_start, joint_names=r.names)
        if not quiet:
            print("balance:", res["balance"])
    if not quiet:
        extra = f" knee_at_stand={knee_deg:.0f}deg final_z={res['final_pelvis_z']} (stand_z={res['stand_pelvis_z']})"
        if "ik_scale" in res:
            extra += f" show_amplitudes={res['ik_scale']}"
        print(f"mode={mode} simulated={d.time:.1f}s fell={'no' if fell is None else f'yes at {fell:.2f}s'} "
              f"min_pelvis_z={min_z:.3f} max_tilt={np.degrees(max_tilt):.1f}deg forward_distance={d.qpos[0]:.2f}m{extra}")
    if viewer and viewer.is_running():
        while viewer.is_running():                 # keep the window open until the user closes it
            viewer.sync(); time.sleep(0.02)
    return res


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["stand", "show", "show_old", "walk", "squat"])
    ap.add_argument("--squat-depth", type=float, default=0.20, help="squat: how far the pelvis goes down [m] (default 0.20)")
    ap.add_argument("--time", type=float, default=None)
    ap.add_argument("--speed", type=float, default=0.0)
    ap.add_argument("--push", action="store_true", help="apply a 100 N sideways push for 0.2 s at t=5 s")
    ap.add_argument("--friction", type=float, default=None, help="floor friction (rain = 0.4)")
    ap.add_argument("--video", default=None)
    ap.add_argument("--log", default=None)
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--com-height", type=float, default=None)
    ap.add_argument("--show-speed", type=float, default=1.5, help="1 = original speed, 1.5 = 50 %% faster (default)")
    ap.add_argument("--show-scale", type=float, default=None, help="one amplitude 0.2-1.0 for the whole show (default: automatic, per part)")
    ap.add_argument("--recalibrate", action="store_true", help="redo the automatic show-amplitude calibration")
    ap.add_argument("--push-force", type=float, default=None, help="push force in N (default 100 with --push)")
    ap.add_argument("--push-dir", default="y", choices=["x", "-x", "y", "-y"])
    ap.add_argument("--push-dur", type=float, default=0.2)
    ap.add_argument("--push-time", type=float, default=5.0)
    ap.add_argument("--balance-log", default=None, help="CSV with CoM, CoP, DCM, margins, forces, torques, power (balance_metrics.py)")
    a = ap.parse_args(argv)
    pf = a.push_force if a.push_force is not None else (100.0 if a.push else 0.0)
    simulate_pd(a.mode, a.time, pf, a.friction, a.video, a.viewer, a.log, a.com_height, a.show_speed, a.speed, show_scale=a.show_scale, recalibrate=a.recalibrate,
                balance_log=a.balance_log, push_dir=a.push_dir, push_dur=a.push_dur, push_t=a.push_time, squat_depth=a.squat_depth)


if __name__ == "__main__":
    main()
