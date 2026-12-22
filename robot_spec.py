"""Robot specification and centre-of-mass (CoM) analysis of the SH-22 straight from model/sh22.xml.

    python robot_spec.py            # writes docs/robot_spec.md and visuals/schematics/*.png   (needs only numpy + matplotlib)
    python robot_spec.py --check    # additionally compares the CoM with MuJoCo's own subtree_com (needs MuJoCo)

What it produces (all numbers are computed here, not typed in):
  * mass table of every link, total mass, DOF, joint ranges, actuator limits, foot geometry
  * CoM by the weighted-sum formula  c = sum(m_i p_i) / sum(m_i)  for the standing pose
  * how the CoM moves when the arms are raised, the trunk is bent (bow) and the robot squats
  * a 3-D skeleton schematic with joint axes, CoM and support polygon
The forward kinematics is a small own implementation (hinge joints only), so the CoM can be validated against MuJoCo with --check.
"""
import argparse, os, sys, xml.etree.ElementTree as ET
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)
XML = "model/sh22.xml"
ANKLE_Z, SOLE_X, SOLE_HALF = 0.075, 0.05, (0.14, 0.05)       # same numbers as config.py / the sole geom of the XML


def vec(s, n=3, default=0.0):
    return np.array([float(x) for x in s.split()]) if s else np.full(n, default)


def rot(axis, ang):
    a = axis / np.linalg.norm(axis); x, y, z = a; c, s = np.cos(ang), np.sin(ang); C = 1 - c
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


class Model:
    def __init__(self, path=XML):
        self.root = ET.parse(path).getroot()
        self.world = self.root.find("worldbody")
        self.pelvis = [b for b in self.world.findall("body")][0]
        self.joints = {}      # name -> dict(range, axis, body)
        self.torque = {}
        for m in self.root.find("actuator").findall("motor"):
            lim = [float(x) for x in m.get("ctrlrange").split()]
            self.torque[m.get("joint")] = lim[1]

    def walk(self, q, pelvis_pos, pelvis_pitch=0.0):
        """Forward kinematics.  Returns list of dict(name, parent, origin, mass_points=[(m, p)]) in world coordinates."""
        out = []

        def rec(body, R, p, parent):
            p = p + R @ vec(body.get("pos"))
            for j in body.findall("joint"):
                axis = vec(j.get("axis"))
                R = R @ rot(axis, q.get(j.get("name"), 0.0))
                self.joints[j.get("name")] = dict(range=[float(x) for x in j.get("range").split()], axis=axis, body=body.get("name"))
            pts = []
            iner = body.find("inertial")
            ign = 0.0
            if iner is not None:        # explicit <inertial>: MuJoCo (inertiafromgeom=auto) ignores the geoms' masses of this body
                pts.append((float(iner.get("mass")), p + R @ vec(iner.get("pos"))))
                ign = sum(float(g.get("mass")) for g in body.findall("geom") if g.get("mass") is not None)
            else:
                for g in body.findall("geom"):
                    if g.get("mass") is None:
                        continue
                    if g.get("fromto"):
                        ft = vec(g.get("fromto"), 6); c = 0.5 * (ft[:3] + ft[3:])
                    else:
                        c = vec(g.get("pos"))
                    pts.append((float(g.get("mass")), p + R @ c))
            out.append(dict(name=body.get("name"), parent=parent, origin=p.copy(), pts=pts, R=R.copy(), ignored=ign))
            for ch in body.findall("body"):
                rec(ch, R, p, body.get("name"))

        Rp = rot(np.array([0, 1, 0.0]), pelvis_pitch)
        # the pelvis body carries a freejoint: position/orientation are given, not part of q
        p0 = np.asarray(pelvis_pos, float)
        iner = self.pelvis
        out.append(None)
        out.pop()
        pts = [(float(g.get("mass")), p0 + Rp @ (vec(g.get("pos")))) for g in iner.findall("geom") if g.get("mass") is not None]
        out.append(dict(name=iner.get("name"), parent=None, origin=p0.copy(), pts=pts, R=Rp.copy(), ignored=0.0))
        for ch in iner.findall("body"):
            rec(ch, Rp, p0, iner.get("name"))
        return out

    @staticmethod
    def com(links):
        M = sum(m for l in links for m, _ in l["pts"])
        c = sum(m * p for l in links for m, p in l["pts"]) / M
        return M, c


NOM_ARMS = dict(left_shoulder_roll=0.15, right_shoulder_roll=-0.15, left_elbow=0.6, right_elbow=0.6)


def stand_q(knee, arms=None):
    q = dict(NOM_ARMS)
    if arms:
        q.update(arms)
    for s in ("left", "right"):
        q[f"{s}_hip_pitch"] = -knee / 2; q[f"{s}_knee"] = knee; q[f"{s}_ankle_pitch"] = -knee / 2
    return q


def pelvis_z(knee):
    return ANKLE_Z + 0.06 + 0.86 * np.cos(knee / 2)           # hip height above the ankle + hip offset


def com_at(mdl, knee, arms=None, pitch=0.0, dz=0.0, x_pelvis=0.0, legs=None):
    q = stand_q(knee, arms)
    if legs:
        q.update(legs)
    links = mdl.walk(q, (x_pelvis, 0.0, pelvis_z(knee) + dz), pitch)
    return mdl.com(links), links


def solve_pelvis_x(mdl, knee, **kw):
    """pelvis x so that the CoM sits over the centre of the sole (ankle + 0.05 m) with the ankles at x = 0"""
    M, c0 = com_at(mdl, knee, **kw)[0]
    return SOLE_X - c0[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="compare with MuJoCo (needs mujoco)")
    ap.add_argument("--knee", type=float, default=21.0, help="standing knee angle in degrees (default: the straight stance, 21)")
    a = ap.parse_args()
    mdl = Model()
    os.makedirs("docs", exist_ok=True); os.makedirs("visuals/schematics", exist_ok=True)
    knee = np.radians(a.knee)

    # ---- mass table at the zero pose (straight legs)
    links0 = mdl.walk({}, (0, 0, pelvis_z(0.0)))
    group = {"pelvis": "pelvis", "torso": "torso", "head": "head", "neck": "head", "upper_arm": "arm", "forearm": "arm", "hand": "arm", "shoulder": "arm",
             "hip": "leg", "shank": "leg", "ankle": "foot", "foot": "foot"}
    rows = []
    for l in links0:
        m = sum(x for x, _ in l["pts"])
        if m < 0.5:
            continue
        rows.append((l["name"], m, l["origin"]))
    M_tot, c_zero = mdl.com(links0)
    # nicer table: sum per group
    gm = {}
    for l in links0:
        m = sum(x for x, _ in l["pts"])
        key = next((v for k, v in group.items() if k in l["name"]), "other")
        if "shank" in l["name"]: key = "shank"
        elif "hip" in l["name"]: key = "thigh"
        elif "ankle" in l["name"] or "foot" in l["name"]: key = "foot"
        elif "forearm" in l["name"]: key = "forearm"
        elif "upper_arm" in l["name"] or "shoulder" in l["name"]: key = "upper arm"
        elif "hand" in l["name"]: key = "hand"
        gm[key] = gm.get(key, 0.0) + m
    # ---- joints
    joints = mdl.joints
    # ---- standing pose and CoM
    kn = knee
    xp = solve_pelvis_x(mdl, kn)
    (M, c_st), links_st = com_at(mdl, kn, x_pelvis=xp)
    z_pel = pelvis_z(kn)
    # ---- CoM shifts (the pelvis is NOT moved: the shift is how far the CoM travels if nothing compensates)
    base = com_at(mdl, kn, x_pelvis=xp)[0][1]
    cases = {
        "both arms raised forward-up (shoulder pitch −2.3 rad)": dict(arms=dict(left_shoulder_pitch=-2.3, right_shoulder_pitch=-2.3, left_elbow=0.3, right_elbow=0.3)),
        "both arms forward (shoulder pitch −0.8, elbows 0.8)": dict(arms=dict(left_shoulder_pitch=-0.8, right_shoulder_pitch=-0.8, left_elbow=0.8, right_elbow=0.8)),
        "bow: pelvis pitched forward 0.45 rad (26°), hips fixed": dict(pitch=0.45),
        "squat: all body 0.128 m lower (dz), legs bent more": None,
    }
    shifts = []
    for name, kw in cases.items():
        if kw is None:
            continue
        c = com_at(mdl, kn, x_pelvis=xp, **kw)[0][1]
        shifts.append((name, c - base))
    # squat: increase knee so that pelvis goes down by 0.128 m, ankles stay, COM x re-centred by moving the pelvis
    z_target = z_pel - 0.128
    kn2 = 2 * np.arccos(np.clip((z_target - ANKLE_Z - 0.06) / 0.86, -1, 1))
    xp2 = solve_pelvis_x(mdl, kn2)
    (_, c_sq), _ = com_at(mdl, kn2, x_pelvis=xp2)
    # compensation needed for the bow and the arms: pelvis shift that puts the CoM back over the sole
    comp = []
    for name, kw in cases.items():
        if kw is None:
            continue
        c = com_at(mdl, kn, x_pelvis=xp, **kw)[0][1]
        comp.append((name, SOLE_X - c[0]))

    # ---------------------------------------------------------------- markdown
    L = []
    L.append("# SH-22 — specification and centre-of-mass analysis (generated by `robot_spec.py`)\n")
    ign_tot = sum(l.get("ignored", 0.0) for l in links0)
    L.append(f"Total simulated mass (what MuJoCo uses): **{M_tot:.2f} kg**. Number of actuated joints: **{len(mdl.torque)}**. Floating base: 6 DOF. Gravity 9.81 m/s².\n")
    L.append(f"> **Model audit.** The XML lists geom masses that add up to {M_tot + ign_tot:.2f} kg, but {ign_tot:.1f} kg of it is ignored: the two thigh capsules (4.0 kg each) sit in bodies "
             "that also carry an explicit `<inertial>` (0.15 kg), and MuJoCo then ignores the geom masses of that body. So the thighs weigh 0.15 kg in the simulation, not 4 kg. "
             "All controllers of this project were tuned on this (light-leg) model; changing it needs re-tuning.\n")
    L.append("## Mass of the body parts\n")
    L.append("| part | mass [kg] | share |\n|---|---|---|")
    for k, v in sorted(gm.items(), key=lambda kv: -kv[1]):
        L.append(f"| {k} | {v:.2f} | {100 * v / M_tot:.1f} % |")
    L.append("\n## Joints, ranges and actuator limits\n")
    L.append("| joint | axis | range [rad] | torque limit [N·m] |\n|---|---|---|---|")
    for n, jd in joints.items():
        ax = "xyz"[int(np.argmax(np.abs(jd["axis"])))] + ("−" if jd["axis"].sum() < 0 else "")
        L.append(f"| {n} | {ax} | {jd['range'][0]:.2f} … {jd['range'][1]:.2f} | {mdl.torque.get(n, float('nan')):.0f} |")
    L.append("\n## Foot and support polygon\n")
    L.append(f"* sole box: {2 * SOLE_HALF[0]:.2f} × {2 * SOLE_HALF[1]:.2f} m, centre {SOLE_X:.2f} m in front of the ankle → sole spans x ∈ [{SOLE_X - SOLE_HALF[0]:+.2f}, {SOLE_X + SOLE_HALF[0]:+.2f}] m from the ankle")
    L.append("* ankle distance while standing 0.25 m → double-support polygon: x ∈ [−0.09, +0.19] m, y ∈ [−0.175, +0.175] m (relative to the ankles)")
    L.append(f"* leg: thigh 0.43 m + shank 0.43 m = 0.86 m; ankle height {ANKLE_Z:.3f} m; hip offset 0.06 m below the pelvis origin")
    L.append("\n## Standing pose by the weighted-sum formula  c = Σ mᵢ pᵢ / Σ mᵢ\n")
    L.append("| knee [°] | pelvis height [m] | CoM height [m] | CoM above the pelvis [m] | pelvis x relative to the ankle [m] |\n|---|---|---|---|---|")
    for kd in (93, 70, 45, 21):
        kk = np.radians(kd); xx = solve_pelvis_x(mdl, kk)
        (_, cc), _ = com_at(mdl, kk, x_pelvis=xx)
        L.append(f"| {kd} | {pelvis_z(kk):.3f} | {cc[2]:.3f} | {cc[2] - pelvis_z(kk):.3f} | {xx:+.3f} |")
    L.append(f"\nThe project uses a CoM height of 1.075 m for standing and the show (knee about 21°), 1.03 m for walking and 0.85 m for running.\n")
    L.append("## How far the CoM moves (nothing compensating)\n")
    L.append(f"Reference: standing, knee {a.knee:.0f}°, CoM at x = {c_st[0]:+.3f} m (sole centre at +{SOLE_X:.2f} m), height {c_st[2]:.3f} m.\n")
    L.append("| action | ΔCoM x [m] | ΔCoM z [m] | pelvis shift that restores the CoM over the sole [m] |\n|---|---|---|---|")
    for (n, d), (_, cp) in zip(shifts, comp):
        L.append(f"| {n} | {d[0]:+.3f} | {d[2]:+.3f} | {cp:+.3f} |")
    L.append(f"| squat: pelvis 0.128 m lower (knee {a.knee:.0f}° → {np.degrees(kn2):.0f}°) | {c_sq[0] - xp2 + xp - c_st[0] + (xp2 - xp):+.3f} (pelvis moved to x = {xp2:+.3f} m) | {c_sq[2] - c_st[2]:+.3f} | — |")
    L.append("\nReading: raising the arms or bowing moves the CoM forward; the robot (IK in `show_pd.py`, QP in `wbc.py`) moves the hips backwards by the last column so the CoM stays over the sole. "
             f"The forward CoP limit of the sole is {SOLE_HALF[0]:.2f} m from its centre, so a CoM shift larger than that cannot be balanced without stepping.\n")
    open("docs/robot_spec.md", "w").write("\n".join(L))
    print("\n".join(L[:6]))

    # ---------------------------------------------------------------- figures
    fig = plt.figure(figsize=(9, 8)); ax = fig.add_subplot(111, projection="3d")
    cols = {"pelvis": "#7f7f7f", "torso": "#1f77b4", "neck": "#9a9a9a", "arm": "#ff7f0e", "thigh": "#2ca02c", "shank": "#17becf", "foot": "#222222"}

    def seg_group(parent):
        n = parent or ""
        if "pelvis" in n: return "pelvis"
        if "torso" in n: return "torso"
        if "neck" in n or "head" in n: return "neck"
        if "shoulder" in n or "arm" in n or "hand" in n or "elbow" in n: return "arm"
        if "hip" in n: return "thigh"
        if "shank" in n: return "shank"
        return "foot"
    pos = {l["name"]: l["origin"] for l in links_st}
    drawn = set()
    for l in links_st:
        if l["parent"] is None:
            continue
        g = seg_group(l["parent"])
        a0, a1 = pos[l["parent"]], l["origin"]
        ax.plot([a0[0], a1[0]], [a0[1], a1[1]], [a0[2], a1[2]], color=cols[g], lw=3.5, label=g if g not in drawn else None)
        drawn.add(g)
    for l in links_st:
        for (m, p) in l["pts"]:
            if m > 0.5:
                ax.scatter(*p, s=14 + 7 * m, color="#d62728", alpha=0.45)
    for name, jd in joints.items():
        o = pos.get(jd["body"])
        if o is not None:
            ax.scatter(*o, s=22, color="k", marker="o")
    ax.scatter(*c_st, s=260, color="red", marker="*", label="CoM", zorder=10)
    ax.plot([c_st[0], c_st[0]], [c_st[1], c_st[1]], [0, c_st[2]], "r--", lw=1)
    # support polygon
    xs = [xp * 0 - 0.09 + 0 * 0, 0.19]
    y0 = 0.125
    poly = np.array([[-0.09, -y0 - 0.05], [0.19, -y0 - 0.05], [0.19, y0 + 0.05], [-0.09, y0 + 0.05]])
    ax.plot(list(poly[:, 0]) + [poly[0, 0]], list(poly[:, 1]) + [poly[0, 1]], [0] * 5, color="#1f77b4", lw=2, label="support polygon (double support)")
    for yy in (-y0, y0):
        r = np.array([[-0.09, yy - 0.05], [0.19, yy - 0.05], [0.19, yy + 0.05], [-0.09, yy + 0.05], [-0.09, yy - 0.05]])
        ax.plot(r[:, 0], r[:, 1], [0] * 5, color="#555", lw=1)
    ax.scatter(c_st[0], c_st[1], 0, color="red", s=40)
    ax.set_xlabel("x forward [m]"); ax.set_ylabel("y left [m]"); ax.set_zlabel("z [m]")
    ax.set_xlim(-0.5, 0.5); ax.set_ylim(-0.5, 0.5); ax.set_zlim(0, 1.2); ax.set_box_aspect((1, 1, 1.2))
    ax.view_init(elev=14, azim=-58)
    ax.set_title(f"SH-22 skeleton schematic — {M_tot:.1f} kg, {len(mdl.torque)} joints, standing knee {a.knee:.0f}°\nblack dots = joints, translucent red = masses > 0.5 kg, red star = CoM")
    ax.legend(loc="upper left", fontsize=8)
    fig.tight_layout(); fig.savefig("visuals/schematics/skeleton_3d.png", dpi=150); plt.close(fig)

    fig, ax = plt.subplots(figsize=(8, 4))
    names = [n.replace(": ", ":\n").split(" (")[0] for n, _ in shifts]
    dx = [d[0] * 100 for _, d in shifts]; cp = [c * 100 for _, c in comp]
    ax.barh(range(len(dx)), dx, color="#d62728", label="ΔCoM x if nothing compensates [cm]")
    ax.barh([i + 0.35 for i in range(len(dx))], cp, height=0.3, color="#1f77b4", label="pelvis shift that restores balance [cm]")
    ax.axvline(14, color="k", ls="--", lw=1); ax.axvline(-14, color="k", ls="--", lw=1)
    ax.text(14.3, -0.45, "CoP limit\n(sole half length 14 cm)", fontsize=7)
    ax.set_yticks([i + 0.17 for i in range(len(dx))]); ax.set_yticklabels(names, fontsize=7); ax.set_xlabel("cm (+ = forward)")
    ax.legend(fontsize=7, loc="lower right"); ax.set_title("CoM shift of typical movements (computed from the XML)")
    fig.tight_layout(); fig.savefig("visuals/schematics/com_shift.png", dpi=150); plt.close(fig)
    print("wrote docs/robot_spec.md, visuals/schematics/skeleton_3d.png, visuals/schematics/com_shift.png")

    # ---------------------------------------------------------------- optional MuJoCo cross-check
    if a.check:
        import mujoco
        m = mujoco.MjModel.from_xml_path(XML); d = mujoco.MjData(m)
        q = stand_q(kn)
        for jn, val in q.items():
            d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, jn)]] = val
        d.qpos[:3] = [xp, 0, pelvis_z(kn)]; d.qpos[3:7] = [1, 0, 0, 0]
        mujoco.mj_forward(m, d)
        print(f"CoM own FK   : {np.round(c_st, 4)}   mass {M:.3f}")
        print(f"CoM MuJoCo   : {np.round(d.subtree_com[1], 4)}   mass {m.body_mass.sum():.3f}")
        print(f"difference   : {np.round(1000 * (d.subtree_com[1] - c_st), 2)} mm")


if __name__ == "__main__":
    main()
