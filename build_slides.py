"""Build the presentation  SH22_presentation.pptx  (python-pptx).  16:9, one idea per slide, English technical terms.

    pip install python-pptx
    python build_slides.py

Uses whatever exists:  visuals/schematics/*.png (always),  visuals/gifs/*.gif  (animate in Slide Show mode),  visuals/montages/*.png,
results/figs/*.png, results/summary.md numbers are typed from the author's runs below.  Missing media become a clearly marked placeholder
so the deck can be built before the videos exist; run  python run_all.py --videos && python make_visuals.py  and build again.
"""
import os
from pptx import Presentation
from pptx.util import Inches, Pt, Emu
from pptx.dml.color import RGBColor
from pptx.enum.text import PP_ALIGN, MSO_ANCHOR
from pptx.enum.shapes import MSO_SHAPE

HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)
NAVY, TEAL, GREY, LIGHT, RED = RGBColor(0x12, 0x2B, 0x45), RGBColor(0x0B, 0x8A, 0x8A), RGBColor(0x55, 0x60, 0x6B), RGBColor(0xEE, 0xF3, 0xF6), RGBColor(0xC0, 0x39, 0x2B)
prs = Presentation(); prs.slide_width, prs.slide_height = Inches(13.333), Inches(7.5)
BLANK = prs.slide_layouts[6]
n_slide = [0]


def txt(sl, x, y, w, h, text, size=18, bold=False, color=NAVY, align=PP_ALIGN.LEFT, anchor=MSO_ANCHOR.TOP):
    tb = sl.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h)); tf = tb.text_frame; tf.word_wrap = True; tf.vertical_anchor = anchor
    lines = text if isinstance(text, list) else [text]
    for i, ln in enumerate(lines):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.alignment = align
        r = p.add_run(); r.text = ln; r.font.size = Pt(size); r.font.bold = bold; r.font.color.rgb = color; r.font.name = "Calibri"
        p.space_after = Pt(6)
    return tb


def slide(title, subtitle=None):
    sl = prs.slides.add_slide(BLANK); n_slide[0] += 1
    bar = sl.shapes.add_shape(MSO_SHAPE.RECTANGLE, 0, 0, prs.slide_width, Inches(0.9)); bar.fill.solid(); bar.fill.fore_color.rgb = NAVY; bar.line.fill.background()
    txt(sl, 0.5, 0.12, 12.3, 0.7, title, 28, True, RGBColor(255, 255, 255), anchor=MSO_ANCHOR.MIDDLE)
    if subtitle:
        txt(sl, 0.5, 0.98, 12.3, 0.5, subtitle, 15, False, GREY)
    txt(sl, 0.5, 7.08, 6, 0.3, "SH-22 humanoid · MuJoCo · Autonomous Robots", 10, False, GREY)
    txt(sl, 11.8, 7.08, 1.1, 0.3, f"{n_slide[0]}", 10, False, GREY, PP_ALIGN.RIGHT)
    return sl


def bullets(sl, x, y, w, h, items, size=18):
    tb = sl.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h)); tf = tb.text_frame; tf.word_wrap = True
    for i, it in enumerate(items):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        r = p.add_run(); r.text = "•  " + it; r.font.size = Pt(size); r.font.color.rgb = NAVY; r.font.name = "Calibri"; p.space_after = Pt(9)


def picture(sl, path, x, y, w=None, h=None, placeholder=""):
    if path and os.path.exists(path):
        kw = {}
        if w: kw["width"] = Inches(w)
        if h: kw["height"] = Inches(h)
        return sl.shapes.add_picture(path, Inches(x), Inches(y), **kw)
    box = sl.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(x), Inches(y), Inches(w or 5), Inches(h or 3.5))
    box.fill.solid(); box.fill.fore_color.rgb = LIGHT; box.line.color.rgb = RED; box.line.dash_style = 4
    tf = box.text_frame; tf.word_wrap = True
    p = tf.paragraphs[0]; p.alignment = PP_ALIGN.CENTER
    r = p.add_run(); r.text = "MISSING: " + (placeholder or path or ""); r.font.size = Pt(12); r.font.color.rgb = RED
    return box


def table(sl, x, y, w, rows, col_w=None, size=13, header=True):
    nr, nc = len(rows), len(rows[0])
    tbl = sl.shapes.add_table(nr, nc, Inches(x), Inches(y), Inches(w), Inches(0.38 * nr)).table
    for j in range(nc):
        if col_w:
            tbl.columns[j].width = Inches(col_w[j])
    for i, row in enumerate(rows):
        for j, val in enumerate(row):
            c = tbl.cell(i, j); c.text = str(val)
            for p in c.text_frame.paragraphs:
                for r in p.runs:
                    r.font.size = Pt(size); r.font.name = "Calibri"; r.font.bold = (i == 0 and header)
                    r.font.color.rgb = RGBColor(255, 255, 255) if (i == 0 and header) else NAVY
            c.fill.solid(); c.fill.fore_color.rgb = TEAL if (i == 0 and header) else (LIGHT if i % 2 else RGBColor(255, 255, 255))
    return tbl


def media(sl, name, x, y, w, caption, kind="gifs"):
    p = f"visuals/{kind}/{name}.gif" if kind == "gifs" else f"visuals/montages/{name}_montage.png"
    if not os.path.exists(p) and kind == "gifs":
        p2 = f"visuals/montages/{name}_montage.png"
        if os.path.exists(p2):
            p = p2
    picture(sl, p, x, y, w=w, placeholder=f"{p}  (run run_all.py --videos, then make_visuals.py)")
    txt(sl, x, y + w * 0.76 + 0.05, w, 0.4, caption, 12, False, GREY)


# ------------------------------------------------------------------------------------------------ slides
sl = slide("SH-22: a humanoid that stands, walks, runs and performs", "Model-based whole-body control in MuJoCo — no learning")
picture(sl, "visuals/gifs/hero.gif", 7.2, 1.6, w=5.6, placeholder="visuals/gifs/hero.gif (2x2 GIF of the four behaviours)")
bullets(sl, 0.6, 1.7, 6.3, 4.5, ["22 actuated joints · 1.70 m · 58.6 kg", "Four behaviours: standing with push recovery · walking · running with a flight phase · a 20 s choreographed show",
                                 "Everything measured: CoM, CoP, DCM, torques, energy", "Negative results documented with numbers"], 20)
txt(sl, 0.6, 6.3, 12, 0.5, "Course project — Autonomous Robots (MSc Artificial Intelligence)", 14, False, GREY)

sl = slide("Goal and what 'working' means", "Every claim in this talk comes with a number from a simulation run")
table(sl, 0.6, 1.7, 12.1, [["Behaviour", "Success criterion", "Result"],
                           ["Stand", "survive a 100 N · 0.2 s push, pelvis height unchanged", "0.9° tilt, knee 21°"],
                           ["Walk", "30 s at 0.4 m/s without falling", "10.51 m, 88 steps"],
                           ["Run", "flight phase measured from contact forces, no fall", "2.5 m/s, 16 % flight, 26.3 m in 15 s"],
                           ["Show", "20 s choreography, ends at the stand height", "no fall, bow 26°"]], [2.0, 6.5, 3.6], 15)
txt(sl, 0.6, 4.4, 12, 0.8, "Fall = pelvis height below 0.45 m.   Simulation only: nothing here says anything about real hardware.", 14, False, GREY)

sl = slide("The robot", "58.6 kg · 22 joints · legs 0.43 + 0.43 m · soles 28 × 10 cm")
picture(sl, "visuals/schematics/skeleton_3d.png", 0.5, 1.4, h=5.5)
table(sl, 7.2, 1.5, 5.7, [["part", "mass [kg]"], ["torso", "28.0"], ["pelvis", "9.0"], ["arms (both)", "9.0"], ["shanks", "4.8"], ["head + neck", "4.55"], ["feet + ankle links", "2.6"], ["hip links incl. thighs (!)", "0.6"]], [3.4, 2.3], 14)
txt(sl, 7.2, 4.7, 5.7, 1.8, ["Model audit: the XML lists 4 kg per thigh, but the body also has an explicit <inertial>, so MuJoCo ignores the geom mass: thighs weigh 0.15 kg each.",
                              "All controllers were tuned on this model."], 12, False, RED)

sl = slide("Centre of mass: where it is and how it moves", "c = Σ mᵢ pᵢ / Σ mᵢ — computed from the XML with our own forward kinematics")
picture(sl, "visuals/schematics/com_shift.png", 0.5, 1.5, w=7.4)
bullets(sl, 8.1, 1.7, 4.9, 4.8, ["CoM height from the formula matches the project's set-points: 0.85 / 0.95 / 1.03 / 1.077 m for knees 93° / 70° / 45° / 21°",
                                 "Arms up or a 26° bow move the CoM only 2–4 cm; the hips move back by the same amount",
                                 "The sole allows ±14 cm of CoP travel"], 16)

sl = slide("Balance theory used in the project", "CoM · CoP · DCM — and the push the ankle strategy can absorb")
picture(sl, "visuals/schematics/lipm_push.png", 0.4, 1.4, w=12.5)
txt(sl, 0.6, 5.0, 12.1, 1.9, ["LIPM: c̈ = ω²(c − p),  ω = √(g / z_c).   DCM: ξ = c + ċ/ω, ξ̇ = ω(ξ − p).   Push impulse J gives ξ(0) = J / (M ω).",
                               "With the CoP limited to |p| ≤ a the push is absorbable iff ξ(0) ≤ a:   J_max = M ω a.   Straight stance: 24.7 N·s forward, 30.9 N·s lateral (two feet)."], 15)

sl = slide("Control architecture", "Two controllers, chosen by what each does best")
picture(sl, "visuals/schematics/architecture.png", 0.4, 1.3, w=12.5)

sl = slide("Standing: straight knees and a measured push", "Joint PD + gravity/contact feed-forward, COM 1.075 m")
media(sl, "stand", 0.6, 1.6, 6.2, "python run.py stand --push --viewer")
bullets(sl, 7.2, 1.7, 5.7, 4.5, ["knee 21° (the first version stood with 93°, 'crouched')", "100 N for 0.2 s = 20 N·s lateral, inside the LIPM bound of 30.9 N·s",
                                 "pelvis height after the push: 0.979 m = before", "push sweep with impulses: python push_sweep.py"], 17)

sl = slide("Walking", "Whole-body QP + LIPM / capture-point foot placement")
media(sl, "walk", 0.6, 1.6, 6.2, "python run3.py walk --viewer")
bullets(sl, 7.2, 1.7, 5.7, 4.5, ["0.4 m/s, 30 s, 10.51 m, 88 steps, tilt 1.3°", "COM at 1.03 m: knee ≈ 45° instead of 93° → peak torque 158 vs 233 N·m", "50 N push while walking: 3.3° tilt, no fall",
                                 "QP: floating-base dynamics, zero foot acceleration, friction pyramid, CoP in the sole, torque limits"], 17)
picture(sl, "visuals/schematics/gait_timeline.png", 7.2, 4.75, w=5.0)

sl = slide("Running", "Flight phase from a parabolic CoM height, Raibert foot placement")
media(sl, "run", 0.6, 1.6, 6.2, "python run3.py run --viewer   (2.5 m/s, actuators × 1.5)")
bullets(sl, 7.2, 1.7, 5.7, 4.5, ["15 s, 26.3 m, 37 steps, tilt 10°; both feet in the air 16 % of the time (measured from contact force)", "1.5 m/s with the normal actuators: 188 steps/min, feet alternate 100 %, arm swing correlation −0.90",
                                 "2.0 m/s with the normal actuators falls at 15 s: knee torque reaches its 400 N·m limit", "Run mode adds contact gating, a reach clamp and a knee limit in the QP"], 16)

sl = slide("Performing: a 20 s choreography", "Joint PD + quasi-static inverse kinematics; the amplitude of each part is calibrated by dry runs")
media(sl, "show", 0.6, 1.6, 6.2, "python run.py show --viewer")
table(sl, 7.2, 1.7, 5.7, [["time [s]", "part", "amplitude"], ["0.5–4.0", "wave + weight shift", "1.0"], ["4.0–7.0", "hands up + squat", "0.4"], ["7.0–11.1", "head, arms out, sway", "0.8"], ["11.1–15.1", "dance", "0.8"], ["15.1–19.1", "bow (26°)", "1.0"]], [1.6, 2.9, 1.2], 13)
txt(sl, 7.2, 4.4, 5.7, 1.5, "Ends at the stand height (0.979 m). No waist joint, so the bow tilts the whole upper body from the hips.", 14, False, GREY)

sl = slide("What we measured", "Balance report: CoM, CoP, DCM and the support polygon (python balance_report.py)")
picture(sl, "results/figs/balance_stand_push_lateral.png", 0.4, 1.4, w=6.4, placeholder="results/figs/balance_stand_push_lateral.png (python balance_report.py)")
picture(sl, "results/figs/push_sweep_stand.png", 6.9, 1.4, w=6.1, placeholder="results/figs/push_sweep_stand.png (python push_sweep.py)")
txt(sl, 0.6, 5.2, 12, 1.5, ["Left: CoM, DCM, CoP and the support polygon during the push.   Right: simulated push recovery against the LIPM bound M ω a.",
                             "Margins to the polygon edge, friction utilisation, peak force, joint torques, power and cost of transport are in results/balance_summary.md."], 14, False, GREY)

sl = slide("Negative results that taught us something")
bullets(sl, 0.6, 1.3, 12.1, 5.6, ["Show with the whole-body QP: the robot slowly sank to 0.45–0.6 m (12 of 12 settings). COM + pelvis + fixed-foot tasks over-constrain 5-DoF legs → joint PD + quasi-static IK.",
                                  "Shared-state bug: the QP runs set leg damping to 0.5 globally; the PD show started later in the same process inherited it and fell.",
                                  "Measurement artefact: impact bounce counted as steps (299 steps/min, 62 % alternation); now ≥ 40 ms in the air per touchdown → 188 steps/min, 100 %.",
                                  "Straight-knee running (COM 0.90–1.03 m) fell after 5.4–6.4 s in every trial; a 6 ms log showed the stance knee running out of length (1.3 → 0.05 → −0.23 rad, torque 600 N·m)."], 17)

sl = slide("Why a straight leg cannot run", "The knee's authority over the leg length vanishes at full extension")
picture(sl, "visuals/schematics/leg_singularity.png", 0.4, 1.5, w=12.5)
txt(sl, 0.6, 5.7, 12.1, 1.2, "Run stance is only stable with the 93° crouch; at 45° the authority is about half, at 3° it is almost zero. A spring-mass leg with a shorter stance is the next step.", 15)

sl = slide("Limitations and what is next")
bullets(sl, 0.6, 1.3, 6.0, 5.6, ["Running is crouched (knee 93°) and uses actuators × 1.5", "Marginally stable run gait: small changes decide between 25 s and a fall", "No turning (no hip-yaw joint); shallow squat (amplitude 0.4)",
                                 "Flat ground only; limited push recovery", "Thighs are massless by an XML inconsistency"], 17)
bullets(sl, 6.9, 1.3, 6.0, 5.6, ["Spring-mass running with a shorter stance", "Joint limits for all joints in the QP", "hip-yaw + steering", "PPO as a residual policy for pushes and friction", "Ablation of gating / reach clamp / knee limit", "Tests + CI"], 17)

sl = slide("References")
bullets(sl, 0.6, 1.3, 12.1, 5.6, ["Todorov, Erez, Tassa — MuJoCo: A physics engine for model-based control, IROS 2012", "Kajita et al. — Biped walking pattern generation by using preview control of ZMP, ICRA 2003",
                                  "Pratt et al. — Capture Point: A step toward humanoid push recovery, Humanoids 2006", "Raibert — Legged Robots That Balance, MIT Press 1986",
                                  "Sentis, Khatib — Synthesis of whole-body behaviors through hierarchical control of behavioral primitives, IJHR 2005", "Stellato et al. — OSQP, Mathematical Programming Computation 2020",
                                  "Full list: References.md"], 15)

prs.save("SH22_presentation.pptx")
print(f"saved SH22_presentation.pptx ({n_slide[0]} slides)")
