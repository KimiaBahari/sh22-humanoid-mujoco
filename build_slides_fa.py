"""Persian (right-to-left) presentation  SH22_presentation_fa.pptx

    pip install python-pptx
    python build_slides_fa.py

* Font: Vazirmatn (install it from https://github.com/rastikerdar/vazirmatn  — on the computer that shows the slides; or in PowerPoint:
  File > Options > Save > "Embed fonts in the file").  The text uses it for Latin and Persian (complex-script) runs.
* Text is right-aligned and right-to-left; numbers stay Latin digits; commands and the references are left-to-right.
* The GIFs in visuals/gifs/ are inserted as pictures: they animate in Slide Show mode (F5).  If a GIF is missing, the montage or a red
  placeholder is used. Build the media first:   python run_all.py --videos   then   python make_visuals.py
* Figures from results/figs/ (balance_report.py, push_sweep.py) are used when they exist.
"""
import os
from pptx import Presentation
from pptx.util import Inches, Pt
from pptx.dml.color import RGBColor
from pptx.enum.text import PP_ALIGN, MSO_ANCHOR
from pptx.enum.shapes import MSO_SHAPE
from pptx.oxml.ns import qn

HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)
FONT, MONO = "Vazirmatn", "Consolas"
NAVY, TEAL, GREY, LIGHT, RED, WHITE = RGBColor(0x12, 0x2B, 0x45), RGBColor(0x0B, 0x8A, 0x8A), RGBColor(0x55, 0x60, 0x6B), RGBColor(0xEE, 0xF3, 0xF6), RGBColor(0xC0, 0x39, 0x2B), RGBColor(255, 255, 255)
prs = Presentation(); prs.slide_width, prs.slide_height = Inches(13.333), Inches(7.5)
BLANK = prs.slide_layouts[6]
count = [0]


def style(run, size, bold=False, color=NAVY, mono=False):
    f = run.font; f.size = Pt(size); f.bold = bold; f.color.rgb = color
    name = MONO if mono else FONT
    f.name = name
    rPr = run._r.get_or_add_rPr(); rPr.set("lang", "fa-IR")
    for tag in ("a:ea", "a:cs"):
        el = rPr.find(qn(tag))
        if el is None:
            el = rPr.makeelement(qn(tag), {}); rPr.append(el)
        el.set("typeface", name)


def para(p, rtl=True):
    pPr = p._p.get_or_add_pPr(); pPr.set("rtl", "1" if rtl else "0")
    p.alignment = PP_ALIGN.RIGHT if rtl else PP_ALIGN.LEFT


def text(sl, x, y, w, h, lines, size=18, bold=False, color=NAVY, rtl=True, mono=False, anchor=MSO_ANCHOR.TOP, bullet=False, gap=8):
    tb = sl.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h)); tf = tb.text_frame; tf.word_wrap = True; tf.vertical_anchor = anchor
    lines = lines if isinstance(lines, list) else [lines]
    for i, ln in enumerate(lines):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        para(p, rtl and not mono)
        r = p.add_run(); r.text = ("•\u00A0\u00A0" + ln) if bullet else ln
        style(r, size, bold, color, mono); p.space_after = Pt(gap)
    return tb


def slide(title, subtitle=None):
    sl = prs.slides.add_slide(BLANK); count[0] += 1
    bar = sl.shapes.add_shape(MSO_SHAPE.RECTANGLE, 0, 0, prs.slide_width, Inches(0.95)); bar.fill.solid(); bar.fill.fore_color.rgb = NAVY; bar.line.fill.background()
    text(sl, 0.5, 0.1, 12.3, 0.75, title, 28, True, WHITE, anchor=MSO_ANCHOR.MIDDLE)
    if subtitle:
        text(sl, 0.5, 1.0, 12.3, 0.5, subtitle, 15, False, GREY)
    text(sl, 6.5, 7.05, 6.4, 0.35, "ربات انسان‌نمای SH-22 · MuJoCo · درس ربات‌های خودگردان", 10, False, GREY)
    text(sl, 0.5, 7.05, 1.0, 0.35, str(count[0]), 10, False, GREY, rtl=False)
    return sl


def picture(sl, path, x, y, w=None, h=None, hint=""):
    if path and os.path.exists(path):
        kw = {}
        if w: kw["width"] = Inches(w)
        if h: kw["height"] = Inches(h)
        return sl.shapes.add_picture(path, Inches(x), Inches(y), **kw)
    box = sl.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(x), Inches(y), Inches(w or 5), Inches(h or (w or 5) * 0.75))
    box.fill.solid(); box.fill.fore_color.rgb = LIGHT; box.line.color.rgb = RED; box.line.dash_style = 4
    tf = box.text_frame; tf.word_wrap = True; p = tf.paragraphs[0]; para(p); p.alignment = PP_ALIGN.CENTER
    r = p.add_run(); r.text = "این فایل پیدا نشد: " + (hint or path); style(r, 12, False, RED)
    return box


def media(sl, name, x, y, w, caption):
    gif, mont = f"visuals/gifs/{name}.gif", f"visuals/montages/{name}_montage.png"
    path = gif if os.path.exists(gif) else mont
    picture(sl, path, x, y, w=w, hint=f"{gif}  (ابتدا run_all.py --videos و سپس make_visuals.py)")
    text(sl, x, y + w * 0.75 + 0.05, w, 0.4, caption, 12, False, GREY, rtl=False, mono=True)


def table(sl, x, y, w, rows, col_w, size=13):
    nr, nc = len(rows), len(rows[0])
    shp = sl.shapes.add_table(nr, nc, Inches(x), Inches(y), Inches(w), Inches(0.4 * nr)); tbl = shp.table
    tbl._tbl.tblPr.set("rtl", "1")
    for j in range(nc):
        tbl.columns[j].width = Inches(col_w[j])
    for i, row in enumerate(rows):
        for j, val in enumerate(row):
            c = tbl.cell(i, j); c.text = str(val); c.vertical_anchor = MSO_ANCHOR.MIDDLE
            for p in c.text_frame.paragraphs:
                para(p)
                for r in p.runs:
                    style(r, size, i == 0, WHITE if i == 0 else NAVY)
            c.fill.solid(); c.fill.fore_color.rgb = TEAL if i == 0 else (LIGHT if i % 2 else WHITE)
    return tbl


# ------------------------------------------------------------------------------------------------ slides
sl = slide("SH-22: ربات انسان‌نما در MuJoCo", "ایستادن، راه رفتن، دویدن و اجرای حرکات نمایشی با کنترل کل‌بدن مبتنی بر مدل — بدون یادگیری")
picture(sl, "visuals/gifs/hero.gif", 0.6, 1.7, w=5.8, hint="visuals/gifs/hero.gif (GIF چهار رفتار)")
text(sl, 6.8, 1.8, 6.1, 4.4, ["22 مفصل فعال، قد 1.70 m و جرم 58.6 kg", "چهار رفتار: ایستادن با بازیابی از هل، راه رفتن، دویدن با فاز پرواز، و نمایش 20 ثانیه‌ای",
                              "همه‌چیز اندازه‌گیری شده: CoM، CoP، DCM، گشتاور، انرژی", "نتایج منفی هم با عدد ثبت شده‌اند"], 20, bullet=True)
text(sl, 6.8, 5.9, 6.1, 0.9, ["دانشگاه آزاد اسلامی، واحد شیراز — درس ربات‌های خودگردان", "ارائه‌دهنده: [نام و نام خانوادگی]"], 14, False, GREY)

sl = slide("هدف و معیار موفقیت", "هر ادعا در این ارائه یک عدد از اجرای شبیه‌سازی دارد")
table(sl, 0.6, 1.7, 12.1, [["رفتار", "معیار موفقیت", "نتیجه"],
                           ["ایستادن", "هل 100 N به مدت 0.2 s بدون سقوط", "کج‌شدن 0.9°، زانو 21°"],
                           ["راه رفتن", "30 s با 0.4 m/s بدون سقوط", "10.51 m و 88 قدم"],
                           ["دویدن", "فاز پرواز از نیروی تماس واقعی اندازه‌گیری شود", "2.5 m/s، پرواز 16%، 26.46 m در 15 s"],
                           ["نمایش", "20 s حرکت، پایان در ارتفاع ایستادن", "بدون سقوط، تعظیم 26°"]], [2.0, 6.0, 4.1], 15)
text(sl, 0.6, 4.4, 12.1, 0.8, "سقوط یعنی ارتفاع pelvis کمتر از 0.45 m. فقط شبیه‌سازی است و چیزی درباره‌ی سخت‌افزار واقعی نمی‌گوید.", 14, False, GREY)

sl = slide("ربات", "جرم 58.55 kg · 22 مفصل · پا 0.43 + 0.43 m · کف پا 28 × 10 cm")
picture(sl, "visuals/schematics/skeleton_3d.png", 0.5, 1.4, h=5.5)
table(sl, 7.0, 1.5, 5.9, [["اندام", "جرم [kg]"], ["تنه", "28.0"], ["لگن (pelvis)", "9.0"], ["بازوها (دو طرف)", "9.0"], ["ساق‌ها", "4.8"], ["سر و گردن", "4.55"], ["کف پا و لینک مچ", "2.6"], ["لینک‌های ران (شامل رانها)", "0.6 (!)"]], [3.6, 2.3], 14)
text(sl, 7.0, 4.75, 5.9, 2.0, ["ممیزی مدل: در XML هر ران 4 kg است، ولی همان body یک <inertial> صریح دارد و MuJoCo جرم هندسه را نادیده می‌گیرد؛ رانها 0.15 kg هستند.",
                               "همه‌ی کنترلرها روی همین مدل تنظیم شده‌اند."], 13, False, RED)

sl = slide("مرکز جرم: کجاست و چطور جابه‌جا می‌شود", "c = Σ mᵢ pᵢ / Σ mᵢ — با سینماتیک مستقیم خودمان از روی XML محاسبه شد")
picture(sl, "visuals/schematics/com_shift.png", 0.5, 1.6, w=7.2)
text(sl, 7.9, 1.7, 5.0, 4.8, ["ارتفاع CoM از فرمول با مقدارهای پروژه یکی است: 0.85، 0.95، 1.03 و 1.077 m برای زانوی 93°، 70°، 45° و 21°",
                              "دست‌های بالا یا تعظیم 26° فقط 2 تا 4 cm CoM را جلو می‌برند؛ لگن همان‌قدر عقب می‌رود",
                              "حد حرکت CoP روی کف پا ±14 cm است"], 16, bullet=True)

sl = slide("مرکز فشار (CoP) و چندضلعی تکیه‌گاه", "CoP = (−τ_y / F_z ,  τ_x / F_z) از نیروهای تماس MuJoCo")
picture(sl, "results/figs/balance_stand_push_lateral.png", 0.4, 1.5, w=7.4, hint="results/figs/balance_stand_push_lateral.png (python balance_report.py)")
text(sl, 8.0, 1.7, 4.9, 5.0, ["چندضلعی دو پا: x از منفی 0.09 تا مثبت 0.19 m و y از منفی 0.175 تا مثبت 0.175 m",
                              "هل 100 N جانبی: کمترین حاشیه‌ی CoP فقط 0.2 cm — پای دور از هل بی‌بار شد",
                              "حد ایستای واژگونی: F ≈ M g a / h = 574 × 0.175 / 0.98 ≈ 102 N؛ یعنی آزمون 100 N دقیقاً روی مرز بود",
                              "CoM در این لحظه 6.3 cm بیرون چندضلعی یک‌پا بود، ولی CoP همیشه داخل کف ماند"], 15, bullet=True)

sl = slide("نظریه‌ی تعادل: LIPM و DCM", "ضربه‌ای که فقط با جابه‌جایی CoP قابل جذب است")
picture(sl, "visuals/schematics/lipm_push.png", 0.4, 1.4, w=12.5)
text(sl, 0.6, 4.95, 12.1, 0.55, "c̈ = ω²(c − p)    ω = √(g / z_c)    ξ = c + ċ/ω    ξ(0) = J / (M ω)    J_max = M ω a", 17, True, NAVY, rtl=False, mono=True)
text(sl, 0.6, 5.6, 12.1, 1.3, ["اگر CoP به لبه‌ی کف محدود باشد، ضربه وقتی قابل جذب است که DCM اولیه از نیم‌طول کف (a) بیشتر نشود. ایستادن صاف: 24.7 N·s جلو و 30.9 N·s جانبی (دو پا).",
                                "ایستادن خمیده (زانوی 93°) حد بالاتری دارد: 27.8 N·s — پایین‌تر بودن CoM یعنی ω بزرگ‌تر."], 15)

sl = slide("معماری کنترل", "دو کنترلر؛ هر کدام برای کاری که بهتر انجام می‌دهد")
picture(sl, "visuals/schematics/architecture.png", 0.9, 1.25, w=11.4)

sl = slide("ایستادن: زانوی صاف و هل اندازه‌گیری‌شده", "PD صلب + جبران گرانش و نیروی تماس، ارتفاع CoM = 1.075 m")
media(sl, "stand", 0.6, 1.6, 6.2, "python run.py stand --push --viewer")
text(sl, 7.1, 1.7, 5.8, 5.0, ["زانو 21° (نسخه‌ی اول با 93° خمیده می‌ایستاد)", "هل 100 N × 0.2 s = 20 N·s جانبی، ارتفاع pelvis بعد از هل 0.979 m = قبل از هل",
                              "گشتاورها کم: مچ 28 N·m و زانو 26 N·m", "مطالعه‌ی ضربه: python push_sweep.py"], 17, bullet=True)

sl = slide("مطالعه‌ی ضربه: شبیه‌سازی در برابر نظریه", "هل افقی روی pelvis به مدت 0.1 s، 4 جهت × 9 ضربه")
picture(sl, "results/figs/push_sweep_stand.png", 0.4, 1.5, w=7.6, hint="results/figs/push_sweep_stand.png (python push_sweep.py)")
table(sl, 8.2, 1.7, 4.7, [["جهت", "بیشینه‌ی ضربه‌ی تحمل‌شده", "نظری M ω a"], ["جلو / عقب", "30 N·s", "24.7"], ["جانبی", "35 N·s", "30.9"]], [1.6, 1.8, 1.3], 13)
text(sl, 8.2, 3.4, 4.7, 3.4, ["ربات 13 تا 21 درصد بیشتر از مقدار نظری تحمل کرد؛ پس J_max مرجع است نه سقف سخت (هل 0.1 s است، کنترلر همزمان مقابله می‌کند، هل به pelvis وارد می‌شود و ران و دست‌ها هم کمک می‌کنند)",
                              "راه رفتن: جانبی +y تا 15 N·s و −y تا 25 N·s؛ جلو و عقب تا 30 N·s نیفتاد"], 13, False, NAVY, bullet=True)

sl = slide("راه رفتن", "QP کل‌بدن + جای پا با LIPM و Capture Point")
media(sl, "walk", 0.6, 1.6, 6.2, "python run3.py walk --viewer")
text(sl, 7.1, 1.7, 5.8, 3.0, ["0.4 m/s، 30 s، 10.51 m، 88 قدم، کج‌شدن 1.3°", "ارتفاع CoM = 1.03 m: زانو 45° به‌جای 93° و گشتاور 158 به‌جای 233 N·m",
                              "CoP در 100% زمان داخل کف؛ CoT = 0.52", "هل 50 N در حین راه رفتن: 3.3° و بدون سقوط"], 16, bullet=True)
picture(sl, "visuals/schematics/gait_timeline.png", 7.1, 4.55, w=5.7)

sl = slide("دویدن", "فاز پرواز با سهمی ارتفاع CoM و جای پای Raibert")
media(sl, "run", 0.6, 1.6, 6.2, "python run3.py run --viewer   (2.5 m/s, tau x1.5)")
text(sl, 7.1, 1.7, 5.8, 5.0, ["15 s، 26.46 m، 37 قدم، کج‌شدن 9.5°", "هر دو پا در 16% زمان در هوا (از نیروی تماس MuJoCo)", "بیشینه‌ی نیروی تماس 2.23 برابر وزن؛ CoT = 0.58؛ توان میانگین 604 W",
                              "پیش‌تنظیم: موتورها × 1.5 (با موتور عادی در 2.0 m/s می‌افتد؛ گشتاور زانو به سقف 400 N·m می‌رسد)", "حساس به اصطکاک: از μ = 0.8 به پایین می‌افتد"], 15, bullet=True)

sl = slide("نمایش: 20 ثانیه حرکت", "PD صلب + IK شبه‌ایستا؛ دامنه‌ی هر بخش با اجرای آزمایشی تنظیم می‌شود")
media(sl, "show", 0.6, 1.6, 5.8, "python run.py show --viewer")
table(sl, 6.7, 1.6, 6.2, [["زمان [s]", "بخش", "دامنه"], ["0.5 تا 4.0", "سلام با دست راست + انتقال وزن", "1.0"], ["4.0 تا 7.0", "دو دست بالا + squat", "0.4"], ["7.0 تا 11.1", "سر، دست‌های باز، sway", "0.8"], ["11.1 تا 15.1", "رقص", "0.8"], ["15.1 تا 19.1", "تعظیم 26°", "1.0"]], [1.7, 3.5, 1.0], 13)
text(sl, 6.7, 4.3, 6.2, 2.6, ["پایان نمایش در ارتفاع ایستادن (0.979 m)؛ کمر ندارد، پس تعظیم از لگن است", "مچ به سقف 200 N·m می‌رسد و 8% زمان گشتاور بالای 90% سقف است — احتمالاً دلیل اینکه دامنه‌ی squat بیش از 0.4 ممکن نشد (فرضیه)"], 14, False, NAVY, bullet=True)

sl = slide("اندازه‌گیری تعادل در همه‌ی رفتارها", "python balance_report.py — حاشیه‌ی مثبت یعنی داخل چندضلعی")
table(sl, 0.5, 1.6, 12.3, [["رفتار", "CoP داخل کف", "کمترین حاشیه‌ی CoP [cm]", "کمترین حاشیه‌ی CoM [cm]", "DCM بیرون [%]", "Fz / وزن", "گشتاور / سقف", "توان میانگین [W]", "CoT"],
                           ["ایستادن + هل جانبی", "100%", "0.2", "\u200e-6.3\u200e", "3.6", "1.05", "0.26", "0", "-"],
                           ["ایستادن + هل جلو", "100%", "0.0", "11.2", "0.0", "1.29", "0.28", "0", "-"],
                           ["راه رفتن", "100%", "0.8", "\u200e-7.6\u200e", "74.8", "1.30", "0.46", "102", "0.52"],
                           ["دویدن", "100%", "0.0", "\u200e-25.3\u200e", "87.1", "2.23", "0.61", "604", "0.58"],
                           ["نمایش", "100%", "0.0", "\u200e-8.7\u200e", "11.1", "2.91", "1.00", "160", "-"]], [2.4, 1.2, 1.6, 1.6, 1.3, 1.0, 1.2, 1.2, 0.8], 12)
text(sl, 0.6, 4.4, 12.1, 2.4, ["CoP در همه‌ی رفتارها داخل کف ماند؛ DCM در راه رفتن و دویدن بیرون چندضلعی است (طبیعی است: ربات قدم می‌گذارد).",
                                "در نمایش نیروی تماس تا 2.91 برابر وزن رسید (جهش‌های squat و رقص) و گشتاور به سقف رسید.",
                                "حاشیه‌ی منفی CoM یعنی در لحظه‌ای که فقط یک پا بار داشت CoM بیرون آن یک‌پا بود."], 15, bullet=True)

sl = slide("لیزی کف", "friction_sweep.py — اصطکاک کف در مدل 1.0 است")
table(sl, 1.6, 1.8, 10.1, [["اصطکاک", "ایستادن + هل", "راه رفتن", "دویدن"], ["1.0", "می‌ماند", "می‌ماند", "می‌ماند"], ["0.8", "می‌ماند", "می‌ماند", "می‌افتد در 10.9 s"], ["0.6", "می‌ماند", "می‌ماند", "می‌افتد در 8.9 s"],
                           ["0.5", "می‌ماند", "می‌ماند", "می‌افتد در 7.7 s"], ["0.4", "می‌ماند", "می‌ماند", "می‌افتد در 7.4 s"], ["0.3", "می‌ماند", "می‌ماند", "می‌افتد در 5.9 s"]], [1.8, 2.8, 2.8, 2.7], 15)
text(sl, 1.6, 5.2, 10.1, 1.5, "ایستادن و راه رفتن حتی با اصطکاک 0.3 نیفتادند، ولی دویدن از 0.8 به پایین می‌افتد: دویدن با اصطکاک تقریباً کامل کار می‌کند.", 16)

sl = slide("نتایج منفی که چیز یاد دادند")
text(sl, 0.6, 1.3, 12.1, 5.6, ["نمایش با QP: ربات به‌تدریج تا ارتفاع 0.45 تا 0.6 m فرو می‌رفت (12 از 12 حالت)؛ وظیفه‌های COM، pelvis و پای ثابت پاهای 5 درجه‌آزادی را بیش‌ازحد مقید می‌کنند ← PD صلب + IK شبه‌ایستا.",
                               "باگ وضعیت سراسری: اجراهای QP میرایی پا را 0.5 می‌گذاشتند و نمایش PD بعدی در همان فرایند از آن ارث می‌برد و می‌افتاد.",
                               "خطای اندازه‌گیری: جهش فرود به‌عنوان قدم شمرده می‌شد (299 قدم بر دقیقه و 62% تناوب)؛ حالا حداقل 40 ms در هوا ← 188 قدم بر دقیقه و 100%.",
                               "دویدن با زانوی صاف (ارتفاع 0.90 تا 1.03 m): همه‌ی آزمایش‌ها بعد از 5.4 تا 6.4 s افتادند؛ لاگ 6 ms نشان داد زانوی پای تکیه‌گاه از 1.3 به 0.05 و بعد به منفی 0.23 rad می‌رود و گشتاور به 600 N·m می‌چسبد.",
                               "سه افزودنی دویدن (contact gating، reach clamp، حد زانو) اجرای 1.5 m/s را از 30 s به 18.6 s خراب کردند و دویدن صاف را حل نکردند ← پیش‌فرض خاموش."], 16, bullet=True)

sl = slide("چرا پای صاف نمی‌دود", "اختیار زانو بر طول پا در کشیدگی کامل صفر می‌شود")
picture(sl, "visuals/schematics/leg_singularity.png", 0.4, 1.5, w=12.5)
text(sl, 0.6, 5.7, 12.1, 1.2, "با زانوی 93° اختیار 0.31 m/rad است، با 45° حدود نصف و با 3° تقریباً صفر؛ پای صاف نه می‌تواند هل بدهد نه ضربه را جذب کند. قدم بعدی: پای فنر–جرم با تماس کوتاه‌تر.", 15)

sl = slide("محدودیت‌ها و کارهای بعدی")
text(sl, 6.9, 1.3, 6.0, 5.6, ["محدودیت‌ها", "دویدن با زانوی خمیده (93°) و موتور × 1.5", "دویدن فقط حاشیه‌ای پایدار و بسیار حساس به اصطکاک", "بدون چرخش (مفصل hip-yaw ندارد)؛ squat کم‌عمق", "فقط زمین صاف؛ مقاومت محدود در برابر هل", "رانها به‌خاطر ناسازگاری XML تقریباً بی‌وزن‌اند"], 16, bullet=True)
text(sl, 0.6, 1.3, 6.0, 5.6, ["کارهای بعدی", "دویدن فنر–جرم با تماس کوتاه‌تر", "حد مفصل برای همه‌ی مفاصل در QP", "hip-yaw و چرخش", "PPO به‌صورت residual برای هل و اصطکاک", "حسگر، نویز و تأخیر", "تست و CI"], 16, bullet=True)

sl = slide("منابع")
refs = ["[1] E. Todorov, T. Erez, Y. Tassa, MuJoCo: A physics engine for model-based control, IROS 2012.",
        "[2] S. Kajita et al., Biped walking pattern generation by using preview control of zero-moment point, ICRA 2003.",
        "[3] J. Pratt et al., Capture Point: A step toward humanoid push recovery, Humanoids 2006.",
        "[4] M. Raibert, Legged Robots That Balance, MIT Press, 1986.",
        "[5] L. Sentis, O. Khatib, Synthesis of whole-body behaviors through hierarchical control of behavioral primitives, IJHR 2005.",
        "[6] B. Stellato et al., OSQP: An operator splitting solver for quadratic programs, Math. Prog. Comp. 2020.",
        "[7] S. Kajita et al., Introduction to Humanoid Robotics, Springer 2014.",
        "[8] D. Orin, A. Goswami, S.-H. Lee, Centroidal dynamics of a humanoid robot, Autonomous Robots 2013.",
        "[9] M. Vukobratovic, B. Borovac, Zero-moment point — thirty five years of its life, IJHR 2004.",
        "[10] J. Englsberger, C. Ott, A. Albu-Schaeffer, Three-dimensional bipedal walking control based on divergent component of motion, IEEE T-RO 2015.",
        "[11] K. Lynch, F. Park, Modern Robotics, Cambridge University Press 2017.",
        "[12] R. Blickhan, The spring-mass model for running and hopping, J. Biomechanics 1989.",
        "[13] H. Geyer, A. Seyfarth, R. Blickhan, Compliant leg behaviour explains basic dynamics of walking and running, Proc. R. Soc. B 2006.",
        "[14] I. Radosavovic et al., Real-world humanoid locomotion with reinforcement learning, Science Robotics 2024."]
text(sl, 0.6, 1.2, 12.1, 5.7, refs, 12, False, NAVY, rtl=False, gap=5)
text(sl, 0.6, 6.7, 12.1, 0.35, "فهرست کامل: References.md", 11, False, GREY)

prs.save("SH22_presentation_fa.pptx")
print(f"saved SH22_presentation_fa.pptx ({count[0]} slides)")
