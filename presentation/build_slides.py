"""Build the 2-slide committee deck: TurtleBot 4 achievements in the CIE department."""
import os

from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.util import Inches, Pt

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # project folder
OUT = os.path.join(HERE, 'presentation', 'TurtleBot4_CIE_Achievements.pptx')
ROUTE_IMG = os.path.join(HERE, 'maps', 'new_route.png')

TEAL = RGBColor(0x0B, 0x3C, 0x49)      # dominant
TEAL_MID = RGBColor(0x1F, 0x6F, 0x7A)
TINT = RGBColor(0xEE, 0xF5, 0xF6)      # card background
AMBER = RGBColor(0xF2, 0xA5, 0x41)     # accent
INK = RGBColor(0x1E, 0x29, 0x2E)       # body text
MUTED = RGBColor(0x5B, 0x6B, 0x70)
WHITE = RGBColor(0xFF, 0xFF, 0xFF)
HEAD, BODY = 'Cambria', 'Calibri'

prs = Presentation()
prs.slide_width, prs.slide_height = Inches(13.333), Inches(7.5)
BLANK = prs.slide_layouts[6]


def box(slide, x, y, w, h, fill, shape=MSO_SHAPE.RECTANGLE, name=None):
    s = slide.shapes.add_shape(shape, Inches(x), Inches(y), Inches(w), Inches(h))
    s.fill.solid()
    s.fill.fore_color.rgb = fill
    s.line.fill.background()
    s.shadow.inherit = False
    if shape == MSO_SHAPE.ROUNDED_RECTANGLE:
        s.adjustments[0] = 0.08
    if name:
        s.name = name
    return s


def text(slide, x, y, w, h, runs, size=14, color=INK, font=BODY, bold=False,
         align=PP_ALIGN.LEFT, anchor=MSO_ANCHOR.TOP, name=None, space_after=0):
    """runs: str, or list of paragraphs; a paragraph is str or list of (text, {opts})."""
    tb = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    if name:
        tb.name = name
    tf = tb.text_frame
    tf.word_wrap = True
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    tf.vertical_anchor = anchor
    paras = runs if isinstance(runs, list) else [runs]
    for i, para in enumerate(paras):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.alignment = align
        p.space_after = Pt(space_after)
        parts = para if isinstance(para, list) else [(para, {})]
        for t, o in parts:
            r = p.add_run()
            r.text = t
            f = r.font
            f.name = o.get('font', font)
            f.size = Pt(o.get('size', size))
            f.bold = o.get('bold', bold)
            f.italic = o.get('italic', False)
            f.color.rgb = o.get('color', color)
    return tb


def badge(slide, x, y, label, d=0.52, fill=TEAL, fg=WHITE):
    c = box(slide, x, y, d, d, fill, MSO_SHAPE.OVAL, name=f'badge {label}')
    tf = c.text_frame
    tf.margin_left = tf.margin_right = tf.margin_top = tf.margin_bottom = 0
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.CENTER
    r = p.add_run()
    r.text = label
    r.font.name, r.font.size, r.font.bold, r.font.color.rgb = HEAD, Pt(16), True, fg


def title(slide, t, sub):
    text(slide, 0.6, 0.45, 12.1, 0.75, t, size=34, color=TEAL, font=HEAD, bold=True, name='Title')
    text(slide, 0.6, 1.2, 12.1, 0.4, sub, size=16, color=MUTED, name='Subtitle')


# ---------------------------------------------------------------- slide 1
s1 = prs.slides.add_slide(BLANK)
title(s1, 'Autonomous Patrol Robot for CIE',
      'TurtleBot 4 with ROS 2 Jazzy: what the robot can do today')

items = [
    ('Robot and network setup',
     'ROS 2 Jazzy, dedicated 5 GHz wireless link, time synchronisation across all robot units'),
    ('Digital map of the department',
     'About 70 m of the CIE main corridor and junction mapped with the robot’s LIDAR (SLAM)'),
    ('Reliable localization',
     'Laser scans combined with wheel odometry, tuned for the long corridor; each run starts from the dock'),
    ('Autonomous multi-point patrol',
     'Visits a custom 8-point route in repeated rounds, returns to its charger and docks by itself'),
    ('Safe around people',
     'Slows down, re-plans around people or waits when blocked; validated in live tests'),
    ('One-button operation',
     'Hold button 3 to start, button 4 to stop and dock; rests and recharges between patrol cycles'),
]
y0, step = 1.9, 0.84
for i, (h, d) in enumerate(items):
    y = y0 + i * step
    badge(s1, 0.6, y + 0.04, str(i + 1))
    text(s1, 1.35, y, 6.1, 0.8,
         [[(h, {'bold': True, 'size': 17, 'color': TEAL})],
          [(d, {'size': 14, 'color': INK})]], name=f'Achievement {i + 1}', space_after=2)

# route image in a tinted card
box(s1, 7.85, 1.85, 4.85, 5.15, TINT, MSO_SHAPE.ROUNDED_RECTANGLE, name='Map card')
pic = s1.shapes.add_picture(ROUTE_IMG, Inches(8.2), Inches(2.05), height=Inches(4.25))
pic.name = 'Patrol route map'
pic.left = int(Inches(7.85) + (Inches(4.85) - pic.width) / 2)
text(s1, 8.05, 6.42, 4.45, 0.45,
     'Patrol route on the CIE map: 8 points (green), charging dock (blue)',
     size=11, color=MUTED, align=PP_ALIGN.CENTER, name='Map caption')

# ---------------------------------------------------------------- slide 2
s2 = prs.slides.add_slide(BLANK)
title(s2, 'Challenges Solved and Next Steps',
      'Problems found during real tests in the department, and how each was fixed')

text(s2, 0.6, 1.9, 7.4, 0.4, 'Challenge  →  Solution', size=18, color=TEAL, font=HEAD,
     bold=True, name='Challenges header')
challenges = [
    ('Robot clock reset at start-up, so the base stopped sending data',
     'Laptop now provides network time to the robot'),
    ('Base processor overloaded when navigation ran on the robot',
     'Navigation moved to the control laptop'),
    ('Position drifted along the plain corridor, worst with people around',
     'Tuned localization; start and search from the dock'),
    ('Driving in reverse triggered the base’s wheel lock',
     'Reversing disabled; recovery without backing up'),
    ('Wi-Fi delays caused stop-and-go driving',
     'Safety monitor tuned for network delay'),
]
cy, ch, gap = 2.42, 0.82, 0.12
for i, (p, f) in enumerate(challenges):
    y = cy + i * (ch + gap)
    box(s2, 0.6, y, 7.4, ch, TINT, MSO_SHAPE.ROUNDED_RECTANGLE, name=f'Challenge card {i + 1}')
    text(s2, 0.85, y + 0.1, 3.55, ch - 0.2, p, size=14, color=INK,
         anchor=MSO_ANCHOR.MIDDLE, name=f'Challenge {i + 1}')
    text(s2, 4.45, y + 0.1, 0.4, ch - 0.2, '→', size=20, color=AMBER, bold=True,
         align=PP_ALIGN.CENTER, anchor=MSO_ANCHOR.MIDDLE, name=f'Arrow {i + 1}')
    text(s2, 4.95, y + 0.1, 2.85, ch - 0.2, f, size=14, color=TEAL, bold=True,
         anchor=MSO_ANCHOR.MIDDLE, name=f'Solution {i + 1}')

# results callouts
text(s2, 8.6, 1.9, 4.1, 0.4, 'Latest test results', size=18, color=TEAL, font=HEAD,
     bold=True, name='Results header')
stats = [('8 / 8', 'patrol points reached'), ('Auto', 'return and docking'), ('2 s', 'button hold to start or stop')]
for i, (big, small) in enumerate(stats):
    x = 8.6 + i * 1.4
    text(s2, x, 2.35, 1.3, 0.6, big, size=28, color=AMBER, font=HEAD, bold=True, name=f'Stat {i + 1}')
    text(s2, x, 2.95, 1.3, 0.55, small, size=11, color=MUTED, name=f'Stat label {i + 1}')

# next steps (dark card)
nx, ny, nw, nh = 8.6, 3.9, 4.1, 3.12
box(s2, nx, ny, nw, nh, TEAL, MSO_SHAPE.ROUNDED_RECTANGLE, name='Next steps card')
text(s2, nx + 0.3, ny + 0.25, nw - 0.6, 0.4, 'Next steps', size=20, color=WHITE, font=HEAD,
     bold=True, name='Next steps title')
steps = [('Run navigation on the robot via the new access point, so no laptop is needed', 0.75),
         ('Fix the robot screen freeze', 0.35),
         ('Extend the patrol to more areas of the department', 0.55)]
yy = ny + 0.85
for i, (st, h) in enumerate(steps):
    badge(s2, nx + 0.3, yy - 0.02, str(i + 1), d=0.42, fill=AMBER, fg=TEAL)
    text(s2, nx + 0.9, yy, nw - 1.15, h, st, size=14, color=WHITE, name=f'Next step {i + 1}')
    yy += h + 0.18

prs.save(OUT)
print('saved', OUT)
