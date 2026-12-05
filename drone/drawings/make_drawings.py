"""
Generate the Duct92 engineering drawing set (A3, third-angle projection) as one PDF.

Dimensions are read from ../cad/build_drone.py (the "design parameters" block), so the
drawings always match the CAD model.   Usage:  python make_drawings.py
"""
import math
import os
import re
import datetime

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, Rectangle, Polygon, FancyBboxPatch, Arc

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
CAD = os.path.join(ROOT, 'cad', 'build_drone.py')
VIEWS = os.path.join(ROOT, 'cad', 'views')
OUT = os.path.join(HERE, 'Duct92_drawings.pdf')
REV = 'A'
DATE = datetime.date(2026, 12, 5).isoformat()

# ---------- single source of truth: parameter block from the CAD script ----------
src = open(CAD, encoding='utf-8').read()
block = src.split('# ---------------- design parameters (mm) ----------------')[1].split('\ndef P(')[0]
prm = {'math': math}
exec(block, prm)
g = type('G', (), {k: v for k, v in prm.items() if k.isupper()})

LW, THIN, CL = 0.9, 0.45, 0.35
INK = '#111111'
DIM = '#1a4f9c'


class Sheet:
    W, H = 420.0, 297.0

    def __init__(self, pdf, title, number, scale_txt, sheet_no, sheet_tot, material='-', mass='-'):
        self.pdf = pdf
        self.fig = plt.figure(figsize=(self.W / 25.4, self.H / 25.4))
        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.set_xlim(0, self.W)
        self.ax.set_ylim(0, self.H)
        self.ax.set_aspect('equal')
        self.ax.axis('off')
        a = self.ax
        a.add_patch(Rectangle((10, 10), self.W - 20, self.H - 20, fill=False, lw=1.4, color=INK))
        # title block
        x0, y0, w, h = self.W - 190, 10, 180, 42
        a.add_patch(Rectangle((x0, y0), w, h, fill=False, lw=1.2, color=INK))
        for yy in (y0 + 14, y0 + 28):
            a.plot([x0, x0 + w], [yy, yy], color=INK, lw=0.6)
        for xx in (x0 + 60, x0 + 120):
            a.plot([xx, xx], [y0, y0 + 28], color=INK, lw=0.6)
        t = lambda x, y, s, **k: a.text(x, y, s, fontsize=k.pop('fs', 7), color=INK, va=k.pop('va', 'center'), **k)
        t(x0 + 3, y0 + 38.5, 'DUCT92 INDOOR MICRO DRONE', fs=6.5, weight='bold')
        t(x0 + 3, y0 + 32.5, title, fs=9.5, weight='bold')
        t(x0 + 3, y0 + 24, 'DWG NO.', fs=5)
        t(x0 + 3, y0 + 18.5, number, fs=8, weight='bold')
        t(x0 + 63, y0 + 24, 'REV / DATE', fs=5)
        t(x0 + 63, y0 + 18.5, '%s   %s' % (REV, DATE), fs=8)
        t(x0 + 123, y0 + 24, 'SCALE / SHEET', fs=5)
        t(x0 + 123, y0 + 18.5, '%s   %d of %d' % (scale_txt, sheet_no, sheet_tot), fs=8)
        t(x0 + 3, y0 + 10, 'MATERIAL', fs=5)
        t(x0 + 3, y0 + 5, material, fs=7)
        t(x0 + 63, y0 + 10, 'MASS (est.)', fs=5)
        t(x0 + 63, y0 + 5, mass, fs=7)
        t(x0 + 123, y0 + 10, 'UNITS / PROJECTION', fs=5)
        t(x0 + 123, y0 + 5, 'mm   3rd angle', fs=7)
        self.view = (0, 0, 1)

    # ---- view transform ----
    def at(self, ox, oy, s):
        self.view = (ox, oy, s)

    def T(self, x, y):
        ox, oy, s = self.view
        return ox + s * x, oy + s * y

    def circle(self, x, y, r, lw=LW, ls='-', color=INK):
        X, Y = self.T(x, y)
        self.ax.add_patch(Circle((X, Y), r * self.view[2], fill=False, lw=lw, ls=ls, color=color))

    def poly(self, pts, lw=LW, ls='-', closed=True, color=INK, fill=None):
        P = [self.T(*p) for p in pts]
        self.ax.add_patch(Polygon(P, closed=closed, fill=fill is not None, fc=fill or 'none', ec=color, lw=lw, ls=ls))

    def rect(self, x0, y0, x1, y1, **k):
        self.poly([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], **k)

    def line(self, x0, y0, x1, y1, lw=LW, ls='-', color=INK):
        a, b = self.T(x0, y0), self.T(x1, y1)
        self.ax.plot([a[0], b[0]], [a[1], b[1]], lw=lw, ls=ls, color=color, solid_capstyle='butt')

    def center(self, x, y, r):
        self.line(x - r, y, x + r, y, lw=CL, ls=(0, (8, 2, 2, 2)))
        self.line(x, y - r, x, y + r, lw=CL, ls=(0, (8, 2, 2, 2)))

    def text(self, x, y, s, fs=6.5, **k):
        X, Y = self.T(x, y)
        self.ax.text(X, Y, s, fontsize=fs, color=k.pop('color', INK), **k)

    def label(self, x, y, s, fs=9):
        self.ax.text(x, y, s, fontsize=fs, weight='bold', color=INK, ha='center')

    # ---- dimensions (model coordinates) ----
    def dim(self, p1, p2, off, txt=None, fs=6.5):
        (x1, y1), (x2, y2) = p1, p2
        L = math.hypot(x2 - x1, y2 - y1)
        ux, uy = (x2 - x1) / L, (y2 - y1) / L
        nx, ny = -uy, ux
        a = (x1 + nx * off, y1 + ny * off)
        b = (x2 + nx * off, y2 + ny * off)
        s = self.view[2]
        ext = 1.5 / s
        sg = 1 if off >= 0 else -1
        self.line(x1 + nx * sg * 0.6 / s, y1 + ny * sg * 0.6 / s, a[0] + nx * sg * ext, a[1] + ny * sg * ext, lw=0.3, color=DIM)
        self.line(x2 + nx * sg * 0.6 / s, y2 + ny * sg * 0.6 / s, b[0] + nx * sg * ext, b[1] + ny * sg * ext, lw=0.3, color=DIM)
        A_, B_ = self.T(*a), self.T(*b)
        self.ax.annotate('', xy=B_, xytext=A_, arrowprops=dict(arrowstyle='<|-|>', lw=0.4, color=DIM, shrinkA=0, shrinkB=0, mutation_scale=5))
        mx, my = (A_[0] + B_[0]) / 2, (A_[1] + B_[1]) / 2
        ang = math.degrees(math.atan2(B_[1] - A_[1], B_[0] - A_[0]))
        if ang > 90 or ang < -90:
            ang += 180
        txt = txt or ('%.1f' % L).rstrip('0').rstrip('.')
        self.ax.text(mx - math.sin(math.radians(ang)) * 1.4, my + math.cos(math.radians(ang)) * 1.4, txt,
                     fontsize=fs, color=DIM, ha='center', va='center', rotation=ang,
                     bbox=dict(fc='white', ec='none', pad=0.3))

    def leader(self, x, y, tx, ty, txt, fs=6.5):
        A_ = self.T(x, y)
        B_ = (A_[0] + tx, A_[1] + ty)
        self.ax.annotate(txt, xy=A_, xytext=B_, fontsize=fs, color=DIM, va='center',
                         ha='left' if tx >= 0 else 'right',
                         arrowprops=dict(arrowstyle='-|>', lw=0.4, color=DIM, mutation_scale=5, shrinkA=1, shrinkB=0))

    def notes(self, x, y, lines, fs=6.5, title='NOTES'):
        self.ax.text(x, y, title, fontsize=8, weight='bold', color=INK, va='top')
        self.ax.text(x, y - 5, '\n'.join(lines), fontsize=fs, color=INK, va='top', linespacing=1.45)

    def image(self, path, x, y, w):
        if not os.path.exists(path):
            self.ax.text(x, y, '[missing %s]' % os.path.basename(path), fontsize=7)
            return
        img = plt.imread(path)
        h = w * img.shape[0] / img.shape[1]
        self.ax.imshow(img, extent=(x, x + w, y, y + h), zorder=0)
        self.ax.add_patch(Rectangle((x, y), w, h, fill=False, lw=0.5, color='#888888'))

    def save(self):
        self.pdf.savefig(self.fig)
        plt.close(self.fig)


# ---------------------------------------------------------------- part geometry
def frame_plan(sh):
    A, IR, OR = g.A, g.DUCT_IR, g.DUCT_OR
    X1 = g.CH_IN + g.CH_WALL
    for sx in (-1, 1):
        for sy in (-1, 1):
            cx, cy = sx * A, sy * A
            sh.circle(cx, cy, OR)
            sh.circle(cx, cy, IR)
            sh.circle(cx, cy, g.PAD_R, lw=THIN)
            sh.circle(cx, cy, 2.0, lw=THIN)
            toward = math.degrees(math.atan2(-cy, -cx))
            for k in range(3):
                t = math.radians(toward + 60 + 120 * k)
                sh.circle(cx + g.MOTOR_PCD / 2 * math.cos(t), cy + g.MOTOR_PCD / 2 * math.sin(t), 0.8, lw=THIN)
                t2 = math.radians(toward + 120 * k)
                c, s = math.cos(t2), math.sin(t2)
                w = g.SPOKE_IN_W if k == 0 else g.SPOKE_W
                if k == 0:  # wire rails + wall notch on the inward spoke
                    for side in (-1, 1):
                        o = side * (g.SPOKE_IN_W / 2 - g.RAIL_W)
                        sh.line(cx + c * (g.PAD_R + 1) - s * o, cy + s * (g.PAD_R + 1) + c * o,
                                cx + c * IR - s * o, cy + s * IR + c * o, lw=0.3)
                        o = side * g.NOTCH_W / 2
                        sh.line(cx + c * IR - s * o, cy + s * IR + c * o, cx + c * OR - s * o, cy + s * OR + c * o, lw=THIN)
                for side in (-1, 1):
                    bx, by = -s * side * w / 2, c * side * w / 2
                    sh.line(cx + c * math.sqrt(g.PAD_R ** 2 - (g.SPOKE_W / 2) ** 2) + bx, cy + s * math.sqrt(g.PAD_R ** 2 - (g.SPOKE_W / 2) ** 2) + by,
                            cx + c * math.sqrt(IR ** 2 - (g.SPOKE_W / 2) ** 2) + bx, cy + s * math.sqrt(IR ** 2 - (g.SPOKE_W / 2) ** 2) + by, lw=THIN)
            sh.center(cx, cy, OR + 2)
    e = A - IR
    for (x0, y0, x1, y1) in ((-e, A, -X1, A), (X1, A, e, A), (-e, -A, -X1, -A), (X1, -A, e, -A), (A, -e, A, e), (-A, -e, -A, e)):
        sh.line(x0, y0, x1, y1)
    sh.rect(-X1, -g.SEG_Y1, X1, g.SEG_Y1 + 1.0)
    for ya, yb in ((g.SEG_Y0, g.SEG_Y1), (-g.SEG_Y1, -g.SEG_Y0)):
        sh.line(-g.CH_IN, ya, -g.CH_IN, yb, lw=THIN)
        sh.line(g.CH_IN, ya, g.CH_IN, yb, lw=THIN)
        sh.line(-X1, ya, -g.CH_IN, ya, lw=THIN)
        sh.line(g.CH_IN, ya, X1, ya, lw=THIN)
        sh.line(-X1, yb, -g.CH_IN, yb, lw=THIN)
        sh.line(g.CH_IN, yb, X1, yb, lw=THIN)
    sh.circle(0, 0, 7.0)
    for sx in (-1, 1):
        sh.circle(sx * 24.0, 0, 6.0)
        for sy in (-1, 1):
            sh.circle(sx * g.FC_HOLE, sy * g.FC_HOLE, g.BOSS_R, lw=THIN)
            sh.circle(sx * g.FC_HOLE, sy * g.FC_HOLE, g.PILOT_R, lw=THIN)
    sh.line(0, -A - 30, 0, A + 30, lw=CL, ls=(0, (8, 2, 2, 2)))
    sh.line(-A - 30, 0, A + 30, 0, lw=CL, ls=(0, (8, 2, 2, 2)))


def frame_front(sh):
    """Elevation looking along +Y (front view)."""
    A, IR, OR, H = g.A, g.DUCT_IR, g.DUCT_OR, g.DUCT_H
    for sx in (-1, 1):
        cx = sx * A
        sh.rect(cx - OR, 0, cx + OR, H)
        sh.line(cx - IR, 0, cx - IR, H, lw=THIN, ls=(0, (3, 1.5)))
        sh.line(cx + IR, 0, cx + IR, H, lw=THIN, ls=(0, (3, 1.5)))
        sh.line(cx, -3, cx, H + 3, lw=CL, ls=(0, (8, 2, 2, 2)))
    sh.line(-A + OR, g.BASE_T, A - OR, g.BASE_T)
    X1 = g.CH_IN + g.CH_WALL
    sh.rect(-X1, 0, X1, g.CH_TOP)
    for sx in (-1, 1):
        sh.rect(sx * g.FC_HOLE - g.BOSS_R, g.BASE_T, sx * g.FC_HOLE + g.BOSS_R, g.BOSS_H, lw=THIN)


def channel_section(sh):
    """Section B-B through the battery channel (XZ plane at y = +26)."""
    X1 = g.CH_IN + g.CH_WALL
    hatch = dict(lw=THIN, fill='#d9d9d9')
    sh.rect(-X1, 0, X1, g.BASE_T, **hatch)
    for sx in (-1, 1):
        xa, xb = sorted((sx * g.CH_IN, sx * X1))
        sh.rect(xa, 0, xb, g.CH_TOP, **hatch)
        la, lb = sorted((sx * (g.CH_IN - 1.2), sx * g.CH_IN))
        sh.rect(la, 0, lb, g.BAT_Z, **hatch)
        ta, tb = sorted((sx * (g.CH_IN - 0.6), sx * g.CH_IN))
        sh.rect(ta, g.BAT_Z + g.BAT_H, tb, g.CH_TOP, **hatch)
    sh.rect(-g.BAT_W / 2, g.BAT_Z, g.BAT_W / 2, g.BAT_Z + g.BAT_H, lw=THIN, ls=(0, (6, 2, 1, 2)))
    sh.text(0, g.BAT_Z + g.BAT_H / 2, 'BATTERY\n(phantom)', fs=5, ha='center', va='center')


def duct_section(sh):
    """Section A-A through one duct + motor pad (radial)."""
    IR, OR, H = g.DUCT_IR, g.DUCT_OR, g.DUCT_H
    hatch = dict(lw=THIN, fill='#d9d9d9')
    for sx in (-1, 1):
        sh.rect(sx * IR, 0, sx * OR, H, **hatch)
    sh.rect(-g.PAD_R, 0, -2.0, g.PAD_T, **hatch)
    sh.rect(2.0, 0, g.PAD_R, g.PAD_T, **hatch)
    sh.line(0, -2, 0, H + 6, lw=CL, ls=(0, (8, 2, 2, 2)))
    # reference motor + prop (phantom)
    ph = (0, (6, 2, 1, 2))
    sh.rect(-g.MOTOR_R, g.PAD_T, g.MOTOR_R, g.PAD_T + g.MOTOR_H, lw=THIN, ls=ph)
    zc = g.PAD_T + g.MOTOR_H + 2.75
    sh.rect(-g.PROP_R, zc - 1.0, g.PROP_R, zc + 1.0, lw=THIN, ls=ph)
    sh.text(0, zc + 2.5, 'PROP Ø40 (phantom)', fs=5, ha='center')
    sh.text(0, g.PAD_T + g.MOTOR_H / 2, 'MOTOR\n1102', fs=5, ha='center', va='center')
    # guard (phantom)
    sh.rect(-g.COLLAR_OR, g.DUCT_H, g.COLLAR_OR, g.DUCT_H + g.G_T, lw=THIN, ls=ph)


def guard_plan(sh):
    A = g.A
    for sx in (-1, 1):
        for sy in (-1, 1):
            cx, cy = sx * A, sy * A
            sh.circle(cx, cy, g.COLLAR_OR)
            sh.circle(cx, cy, g.DUCT_IR - 0.5)
            for r in (7.0, 14.0):
                sh.circle(cx, cy, r, lw=THIN)
                sh.circle(cx, cy, r + g.G_BAR, lw=THIN)
            sh.circle(cx, cy, 2.5, lw=THIN)
            for th in (15, 75, 135):
                t = math.radians(th)
                c, s = math.cos(t), math.sin(t)
                L = g.DUCT_IR - 0.5
                for side in (-1, 1):
                    bx, by = -s * side * g.G_BAR / 2, c * side * g.G_BAR / 2
                    sh.line(cx - c * L + bx, cy - s * L + by, cx + c * L + bx, cy + s * L + by, lw=0.3)
            sh.center(cx, cy, g.COLLAR_OR + 2)
    span = A - g.COLLAR_IR + 0.3
    for sy in (-1, 1):
        sh.rect(-span, sy * A - 1, span, sy * A + 1, lw=THIN)
    for sx in (-1, 1):
        sh.rect(sx * A - 1, -span, sx * A + 1, span, lw=THIN)


def guard_section(sh):
    hatch = dict(lw=THIN, fill='#d9d9d9')
    z = g.DUCT_H
    for sx in (-1, 1):
        sh.rect(sx * (g.DUCT_IR - 0.5), z, sx * g.COLLAR_OR, z + g.G_T, **hatch)
        sh.rect(sx * g.COLLAR_IR, z - g.COLLAR_DROP, sx * g.COLLAR_OR, z, **hatch)
        sh.rect(sx * g.DUCT_IR, z - 6, sx * g.DUCT_OR, z, lw=THIN, ls=(0, (6, 2, 1, 2)))
    sh.line(0, z - 7, 0, z + 3, lw=CL, ls=(0, (8, 2, 2, 2)))


# ---------------------------------------------------------------- sheets
def sheet_assembly(pdf, n, tot, bom):
    sh = Sheet(pdf, 'GENERAL ARRANGEMENT & PARTS LIST', 'D92-000', 'NTS', n, tot, 'see parts list', '≈ 49 g AUW')
    sh.image(os.path.join(VIEWS, 'assembly_iso.png'), 15, 150, 185)
    sh.image(os.path.join(VIEWS, 'assembly_exploded.png'), 210, 150, 195)
    sh.ax.text(107, 284, 'ASSEMBLED (ISO)', fontsize=9, weight='bold', ha='center')
    sh.ax.text(307, 284, 'EXPLODED (ISO)', fontsize=9, weight='bold', ha='center')
    # parts list
    x0, y0 = 15, 140
    cols = [('ITEM', 10), ('QTY', 10), ('DESCRIPTION', 92), ('PART / SOURCE', 92), ('NOTE', 46)]
    sh.ax.text(x0, y0 + 2, 'PARTS LIST', fontsize=9, weight='bold')
    y = y0 - 4
    x = x0
    for name, w in cols:
        sh.ax.text(x + 1, y, name, fontsize=6.5, weight='bold', va='center')
        x += w
    sh.ax.plot([x0, x], [y - 3, y - 3], color=INK, lw=0.6)
    for row in bom:
        y -= 6.2
        x = x0
        for (name, w), val in zip(cols, row):
            sh.ax.text(x + 1, y, str(val), fontsize=6, va='center')
            x += w
        sh.ax.plot([x0, x], [y - 3.1, y - 3.1], color='#bbbbbb', lw=0.3)
    sh.notes(270, 140, [
        'Fly direction: +Y (battery lead exits at REAR).',
        'Motor order / spin (viewed from top, props-out):',
        '  M1 rear-right  CCW      M2 front-right  CW',
        '  M3 rear-left    CW       M4 front-left   CCW',
        'Prop guard (item 2) is a press fit; remove for',
        '  outdoor / acro flying to save 3.6 g.',
        'All fasteners are M1.4 self-tapping/machine',
        '  screws; no nuts, no glue, no standoffs.',
        'Printed parts: 2.  Purchased parts: 6 types + support gear.',
        'Electrical: D92-003, harness: D92-004.',
        'Print: see D92-001 / D92-002.',
    ])
    sh.save()


def sheet_frame(pdf, n, tot):
    sh = Sheet(pdf, 'FRAME (PRINTED)', 'D92-001', '1:1 / 2:1', n, tot, 'PETG, 0.4 nozzle', '17.2 g (solid)')
    A, OR = g.A, g.DUCT_OR
    sh.at(115, 165, 1.0)
    frame_plan(sh)
    sh.label(115, 280, 'TOP VIEW  1:1')
    sh.dim((-A - OR, A + OR), (A + OR, A + OR), 6, '%.1f' % (2 * (A + OR)))
    sh.dim((-A - OR, -A - OR), (-A - OR, A + OR), 6, '%.1f' % (2 * (A + OR)))
    sh.dim((-A, -A - OR), (A, -A - OR), -6, '%.1f motor pitch  (%.1f diagonal wheelbase)' % (2 * A, 2 * A * math.sqrt(2)))
    sh.dim((A + OR, -A), (A + OR, A), -6, '%.1f' % (2 * A))
    sh.leader(-A - g.DUCT_IR * 0.707, A + g.DUCT_IR * 0.707, -14, 10, 'Ø%.1f ID / Ø%.1f OD duct\nwall %.1f, 4x' % (2 * g.DUCT_IR, 2 * OR, g.WALL))
    sh.leader(g.FC_HOLE, g.FC_HOLE, 75, 62, '4x Ø%.1f pilot, boss Ø%.1f x %.1f h\nFC pattern %.0f x %.0f (M1.4 self-tap)' % (2 * g.PILOT_R, 2 * g.BOSS_R, g.BOSS_H, 2 * g.FC_HOLE, 2 * g.FC_HOLE))
    sh.leader(24 + 6 * 0.707, -6 * 0.707, 50, -38, '2x Ø12 lightening, at 24 from CL')
    sh.leader(A - 14 * 0.707, -A + 14 * 0.707, 60, -70, 'Wire spoke %.1f wide, 2 rails %.1f x %.1f h,\nduct-wall notch %.1f w x %.1f h (4x)' % (g.SPOKE_IN_W, g.RAIL_W, g.RAIL_H, g.NOTCH_W, g.NOTCH_H))
    sh.dim((-(g.CH_IN + g.CH_WALL), -g.SEG_Y1), (g.CH_IN + g.CH_WALL, -g.SEG_Y1), -4, '%.1f' % (2 * (g.CH_IN + g.CH_WALL)), fs=5.5)
    sh.dim((g.CH_IN + g.CH_WALL, -g.SEG_Y1), (g.CH_IN + g.CH_WALL, g.SEG_Y1 + 1), -9, '%.1f battery bay' % (2 * g.SEG_Y1 + 1), fs=5.5)
    sh.text(0, g.SEG_Y1 + 3, 'FRONT STOP', fs=5, ha='center')
    sh.text(0, -g.SEG_Y1 - 3.5, 'BATTERY INSERT ↑', fs=5, ha='center', va='top')
    sh.text(-A, -A - OR - 12, 'M3', fs=7, ha='center', weight='bold')
    sh.text(A, -A - OR - 12, 'M1', fs=7, ha='center', weight='bold')
    sh.text(-A, A + OR + 9, 'M4', fs=7, ha='center', weight='bold')
    sh.text(A, A + OR + 9, 'M2', fs=7, ha='center', weight='bold')
    sh.text(-A - OR - 3, 0, 'A', fs=8, weight='bold', ha='right')

    # front elevation
    sh.at(115, 32, 1.0)
    frame_front(sh)
    sh.label(115, 63, 'FRONT VIEW  1:1')
    sh.dim((A + OR, 0), (A + OR, g.DUCT_H), -5, '%.1f' % g.DUCT_H)
    sh.dim((g.CH_IN + g.CH_WALL, 0), (g.CH_IN + g.CH_WALL, g.CH_TOP), -3, '%.1f' % g.CH_TOP, fs=5.5)
    sh.dim((-A + OR, 0), (-A + OR, g.BASE_T), 3, '%.1f base' % g.BASE_T, fs=5.5)

    # detail: duct / motor pad section
    sh.at(275, 190, 2.0)
    duct_section(sh)
    sh.label(275, 252, 'SECTION A-A (DUCT, MOTOR PAD)  2:1')
    sh.dim((g.DUCT_IR, 0), (g.DUCT_IR, g.DUCT_H), -3, '%.1f' % g.DUCT_H, fs=5.5)
    sh.dim((-g.DUCT_OR, 0), (g.DUCT_OR, 0), -6, 'Ø%.1f' % (2 * g.DUCT_OR), fs=5.5)
    sh.dim((-g.DUCT_IR, g.DUCT_H), (g.DUCT_IR, g.DUCT_H), 5, 'Ø%.1f (1.5 tip clearance)' % (2 * g.DUCT_IR), fs=5.5)
    sh.dim((-g.PAD_R, 0), (-g.PAD_R, g.PAD_T), 3, '%.1f' % g.PAD_T, fs=5)

    # detail: motor pad plan
    sh.at(370, 210, 3.0)
    sh.circle(0, 0, g.PAD_R)
    sh.circle(0, 0, 2.0)
    sh.circle(0, 0, g.MOTOR_PCD / 2, lw=CL, ls=(0, (8, 2, 2, 2)))
    for k in range(3):
        t = math.radians(90 + 120 * k)
        sh.circle(g.MOTOR_PCD / 2 * math.cos(t), g.MOTOR_PCD / 2 * math.sin(t), 0.8)
    sh.center(0, 0, g.PAD_R + 1.5)
    sh.label(370, 245, 'DETAIL C  MOTOR PAD  3:1')
    sh.leader(0.8 * math.cos(math.radians(90)), g.MOTOR_PCD / 2 + 0.8, 6, 12, '3x Ø1.6 thru, EQS on PCD Ø%.1f\n(BetaFPV 1102: 3x M1.4 EQS Ø6.6)' % g.MOTOR_PCD, fs=5.5)
    sh.leader(-2.0, 0, -8, -16, 'Ø4.0 shaft/circlip clearance', fs=5.5)
    sh.dim((-g.PAD_R, -g.PAD_R), (g.PAD_R, -g.PAD_R), -2.5, 'Ø%.1f' % (2 * g.PAD_R), fs=5.5)

    # section B-B battery channel
    sh.at(300, 95, 3.0)
    channel_section(sh)
    sh.label(300, 150, 'SECTION B-B (BATTERY CHANNEL)  3:1')
    sh.dim((-g.CH_IN, g.BAT_Z), (g.CH_IN, g.BAT_Z), -4.5, '%.1f (batt. 11.8)' % (2 * g.CH_IN), fs=5.5)
    sh.dim((g.CH_IN + g.CH_WALL, 0), (g.CH_IN + g.CH_WALL, g.BAT_Z), -3, '%.1f' % g.BAT_Z, fs=5.5)
    sh.dim((g.CH_IN + g.CH_WALL, g.BAT_Z), (g.CH_IN + g.CH_WALL, g.BAT_Z + g.BAT_H), -3, '%.1f' % g.BAT_H, fs=5.5)
    sh.leader(-(g.CH_IN - 0.3), g.BAT_Z + g.BAT_H + 0.4, -10, 6, '0.6 snap lip (prints w/o support)', fs=5.5)

    sh.notes(335, 140, [
        'PRINT: PETG, 0.4 nozzle, 0.2 layers,',
        '  2 perimeters, 15% gyroid, NO supports,',
        '  Z=0 face on bed.  ~45 min, ~18 g.',
        'Gen. tolerance ±0.2 (FDM).',
        'M1.4 screws self-tap into Ø1.1 pilots.',
        'Wide inward spoke + rails + wall notch',
        '  = motor-lead route (see D92-004).',
        'Ø14 centre hole: wire pass-through.',
        'Model: cad/build_drone.py (parametric).',
    ])
    sh.save()


def sheet_guard(pdf, n, tot):
    sh = Sheet(pdf, 'PROP GUARD (PRINTED, PRESS-FIT)', 'D92-002', '1:1 / 4:1', n, tot, 'PETG, 0.4 nozzle', '3.6 g (solid)')
    sh.at(120, 160, 1.0)
    guard_plan(sh)
    sh.label(120, 280, 'TOP VIEW  1:1')
    A = g.A
    sh.dim((-A - g.COLLAR_OR, A + g.COLLAR_OR), (A + g.COLLAR_OR, A + g.COLLAR_OR), 6, '%.1f' % (2 * (A + g.COLLAR_OR)))
    sh.dim((-A, -A - g.COLLAR_OR), (A, -A - g.COLLAR_OR), -6, '%.1f' % (2 * A))
    sh.leader(A + 7.5 * 0.707, A + 7.5 * 0.707, 40, 30, 'Rings Ø14/Ø16 and Ø28/Ø30, 1.0 wide\n6 spokes 1.0 wide, hub Ø5\nmax opening ≈ 6 mm radial', fs=6)
    sh.leader(0, A + 1, 12, 20, '4x tie beam 2.0 wide', fs=6)
    sh.at(305, 150, 4.0)
    guard_section(sh)
    sh.label(305, 210, 'SECTION D-D (ON DUCT)  4:1  - half shown each side')
    sh.dim((g.COLLAR_IR, g.DUCT_H - g.COLLAR_DROP), (g.COLLAR_IR, g.DUCT_H), -2, '%.1f' % g.COLLAR_DROP, fs=5.5)
    sh.dim((-g.COLLAR_OR, g.DUCT_H + g.G_T), (-g.COLLAR_OR, g.DUCT_H), 2, '%.1f' % g.G_T, fs=5.5)
    sh.ax.text(240, 120, 'Collar ID Ø%.2f on duct OD Ø%.1f  (0.15 diametral clearance)\n'
               'If loose: scale XY 99.7%%; if tight: 100.3%%.' % (2 * g.COLLAR_IR, 2 * g.DUCT_OR), fontsize=6.5, color=DIM)
    sh.notes(240, 100, [
        'PRINT grille-side DOWN (Z=%.1f face on bed): first layer is' % g.DUCT_H,
        '  the grille, collars grow upward -> no supports, no bridges.',
        'PETG, 0.2 mm layers, 2 perimeters, 100% (thin part).',
        'Press onto all four ducts at once; pull straight up to remove.',
        'Optional part: frame flies without it (+thrust, -3.6 g).',
    ])
    sh.save()


def sheet_electrical(pdf, n, tot):
    sh = Sheet(pdf, 'ELECTRICAL WIRING DIAGRAM', 'D92-003', 'NTS', n, tot, '-', '-')
    a = sh.ax

    def box(x, y, w, h, title, lines, fc='#f4f7fb'):
        a.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.8', fc=fc, ec=INK, lw=0.9))
        a.text(x + w / 2, y + h - 4, title, ha='center', va='top', fontsize=8, weight='bold')
        a.text(x + 3, y + h - 11, '\n'.join(lines), va='top', fontsize=6.2, linespacing=1.4)

    def wire(pts, color, lw=1.6, label=None, lx=0, ly=2):
        xs, ys = zip(*pts)
        a.plot(xs, ys, color=color, lw=lw, solid_capstyle='round')
        if label:
            a.text(pts[0][0] + lx, pts[0][1] + ly, label, fontsize=5.8, color=color)

    # flight controller
    box(150, 128, 120, 80, 'U1  BetaFPV F4 1S 12A AIO (ELRS 2.4G)', [
        'F4 flight controller + 4-in-1 12 A ESC (per channel)',
        'Integrated SPI ExpressLRS 2.4 GHz receiver + antenna',
        'Firmware: Betaflight (target per BetaFPV docs)',
        '', 'Connections:',
        '  BAT+ / BAT-  : BT2.0 pigtail (55 mm, factory)',
        '  M1..M4       : 3 phase wires each',
        '  USB          : Betaflight Configurator',
        '  BIND button  : ELRS bind / bind phrase',
    ], fc='#eef7ee')
    # battery
    box(160, 62, 100, 40, 'BT1  1S 300 mAh BT2.0 (LiHV)', [
        '3.8 V nominal, 4.35 V full, 30C',
        '67.3 x 11.8 x 6.1 mm, 8.3 g',
        'Land at ~3.3 V (buzzer alarm set in Betaflight)',
    ], fc='#eef2fb')
    wire([(200, 104), (200, 126)], '#cc0000')
    wire([(220, 104), (220, 126)], '#111111')
    a.text(196, 114, 'BAT+', fontsize=5.8, color='#cc0000', ha='right')
    a.text(224, 114, 'BAT-   (BT2.0 plug, W5/W6)', fontsize=5.8)
    # motors
    motors = [('M1', 'rear-right', 'CCW', 320, 75), ('M2', 'front-right', 'CW', 320, 200),
              ('M3', 'rear-left', 'CW', 25, 75), ('M4', 'front-left', 'CCW', 25, 200)]
    for name, pos, rot, x, y in motors:
        box(x, y, 75, 42, '%s  1102 21000KV  (%s)' % (name, pos), [
            'Spin %s viewed from top (props-out)' % rot,
            'Prop: Gemfan 1635-3 40 mm %s, 1.5 mm' % rot,
            'Lead W%s: 3 x 28AWG, 37 mm' % name[1],
            'Phase order any; direction in software',
        ], fc='#fbf3ea')
        xe = x if x > 200 else x + 75
        xf = 271 if x > 200 else 149
        yy = y + 21
        yf = 195 if y > 150 else 140
        for k, col in enumerate(('#444444', '#888888', '#bbbbbb')):
            wire([(xf, yf + k * 2), ((xf + xe) / 2, yf + k * 2), ((xf + xe) / 2, yy + k * 2), (xe, yy + k * 2)], col, lw=1.0)
    # radio link
    box(150, 238, 120, 34, 'TX  RadioMaster Pocket (ELRS 2.4 GHz, EdgeTX)', [
        'Mode 2 sticks, CRSF/ELRS link',
        'SA: ARM   SB: ANGLE/HORIZON/ACRO   SC: TURTLE   SD: BEEPER',
        'Same binding phrase as receiver (see software/)',
    ], fc='#f6eefb')
    a.annotate('', xy=(210, 210), xytext=(210, 236), arrowprops=dict(arrowstyle='<|-|>', lw=1, ls='--', color='#7a3fb0'))
    a.text(213, 223, '2.4 GHz RF link (no wires)', fontsize=6, color='#7a3fb0')
    sh.notes(20, 185, [
        'POWER BUDGET (1S, 3.8 V nominal)',
        '  Hover ≈ 4 x 1.0 A + FC/RX ≈ 4.2 A (est.)',
        '  Motor max 9.2 A (rating) -> capped by',
        '    motor_output_limit = 85 %',
        '  ESC 12 A per channel  > motor peak  ✓',
        '  Battery 300 mAh x 30C = 9 A continuous;',
        '    punch-outs above that are short bursts.',
        'No solder if the FC revision has JST1.25',
        '  motor plugs; otherwise 12 solder joints.',
    ], title='ELECTRICAL NOTES', fs=6)
    sh.save()


def sheet_wiring(pdf, n, tot):
    import json
    sh = Sheet(pdf, 'WIRING HARNESS & ROUTING', 'D92-004', 'NTS', n, tot, '-', 'wires ≈ 1.5 g')
    rj = os.path.join(ROOT, 'cad', 'export', 'wiring_routes.json')
    routes = json.load(open(rj))['routes_mm'] if os.path.exists(rj) else {}
    sh.image(os.path.join(VIEWS, 'wiring_top.png'), 15, 120, 175)
    sh.ax.text(102, 248, 'ROUTING - TOP (prop guard, battery, props hidden)', fontsize=8, weight='bold', ha='center')
    sh.image(os.path.join(VIEWS, 'wiring_iso.png'), 200, 120, 160)
    sh.ax.text(280, 238, 'ROUTING - ISO', fontsize=8, weight='bold', ha='center')
    x0, y0 = 15, 108
    cols = [('WIRE', 14), ('FROM', 44), ('TO', 48), ('CONDUCTORS', 36), ('TERMINATION', 54), ('ROUTE', 70), ('CAD LEN', 18), ('SUPPLIED', 20)]
    rows = [
        ('W1', 'M1 motor (rear-right)', 'FC M1 pads/plug', '3 x 28AWG silicone', 'JST1.25 3-pin (or solder)', 'inward spoke rails > wall notch > FC edge', routes.get('W1 M1', '-'), '37'),
        ('W2', 'M2 motor (front-right)', 'FC M2', '3 x 28AWG silicone', 'JST1.25 3-pin (or solder)', 'same, mirrored', routes.get('W2 M2', '-'), '37'),
        ('W3', 'M3 motor (rear-left)', 'FC M3', '3 x 28AWG silicone', 'JST1.25 3-pin (or solder)', 'same, mirrored', routes.get('W3 M3', '-'), '37'),
        ('W4', 'M4 motor (front-left)', 'FC M4', '3 x 28AWG silicone', 'JST1.25 3-pin (or solder)', 'same, mirrored', routes.get('W4 M4', '-'), '37'),
        ('W5', 'FC BAT+/BAT-', 'BT2.0 female', '2 x ~22AWG (pre-wired)', 'BT2.0 (factory)', 'under battery, out rear of channel', routes.get('W5 FC pigtail (route)', '-'), '55'),
        ('W6', 'Battery', 'BT2.0 male', '2 x (pre-wired)', 'BT2.0 (factory)', 'rear of battery, loop to connector', routes.get('W6 battery lead (route)', '-'), 'as supplied'),
    ]
    sh.ax.text(x0, y0 + 3, 'CABLE SCHEDULE  (lengths in mm; CAD LEN measured on routed centreline in Fusion)', fontsize=8.5, weight='bold')
    y = y0 - 4
    x = x0
    for nm, w in cols:
        sh.ax.text(x + 1, y, nm, fontsize=6.3, weight='bold', va='center')
        x += w
    sh.ax.plot([x0, x], [y - 3, y - 3], color=INK, lw=0.6)
    for r in rows:
        y -= 6
        x = x0
        for (nm, w), v in zip(cols, r):
            sh.ax.text(x + 1, y, str(v), fontsize=5.9, va='center')
            x += w
        sh.ax.plot([x0, x], [y - 3, y - 3], color='#bbbbbb', lw=0.3)
    sh.notes(15, 58, [
        '1. Motor leads are NOT shortened: 37 mm supplied vs ~27 mm routed leaves ~10 mm service loop at the FC.',
        '2. Lay each lead between the two spoke rails, pass it through the duct-wall notch, then up the FC edge (outside the board).',
        '3. Phase order is arbitrary; spin direction is set in software (Bluejay / Betaflight "Motor direction"). Never swap by re-soldering.',
        '4. If the FC revision has solder pads: cut plugs, strip 1.5 mm, tin, solder 12 joints (330 °C, 0.5 mm 63/37 solder).',
        '5. Keep all wires below Z = 8 inside ducts (prop disc starts at Z ≈ 12); the rails hold the lead down — no glue needed.',
    ], fs=6.2, title='ROUTING / ASSEMBLY NOTES')
    sh.notes(370, 238, [
        'Optional: 1 small dot of',
        'hot glue per notch if',
        'leads move in crashes.',
        '',
        'BT2.0 pair hangs behind',
        'frame: unplug to stop.',
        'Never store plugged in.',
    ], fs=6, title='TIPS')
    sh.save()


BOM = [
    (1, 1, 'Frame, printed', 'D92-001 / Frame.stl', 'PETG ~17 g'),
    (2, 1, 'Prop guard, printed (optional)', 'D92-002 / Prop_Guard.stl', 'PETG ~4 g'),
    (3, 1, 'Flight ctrl AIO, ESC 12A, ELRS RX', 'BetaFPV F4 1S 12A AIO (ELRS 2.4G)', 'betafpv.com'),
    (4, 4, 'Brushless motor 1102 21000KV', 'BetaFPV 1102 (2026), 4-pack', 'incl. M1.4x3 screws'),
    (5, 4, 'Propeller 40 mm 3-blade (2 CW, 2 CCW)', 'Gemfan 1635-3, 1.5 mm shaft', 'buy 2+ sets'),
    (6, 12, 'Screw M1.4 x 3 (motor)', 'included with item 4', '-'),
    (7, 4, 'Screw M1.4 x 5 self-tapping (FC)', 'generic M1.4 PA/KA pan head', 'or FC kit screws'),
    (8, 1, 'Battery 1S 300 mAh BT2.0', 'BetaFPV BT2.0 300mAh 30C (8-pack)', 'LiHV'),
    (9, 1, 'Charger 1S BT2.0, 6-port', 'BetaFPV 6-port 1S charger', 'USB-C powered'),
    (10, 1, 'Radio transmitter ELRS 2.4 GHz', 'RadioMaster Pocket (ELRS)', 'EdgeTX'),
    (11, 2, 'Li-ion cell 18650 3200 mAh (radio)', 'RadioMaster 18650 (2 pcs)', 'not incl. w/ Pocket'),
]


def main():
    with PdfPages(OUT) as pdf:
        tot = 5
        sheet_assembly(pdf, 1, tot, BOM)
        sheet_frame(pdf, 2, tot)
        sheet_guard(pdf, 3, tot)
        sheet_electrical(pdf, 4, tot)
        sheet_wiring(pdf, 5, tot)
        d = pdf.infodict()
        d['Title'] = 'Duct92 indoor micro drone - drawing set rev ' + REV
    print('wrote', OUT)


if __name__ == '__main__':
    main()
