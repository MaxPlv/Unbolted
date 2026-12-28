"""Porsche 911 SC (1983, USA): printed stickers of 001-00 as on the two USA cars of 1983 (BaT-162 nos. 213, 214, 223, 225; BaT-165 nos. 269-277, 423).

A sticker is a thin foil with rounded corners that follows the sheet below it; the ink lies .15 mm above. `at(u, v, h)` gives the point of the car for
u to the right and v up from the middle of the sticker as the reader sees it, h out of the sheet."""
import math
import bmesh
import numpy as np
from carkit import lib
from .gauges import _flat, text_mesh
from . import kit as T
from .panel import Sheet, round_poly


class Sticker:
    def __init__(self, name, at, w, h, r, mat, asm, out, ink="label_ink", thick=.0003):
        self.name, self.at, self.w, self.h, self.asm, self.ink = name, at, w, h, asm, ink
        self.bm = bmesh.new()
        self.top = thick + .00025
        if mat is None:
            return
        # foil: a grid whose outer ring is pulled onto the rounded outline
        def lines(q):                                                       # closer together in the corners, so that they come out round
            e = q / 2 - r * (1 - np.cos(np.linspace(0, math.pi / 2, 7)))
            m = np.linspace(-e[-1], e[-1], max(3, int(2 * e[-1] / .002) + 1))
            return np.concatenate([-e[:-1], m, e[-2::-1]])
        us, vs = lines(w), lines(h)
        nu, nv = len(us) - 1, len(vs) - 1
        G = np.zeros((nu + 1, nv + 1, 3))
        for i in range(nu + 1):
            for j in range(nv + 1):
                u, v = us[i], vs[j]
                du, dv = max(abs(u) - w / 2 + r, 0), max(abs(v) - h / 2 + r, 0)
                d = math.hypot(du, dv)
                if d > r:
                    u, v = math.copysign(w / 2 - r + du * r / d, u), math.copysign(h / 2 - r + dv * r / d, v)
                G[i, j] = at(u, v, .0003)
        Sheet.patch(G, np.broadcast_to(np.asarray(out, float), G.shape)).solid(name, mat, asm, thick=thick, flange=.0001, inner=mat)

    def face(self, P):
        try:
            self.bm.faces.new([self.bm.verts.new(self.at(u, v, self.top)) for u, v in P])
        except ValueError:
            pass

    def line(self, P, t=.0003, closed=False, step=.002):
        """Ink line of the width t through the points; long runs are divided so that they follow the sheet."""
        P = [np.asarray(p, float) for p in P] + ([np.asarray(P[0], float)] if closed else [])
        for a, b in zip(P[:-1], P[1:]):
            L = np.hypot(*(b - a))
            if L < 1e-7:
                continue
            n = np.array([a[1] - b[1], b[0] - a[0]]) / L * t / 2
            for k in range(m := max(1, int(math.ceil(L / step)))):
                p, q = a + (b - a) * k / m, a + (b - a) * (k + 1) / m
                self.face([p - n, q - n, q + n, p + n])

    def circle(self, u, v, r, t=.0003, n=28, a0=0, a1=2 * math.pi):
        self.line([(u + r * math.cos(a0 + (a1 - a0) * k / n), v + r * math.sin(a0 + (a1 - a0) * k / n)) for k in range(n + 1)], t)

    def border(self, inset, r, t=.0005, gap=None):
        """Line round the edge; gap = (u0, u1) leaves the lower side open for the part number."""
        P = round_poly(lib.rect2d(-self.w / 2 + inset, self.w / 2 - inset, -self.h / 2 + inset, self.h / 2 - inset), r, 6)
        P = [np.array(p) for p in P]
        for a, b in zip(P, P[1:] + P[:1]):
            if gap and max(a[1], b[1]) < -self.h / 2 + inset + 1e-5:
                x0, x1 = sorted((a[0], b[0]))
                for u0, u1 in ((x0, min(x1, gap[0])), (max(x0, gap[1]), x1)):
                    if u1 > u0:
                        self.line([(u0, a[1]), (u1, a[1])], t)
            else:
                self.line([a, b], t)

    def text(self, body, u, v, size, align="l", bold=False, maxw=None, wide=1.0):
        """One line; size = height of a capital, v = its foot. Returns the width."""
        V, F = text_mesh(body, bold)
        x0, x1 = min(p[0] for p in V), max(p[0] for p in V)
        k = size / .716
        s = k * wide
        if maxw and (x1 - x0) * s > maxw:
            s = maxw / (x1 - x0)
        w = (x1 - x0) * s
        o = u - x0 * s - {"l": 0, "c": w / 2, "r": w}[align]
        q = [self.bm.verts.new(self.at(o + p[0] * s, v + p[1] * k, self.top)) for p in V]
        for t in F:
            try:
                self.bm.faces.new([q[i] for i in t])
            except ValueError:
                pass
        return w

    def done(self, out):
        if not self.bm.faces:
            return
        bmesh.ops.recalc_face_normals(self.bm, faces=self.bm.faces)
        for f in self.bm.faces:
            f.normal_update()
            if f.normal.dot(out) < 0:
                f.normal_flip()
        _flat(self.name + "_print", self.bm, self.ink, self.asm)


def panel_at(top, yc, xc):
    """Reader stands behind the car: u = y, up = to the front. top(x, y) - the finished sheet with its fields: the bare plane left the labels half under the paint."""
    return lambda u, v, h: (xc - v * .93, yc + u, float(top(xc - v * .93, yc + u)) + .0001 + h)


OUT = (.35, 0, .94)


def lock_labels(a, top):
    """Four stickers on the lock panel, left to right from behind: tyres, oil level, valve clearance, firing order; the first two fields left of the tyres are empty
    [F BaT-162 nos. 213, 214; BaT-165 nos. 269-276]. The oil sticker carries its instruction in our own short wording, the figures are the factory's."""
    out = np.array(OUT)
    # tyres 911 006 512 13: cream, 74 x 44
    s = Sticker("lock_label0", panel_at(top, -.1335, 3.1405), .0740, .0440, .0040, "label_cream", a, OUT)
    s.border(.0016, .0028, .0004, gap=(.0060, .0330))
    s.text("911.006.512.13", .0065, -.0211, .0016, wide=.95)
    y = .0136
    for lab, val in (("Tire front", "205/55 VR 16"), ("rear", "225/50 VR 16")):
        s.text(lab, -.0080 if lab == "rear" else -.0325, y, .0031, "r" if lab == "rear" else "l")
        s.text(val, .0325, y, .0033, "r", bold=True)
        y -= .0058
    s.line([(-.0325, .0062), (.0325, .0062)], .0002)
    s.text("Veh. cap. w.  lbs.", -.0325, .0010, .0026)
    s.text("662", .0325, .0010, .0028, "r", bold=True)
    s.text("Cold infl. press. all", -.0325, -.0044, .0026)
    s.text("front 29   rear 34  psi", .0325, -.0092, .0028, "r", bold=True)
    s.text("Designated seat pos. 4;  2 front, 2 rear", -.0325, -.0150, .0024, maxw=.064)
    s.done(out)
    # oil level 930 006 504 02: gold, three languages between thin lines
    s = Sticker("lock_label1", panel_at(top, .1165, 3.1405), .0730, .0415, .0040, "label_gold", a, OUT)
    s.border(.0014, .0028, .0003, gap=(.0080, .0320))
    s.text("930.006.504.02", .0090, -.0200, .0015, wide=.95)
    rows = (("Ölstand: Motor warm 90 °C, Leerlauf.", "Differenz max. – min. am Ölmeßstab:", "1,75 ltr."),
            ("Oil level: engine warm 194 °F, idling.", "Upper to lower mark on dipstick:", "1,75 ltrs."),
            ("Niveau d'huile: moteur chaud 90 °C, ralenti.", "Repère max. à min. sur la jauge:", "1,75 ltrs."))
    for i, (p, q, z) in enumerate(rows):
        v = .0148 - i * .0122
        s.text(p, -.0325, v, .0020, maxw=.0640)
        s.text(q, -.0325, v - .0035, .0020, maxw=.0640)
        s.text(z, -.0325, v - .0070, .0020, bold=True)
        if i:
            s.line([(-.0325, v + .0032), (.0325, v + .0032)], .0002)
    s.done(out)
    # valve clearance 901 006 503 00: light gold, drawing of the two valves on the left
    s = Sticker("lock_label2", panel_at(top, .2167, 3.1405), .0756, .0380, .0040, "label_pale", a, OUT)
    s.border(.0014, .0028, .0003, gap=(.0080, .0330))
    s.text("901.006.503.00", .0090, -.0182, .0015, wide=.95)
    for v in (.0118, -.0128):
        s.text("0,1mm (0,004\")", .0180, v, .0029, "c", bold=True)
    for v, t in ((.0045, "Ventilspiel kalt"), (-.0007, "valve clearance cold"), (-.0059, "jeu des soupapes à froid")):
        s.text(t, .0180, v, .0024, "c", maxw=.0330)
    for k in (1, -1):                                                       # valve, rocker, half of the cam's drawing; mirrored for the exhaust
        c, d = np.array([-.0300, k * .0030]), np.array([.62, k * .78])
        n = np.array([-d[1], d[0]])
        s.line([c + n * .0040, c - n * .0040], .0005)
        s.line([c, c + d * .0125], .0004)
        for q in (.0062, .0076, .0090):
            s.line([c + d * q + n * .0022, c + d * (q + .0007) - n * .0022], .0003)
        tip = c + d * .0125
        pv = np.array([-.0148, k * .0098])
        s.circle(*pv, .0015, .0003, 16)
        s.line([tip + (0, k * .0006), (pv[0] - .0010, k * .0125), (pv[0] + .0024, k * .0098), (-.0112, k * .0052)], .0005)
        s.line([(pv[0] + .0040, k * .0128), (.0035, k * .0128)], .0002)
        s.line([(pv[0] + .0062, k * .0135), (pv[0] + .0040, k * .0128), (pv[0] + .0062, k * .0121)], .0002)
    s.circle(-.0128, 0, .0036, .0004, 24)
    s.circle(-.0128, 0, .0012, .0003, 14)
    for q in np.linspace(-.0024, .0024, 5):                                  # hatched section of the cam
        w = math.sqrt(.0034 ** 2 - q * q)
        s.line([(-.0128 + q - w * .5, q * .4 - w * .7), (-.0128 + q + w * .5, q * .4 + w * .7)], .00015)
    s.done(out)
    # firing order 930 006 509 00: silver, smaller
    s = Sticker("lock_label3", panel_at(top, .3139, 3.1390), .0565, .0285, .0032, "label_silver", a, OUT)
    s.border(.0013, .0022, .0003, gap=(.0040, .0240))
    s.text("930.006.509.00", .0050, -.0137, .0013, wide=.95)
    for v, t in ((.0082, "Zündfolge"), (.0044, "firing order"), (.0006, "ordre d'allumage")):
        s.text(t, .0130, v, .0021, "c")
    s.text("1-6-2-4-3-5", .0130, -.0070, .0036, "c", bold=True)
    s.line(lib.rect2d(-.0230, -.0060, -.0050, .0050), .0003, closed=True)            # engine from above: cylinders, fan housing, distributor
    for i, (p, q) in enumerate(zip("321", "654")):
        s.text(p, -.0200 + i * .0055, .0015, .0022, "c", bold=True)
        s.text(q, -.0200 + i * .0055, -.0037, .0022, "c", bold=True)
    s.line([(-.0230, 0), (-.0060, 0)], .0002)
    s.circle(-.0145, .0084, .0024, .0003, 20)
    s.line([(-.0145, .0084), (-.0128, .0095)], .0003)
    s.line([(-.0190, -.0082), (-.0100, -.0082)], .0003)
    s.line([(-.0118, -.0073), (-.0100, -.0082), (-.0118, -.0091)], .0003)
    s.done(out)


def tank_label(a, z):
    """Note on the folding spare tyre 911 701 137 01: yellow foil on the tank, 102 x 54, its long side across the car; the reader stands at the nose, the speed ring lies towards
    the fuel sender [F BaT-165 nos. 420-422; on BaT-162 no. 223 the same foil sits further to the right]. z(x, y) - top of the tank."""
    from .fuel_tank import LABEL
    (x, y), w, h = LABEL, .1020, .0540
    at = lambda u, v, q: (x + v, y - u, float(z(np.array(x + v), np.array(y - u))) + q)                       # noqa: E731
    s = Sticker("tank_label", at, w, h, .0040, "foil_gold", a, (0, 0, 1))
    s.border(.0014, .0030, .0008)
    s.text("FALTRAD – PNEUMATICO PIEGHEVOLE", -.0470, .0195, .0031, bold=True, maxw=.0880)
    s.text("COLLAPSIBLE TIRE – PNEU PLIANT", -.0470, .0138, .0031, bold=True, maxw=.0880)
    for i, t in enumerate(("Zulässige Höchstgeschwindigkeit", "Admissible top speed", "Vitesse max. admissible", "Velocità mass. ammissibile")):
        s.text(t, -.0350, .0072 - i * .0042, .0023, maxw=.0430)
    s.circle(.0355, .0036, .0082, .0022, 40)
    s.text("80", .0355, .0024, .0046, "c", bold=True)
    s.text("km/h", .0355, -.0012, .0022, "c")
    s.text("50 mph", .0230, .0004, .0036, "r", bold=True, maxw=.0130)
    for i, t in enumerate(("Luftdruck – Tire pressure –", "Pression de gonflage –", "Pressione di gonfiaggio")):
        s.text(t, -.0350, -.0120 - i * .0042, .0023, maxw=.0400)
    s.text("2,2 bar – 32 psi", .0440, -.0182, .0034, "r", bold=True, maxw=.0330)
    s.text("!", -.0420, -.0190, .0180, "c", bold=True)
    s.done(np.array([0, 0, 1.0]))


def paint_plate():
    """Paint code 911 701 127 00 with its four rivets 900 093 001 02, on the inner wall of the right front wing under the bolt row: a plate 32 x 28, black between bright
    lines, the code stamped into the upper of two bright bars [F BaT-165 no. 423: car with one owner; size from the pitch of the wing's bolts]. The code is that of our car,
    from its paper label [F BaT-162 no. 225]."""
    a = lib.Asm("paint_plate", "Paint code plate", "body", info={"Colour code": "027", "Fixed with": "4 rivets"}, out=(0, -1, .2))
    o, t = np.array([-.4140, .4880, .6440]), math.radians(3)
    ex, ez = np.array([math.cos(t), 0, math.sin(t)]), np.array([-math.sin(t), 0, math.cos(t)])
    at = lambda u, v, h: tuple(o + ex * u + ez * v - np.array([0, h, 0]))                                         # noqa: E731
    w, h, k = .0320, .0280, .0007
    T.pl("paint_plate", lib.rect2d(-w / 2, w / 2, -h / 2, h / 2), tuple(o), tuple(ex), tuple(ez), .0001, k, n=(0, -1, 0), r=.0014, mat="alu", asm=a, bevel=.0001)
    up = lambda u, v, q: at(u, v, k - .0002 + q)                                                                   # noqa: E731
    s = Sticker("paint_plate_field", up, w - .0014, h - .0014, .0010, "black_paint", a, (0, -1, 0), ink="alu", thick=.0002)
    s.text("MADE IN", 0, .0088, .0021, "c", bold=True)
    s.text("WESTERN GERMANY", 0, .0052, .0025, "c", bold=True, maxw=.0225)
    s.line([(-.0150, .0033), (.0150, .0033)], .0004)
    s.text("KUNSTHARZLACK", 0, -.0012, .0025, "c", bold=True, maxw=.0225)
    for v in (-.0052, -.0097):
        s.face([(-.0118, v - .0019), (.0118, v - .0019), (.0118, v + .0019), (-.0118, v + .0019)])
    s.done(np.array([0, -1.0, 0]))
    c = Sticker("paint_plate_code", lambda u, v, q: up(u, v, q + .0001), w, h, .001, None, a, (0, -1, 0), ink="steel_dark", thick=.0002)
    c.text("027 – 8 – 2", 0, -.0063, .0023, "c", wide=1.1)
    c.done(np.array([0, -1.0, 0]))
    for i, (u, v) in enumerate(((-1, -1), (1, -1), (1, 1), (-1, 1))):
        lib.lathe(f"paint_plate_rivet{i}", [(0, -.0030), (.0010, -.0030), (.0010, 0), (.0016, 0), (.0015, .0004), (.0009, .0008), (0, .0009)], origin=at(u * .0141, v * .0121, k), axis=(0, -1, 0),
                  seg=20, mat="brass", asm=a)


def vin_patch(a):
    """Black field with the chassis number on the cross member behind the tank, right of the middle, about 100 x 30 [F BaT-162 no. 225, BaT-165 no. 420]; the number is left out."""
    at = lambda u, v, h: (.0320 - v, .2100 + u, .4373 + (.0120 - v) * .2230 + .0002 + h)                         # noqa: E731
    Sticker("vin_patch", at, .0950, .0270, .0020, "film_black", a, (-.2, 0, 1)).done(np.array([0, 0, 1.0]))
