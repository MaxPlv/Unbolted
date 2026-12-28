"""Porsche 911 SC (1983, USA): the five instruments, catalogue sections 906-00 and 906-05.

From the left: fuel and oil level, oil temperature and pressure, rev counter, speedometer (mph outside, km/h inside), clock.
Faces measured on the close-ups of BaT-165 (factory state), photos no. 179-185: every figure, mark and symbol stands where it was read
on the photo, in parts of the radius of the scale. Angles run clockwise from twelve o'clock, as the driver reads them.
"""
import math
import os
import bpy
import bmesh
import numpy as np
from mathutils import Vector
from carkit import lib, mats
from carkit.lib import Asm
from . import spec as C
from . import kit as T

_t = math.radians(C.GAUGE_TILT)
EY = Vector((0, 1, 0))                                       # to the driver's right
EZ = Vector((-math.sin(_t), 0, math.cos(_t)))                # up on the face
EN = Vector((math.cos(_t), 0, math.sin(_t)))                 # towards the driver
# place across the car and diameter: photos of BaT-165 and BaT-162 solved together, +-3 mm [F]. The outer pair sits in bores of 80
# (rubber rings 911 641 901 00 = 80, 911 641 902 00 = 100 [P]), its bezels are 87 across [F]
DROP = .000268                                               # the outer pair stands 7.5, the inner one 4 below the rev counter [F]
ROW = {"fuel": (-.2250, 87), "oil": (-.1200, 100), "tacho": (0, 115), "speedo": (.1180, 100), "clock": (.2250, 87)}
BORE = {"fuel": .0400, "clock": .0400}                       # where the bore is smaller than the bezel
SMALL = 1.117                                                # fuel gauge and clock: their dials were read with a scale of 31.6, it is 35.3 [F]


def bore(key):
    return BORE.get(key, ROW[key][1] / 2000)


_FONTS = {}
_TEXT = {}


CAP = {"num": .708}                                          # height of a capital in the unit of the font


def font(bold=False):
    """Grotesque like the one on the instruments; "num" is the rounder one of their figures. Blender's own font has a one that reads as an I."""
    if bold not in _FONTS:
        n = {"num": "Avenir Next.ttc", True: "Arial Bold.ttf", False: "Arial.ttf"}[bold]
        _FONTS[bold] = next((bpy.data.fonts.load(d + n, check_existing=True) for d in ("/System/Library/Fonts/", "/System/Library/Fonts/Supplemental/", "/Library/Fonts/") if os.path.exists(d + n)), None)
    return _FONTS[bold]


def text_mesh(body, bold=False):
    """Flat letters: vertices (height of a capital = .716) and faces."""
    if (body, bold) not in _TEXT:
        cu = bpy.data.curves.new("gauge_text", "FONT")
        cu.body, cu.size, cu.align_x, cu.resolution_u = body, 1.0, "CENTER", 4
        if font(bold):
            cu.font = font(bold)
        ob = bpy.data.objects.new("gauge_text", cu)
        bpy.context.scene.collection.objects.link(ob)
        dg = bpy.context.evaluated_depsgraph_get()
        dg.update()
        me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
        _TEXT[body, bold] = [tuple(v.co) for v in me.vertices], [tuple(q.vertices) for q in me.polygons]
        bpy.data.objects.remove(ob)
        bpy.data.curves.remove(cu)
        bpy.data.meshes.remove(me)
    return _TEXT[body, bold]


def centre(key):
    y, d = ROW[key]
    return Vector(C.P_GAUGES) + EY * y - EZ * ((115 - d) * DROP)


class Ink:
    """Flat printing on a face: polygons collected per colour, laid a hair above the plane."""

    def __init__(self, O, n0, k=1.0):
        self.O, self.n0, self.k, self.q = O, n0, k, {}

    def poly(self, pts, mat="gauge_white", lift=0):
        self.q.setdefault((mat, lift), []).append([tuple(p) for p in pts])

    def tick(self, a, r0, r1, w, mat="gauge_white", lift=0):
        s, c = math.sin(math.radians(a)), math.cos(math.radians(a))
        self.poly([(s * r + c * k * w / 2, c * r - s * k * w / 2) for r, k in ((r0, -1), (r1, -1), (r1, 1), (r0, 1))], mat, lift)

    def band(self, a0, a1, r0, r1, mat="gauge_white", lift=0):
        n = max(2, int(abs(a1 - a0) / 4) + 1)
        A = np.radians(np.linspace(a0, a1, n))
        for u, v in zip(A[:-1], A[1:]):
            self.poly([(math.sin(x) * r, math.cos(x) * r) for x, r in ((u, r0), (u, r1), (v, r1), (v, r0))], mat, lift)

    def disc(self, x, y, r, mat, lift=0, n=28):
        self.poly([(x + r * math.cos(k * 2 * math.pi / n), y + r * math.sin(k * 2 * math.pi / n)) for k in range(n)], mat, lift)

    def line(self, P, w, mat="gauge_white", lift=0, close=False):
        """Stroke of the width w with round joints."""
        P = [tuple(p) for p in P]
        for (x0, y0), (x1, y1) in zip(P, P[1:] + (P[:1] if close else [])):
            d = math.hypot(x1 - x0, y1 - y0) or 1
            a, b = -(y1 - y0) / d * w / 2, (x1 - x0) / d * w / 2
            self.poly([(x0 - a, y0 - b), (x1 - a, y1 - b), (x1 + a, y1 + b), (x0 + a, y0 + b)], mat, lift)
        for x, y in P if close else P[1:-1]:
            self.disc(x, y, w / 2, mat, lift, 10)

    def text(self, s, x, y, size, mat="gauge_white", turn=0.0, lift=0, bold=False, wide=1.0):
        """Centred on (x, y); size = height of a capital letter."""
        V, F = text_mesh(s, bold)
        k = size / CAP.get(bold, .716)
        cy = CAP.get(bold, .716) / 2
        c, sn = math.cos(math.radians(turn)), math.sin(math.radians(turn))
        for f in F:
            q = [(V[i][0] * k * wide, (V[i][1] - cy) * k) for i in f]
            self.poly([(x + u * c - v * sn, y + u * sn + v * c) for u, v in q], mat, lift)

    def make(self, name, asm):
        for (mat, lift), polys in self.q.items():
            bm = bmesh.new()
            for p in polys:
                vs = [bm.verts.new(self.O + EY * u * self.k + EZ * v * self.k + EN * (self.n0 + .00012 + .00010 * lift)) for u, v in p]
                try:
                    f = bm.faces.new(vs)
                    f.normal_update()
                    if f.normal.dot(EN) < 0:
                        f.normal_flip()
                except ValueError:
                    pass
            me = bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-7)
            del me
            _flat(f"{name}_{mat}_{lift}", bm, mat, asm)


def _flat(name, bm, mat, asm):
    """Mesh without lib's outward test: a sheet of ink has no inside."""
    from carkit import mats
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    me.materials.append(mats.get(mat))
    ob = bpy.data.objects.new(name, me)
    asm.add(ob)
    return ob


# planes along the axis, from the front of the panel: the face stands deep behind the glass, a black cone runs from it to the bezel
GLASS, FACE, GROUND = .0008, -.0090, -.0104


def case(key, label, info, depth=.0480, windows=None):
    """Housing, black bezel, cone, face, glass and the rubber ring. Returns assembly, centre, visible radius of the face."""
    a = Asm(f"gauge_{key}", label, "interior", info=info, out=tuple(EN))
    O, R, B = centre(key), ROW[key][1] / 2000, bore(key)
    ax = tuple(EN)
    F_, h = min(R - .0056, B - .0042), (.0008 if B < R else 0)              # visible radius of the face; a bezel wider than the bore lies on the cover
    H = lib.lathe(f"{key}_housing", [(0, -depth), (B - .0070, -depth), (B - .0040, -depth + .0030), (B - .0040, -.0058), (B - .0010, -.0002 + h)] + ([(R - .0010, h)] if h else []) + [(R - .0014, .0002 + h) if h else (R - .0014, -.0002)] + ([(B - .0014, .0002 + h)] if h else [])
              + [(B - .0043, -.0062), (B - .0043, -.0118), (0, -.0118)],
              origin=tuple(O), axis=ax, seg=72, mat="zinc", asm=a, bevel=0)
    H.data.materials.append(mats.get("bezel_matt"))                         # its front, seen through the glass, is painted black [F no. 179-185]
    for q in H.data.polygons:
        q.material_index = int((q.center - O).dot(EN) > -.0125)
    # bezel: narrow glossy edge, inside it the cone down to the face; ring outside it matt [F no. 181-183]
    lib.lathe(f"{key}_bezel", [(R - .0008, -.0004 + h), (R + .0005, -.0004 + h), (R + .0005, .0030), (R - .0001, .0038), (R - .0010, .0038), (R - .0016, .0030), (R - .0018, .0022), (R - .0010, .0021)], origin=tuple(O), axis=ax, seg=96,
              closed=True, mat="bezel_black", asm=a, bevel=0, smooth=40)
    lib.lathe(f"{key}_cone", [(R - .0018, .0006), (R - .0030, -.0030), (R - .0034, -.0034), (F_ + .0004, -.0084), (F_, FACE + .0001), (F_ + (.0002 if h else .0005), FACE + .0001), (R - .0030, -.0034 + h), (R - .0014, .0006)], origin=tuple(O), axis=ax, seg=96,
              closed=True, mat="bezel_matt", asm=a, bevel=0, smooth=30)
    f = lib.cyl(f"{key}_face", tuple(O + EN * (FACE - .0010)), tuple(O + EN * FACE), F_ + (.0002 if h else .0006), seg=96, mat="gauge_face", asm=a)
    if windows:                                              # double instrument: two curved windows, the scales lie on the ground behind them
        r0, half = windows
        cut = []
        for s in (-1, 1):
            A = [math.radians(s * x) for x in np.linspace(90 - half, 90 + half, 25)]
            q = [(math.sin(x) * r0, math.cos(x) * r0) for x in A] + [(math.sin(x) * (F_ + .0026), math.cos(x) * (F_ + .0026)) for x in A[::-1]]
            cut.append(T.pl(f"{key}_w{s}", lib.fillet2d(q, .0014), O, EY, EZ, -.02, .02, n=EN))
        T.safe_cut(f, cut)
        lib.cyl(f"{key}_ground", tuple(O + EN * (GROUND - .0008)), tuple(O + EN * GROUND), F_ + (.0002 if h else .0006), seg=72, mat="gauge_face", asm=a)
    lib.cyl(f"{key}_glass", tuple(O + EN * GLASS), tuple(O + EN * (GLASS + .0012)), R - .0012, seg=96, mat="glass", asm=a)
    # rubber ring that holds the instrument in its bore: five ribs, its lip lies round the bezel
    pr = [(B - .0039, -.0320), (B - .0039, -.0060)]
    for k in range(5):
        z = -.0062 - k * .0052
        pr += [(B - .0012, z), (B - .0004, z - .0014), (B - .0012, z - .0028), (B - .0026, z - .0040)]
    lib.lathe(f"{key}_ring", pr, origin=tuple(O), axis=ax, seg=72, closed=True, mat="rubber", asm=a)
    lib.lathe(f"{key}_lip", [(R + .0005, -.0009 + h * 1.2), (R + .0014, -.0009 + h * 1.2), (R + .0015, .0004), (R + .0011, .0020), (R + .0005, .0026)], origin=tuple(O), axis=ax, seg=96, closed=True, mat="rubber", asm=a, smooth=60)
    # holders of the lamps with their rubber cones [K 906-00/11, 902-00/28] and the flat terminals between them
    for k, (u, v) in enumerate(((-.45, .45), (.45, .45), (0, -.50))):
        p = O + EY * u * B + EZ * v * B - EN * depth
        lib.lathe(f"{key}_socket{k}", [(0, -.0005), (.0052, -.0005), (.0052, .0060), (.0062, .0066), (.0062, .0086), (.0050, .0098), (.0034, .0126), (0, .0126)], origin=tuple(p), axis=tuple(-EN), seg=24, mat="rubber", asm=a)
    for k, (u, v) in enumerate(((-.19, -.06), (.19, -.06), (0, .16))):
        p = O + EY * u * B + EZ * v * B - EN * depth
        T.pl(f"{key}_pin{k}", [(-.0095, -.0032), (-.0088, -.0032 + .0000), (.0010, -.0032), (.0010, .0032), (-.0088, .0032), (-.0095, .0024), (-.0095, -.0024)][2:] + [(-.0088, -.0032)], p, EN, EY, -.0004, .0004, mat="brass", asm=a, bevel=0)
    return a, O, F_


def needle(a, name, O, ang, r, tail=.0080, w=.0024, tip=.0014, hub=.0058, mat="gauge_needle", n=FACE + .0016, hub_mat="gauge_hub", at=(0, 0)):
    """Bar of one width with a ridge along it, square tail, short point; it turns on a flat dark disc."""
    s, c = math.sin(math.radians(ang)), math.cos(math.radians(ang))
    O = O + EY * at[0] + EZ * at[1]
    P = lambda t, k, h: tuple(O + EY * (s * t + c * k) + EZ * (c * t - s * k) + EN * (n + h))                            # noqa: E731
    lib.loft(name, [[P(t, -b, 0), P(t, b, 0), P(t, b, .0003), P(t, 0, .0006), P(t, -b, .0003)] for t, b in ((-tail, w / 2), (r - tip, w / 2), (r, w * .07))], mat=mat, asm=a)
    if hub:
        lib.lathe(f"{name}_hub", [(0, -.0010), (hub, -.0010), (hub, -.0004), (hub - .0002, -.0002), (0, -.0002)], origin=tuple(O + EN * n), axis=tuple(EN), seg=40, mat=hub_mat, asm=a)


def screws(a, key, O, xs, r):
    """Two small slotted screws of the face, left and right of the hub."""
    for i, x in enumerate(xs):
        p = O + EY * x + EN * FACE
        ob = lib.lathe(f"{key}_face_screw{i}", [(0, -.0004), (r, -.0004), (r, .0002), (r * .7, .0006), (0, .0007)], origin=tuple(p), axis=tuple(EN), seg=20, mat="bezel_black", asm=a, smooth=50)
        d, e = EY * math.cos(.9 + i) + EZ * math.sin(.9 + i), EY * -math.sin(.9 + i) + EZ * math.cos(.9 + i)
        T.safe_cut(ob, [T.pl("fs", [(-r * 1.2, -.00022), (r * 1.2, -.00022), (r * 1.2, .00022), (-r * 1.2, .00022)], p, d, e, .0003, .002, n=EN)])


def arc(cx, cy, r, a0, a1, n=12):
    """Points of an arc, mathematical angles."""
    return [(cx + r * math.cos(x), cy + r * math.sin(x)) for x in np.radians(np.linspace(a0, a1, n))]


def oil_can(k, x, y, w, lift=2, mat="gauge_white"):
    """Outline of an oil can with its spout to the right and a drop, w wide [F no. 180]."""
    u = w / 48
    q = lambda P: [(x + a * u, y + b * u) for a, b in P]                                                           # noqa: E731
    k.line(q([(-14, 5), (6, 5), (17, 11), (22, 9), (8, -9), (-14, -9)]), 2.4 * u, mat, lift, close=True)
    k.line(q([(-14, 3), (-22, 7), (-23, 1), (-14, -3)]), 2.2 * u, mat, lift)
    k.line(q([(-5, 5), (-5, 10)]), 2.4 * u, mat, lift)
    k.line(q([(-9, 11), (-1, 11)]), 2.6 * u, mat, lift)
    k.poly(q([(22, 4), (20.4, -1), (22, -3), (23.6, -1)]), mat, lift)


def fuel():
    # scales read on photo no. 179, 1 px = .159 mm; the needles turn on axes of their own beside the middle
    a, O, r = case("fuel", "Fuel and oil level gauge", "Fuel level on the left, oil level on the right", windows=(.0183 * SMALL, 44))
    g, k = Ink(O, GROUND, SMALL), Ink(O, FACE, SMALL)
    for i, (x, y) in enumerate(((-.0267, .0152), (-.0293, .0084), (-.0303, .0006), (-.0296, -.0066), (-.0283, -.0092))):
        big = i in (0, 2, 4)
        t = math.degrees(math.atan2(x + .0155, y))
        c = Vector((x, y)) - Vector((-.0155, 0))
        c = c / c.length
        l, w = (.0010, .0017) if big else (.0007, .0009)
        k_ = [(x + c.x * u * l - c.y * v * w / 2, y + c.y * u * l + c.x * v * w / 2) for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        g.poly(k_)
    g.text("4/4", -.0221, .0122, .0034, turn=-24, bold="num")
    g.text("2/4", -.0249, .0020, .0034, turn=-11, bold="num")
    x, y = -.0240, -.0068                                    # pump: body with a window, hose over its right side
    g.poly([(x - .0021, y - .0030), (x + .0010, y - .0030), (x + .0010, y + .0029), (x - .0021, y + .0029)])
    g.poly([(x - .0014, y + .0006), (x + .0003, y + .0006), (x + .0003, y + .0021), (x - .0014, y + .0021)], "gauge_face", 1)
    g.line([(x + .0010, y - .0003), (x + .0017, y - .0003), (x + .0017, y - .0022), (x + .0025, y - .0022), (x + .0025, y + .0014), (x + .0015, y + .0027)], .00045)
    # oil: thin arc between a white square and a red block
    g.band(68, 111, .0276, .0285)
    g.band(65, 69.5, .0268, .0293)
    g.band(110, 119, .0268, .0293, "gauge_red", 1)
    g.make("fuel_scale", a)
    k.text("TANK", -.0113, 0, .0032, bold=True)
    k.text("OIL", .0133, 0, .0032, bold=True)
    k.text("VDO", 0, -.0118, .0016, bold=True, wide=1.6)
    # sticker for the American market [F no. 179]: 30 x 12, thin rounded outline
    w, h, y0 = .0139, .0055, -.0246
    for m, e, up in (("print_grey", 0, 0), ("gauge_face", .00022, 1)):
        k.poly([(sx * (w - .0016) + (.0016 - e) * math.cos(t), y0 + sy * (h - .0016) + (.0016 - e) * math.sin(t)) for sx, sy, t0 in ((1, 1, 0), (-1, 1, 90), (-1, -1, 180), (1, -1, 270)) for t in np.radians(np.linspace(t0, t0 + 90, 6))], m, up)
    k.text("UNLEADED", 0, y0 + .0026, .0037, lift=2, bold=True, wide=1.02)
    k.text("FUEL ONLY", 0, y0 - .0026, .0037, lift=2, bold=True, wide=1.02)
    k.make("fuel", a)
    needle(a, "fuel_needle", O, 213, .0160 * SMALL, tail=0, w=.0021, tip=.0010, hub=0, n=GROUND + .0003, at=(-.0160 * SMALL, 0))
    needle(a, "oil_level_needle", O, 152, .0180 * SMALL, tail=0, w=.0021, tip=.0010, hub=0, n=GROUND + .0003, at=(.0140 * SMALL, 0))


def oil():
    # photo no. 180, 1 px = .170 mm
    a, O, r = case("oil", "Oil temperature and pressure gauge", "Oil temperature on the left, oil pressure in bar on the right", windows=(.0268, 46))
    g, k = Ink(O, GROUND), Ink(O, FACE)
    # temperature: red block on top, two marks, white block at the foot
    X = lambda t, q: (-.0165 - math.cos(math.radians(t)) * q, math.sin(math.radians(t)) * q)                        # noqa: E731
    for t0, t1, q0, q1, m in ((36, 58, .0215, .0249, "gauge_red"), (13.5, 18, .0190, .0219, "gauge_white"), (-18, -13.5, .0190, .0219, "gauge_white"), (-54, -41, .0215, .0249, "gauge_white")):
        g.poly([X(t, q0) for t in np.linspace(t0, t1, 6)] + [X(t, q1) for t in np.linspace(t1, t0, 6)], m)
    # pressure 0 ... 5 bar: figures inside, short blocks at the rim
    for i, (x, y, u, v) in enumerate(((.0300, -.0168, .0347, -.0186), (.0331, -.0110, .0378, -.0115), (.0349, -.0045, .0395, -.0040), (.0352, .0023, .0395, .0042), (.0332, .0092, .0380, .0117), (.0305, .0154, .0359, .0174))):
        g.text(str(i), x, y, .0036, bold="num")
        c = Vector((u - .0185, v * 1.0))
        c = c / c.length
        g.poly([(u + c.x * s * .0014 - c.y * t * .0008, v + c.y * s * .0014 + c.x * t * .0008) for s, t in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    oil_can(g, .0285, -.0231, .0078, 0)
    g.make("oil_scale", a)
    k.text("TEMP", -.0186, 0, .0030, bold=True)
    k.text("OIL", 0, 0, .0030, bold=True)
    k.text("DRUCK", .0188, .0022, .0030, bold=True)
    k.text("PRESS", .0188, -.0022, .0030, bold=True)
    k.text("VDO", 0, -.0408, .0019, bold=True, wide=1.7)
    # two warning lamps, not lit: oil can on top, battery at the bottom
    for y in (.0161, -.0161):
        k.disc(0, y, .0050, "gauge_lamp", n=40)
    oil_can(k, -.0002, .0157, .0074, 1)
    y = -.0163
    k.line([(-.0033, y - .0019), (.0033, y - .0019), (.0033, y + .0016), (-.0033, y + .0016)], .00042, lift=1, close=True)
    for s in (-1, 1):
        k.poly([(s * .0021 - .0007, y + .0016), (s * .0021 + .0007, y + .0016), (s * .0021 + .0007, y + .0025), (s * .0021 - .0007, y + .0025)], lift=1)
        k.line([(s * .0017 - .0007, y - .0001), (s * .0017 + .0007, y - .0001)], .00042, lift=1)
    k.line([(.0017, y - .0008), (.0017, y + .0006)], .00042, lift=1)
    k.make("oil", a)
    needle(a, "temp_needle", O, 215, .0218, tail=0, w=.0022, tip=.0012, hub=0, n=GROUND + .0003, at=(-.0175, 0))
    needle(a, "press_needle", O, 156, .0205, tail=0, w=.0022, tip=.0012, hub=0, n=GROUND + .0003, at=(.0185, 0))


def tacho():
    # photo no. 183, radius of the scale 403 px
    a, O, r = case("tacho", "Rev counter", "Up to 7,000 rpm, red from 6,300")
    k, t = Ink(O, FACE), .0508
    A = lambda n: -93.3 + (n - 1) * 36.0                     # the rest mark stands nearer: 0 at -124.5                  # noqa: E731
    k.tick(-124.5, t * .815, t, .0023)
    for i in range(2, 36):
        big = i % 5 == 0
        k.tick(A(i / 5), t * (.815 if big else .866), t, .0023 if big else .0011)
    at = lambda q, s: (math.sin(math.radians(q)) * s * t, math.cos(math.radians(q)) * s * t)                     # noqa: E731
    k.poly([at(q, .613) for q in np.linspace(96.8, 124.4, 9)] + [at(q, .812) for q in np.linspace(124.4, 96.8, 9)], "gauge_red")
    for n, q, s in ((1, -94.7, .722), (2, -55.6, .71), (3, -22.5, .724), (4, 17.2, .724), (5, 50.4, .712), (6, 85.2, .72), (7, 123.4, .735)):
        x, y = at(q, s)
        if n == 7:
            for u in np.linspace(0, 2 * math.pi, 9)[:-1]:    # thin dark edge where the figure stands on the red
                k.text("7", x + .00035 * math.cos(u), y + .00035 * math.sin(u), .0068, "gauge_face", lift=1, bold="num")
        k.text(str(n), x, y, .0068, lift=2, bold="num")
    k.text("1/min", .0006, -t * .467, .0029, bold="num", wide=1.12)
    k.text("x1000", .0006, -t * .558, .0029, bold="num", wide=1.08)
    # tell-tales, not lit: arrows of the turn signals, lamp and symbol of the high beam
    for s in (-1, 1):
        x, y = s * .459 * t, .648 * t
        k.poly([(x + s * u, y + v) for u, v in ((.0039, 0), (.0001, .0036), (.0001, .0018), (-.0039, .0018), (-.0039, -.0018), (.0001, -.0018), (.0001, -.0036))], "gauge_arrow")
    x, y = -.0004, .697 * t
    k.disc(x, y, .0027, "bezel_black", n=36)
    k.disc(x, y - .0002, .0023, "gauge_hub", 1, n=36)
    y = .571 * t
    k.line([(x + .0004, y - .0020), (x + .0004, y + .0020)] + [(x + .0004 + .0027 * math.sin(q) ** .9, y + .0020 * math.cos(q)) for q in np.linspace(.15, math.pi - .15, 12)], .00042, close=True)
    for j in range(5):
        v = -.0019 + j * .00095
        k.line([(x - .0029 + .0002 * abs(j - 2), y + v * 1.05), (x - .0004, y + v)], .00036)
    k.make("tacho", a)
    screws(a, "tacho", O, (-.27 * t, .27 * t), .0018)
    needle(a, "tacho_needle", O, -124.5, .0452, tail=.0078, w=.0026)


def speedo():
    # photo no. 181, radius of the scale 322 px on the enlargement
    a, O, r = case("speedo", "Speedometer", "Miles per hour outside, km/h inside", depth=.0480)
    k, t = Ink(O, FACE), .0422
    A = lambda v: (v - 90) * 1.5                             # mph: 90 on top, the first block is 10       # noqa: E731
    at = lambda q, s: (math.sin(math.radians(q)) * s, math.cos(math.radians(q)) * s)                     # noqa: E731
    for v in range(10, 171, 10):
        k.tick(A(v), t * .953, t, .0014)
    for v, q, s in ((20, -108.6, .852), (40, -76.5, .865), (60, -45.6, .865), (80, -15.7, .888)):
        for m in (-1, 1):
            x, y = at(m * q, s * t)
            k.text(str(v if m > 0 else 180 - v), x, y, .0047, bold="num")
    c = .7125 * t                                            # circle of the km/h, its marks inside
    k.band(0, 360, c - .0003, c + .0003)
    for v in range(20, 270, 10):
        q = A(v / 1.609344)
        k.tick(q, c - .0016, c, .0007)
        if v % 20 == 0:
            x, y = at(q, t * (.617 - .058 * abs(math.sin(math.radians(q)))))
            k.text(str(v), x, y, .0022, bold="num")
    k.text("MILES", 0, .432 * t, .0017, bold=True, wide=1.05)
    k.text("KM/H", 0, -.602 * t, .0018, bold=True)
    k.text("MPH", 0, -.783 * t, .0027, bold=True, wide=1.05)
    # odometer of six drums above the hub, trip counter of four below it, its last drum pale
    for n, y, w, h, step, txt in ((6, .327 * t, .0044, .0057, .00708, "063079"), (4, -.304 * t, .0040, .0062, .00865, "0017")):
        for j in range(n):
            x = (j - (n - 1) / 2) * step
            pale = n == 4 and j == 3
            k.poly([(x - w / 2, y - h / 2), (x + w / 2, y - h / 2), (x + w / 2, y + h / 2), (x - w / 2, y + h / 2)], "gauge_hub")
            e = .0003
            k.poly([(x - w / 2 + e, y - h / 2 + .0001), (x + w / 2 - e, y - h / 2 + .0001), (x + w / 2 - e, y + h / 2 - e), (x - w / 2 + e, y + h / 2 - e)], "print_cream" if pale else "bezel_black", 1)
            k.text(txt[j], x, y, .0044, "gauge_face" if pale else "gauge_white", lift=2)
    # lamp of the side lights, not lit, and its symbol
    y = .888 * t
    k.disc(0, y, .0025, "gauge_hub", n=36)
    k.disc(0, y - .0002, .0021, "bezel_black", 1, n=36)
    y = .768 * t
    for s in (-1, 1):
        k.line([(s * .0005, y - .0011), (s * .0005, y + .0011)] + [(s * (.0005 + .0012 * math.sin(q)), y + .0011 * math.cos(q)) for q in np.linspace(.2, math.pi - .2, 8)], .0003, close=True)
        for v in (-1, 0, 1):
            k.line([(s * .0021, y + v * .0006), (s * .0032, y + v * .0011)], .0003)
    k.make("speedo", a)
    screws(a, "speedo", O, (-.39 * t, .385 * t), .0016)
    needle(a, "speedo_needle", O, -122.5, .0400, tail=.0080, w=.0024)
    # reset pin of the trip counter: stands 15 out of the glass, chrome collar at its foot, hollow end [F no. 184, +-25 %]
    p = O - EZ * .0390
    lib.lathe("speedo_reset", [(0, FACE), (.0019, FACE), (.0019, .0160), (.0016, .0164), (.0012, .0163), (.0009, .0152), (0, .0149)], origin=tuple(p), axis=tuple(EN), seg=28, mat="bezel_black", asm=a, smooth=40)
    lib.ring("speedo_reset_collar", tuple(p + EN * .0018), tuple(p + EN * .0036), .0025, .0018, seg=28, mat="chrome", asm=a)
    glass = next(o for o in a.parts if o.name == "speedo_glass")
    T.safe_cut(glass, [lib.cyl("sg", tuple(p), tuple(p + EN * .01), .0020, seg=28)])


def clock():
    # photo no. 182, radius of the scale 221 px
    a, O, r = case("clock", "Quartz clock", "VDO Quarz-Zeit, set by the knob in the middle", depth=.0400)
    k, t = Ink(O, FACE, SMALL), .0316
    for i in range(60):
        k.tick(i * 6, t * (.873 if i % 5 == 0 else .90), t, .0014 if i % 5 == 0 else .0006)
    for s, x, y in (("12", -.0005, .755), ("3", .747, .02), ("6", 0, -.742), ("9", -.727, 0)):
        k.text(s, x * t if abs(x) > .01 else x, y * t, .0043, bold="num")
    k.text("VDO", 0, -.538 * t, .0015, bold=True, wide=1.7)
    k.text("Quarz-Zeit", 0, -.608 * t, .0017, bold=False, wide=1.25)
    k.make("clock", a)
    t = t * SMALL
    screws(a, "clock", O, (-.41 * t, .41 * t), .0018)
    needle(a, "clock_hour", O, 304.5, .0223, tail=.0078, w=.0027, hub=.0056, n=FACE + .0014, hub_mat="gauge_needle")
    needle(a, "clock_minute", O, 54, .0327, tail=.0090, w=.0023, hub=.0050, n=FACE + .0026, hub_mat="gauge_needle")
    needle(a, "clock_second", O, 198, .0319, tail=.0033, w=.0018, hub=.0033, n=FACE + .0038, mat="gauge_white")
    # setting knob: stem through the glass, wide foot, domed end [F no. 182, 185]
    lib.lathe("clock_knob", [(0, FACE + .0030), (.0014, FACE + .0030), (.0014, .0024), (.0046, .0028), (.0047, .0052), (.0040, .0064), (.0027, .0070), (.0026, .0118), (.0021, .0134), (.0012, .0142), (0, .0144)], origin=tuple(O), axis=tuple(EN), seg=36, mat="bezel_black", asm=a, smooth=40)
    glass = next(o for o in a.parts if o.name == "clock_glass")
    T.safe_cut(glass, [lib.cyl("cg", tuple(O), tuple(O + EN * .01), .0016, seg=28)])


def build():
    fuel()
    oil()
    tacho()
    speedo()
    clock()
