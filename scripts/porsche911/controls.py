"""Porsche 911 SC (1983, USA): steering wheel and upper column (catalogue 403-05), cruise control lever (907-00/1..6).

Everything on the column is written as (t, e, n): t along the column from the upper joint, e to the right, n up. The wheel is the
three-spoke sports wheel 911 347 084 02 with the padded cap 32A, appearance BaT-165.
"""
import math
import bpy
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import spec as C
from . import kit as T
from .body import crest
from .dash import FA
from .gauges import Ink, _flat
from .panel import round_poly
from .soft import stitches

J2 = Vector(C.P_STEER_J2)
_A = math.radians(C.COLUMN_TILT)
U = Vector((math.cos(_A), 0, math.sin(_A)))
N = Vector((-math.sin(_A), 0, math.cos(_A)))
E = Vector((0, 1, 0))
TW = (Vector(C.P_STEERING_WHEEL) - J2).length                # plane of the rim
LIFT = .0160                                                 # the cap stands this much in front of the rim's plane [F BaT-165 nos 187, 203]
SPOKES = (7, 173, 270)                                       # directions of the spokes [F BaT-165 no. 173]
RIM_UP = .0100                                               # the rim sits this much above the hub: the cap lies 20 px of 753 below its centre [F BaT-165 nos 173, 187]
R_RIM, R_TUBE = .1755, .0145                                 # Ø380 [P FIA form], rim 29 thick [S]


def P(t, e=0.0, n=0.0):
    return J2 + U * t + E * e + N * n


def asm_of(key):
    return next(a for a in lib.ASSEMBLIES if a.key == key)


class PInk(Ink):
    """Flat printing on any plane: origin O, axes ex, ey, normal n."""

    def __init__(self, O, ex, ey, n):
        super().__init__(Vector(O), 0)
        self.ex, self.ey, self.en = Vector(ex).normalized(), Vector(ey).normalized(), Vector(n).normalized()

    def make(self, name, asm):
        import bmesh
        for (mat, lift), polys in self.q.items():
            bm = bmesh.new()
            for p in polys:
                f = bm.faces.new([bm.verts.new(self.O + self.ex * u + self.ey * v + self.en * (.00012 + .0001 * lift)) for u, v in p])
                f.normal_update()
                if f.normal.dot(self.en) < 0:
                    f.normal_flip()
            _flat(f"{name}_{mat}_{lift}", bm, mat, asm)


def wheel():
    a = Asm("steering_wheel", "Steering wheel", "interior", info={"Type": "Three-spoke sports wheel", "Diameter": "380 mm", "Cover": "Leather"}, out=tuple(U))
    O = P(TW)
    OR = O + N * RIM_UP
    ang = np.linspace(0, 2 * math.pi, 28, endpoint=False)
    lib.lathe("sw_rim", [(R_RIM + R_TUBE * math.cos(x), R_TUBE * 1.04 * math.sin(x)) for x in ang], origin=tuple(OR), axis=tuple(U), seg=160, closed=True, mat="leather_rim", asm=a, smooth=80)
    q = np.linspace(0, 2 * math.pi, 361)
    dirs = [E * math.cos(x) + N * math.sin(x) for x in q]
    # sewn along the inner side, the threads lie across the joint
    stitches("sw_seam", [tuple(OR + d * (R_RIM - R_TUBE * .985) - U * .0018) for d in dirs], [tuple(-d) for d in dirs], a, L=.0012, gap=.0040, r=.00045, slant=.0048)
    # frame: three spokes, bent back to the hub
    for k, deg in enumerate(SPOKES):
        d = E * math.cos(math.radians(deg)) + N * math.sin(math.radians(deg))
        w = U.cross(d)
        w0, w1 = (.027, .0150) if k < 2 else (.024, .018)
        e = RIM_UP * math.sin(math.radians(deg))             # the rim is so much further out in this direction
        far = lambda r: r + e * max(0, (r - .115) / .050)    # noqa: E731
        lib.loft(f"sw_spoke{k}", [[tuple(O + d * far(r) + U * (h + v * .0022) + w * u * b) for u, v in ((-1, -1), (1, -1), (1, .6), (.94, 1), (-.94, 1), (-1, .6))]
                                  for r, h, b in ((.030, -.0200, w0), (.060, -.0170, w0), (.100, -.0120, (w0 + w1) / 2), (.1150, -.0106, w1), (.1220, -.0100, w1), (.1500, -.0050, w1), (.1650, -.0030, w1), (.1700, -.0015, w1))], mat="black_paint", asm=a, smooth=50)
        # the leather of the rim runs on over the root of the spoke and widens towards the rim [F BaT-165 no. 173]
        lib.loft(f"sw_sleeve{k}", [[tuple(O + d * far(r) + U * (h + y_) + w * x_) for x_, y_ in T.rounded(max(b, .0166 if k < 2 else .0212), t_, 3, 36)] for r, b, t_, h in ((.1150, .0164, .0040, -.0106), (.1155, .0168, .0044, -.0105), (.1250, .0168, .0046, -.0094),
                                              (.1350, .0172, .0050, -.0076), (.1430, .0186, .0056, -.0056), (.1490, .0225, .0062, -.0040),
                                              (.1535, .0290, .0070, -.0030), (.1570, .0370, .0076, -.0022), (.1650, .0400, .0085, -.0010))], mat="leather_rim", asm=a, smooth=60)
        for i, r in enumerate((.080, .104)):
            h = float(np.interp(r, [.060, .100, .115], [-.0170, -.0120, -.0106]))
            if k < 2:
                T.bolt(f"sw_spoke_bolt{k}{i}", O + d * r + U * (h - .0040), -U, .007, a, h=.0028)
    lib.lathe("sw_hub", [(.0092, -.0610), (.0300, -.0610), (.0430, -.0580), (.0430, -.0530), (.0365, -.0480), (.0335, -.0380), (.0400, -.0260), (.0480, -.0215), (.0480, -.0165), (.0092, -.0165)], origin=tuple(O), axis=tuple(U), seg=64, closed=True,
              mat="black_paint", asm=a, bevel=.0008)
    # 28 slip ring with 7 screws, 31 nut with 30 washer
    b = Asm("horn_slip_ring", "Horn slip ring", "interior", parent=a, info={"Screws": "7"}, out=tuple(-U))
    lib.lathe("slip_ring_body", [(.0310, -.0650), (.0425, -.0650), (.0425, -.0612), (.0310, -.0612)], origin=tuple(O), axis=tuple(U), seg=64, closed=True, mat="plastic_black", asm=b)
    lib.lathe("slip_ring_track", [(.0345, -.0662), (.0390, -.0662), (.0390, -.0648), (.0345, -.0648)], origin=tuple(O), axis=tuple(U), seg=64, closed=True, mat="copper", asm=b)
    for k in range(7):
        x = 2 * math.pi * k / 7
        T.bolt(f"slip_ring_screw{k}", O + (E * math.cos(x) + N * math.sin(x)) * .0408 - U * .0650, -U, .0030, b, h=.0010)
    c = Asm("steering_wheel_nut", "Steering wheel nut", "interior", parent=a, info={"Size": "M 18 x 1.5"}, out=tuple(U))
    T.nut("sw_nut", O - U * .0155, U, .027, c, h=.0100, bore=.0088, stud=.0004)
    lib.ring("sw_nut_washer", tuple(O - U * .0164), tuple(O - U * .0156), .0165, .0092, seg=40, mat="zinc", asm=c)
    pad(a, O + U * LIFT)


def pad(par, O):
    """32A padded cap: disc with the coat of arms and three raised fields, grooves between them; 33 three bolts with 34 bushes."""
    a = Asm("horn_pad", "Padded cap with horn contact", "interior", parent=par, info={"Pressed": "Sounds the horn"}, out=tuple(U))

    def rot(pts, deg):
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        return [(x * c - y * s, x * s + y * c) for x, y in pts]
    # wide at the disc, narrower outwards [F BaT-165 no. 173]
    arm = [(.0450, -.0430), (.0560, -.0420), (.1200, -.0287), (.1200, .0287), (.0560, .0420), (.0450, .0430)]
    fld = [(.0725 * math.cos(t), .0725 * math.sin(t)) for t in np.radians(np.linspace(29.0, -29.0, 13))] + [(.1165, -.0262), (.1165, .0262)]
    H = [-.0255, -.0255, -.0255]
    bent = lambda ob: [setattr(v, "co", v.co + U * (.0060 * min(1, max(0, ((v.co - O).length - .060) / .065)))) for v in ob.data.vertices]      # noqa: E731
    for k, (deg, q, f) in enumerate(((13.3, arm, fld), (166.7, arm, fld), (270, arm, fld))):
        ob = T.pl(f"pad_arm{k}", round_poly(rot(q, deg), .008, 6), O, E, N, H[k], -.0080, n=U, mat="dash_vinyl", asm=a, bevel=.0035, bevel_seg=4)
        bent(ob)
        ob = T.pl(f"pad_field{k}", round_poly(rot(f, deg), .0045, 6), O, E, N, -.0095, -.0052, n=U, mat="dash_vinyl", asm=a, bevel=.0022, bevel_seg=4)
        bent(ob)
    lib.lathe("pad_disc", [(0, -.0205), (.0690, -.0205), (.0705, -.0170), (.0690, -.0085), (.0668, -.0070), (.0645, -.0085), (.0632, -.0085), (.0618, -.0050), (.0560, -.0020), (.0400, .0006), (.0200, .0020), (0, .0024)], origin=tuple(O), axis=tuple(U),
              seg=96, mat="dash_vinyl", asm=a, smooth=40)
    # coat of arms, embossed in the cover
    old = set(bpy.data.objects)
    crest(a, np.array(O + U * .0010), np.array(-E), np.array(N), np.array(U), .0215, .0165, pre="wheel_", k0=.35, pad=False)
    for ob in set(bpy.data.objects) - old:
        for i in range(len(ob.data.materials)):
            ob.data.materials[i] = bpy.data.materials.get("leather") or ob.data.materials[i]
    for k, deg in enumerate(SPOKES):
        d = E * math.cos(math.radians(deg)) + N * math.sin(math.radians(deg))
        c = O + d * .0800
        lib.ring(f"pad_bush{k}", tuple(c - U * .0272), tuple(c - U * .0246), .0070, .0022, seg=24, mat="rubber", asm=a)
        T.bolt(f"pad_bolt{k}", c - U * .0345, -U, .007, a, h=.0028, washer=.0045, shank=.0020, L=.0120)


def housing(t0=.0060):
    """19 and 20: the two halves round the switches; the front end follows the dashboard's face."""
    face = lambda n: (t0 + (FA.O - J2 - N * n).dot(FA.N)) / U.dot(FA.N)       # length of the column at the leaning face of the covers       # noqa: E731
    m = 30

    def sec(s, upper, wall):
        b, h = np.interp(s, [0, .35, 1], [.0385, .0480, .0600]) - wall, np.interp(s, [0, .35, 1], [.0355, .0410, .0465]) - wall
        out = []
        for x in np.linspace(0, math.pi, m):
            c, q = math.cos(x), math.sin(x) * (1 if upper else -1)
            e, n = b * math.copysign(abs(c) ** .62, c), h * math.copysign(abs(q) ** .62, q)
            n += (.0004 if upper else -.0004)
            t = face(n) * (1 - s) + .2290 * s
            out.append((t, e, n))
        return out
    # half width of the cover on its joint at the length t of the column
    t0_ = face(0)
    wide = lambda t: float(np.interp((t - t0_) / (.2290 - t0_), [0, .35, 1], [.0385, .0480, .0600]))                                # noqa: E731
    TS = .1700
    A = {}
    for nm, up, key, lab in (("u", True, "column_cover_upper", "Column cover, upper half"), ("l", False, "column_cover_lower", "Column cover, lower half")):
        a = Asm(key, lab, "interior", out=tuple(N if up else -N))
        secs = []
        for s in np.linspace(0, 1, 14):
            secs.append([tuple(P(*q)) for q in sec(s, up, 0)] + [tuple(P(*q)) for q in reversed(sec(s, up, .0026))])
        ob = lib.loft(f"column_cover_{nm}", secs, mat="dash_plastic", asm=a, smooth=50)
        # windows for the two stalks, 16 x 40, half in either cover; seats for the screws on the joint [F BaT-165 no. 175]
        T.safe_cut(ob, [T.pl("cc", round_poly([(-.0080, -.0200), (.0080, -.0200), (.0080, .0200), (-.0080, .0200)], .0025, 4), P(.1960), U, N, .036, .080, n=E * s) for s in (-1, 1)], keep=.5)
        T.safe_cut(ob, [lib.cyl("cs", tuple(P(TS, s * (wide(TS) - .0014))), tuple(P(TS, s * .080)), .0030, seg=24) for s in (-1, 1)], keep=.5)
        T.safe_cut(ob, [lib.cyl("ch", tuple(P(TS, s * (wide(TS) - .0200))), tuple(P(TS, s * .080)), .0016, seg=16) for s in (-1, 1)], keep=.5)
        # end wall round the hub
        e = [(e_, n_) for _, e_, n_ in sec(1, up, .0010)]
        w = [(.0452 * math.cos(x), .0452 * math.sin(x) * (1 if up else -1)) for x in np.linspace(math.pi, 0, 25)]
        T.pl(f"column_cover_end_{nm}", e + w, P(.2268), E, N, 0, .0024, n=U, mat="dash_plastic", asm=a, bevel=.0004)
        A[nm] = a
    # they sit on the joint, one on either side: slotted heads, each in a boss of the lower half
    b = Asm("column_cover_screws", "Column cover screws", "interior", parent=A["l"], info={"Size": "M 3 x 10", "Quantity": "2"}, out=tuple(-E))
    for s in (-1, 1):
        w, d = wide(TS), E * s
        lib.ring(f"column_cover_boss{s}", tuple(P(TS, s * (w - .0125))), tuple(P(TS, s * (w - .0028))), .0040, .00155, seg=24, mat="dash_plastic", asm=A["l"], bevel=.0003)
        h = lib.lathe(f"column_cover_screw{s}", [(0, -.0014), (.0026, -.0014), (.0026, -.0002), (.0021, .0004), (0, .0006)], origin=tuple(P(TS, s * w)), axis=tuple(d), seg=28, mat="zinc", asm=b)
        T.safe_cut(h, [T.pl("sl", [(-.0004, -.0040), (.0004, -.0040), (.0004, .0040), (-.0004, .0040)], P(TS, s * w), U, N, -.0004, .004, n=d)], keep=.5)
        lib.cyl(f"column_cover_screw{s}_shank", tuple(P(TS, s * (w - .0012))), tuple(P(TS, s * (w - .0118))), .0015, seg=16, edge=.0002, mat="zinc", asm=b)


def column():
    a = Asm("steering_column_tube", "Steering column tube", "interior", info={"Fixed with": "3 shear bolts"}, out=(1, 0, -.3))
    lib.ring("col_tube", tuple(P(.0760)), tuple(P(.2050)), .0225, .0186, seg=48, mat="alu_cast", asm=a, bevel=.0008)
    lib.ring("col_seat", tuple(P(.0660)), tuple(P(.0745)), .0250, .0188, seg=48, mat="alu_cast", asm=a, bevel=.0010)
    lib.ring("col_head", tuple(P(.1900)), tuple(P(.2080)), .0290, .0186, seg=48, mat="alu_cast", asm=a, bevel=.0010)
    # three lugs under the support of the dashboard
    pads = ((.0860, -.0240), (.0860, .0240), (.1200, -.0240))
    for k, (t, e) in enumerate(pads):
        s = 1 if e > 0 else -1
        T.pl(f"col_lug{k}", round_poly([(-.0110, .0030), (.0110, .0030), (.0110, .0308), (-.0110, .0308)], .006, 5), P(t, 0, 0), U, E * s, .0195, .0245, n=N, holes=[(0, .0240, .0042)], mat="alu_cast", asm=a, bevel=.0010)
    b = Asm("column_bolts", "Shear bolts of the steering column", "interior", parent=a, info={"Quantity": "3", "Head": "Breaks off when tightened"}, out=tuple(-N))
    for k, (t, e) in enumerate(pads):
        T.bolt(f"col_bolt{k}", P(t, e, .0195), -N, .013, b, h=.0050, washer=.0068, shank=.0039, L=.0108)
    lib.cyl("col_pin7", tuple(P(.1050, 0, -.0190)), tuple(P(.1050, 0, -.0330)), .0029, seg=18, edge=.0004, mat="zinc", asm=a)
    T.nut("col_nut8", P(.1050, 0, -.0226), -N, .010, a, h=.0050, bore=.0030)
    # support on the bulkhead, part of the body's dashboard panel
    lib.loft("column_support", [[tuple(P(t, e, n)) for e, n in ((-.0260, .0248), (.0260, .0248), (.0260, .0272), (-.0260, .0272))] for t in (.0460, .1330)], mat="black_paint", asm=asm_of("dash_metal"), smooth=30)
    for s in (-1, 1):
        lib.loft(f"column_support_side{s}", [[tuple(P(t, s * e, n)) for e, n in ((.0240, .0250), (.0260, .0250), (.0260, h), (.0240, h))] for t, h in ((.0460, .0400), (.0660, .0400), (.0740, .0285), (.1330, .0285))], mat="black_paint", asm=asm_of("dash_metal"), smooth=30)
    # 6 ring round the tube in the dashboard's opening
    lib.lathe("column_ring", [(.0226, .1240), (.0246, .1240), (.0246, .1340), (.0226, .1340)], origin=tuple(J2), axis=tuple(U), seg=48, closed=True, mat="rubber", asm=a)
    s = Asm("steering_column_shaft", "Upper steering shaft", "interior", info={"Ends": "Splined"}, out=tuple(U))
    lib.cyl("col_shaft", tuple(P(.0610)), tuple(P(.2360)), .0084, seg=32, edge=.0006, mat="steel_brushed", asm=s)
    lib.cyl("col_shaft_collar", tuple(P(.0960)), tuple(P(.1040)), .0115, seg=32, edge=.0008, mat="steel_brushed", asm=s)
    T.splined("col_spline_i", P(.0300), P(.0610), .0100, 36, s, depth=.0007)
    T.splined("col_spline_o", P(.2360), P(TW - .0170), .0088, 36, s, depth=.0006)
    c = Asm("column_bearings", "Steering column bearings", "interior", parent=a, info={"Size": "17 x 35 x 10 mm"}, out=tuple(U))
    T.bearing("col_bearing_i", P(.0800), U, .0085, .0174, .0100, c)
    T.bearing("col_bearing_o", P(.1965), U, .0085, .0174, .0090, c)
    for k, (t, r0, r1) in enumerate(((.0738, .0085, .0110), (.0862, .0160, .0185), (.2020, .0160, .0185), (.0905, .0085, .0110))):
        lib.ring(f"col_circlip{k}", tuple(P(t)), tuple(P(t + .0012)), r1, r0, seg=40, mat="steel_dark", asm=c)


def stalks():
    """15 direction indicator (left), 16 wipers (right), 22 plug, 23 horn contact."""
    for key, lab, s, info, sym in (("switch_turn", "Turn signal and high beam switch", -1, "Up or down: turn signals, pulled: headlamp flasher", 0), ("switch_wiper", "Wiper and washer switch", 1, "Three speeds; pulled, it sprays the windshield", 1)):
        a = Asm(key, lab, "interior", info=info, out=tuple(E * s))
        T.pl(f"{key}_base", round_poly([(.0296, -.0200), (.0480, -.0160), (.0480, .0160), (.0296, .0200)], .004, 4), P(0), E * s, N, .1870, .2040, n=U, mat="plastic_grey", asm=a, bevel=.0010)
        for v in (-1, 1):
            T.bolt(f"{key}_screw{v}", P(.2040, s * .0365, v * .0125), U, .0070, a, h=.0024, washer=.0044, shank=.0019, L=.0100)
        # flat strip out of the window, at its end a head 34 x 22 x 11 with a sunk label [F BaT-165 nos 175, 176, 186]
        st = [(P(.1955, s * .0450, 0), .0050, .0024), (P(.1955, s * .0720, 0), .0050, .0024), (P(.1975, s * .0870, -.0005), .0050, .0023), (P(.2050, s * .1040, -.0018), .0047, .0022), (P(.2150, s * .1210, -.0032), .0042, .0022),
              (P(.2215, s * .1360, -.0042), .0040, .0022), (P(.2255, s * .1500, -.0050), .0040, .0022)]
        T.spine(f"{key}_stalk", [(tuple(p), b, h) for p, b, h in st], n=5.0, up=tuple(U), smooth_pts=6, mat="plastic_black", asm=a)
        nn = (U - E * (s * .03)).normalized()
        ex = (E - nn * E.dot(nn)).normalized()
        O = P(.2335, s * .1600, -.0050)                      # middle of the head's face [F BaT-165 nos 187, 203]
        flat = lambda Q: [(s * u, v) for u, v in Q][::s]                                                                      # noqa: E731, B023
        out = [(-.0110, -.0110), (.0162, -.0110), (.0168, -.0085), (.0156, 0), (.0168, .0085), (.0162, .0110), (-.0110, .0110), (-.0145, .0086), (-.0165, .0045), (-.0172, 0), (-.0165, -.0045), (-.0145, -.0086)]
        hd = T.pl(f"{key}_head", flat(round_poly(out, .0016, 3)), O, ex, N, -.0110, 0, n=nn, mat="plastic_black", asm=a, bevel=.0018)
        lb = lambda g: flat(round_poly([(-.0110 - g, -.0085 - g), (.0140 + g, -.0085 - g), (.0140 + g, .0085 + g), (-.0110 - g, .0085 + g)], .0020, 4))         # noqa: E731, B023
        T.safe_cut(hd, [T.pl("lc", lb(0), O, ex, N, -.0010, .004, n=nn)], keep=.5)
        T.pl(f"{key}_label", lb(-.0006), O, ex, N, -.0011, -.0002, n=nn, mat="dash_plastic", asm=a, bevel=.0003)
        k = PInk(O - nn * .0002 + ex * (s * .0015), ex, N, nn)
        ln = lambda q, w=.0007, m="gauge_white": [k.poly([(x0 - (y1 - y0) / d * w / 2, y0 + (x1 - x0) / d * w / 2), (x1 - (y1 - y0) / d * w / 2, y1 + (x1 - x0) / d * w / 2), (x1 + (y1 - y0) / d * w / 2, y1 - (x1 - x0) / d * w / 2),       # noqa: E731, B023
                                                          (x0 + (y1 - y0) / d * w / 2, y0 - (x1 - x0) / d * w / 2)], m) for (x0, y0), (x1, y1) in zip(q, q[1:]) for d in [math.hypot(x1 - x0, y1 - y0)] if d > 1e-6]
        if not sym:                                          # high beam, five rays to the left; two hollow arrows
            for v in np.linspace(-.0033, .0033, 5):
                ln([(-.0088, v), (-.0056, v)], .0006)
            ln([(-.0048, -.0034), (-.0048, .0034)] + [(-.0048 + .0050 * abs(math.sin(x)) ** .8, .0034 * math.cos(x)) for x in np.linspace(0, math.pi, 13)] + [(-.0048, -.0034), (-.0048, 0)], .0007)
            for v in (-1, 1):
                q = [(.0004, -.0009), (.0014, -.0009), (.0014, -.0024), (.0036, 0), (.0014, .0024), (.0014, .0009), (.0004, .0009), (.0004, -.0009), (.0014, -.0009)]
                ln([(.0050 + v * x, y) for x, y in q], .0005)
        else:                                                # windscreen with wiper, water above it
            arc = lambda r, x: [(-.0005 + r * math.sin(t), -.0075 + r * math.cos(t)) for t in x]                              # noqa: E731
            ln(arc(.0095, np.linspace(-.42, .42, 11)) + arc(.0042, np.linspace(.42, -.42, 7)) + arc(.0095, [-.42, -.36]), .0006)
            ln([(-.0019, .0014), (-.0019, -.0052)], .0007)
            k.disc(-.0019, -.0050, .0006, "gauge_white")
            for y in (.0010, -.0006, -.0022):
                ln([(-.0003, y), (-.0004, y - .0010)], .0005)
            for x0 in (-.0016, .0007):
                for u in (.15, .95, 1.75, 2.55):
                    ln([(x0 + .0010 * math.cos(t), .0030 + .0020 * math.sin(t)) for t in np.linspace(u, u + .45, 3)], .0005)
        k.make(key, a)
        # loom down the column to the round plug
        c0 = P(.1900, s * .0300, -.0200)
        lib.tube(f"{key}_loom", [tuple(c0), tuple(P(.1800, s * .0150, -.0285)), tuple(P(.1600, s * .0140, -.0258)), tuple(P(.0700, s * .0140, -.0258)), (.6330 + C.BACK, C.P_STEER_J2[1] + s * .0360, .6980), (.6310 + C.BACK, C.P_STEER_J2[1] + s * .0600, .6830)], .0032, seg=12, fillet=.012, mat="rubber", asm=a)
        q = Vector((.6310 + C.BACK, C.P_STEER_J2[1] + s * .0600, .6830))
        lib.cyl(f"{key}_plug", tuple(q + Vector((0, 0, .004))), tuple(q + Vector((0, 0, -.018))), .0125, seg=32, edge=.0015, mat="plastic_black", asm=a)
    a = Asm("horn_contact", "Horn contact", "interior", info={"Rubs on": "Slip ring of the wheel"}, out=tuple(N))
    arc = np.linspace(math.radians(55), math.radians(125), 13)
    T.pl("horn_contact_plate", [(.0385 * math.cos(x), .0385 * math.sin(x)) for x in arc] + [(.0305 * math.cos(x), .0305 * math.sin(x)) for x in arc[::-1]], P(.2082), E, N, 0, .0022, n=U, mat="plastic_grey", asm=a)
    lib.cyl("horn_contact_pin", tuple(P(.2100, 0, .0365)), tuple(P(TW - .0664, 0, .0365)), .0022, seg=16, mat="copper", asm=a)
    for v in (-1, 1):
        T.bolt(f"horn_contact_screw{v}", P(.2104, v * .0160, .0300), U, .0055, a, h=.0018, shank=.0018, L=.006)


def cruise():
    """907-00/1 lever with the housing 4, 5 under the column."""
    a = Asm("cruise_lever", "Cruise control lever", "interior", info={"Positions": "Set, resume, cancel"}, out=tuple(E - N))
    c = P(.1980, .0180, -.0478)
    lib.loft("cruise_house", [[tuple(c + U * u * k + E * v * k + N * n) for u, v in round_poly([(-.0170, -.0190), (.0170, -.0190), (.0170, .0260), (-.0170, .0260)], .005, 4)] for n, k in ((0, 1.0), (-.0030, 1.02), (-.0140, .92), (-.0185, .84), (-.0195, .78))],
             mat="plastic_black", asm=a, smooth=40)
    st = [(c + E * .0180 - N * .0095, .0046, .0046), (c + E * .0400 - N * .0100, .0042, .0042), (c + E * .0560 - N * .0085 + U * .006, .0046, .0040), (c + E * .0720 - N * .0060 + U * .013, .0070, .0034), (c + E * .0900 - N * .0045 + U * .015, .0088, .0030),
          (c + E * .1020 - N * .0040 + U * .0155, .0082, .0028), (c + E * .1070 - N * .0040 + U * .0155, .0055, .0022)]
    T.spine("cruise_stalk", [(tuple(p), b, h) for p, b, h in st], n=3.0, up=tuple(U), smooth_pts=6, mat="plastic_black", asm=a)
    for k, (u, v) in enumerate(((-.0095, -.0110), (.0095, .0160))):
        T.bolt(f"cruise_screw{k}", c + U * u + E * v - N * .0190, -N, .0055, a, h=.0014)


def build():
    column()
    housing()
    stalks()
    cruise()
    wheel()
