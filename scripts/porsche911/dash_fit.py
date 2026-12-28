"""Porsche 911 SC (1983, USA): what sits in the dashboard. Catalogue sections 903-05 (switches), 901-00/27 (ignition switch), 813-00
(heater control), 809-05/1..13 (glove box), 809-00/20..30 (knee strips, ashtray). Symbols after BaT-165."""
import math
import numpy as np
from mathutils import Matrix, Vector
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from .gauges import EY, EZ, EN, Ink, centre, text_mesh
from .bootfloor import shelf as tray, HOOD_CABLE
from .elec_kit import F, spade
from .engine_fan import sheet
from .panel import round_poly
from .spec import FUEL_CABLE, BACK
from .dash import FUEL_KNOB, L, FA, FB, facet, G, YC, YS, LEFT, KNOBS, KZ, SLOT, HEATER, RADIO, W, Z0, Y_LID, LOCK, glove, BUFFERS, ztop, panel, bent, cover, rec, shelf, SU, SN, SUNROOF, MIRROR, HW, OXS, INTERVAL

V = Vector


class LInk(Ink):
    """Printing on the lower covers: same tools, on one of their two planes."""

    def __init__(self, O, n0, f=FA):
        super().__init__(O, n0)
        self.f = f

    def make(self, name, asm):
        import bmesh
        from .gauges import _flat
        for (mat, lift), polys in self.q.items():
            bm = bmesh.new()
            for p in polys:
                vs = [bm.verts.new(self.O + EY * u + self.f.U * v + self.f.N * (self.n0 + .00012 + .0001 * lift)) for u, v in p]
                f = bm.faces.new(vs)
                f.normal_update()
                if f.normal.dot(self.f.N) < 0:
                    f.normal_flip()
            _flat(f"{name}_{mat}_{lift}", bm, mat, asm)


def lines(k, L_, w, mat="gauge_white"):
    """Strokes of width w."""
    for (x0, y0), (x1, y1) in L_:
        d = math.hypot(x1 - x0, y1 - y0) or 1
        a, b = -(y1 - y0) / d * w / 2, (x1 - x0) / d * w / 2
        k.poly([(x0 - a, y0 - b), (x1 - a, y1 - b), (x1 + a, y1 + b), (x0 + a, y0 + b)], mat)


def poly_line(P, close=False):
    P = list(P)
    return list(zip(P, P[1:] + ([P[0]] if close else [])))


def wide(k, s, x, y, size, width, mat="gauge_white", bold=False):
    """Text squeezed or drawn out to a given width."""
    V, F = text_mesh(s, bold)
    X = [v[0] for f in F for v in (V[i] for i in f)]
    c, sx, sy = (max(X) + min(X)) / 2, width / (max(X) - min(X)), size / .716
    for f in F:
        k.poly([(x + (V[i][0] - c) * sx, y + (V[i][1] - .358) * sy) for i in f], mat)


def curve(P, k=6):
    return [tuple(q[:2]) for q in T.smooth_path([(x, y, 0) for x, y in P], k)]


def sym_light(k):
    """Lamp under five beams, 7.8 x 15 [F BaT-165 no. 174]."""
    P = [(-.0043, .0010), (.0043, .0010)] + [(.0043 * math.copysign(abs(math.cos(a)) ** .8, math.cos(a)), .0010 - .0082 * math.sin(a)) for a in np.linspace(.12, math.pi - .12, 15)]
    lines(k, poly_line(P, True), .0008)
    lines(k, [((x, .0018), (x, .0076)) for x in np.linspace(-.0037, .0037, 5)], .0009)


def sym_rear_window(k):
    """Pane 12 x 7.5 turned by 40 degrees, three warm streams from below [F BaT-165 no. 193]."""
    lines(k, poly_line([(-.0017, .0068), (.0074, -.0011), (.0021, -.0063), (-.0067, .0019)], True), .0009, "label_yellow")
    for i in range(3):
        d = np.array([.0024, -.0020]) * i
        P = [tuple(np.array(q) + d) for q in ((-.0051, -.0017), (-.0036, -.0002), (-.0031, .0015), (-.0018, .0024))]
        lines(k, poly_line(curve(P, 4)), .0008, "label_yellow")
        k.poly([tuple(np.array(q) + d) for q in ((-.0026, .0032), (-.0004, .0031), (-.0014, .0011))], "label_yellow")


def sym_fog(k):
    """Lamp with its bulge up, three beams down to the right, a wave across them [F BaT-165 no. 194]."""
    c, u, v = np.array([-.0010, .0024]), np.array([.974, .226]) * .0042, np.array([-.226, .974]) * .0049
    lines(k, poly_line([tuple(c + u * math.cos(t) + v * math.sin(t)) for t in np.linspace(0, math.pi, 17)] + [tuple(c - u * .5 - v * .16), tuple(c + u * .5 - v * .16)], True), .0008, "print_green")
    lines(k, [((-.0029, .0002), (.0011, -.0058)), ((0, .0014), (.0040, -.0051)), ((.0034, .0019), (.0069, -.0038))], .0009, "print_green")
    lines(k, poly_line(curve([(-.0030, -.0043), (-.0006, -.0024), (.0020, -.0027), (.0046, -.0008), (.0077, -.0006)], 4)), .0008, "print_green")


def sym_lighter(k):
    """Cigarette 10.5 x 2.1 with three strips at its tip, smoke above [F BaT-165 no. 194]."""
    k.poly([(-.0040, -.0052), (.0065, -.0052), (.0065, -.0031), (-.0040, -.0031)])
    lines(k, [((x, -.0052), (x, -.0031)) for x in (-.0065, -.0057, -.0049)], .0004)
    P = curve([(-.0038, -.0024), (-.0016, -.0015), (-.0056, -.0002), (.0031, .0016), (-.0062, .0037), (-.0030, .0048), (.0070, .0051)], 8)
    lines(k, poly_line(P), .0006)


def dish(name, p, n, a, foot=0.0):
    """Knob of the round switches: smooth, 36 across, the rim 7 thick runs back into a neck, a cap 21 across lies sunk in its face [F BaT-165 nos 174, 193, 194, 198].
    foot: how much further it stands out."""
    f = foot
    lib.lathe(f"{name}_knob", [(0, .0045), (.0105, .0045), (.0118, .0080 + f), (.0162, .0104 + f), (.0180, .0126 + f), (.0180, .0160 + f), (.0172, .0180 + f), (.0150, .0189 + f), (.0112, .0192 + f), (.0108, .0189 + f), (.0108, .0178 + f), (0, .0178 + f)],
              origin=tuple(p), axis=tuple(n), seg=80, mat="plastic_black", asm=a, smooth=45)
    lib.cyl(f"{name}_cap", tuple(p + n * (.0174 + f)), tuple(p + n * (.0184 + f)), .0106, seg=56, edge=.0003, mat="bezel_black", asm=a)
    return .0184 + f


def fan(k, x, y, r, mat="gauge_white"):
    """Four broad blades round a small hub."""
    B = [(.10, .06), (.16, -.12), (.34, -.40), (.62, -.54), (.88, -.44), (1.0, -.16), (.94, .10), (.74, .22), (.42, .18)]
    for i in range(4):
        t = math.radians(38 + 90 * i)
        k.poly([(x + r * (u * math.cos(t) - v * math.sin(t)), y + r * (u * math.sin(t) + v * math.cos(t))) for u, v in curve(B + B[:1], 4)[:-1]], mat)
    k.disc(x, y, r * .10, mat, 1)


def knob(key, label, y, z, sym, info, depth=.0190, foot=0.0):
    """Round knob with the cap that carries the symbol; switch body and nut behind the panel [903-05]. Between the cover and the bulkhead there are 30 to 40."""
    F = facet(z)
    LN = F.N
    a = Asm(key, label, "interior", info=info, out=tuple(LN))
    p = L(y, z, .0010)
    h = dish(key, p, LN, a, foot)
    lib.cyl(f"{key}_stem", tuple(p - LN * .0160), tuple(p + LN * .0065), .0040, seg=20, mat="steel", asm=a)
    lib.ring(f"{key}_nut", tuple(p), tuple(p + LN * .0030), .0135, .0045, seg=40, mat="bezel_black", asm=a, bevel=.0004)
    if key == "switch_rear_window":                          # bored at the back for the bulb 903-05/14
        lib.lathe(f"{key}_body", [(0, -.0155), (.0156, -.0155), (.0165, -.0164), (.0165, -.0336), (.0156, -.0345), (.0040, -.0345), (.0040, -.0205), (0, -.0205)], origin=tuple(p), axis=tuple(LN), seg=40, mat="plastic_grey", asm=a)
    else:
        lib.cyl(f"{key}_body", tuple(p - LN * .0155), tuple(p - LN * (.0155 + depth)), .0165, seg=40, edge=.001, mat="plastic_grey", asm=a)
    if foot > .006:                                          # the lighter's socket shows behind its knob [F no. 197]
        lib.lathe(f"{key}_socket", [(.0136, 0), (.0190, 0), (.0190, .0030), (.0178, .0046), (.0150, .0046), (.0150, .0072), (.0136, .0072)], origin=tuple(p), axis=tuple(LN), seg=56, closed=True, mat="bezel_black", asm=a)
    LU = F.U
    for i, t in enumerate({"switch_light": (20, 90, 160, 235, 305), "switch_fog": (0, 120, 240), "switch_rear_window": (0, 120, 240), "cigar_lighter": (90, 270)}[key]):    # flat terminals at the back
        e = V((0, 1, 0)) * math.cos(math.radians(t)) + LU * math.sin(math.radians(t))
        spade(f"{key}_blade{i}", p - LN * (.0155 + depth) + e * .0098, -LN, LN.cross(e), a, L=.0080)
    k = LInk(p, h, F)
    sym(k)
    k.make(key, a)
    return a


def hazard():
    # ring 29.5 and button 17 across against the rosette of 59 [F BaT-162 no. 126]
    y, z = LEFT["hazard"]
    LN = FA.N
    a = Asm("switch_hazard", "Hazard flasher switch", "interior", info="Red push button with the warning triangle", out=tuple(LN))
    p = L(y, z, .0010)
    lib.lathe("hazard_ring", [(.0091, 0), (.0148, 0), (.0148, .0018), (.0140, .0032), (.0102, .0044), (.0091, .0038)], origin=tuple(p), axis=tuple(LN), seg=56, closed=True, mat="bezel_black", asm=a)
    lib.lathe("hazard_button", [(0, -.0160), (.0086, -.0160), (.0086, .0082), (.0077, .0093), (0, .0097)], origin=tuple(p), axis=tuple(LN), seg=48, mat="rosette_red", asm=a)
    lib.cyl("hazard_body", tuple(p - LN * .0155), tuple(p - LN * .0360), .0130, seg=36, edge=.001, mat="plastic_grey", asm=a)
    for i, t in enumerate((45, 135, 225, 315)):
        e = V((0, 1, 0)) * math.cos(math.radians(t)) + FA.U * math.sin(math.radians(t))
        spade(f"hazard_blade{i}", p - LN * .0360 + e * .0078, -LN, LN.cross(e), a, L=.0080)
    k = LInk(p, .0098)
    lines(k, poly_line([(-.0038, -.0023), (.0038, -.0023), (0, .0043)], True), .0010)                         # one outline, red inside [F no. 175]
    k.make("hazard", a)


def ignition():
    y, z = LEFT["ignition"]
    LN, LU = FA.N, FA.U
    a = Asm("ignition_switch", "Ignition switch with steering lock", "interior", info="On the left of the wheel, as on every 911", out=tuple(LN))
    p = L(y, z, .0010)
    n = tuple(LN)
    lib.lathe("ignition_rosette", [(.0117, 0), (.0292, 0), (.0295, .0010), (.0295, .0056), (.0286, .0072), (.0262, .0081), (.0133, .0093), (.0117, .0086)], origin=tuple(p), axis=n, seg=72, closed=True, mat="dash_plastic", asm=a, bevel=.0004)
    lib.cyl("ignition_barrel", tuple(p - LN * .0160), tuple(p + LN * .0089), .0112, seg=48, edge=.0008, mat="zinc", asm=a)
    lib.cyl("ignition_plug", tuple(p + LN * .0084), tuple(p + LN * .0104), .0081, seg=40, edge=.0005, mat="steel_brushed", asm=a)
    # plain disc: two holes for the pin of the spanner in its edge, on the left and below [F BaT-165 no. 175]
    ro = next(o for o in a.parts if o.name == "ignition_rosette")
    T.safe_cut(ro, [lib.cyl("rh", tuple(p + d * .0268 + LN * .0032), tuple(p + d * .0320 + LN * .0032), .0010, seg=16) for d in (-EY, -LU)], keep=.5)
    # steering lock 901-00/27: housing with the starter switch behind it and the tube of the lock bolt toward the column. Lengths cut to the room between
    # the dash and the bulkhead, the bolt ends beside the universal joint instead of inside the column tube [E]
    q = lambda d, u=0, v=0: tuple(p - LN * d + LU * u + EY * v)                                                              # noqa: E731
    back = -LN
    oval = hull([(.0212 * math.cos(k * math.pi / 24), .0212 * math.sin(k * math.pi / 24)) for k in range(48)]
                 + [(s * .0285 + .0062 * math.cos(k * math.pi / 8), .0062 * math.sin(k * math.pi / 8)) for k in range(16) for s in (1, -1)])
    ears = [(.0285, 0, .0032), (-.0285, 0, .0032)]
    hs = lib.lathe("lock_body", [(.0118, .0161), (.0205, .0161), (.0205, .0345), (.0188, .0365), (.0188, .0428), (.0152, .0428), (.0152, .0300), (.0118, .0300)],
                   origin=tuple(p), axis=tuple(back), seg=56, closed=True, mat="alu_cast")
    fl = T.pl("lock_flange", oval, p, LU, EY, .0159, .0209, n=back, holes=ears + [(0, 0, .0125)], mat="alu_cast", bevel=.0008)
    tb = lib.cyl("lock_tube", q(.0335, 0, .0165), q(.0335, 0, .1230), .0098, seg=32, edge=.0008, mat="alu_cast")
    cap = lib.cyl("lock_tube_end", q(.0335, 0, .1180), q(.0335, 0, .1236), .0106, seg=32, edge=.0008, mat="alu_cast")
    lib.join("ignition_housing", [hs, fl, tb, cap], a)
    lib.cyl("lock_bolt_tongue", q(.0335, 0, .1230), q(.0335, 0, .1330), .0052, seg=20, edge=.0006, mat="steel", asm=a)
    w = Asm("ignition_lock_plate", "Tab washer of the steering lock", "interior", parent=a, out=tuple(back))
    T.pl("lock_plate", oval, p, LU, EY, .0152, .0159, n=back, holes=ears + [(0, 0, .0210)], mat="zinc", asm=w, bevel=.0001)
    for k, s in enumerate((1, -1)):
        b = Asm(f"ignition_shear_bolt_{k}", "Shear bolt", "interior", parent=a, out=n)
        lib.cyl(f"lock_bolt_head{k}", q(.0133, s * .0285), q(.0098, s * .0285), .0048, seg=28, edge=.0008, mat="zinc", asm=b)
        lib.cyl(f"lock_bolt_shank{k}", q(.0133, s * .0285), q(.0222, s * .0285), .0030, seg=20, edge=.0004, mat="zinc", asm=b)
    w = Asm("ignition_washer", "Washer behind the rosette", "interior", parent=a, out=n)
    lib.ring("ignition_ring", q(.0011), q(.0001), .0172, .0116, seg=48, mat="zinc", asm=w)
    c = Asm("ignition_starter_switch", "Ignition starter switch", "interior", parent=a, out=tuple(back))
    parts = [lib.cyl("st0", q(.0308), q(.0432), .0146, seg=40, edge=.0006, mat="plastic_black"), lib.cyl("st1", q(.0430), q(.0478), .0186, seg=44, edge=.0008, mat="plastic_black"),
             lib.cyl("st2", q(.0476), q(.0528), .0150, seg=40, edge=.0008, mat="plastic_black")]
    lib.join("starter_switch_body", parts, c)
    for k in range(5):
        t = math.radians(20 + 72 * k)
        lib.cyl(f"starter_switch_pole{k}", q(.0526, .0100 * math.cos(t), .0100 * math.sin(t)), q(.0572, .0100 * math.cos(t), .0100 * math.sin(t)), .0021, seg=16, edge=.0003, mat="brass", asm=c)
    for o in [o for o in a.parts if o.name in ("ignition_barrel", "ignition_plug")]:              # key way
        T.safe_cut(o, [T.pl("kw", [(-.0044, -.0103), (.0044, -.0103), (.0044, .0200), (-.0044, .0200)], p, LU, LN, -.0012, .0012, n=LU.cross(LN))], keep=.5)
    # key with its bow
    b = Asm("ignition_key", "Ignition key", "interior", parent=a, out=n)
    T.pl("key_blade", [(-.0042, -.0100), (.0042, -.0100), (.0042, .0210), (-.0042, .0210)], p, LU, LN, -.0010, .0010, n=LU.cross(LN), mat="steel_brushed", asm=b, bevel=.0002)
    T.pl("key_bow", round_poly([(-.0125, .0195), (.0125, .0195), (.0140, .0420), (-.0140, .0420)], .005, 6), p, LU, LN, -.0021, .0021, n=LU.cross(LN), mat="plastic_black", asm=b, bevel=.0008,
         holes=[[(-.0085, .0330), (.0055, .0330), (.0065, .0385), (-.0095, .0385)]])


def heater():
    """813-00/14..21, laid out after BaT-165 nos 195, 204: plate sunk in a frame, three slots; behind it the levers swing round one pin, so their round knobs
    travel on an arc. The knobs stand as in no. 195."""
    LO, LU, LN = FA.O, FA.U, FA.N
    a = Asm("heater_control", "Heater and ventilation control", "interior", info="Black levers: fresh air and fan. Red lever: warm air to the windshield or the footwell", out=tuple(LN))
    yc, zc = (HEATER[0] + HEATER[1]) / 2, (HEATER[2] + HEATER[3]) / 2
    y0, y1, z0, z1 = yc - .0700, yc + .0700, zc - .0213, zc + .0213          # drawn 140 wide as read on the close-ups, brought to its size at the end
    g, NP = -.0008, -.0020                                   # NP: face of the plate
    SL = (.0116, .0026, -.0088)
    slot = lambda v, h=.00125, e=0: rec(yc - .0457 - e, yc + .0530 + e, zc + v - h, zc + v + h, .0008)                      # noqa: E731
    panel("heater_plate", rec(y0 - g, y1 + g, z0 - g, z1 + g, .003), [slot(v) for v in SL], "bezel_black", a, t0=-.0060, t1=NP)
    f = panel("heater_frame", rec(y0 - .0035, y1 + .0035, z0 - .0035, z1 + .0035, .004), [], "dash_plastic", a, t0=.0010, t1=.0035)
    pq = lambda Q: [(y, (z - LO.z) / LU.z) for y, z in Q]                                                                     # noqa: E731
    T.safe_cut(f, [T.pl("hc", pq(rec(y0 + .001, y1 - .001, z0, z1, .003)), LO, EY, LU, -.02, .02, n=LN)], keep=.03)
    panel("heater_backplate", rec(y0 + .004, y1 - .004, z0 + .002, z1 - .002, .002), [slot(v, .0022, .0030) for v in SL], "zinc", a, t0=-.0072, t1=-.0061)
    k = LInk(L(yc, zc, NP), 0)
    box = lambda x0, x1, v0, v1, m, lift=0: k.poly([(x0, v0), (x1, v0), (x1, v1), (x0, v1)], m, lift)                         # noqa: E731
    k.poly([(-.0432, .0089), (.0059, .0053), (.0058, .0088)], "print_blue")
    for u in (.0130, .0259, .0286, .0408, .0435, .0462):
        box(u - .0005, u + .0005, .0053, .0087, "print_blue")
    wide(k, "MAX. DEFROST: MOVE UPPER LEVERS LEFT, LOWER LEVER RIGHT", .0012, -.0036, .0024, .0945)
    box(-.0596, -.0490, .0033, .0135, "tile_grey")
    LInk.text(k, "FAN", -.0543, .0084, .0042, lift=1)
    k.poly([(-.0598, .0012), (-.0506, .0012), (-.0550, -.0051)], "print_cream")
    box(-.0660, -.0537, -.0118, -.0066, "gauge_face")
    k.text("DEF. OFF", -.0598, -.0092, .0020, lift=1)
    box(.0567, .0655, .0022, .0118, "gauge_face")
    fan(k, .0611, .0070, .0037)
    k.poly([(.0561, -.0060), (.0645, -.0060), (.0603, 0)], "print_cream")
    box(.0537, .0660, -.0124, -.0066, "gauge_face")
    # windscreen with three streams of air
    arc = lambda r, t0, t1, n=9: [(.0598 + r * math.sin(t), -.0150 + r * math.cos(t)) for t in np.linspace(t0, t1, n)]        # noqa: E731
    lines(k, poly_line(arc(.0074, -.42, .42) + arc(.0036, .42, -.42, 5), True), .0005)
    for u in (-.0014, 0, .0014):
        lines(k, poly_line([(.0598 + u, -.0122), (.0598 + u * 1.2, -.0088)]), .0004)
        k.poly([(.0598 + u * 1.2 - .0006, -.0092), (.0598 + u * 1.2 + .0006, -.0092), (.0598 + u * 1.2, -.0083)])
    k.make("heater", a)
    # the knobs stand 12 in front of the plate [no. 195]
    u0 = .0036
    KN = [(u0 + sd * .0436, v) for v, sd in zip(SL, (-1, 1, -1))]
    for i, ((u, v), m) in enumerate(zip(KN, ("enamel_black", "enamel_black", "rosette_red"))):
        lib.lathe(f"heater_knob{i}", [(0, -.0035), (.0084, -.0035), (.0095, -.0026), (.0095, -.0004), (.0092, 0), (.0095, .0004), (.0095, .0026), (.0084, .0035), (0, .0035)], origin=tuple(L(yc + u, zc + v, .0103)), axis=tuple(LU), seg=64, mat=m, asm=a, smooth=30)
    M = Matrix.Translation(L(yc, zc)) @ Matrix.Scale(1.2, 4) @ Matrix.Translation(-L(yc, zc))                                # 168 wide against the radio's 104 between the knobs
    for ob in a.parts:
        ob.data.transform(M)
    heater_mechanism(a, [(u * 1.2, v * 1.2) for u, v in KN])


def heater_axes():
    """Frame of the control behind its plate, mm of the real part: u to the right, d into the dash, v up."""
    o = L((HEATER[0] + HEATER[1]) / 2, (HEATER[2] + HEATER[3]) / 2)
    return F(o, EY, -FA.N, FA.U)


PIVOT = (.0043, .0620)
HEATER_ENDS = {"air": (-.0340, .0340, .0139), "fresh": (-.0360, .0480, -.0012), "warm": (-.0190, .0440, -.0068)}             # ends of the cable sheaths: u, d, v
HEATER_EYES = {"air": (-.0154, .0340, .0139), "fresh": (-.0105, .0480, .0031), "warm": (-.0083, .0440, -.0106)}             # holes in the levers


def heater_mechanism(a, KN):
    """813-00/15 as drawn from the front of the car: a shelf at half height behind the plate, over it a bridge with the pin of the levers on the round fan switch,
    two levers above the shelf, the third below, three cable clamps on the left, contacts and a hanging lug at the free edge. Depth from the figure [E]."""
    h = heater_axes()
    up = h.n
    B0, B1 = -.0046, -.0034
    base = [(-.0780, .0074), (.0780, .0074), (.0780, .0560), (.0790, .0880), (.0470, .0880), (.0440, .0800), (.0405, .0895), (.0215, .0895), (.0190, .0890), (-.0060, .0890), (-.0130, .0760), (-.0220, .0660), (-.0480, .0640), (-.0600, .0560), (-.0690, .0370), (-.0780, .0310)]
    h.pl("heater_base", lib.fillet2d(base, .0030, 4), B0, B1, holes=[(*PIVOT, .0029), (.0310, .0500, .0040), (-.0600, .0250, .0040)], mat="zinc", asm=a, bevel=.0002)
    k = F(h(0, .0895, 0), EY, up, h.y)
    k.pl("heater_lug", lib.fillet2d([(.0215, -.0215), (.0405, -.0215), (.0405, B1), (.0215, B1)], .0020, 3), -.0012, 0, holes=[(.0310, -.0135, .0042)], mat="zinc", asm=a, bevel=.0002)
    # fan switch, bridge, pin
    c = (PIVOT[0], .0790)
    lib.lathe("heater_switch", [(0, 0), (.0118, 0), (.0122, .0006), (.0122, .0056), (.0116, .0062), (0, .0062)], origin=tuple(h(*c, B1)), axis=tuple(up), seg=48, mat="plastic_black", asm=a)
    t0 = B1 + .0062
    path = [(.0895, t0, .0050), (.0875, t0, .0085), (.0830, t0, .0110), (.0745, t0, .0112), (.0728, t0 + .0012, .0110), (.0692, .0182, .0085), (.0678, .0194, .0083), (.0610, .0194, .0078), (.0570, .0194, .0060), (.0550, .0194, .0032)]
    sheet("heater_bridge", [[tuple(h(PIVOT[0] + w * f, d, v)) for f in (-1, -.33, .33, 1)] for d, v, w in path], .0012, "zinc", a, up=tuple(up))
    T.bolt("heater_switch_screw", h(*c, t0 + .0012), up, .0055, a, mat="zinc", h=.0022, washer=0, shank=.0015, L=.0050)
    lib.lathe("heater_pin", [(0, -.0140), (.0042, -.0140), (.0042, -.0126), (.0026, -.0126), (.0026, .0206), (.0040, .0206), (.0034, .0216), (0, .0220)], origin=tuple(h(*PIVOT, 0)), axis=tuple(up), seg=24, mat="brass", asm=a)
    for i, (v0, v1) in enumerate(((-.0098, B0), (B1, .0023), (.0039, .0131), (.0147, .0194))):
        lib.ring(f"heater_spacer{i}", tuple(h(*PIVOT, v0)), tuple(h(*PIVOT, v1)), .0046, .0026, seg=28, mat="plastic_white" if i == 2 else "brass", asm=a)
    # levers: 91 from the pin to the middle of the knob, slightly bent
    for i, ((u, v), key) in enumerate(zip(KN, ("air", "fresh", "warm"))):
        e = np.array([u - PIVOT[0], -.0124 - PIVOT[1]])
        Ln = np.linalg.norm(e)
        e = e / Ln
        n = np.array([-e[1], e[0]]) * (1 if u > PIVOT[0] else -1)                                                           # to the middle of the plate
        q = lambda s_, t_: tuple(np.array(PIVOT) + e * s_ + n * (t_ + .0030 * math.sin(math.pi * min(s_, Ln - .010) / (Ln - .010)) if s_ > 0 else t_))      # noqa: E731, B023
        eye = [q(.0068 * math.cos(t), .0068 * math.sin(t)) for t in np.linspace(math.radians(60), math.radians(300), 15)]
        S_ = np.linspace(.0110, Ln - .0072, 9)
        half = lambda s_: .0046 - .0015 * s_ / Ln                                                                           # noqa: E731, B023
        E_ = HEATER_EYES[key]
        pts = eye + [q(s_, -half(s_)) for s_ in S_] + [q(s_, half(s_)) for s_ in S_[::-1]]
        h.pl(f"heater_arm{i}", pts, v - .0007, v + .0007, holes=[(*PIVOT, .0026)] + ([(E_[0], E_[1], .0009)] if i != 1 else []), mat="steel_dark", asm=a, bevel=.0001)
        if i == 1:                                                  # the lever to the right pulls its cable with a second arm
            g = np.array(E_[:2]) - PIVOT
            w = np.array([-g[1], g[0]]) / np.linalg.norm(g)
            g = np.array(PIVOT)
            f_ = np.array(E_[:2])
            r = f_ - g
            r = r / np.linalg.norm(r)
            h.pl("heater_arm1_ear", [tuple(g + r * .0030 - w * .0050), tuple(f_ - w * .0032), tuple(f_ + r * .0030 - w * .0016), tuple(f_ + r * .0030 + w * .0016), tuple(f_ + w * .0032), tuple(g + r * .0030 + w * .0050)], v - .0007, v + .0007,
                 holes=[(E_[0], E_[1], .0009)], mat="steel_dark", asm=a, bevel=.0001)
        c = q(.0246 * 1.2, 0)
        if i != 2:
            lib.cyl(f"heater_rivet{i}", tuple(h(*q(.0520, 0), v - .0013)), tuple(h(*q(.0520, 0), v + .0013)), .0016, seg=14, edge=.0002, mat="brass", asm=a)
    # cable clamps: on a raised tab, on the shelf, below the shelf
    top = HEATER_ENDS["air"][2] - .0023
    G = [(.0130, B1), (.0225, B1), (.0238, B1 + .0012), (.0238, top - .0024), (.0250, top - .0012), (.0460, top - .0012)]
    sheet("heater_tab", [[tuple(h(-.0460 + .0110 * f, d, v)) for f in (0, .5, 1)] for d, v in G], .0012, "zinc", a, up=tuple(up))
    for i, (key, u, seat, s_) in enumerate((("air", -.0405, top, 1), ("fresh", -.0440, B1, 1), ("warm", -.0270, B0, -1))):
        d0 = HEATER_ENDS[key][1]
        r = .0024
        P = [(.0105, 0), (.0036, 0), (.0025, .0011)] + [(r * math.cos(t), .0023 + r * math.sin(t)) for t in np.radians(np.linspace(0, 180, 11))] + [(-.0025, .0011), (-.0036, 0), (-.0060, 0)]
        sheet(f"heater_clamp{i}", [[tuple(h(u + .0070 * f, d0 + x, seat + s_ * (z + .0001))) for f in (-.5, 0, .5)] for x, z in P], .0007, "zinc", a, up=tuple(up * s_))
        T.bolt(f"heater_clamp_screw{i}", h(u, d0 + .0076, seat + s_ * .0009), up * s_, .0045, a, mat="zinc", h=.0020, washer=0, shank=.0012, L=.0045)
    # contacts of the fan switch at the free edge
    h.pl("heater_contact_board", lib.fillet2d(lib.rect2d(.0480, .0770, .0720, .0865), .0012, 3), B1, B1 + .0016, mat="plastic_black", asm=a, bevel=.0002)
    for i, u in enumerate(HEATER_CONTACTS):
        lib.lathe(f"heater_contact{i}", [(0, 0), (.0026, 0), (.0024, .0008), (.0014, .0016), (0, .0018)], origin=tuple(h(u, .0800, B1 + .0016)), axis=tuple(up), seg=20, mat="brass", asm=a)


HEATER_CONTACTS = (.0520, .0590, .0660, .0730)


def radio():
    """Blaupunkt Manhattan, the radio of BaT-165: laid out after nos 193, 196, 197, mm from the middle of the set (104 x 42)."""
    LU, LN = FA.U, FA.N
    a = Asm("radio", "Cassette radio", "interior", info="AM / FM with cassette player", out=tuple(LN))
    y0, y1, z0, z1 = RADIO
    cy, cz, c = (y0 + y1) / 2, .7326, LU.z
    q = lambda nm, u0, u1, v0, v1, m, n0, n1, r=.0008, holes=(), b=.0004: panel(nm, rec(cy + u0, cy + u1, cz + v0 * c, cz + v1 * c, r), [rec(cy + h[0], cy + h[1], cz + h[2] * c, cz + h[3] * c, .0006) for h in holes], m, a, t0=n0, t1=n1, bevel=b)       # noqa: E731
    panel("radio_back", rec(y0 + .0006, y1 - .0006, z0 + .0006, z1 - .0006, .002), [], "bezel_black", a, t0=-.0085, t1=-.0062)
    panel("radio_case", rec(y0 + .004, y1 - .004, z0 + .003, z1 - .003, .001), [], "zinc", a, t0=-.0770, t1=-.0085)
    BAY, WIN = (-.0485, .0166, .0045, .0189), (-.0406, .0276, -.0133, .0005)
    q("radio_unit", -.0520, .0520, -.0208, .0212, "dash_plastic", -.0062, .0015, .0010, (BAY, WIN))
    q("radio_flap", BAY[0] + .0003, BAY[1] - .0003, .0048, .0150, "plastic_black", -.0062, -.0022)
    q("radio_bay", BAY[0], BAY[1], .0150, BAY[3], "hole_black", -.0062, -.0058, b=0)
    q("radio_dial", WIN[0] + .0002, WIN[1] - .0002, WIN[2] + .0002, WIN[3] - .0002, "bezel_black", -.0050, .0006)
    for s, sd in ((-1, "L"), (1, "R")):
        q(f"radio_plate_{sd}", *sorted((s * .0523, s * .0880)), -.0200, .0205, "plastic_black", -.0062, -.0030)
        p = L(cy + s * .0712, cz - .0005, -.0030)
        lib.lathe(f"radio_ring_{sd}", [(.0100, 0), (.0136, 0), (.0136, .0050), (.0126, .0062), (.0100, .0062)], origin=tuple(p), axis=tuple(LN), seg=48, closed=True, mat="bezel_black", asm=a)
        d = EY * (s * .66) - LU * .75
        T.pl(f"radio_tab_{sd}", [(.0128, -.0025), (.0185, -.0025), (.0185, .0025), (.0128, .0025)], p, d, LN.cross(d), .0004, .0052, n=LN, mat="bezel_black", asm=a, bevel=.0005)
        lib.lathe(f"radio_knob_{sd}", [(0, .0030), (.0092, .0030), (.0094, .0100), (.0112, .0118), (.0120, .0136), (.0120, .0190), (.0113, .0208), (.0095, .0216), (0, .0222)], origin=tuple(p), axis=tuple(LN), seg=64, mat="plastic_black", asm=a, smooth=45)
    # keys: five for the stations that lean out below, tape, reverse, and four small ones in a column
    for i in range(5):
        u = -.0351 + i * .01785
        T.pl(f"radio_key{i}", [(-.0149, 0), (-.0149, .0066), (-.0154, .0078), (-.0200, .0078), (-.0208, .0066), (-.0208, 0)], L(cy + u, cz, .0010), LU, LN, -.0072, .0072, n=EY, mat="bezel_black", asm=a, bevel=.0003)
    for nm, u0, u1, v0, v1, h in (("tape0", .0195, .0296, .0091, .0166, .0060), ("tape1", .0300, .0394, .0091, .0166, .0060), ("side", .0325, .0387, -.0042, .0015, .0052), ("dolby", -.0500, -.0444, -.0160, -.0107, .0052),
                                  ("cps", .0439, .0500, .0112, .0167, .0050), ("metal", .0439, .0500, .0014, .0069, .0050), ("ld", .0439, .0500, -.0079, -.0024, .0050), ("loc", .0439, .0500, -.0172, -.0117, .0050)):
        q(f"radio_key_{nm}", u0, u1, v0, v1, "bezel_black", .0010, h, .0008)
    G_ = "print_gold"

    def tri(k, x, y, s_, h=.0008):
        k.poly([(x - s_ * h * .9, y - h), (x - s_ * h * .9, y + h), (x + s_ * h, y)], G_)

    def dd(k, x, y, h):
        for s_ in (-1, 1):
            lines(k, poly_line([(x + s_ * .1 * h, y - h / 2), (x + s_ * h, y - h / 2), (x + s_ * h, y + h / 2), (x + s_ * .1 * h, y + h / 2)], True), h * .13, G_)
            k.poly([(x + s_ * (h * .92 - h * .55 * math.cos(t)), y + h * .40 * math.sin(t)) for t in np.linspace(-math.pi / 2, math.pi / 2, 9)], G_)

    k = LInk(L(cy, cz, .0015), 0)
    k.text("MANHATTAN", -.0228, .0024, .0021, G_, bold=True)
    lines(k, poly_line([(-.0406, .0042), (-.0050, .0042), (-.0030, .0008)]), .0002, "hole_black")
    lines(k, [((.0411, -.0205), (.0411, .0209))], .0003, "hole_black")
    for t_, v in (("CPS", .0185), ("METAL", .0089), ("LD", -.0004), ("LOC", -.0098)):
        k.text(t_, .0470, v, .0020, G_)
    for x in (.0212, .0226):
        tri(k, x, .0184, -1)
    for x in (.0353, .0367):
        tri(k, x, .0184, 1)
    lines(k, poly_line([(.0290 + .0020 * math.cos(t), .0178 + .0012 * math.sin(t)) for t in np.linspace(.1, math.pi - .1, 9)]), .0005, G_)
    tri(k, .0341, .0032, -1)
    tri(k, .0370, .0032, 1)
    dd(k, -.0472, -.0086, .0019)
    k.make("radio", a)
    k = LInk(L(cy, cz, -.0022), 0)
    k.disc(-.0374, .0097, .0014, "print_blue")
    wide(k, "BLAUPUNKT", -.0245, .0097, .0029, .0208, G_, bold=True)
    dd(k, -.0088, .0094, .0021)
    wide(k, "DOLBY SYSTEM", .0002, .0093, .0013, .0108, G_)
    lines(k, poly_line([(-.0060, .0080), (.0064, .0080), (.0064, .0106), (-.0060, .0106)], True), .0002, G_)
    k.text("CPS", -.0042, .0064, .0019, G_)
    for s_, v in ((1, .0069), (-1, .0059)):
        lines(k, [((.0004, v), (.0062, v))], .0004, G_)
        tri(k, .0033 + s_ * .0026, v + s_ * .0002, s_, .0006)
    for x, s_ in ((-.0420, 1), (.0106, -1)):
        lines(k, poly_line([(x + s_ * .0016, .0136), (x, .0136), (x, .0062), (x + s_ * .0016, .0062)]), .0005, G_)
    k.make("radio_flap", a)
    k = LInk(L(cy, cz, .0006), 0)
    dd(k, -.0365, -.0021, .0015)
    for t_, x in (("AM", -.0287), ("FM", -.0207), ("CPS", .0040)):
        k.text(t_, x, -.0021, .0014, G_)
    for x in (-.0004, .0004):
        lines(k, poly_line([(-.0128 + x * 1.6 + .0008 * math.cos(t), -.0021 + .0008 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 13)]), .0002, G_)
    for v, t0, tx in ((-.0062, "AM", (("53", -.0220), ("6", -.0156), ("8", -.0050), ("10", .0021), ("13", .0107), ("16", .0208))), (-.0110, "FM", (("88", -.0220), ("92", -.0104), ("96", -.0021), ("102", .0086), ("108", .0207)))):
        k.text(t0, -.0335, v, .0021, G_)
        for t_, x in tx:
            k.text(t_, x, v, .0025, G_)
    k.poly([(-.0042, -.0131), (-.0032, -.0131), (-.0032, -.0082), (-.0042, -.0082)], "gauge_needle", 1)
    k.make("radio_dial", a)
    k = LInk(L(cy, cz, .0088), 0)
    k.text("AM", -.0351, -.0177, .0028, G_)
    k.text("FM", -.0351 + 4 * .01785, -.0177, .0028, G_)
    k.make("radio_key", a)
    k = LInk(L(cy, cz, -.0030), 0)                           # clefs for bass and treble, balance, fader
    lines(k, poly_line(curve([(-.0830, .0180), (-.0822, .0186), (-.0814, .0180), (-.0818, .0170), (-.0830, .0162)], 4)), .0004, G_)
    k.disc(-.0806, .0182, .0002, G_)
    k.disc(-.0806, .0174, .0002, G_)
    lines(k, poly_line([(-.0742 + .0009 * math.cos(t), .0176 + .0009 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 15)]), .0003, G_)
    lines(k, [((-.0724, .0167), (-.0724, .0185))], .0004, G_)
    for v in (.0180, .0152):
        lines(k, poly_line([(-.0622 + .0008 * math.cos(t), v + .0008 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 13)]), .0003, G_)
        for s_ in (-1, 1):
            k.poly([(-.0572 - .0015, v + s_ * .0010), (-.0572 + .0015, v + s_ * .0010), (-.0572, v)], G_)
    lines(k, [((.0826, .0150), (.0830, .0192))], .0003, G_)
    lines(k, poly_line(curve([(.0828, .0166), (.0836, .0164), (.0834, .0154), (.0820, .0156), (.0820, .0170), (.0836, .0182), (.0830, .0191)], 4)), .0004, G_)
    k.make("radio_plate", a)


def warning_block():
    """903-05: two tiles one above the other in a sunk frame; proportions, words and symbols after BaT-165 no. 191 and BaT-162 no. 131."""
    a = Asm("warning_lamps", "Warning lamps", "interior", info="FASTEN BELTS and BRAKE", out=tuple(FB.N))
    y0, y1, z0, z1 = SLOT
    ym, zc = (y0 + y1) / 2, (z0 + z1) / 2
    panel("warning_body", rec(y0 + .0004, y1 - .0004, z0 + .0004, z1 - .0004, .001), [], "bezel_black", a, t0=-.0250, t1=.0012, f=FB)
    panel("warning_rim", rec(y0 - .0012, y1 + .0012, z0 - .0012, z1 + .0012, .0020), [rec(y0 + .0012, y1 - .0012, z0 + .0012, z1 - .0012, .0014)], "bezel_black", a, t0=.0010, t1=.0032, f=FB)
    for i, (v0, v1) in enumerate(((zc + .0003, z1 - .0016), (z0 + .0016, zc - .0003))):
        panel(f"warning_lens{i}", rec(y0 + .0016, y1 - .0016, v0, v1, .0010), [], "warn_dark", a, t0=.0010, t1=.0024, bevel=.0003, f=FB)
    k = LInk(L(ym, zc, .0024, FB), 0, FB)
    v = (v1 - v0) / FB.U.z / 2 + .0003
    wide(k, "FASTEN BELTS", .0055, v, .0032, .0200, bold=True)
    wide(k, "BRAKE", .0055, -v, .0032, .0088, bold=True)
    # belted passenger seen from the front
    x = -.0104
    k.disc(x, v + .0021, .0010, "gauge_white")
    k.poly([(x - .0014, v + .0008), (x + .0014, v + .0008), (x + .0021, v - .0004), (x + .0023, v - .0029), (x - .0023, v - .0029), (x - .0021, v - .0004)])
    k.poly([(x - .0013, v + .0009), (x - .0006, v + .0009), (x + .0020, v - .0024), (x + .0013, v - .0024)], "warn_dark", 1)
    k.poly([(x - .0024, v - .0019), (x + .0024, v - .0019), (x + .0024, v - .0024), (x - .0024, v - .0024)], "warn_dark", 1)
    # brake: exclamation mark in a circle between two arcs
    lines(k, poly_line([(x + .0024 * math.cos(t), -v + .0024 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 25)]), .00045)
    for sg in (-1, 1):
        lines(k, poly_line([(x + sg * .0036 * math.cos(t), -v + .0036 * math.sin(t)) for t in np.linspace(-.8, .8, 9)]), .00045)
    k.text("!", x, -v, .0030, bold=True)
    k.make("warning", a)


def on_gauges():
    """Small parts of the gauge panel: interval knob of the wipers, OXS lamp, rocker of the headlamp washer [903-05]."""
    a = Asm("switch_interval", "Wiper interval control", "interior", out=tuple(EN))
    p = G + EY * INTERVAL[0] + EZ * INTERVAL[1]
    # long knob that tapers towards its cap, fluted over the half at the cap; the cap carries the wiper symbol [F BaT-165 no. 184]
    lib.lathe("interval_knob", [(0, .0030), (.0070, .0030), (.0073, .0045), (.0056, .0232), (.0050, .0240), (.0046, .0240), (.0046, .0234), (0, .0234)], origin=tuple(p), axis=tuple(EN), seg=48, mat="plastic_black", asm=a)
    ob = next(o for o in a.parts if o.name == "interval_knob")
    cut = []
    for i in range(14):
        x = i * 2 * math.pi / 14
        d = EY * math.cos(x) + EZ * math.sin(x)
        cut.append(lib.cyl(f"interval_flute{i}", tuple(p + d * .0070 + EN * .0125), tuple(p + d * .0058 + EN * .0260), .0008, seg=10))
    T.safe_cut(ob, cut, keep=.5)
    lib.cyl("interval_cap", tuple(p + EN * .0230), tuple(p + EN * .0239), .0045, seg=32, mat="bezel_black", asm=a)
    lib.cyl("interval_stem", tuple(p - EN * .0060), tuple(p + EN * .0050), .0033, seg=20, mat="steel", asm=a)
    lib.ring("interval_nut", tuple(p - EN * .0008), tuple(p + EN * .0020), .0062, .0036, seg=30, mat="bezel_black", asm=a)
    lib.cyl("interval_pot", tuple(p - EN * .0135), tuple(p - EN * .0330), .0115, seg=36, edge=.0008, mat="plastic_grey", asm=a)
    k = Ink(p, .0239)
    lines(k, poly_line([(.0030 * math.cos(t) * (1 - .25 * math.sin(t)), .0006 + .0023 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 22)[:-1]], True), .0005)
    lines(k, [((-.0018, -.0034), (.0012, .0016))], .0006)
    k.make("interval", a)
    a = Asm("lamp_oxs", "OXS warning lamp", "interior", info="Lights when the oxygen sensor is due", out=tuple(EN))
    p = G + EY * OXS[0] + EZ * OXS[1]
    lib.lathe("oxs_lens", [(0, -.0060), (.0040, -.0060), (.0040, .0010), (.0050, .0014), (.0050, .0040), (.0042, .0052), (.0024, .0057), (0, .0058)], origin=tuple(p), axis=tuple(EN), seg=36, mat="warn_dark", asm=a, smooth=50)      # stands out of its holder [F no. 184]
    lib.lathe("oxs_holder", [(.0041, -.0060), (.0047, -.0060), (.0047, -.0006), (.0075, -.0006), (.0075, .0010), (.0066, .0022), (.0052, .0024), (.0052, .0012), (.0041, .0008)], origin=tuple(p), axis=tuple(EN), seg=48, closed=True, mat="chrome", asm=a)      # ring 15, lens 10 [F BaT-162 no. 124]
    lib.cyl("oxs_socket", tuple(p - EN * .0125), tuple(p - EN * .0320), .0052, seg=24, edge=.0006, mat="plastic_black", asm=a)
    k = Ink(p, .0059)
    k.text("OXS", 0, 0, .0024, bold=True)
    k.make("oxs", a)
    a = Asm("switch_headlamp_washer", "Headlamp washer switch", "interior", out=tuple(EN))
    # stands upright: frame, rocker in two facets, the symbol on the upper one [F BaT-165 no. 180]
    p = G + EY * HW[0] + EZ * HW[1]
    rocker("hw", a, p, EY, EZ, EN, .0065, .0125, .0044, .0100, 1, back=.0102)
    k = Ink(p + EZ * .0046 - EN * .0002, .0034)
    lines(k, poly_line([(-.0006, -.0024), (-.0006, .0024)] + [(-.0006 + .0040 * math.cos(x), .0024 * math.sin(x)) for x in np.linspace(math.pi / 2, -math.pi / 2, 11)]), .0005)
    lines(k, [((-.0014, v), (-.0040, v)) for v in (-.0021, -.0007, .0007, .0021)], .0005)
    lines(k, [((.0012, -.0036), (.0012, .0004))] + [((.0012 + u * .0004, .0006 + abs(u) * -.0001), (.0012 + u * .0010, .0010 - abs(u) * .0004)) for u in (-1, 1)], .0005)
    k.make("hw", a)
    a = Asm("switch_sunroof", "Sunroof switch", "interior", info="Tip switch: rear edge opens, front edge closes", out=tuple(SN))
    d, w, h, s = SUNROOF
    p = shelf(d, s)
    rocker("sunroof_switch", a, p, EY, SU, SN, w, h, .0062, .0118, 1, mat="switch_smoke", deep=.0200)
    # foot of the frame: runs down over the edge of the shelf into the notch of the lower cover
    q = p - SU * (h - .0020)
    z0, z1 = L(0, .7645, .0024, FB), L(0, .7645, -.0030, FB)
    secs = []
    for t in np.linspace(0, 1, 5):
        f = q * (1 - t) + Vector((z0.x, q.y, z0.z)) * t + SN * (.0014 * (1 - t))
        b = (q - SN * .0040) * (1 - t) + Vector((z1.x, q.y, z1.z)) * t
        v = (w - .0010) * (1 - t) + .0062 * t
        secs.append([tuple(f - EY * v), tuple(f + EY * v), tuple(b + EY * v), tuple(b - EY * v)])
    lib.loft("sunroof_switch_foot", secs, mat="plastic_black", asm=a, smooth=20)
    a = Asm("switch_mirror_side", "Mirror changeover switch", "interior", info="Left or right door mirror", out=tuple(SN))
    d, w, h, s = MIRROR
    rocker("mirror_side", a, shelf(d, s), SU, EY, SN, h, w, .0040, .0086, 1, deep=.0200)


def rocker(key, a, p, ex, ey, n, w, h, rw, rh, up, mat="plastic_black", back=.0075, deep=.0300):
    """Tip switch 903-05: frame (half width w, half height h), rocker of two facets that tips round ex, body behind the panel."""
    fr = T.pl(f"{key}_frame", round_poly([(-w, -h), (w, -h), (w, h), (-w, h)], .0022, 5), p, ex, ey, -.0002, .0018, n=n, mat="plastic_black", asm=a, bevel=.0005)
    T.safe_cut(fr, [T.pl("rfc", round_poly([(-rw - .0003, -rh - .0003), (rw + .0003, -rh - .0003), (rw + .0003, rh + .0003), (-rw - .0003, rh + .0003)], .0008, 3), p, ex, ey, -.01, .01, n=n)], keep=.05)
    # seen from the side: the pressed half lies in the frame, the other one stands out
    prof = [(-rh, -.0070), (rh, -.0070), (rh, .0030), (rh * .10, .0032), (-rh * .10, .0030), (-rh * .82, .0062), (-rh, .0056)]
    if up < 0:
        prof = [(-u, v) for u, v in prof][::-1]
    T.pl(f"{key}_rocker", prof, p, ey, n, -rw, rw, n=ex, mat=mat, asm=a, bevel=.0005)
    T.pl(f"{key}_body", [(-rw - .0014, -rh - .0006), (rw + .0014, -rh - .0006), (rw + .0014, rh + .0006), (-rw - .0014, rh + .0006)], p, ex, ey, -deep, -back, n=n, mat="plastic_grey", asm=a, bevel=.0006)
    for i in (-1, 0, 1):
        o = p + ey * (i * rh * .6) - n * deep
        T.pl(f"{key}_blade{i:+d}", [(-.0024, -.0004), (.0024, -.0004), (.0024, .0004), (-.0024, .0004)], o, ex, ey, -.0050, 0, n=n, mat="brass", asm=a, bevel=0)


def lid_pull():
    a = Asm("fuel_lid_release", "Fuel filler lid release", "interior", info="Pull knob at the left end of the dashboard", out=tuple(FB.N))
    LN = FB.N
    p = L(*FUEL_KNOB, .0010)
    lib.lathe("fuel_lid_knob", [(0, .0060), (.0080, .0060), (.0118, .0110), (.0118, .0190), (.0095, .0225), (0, .0230)], origin=tuple(p), axis=tuple(LN), seg=44, mat="plastic_black", asm=a)
    lib.cyl("fuel_lid_rod", tuple(p - LN * .0260), tuple(p + LN * .0070), .0030, seg=18, mat="steel", asm=a)
    lib.ring("fuel_lid_rosette", tuple(p), tuple(p + LN * .0025), .0100, .0035, seg=36, mat="bezel_black", asm=a)
    b = Asm("fuel_lid_cable", "Filler lid cable", "interior", parent=a, out=(-1, 0, 0))
    W_ = [Vector(v) for v in FUEL_CABLE]
    line = [tuple(v) for v in T.smooth_path([tuple(p - LN * .0262)] + FUEL_CABLE, 6)]
    lib.tube("fuel_lid_wire", line, .0009, seg=10, mat="steel", asm=b)
    lib.tube("fuel_lid_tube", [v for v in line if .4120 < v[0] < .6420], .0025, seg=14, mat="plastic_black", asm=b)
    lib.lathe("fuel_lid_boot", [(.0033, -.0157), (.0085, -.0157), (.0085, -.0175), (.0062, -.0187), (.0085, -.0199), (.0062, -.0211), (.0085, -.0223), (.0070, -.0245), (.0033, -.0245)], origin=tuple(p), axis=tuple(LN), seg=32,
              closed=True, mat="rubber", asm=b)
    d = (W_[4] - W_[3]).normalized()
    lib.lathe("fuel_lid_sleeve", [(.0028, -.0055), (.0070, -.0055), (.0070, -.0005), (.0049, -.0004), (.0049, .0030), (.0028, .0030)], origin=tuple(W_[3] - d * .0014), axis=tuple(d), seg=28, closed=True, mat="rubber", asm=b)
    d = (W_[6] - W_[5]).normalized()
    lib.ring("fuel_lid_grommet", tuple(W_[5] - d * .0026), tuple(W_[5] - d * .0010), .0075, .0012, seg=28, mat="rubber", asm=b, bevel=.0003)
    lib.cyl("fuel_lid_nipple", tuple(W_[6] - d * .0046), tuple(W_[6] + d * .0004), .0024, seg=18, edge=.0003, mat="brass", asm=b)


def hood_pull():
    """803-00/29..31: T-handle under the left end of the knee strip, its cable runs through the front wall and behind the boot's side trim to the lock [F BaT-162 no. 126, 127, 144; run E]."""
    a = Asm("hood_release", "Front lid release", "interior", info="T-handle under the left end of the dashboard", out=(1, 0, -.35))
    n = Vector((1, 0, -.10)).normalized()
    p = Vector((.6420 + BACK, -.6000, .6180))
    T.t_handle("hood_release", p, n, (0, 1, 0), a, stem=.0180)
    lib.ring("hood_release_washer", tuple(p - n * .0040), tuple(p), .0095, .0047, seg=32, mat="rubber", asm=a, bevel=.0006)
    # guide: end of the sheath in an eye on a strip under the panel [E]
    b = Asm("hood_release_guide", "Release cable guide", "interior", parent=a, out=(1, 0, 0))
    lib.ring("hood_release_eye", tuple(p - n * .0140), tuple(p - n * .0042), .0085, .0040, seg=32, mat="black_paint", asm=b, bevel=.0006)
    q = p - n * .0090
    T.pl("hood_release_strip", [(-.0075, .0065), (.0075, .0065), (.0075, .0540), (-.0075, .0540)], q, (0, 1, 0), (.018, 0, .056), -.0010, .0010, mat="black_paint", asm=b, bevel=.0003)
    c = Asm("hood_release_cable", "Front lid release cable", "interior", parent=b, out=(0, 0, 1))
    lib.tube("hood_release_sheath", T.smooth_path([tuple(p - n * .0140), (.6200, -.5960, .6220), (.5700, -.5250, .6175), (.5280, -.4720, .6120), (*HOOD_CABLE, float(tray(*HOOD_CABLE))), (.4300, -.4480, .5790), (.3650, -.4400, .5595), (.2850, -.4243, .5355), (.2400, -.4252, .5230), (.2000, -.4245, .5150), (0, -.4225, .4900), (-.1000, -.4218, .4895), (-.1500, -.4216, .4950), (-.2200, -.4228, .5130), (-.2800, -.4380, .5330), (-.3400, -.4700, .5600), (-.3900, -.4805, .5650), (-.4500, -.4805, .5650)], 6),
             .0025, seg=12, fillet=0, mat="plastic_black", asm=c)
    x, y = HOOD_CABLE
    z = float(tray(x, y))
    g = Vector((-(float(tray(x + .004, y)) - float(tray(x - .004, y))) / .008, 0, 1)).normalized()
    lib.lathe("hood_release_grommet", [(.0027, -.0040), (.0072, -.0040), (.0072, -.0014), (.0042, -.0013), (.0042, .0002), (.0072, .0003), (.0072, .0024), (.0027, .0040)], origin=(x, y, z), axis=tuple(g), seg=32, closed=True, mat="rubber", asm=c)


def glove_box():
    a = Asm("glove_lid", "Glove compartment lid", "interior", info="Hinged at its lower edge, held by a strap", out=tuple(FB.N))
    lk = LOCK
    LU, LN = FB.U, FB.N
    bent("glove_lid_pad", cover(*Y_LID), [(*lk, .0122)], "dash_vinyl", a, n=.0010, thick=.0020, flange=.0066, inner="foam")
    bent("glove_lid_plate", cover(Y_LID[0] + .0050, Y_LID[1] - .0050, .0050, Z0 + .0050), [(*lk, .0125)], "black_paint", a, n=-.0056, thick=.0009, flange=.0010, inner="black_paint")
    b = Asm("glove_lock", "Glove compartment lock", "interior", parent=a, out=tuple(LN))
    p = L(*lk, .0010)
    # knob 32 across, a cone that is widest at its smooth face, ribbed all round; the cylinder lies 6 deep in it [F BaT-165 nos 194, 206]
    lib.lathe("glove_lock_knob", [(0, .0015), (.0112, .0015), (.0118, .0030), (.0153, .0128), (.0150, .0146), (.0130, .0158), (.0104, .0162), (.0096, .0156), (.0090, .0086), (0, .0086)], origin=tuple(p), axis=tuple(LN), seg=72,
              mat="plastic_black", asm=b, smooth=45)
    for i in range(56):
        x = i * 2 * math.pi / 56
        d = EY * math.cos(x) + LU * math.sin(x)
        lib.cyl(f"glove_lock_rib{i}", tuple(p + d * .0117 + LN * .0032), tuple(p + d * .0153 + LN * .0130), .0006, seg=6, mat="plastic_black", asm=b)
    lib.lathe("glove_lock_plug", [(0, .0080), (.0076, .0080), (.0076, .0098), (.0066, .0107), (0, .0110)], origin=tuple(p), axis=tuple(LN), seg=48, mat="bezel_black", asm=b, smooth=40)
    T.pl("glove_lock_slit", [(-.0007, -.0042), (.0007, -.0042), (.0007, -.0014), (.0016, -.0014), (.0016, .0012), (.0007, .0012), (.0007, .0042), (-.0007, .0042), (-.0007, .0012), (-.0016, .0012), (-.0016, -.0014), (-.0007, -.0014)],
         p, EY, LU, .0106, .01115, n=LN, mat="hole_black", asm=b, bevel=0)
    # behind the lid: washer 10, hexagon nut, black body with the wedge that springs in when the lid is slammed [F BaT-165 no. 206; the nut is brass, BaT-162 no. 135]
    lib.lathe("glove_lock_body", [(0, -.0300), (.0036, -.0300), (.0040, -.0310), (.0070, -.0310), (.0078, -.0300), (.0078, .0020), (0, .0020)], origin=tuple(p), axis=tuple(LN), seg=48, mat="plastic_black", asm=b, smooth=40)
    lib.ring("glove_lock_washer", tuple(p - LN * .0085), tuple(p - LN * .0076), .0128, .0080, seg=40, mat="bezel_black", asm=b)
    T.pl("glove_lock_nut", lib.circle2d(0, 0, .0120, 6), p, EY, LU, -.0122, -.0085, holes=[(0, 0, .0080)], n=LN, mat="brass", asm=b, bevel=.0004)
    T.pl("glove_lock_bolt", [(0, -.0250), (.0060, -.0195), (.0060, -.0180), (0, -.0180)], p + LU * .0070 - EY * .0035, LU, LN, 0, .0070, n=EY, mat="plastic_black", asm=b, bevel=.0004)


X_BOX = .4400 + BACK                                                # front end of the glove box [S 809-05/1: 300 x 258 x 85, against the opening 279 x 85]


def glove_compartment():
    """809-05/1..5, 7, 8, 12, 13: tray behind the steel panel; it reaches through the bulkhead into the luggage compartment."""
    a = Asm("glove_box", "Glove compartment", "interior", info="Reaches through the bulkhead towards the luggage compartment", out=(1, 0, 0))

    G0 = np.array(glove())
    cnt = [max(1, int(np.hypot(*(G0[(k + 1) % len(G0)] - G0[k])) / .006)) for k in range(len(G0))]             # the same number of points in every section

    def ring_of(g, x, drop=0.0, low=0.0):
        """Section of the box; x = None: along the back of the bent steel panel."""
        P = np.array(glove(g))
        Q = np.vstack([P[k] + (P[(k + 1) % len(P)] - P[k]) * np.arange(m)[:, None] / m for k, m in enumerate(cnt)])
        return [(float(L(0, z, -.0145).x) if x is None else x, y, max(z - drop * (z > .75), .7075 - g + low)) for y, z in Q]

    def tray_(g, e=0.0):
        S = [ring_of(g, None)] if not e else [[(x + .02, y, z) for x, y, z in ring_of(g, None)], ring_of(g, None)]
        return S + [ring_of(g, .6000, .001), ring_of(g - .0010, X_BOX + .0500, .004), ring_of(g - .0015, X_BOX + .0220 + e, .006, .0015), ring_of(g - .0025, X_BOX + .0080 + e, .009, .0090), ring_of(g - .0045, X_BOX + e, .013, .0200)]
    ob = lib.loft("glove_box_body", tray_(.0016), mat="zinc_dull", asm=a, smooth=40)
    T.safe_cut(ob, [lib.loft("gbc", tray_(.0004, .0014))], keep=.01)
    T.safe_cut(ob, [lib.cyl("gbh", (X_BOX - .02, .2800, .7440), (X_BOX + .02, .2800, .7440), .0088, seg=32)], keep=.5)          # round hole in its end wall [F BaT-162 no. 135]
    # rim behind the steel panel
    bent("glove_box_flange", glove(.0085), [glove(.0002), rec(LOCK[0] - .0095, LOCK[0] + .0095, LOCK[1] - .0065, LOCK[1] + .0125, .0030)] + [(*q, .0042) for q in BUFFERS], "zinc_dull", a, n=-.0145, thick=.0010, flange=.0011)
    # 5 rubber buffers on the panel, beside the cut corners; the stem goes through
    for k, (y, z) in enumerate(BUFFERS):
        p = FB.on(y, z, -.0128)
        lib.lathe(f"glove_buffer{k}", [(0, -.0070), (.0028, -.0070), (.0036, -.0050), (.0030, -.0016), (.0030, 0), (.0060, 0), (.0060, .0040), (.0046, .0058), (0, .0060)], origin=tuple(p), axis=tuple(FB.N), seg=30, mat="rubber", asm=a)
    # 12 striker over the opening for the wedge, two screws 13 in opposite corners [S; place F BaT-162 no. 135]
    b = Asm("glove_striker", "Glove compartment striker", "interior", parent=a, info="Two screws 2.9 x 9.5", out=tuple(FB.N))
    O = L(*LOCK, -.0129, FB)
    sc = ((-.0184, .0037), (.0200, .0066))
    C_ = np.vstack([np.array(lib.circle2d(0, 0, .0126, 48))] + [np.array(lib.circle2d(*c, .0048, 32)) for c in sc])
    T.pl("glove_striker_plate", hull(C_), O, EY, FB.U, 0, .0012, holes=[(*c, .0015) for c in sc] + [[(u * .0082, v * .0082) for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))]], n=FB.N, mat="zinc", asm=b, bevel=.0003)
    for k, (u, v) in enumerate(sc):
        c = O + EY * u + FB.U * v + FB.N * .0012
        lib.lathe(f"glove_striker_screw{k}", [(0, .0016), (.0018, .0014), (.0027, .0006), (.0028, 0), (.0013, 0), (.0011, -.0070), (0, -.0090)], origin=tuple(c), axis=tuple(FB.N), seg=22, mat="zinc", asm=b)
    # 903-05/42 contact switch of the compartment light in the other corner: light collar with a wavy edge, sprung plunger [F BaT-162 no. 135]
    h = Asm("glove_switch", "Glove compartment light switch", "electrics", parent=a, info={"Works by": "Plunger behind the lid"}, out=tuple(FB.N))
    q, ax = L(.5195, .7868, -.0129, FB), Vector(FB.N)
    e2 = ax.cross(EY)
    wavy = lambda r: [((r + .0004 * math.cos(9 * x)) * math.cos(x), (r + .0004 * math.cos(9 * x)) * math.sin(x)) for x in np.linspace(0, 2 * math.pi, 73)[:-1]]          # noqa: E731
    T.pl("glove_switch_collar", wavy(.0053), q, EY, e2, 0, .0013, n=ax, holes=[(0, 0, .0037)], mat="plastic_white", asm=h, bevel=.0003)
    lib.lathe("glove_switch_thread", [(.0027, .0022), (.0035, .0022), (.0036, .0018), (.0036, -.0160), (0, -.0160)], origin=tuple(q), axis=tuple(ax), seg=28, mat="brass", asm=h)
    lib.lathe("glove_switch_plunger", [(0, .0052), (.0019, .0052), (.0024, .0046), (.0024, -.0010), (0, -.0010)], origin=tuple(q), axis=tuple(ax), seg=24, mat="plastic_black", asm=h)
    lib.cyl("glove_switch_hex", tuple(q - ax * .0052), tuple(q - ax * .0016), .0058, seg=6, edge=.0004, mat="brass", asm=h)
    lib.cyl("glove_switch_end", tuple(q - ax * .0225), tuple(q - ax * .0155), .0024, seg=18, edge=.0004, mat="brass", asm=h)
    # 2, 4 strap 15 x 1.5: folded while the lid is shut, screwed to the lid and to the side of the box
    c = Asm("glove_strap", "Glove compartment lid strap", "interior", parent=a, info="15 x 1.5 mm, holds the open lid", out=(0, 1, 0))
    y = .5260 - .0048
    g = lambda P: [[(x + d * nx, y - .0008 + s, z + d * nz) for s, d in ((-.0008, -.0075), (.0007, -.0075), (.0007, .0075), (-.0008, .0075))] for x, z, nx, nz in ((q[0] + BACK, *q[1:]) for q in P)]        # noqa: E731
    lib.loft("glove_strap_band", g([(.6435, .7330, .10, .99), (.6290, .7345, .15, .98), (.6090, .7400, .30, .95), (.5910, .7480, .30, .95), (.5730, .7520, 0, 1), (.5510, .7520, 0, 1)]), mat="webbing", asm=c, smooth=60)
    lib.lathe("glove_strap_screw", [(0, .0018), (.0022, .0016), (.0034, .0006), (.0035, 0), (.0015, 0), (.0013, -.0060), (0, -.0080)], origin=(.5570 + BACK, y - .0017, .7520), axis=(0, -1, 0), seg=24, mat="zinc", asm=c)
    T.pl("glove_strap_clip", [(-.0060, -.0085), (.0060, -.0085), (.0060, .0085), (-.0060, .0085)], L(y - .0010, .7330, -.0066), EY, FA.U, -.0042, 0, n=FA.N, mat="zinc", asm=c, bevel=.0004)
    # 7, 8 and 801-20/4, 5, 6: four nuts with washers on the studs of the hinge along the lid's lower edge
    d = Asm("glove_hinge", "Glove compartment hinge", "interior", parent=a, info="Four nuts on welded studs", out=(0, 0, -1))
    LU, LN = FA.U, FA.N
    p = L(sum(Y_LID) / 2, .6942, -.0085, FA)
    lib.cyl("glove_hinge_pin", tuple(p + EY * -.1420), tuple(p + EY * .1420), .0014, seg=16, mat="black_paint", asm=d)
    for k in range(9):
        u = -.1420 + .2840 * k / 9
        lib.ring(f"glove_hinge_knuckle{k}", tuple(p + EY * (u + .0004)), tuple(p + EY * (u + .2840 / 9 - .0004)), .0024, .0015, seg=20, mat="black_paint", asm=d)          # black like the back of the lid [F BaT-162 no. 135]
    T.pl("glove_hinge_leaf", [(-.1420, .0008), (.1420, .0008), (.1420, .0110), (-.1420, .0110)], p - LU * .0006, EY, -LN, -.0009, 0, holes=[(u, .0068, .0022) for u in (-.1260, -.0420, .0420, .1260)], n=LU, mat="black_paint", asm=d)
    T.pl("glove_hinge_strip", [(-.1420, .0008), (.1420, .0008), (.1420, .0110), (-.1420, .0110)], p + LN * .0020, EY, LU, -.0009, 0, n=LN, mat="black_paint", asm=d)
    for k, u in enumerate((-.1260, -.0420, .0420, .1260)):
        T.nut(f"glove_hinge_nut{k}", p + EY * u - LN * .0068 - LU * .0015, -LU, .007, d, mat="enamel_black", h=.0032, bore=.0019, washer=.0045, wt=.0008, stud=.0015)


def hull(P):
    """Convex outline round a set of points, counter-clockwise."""
    P = sorted({(round(float(x), 7), round(float(y), 7)) for x, y in P})

    def half(Q):
        h = []
        for p in Q:
            while len(h) > 1 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 1e-12:
                h.pop()
            h.append(p)
        return h[:-1]
    return half(P) + half(P[::-1])


def onto(prefix, target, d=.00018):
    """Lay flat printing on a rounded part: every vertex goes back along the car until it meets the surface."""
    import bpy
    from mathutils.bvhtree import BVHTree
    bm = target.data
    t = BVHTree.FromPolygons([v.co for v in bm.vertices], [tuple(p.vertices) for p in bm.polygons])
    for ob in [o for o in bpy.data.objects if o.name.startswith(prefix)]:
        for v in ob.data.vertices:
            h = t.ray_cast(Vector((v.co.x + .05, v.co.y, v.co.z)), Vector((-1, 0, 0)))
            if h[0] is not None:
                n = h[1] if h[1].x > 0 else -h[1]
                v.co = h[0] + n * d


def decal(a, target, yc, zc):
    """Key to the lever of the cruise control, left of the joint of the knee strips [F BaT-165 no. 190], 36 x 22 [F no. 172]."""
    k = Ink(Vector((target_x(target), yc, zc)), 0)
    w, h = .0180, .0110
    Q = [(x, y) for x, y in round_poly([(-w, -h), (w, -h), (w, h), (-w, h)], .0025, 5)]
    fine = lambda P: [tuple(np.array(p) + (np.array(q) - p) * i / n) for p, q in zip(P, P[1:]) for n in [max(1, int(math.dist(p, q) / .0015))] for i in range(n)] + [P[-1]]      # noqa: E731
    lines(k, poly_line(fine([tuple(q) for q in Q] + [tuple(Q[0])])), .0007)
    k.text("SET/ACCELERATE", .0010, .0083, .0020)
    k.text("RESET", -.0020, -.0085, .0020)
    k.text("CANCEL", .0112, -.0042, .0020)
    lever = [(-w, .0036), (-.0125, .0016), (-.0075, .0020), (-.0015, .0032), (.0020, .0026), (.0022, .0004), (.0008, -.0012), (-.0065, -.0028), (-.0125, -.0026), (-w, .0000)]
    lines(k, poly_line(fine(lever)), .0008)
    for (x, y), (dx, dy) in (((-.0005, .0040), (0, 1)), ((.0036, .0008), (1, 0)), ((-.0010, -.0030), (0, -1))):
        P = [(-.0011, 0), (-.0011, .0012), (-.0026, .0012), (0, .0032), (.0026, .0012), (.0011, .0012), (.0011, 0)]
        lines(k, poly_line([(x + dx * v + dy * u, y + dy * v - dx * u) for u, v in P], True), .0004)
    k.make("cruise_decal", a)
    onto("cruise_decal", target)


def target_x(ob):
    return max(v.co.x for v in ob.data.vertices)


def knee_strips():
    """Padded roll along the lower edge, split at the ashtray; at the doors it turns up beside the side nozzles and ends in a slanted cut
    [809-00/20, 21, 22; F BaT-165 no. 172, BaT-162 nos 114, 126, 127, 134]."""
    prof = [(-.0140, -.0170), (.0060, -.0195), (.0165, -.0130), (.0195, -.0010), (.0160, .0110), (.0060, .0165), (-.0140, .0150)]
    pr = np.array(round_poly(prof, .006, 4))
    ZB, B0 = .6728, .0068                                    # height of the roll's middle, its place on the lower plane
    base = Vector((float(FA.at(0, ZB).x) + B0, 0, ZB))

    def roll(name, y0, y1, a, mat="dash_vinyl", arm=False, soft=(1, 1)):
        """From y0 (at the ashtray) out to y1; arm: turned up at the door."""
        s = 1 if y1 > y0 else -1
        if arm:
            P = np.array(T.smooth_path([(0, y0, ZB), (0, y0 + s * .1500, ZB), (0, y0 + s * .3500, ZB), (0, s * .5450, ZB), (0, s * .5760, ZB + .0030), (0, s * .5970, ZB + .0180), (0, s * .6080, ZB + .0400), (0, s * .6170, ZB + .0640), (0, s * .6250, ZB + .0850)], 8))[:, 1:]
        else:
            P = np.stack([np.linspace(y0, y1, 24), np.full(24, ZB)], 1)
        q = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
        e = .010 * (1 - np.cos(np.linspace(0, math.pi / 2, 9)))
        u = np.unique(np.concatenate([e, np.linspace(.012, q[-1] - .012, 60 if arm else 20), q[-1] - e]))
        Y, Z = np.interp(u, q, P[:, 0]), np.interp(u, q, P[:, 1])
        secs = []
        for i in range(len(u)):
            t = np.array([Y[min(i + 1, len(u) - 1)] - Y[max(i - 1, 0)], Z[min(i + 1, len(u) - 1)] - Z[max(i - 1, 0)]])
            t = t / np.hypot(*t) * s                         # along the roll, to the right on the straight part
            k = float(np.clip((Z[i] - ZB) / .0300, 0, 1))
            k = k * k * (3 - 2 * k)                          # 1 on the arm, where the roll lies flat on the cover
            f = 1.0
            for w, on in ((u[i], soft[0]), (u[-1] - u[i], soft[1])):
                f *= .62 + .38 * math.sqrt(max(0, 1 - max(0, 1 - w / .010) ** 2)) if on else 1.0
            sec = []
            for p, v in pr:
                p, v = p * f, v * f
                n = (p + B0) * (1 - k) + (.0008 + (p + .0140) * .52) * k
                c = v * (1 - k * .10)
                n = max(n, .0012) if arm and Z[i] + t[0] * c > Z0 - .0020 else n                               # stays on the cover
                w = c * .55 * k * max(0, 1 - (u[-1] - u[i]) / .030) if arm else 0                              # slanted cut at the end
                sec.append(tuple(FA.at(Y[i] - t[1] * c + t[0] * w * s, Z[i] + t[0] * c + t[1] * w * s, n)))
            secs.append(sec if s > 0 else sec[::-1])
        return lib.loft(name, secs, mat=mat, asm=a, smooth=60)

    J = (-.0640, .0730)                                      # joints beside the ashtray [F]
    a = Asm("knee_strip_L", "Knee protection strip, left", "interior", out=(.6, 0, -1))
    ob = roll("knee_strip_L_pad", J[0] - .0008, -.6250, a, arm=True, soft=(1, 0))
    decal(a, ob, -.0953, base.z + .0010)
    b = Asm("knee_strip_R", "Knee protection strip, right", "interior", out=(.6, 0, -1))
    roll("knee_strip_R_pad", J[1] + .0008, .6250, b, arm=True, soft=(1, 0))
    for x, ys in ((a, (-.5300, -.1500)), (b, (.1500, .2150))):
        for i, y in enumerate(ys):
            T.nut(f"{x.key}_nut{i}", FA.at(y, ZB, -.0140), -FA.N, .008, x, h=.0045, bore=.0025, washer=.0065, stud=.004)
    c = Asm("ashtray", "Ashtray", "interior", info="Pulls out under the dashboard, its handle fills the gap in the knee strip", out=(1, 0, 0))
    roll("ashtray_handle", J[0] + .0008, J[1] - .0008, c)
    x1, xb = base.x - .0135, .6180                           # its depth ends ahead of the bulkhead [E]
    lib.box("ashtray_drawer", xb, x1 - .0002, -.0560, .0650, base.z - .0150, base.z + .0110, mat="zinc", asm=c, bevel=.0020)
    lib.box("ashtray_plate", xb, x1 - .0006, -.0500, .0590, base.z + .0118, base.z + .0128, mat="zinc", asm=c, bevel=.0003)
    for i, y in enumerate((-.0400, .0490)):
        T.nut(f"ashtray_nut{i}", (x1 - .0120, y, base.z + .0128), (0, 0, 1), .008, c, mat="enamel_black", h=.0045, bore=.0025, washer=.0055, stud=.003)
        T.nut(f"ashtray_cap_nut{i}", (x1 - .0300, y, base.z + .0128), (0, 0, 1), .007, c, mat="enamel_black", h=.0040, bore=.0020, washer=.0045, stud=.003)


def build():
    knob("switch_light", "Light switch", *LEFT["light"], sym_light, "Parking lights, headlamps; turned, it dims the instruments", foot=.0045)
    knob("switch_rear_window", "Rear window heater switch", KNOBS["rear_window"], KZ, sym_rear_window, "Two stages")
    knob("switch_fog", "Fog lamp switch", KNOBS["fog"], KZ, sym_fog, "Front fog lamps")
    knob("cigar_lighter", "Cigar lighter", KNOBS["lighter"], KZ, sym_lighter, "Pushed in, it pops out when hot", foot=.0080)
    hazard()
    ignition()
    heater()
    radio()
    warning_block()
    on_gauges()
    lid_pull()
    hood_pull()
    glove_box()
    glove_compartment()
    knee_strips()
