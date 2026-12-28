"""Porsche 911 SC (1983): brake booster with its bracket and reverse lever, tandem master cylinder, fluid reservoir, brake lines and hoses.

Catalogue sections 604-00, 604-05 and 604-10. The unit stands on the floor of the luggage compartment behind the tank, on the
driver's side: pushrod from the pedal below -> reverse lever 32 -> booster 10 (the cylinder points to the rear). The bracket's
foot and the leg of the cylinder stand on one plane (picture 604-00), so the unit leans with the sloping shelf; it is built on a
level floor ZF and laid onto the shelf at the end (LAY), its place along the car is read off photos 230-233 [F]. Lines 8 and 9
drop by about 18 cm in picture 604-05, so distributor 15 and elbow 14 stand low, on the floor under the shelf [S].
"""
import math
import numpy as np
from mathutils import Matrix, Vector
from carkit import lib
from carkit.lib import Asm
from . import spec as C
from . import kit as T
from . import bootfloor as B
from . import rear_axle as RA
from .brakes import Side, FRONT, REAR, ANG_R
from .front_axle import strut_axis
from .kit import Y3

SIDES = (("L", -1, "left"), ("R", 1, "right"))
YB, ZB = B.Y_UNIT, .4310                                      # axis of booster and master cylinder [F] photos 230-233
ZF = .3380                                                   # floor under the unit, before it is laid onto the shelf
TILT = math.atan(B.SLOPE)
X_UNIT = B.X_UNIT
LAY = Matrix.Translation((X_UNIT, 0, float(B.shelf0(X_UNIT)) + .0002)) @ Matrix.Rotation(-TILT, 4, "Y") @ Matrix.Translation((0, 0, -ZF))
Z_TANK = .5560                                               # bottom of the fluid reservoir (unit's own coordinates)
Z_BEND, L_BEND = ZB + .0520, Z_TANK - .0020 - ZB - .0520     # the strap's leg is bent back, so that the reservoir stands level [E]
YZ, PB, AL, TUBE = "zinc_yellow", "plastic_black", "alu_cast", "steel"
R_LINE = .002375                                             # pipe 4.75 [E], usual size
F_BRACKET = (-.1150, .4550, .4550)                           # front hose's bracket on the body
R_BRACKET = (2.0000, .2450, .3310)                           # rear one, under the seat pan: photo 242, camera solved from the anti-roll bar and the arms [F]
ARM_LUG, LUG_AXIS = RA.ARM_LUG, RA.LUG_AXIS
X1, Y1, Z1 = (1, 0, 0), (0, 1, 0), (0, 0, 1)


def bent(p, xl=.0425):
    """Bend of the strap's leg by TILT between Z_BEND and Z_BEND + L_BEND, rigid above it."""
    x, y, z = p
    if z <= Z_BEND:
        return Vector(p)
    k = TILT / L_BEND
    q = min(z - Z_BEND, L_BEND)
    t, u, w = k * q, x - xl, z - Z_BEND - q
    return Vector((xl + (1 - math.cos(t)) / k + u * math.cos(t) + w * math.sin(t), y, Z_BEND + math.sin(t) / k - u * math.sin(t) + w * math.cos(t)))


def bent_matrix():
    o = bent((.0425, 0, Z_BEND + L_BEND))
    return Matrix.Translation(o) @ Matrix.Rotation(TILT, 4, "Y") @ Matrix.Translation((-.0425, 0, -Z_BEND - L_BEND))


def lay(keys, M, skip=()):
    """Move the finished parts of the named assemblies and of everything below them."""
    def under(a):
        while a is not None:
            if a.key in skip:
                return False
            if a.key in keys:
                return True
            a = a.parent
        return False
    for a in lib.ASSEMBLIES:
        if under(a):
            for ob in a.parts:
                if ob.name in skip:
                    continue
                if ob.matrix_world == Matrix.Identity(4):
                    ob.data.transform(M)
                else:
                    ob.matrix_world = M @ ob.matrix_world


def fitting(name, p, d, a, L=.0150, r=R_LINE):
    """Union nut at p, the pipe leaves along d: hexagon and the thread that goes into the part."""
    p, d = Vector(p), Vector(d).normalized()
    lib.cyl(name + "_hex", p, p + d * L * .52, .0061, seg=6, edge=.0007, mat=YZ, asm=a)
    lib.cyl(name + "_neck", p + d * L * .50, p + d * L, .0040, seg=20, edge=.0008, mat=YZ, asm=a)
    T.thread(name + "_thread", p - d * .0060, p + d * .0004, .0047, a, YZ)


def line(name, pts, a, fit=(True, True), fillet=.012):
    """Brake pipe with its union nuts: the first and last segments are straight."""
    P = [Vector(p) for p in pts]
    lib.tube(name, [tuple(p) for p in P], R_LINE, seg=12, fillet=fillet, fillet_n=6, mat=TUBE, asm=a)
    if fit[0]:
        fitting(name + "_n0", P[0], P[1] - P[0], a)
    if fit[1]:
        fitting(name + "_n1", P[-1], P[-2] - P[-1], a)


def hose(name, p0, d0, p1, d1, L, a, r=.00525, sag=None):
    """Brake hose of length L between two unions; leaves p0 along d0, arrives at p1 against d1; its curve takes up the length."""
    p0, p1, d0, d1 = Vector(p0), Vector(p1), Vector(d0).normalized(), Vector(d1).normalized()
    e = .0230
    for k, (p, d) in enumerate(((p0, d0), (p1, d1))):
        lib.cyl(f"{name}_end{k}", p, p + d * .0110, .0082, seg=6, edge=.0007, mat=YZ, asm=a)
        lib.lathe(f"{name}_ferrule{k}", [(0, .0105), (.0064, .0105), (.0068, .0125), (.0068, .0215), (.0060, e), (0, e)], origin=tuple(p), axis=tuple(d), seg=24, mat=YZ, asm=a)
        T.thread(f"{name}_thread{k}", p - d * .0110, p + d * .0004, .0050, a, YZ)
    A, B = p0 + d0 * (e - .003), p1 + d1 * (e - .003)
    lo, hi = (.005, .60) if sag is None else (0, .20)
    t = np.linspace(0, 1, 60)[:, None]
    for _ in range(40):                                                                                # cubic curve: the arms (or the sag, when its direction is given) grow until the length fits
        k = (lo + hi) / 2
        m = k if sag is None else (B - A).length * .36
        Q = (1 - t) ** 3 * np.array(A) + 3 * (1 - t) ** 2 * t * np.array(A + d0 * m) + 3 * (1 - t) * t ** 2 * np.array(B + d1 * m) + t ** 3 * np.array(B)
        if sag is not None:
            Q = Q + 16 * t ** 2 * (1 - t) ** 2 * k * np.array(Vector(sag).normalized())
        ln = np.linalg.norm(np.diff(Q, axis=0), axis=1).sum()
        lo, hi = (k, hi) if ln < L - 2 * e + .006 else (lo, k)
    lib.tube(name, [tuple(q) for q in Q], r, seg=16, mat="rubber_hose", asm=a)
    return Q


def clamp(name, c, axis, r, a, up=Z1):
    """Worm-drive hose clamp 17."""
    c, w = Vector(c), Vector(axis).normalized()
    lib.ring(name, c - w * .0045, c + w * .0045, r + .0009, r - .0001, seg=36, mat="zinc", asm=a)
    u = Vector(up) - w * Vector(up).dot(w)
    u.normalize()
    v = w.cross(u)
    lib.cyl(name + "_screw", c + u * (r + .0045) - v * .0070, c + u * (r + .0045) + v * .0070, .0033, seg=14, edge=.0005, mat="zinc", asm=a)
    lib.cyl(name + "_head", c + u * (r + .0045) + v * .0070, c + u * (r + .0045) + v * .0105, .0042, seg=6, mat="zinc", asm=a)
    T.pl(name + "_house", [(-.0050, .0002), (.0050, .0002), (.0050, .0062), (-.0050, .0062)], c + u * r, v, u, -.0040, .0040, n=w, mat="zinc", asm=a, bevel=.0006)


# ------------------------------------------------------------------------------------------------ 604-00
def booster():
    P = lambda x, y, z: (x, YB + y, ZB + z)                                                                 # noqa: E731
    a = Asm("brake_booster", "Vacuum brake booster", "ancillaries", info={"Diameter": "7 in"}, out=(-.3, -.4, 1))
    x0 = .0545
    front = [(0, 0), (.0400, 0), (.0420, .0010), (.0480, .0120), (.0560, .0150), (.0780, .0200), (.0835, .0240), (.0850, .0300), (.0850, .0405), (.0872, .0415), (.0889, .0440), (.0889, .0505), (.0872, .0530), (.0856, .0535), (0, .0535)]
    lib.lathe("booster_shell_f", front, origin=(x0, YB, ZB), axis=X1, seg=128, mat="black_paint", asm=a, smooth=35)
    # rear shell with four pressed recesses in its shoulder
    rear = lib.fillet2d([(.0850, .0530, .0005), (.0850, .0790, .0075), (.0790, .0850, .0060), (.0480, .0935, .0100), (.0400, .0940, .0010), (.0380, .0960, .0010), (.0230, .0970, .0010), (.0150, .0970, .0010)], .001, 8)
    q = np.array([p[:2] for p in rear])
    ln = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))])
    t = np.unique(np.concatenate([ln, np.linspace(0, ln[-1], 60)]))
    r, x = np.interp(t, ln, q[:, 0]), np.interp(t, ln, q[:, 1])
    th = np.linspace(0, 2 * math.pi, 361)
    ss = lambda v: np.clip(v, 0, 1) ** 2 * (3 - 2 * np.clip(v, 0, 1))                                       # noqa: E731
    d = np.abs((np.degrees(th) - 53 + 45) % 90 - 45)
    m = ss((15.5 - d) / 4.5)[None] * (ss((t - .0110) / .0070) * ss((r - .0500) / .0060))[:, None]
    from .panel import Sheet
    rr, xx = r[:, None] - .0085 * m * ss((r[:, None] - .055) / .02), x[:, None] - .0115 * m
    G = np.stack([x0 + xx, YB + rr * np.cos(th)[None], ZB + rr * np.sin(th)[None]], -1)
    O = np.stack([np.full_like(rr, .5), rr * np.cos(th)[None] * 10, rr * np.sin(th)[None] * 10], -1)
    Sheet.patch(G, O).without(lambda P: np.hypot(P[:, 1] - YB - .0420, P[:, 2] - ZB + .0330) - .0104).solid("booster_shell_r", "black_paint", a, thick=.0012, flange=.0001)
    lib.cyl("booster_nose", P(x0 + .0900, 0, 0), P(x0 + .0970, 0, 0), .0235, seg=48, mat="black_paint", asm=a)
    for k, (y, z) in enumerate(((-.0360, .0330), (.0360, .0330), (-.0360, -.0330), (.0360, -.0330))):              # front studs with the nuts 27, 28
        T.thread(f"booster_stud{k}", P(x0 - .0220, y, z), P(x0 + .0020, y, z), .0039, a)
    for g in (-1, 1):
        T.thread(f"booster_stud_r{g}", P(x0 + .0960, g * .0310, -.0060 * g), P(x0 + .1190, g * .0310, -.0060 * g), .0039, a)
    lib.cyl("booster_rod", P(.0110, 0, 0), P(x0 + .001, 0, 0), .0050, seg=20, mat="zinc", asm=a)
    for g in (-1, 1):
        T.pl(f"booster_fork{g}", lib.fillet2d([(-.0215, -.0085, .008), (.0120, -.0085, .002), (.0120, .0085, .002), (-.0215, .0085, .008)], .008, 5), P(0, 0, 0), X1, Z1, g * .0052, g * .0082, n=Y1, holes=[(-.0120, 0, .0042)], mat="zinc", asm=a, bevel=.0005)
    lib.box("booster_fork_back", .0095, .0125, YB - .0082, YB + .0082, ZB - .0085, ZB + .0085, mat="zinc", asm=a, bevel=.0006)
    lib.lathe("booster_boot", [(.0055, 0), (.0100, .0010), (.0110, .0080), (.0180, .0120), (.0200, .0200), (.0270, .0240), (.0280, .0310), (.0055, .0310)], origin=(.0240, YB, ZB), axis=X1, seg=40, closed=True, mat="rubber", asm=a)
    # 29 check valve, 30 seal
    v = Asm("check_valve", "Booster check valve", "ancillaries", parent=a, out=(1, .3, 0))
    c = P(x0 + .0900, .0420, -.0330)
    lib.lathe("check_valve_seal", [(.0070, -.0030), (.0120, -.0030), (.0120, -.0005), (.0100, .0005), (.0100, .0020), (.0125, .0030), (.0125, .0065), (.0070, .0070)], origin=c, axis=X1, seg=32, closed=True, mat="rubber", asm=v)
    lib.lathe("check_valve_body", [(0, -.002), (.0070, -.002), (.0070, .0075), (.0098, .0080), (.0098, .0215), (.0085, .0235), (0, .0235)], origin=c, axis=X1, seg=32, mat=PB, asm=v)
    el = Vector((0, .55, .84)).normalized()
    q = Vector(c) + Vector((.0150, 0, 0))
    lib.lathe("check_valve_neck", [(0, 0), (.0062, 0), (.0062, .0110), (.0074, .0120), (.0060, .0145), (.0060, .0175), (.0074, .0185), (.0056, .0250), (.0040, .0250), (.0040, .0110), (0, .0110)], origin=tuple(q), axis=tuple(el), seg=28, mat=PB, asm=v)
    return a, tuple(q), el


def bracket():
    """14: light-alloy bracket; the lever swings inside, the pins are reached through two rubber stoppers 15."""
    P = lambda x, y, z: (x, YB + y, z)                                                                       # noqa: E731
    a = Asm("booster_bracket", "Booster bracket", "ancillaries", out=(-.5, -.3, 1))
    zc = ZB
    sq = lambda h, r: lib.fillet2d([(-h, -h, r), (h, -h, r), (h, h, r), (-h, h, r)], r, 6)                   # noqa: E731
    obs = [lib.cone("a0", P(-.0480, 0, zc), P(.0480, 0, zc), .0385, .0400, seg=64),
           T.pl("a1", sq(.0470, .0110), P(0, 0, zc), Y1, Z1, .0445, .0545, n=X1, bevel=.001),
           T.pl("a2", lib.fillet2d([(-.0520, -.0440, .010), (.0520, -.0440, .010), (.0520, .0440, .010), (-.0520, .0440, .010)], .01, 5), P(0, 0, ZF), X1, Y1, .0005, .0085, n=Z1, bevel=.001)]
    for g in (-1, 1):
        obs.append(T.pl(f"a3{g}", [(-.0470, ZF + .004), (.0500, ZF + .004), (.0500, zc), (-.0400, zc)], P(0, 0, 0), X1, Z1, g * .0385, g * .0320, n=Y1, bevel=.0008))
        for z in (zc, .3650):
            obs.append(lib.cyl(f"a4{g}{z}", P(-.0120, g * .0300, z), P(-.0120, g * .0440, z), .0140, seg=28))
        obs.append(T.pl(f"a5{g}", [(.0380, ZF + .006), (.0520, ZF + .006), (.0520, zc - .02), (.0450, zc - .02)], P(0, 0, 0), X1, Z1, g * .0440, g * .0400, n=Y1, bevel=.0008))
    foot = [(-.0400, -.0300 * 1.15), (-.0400, .0300 * 1.15), (.0330, -.0300 * 1.15), (.0330, .0300 * 1.15)]
    cut = [lib.cone("b0", P(-.0410, 0, zc), P(.0700, 0, zc), .0330, .0345, seg=64), lib.box("b1", -.0400, .0420, YB - .0275, YB + .0275, ZF - .01, zc, bevel=0),
           lib.cyl("b4", P(-.0120, -.0600, zc), P(-.0120, 0, zc), .0098, seg=32), lib.cyl("b5", P(-.0120, -.0600, .3650), P(-.0120, 0, .3650), .0098, seg=32), lib.cyl("b6", P(-.0120, 0, .3650), P(-.0120, .0600, .3650), .0061, seg=28)]
    cut += [lib.cyl("b2", P(.03, y, zc + z), P(.07, y, zc + z), .0042, seg=20) for y in (-.0360, .0360) for z in (-.0330, .0330)]
    cut += [lib.cyl("b3", P(x, y, ZF - .01), P(x, y, ZF + .02), .0042, seg=20) for x, y in foot]
    cut += [lib.cyl("b8", P(x, y, ZF + .0084), P(x, y, ZF + .0240), .0090, seg=28) for x, y in foot]
    cut += [lib.cyl("b9", P(.0445, y, zc + z), P(.0300, y, zc + z), .0090, seg=28) for y in (-.0360, .0360) for z in (-.0330, .0330)]
    cut += [lib.box(f"b7{g}", .0100, .0320, *sorted((YB + g * .03, YB + g * .06)), .3560, .3930, bevel=0) for g in (-1, 1)]
    T.cast("booster_bracket_body", obs, a, AL, voxel=.0020, it=3, cut=cut)
    st = Asm("booster_stoppers", "Rubber stoppers of the booster bracket", "ancillaries", parent=a, info={"Quantity": "2"}, out=(0, -1, 0))
    for k, z in enumerate((zc, .3650)):
        lib.lathe(f"booster_stopper{k}", [(0, 0), (.0092, 0), (.0100, .0020), (.0094, .0040), (.0094, .0120), (.0112, .0130), (.0112, .0165), (.0095, .0180), (.0055, .0180), (.0050, .0140), (0, .0140)], origin=P(-.0120, -.0310, z), axis=(0, -1, 0), seg=36, mat="rubber", asm=st)
    n = Asm("booster_nuts", "Nuts of the booster and its bracket", "ancillaries", parent=a, info={"Quantity": "8", "Size": "M 8"}, out=(0, 0, 1))
    for k, (x, y) in enumerate(foot):
        T.nut(f"bracket_nut{k}", P(x, y, ZF + .0085 + (.0021 if k == 1 else 0)), Z1, .013, n, h=.0065, bore=.0039, washer=.0070, stud=.0030)
    for k, (y, z) in enumerate(((-.0360, .0330), (.0360, .0330), (-.0360, -.0330), (.0360, -.0330))):
        T.nut(f"booster_nut{k}", P(.0445 - (.0022 if z > 0 else 0), y, zc + z), (-1, 0, 0), .013, n, h=.0065, bore=.0040, washer=.0070)
    # 32 reverse lever on the pin 35 with the sleeves 33, bolt 37 with the lock 38 to the booster's fork
    l = Asm("reverse_lever", "Brake reverse lever", "ancillaries", parent=a, info={"Task": "Turns the pedal's push around"}, out=(-1, 0, .3))
    q = [(-.0210, zc + .0060, .008), (-.0060, zc + .0085, .008), (-.0030, zc - .0060, .006), (-.0010, .3850, .030), (.0010, .3640, .010), (-.0050, .3350, .020), (-.0040, .3060, .008), (-.0190, .3050, .008), (-.0200, .3300, .020), (-.0245, .3650, .012), (-.0190, .3900, .020)]
    T.pl("lever_plate", lib.fillet2d(q, .006, 5), P(0, 0, 0), X1, Z1, -.0040, .0040, n=Y1, holes=[(-.0120, zc, .0042), (-.0120, .3650, .0062), (-.0120, .3140, .0042)], mat=YZ, asm=l, bevel=.0008)
    lib.ring("lever_boss", P(-.0120, -.0130, .3650), P(-.0120, .0130, .3650), .0095, .0071, seg=32, mat=YZ, asm=l)
    for g in (-1, 1):
        lib.lathe(f"lever_sleeve{g}", [(.0051, .0010), (.0070, .0010), (.0070, .0132), (.0092, .0134), (.0092, .0155), (.0051, .0155)], origin=P(-.0120, 0, .3650), axis=(0, g, 0), seg=28, closed=True, mat="decal_white", asm=l)
    b = Asm("lever_pins", "Pins of the reverse lever", "ancillaries", parent=l, info={"Quantity": "2"}, out=(0, -1, 0))
    lib.cyl("lever_pin35", P(-.0120, -.0280, .3650), P(-.0120, .0460, .3650), .0050, seg=24, edge=.0008, mat="zinc", asm=b)
    lib.cyl("lever_pin35_head", P(-.0120, -.0300, .3650), P(-.0120, -.0270, .3650), .0082, seg=28, edge=.0006, mat="zinc", asm=b)
    lib.cyl("lever_pin37", P(-.0120, -.0120, zc), P(-.0120, .0130, zc), .0040, seg=24, edge=.0008, mat="zinc", asm=b)
    lib.cyl("lever_pin37_head", P(-.0120, -.0118, zc), P(-.0120, -.0090, zc), .0064, seg=28, edge=.0006, mat="zinc", asm=b)
    for k, (y, z) in enumerate(((.0442, .3650), (.0092, zc))):                                                       # 36, 38: spring locks
        T.pl(f"lever_lock{k}", lib.fillet2d([(-.0075, -.0065, .002), (.0075, -.0065, .002), (.0075, .0115, .002), (.0036, .0115, .001), (.0036, 0, .003), (-.0036, 0, .003), (-.0036, .0115, .001), (-.0075, .0115, .002)], .002, 4), P(-.0120, y, z + .001),
             X1, Z1, 0, .0009, n=Y1, mat="steel_brushed", asm=b, bevel=.0002)
    return a


OUTLETS = (.2150, .2700)


def master_cylinder(par):
    P = lambda x, y, z: (x, YB + y, ZB + z)                                                                       # noqa: E731
    a = Asm("master_cylinder", "Brake master cylinder", "ancillaries", parent=par, info={"Type": "Tandem", "Piston": "20.6 mm"}, out=(1, 0, .4))
    x0, x1 = .1535, .2900
    obs = [lib.cyl("m0", P(x0, 0, 0), P(x1, 0, 0), .0165, seg=40, edge=.002), lib.cyl("m1", P(x0 + .0420, 0, 0), P(x0 + .0560, 0, 0), .0180, seg=40, edge=.002),
           T.pl("m2", lib.fillet2d([(-.0420, -.0150, .010), (-.0100, -.0200, .012), (.0420, .0030, .010), (.0420, .0150, .010), (.0100, .0200, .012), (-.0420, -.0010, .010)], .01, 6), P(x0, 0, 0), Y1, Z1, 0, .0110, n=X1, bevel=.001)]
    for x in (.1880, .2420):
        obs.append(lib.cyl(f"m3{x}", P(x, 0, .0050), P(x, 0, .0260), .0125, seg=32, edge=.001))
        obs.append(lib.cyl(f"m4{x}", P(x + .0060, .0050, 0), P(x + .0060, .0270, .0030), .0110, seg=28, edge=.001))                    # bosses of the switches
    for x in OUTLETS:                                                                                                              # outlets, up and to the right as lines 8 and 9 leave in picture 604-05
        obs.append(lib.cyl(f"m5{x}", P(x, 0, 0), P(x, .0162, .0216), .0088, seg=28, edge=.001))
    obs.append(lib.cone("m6", P(.2780, 0, -.0040), P(.2780, 0, ZF - ZB + .0024), .0120, .0095, seg=32))                                     # support leg
    cut = [lib.cyl("n2", P(.2780, 0, ZF - ZB - .002), P(.2780, 0, ZF - ZB + .0150), .0042, seg=20)]
    cut += [lib.cyl("n0", P(x, 0, .0120), P(x, 0, .05), .0090, seg=28) for x in (.1880, .2420)]
    cut += [lib.cyl("n1", P(x0 - .01, g * .0310, -.0060 * g), P(x0 + .03, g * .0310, -.0060 * g), .0042, seg=20) for g in (-1, 1)]
    T.cast("master_body", obs, a, AL, voxel=.0016, it=3, cut=cut)
    lib.cyl("master_end", P(x1 - .001, 0, 0), P(x1 + .0070, 0, 0), .0105, seg=6, edge=.001, mat="zinc", asm=a)
    lib.lathe("master_ring31", [(.0150, 0), (.0168, .0004), (.0168, .0020), (.0150, .0024)], origin=P(.1512, 0, 0), axis=X1, seg=40, closed=True, mat="rubber", asm=a)
    n = Asm("master_nuts", "Master cylinder nuts and bolt", "ancillaries", parent=a, info={"Size": "M 8"}, out=(1, 0, 0))
    for g in (-1, 1):
        T.nut(f"master_nut{g}", P(x0 + .0110, g * .0310, -.0060 * g), X1, .013, n, h=.0065, bore=.0040, washer=.0070)
    T.bolt("master_leg_bolt", (.2780, YB, ZF - .0076), (0, 0, -1), .013, n, washer=.0085, shank=.0039, L=.0200)
    # 18, 20 intake sockets in the plugs 22
    s = Asm("intake_sockets", "Intake sockets of the master cylinder", "ancillaries", parent=a, info={"Quantity": "2"}, out=(0, 0, 1))
    ends = []
    for k, x in enumerate((.1880, .2420)):
        lib.lathe(f"socket_plug{k}", [(.0045, .0125), (.0089, .0125), (.0089, .0255), (.0118, .0262), (.0118, .0290), (.0100, .0300), (.0045, .0300)], origin=P(x, 0, 0), axis=Z1, seg=32, closed=True, mat="rubber", asm=s)
        d = Vector((-.10, 0, 1)) if k == 0 else Vector((-.70, 0, .72))
        lib.cyl(f"socket_stem{k}", P(x, 0, .0200), P(x, 0, .0360), .0050, seg=24, mat=PB, asm=s)
        lib.sphere(f"socket_knee{k}", P(x, 0, .0360), .0056, mat=PB, asm=s)
        lib.lathe(f"socket_nose{k}", [(0, 0), (.0042, 0), (.0042, .0100), (.0052, .0110), (.0040, .0190), (.0026, .0190), (.0026, .0060), (0, .0060)], origin=P(x, 0, .0360), axis=tuple(d), seg=24, mat=PB, asm=s)
        ends.append((Vector(P(x, 0, .0360)), d.normalized()))
    # 23 brake light switches
    w = Asm("brake_light_switches", "Brake light switches", "ancillaries", parent=a, info={"Quantity": "2"}, out=(0, 1, 0))
    for k, x in enumerate((.1940, .2480)):
        d = Vector((0, .994, .11))
        o = Vector(P(x, .0270, .0030))
        lib.cyl(f"switch_hex{k}", o, o + d * .0080, .0118, seg=6, edge=.001, mat="zinc", asm=w)
        lib.lathe(f"switch_body{k}", [(0, .0078), (.0098, .0078), (.0098, .0170), (.0085, .0190), (.0085, .0230), (0, .0230)], origin=tuple(o), axis=tuple(d), seg=32, mat=PB, asm=w)
        for g in (-1, 0, 1):
            b = o + d * .0225 + Vector((g * .0045, 0, 0))
            lib.box(f"switch_tab{k}{g}", b.x - .0004 if g else b.x - .0024, b.x + .0004 if g else b.x + .0024, b.y, b.y + .0080, b.z - .0024 if g else b.z - .0004, b.z + .0024 if g else b.z + .0004, mat="brass", asm=w, bevel=.0001)
    return a, ends


def reservoir(par, ends):
    """1: see-through tank with a step round it, sunk deck, black lid; 24 zinc-plated strap on the booster's two upper studs."""
    xr, z0 = .0900, Z_TANK
    st = Asm("reservoir_strap", "Reservoir retaining strap", "ancillaries", parent=par, out=(-.2, 0, 1))
    # leg: from the studs up to the ring, two beads
    Q = lambda y, z, d=0.0: (float(np.interp(z, [ZB + .02, ZB + .050, z0 + .026, z0 + .046], [.0428, .0415, .0460, .0470])) - d, YB + y, z)     # noqa: E731
    zs = np.linspace(ZB + .022, z0 + .0460, 28)
    ys = np.linspace(-1, 1, 33)
    G = np.zeros((len(zs), len(ys), 3))
    for i, z in enumerate(zs):
        hw = float(np.interp(z, [ZB + .022, ZB + .045, ZB + .075, z0 + .010, z0 + .046], [.0480, .0480, .0400, .0215, .0200]))
        for j, y in enumerate(ys):
            u = abs(y) * hw
            c = float(np.interp(z, [ZB + .040, z0], [.0190, .0085]))
            bead = .0032 * math.exp(-((u - c) / .0042) ** 2) * float(np.interp(z, [ZB + .035, ZB + .050, z0 + .020, z0 + .028], [0, 1, 1, 0]))
            G[i, j] = bent(Q(y * hw, z, bead))
    from .panel import Sheet
    cutq = lambda P: np.minimum.reduce([np.hypot(np.abs(P[:, 1] - YB) - .0360, P[:, 2] - ZB - .0330) - .0043,                                 # noqa: E731
                                          np.maximum(np.abs(P[:, 1] - YB) - .0215, P[:, 2] - ZB - .0470) * 1.0 + 0 * P[:, 0]])
    Sheet.patch(G, (-1, 0, 0)).without(cutq).without(lambda P: np.hypot(P[:, 1] - YB, P[:, 2] - ZB) - .0418).solid("strap_leg", YZ, st, thick=.0014, flange=.0002, inner=YZ)
    oval = lambda h, zt, r=5.0, n=64: [(xr + p, YB + q, zt) for p, q in T.rounded(h, h, r, n)]                                              # noqa: E731
    lib.loft("strap_ring", [oval(.0428, z0 + .0280), oval(.0428, z0 + .0460), oval(.0442, z0 + .0460), oval(.0442, z0 + .0280), oval(.0428, z0 + .0280)], cap=False, mat=YZ, asm=st, bevel=0)
    for g in (-1, 1):
        lib.box(f"strap_ear{g}", xr + .0150 + g * .0045 - .0007, xr + .0150 + g * .0045 + .0007, YB + .0430, YB + .0580, z0 + .0285, z0 + .0455, mat=YZ, asm=st, bevel=.0003)
    T.bolt("strap_bolt", (xr + .0150 + .0052, YB + .0510, z0 + .0370), X1, .010, st, h=.0040, washer=.0060, shank=.0029, L=.0160)
    a = Asm("fluid_reservoir", "Brake fluid reservoir", "ancillaries", parent=st, out=(0, 0, 1))
    W = .0013
    sec = [oval(.0330, z0), oval(.0380, z0 + .0015), oval(.0400, z0 + .0060), oval(.0426, z0 + .0470), oval(.0445, z0 + .0495), oval(.0462, z0 + .0530), oval(.0466, z0 + .0560), oval(.0480, z0 + .0564), oval(.0480, z0 + .0604), oval(.0470, z0 + .0610),
           oval(.0487, z0 + .0990), oval(.0495, z0 + .1010), oval(.0487, z0 + .1020), oval(.0480 - W, z0 + .1010), oval(.0472 - W, z0 + .0840), oval(.0455, z0 + .0800), oval(.0300, z0 + .0800)]
    lib.boolean_cut(lib.loft("reservoir_shell", sec, mat="tank_plastic", asm=a, bevel=0, smooth=40), [lib.cyl("q", (xr, YB, z0 + .0560), (xr, YB, z0 + .0900), .0185, seg=48)])      # opening under the neck
    lib.lathe("reservoir_neck", [(.0185, 0), (.0215, 0), (.0215, .0150), (.0185, .0150)], origin=(xr, YB, z0 + .0798), axis=Z1, seg=48, closed=True, mat="tank_plastic", asm=a)
    for k, (x, y) in enumerate(((.0320, .0180), (.0320, -.0150))):
        lib.lathe(f"reservoir_outlet{k}", [(0, -.002), (.0055, -.002), (.0055, .0030), (.0040, .0040), (.0040, .0130), (.0050, .0140), (.0040, .0190), (.0026, .0190), (.0026, .0040), (0, .0040)], origin=(xr + x + .0050, YB + y, z0 + .0120), axis=X1, seg=24, mat="tank_plastic", asm=a)
    lib.lathe("reservoir_nipple", [(0, -.002), (.0032, -.002), (.0032, .0110), (.0040, .0118), (.0028, .0170), (0, .0170)], origin=(xr + .0150, YB + .0475, z0 + .0700), axis=Y1, seg=20, mat="tank_plastic", asm=a)
    # 2 lid with grip ribs, 3 gasket, 4 strainer
    c = Asm("reservoir_lid", "Reservoir lid", "ancillaries", parent=a, info={"Diameter": "50 mm"}, out=(0, 0, 1))
    zl = z0 + .0865
    gear = [((.0250 if k % 4 < 2 else .0238) * math.cos(2 * math.pi * k / 144), (.0250 if k % 4 < 2 else .0238) * math.sin(2 * math.pi * k / 144)) for k in range(144)]
    T.pl("lid_grip", gear, (xr, YB, zl), X1, Y1, 0, .0118, holes=[(0, 0, .0220)], n=Z1, mat=PB, asm=c, bevel=.0004)
    lib.lathe("lid_top", [(0, .0098), (.0222, .0098), (.0240, .0118), (.0236, .0140), (.0205, .0142), (.0190, .0130), (.0080, .0130), (.0070, .0142), (0, .0142)], origin=(xr, YB, zl), axis=Z1, seg=60, mat=PB, asm=c)
    for q in range(28):
        t = 2 * math.pi * q / 28
        lib.box(f"lid_mark{q}", xr + .0135 * math.cos(t) - .0004, xr + .0135 * math.cos(t) + .0004, YB + .0135 * math.sin(t) - .0004, YB + .0135 * math.sin(t) + .0004, zl + .0128, zl + .0133, mat=PB, asm=c, bevel=0)
    s = Asm("reservoir_strainer", "Reservoir strainer and gasket", "ancillaries", parent=a, out=(0, 0, 1))
    lib.ring("lid_gasket", (xr, YB, z0 + .0956), (xr, YB, z0 + .0963), .0214, .0165, seg=48, mat="rubber", asm=s)
    ms = lib.lathe("strainer", [(.0212, .0003), (.0180, .0003), (.0172, -.0010), (.0160, -.0190), (.0100, -.0290), (0, -.0310), (0, -.0302), (.0095, -.0282), (.0150, -.0185), (.0163, .0009), (.0212, .0009)][::-1], origin=(xr, YB, z0 + .0946), axis=Z1, seg=40, closed=True, mat="decal_white", asm=s)
    lib.boolean_cut(ms, [lib.cyl("h", (xr, YB, zz), (xr + .03 * math.cos(t), YB + .03 * math.sin(t), zz), .0019, seg=8) for zz in (z0 + .0786, z0 + .0841, z0 + .0896) for t in np.linspace(0, 2 * math.pi, 14, endpoint=False)])
    # 1A cable terminal on the rim
    e = Asm("reservoir_terminal", "Cable terminal", "ancillaries", parent=a, out=(0, 0, 1))
    pr = [(-.0508, z0 + .0930), (-.0508, z0 + .1036), (-.0455, z0 + .1036), (-.0455, z0 + .0950), (-.0462, z0 + .0950), (-.0462, z0 + .1028), (-.0500, z0 + .1028), (-.0500, z0 + .0930)]
    T.pl("terminal_clip", pr, (xr, YB, 0), X1, Z1, -.0070, .0070, n=Y1, mat=YZ, asm=e, bevel=.0002)
    lib.cyl("terminal_stud", (xr - .0540, YB, z0 + .0980), (xr - .0500, YB, z0 + .0980), .0022, seg=6, mat=YZ, asm=e)
    # 19, 21 hoses to the cylinder; 7, 8 overflow
    h = Asm("reservoir_hoses", "Reservoir hoses", "ancillaries", parent=par, info={"Quantity": "2"}, out=(1, 0, .5))
    for k, (o, d) in enumerate(ends):
        q = Vector((xr + .0320 + .0110, YB + (.0180, -.0150)[k], z0 + .0120))
        e1 = o + d * .0085
        L = (.034, .052)[k]
        t = np.linspace(0, 1, 36)[:, None]
        A, E, da, db = np.array(bent(q)), np.array(e1), np.array([math.cos(TILT), 0, -math.sin(TILT)]) * L * 1.4, np.array(d) * L
        pts = (1 - t) ** 3 * A + 3 * (1 - t) ** 2 * t * (A + da) + 3 * (1 - t) * t ** 2 * (E + db) + t ** 3 * E
        lib.tube(f"reservoir_hose{k}", [tuple(p) for p in pts], .00625, seg=20, mat="rubber_hose", asm=h)
    v = Asm("overflow_hose", "Reservoir overflow hose", "ancillaries", parent=par, out=(.3, 1, .5))
    x, y, z = xr + .0150, YB + .0560, z0 + .0700
    xo, yo = .1800, -.1440
    pts = T.smooth_path([tuple(bent((x, y, z))), tuple(bent((x, y + .0160, z + .0010))), (x + .0400, y + .0290, z - .0190), (x + .0640, y + .0280, z - .0520), (xo, yo + .0080, z - .1000), (xo, yo + .0030, z - .1500), (xo, yo, z - .2100), (xo, yo, ZF + .0100)], 8)
    lib.tube("overflow_hose", pts, .0036, seg=14, mat="rubber_hose", asm=v)
    lib.ring("overflow_sleeve", (xo, yo, ZF + .0092), (xo, yo, ZF + .0272), .0052, .0034, seg=20, mat="rubber", asm=v)
    return a


NIPPLE = B.NIPPLE


def overflow_pipe():
    """8: pipe 5 x 3 mm that carries the overflow through the shelf and out below the car."""
    a = Asm("overflow_pipe", "Reservoir overflow pipe", "ancillaries", info={"Size": "5 x 3 mm"}, out=(0, 0, -1))
    (xi, yi), (x, y) = B.OVERFLOW, B.OVERFLOW_OUT
    z0, z1 = float(B.shelf0(xi)), float(B.pan(x))
    pts = T.smooth_path([(xi, yi, z0 + .0170), (xi, yi, z0), (xi, yi, z0 - .0250), (xi, yi - .0050, z0 - .0600), (x, y, z0 - .1100), (x, y, z1 + .0500), (x, y, z1), (x, y, z1 - .0240)], 8)
    lib.tube("overflow_pipe", pts, .0025, seg=16, mat="tank_plastic", asm=a)
    lib.lathe("overflow_grommet", [(.0026, -.0050), (.0068, -.0050), (.0068, -.0016), (.0046, -.0014), (.0046, .0008), (.0066, .0012), (.0052, .0060), (.0026, .0060)], origin=(x, y, z1), axis=(0, 0, 1), seg=28, closed=True, mat="rubber", asm=a)


def vacuum(par, q, el):
    """16: moulded hose from the check valve to the nipple in the floor, 17 clamps."""
    a = Asm("vacuum_hose", "Brake booster vacuum hose", "ancillaries", parent=par, out=(.5, .6, .8))
    e, n = Vector((NIPPLE[0], NIPPLE[1], float(B.shelf0(NIPPLE[0])) + .0014)), Vector((-B.SLOPE, 0, 1)).normalized()
    q, el = Vector(q), Vector(el)
    t = e + n * .1300
    pts = [q + el * .0110, q + el * .0300, q + el * .0620, Vector((q.x * .6 + t.x * .4, q.y * .42 + t.y * .58, t.z + .0360)), t + n * .0130 + Vector((0, -.0060, 0)), e + n * .0900, e + n * .0560, e + n * .0274]
    lib.tube("vacuum_hose", T.smooth_path(pts, 8), .0095, seg=24, mat="rubber_hose", asm=a)
    lib.lathe("vacuum_nipple", [(.0044, -.0300), (.0062, -.0280), (.0062, -.0020), (.0200, -.0015), (.0215, .0003), (.0200, .0022), (.0064, .0030), (.0062, .0400), (.0050, .0430), (.0044, .0430)], origin=tuple(e), axis=tuple(n), seg=36, closed=True, mat=PB, asm=a)
    k = Asm("vacuum_clamps", "Vacuum hose clamps", "ancillaries", parent=a, info={"Quantity": "2"}, out=(0, .6, .8))
    clamp("vacuum_clamp0", Vector(q) + el * .0190, el, .0095, k, up=(1, 0, 0))
    clamp("vacuum_clamp1", e + n * .0360, n, .0095, k, up=(0, 1, 0))
    vacuum_line(e, n)


def vacuum_line(e, n):
    """16A and 16B: hoses at both ends of the pipe in the tunnel, 17 clamps; the figure shows the order, the way under the cross tube is estimated [E]."""
    a = Asm("vacuum_line", "Brake booster vacuum line", "ancillaries", out=(0, -.2, -1))
    X = Vector((1, 0, 0))
    # pipe: part of the tunnel, a stub at either end
    P = [Vector(p) for p in ((.3900, -.0220, .3040), (.4300, -.0240, .3000), (.5200, -.0290, .2830), (.6000, -.0350, .2660), (.7000, -.0350, .2620), (1.2000, -.0350, .2610), (1.5000, -.0350, .2590), (1.6200, -.0350, .2600), (1.6700, -.0380, .2620))]
    lib.tube("vacuum_pipe", T.smooth_path(P, 8), .0062, seg=20, mat="line_steel", asm=a)
    A = [e - n * .0068, e - n * .0200, e - n * .0360, Vector((.2370, -.0800, .4200)), Vector((.2400, -.0720, .3900)), Vector((.2620, -.0480, .3560)), Vector((.3000, -.0230, .3240)), Vector((.3400, -.0215, .3110)), Vector((.3700, -.0215, .3065)), Vector((.4150, -.0232, .3012))]
    lib.tube("vacuum_hose16A", T.smooth_path(A, 8), .0095, seg=22, mat="rubber_hose", asm=a)
    m = Vector(C.to_car(C.VAC34))
    g = (Vector(C.to_car(tuple(Vector(C.VAC34) + Vector(C.VAC34_D)))) - m).normalized()
    B2 = [Vector((1.6430, -.0357, .2605)), Vector((1.6900, -.0420, .2640)), Vector((1.7250, -.0600, .2680)), Vector((1.7600, -.0760, .2680)), Vector((1.8150, -.0850, .2660)), Vector((1.8750, -.1180, .2790)), Vector((1.9650, -.1560, .3140)),
          Vector((2.0550, -.2000, .3580)), Vector((2.1450, -.2360, .3920)), Vector((2.2200, -.2760, .4260)), Vector((2.2850, -.3060, .4440)), m + g * .0700 + Vector((-.0060, 0, 0)), m + g * .0350, m + g * .0120]
    lib.tube("vacuum_hose16B", T.smooth_path(B2, 8), .0095, seg=22, mat="rubber_hose", asm=a)
    k = Asm("vacuum_line_clamps", "Vacuum line clamps", "ancillaries", parent=a, info={"Quantity": "4"}, out=(0, 0, -1))
    clamp("vacuum_clamp2", e - n * .0170, n, .0095, k, up=(0, -1, 0))
    clamp("vacuum_clamp3", (.4030, -.0225, .3025), (P[1] - P[0]), .0095, k, up=(0, 0, 1))
    clamp("vacuum_clamp4", (1.6580, -.0370, .2614), X, .0095, k, up=(0, 0, -1))
    clamp("vacuum_clamp5", m + g * .0220, g, .0095, k, up=(-1, 0, 0))


# ------------------------------------------------------------------------------------------------ 604-05
DIST_F = (.2560, B.Y_DROP[0], .2612)                             # on the floor of the box under the shelf
ELBOW = (.2850, -.0520, .2740)                               # ahead of the opening into the tunnel
X_DROP = B.X_DROP                                             # lines 8 and 9 come down along the wall of the footwell


def block(name, c, d, a, ears=()):
    """Brass distributor: round body along z and a boss toward every port."""
    c = Vector(c)
    obs = [lib.cyl("d", tuple(c - Vector((0, 0, .0085))), tuple(c + Vector((0, 0, .0085))), .0085, seg=32, edge=.001)]
    obs += [lib.cyl("d", tuple(c), tuple(c + Vector(e).normalized() * .0150), .0072, seg=24, edge=.0008) for e in d]
    return T.cast(name, obs, a, "brass", voxel=.0010, it=3)


def clip13(name, c, axis, up, a):
    """Horseshoe clip that holds the hose's end in its bracket."""
    c, w, u = Vector(c), Vector(axis).normalized(), Vector(up).normalized()
    v = w.cross(u)
    q = [(-.0140, -.0100, .002), (.0140, -.0100, .002), (.0140, .0120, .002), (.0052, .0120, .001), (.0052, 0, .005), (-.0052, 0, .005), (-.0052, .0120, .001), (-.0140, .0120, .002)]
    T.pl(name, lib.fillet2d(q, .002, 5), c, v, u, 0, .0012, n=w, mat="zinc", asm=a, bevel=.0002)
    T.pl(name + "_lip", [(-.0140, 0), (.0140, 0), (.0140, .0062), (-.0140, .0062)], c - u * .0100, v, w, 0, .0011, mat="zinc", asm=a, bevel=.0002)


def spring5(name, c, axis, up, a):
    """Angled spring plate 5 / 11 under the union."""
    c, w, u = Vector(c), Vector(axis).normalized(), Vector(up).normalized()
    v = w.cross(u)
    T.pl(name, lib.fillet2d([(-.0100, -.0110, .002), (.0100, -.0110, .002), (.0100, .0130, .002), (-.0100, .0130, .002)], .002, 4), c, v, u, 0, .0009, n=w, holes=[(0, 0, .0056)], mat="zinc", asm=a, bevel=.0002)
    T.pl(name + "_leaf", [(-.0050, 0), (.0050, 0), (.0040, .0170), (-.0040, .0170)], c + u * .0126, v, (w * .9 + u * .43), 0, .0008, mat="zinc", asm=a, bevel=.0002)


def sleeve(name, p, q, a, r=.0050):
    lib.ring(name, p, q, r, R_LINE + .0001, seg=20, mat="rubber", asm=a)


def front_lines(cyl_out):
    a = Asm("front_distributor", "Brake line distributor, front", "ancillaries", out=(0, 0, 1))
    c = Vector(DIST_F)
    block("distributor_f", c, ((1, 0, 0), (0, -1, 0), (0, 1, 0)), a)
    T.bolt("distributor_f_bolt", tuple(c + Vector((0, 0, .0085))), Z1, .010, a, h=.0040, washer=.0062, shank=.0029, L=.0280)
    T.nut("distributor_f_nut", (c.x, c.y, c.z - .0100), (0, 0, -1), .010, a, h=.0050, bore=.0030, washer=.0060)
    el = Vector(ELBOW)
    e = Asm("rear_line_elbow", "Angled pipe to the rear line", "ancillaries", out=(0, 0, 1))
    T.cast("line_elbow", [lib.cyl("q", tuple(el), tuple(el + Vector((0, 0, .0170))), .0080, seg=32, edge=.0010), lib.cyl("q", tuple(el), tuple(el + Vector((.0170, 0, 0))), .0080, seg=32, edge=.0010), lib.sphere("q", tuple(el), .0080)], e, "brass", voxel=.0010, it=2)
    # 8, 9 master cylinder -> distributor and elbow
    b = Asm("connecting_lines", "Lines from the master cylinder", "ancillaries", info={"Quantity": "2"}, out=(0, 0, 1))
    o0, o1 = cyl_out
    u = (LAY.to_3x3() @ Vector((0, .6, .8))).normalized()
    (y8, y9), xd = B.Y_DROP, X_DROP
    line("line8", [o0, o0 + u * .0420, (o0.x * .5 + xd * .5, y8 - .0200, o0.z + .0400), (xd, y8, o0.z + .0080), (xd, y8, .3400), (xd, y8, c.z), c + Vector((.0150, 0, 0))], b)
    line("line9", [o1, o1 + u * .0520, (o1.x * .5 + xd * .5, y9 - .0200, o1.z + .0560), (xd, y9, o1.z + .0100), (xd, y9, .3750), (el.x, el.y, .3180), el + Vector((0, 0, .0170))], b)
    # 10-13 dual clip on the wall of the footwell
    k = Asm("dual_line_clip", "Dual line clip", "ancillaries", parent=b, out=(-1, 0, .3))
    ym, zm, xw = (y8 + y9) / 2, .4200, xd - R_LINE
    T.pl("dual_clip", lib.fillet2d([(-.0110, -.0060, .002), (.0290, -.0060, .002), (.0290, .0060, .002), (-.0110, .0060, .002)], .002, 4), (xw, ym, zm), Y1, Z1, -.0013, 0, n=X1, holes=[(.0205, 0, .0033)], mat="zinc", asm=k, bevel=.0003)
    for g, w in ((-.0110, .0012), (0, .0010), (.0125, .0070)):
        lib.box(f"dual_clip_rib{g}", xw - .0004, B.X_WALL - .0012, ym + g - w / 2, ym + g + w / 2, zm - .0058, zm + .0058, mat="zinc", asm=k, bevel=.0002)
    T.bolt("dual_clip_bolt", (xw - .0013, ym + .0205, zm), (-1, 0, 0), .010, k, h=.0040, washer=.0055, shank=.0029, L=.0220)
    T.nut("dual_clip_nut", (B.X_WALL + .0002, ym + .0205, zm), X1, .010, k, h=.0050, bore=.0030)
    # 1, 2 to the wheels, 3 hoses, 4 clips, 5 springs, 6 lines to the callipers
    for sd, s, nm in SIDES:
        xb, yb, zb = F_BRACKET
        l = Asm("brake_line_f_" + sd, "Brake line, front " + nm, "ancillaries", out=(0, 0, 1))
        p0 = c + Vector((0, s * .0150, 0))
        end = Vector((xb, s * (yb - .0060), zb))
        y1 = (.0600, .1200) if s > 0 else (.1550, .2100)                # along the wall, under the shelf, over the hump, then outside the luggage compartment
        pts = [p0, (c.x, s * y1[0], c.z), (xd, s * y1[1], .3500), (xd, s * .4040, .3500), (.2620, s * .4040, .4120), (.0000, s * .4040, .4080), (-.0600, s * .4100, .3960), (-.1080, s * .4400, .4150), (xb, s * .4400, zb), end]
        line("line_f_" + sd, pts, l)
        for j, (p, q) in enumerate(((pts[5], pts[6]),) if s < 0 else ((pts[1], pts[2]), (pts[5], pts[6]))):                 # 19: three protective tubes
            p, q = Vector(p), Vector(q)
            m = (p + q) / 2
            d = (q - p).normalized()
            sleeve(f"line_f_sleeve_{sd}{j}", m - d * .0145, m + d * .0145, l)
        ax = strut_axis(s)
        B0 = Vector(Y3(C.P_BALL_F, s))
        f = (Vector((-1, 0, 0)) - ax * -ax.x).normalized()
        hole = B0 + ax * .2350 + f * .0405
        h = Asm("brake_hose_f_" + sd, "Brake hose, front " + nm, "ancillaries", info={"Length": "300 mm"}, out=(0, s, .3))
        hose("hose_f_" + sd, (xb, s * (yb + .0012), zb), (0, s, 0), hole + ax * .0012, ax, .300, h)
        k = Asm("hose_clips_f_" + sd, "Brake hose clips, front " + nm, "ancillaries", parent=h, out=(-1, 0, .3))
        clip13("hose_clip_f_" + sd, (xb, s * (yb - .0024), zb), (0, s, 0), Z1, k)
        spring5("hose_spring_f_" + sd, hole - ax * .0022, ax, f, k)
        cal = Side(0.0, s, 180)
        port = Vector(cal.p(*FRONT["port"], FRONT["y"][0] - .0022))
        w = Asm("calliper_line_f_" + sd, "Line to the front calliper, " + nm, "ancillaries", out=(-1, 0, .3))
        p = hole - ax * .0140
        line("line6_" + sd, [p, p - ax * .0240, (-.0560, s * .5700, .3900), (-.1000, s * .5850, .3850), (port.x, s * .6000, port.z), port], w)


def rear_lines():
    a = Asm("rear_brake_line", "Brake line to the rear axle", "ancillaries", out=(0, 0, -1))
    el = Vector(ELBOW)
    D = Vector((1.7290, .0500, .3830))                      # under the rear end of the tunnel, where the lines of both sides run together [F 291, 292]
    pts = [el + Vector((.0170, 0, 0)), (.3300, el.y, el.z), (.4200, -.0440, .2500), (.5400, -.0400, .2440), (.6900, -.0400, .2440), (.9000, -.0400, .2440), (1.5400, -.0400, .2440), (1.6560, -.0060, .2560), (1.6850, .0330, .3130), (1.6970, .0500, .3480), (1.7040, .0500, .3780),
           D + Vector((-.0150, 0, 0))]
    line("line_rear", pts, a, fillet=.030)
    s = Asm("line_grommets", "Rubber sleeves of the brake lines", "ancillaries", parent=a, info={"Quantity": "2"}, out=(0, 0, 1))
    q0, q1 = Vector(pts[2]), Vector(pts[3])
    dv = (q1 - q0).normalized()
    m = Vector(pts[1]).lerp(q0, .55)
    d1 = (q0 - Vector(pts[1])).normalized()
    prof = [(.0024, -.0125), (.0062, -.0125), (.0075, -.0105), (.0062, -.0085), (.0062, -.0050), (.0075, -.0030), (.0062, -.0010), (.0062, .0040), (.0070, .0060), (.0050, .0120), (.0024, .0125)]
    lib.lathe("line_grommet0", prof, origin=tuple(m), axis=tuple(d1), seg=28, closed=True, mat="rubber", asm=s)
    T.clip_ring("line_grommet_clamp0", tuple(m + d1 * .0015), tuple(d1), .0068, s)
    lib.lathe("line_grommet1", prof, origin=(.7050, -.0400, .2440), axis=X1, seg=28, closed=True, mat="rubber", asm=s)
    T.clip_ring("line_grommet_clamp1", (.7065, -.0400, .2440), X1, .0068, s)
    p = Vector((1.5000, -.0400, .2440))
    sleeve("line_rear_sleeve", p - Vector((.0110, 0, 0)), p + Vector((.0110, 0, 0)), a)
    c = Asm("rear_distributor", "Brake line distributor, rear", "ancillaries", out=(.3, 0, -1))
    block("distributor_r", D, ((-1, 0, 0), (0, -1, 0), (0, 1, 0)), c)
    T.bolt("distributor_r_bolt", tuple(D + Vector((0, 0, -.0085))), (0, 0, -1), .010, c, h=.0040, washer=.0062, shank=.0029, L=.0260)
    for sd, s, nm in SIDES:
        P, d0 = Vector(Y3(R_BRACKET, s)), Vector((.500, s * .866, 0))
        l = Asm("brake_line_r_" + sd, "Brake line, rear " + nm, "ancillaries", out=(0, s, -1))
        p0 = D + Vector((0, s * .0150, 0))
        y0 = p0.y + s * .0220
        pts = [p0, (D.x, y0, D.z), (1.7360, s * .0980, .3810), (1.7600, s * .1160, .3740), (1.7920, s * .1190, .3712), (1.8360, s * .1260, .3610), (1.8620, s * .1350, .3515), (1.9280, s * .1730, .3490), P - d0 * .0450, P - d0 * .0060]
        line("line_r_" + sd, pts, l, fillet=.010)
        m, d = Vector(pts[6]).lerp(Vector(pts[7]), .5), (Vector(pts[7]) - Vector(pts[6])).normalized()
        sleeve("line_r_sleeve_" + sd, m - d * .0110, m + d * .0110, l)
        h = Asm("brake_hose_r_" + sd, "Brake hose, rear " + nm, "ancillaries", info={"Length": "240 mm"}, out=(0, s, -1))
        lug, w = Vector(Y3(ARM_LUG, s)), Vector(Y3(LUG_AXIS, s))
        hose("hose_r_" + sd, P + d0 * .0014, d0, lug - w * .0060, -w, .240, h, sag=(-2, .5 * s, .6))          # over the heater control box's flange, clear by 5
        k = Asm("hose_clips_r_" + sd, "Brake hose clips, rear " + nm, "ancillaries", parent=h, out=(0, 0, -1))
        clip13("hose_clip_r_" + sd, lug + w * .0052, w, (0, 0, -1), k)
        spring5("hose_spring_r_" + sd, P - d0 * .0024, d0, (0, 0, -1), k)
        cal = Side(C.WHEELBASE, s, ANG_R)
        port = Vector(cal.p(*REAR["port"], REAR["y"][0] - .0022))
        q = Asm("calliper_line_r_" + sd, "Line to the rear calliper, " + nm, "ancillaries", out=(0, 0, 1))
        line("line14_" + sd, [lug + w * .0140, lug + w * .0420, (2.1360, s * .4700, .3060), (2.1440, s * .5250, .3700), (port.x, s * .5550, port.z), port], q)


def body_side(shell):
    """What belongs to the body: brackets of the four hoses, passages in the luggage compartment's floor."""
    ob = {p.name: p for x in lib.ASSEMBLIES for p in x.parts}
    wl, pn = ob.get("footwell_front"), ob.get("steering_housing_panel")
    if wl:
        lib.boolean_cut(wl, [lib.cyl("k", (.29, DIST_F[1] + .00575 + .0205, .42), (.33, DIST_F[1] + .00575 + .0205, .42), .0034, seg=20)])
    if pn:
        lib.boolean_cut(pn, [lib.cyl("k", (DIST_F[0], DIST_F[1], .23), (DIST_F[0], DIST_F[1], .27), .0034, seg=20)])
    x, y, z = F_BRACKET
    for sd, s, _ in SIDES:
        q = [(x - .0170, z - .0170, .004), (x + .0170, z - .0170, .004), (x + .0170, z + .0170, .004), (x - .0170, z + .0170, .004)]
        T.pl("hose_bracket_f_" + sd, lib.fillet2d(q, .004, 4), (0, s * y, 0), X1, Z1, -.0012, .0012, n=(0, s, 0), holes=[(x, z, .0058)], mat="underseal", asm=shell, bevel=.0003)
        for g in (-1, 1):
            lib.box(f"hose_bracket_f_side_{sd}{g}", x + g * .0170 - .0011, x + g * .0170 + .0011, *sorted((s * .4306, s * (y + .0012))), z - .0170, z + .0170, mat="underseal", asm=shell, bevel=.0003)
        P, d0 = Vector(Y3(R_BRACKET, s)), Vector((.500, s * .866, 0))
        T.pl("hose_bracket_r_" + sd, lib.fillet2d([(-.0140, -.0140, .008), (.0140, -.0140, .008), (.0160, .0192, .001), (-.0160, .0192, .001)], .008, 5), P, Vector((-d0.y, d0.x, 0)), Z1, -.0012, .0012, n=d0,
             holes=[(0, 0, .0058)], mat="underseal", asm=shell, bevel=.0003)


def build():
    b, q, el = booster()
    bracket()
    m, ends = master_cylinder(b)
    reservoir(b, ends)
    lay(("reservoir_strap",), bent_matrix(), skip=("strap_leg",))
    lay(("brake_booster", "booster_bracket"), LAY)
    overflow_pipe()
    vacuum(b, LAY @ Vector(q), LAY.to_3x3() @ Vector(el))
    front_lines([LAY @ Vector((x, YB + .0162, ZB + .0216)) for x in OUTLETS])
    rear_lines()
    shell = next((o for o in lib.ASSEMBLIES if o.key == "body_shell"), None)
    if shell:
        body_side(shell)
