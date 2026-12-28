"""Porsche 911 SC (1983, USA): what runs from the cabin through the tunnel to the gearbox, the engine and the rear brakes.

702-00/16 clutch cable, 701-05/45 the two cables of the parking brake, 701-05/51 wire pulls of the heater in their guides 54,
702-10/7 throttle rod in the tunnel, 12 its reverse lever on the gearbox and 16 the rod to the engine.
The ways were found and measured on the built car (clearance of every line to the parts around it), the ends are the parts they hang on.
"""
import math
import bpy
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from .levers import PULL, XP, XP_EQ, ZP
from .panel import round_poly
from .pedals import CLEVIS, THROTTLE

HOOK = Vector((2.3560, -.0690, .2085))                       # hook of the clutch lever and the abutment on the bell, in the car
ABUT = Vector((2.2130, -.0710, .1905))


def way(pts, n=14):
    return [Vector(p) for p in T.smooth_path([tuple(p) for p in pts], n)]


def cable(name, pts, r, asm, mat="rubber", seg=14, n=14):
    P = way(pts, n)
    return lib.tube(name, [tuple(p) for p in P], r, seg=seg, mat=mat, asm=asm)


def clutch():
    a = Asm("clutch_cable", "Clutch cable", "interior", info={"From": "Pedal shaft", "To": "Lever on the gearbox"}, out=(0, -.4, 1))
    y, z = -.0740, .2620
    c = CLEVIS
    T.pl("cc16b_l", round_poly([(-.0070, -.0060), (.0240, -.0060), (.0240, .0060), (-.0070, .0060)], .003, 4), (c.x, c.y - .0066, c.z), (1, 0, -.18), (.18, 0, 1), 0, .0020, n=(0, 1, 0), mat="zinc", asm=a)
    T.pl("cc16b_r", round_poly([(-.0070, -.0060), (.0240, -.0060), (.0240, .0060), (-.0070, .0060)], .003, 4), (c.x, c.y + .0046, c.z), (1, 0, -.18), (.18, 0, 1), 0, .0020, n=(0, 1, 0), mat="zinc", asm=a)
    d = Vector((1, 0, -.18)).normalized()
    q = c + d * .0240
    lib.cyl("cc16b_neck", tuple(q - d * .0030), tuple(q + d * .0100), .0066, seg=6, edge=.0005, mat="zinc", asm=a)
    lib.cyl("cc16c_bolt", (c.x, c.y - .0095, c.z), (c.x, c.y + .0095, c.z), .0030, seg=18, edge=.0004, mat="steel_brushed", asm=a)
    lib.ring("cc16c_clip", (c.x, c.y + .0070, c.z), (c.x, c.y + .0080, c.z), .0052, .0029, seg=20, mat="steel_dark", asm=a)
    T.nut("cc16_nutf", q + d * .0101, d, .010, a, h=.0045, bore=.0031)
    e = Vector((.5050, y, z))
    lib.tube("cc16_inner", [tuple(q + d * .0080), tuple(q + d * .0400), tuple(e + Vector((-.0100, 0, .0010))), tuple(e)], .0020, seg=10, fillet=.02, mat="steel_brushed", asm=a)
    lib.cyl("cc16_seat", tuple(e - Vector((.0020, 0, 0))), tuple(e + Vector((.0260, 0, 0))), .0075, seg=24, edge=.0008, mat="zinc", asm=a)
    P = [e + Vector((.0200, 0, 0)), (.7000, y, z), (1.1000, y, z), (1.5500, y, z), (1.6400, y, .2560), (1.8000, -.0820, .2360), (2.0640, -.0960, .2060), (2.1500, -.0830, .1935), ABUT - Vector((.0260, 0, 0))]
    cable("cc16_sheath", P, .0053, a)
    T.bellows("cc17_bellows", (1.6420, y, .2558), (1.6800, -.0755, .2513), .0110, .0076, 5, a)
    lib.cyl("cc17_clamp", (1.6370, y, .2562), (1.6420, y, .2558), .0120, seg=28, edge=.0006, mat="zinc", asm=a)
    X = Vector((1, 0, 0))
    lib.cyl("cc16_adjuster", tuple(ABUT - X * .0280), tuple(ABUT + X * .0330), .0038, seg=20, edge=.0004, mat="zinc", asm=a)
    T.thread("cc16_thread", tuple(ABUT - X * .0200), tuple(ABUT + X * .0320), .0041, a)
    for k, (p, s) in enumerate(((ABUT + X * .0168, 1), (ABUT - X * .0014, -1))):
        T.nut(f"cc16a_{k}", p, X * s, .013, a, h=.0060, bore=.0041)
    lib.tube("cc16_wire", [tuple(ABUT + X * .0320), tuple(HOOK + Vector((.0040, 0, 0)))], .0018, seg=10, mat="steel_brushed", asm=a)
    lib.cyl("cc16_ball", tuple(HOOK + Vector((.0030, 0, 0))), tuple(HOOK + Vector((.0110, 0, 0))), .0050, seg=20, edge=.0010, mat="steel_brushed", asm=a)


LEFT = [(1.2550, .0490, .2730), (1.3400, .0480, .2720), (1.4000, .0460, .2700), (1.4800, .0400, .2500), (1.5100, .0280, .2360), (1.5400, .0100, .2300), (1.5900, -.0450, .2325), (1.6500, -.0850, .2380), (1.7000, -.1200, .2500), (1.7600, -.1900, .2840), (1.8000, -.2400, .2880), (1.9500, -.3550, .2900), (2.1000, -.5050, .3140)]
RIGHT = [(1.2550, .0610, .2620), (1.4000, .0600, .2620), (1.5500, .0580, .2610), (1.6200, .0600, .2615), (1.7000, .1000, .2770), (1.7700, .1880, .2840), (1.8000, .2380, .2880), (1.9120, .3300, .2880), (2.1000, .4900, .3110)]


def strap(sd, s, a):
    """58 suspension strap of the cable on the trailing arm with 59, 60."""
    sh = bpy.data.objects[f"pb45{sd}_sheath"]
    p = Vector((1.9440, -.3160, .2790)) if s < 0 else Vector((1.9330, .3060, .2800))              # nearest point of the arm
    V = np.array([v.co[:] for v in sh.data.vertices])
    q = V[np.argsort(np.linalg.norm(V - np.array(p), axis=1))[:1]][0]
    near = V[np.linalg.norm(V - q, axis=1) < .0220]
    ax = np.linalg.svd(near - near.mean(0))[2]
    k = (near - q) @ ax.T
    k = k[np.abs(k[:, 0]) < .0130]
    t = Vector(ax[0]).normalized()
    c = Vector(q + ax[1] * (k[:, 1].min() + k[:, 1].max()) / 2 + ax[2] * (k[:, 2].min() + k[:, 2].max()) / 2)
    d = (p - c)
    d = (d - t * d.dot(t))
    L = d.length
    d.normalize()
    b = Asm(f"hand_brake_strap_{sd}", "Strap of the parking brake cable", "interior", parent=a, info={"Fixed with": "Bolt M 6 x 12"}, out=(0, s, 0))
    lib.ring(f"pb58{sd}_loop", tuple(c - t * .0060), tuple(c + t * .0060), .0066, .0052, seg=32, mat="zinc_yellow", asm=b)
    w = t.cross(d)
    T.pl(f"pb58{sd}_leg", [(.0058, .0052), (L, .0052), (L, .0066), (.0058, .0066)], c, d, w, -.0060, .0060, n=tuple(t), mat="zinc_yellow", asm=b)
    T.pl(f"pb58{sd}_foot", round_poly([(.0052, -.0070), (.0230, -.0070), (.0230, .0070), (.0052, .0070)], .004, 5), c + d * L, w, t, -.0014, 0, n=tuple(d), mat="zinc_yellow", asm=b)
    T.bolt(f"pb59{sd}_bolt", c + d * (L - .0014) + w * .0145, -d, .010, b, h=.0040, washer=.0060, shank=.0029, L=.0100)


def hand_brake():
    for s, sd, P in ((-1, "L", LEFT), (1, "R", RIGHT)):
        a = Asm(f"hand_brake_cable_{sd}", f"Parking brake cable, {'left' if s < 0 else 'right'}", "interior", info={"To": "Shoes in the rear brake disc"}, out=(0, s * .5, 1))
        e = Vector((XP_EQ[0], s * .0200, XP_EQ[1]))
        X = Vector((1, 0, 0))
        T.castle(f"pb47{sd}", e - X * .0070, -X, .010, a, h=.0075, bore=.0031)
        lib.ring(f"pb49{sd}_0", tuple(e - X * .0086), tuple(e - X * .0070), .0062, .0033, seg=24, mat="zinc", asm=a)
        T.cotter(f"pb48{sd}", e - X * .0122, (0, 1, 0), (0, 0, 1), .0036, a, wire=.0008)
        lib.cyl(f"pb45{sd}_end", tuple(e - X * .0170), tuple(e + X * .0200), .0029, seg=16, edge=.0004, mat="zinc", asm=a)
        t0 = e + X * .0230
        d = (Vector(P[0]) - t0).normalized()
        lib.tube(f"pb50{sd}", [tuple(e + X * .0075), tuple(t0), tuple(t0 + d * .0400)], .0048, seg=18, fillet=.02, mat="zinc", asm=a)
        cable(f"pb45{sd}_sheath", [t0 + d * .0380, *P, (2.1700, s * .5620, .3185)], .0050, a)
        strap(sd, s, a)
        lib.cyl(f"pb45{sd}_sleeve", (2.1560, s * .5480, .3178), (2.1760, s * .5700, .3188), .0075, seg=24, edge=.0008, mat="zinc", asm=a)
        g = Vector((2.2020, s * .6240, .3160))
        lib.tube(f"pb45{sd}_wire", [(2.1740, s * .5680, .3187), (2.1960, s * .6000, .3180), tuple(g)], .0020, seg=10, fillet=.01, mat="steel_brushed", asm=a)
        for w in (-1, 1):
            lib.box(f"pb45{sd}_eye{w}", g.x + w * .0034 - .0008, g.x + w * .0034 + .0008, *sorted((g.y - s * .0020, g.y + s * .0130)), g.z - .0042, g.z + .0042, mat="zinc", asm=a, bevel=.0004)
        lib.box(f"pb45{sd}_eyeb", g.x - .0042, g.x + .0042, *sorted((g.y - s * .0050, g.y - s * .0020)), g.z - .0042, g.z + .0042, mat="zinc", asm=a, bevel=.0004)


def heater():
    G = {"L": [(1.4500, .0700, .2725), (1.6100, .0690, .2720), (1.7120, -.0160, .2780), (1.8000, -.0750, .2880), (2.0080, -.2080, .3340), (2.0700, -.3000, .4180), (2.1000, -.3690, .4490)],
         "R": [(1.4500, .0720, .2580), (1.6000, .0720, .2560), (1.8160, .1040, .2840), (2.0200, .2280, .3420), (2.0700, .3000, .4180), (2.1000, .3690, .4490)]}
    for s, sd in ((-1, "L"), (1, "R")):
        a = Asm(f"heater_pull_{sd}", f"Wire pull of the heater, {'left' if s < 0 else 'right'}", "interior", info={"To": "Heater control box"}, out=(0, s * .4, 1))
        P = G[sd]
        cable(f"hp54{sd}", P, .0026, a, mat="zinc", seg=10)
        lib.cyl(f"hp54{sd}_end", (P[0][0] - .0060, *P[0][1:]), (P[0][0] + .0100, *P[0][1:]), .0036, seg=16, edge=.0005, mat="zinc", asm=a)
        d = (Vector(P[-1]) - Vector(P[-2])).normalized()
        lib.lathe(f"hp55{sd}", [(.0024, -.0060), (.0060, -.0060), (.0060, -.0020), (.0044, -.0010), (.0044, .0010), (.0060, .0020), (.0060, .0060), (.0024, .0060)], origin=tuple(Vector(P[-1]) - d * .0100), axis=tuple(d), seg=22, closed=True, mat="rubber", asm=a)
        y0, z0 = P[0][1:]
        # hooked into the short arm of its lever, over the rear bolts of the bracket and down through the keyhole of the tunnel
        hx, hz, yl = XP + PULL[0], ZP + PULL[1], .0275 if s < 0 else .0355
        W = [(1.1570, yl, .3130), (1.1750, yl - .0020, .3040), (1.1950, yl - .0035, .2915), (1.2270, .0260, .2890), (1.2800, .0460, .2880), (1.3300, .0640, .2830)] if s < 0 else [(1.1570, yl, .3130), (1.1750, yl - .0030, .3035), (1.1950, yl - .0050, .2905), (1.2270, .0360, .2880), (1.2800, .0570, .2830), (1.3300, .0710, .2750)]
        lib.tube(f"hp51{sd}_front", [tuple(q) for q in way([(hx + .0060, yl, hz + .0002), (1.1420, yl, .3152), *W, (P[0][0], y0, z0)], 8)], .0010, seg=8, mat="steel_brushed", asm=a)
        lib.tube(f"hp51{sd}_eye", [(hx + .0060, yl, hz + .0002), (hx + .0034, yl - .0026, hz), (hx, yl - .0026, hz), (hx, yl + .0026, hz)], .0010, seg=8, fillet=.0014, mat="steel_brushed", asm=a)
        lib.tube(f"hp51{sd}_rear", [P[-1], tuple(Vector(P[-1]) + d * .0120), (2.1260, s * .3785, .4600)], .0010, seg=8, fillet=.004, mat="steel_brushed", asm=a)


def throttle():
    a = Asm("throttle_rod", "Throttle rod in the tunnel", "interior", info={"From": "Accelerator", "To": "Reverse lever on the gearbox"}, out=(0, -.3, 1))
    b0 = Vector(THROTTLE)
    X = Vector((1, 0, 0))

    def socket(n, p, d, asm):
        d = Vector(d).normalized()
        lib.lathe(n, [(.0052, -.0072), (.0068, -.0072), (.0072, 0), (.0068, .0060), (.0045, .0180), (.0045, .0240), (0, .0240), (0, .0060), (.0052, .0040)], origin=tuple(p), axis=tuple(d), seg=24, closed=True, mat="plastic_black", asm=asm)
        T.nut(n + "_nut", Vector(p) + d * .0242, d, .008, asm, h=.0040, bore=.0031)
        lib.ring(n + "_clip6a", tuple(Vector(p) - d * .0046), tuple(Vector(p) - d * .0034), .0081, .0069, seg=28, mat="steel_dark", asm=asm)                    # 6A wire clip round the socket
        return Vector(p) + d * .0230
    end = Vector((2.0600, -.0955, .4520))
    P = [(.4500, -.0690, .3360), (.5200, -.0620, .3010), (.6000, -.0550, .2745), (.7000, -.0535, .2700), (.9000, -.0535, .2690), (1.2000, -.0535, .2665), (1.5000, -.0535, .2640), (1.5900, -.0530, .2620), (1.6500, -.0520, .2680), (1.7000, -.0490, .3220), (1.7450, -.0520, .3780), (1.8300, -.0720, .4080), (1.9000, -.0880, .4390), (1.9700, -.0950, .4510)]
    r0 = socket("tr6_0", b0, Vector(P[0]) - b0, a)
    cable("tr7_rod", [r0, *P], .0038, a, mat="zinc_yellow", seg=14)
    for k, x in enumerate((.6400, 1.0200, 1.4200)):           # 11 three bushes in the brackets of the tunnel
        lib.lathe(f"tr11_{k}", [(.0040, -.0070), (.0095, -.0070), (.0095, -.0040), (.0070, -.0030), (.0070, .0030), (.0095, .0040), (.0095, .0070), (.0040, .0070)], origin=(x, -.0535, float(np.interp(x, [p[0] for p in P], [p[2] for p in P]))), axis=(1, 0, 0), seg=26, closed=True, mat="plastic_white", asm=a)
    T.bellows("tr10_boot", (1.7780, -.0600, .3915), (1.8160, -.0688, .4040), .0125, .0052, 6, a)
    e = Vector(P[-1])
    d = (end - e).normalized()
    T.nut("tr5_1", e - d * .0040, d, .008, a, h=.0040, bore=.0036)
    lib.cyl("tr9_housing", tuple(e), tuple(e + d * .0340), .0100, seg=32, edge=.0010, mat="rubber", asm=a)
    T.nut("tr5_2", e + d * .0341, d, .008, a, h=.0040, bore=.0031)
    lib.cyl("tr8_extension", tuple(e + d * .0300), tuple(end - d * .0200), .0030, seg=16, mat="zinc_yellow", asm=a)
    socket("tr6_1", end, -d, a)
    # 12 reverse lever on a pin of the gearbox
    b = Asm("throttle_reverse_lever", "Throttle reverse lever on the gearbox", "interior", info={"Sits": "On a pin of the gearbox"}, out=(0, -1, .5))
    c = Vector((2.0600, 0, .3950))
    lib.cyl("rl12_foot", (c.x, -.0690, c.z), (c.x, -.0860, c.z), .0110, seg=32, edge=.0010, mat="case_alu", asm=b)
    lib.cyl("rl12_pin", (c.x, -.0850, c.z), (c.x, -.1790, c.z), .0050, seg=24, edge=.0006, mat="steel_brushed", asm=b)
    lib.ring("rl12_tube", (c.x, -.0990, c.z), (c.x, -.1640, c.z), .0098, .0078, seg=36, mat="black_paint", asm=b)
    for k, (y, s) in enumerate(((-.0990, 1), (-.1640, -1))):
        lib.lathe(f"rl13_{k}", [(.0052, -.0040), (.0118, -.0040), (.0118, 0), (.0077, 0), (.0077, .0240), (.0052, .0240)], origin=(c.x, y, c.z), axis=(0, -s, 0), seg=30, closed=True, mat="plastic_white", asm=b)
    lib.ring("rl14", (c.x, -.1682, c.z), (c.x, -.1698, c.z), .0100, .0052, seg=28, mat="zinc", asm=b)
    T.cotter("rl15", (c.x, -.1735, c.z), (0, 0, 1), (1, 0, 0), .0055, b, wire=.0013)
    h = end.z - c.z
    low = c.z - h
    for k, (y, s, e_) in enumerate(((-.1060, 1, 1), (-.1590, -1, -1))):      # one arm up, one down: the pull becomes a push
        arm = [(q[0], e_ * q[1]) for q in round_poly([(-.0120, -.0110), (.0120, -.0110), (.0130, .0060), (.0070, h + .0060), (-.0070, h + .0060), (-.0130, .0060)], .005, 5)]
        ze = c.z + e_ * h
        T.pl(f"rl12_arm{k}", arm, (c.x, y, c.z), X, (0, 0, 1), -.0015, .0015, n=(0, 1, 0), holes=[(0, 0, .0090)], mat="black_paint", asm=b)
        lib.sphere(f"rl12_ball{k}", (c.x, y + s * .0105, ze), .0050, seg=20, mat="steel_brushed", asm=b)
        lib.cyl(f"rl12_stem{k}", (c.x, y, ze), (c.x, y + s * .0080, ze), .0025, seg=12, mat="steel_brushed", asm=b)
    # 16 rod to the engine, cranked, through the front engine plate
    r = Asm("throttle_rod_engine", "Throttle rod to the engine", "interior", info={"To": "Linkage on the engine"}, out=(0, -.6, 1))
    p0, p1 = Vector((c.x, -.1695, low)), Vector((2.6410, -.1970, .5815))
    Q = [Vector((2.1050, -.1650, .3450)), Vector((2.1750, -.1600, .3960)), Vector((2.3300, -.1500, .4900)), Vector((2.4450, -.1710, .5255)), Vector((2.5200, -.1890, .5440)), Vector((2.5700, -.1920, .5480))]
    q0 = socket("te6_0", p0, Q[0] - p0, r)
    q1 = socket("te6_1", p1, Q[-1] - p1, r)
    cable("te16_rod", [q0, *Q[1:], q1], .0038, r, mat="zinc_yellow", seg=14)


def build():
    clutch()
    hand_brake()
    heater()
    throttle()
