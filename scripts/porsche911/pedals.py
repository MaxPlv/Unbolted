"""Porsche 911 SC (1983, USA): pedals hinged at the floor (catalogue 702-00) and the accelerator with its rod (702-10).

The bracket stands on the floor against the tunnel, whose wall has a window behind it. The push rod of the brakes is as long as
its three catalogue parts: 206 + 47 + 55, which fixes the pin on the pedal at (.350, -.215, .300).
"""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import bootfloor as B
from . import kit as T
from .panel import round_poly

XA, ZA = .3620, .2560                                        # common axis of brake and clutch pedal
PIN = Vector((.3500, -.2150, .3000))
SERVO = Vector((B.X_UNIT - .0066, B.Y_UNIT, float(B.shelf0(B.X_UNIT)) - .0258))      # hole of the reverse lever 604-00/32, below the shelf
YB, YC, YG = -.2000, -.3180, -.1335                          # middles of the pads: brake, clutch, accelerator [F BaT-162 nos 126, 127, +-6 mm]
ZFL = .2290                                                  # floor, on the ribs


def pad(name, c, n, asm_p, asm_r, w=.0300, h=.0400):
    """Foot plate of the pedal and 13 rubber pad with chevrons round a plain oval; narrower at the bottom."""
    n = Vector(n).normalized()
    ex = Vector((0, 1, 0))
    ey = n.cross(ex)
    ey = ey if ey.z > 0 else -ey
    c = Vector(c)
    out = lambda g: round_poly([(-w * .78 - g, -h - g), (w * .78 + g, -h - g), (w + g, h * .55), (w * .92 + g, h + g), (-w * .92 - g, h + g), (-w - g, h * .55)], .012, 7)             # noqa: E731
    T.pl(name + "_plate", out(-.0030), c, ex, ey, -.0030, 0, n=n, mat="black_paint", asm=asm_p)
    T.pl(name + "_rubber", out(0), c, ex, ey, -.0050, .0055, n=n, mat="rubber", asm=asm_r, bevel=.0018, bevel_seg=3)
    T.pl(name + "_oval", [(.0100 * math.cos(x), .0145 * math.sin(x)) for x in np.linspace(0, 2 * math.pi, 40, endpoint=False)], c, ex, ey, .0050, .0072, n=n, mat="rubber", asm=asm_r, bevel=.0008)
    obs = []
    for s in (-1, 1):
        for k, v in enumerate(np.arange(-.066, .060, .0072)):
            # ribs run up from the middle to the edge
            p0, p1 = (s * .0010, v), (s * w * 1.02, v + w * .80)
            L = np.array([np.array(p0) + (np.array(p1) - p0) * q for q in np.linspace(0, 1, 60)])
            hw = np.interp(L[:, 1], [-h, h * .55, h], [w * .78, w, w * .92])
            ok = (np.abs(L[:, 0]) < hw - .0035) & (np.abs(L[:, 1]) < h - .0045) & (((L[:, 0] / .0128) ** 2 + (L[:, 1] / .0176) ** 2) > 1)
            idx = np.flatnonzero(ok)
            if len(idx) < 6:
                continue
            for run in np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1):
                if len(run) < 6:
                    continue
                a, b = L[run[0]], L[run[-1]]
                d = (b - a) / np.linalg.norm(b - a)
                m = np.array([-d[1], d[0]]) * .0019
                obs.append(T.pl(f"{name}_rib{s}{k}", [tuple(a - m), tuple(b - m), tuple(b + m), tuple(a + m)], c, ex, ey, .0050, .0076, n=n, bevel=.0007, mat="rubber"))
    lib.join(name + "_ribs", obs, asm=asm_r)


def bracket():
    a = Asm("pedal_bracket", "Pedal bearing bracket", "interior", info={"Holds": "Brake, clutch and accelerator linkage"}, out=(0, -.3, 1))
    x0, x1, y0, y1 = .3180, .4430, -.2600, -.1010
    zb = ZFL + .0005
    lib.box("pb8_base", x0, x1, y0, y1, zb, zb + .0030, mat="black_paint", asm=a, bevel=.0008)
    # high wall at the tunnel with the large window, low wall outside, front wall
    T.pl("pb8_in", round_poly([(x0, zb), (x1, zb), (x1, .2560), (.4180, .3380), (.3400, .3380), (x0, .3100)], .012, 6), (0, y1 - .0030, 0), (1, 0, 0), (0, 0, 1), 0, .0030, n=(0, 1, 0), holes=[(.3790, .2960, .0310)], mat="black_paint", asm=a)
    T.pl("pb8_out", round_poly([(x0, zb), (x1, zb), (x1, .2420), (.4000, .2850), (.3350, .2850), (x0, .2700)], .008, 5), (0, y0, 0), (1, 0, 0), (0, 0, 1), 0, .0030, n=(0, 1, 0), holes=[(XA, ZA, .0102)], mat="black_paint", asm=a)
    lib.prism("pb8_front", [(y0, zb), (y1, zb), (y1, .3080), (-.1500, .2700), (y0, .2700)], "YZ", x0, x0 + .0030, mat="black_paint", asm=a, bevel=.0006)
    lib.box("pb8_rear", x1 - .0030, x1, y0, y1, zb, .2450, mat="black_paint", asm=a, bevel=.0006)
    lib.ring("pb8_boss", (XA, y1 - .0130, ZA), (XA, y1 - .0010, ZA), .0145, .0084, seg=32, mat="black_paint", asm=a, bevel=.0008)
    lib.ring("pb8_boss2", (.4080, y1 - .0260, .3120), (.4080, y1 - .0010, .3120), .0100, .0062, seg=28, mat="black_paint", asm=a, bevel=.0008)
    T.pl("pb8_hook", [(-.0060, 0), (.0060, 0), (.0060, .0330), (.0160, .0330), (.0160, .0420), (-.0060, .0420)], (.3420, y1 - .0150, .3080), (0, -1, 0), (0, 0, 1), 0, .0025, n=(-1, 0, 0), mat="black_paint", asm=a)
    b = Asm("pedal_bracket_nuts", "Fasteners of the pedal bracket", "interior", parent=a, out=(0, 0, 1))
    for k, (x, y) in enumerate(((.3320, -.2450), (.4300, -.2450), (.4300, -.1180))):
        T.nut(f"pb_nut{k}", (x, y, zb + .0030), (0, 0, 1), .013, b, h=.0065, bore=.0041, washer=.0080, stud=.0040)
    # 10 tension strut up to the shelf, 26..30
    s = Asm("pedal_strut", "Tension strut of the pedal bracket", "interior", parent=a, info={"Braces": "The bracket against the body"}, out=(0, -.3, 1))
    p0, p1 = Vector((.3300, y1 - .0060, .3080)), Vector((.3480, y1 - .0300, .5000))
    u = (p1 - p0).normalized()
    w = Vector((1, 0, 0)) - u * u.x
    w.normalize()
    q = u.cross(w)
    T.pl("ps10", round_poly([(-.0100, -.0075), (.1950, -.0075), (.1950, .0075), (-.0100, .0075)], .006, 6), p0, u, w, -.0015, .0015, n=q, holes=[(0, 0, .0053), (.1830, 0, .0053)], mat="zinc_yellow", asm=s)
    T.bolt("ps26", p0 + q * .0015, q if q.y < 0 else -q, .017, s, washer=.0105, h=.0064)
    e = p0 + u * .1830
    T.allen("ps29", e + (q if q.y < 0 else -q) * .0015, q if q.y < 0 else -q, .0080, s, washer=.0105)
    lib.box("ps_lug", e.x - .0130, e.x + .0130, e.y + .0018, e.y + .0040, e.z - .0120, .5085, mat="paint_inner", asm=s, bevel=.0006)
    return a


def brake(a):
    # 9 tube with its flange, 32 bushes
    t = Asm("pedal_tube", "Pedal bearing tube", "interior", parent=a, info={"Carries": "Brake pedal outside, clutch shaft inside"}, out=(0, -1, 0))
    lib.ring("pt9_tube", (XA, -.2630, ZA), (XA, -.1420, ZA), .0098, .0082, seg=32, mat="steel_brushed", asm=t)
    T.pl("pt9_flange", round_poly([(-.0230, -.0190), (.0170, -.0190), (.0220, .0050), (.0060, .0230), (-.0100, .0230), (-.0320, .0040)], .006, 5), (XA, -.2634, ZA), (1, 0, 0), (0, 0, 1), 0, .0030, n=(0, -1, 0), holes=[(0, 0, .0098), (-.0230, .0020, .0032)], mat="zinc_yellow", asm=t)
    lib.box("pt14_strip", XA + .0150, XA + .0205, -.2676, -.2620, ZA - .0125, ZA + .0010, mat="rubber", asm=t, bevel=.0010)              # 14 protective strip clipped on the edge
    T.bolt("pt9_bolt", (XA - .0230, -.2664, ZA + .0020), (0, -1, 0), .010, t, h=.0040)
    for k, (y, d) in enumerate(((-.2630, 1), (-.1420, -1))):
        lib.ring(f"pt32_{k}", (XA, y, ZA), (XA, y + d * .0150, ZA), .0081, .0074, seg=24, mat="plastic_white", asm=t)
        lib.ring(f"pt32_rim{k}", (XA, y - d * .0036, ZA), (XA, y - d * .0002, ZA), .0110, .0074, seg=28, mat="plastic_white", asm=t)
    # 18 pedal: hub, pin of the push rod, arm
    b = Asm("brake_pedal", "Brake pedal", "interior", parent=a, info={"Hinged": "At the floor"}, out=(.6, 0, 1))
    n = Vector((.90, 0, .42)).normalized()
    c = Vector((.4350, YB, .4080))
    lib.ring("bp18_hub", (XA, -.2440, ZA), (XA, -.1680, ZA), .0160, .0118, seg=36, mat="black_paint", asm=b, bevel=.0008)
    T.spine("bp18_arm", [((XA + .0040, -.2280, ZA + .0120), .0050, .0150), ((XA - .0040, -.2280, .3060), .0048, .0135), ((.3640, -.2270, .3500), .0046, .0120), ((.3960, YB - .0110, .3800), .0046, .0110), (tuple(c - n * .0045), .0046, .0100)], n=8, up=(1, 0, 0), smooth_pts=6, mat="black_paint", asm=b)
    lib.prism("bp18_web", round_poly([(XA - .0150, ZA + .0040), (XA + .0140, ZA + .0040), (PIN.x + .0110, PIN.z + .0020), (PIN.x + .0060, PIN.z + .0100), (PIN.x - .0060, PIN.z + .0100), (PIN.x - .0110, PIN.z)], .005, 5), "XZ", -.2070, -.2020, mat="black_paint", asm=b, bevel=.0006)
    lib.cyl("bp18_pin", (PIN.x, -.2030, PIN.z), (PIN.x, -.2235, PIN.z), .0050, seg=20, edge=.0006, mat="zinc", asm=b)
    r = Asm("brake_pedal_rubber", "Brake pedal pad", "interior", parent=b, info={"Size": "60 x 80 mm"}, out=tuple(n))
    pad("bp13", c, n, b, r)
    s = Asm("brake_pedal_bushes", "Brake pedal bushes and spring", "interior", parent=b, out=(0, -1, 0))
    for k, (y, d) in enumerate(((-.2440, 1), (-.1680, -1))):
        lib.ring(f"bp33_{k}", (XA, y, ZA), (XA, y + d * .0200, ZA), .0116, .0100, seg=28, mat="plastic_white", asm=s)
        lib.ring(f"bp33_rim{k}", (XA, y - d * .0030, ZA), (XA, y - d * .0002, ZA), .0155, .0100, seg=28, mat="plastic_white", asm=s)
    lib.spring("bp19_spring", (XA, -.1640, ZA), .0150, .0014, .0200, 5, axis=(0, 1, 0), mat="steel_dark", asm=s)
    # 1..7 push rod to the lever on the panel above
    p = Asm("brake_push_rod", "Brake push rod", "interior", info={"Length": "206 mm", "Moves": "Brake booster"}, out=(-1, 0, .5))
    u = (SERVO - PIN).normalized()
    D = (SERVO - PIN).length
    lib.cyl("br1_rod", tuple(PIN + u * .0400), tuple(SERVO - u * .0330), .0060, seg=24, edge=.0006, mat="zinc_yellow", asm=p)
    lib.lathe("br3_eye", [(.0052, -.0060), (.0108, -.0060), (.0108, .0060), (.0052, .0060)], origin=(PIN.x, -.2150, PIN.z), axis=(0, 1, 0), seg=28, closed=True, mat="steel_brushed", asm=p, bevel=.0006)
    lib.cyl("br3_neck", tuple(PIN + u * .0095), tuple(PIN + u * .0480), .0062, seg=20, edge=.0005, mat="steel_brushed", asm=p)
    T.nut("br5_nut", PIN + u * .0482, u, .017, p, h=.0060, bore=.0060)
    lib.box("br7_clip", PIN.x - .0050, PIN.x + .0050, -.2225, -.2215, PIN.z - .0090, PIN.z + .0120, mat="steel_brushed", asm=p, bevel=.0003)
    w = Vector((u.x, 0, u.z)).normalized()                                              # the fork stays in the lever's plane, the rod runs to it at an angle
    v = w.cross(Vector((0, 1, 0)))
    v = v if v.z > 0 else -v
    for s_ in (-1, 1):
        T.pl(f"br2_fork{s_}", round_poly([(-.0220, -.0085), (.0085, -.0085), (.0085, .0085), (-.0220, .0085)], .0060, 6), SERVO + Vector((0, s_ * .0062, 0)), w, v, -.0018, .0018, n=(0, 1, 0), holes=[(0, 0, .0045)], mat="zinc", asm=p)
    lib.box("br2_base0", -.0060, .0060, -.0080, .0080, -.0085, .0085, mat="zinc", asm=p, bevel=.0008).data.transform(basis_m(w, v, SERVO - w * .0270))
    T.nut("br4_nut", SERVO - u * .0332, -u, .017, p, h=.0060, bore=.0060)
    lib.cyl("br6_pin", (SERVO.x, SERVO.y - .0140, SERVO.z), (SERVO.x, SERVO.y + .0120, SERVO.z), .0043, seg=20, edge=.0005, mat="zinc", asm=p)
    lib.cyl("br6_head", (SERVO.x, SERVO.y + .0120, SERVO.z), (SERVO.x, SERVO.y + .0145, SERVO.z), .0068, seg=24, edge=.0005, mat="zinc", asm=p)
    lib.ring("br6a_washer", (SERVO.x, SERVO.y - .0096, SERVO.z), (SERVO.x, SERVO.y - .0082, SERVO.z), .0080, .0045, seg=24, mat="zinc", asm=p)
    lib.tube("br6b_clip", [(SERVO.x - .0070, SERVO.y - .0118, SERVO.z + .0040), (SERVO.x + .0060, SERVO.y - .0118, SERVO.z), (SERVO.x + .0140, SERVO.y - .0118, SERVO.z + .0040), (SERVO.x + .0060, SERVO.y - .0118, SERVO.z + .0080), (SERVO.x - .0070, SERVO.y - .0118, SERVO.z + .0060)], .0007, seg=8, fillet=.003, mat="steel_brushed", asm=p)
    return D


def basis_m(u, v, o):
    from mathutils import Matrix
    u, v = Vector(u).normalized(), Vector(v).normalized()
    M = Matrix((u, u.cross(v), v)).transposed().to_4x4()
    M.translation = Vector(o)
    if M.determinant() < 0:
        M = Matrix((u, v.cross(u), v)).transposed().to_4x4()
        M.translation = Vector(o)
    return M


CLEVIS = Vector((.3680, -.0860, .2960))
THROTTLE = Vector((.3980, -.0700, .3440))                    # ball of the reverse lever 17 for the rod in the tunnel, above the bracket


def clutch(a):
    n = Vector((.90, 0, .42)).normalized()
    c = Vector((.4350, YC, .4080))
    s = Asm("clutch_shaft", "Clutch pedal shaft", "interior", parent=a, info={"Pulls": "The clutch cable in the tunnel"}, out=(0, 1, 0))
    lib.cyl("cs11_shaft", (XA, -.2960, ZA), (XA, -.0820, ZA), .0072, seg=28, edge=.0008, mat="steel_brushed", asm=s)
    T.pl("cs11_lever", round_poly([(-.0110, -.0100), (.0110, -.0100), (.0130, .0380), (.0080, .0480), (-.0010, .0480), (-.0070, .0400)], .005, 5), (XA, -.0860, ZA), (1, 0, 0), (0, 0, 1), -.0025, .0025, n=(0, 1, 0), holes=[(.0060, .0400, .0040)], mat="black_paint", asm=s)
    lib.ring("cs11a_bush", (CLEVIS.x, -.0892, CLEVIS.z), (CLEVIS.x, -.0828, CLEVIS.z), .0039, .0031, seg=20, mat="plastic_white", asm=s)
    lib.ring("cs34_sleeve", (XA, -.1000, ZA), (XA, -.0890, ZA), .0100, .0074, seg=28, mat="steel_brushed", asm=s)
    b = Asm("clutch_pedal", "Clutch pedal", "interior", parent=a, info={"Hinged": "At the floor"}, out=(.4, -.6, 1))
    T.pl("cp12_plate", round_poly([(-.0130, -.0150), (.0170, -.0150), (.0150, .0120), (.0200, .0300), (.0160, .0560), (-.0100, .0560), (-.0060, .0280), (-.0180, .0100)], .005, 5), (XA, -.2800, ZA), (1, 0, 0), (0, 0, 1), -.0025, .0025, n=(0, 1, 0), holes=[(0, 0, .0073)], mat="black_paint", asm=b)
    lib.ring("cp12_hub", (XA, -.2960, ZA), (XA, -.2740, ZA), .0125, .0073, seg=32, mat="black_paint", asm=b, bevel=.0008)
    lib.cyl("cp31_pin", (XA, -.2915, ZA - .0140), (XA, -.2915, ZA + .0140), .0030, seg=14, edge=.0004, mat="steel_dark", asm=b)
    T.spine("cp12_arm", [((XA + .0060, -.2800, .2980), .0045, .0130), ((.3660, -.2840, .3180), .0045, .0130), ((.3640, -.2950, .3280), .0045, .0130), ((.3640, -.3080, .3360), .0045, .0130), ((.3680, YC + .0020, .3500), .0045, .0125), ((.3980, YC, .3810), .0045, .0110), (tuple(c - n * .0045), .0046, .0100)],
            n=8, up=(1, 0, 0), smooth_pts=6, mat="black_paint", asm=b)
    r = Asm("clutch_pedal_rubber", "Clutch pedal pad", "interior", parent=b, info={"Size": "60 x 80 mm"}, out=tuple(n))
    pad("cp13", c, n, b, r)
    # 35 return spring from the pedal to the bracket
    e = Asm("clutch_pedal_spring", "Return spring of the clutch pedal", "interior", parent=a, out=(0, 0, 1))
    p0, p1 = Vector((XA + .0215, -.2685, .2985)), Vector((.4340, -.2690, .2480))
    d = (p1 - p0).normalized()
    L = (p1 - p0).length
    lib.spring("cp35_spring", tuple(p0 + d * .0120), .0085, .0010, L - .0240, 18, axis=tuple(d), mat="steel_dark", asm=e)
    for k, (q, w) in enumerate(((p0, 1), (p1, -1))):
        lib.tube(f"cp35_hook{k}", [tuple(q + d * w * .0125 + Vector((0, .0085, 0)) * 0), tuple(q + d * w * .004), tuple(q + Vector((0, -.004 * w, 0)))], .0010, seg=8, fillet=.002, mat="steel_dark", asm=e)
    # 12A stop with slots on the front wall of the footwell, 12B rubber, 12C, 12E
    k = Asm("clutch_stop", "Clutch pedal stop", "interior", info={"Adjustable": "Slotted holes"}, out=(1, 0, .2))
    xw, zc = .3132, .4080
    T.pl("ck12a", round_poly([(-.0600, -.0300), (.0600, -.0300), (.0600, .0300), (-.0600, .0300)], .010, 6), (xw, YC - .0050, zc), (0, 1, 0), (0, 0, 1), 0, .0030, n=(1, 0, 0),
         holes=[lib.rect2d(-.0360, .0360, -.0190, .0190, .006), lib.rect2d(-.0535, -.0445, -.0200, .0200, .004), lib.rect2d(.0445, .0535, -.0200, .0200, .004)], mat="black_paint", asm=k)
    lib.prism("ck12a_tab", [(xw + .0030, zc - .0300), (xw + .0030, zc - .0275), (xw + .0190, zc - .0200), (xw + .0200, zc - .0225)], "XZ", YC - .0220, YC + .0140, mat="black_paint", asm=k, bevel=.0004)
    lib.prism("ck12b", [(xw + .0020, zc - .0325), (xw + .0200, zc - .0248), (xw + .0245, zc - .0215), (xw + .0225, zc - .0170), (xw + .0040, zc - .0245)], "XZ", YC - .0255, YC + .0175, mat="rubber", asm=k, bevel=.0010)
    for s_ in (-1, 1):
        lib.cyl(f"ck12c{s_}", (xw + .0030, YC - .0050 + s_ * .0490, zc), (xw + .0046, YC - .0050 + s_ * .0490, zc), .0105, seg=36, edge=.0005, mat="zinc", asm=k)
        T.allen(f"ck12e{s_}", (xw + .0046, YC - .0050 + s_ * .0490, zc), (1, 0, 0), .0045, k)


def accelerator(a):
    g = Asm("accelerator_pedal", "Accelerator pedal", "interior", info={"Length": "266 mm"}, out=(1, 0, .6))
    p0, p1 = Vector((.5250, YG, .2440)), Vector((.4100, YG, .4620))
    u = (p1 - p0).normalized()
    n = Vector((0, 1, 0)).cross(u)
    n = n if n.x > 0 else -n
    L = (p1 - p0).length
    ex = Vector((0, 1, 0))
    secs = []
    for t, w, h in ((0, .0300, .0095), (.10, .0270, .0090), (.35, .0265, .0080), (.75, .0265, .0075), (.94, .0265, .0070), (.985, .0245, .0060), (1, .0200, .0040)):
        q = p0 + u * L * t + n * (.0060 * math.sin(math.pi * t))
        secs.append([tuple(q + ex * x + n * (y - h * .5)) for x, y in T.rounded(w, h * .5, 6, 32)])
    lib.loft("ap1_pad", secs, mat="plastic_black", asm=g, smooth=50, bevel=.0008)
    obs = []
    for k in range(6):                                       # raised grid in the upper two thirds
        x = -.0200 + k * .0080
        obs.append(lib.loft(f"ap1_v{k}", [[tuple(p0 + u * L * t + n * (.0060 * math.sin(math.pi * t) + z) + ex * (x + y)) for y, z in ((-.0007, -.001), (.0007, -.001), (.0005, .0012), (-.0005, .0012))] for t in np.linspace(.36, .95, 12)], mat="plastic_black"))
    for k in range(15):
        t = .36 + k * .59 / 14
        obs.append(lib.loft(f"ap1_h{k}", [[tuple(p0 + u * (L * t + y) + n * (.0060 * math.sin(math.pi * t) + z) + ex * x) for y, z in ((-.0007, -.001), (.0007, -.001), (.0005, .0012), (-.0005, .0012))] for x in (-.0200, .0200)], mat="plastic_black"))
    lib.join("ap1_grid", obs, asm=g)
    foot = [lib.box("ap1_foot", .5020, .5560, YG - .0300, YG + .0300, .2330, .2440, mat="plastic_black", bevel=.0010)]
    T.safe_cut(foot[0], [lib.box("k0", .5230, .5520, YG - .0265, YG - .0020, .2360, .30), lib.box("k1", .5230, .5520, YG + .0020, YG + .0265, .2360, .30)])
    T.tag(foot[0], g)
    for s in (-1, 1):
        T.bolt(f"ap2_{s}", (.5380, YG + s * .0142, .2360), (0, 0, 1), .010, g, washer=.0060, h=.0040)
    q = p0 + u * L * .78 - n * .0010
    T.pl("ap1_tab", round_poly([(-.0100, -.0030), (.0100, -.0030), (.0100, .0200), (-.0100, .0200)], .004, 4), q, ex, -n, -.0020, .0020, n=u, mat="plastic_black", asm=g)
    # 17 reverse lever on the bracket, 4 push rod, 6, 5
    b = Asm("throttle_bellcrank", "Reverse lever of the accelerator", "interior", parent=a, info={"Turns": "The push of the pedal into a pull"}, out=(0, -1, .5))
    P = Vector((.4080, -.1300, .3120))
    lib.cyl("rl17_shaft", (P.x, -.1360, P.z), (P.x, -.0960, P.z), .0046, seg=20, edge=.0005, mat="steel_brushed", asm=b)
    top, mid = Vector((.3850, -.1360, .3600)), Vector((THROTTLE.x, -.1330, THROTTLE.z))
    T.pl("rl17_lever", round_poly([(-.0100, -.0080), (.0090, -.0090), (.0100, .0060), (.0020, .0340), (top.x - P.x + .0070, top.z - P.z + .0040), (top.x - P.x - .0010, top.z - P.z + .0080), (top.x - P.x - .0070, top.z - P.z + .0010), (-.0160, .0240)], .004, 5), (P.x, -.1360, P.z), (1, 0, 0), (0, 0, 1), 0, .0030, n=(0, 1, 0), mat="zinc_yellow", asm=b)
    ends = (top,)
    lib.sphere("rl17_ball0", tuple(top + Vector((0, -.0085, 0))), .0050, seg=20, mat="steel_brushed", asm=b)
    lib.cyl("rl17_stem0", tuple(top), tuple(top + Vector((0, -.0060, 0))), .0025, seg=12, mat="steel_brushed", asm=b)
    lib.sphere("rl17_ball1", tuple(THROTTLE), .0050, seg=20, mat="steel_brushed", asm=b)
    lib.cyl("rl17_stem1", tuple(mid), tuple(THROTTLE - Vector((0, .0025, 0))), .0027, seg=12, mat="steel_brushed", asm=b)
    lib.ring("rl18_a", (P.x, -.1310, P.z), (P.x, -.1010, P.z), .0061, .0047, seg=24, mat="plastic_white", asm=b)
    lib.ring("rl19", (P.x, -.0995, P.z), (P.x, -.0985, P.z), .0075, .0047, seg=24, mat="zinc", asm=b)
    T.cotter("rl20", Vector((P.x, -.0972, P.z)), (0, 0, 1), (1, 0, 0), .0048, b, wire=.0007)
    lib.lathe("rl21", [(.0050, -.0070), (.0095, -.0070), (.0095, .0070), (.0050, .0070)], origin=(.4080, -.1200, .2720), axis=(0, 1, 0), seg=24, closed=True, mat="rubber", asm=b, bevel=.0010)
    r = Asm("accelerator_push_rod", "Accelerator push rod", "interior", parent=a, out=(0, 0, 1))
    A = ends[0] + Vector((0, -.0085, 0))
    B = q - n * .0140
    d = (B - A).normalized()
    lib.cyl("ar4", tuple(A + d * .0060), tuple(B - d * .0040), .0030, seg=16, edge=.0004, mat="zinc_yellow", asm=r)
    lib.sphere("ar4_ball", tuple(B), .0062, seg=20, mat="steel_brushed", asm=r)
    lib.lathe("ar6", [(.0052, -.0072), (.0068, -.0072), (.0072, 0), (.0068, .0060), (.0045, .0180), (.0045, .0240), (0, .0240), (0, .0060), (.0052, .0040)], origin=tuple(A), axis=tuple(d), seg=24, closed=True, mat="plastic_black", asm=r)
    T.nut("ar5", A + d * .0242, d, .008, r, h=.0040, bore=.0031)
    lib.ring("ar6_clip6a", tuple(A - d * .0046), tuple(A - d * .0034), .0081, .0069, seg=28, mat="steel_dark", asm=r)


def build():
    a = bracket()
    brake(a)
    clutch(a)
    accelerator(a)
