"""Porsche 911 SC (1983, USA): evaporator with its blower in the box under the lid, catalogue 813-05.

Shapes [S]: figure 813-05, viewer behind the car; scale .63 mm per pixel from the published core of the same unit (1978-83 housing: low cover 14 with a small dome over the
shaft, the high box on the cover belongs to later cars). Place [E]: right half of the box, blower mouth and air inlet on the wall to the passenger's footwell; the capillary,
the resistor under the wooden panel and the blower drawing air out of the footwell: Partswise, air conditioning FAQ.
"""
import math

import numpy as np
from mathutils import Vector

from carkit import lib
from carkit.lib import Asm
from . import bootfloor as B
from . import kit as T
from . import spec as C
from .fuel_tank import fine

V = Vector
PL, ZN = "plastic_black", "zinc_yellow"
X0, X1, Y0, Y1 = .1575, .2925, .1150, .3385                         # tray
SC, RS = (.2250, .2400), .0790                                      # middle and radius of the scroll
ZB, ZF, ZT = .3155, .3765, .4555                                    # bottom of the tray, parting line, top of the cover
YM, ZM, _r = C.AC_MOUTH
RM = .0320                                                          # outside of the mouth
CORE = (.1700, .2800, .1385, .3145, .3190, .3750)
NK, RN = (.2560, .1550), .0350                                      # air inlet below the tray, outside radius
TH = np.linspace(0, 2 * math.pi, 288, endpoint=False)


def box_d(x, y, x0, x1, y0, y1, r):
    qx, qy = np.abs(x - (x0 + x1) / 2) - (x1 - x0) / 2 + r, np.abs(y - (y0 + y1) / 2) - (y1 - y0) / 2 + r
    return np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)) + np.minimum(np.maximum(qx, qy), 0) - r


def join_d(a, b, k):
    h = np.maximum(k - np.abs(a - b), 0) / k
    return np.minimum(a, b) - h * h * k / 4


def ring_of(f, z, c=SC):
    """Closed loop where f = 0, seen from the middle of the scroll (last crossing on every ray)."""
    r = np.linspace(.004, .180, 500)
    x, y = c[0] + np.cos(TH)[:, None] * r, c[1] + np.sin(TH)[:, None] * r
    d = f(x, y)
    i = len(r) - 2 - np.argmax((d[:, :-1] < 0)[:, ::-1], 1)
    k = np.arange(len(TH))
    a, b = d[k, i], d[k, np.minimum(i + 1, len(r) - 1)]
    q = r[i] + (r[1] - r[0]) * np.clip(a / np.where(np.abs(a - b) < 1e-9, 1e-9, a - b), 0, 1)
    return [(c[0] + math.cos(t) * u, c[1] + math.sin(t) * u, z) for t, u in zip(TH, q)]


def tray_f(g, R, r=.0100):
    return lambda x, y: join_d(box_d(x, y, X0 + g, X1 - g, Y0 + g, Y1 - g, max(r - g, .002)), np.hypot(x - SC[0], y - SC[1]) - R + g, .0060)


def scroll_f(g):
    return lambda x, y: join_d(np.hypot(x - SC[0], y - SC[1]) - RS + g, box_d(x, y, .1980, X1 - g, YM - .0345 + g, YM + .0345 - g, .0060), .0080)


def housing():
    a = Asm("ac_evaporator", "Evaporator unit", "ancillaries", info={"Part": "911 573 001 10", "Drives": "Cooled cabin air", "Stands": "In the box under the lid"}, out=(-.3, .3, 1))
    b = Asm("ac_housing_lower", "Evaporator housing, lower part", "ancillaries", info={"Material": "Plastic"}, parent=a, out=(0, 0, -1))
    # 25: tray; the scroll above stands over its long sides and runs out into them as a cone
    cone = lambda z: RS - .0010 - .0135 * ((ZF - z) / .052) ** 1.3 if z < ZF else RS - .0010                      # noqa: E731
    out = [(ZF - .0004, -.0022), (ZF - .0034, -.0022), (ZF - .0040, 0), (.3700, 0), (.3600, .0003), (.3480, .0006), (.3360, .0010), (.3270, .0014), (.3215, .0030), (.3175, .0070), (ZB, .0130)]
    L = [ring_of(tray_f(g, cone(z) if z > .325 else .060, .0110), z) for z, g in out]
    G = [ring_of(tray_f(g + .0022, cone(z) if z > .325 else .060, .0110), z) for z, g in ((ZB + .0022, .0135), (.3205, .0060), (.3270, .0016), (.3360, .0010), (.3480, .0006), (.3600, .0003), (ZF - .0004, 0))]
    ob = lib.loft("ev25_tray", G + L, mat=PL, asm=b, smooth=40)
    nx, ny, nr = C.AC_NIPPLE
    # funnel to the foot with the drain nipple; hollow at the back
    top = lib.rect2d(.1760, .2900, .1300, .3280, .0100, 5)
    foot = lib.rect2d(.2560, .2900, .2370, .2890, .0050, 5)
    S_ = [[(x, y, z) for x, y in top] for z in (ZB + .0008, ZB - .0010)] + [[(u + (p - u) * k, v + (q - v) * k, ZB - .0010 + (.2612 - ZB + .0010) * k) for (u, v), (p, q) in zip(top, foot)] for k in np.linspace(.12, 1, 8)]
    S_ += [[(x, y, .2562) for x, y in foot]]
    fu = lib.loft("ev25_funnel", S_, mat=PL, asm=b, smooth=30)
    T.safe_cut(fu, [lib.prism("k", [(.2285, .3110), (.3080, .3110), (.2860, .2640), (.2420, .2640)], "YZ", .2790, .3100), lib.cyl("k", (NK[0], NK[1], .2700), (NK[0], NK[1], .3300), .0262, seg=48), lib.cyl("k", (nx, ny, .2500), (nx, ny, .3300), .0028, seg=20)], "EXACT", keep=.2)
    T.safe_cut(ob, [lib.cyl("k", (NK[0], NK[1], .3000), (NK[0], NK[1], .3210), .0262, seg=48), lib.cyl("k", (nx, ny, .3000), (nx, ny, .3210), .0028, seg=20)], "EXACT", keep=.05)
    lib.ring("ev25_nipple", (nx, ny, .2566), (nx, ny, .2420), .0045, .0028, seg=28, mat=PL, asm=b)
    lib.lathe("ev25_neck", [(.0262, 0), (.0282, 0), (.0282, .0275), (.0290, .0283), (RN, .0283), (RN, .0315), (.0262, .0315)], origin=(NK[0], NK[1], .3170), axis=(0, 0, -1), seg=64, closed=True, mat=PL, asm=b, smooth=30)
    T.pl("ev8_pad", lib.rect2d(-.0160, .0160, -.0250, .0250, .0010, 3), (.2730, .2630, .2508), (1, 0, 0), (0, 1, 0), 0, .0052, holes=[(nx - .2730, ny - .2630, .0064)], mat="foam", asm=b, bevel=.0004)
    lib.ring("ev7_gasket", (NK[0], NK[1], .2854), (NK[0], NK[1], .2806), .0370, .0255, seg=60, mat="foam", asm=b)
    # 14: cover with the scroll
    c = Asm("ac_housing_cover", "Blower housing", "ancillaries", info={"Material": "Plastic", "Bolts": "4 x M6 x 20"}, parent=a, out=(0, 0, 1))
    pl = lambda g, w=0: (lambda x, y: join_d(box_d(x, y, X0 + .0085 + g, X1 - .0085 - g, Y0 + .0085 + g, Y1 - .0085 - g, .0080), scroll_f(w)(x, y), .0050))                  # noqa: E731
    fl = lambda g: (lambda x, y: np.maximum(scroll_f(g)(x, y), pl(.0045)(x, y)))                                       # round between plate and scroll, only where the plate is wider  # noqa: E731
    base = [(ZF, tray_f(-.0022, cone(ZF), .0110)), (ZF + .0030, tray_f(-.0022, cone(ZF), .0110)), (ZF + .0032, tray_f(.0012, cone(ZF), .0110)), (.3868, pl(.0008)), (.3888, pl(.0022)), (.3892, pl(.0045)),
            (.3892, fl(-.0024)), (.3906, fl(-.0006)), (.3930, scroll_f(0)), (.4200, scroll_f(.0003)), (.4470, scroll_f(.0006)), (.4515, scroll_f(.0018)), (.4543, scroll_f(.0044)), (ZT, scroll_f(.0085))]
    ins = [(ZF, tray_f(.0014, cone(ZF), .0110)), (.3846, pl(.0030, .0022)), (.3870, pl(.0046, .0022)), (.3870, scroll_f(.0022)), (.3950, scroll_f(.0022)), (.4460, scroll_f(.0028)), (.4505, scroll_f(.0050)), (.4533, scroll_f(.0095))]
    cv = lib.loft("ev14_cover", [ring_of(f, z) for z, f in ins][::-1] + [ring_of(f, z) for z, f in base], mat=PL, asm=c, smooth=35)
    T.safe_cut(cv, [lib.cyl("k", (.2700, YM, ZM), (.3200, YM, ZM), RM - .0024, seg=64), lib.box("k", .1650, .2195, .1000, .1290, .3700, .3965, bevel=.0040), lib.cyl("k", (*SC, .4500), (*SC, .4600), .0106, seg=36), lib.cyl("k", (.1905, .1455, .4350), (.1896, .1600, .3500), .0025, seg=20)], "EXACT", keep=.05)
    lib.lathe("ev14_mouth", [(RM - .0022, 0), (RM + .0006, 0), (RM + .0004, .0060), (RM, .0100), (RM, .0342), (RM - .0008, .0350), (RM - .0022, .0350)], origin=(.2835, YM, ZM), axis=(1, 0, 0), seg=72, closed=True, mat=PL, asm=c, smooth=30)
    lib.lathe("ev14_dome", [(0, .0128), (.0085, .0128), (.0100, .0118), (.0125, 0), (.0110, 0), (.0088, .0106), (0, .0108)][::-1], origin=(SC[0], SC[1], ZT - .0006), axis=(0, 0, 1), seg=44, closed=False, mat=PL, asm=c, smooth=40)
    # 6: spring clips over the parting line
    for i, (x, y, d) in enumerate(((X1, .1310, (1, 0)), (X1, .3280, (1, 0)), (X0, .1310, (-1, 0)), (X0, .3280, (-1, 0)))):
        n = V((*d, 0))
        P = [(-.0060, .0046), (.0010, .0046), (.0034, .0030), (.0034, -.0046), (.0024, -.0060), (.0009, -.0056)]
        lib.loft(f"ev6_clip{i}", [[tuple(V((x, y + q, ZF)) + n * u + V((0, 0, w))) for u, w in P + [(u - .0007 * (1 if k > 1 else 0), w - .0007 * (1 if k < 3 else -1)) for k, (u, w) in list(enumerate(P))[::-1]]] for q in (-.0075, .0075)], mat="steel_brushed", asm=c)
    # 29, 30: bolts through cover and plate 18, nuts 5 below
    e = Asm("ac_blower_plate", "Blower motor support", "ancillaries", info={"Material": "Plastic"}, parent=a, out=(0, 0, .4))
    BO = ((.1725, .1500), (.1760, .3200), (.2740, .3200), (.1960, .1340))
    pts = [(.1710, .1285), (.2790, .1285), (.2790, .3250), (.1710, .3250)]
    T.pl("ev18_plate", lib.fillet2d(pts, .0060, 5), (0, 0, 0), (1, 0, 0), (0, 1, 0), .3848, .3868, holes=[(SC[0], SC[1], .0400), (.18998, .15389, .0025)] + [(x, y, .0033) for x, y in BO], mat=PL, asm=e, bevel=.0003)
    lib.lathe("ev18_bowl", [(.0405, .0010), (.0405, .0026), (.0370, .0034), (.0330, .0010), (.0290, -.0040), (.0262, -.0040), (.0262, -.0056), (.0300, -.0056), (.0345, -.0008), (.0375, .0012)], origin=(SC[0], SC[1], .3854), axis=(0, 0, 1), seg=72, closed=True, mat=PL, asm=e, smooth=35)
    for z0, z1 in ((.4240, .4275), (.3810, .3835)):
        lib.ring(f"ev18_cage{z0:.2f}", (*SC, z0), (*SC, z1), .0268, .0248, seg=56, mat=PL, asm=e)
    for k in range(6):
        t = math.pi / 3 * k + .3
        lib.box(f"ev18_rib{k}", -.0014, .0014, .0248, .0290, .3810, .4275, bevel=.0003, mat=PL, asm=e).data.transform(__import__("mathutils").Matrix.Translation((*SC, 0)) @ __import__("mathutils").Matrix.Rotation(t, 4, "Z"))
    for i, (x, y) in enumerate(BO):
        T.bolt(f"ev29_{i}", (x, y, .3910 + (.0006 if i == 0 else 0)), (0, 0, 1), .0100, c, mat=ZN, h=.0040, washer=.0055, shank=.0030, L=.0200, wt=.0014)
        T.nut(f"ev5_{i}", (x, y, .3847), (0, 0, -1), .0100, e, mat=ZN, h=.0050, bore=.0029)
    # 16 motor, 15 fan
    m = Asm("ac_blower_motor", "Evaporator blower motor", "ancillaries", info={"Voltage": "12 V"}, parent=a, out=(0, 0, .7))
    lib.lathe("ev16_can", [(0, .0050), (.0120, .0050), (.0150, .0060), (.0222, .0062), (.0235, .0076), (.0235, .0440), (.0226, .0452), (0, .0452)], origin=(*SC, .3790), axis=(0, 0, 1), seg=56, mat="steel_brushed", asm=m, smooth=35)
    for k in range(3):
        t = 2 * math.pi / 3 * k
        lib.box(f"ev16_strap{k}", SC[0] + .0150 * math.cos(t) - .0050, SC[0] + .0150 * math.cos(t) + .0050, SC[1] + .0150 * math.sin(t) - .0050, SC[1] + .0150 * math.sin(t) + .0050, .4240, .4262, bevel=.0006, mat="steel_dark", asm=m)
    lib.cyl("ev16_bearing", (*SC, .4240), (*SC, .4290), .0075, seg=32, edge=.0006, mat="steel_brushed", asm=m)
    lib.cyl("ev16_shaft", (*SC, .4280), (*SC, .4560), .0030, seg=24, edge=.0004, mat="steel", asm=m)
    for s in (-1, 1):
        lib.box(f"ev16_brush{s}", SC[0] + s * .0130 - .0045, SC[0] + s * .0130 + .0045, SC[1] - .0060, SC[1] + .0060, .3775, .3850, bevel=.0006, mat="bakelite", asm=m)
        lib.box(f"ev16_blade{s}", SC[0] + s * .0130 - .0032, SC[0] + s * .0130 + .0032, SC[1] - .0004, SC[1] + .0004, .3765 - .0060, .3785, bevel=0, mat="brass", asm=m)
    f = Asm("ac_blower_fan", "Evaporator blower wheel", "ancillaries", info={"Diameter": "98 mm"}, parent=a, out=(0, 0, .85))
    lib.lathe("ev15_hub", [(.0032, .4545), (.0066, .4545), (.0072, .4535), (.0075, .4430), (.0200, .4400), (.0420, .4400), (.0485, .4400), (.0490, .4394), (.0490, .4375), (.0420, .4375), (.0200, .4378), (.0070, .4385), (.0060, .4340), (.0032, .4340)],
              origin=(*SC, 0), axis=(0, 0, 1), seg=72, closed=True, mat=PL, asm=f, smooth=35)
    lib.ring("ev15_ring", (*SC, .3950), (*SC, .3975), .0490, .0425, seg=72, mat=PL, asm=f)
    bl = []
    for k in range(44):
        t = 2 * math.pi * k / 44
        q = [(r * math.cos(t + w), r * math.sin(t + w)) for r, w in ((.0424, -.050), (.0455, -.010), (.0488, .060), (.0488, .075), (.0455, .008), (.0424, -.032))]
        bl.append(lib.loft(f"ev15_blade{k}", [[(SC[0] + u, SC[1] + v, z) for u, v in q] for z in (.3970, .4380)], mat=PL))
    lib.join("ev15_blades", bl, f)
    return a, c, e


def core(a):
    x0, x1, y0, y1, z0, z1 = CORE
    k = Asm("ac_evaporator_core", "Evaporator core", "ancillaries", info={"Refrigerant": "R12", "Fins": "Aluminium"}, parent=a, out=(0, 0, -.4))
    fins = [lib.box(f"f{i}", x0, x1, y, y + .00035, z0, z1, bevel=0, mat="alu") for i, y in enumerate(np.linspace(y0, y1 - .00035, 88))]
    lib.join("ev20_fins", fins, k)
    T.pl("ev20_strip", lib.rect2d(x0 + .0020, x1 - .0020, y0 - .0115, y1 + .0115, .0006, 2), (0, 0, (z0 + z1) / 2), (1, 0, 0), (0, 1, 0), -.0012, .0012, mat="foam", asm=k, bevel=.0002)
    xs = np.linspace(x0 + .0110, x1 - .0110, 6)
    bend = []
    for j, z in enumerate((z0 + .0140, z1 - .0140)):
        for i, x in enumerate(xs):
            bend.append(lib.cyl(f"t{j}{i}", (x, y0 - .0030, z), (x, y1 + .0030, z), .0048, seg=20, mat="copper"))
        for s, pr in ((1, ((0, 1), (2, 3), (4, 5))), (-1, ((1, 2), (3, 4)))):
            for p, q in pr:
                m, r = (xs[p] + xs[q]) / 2, (xs[q] - xs[p]) / 2
                y = y1 + .0025 if s > 0 else y0 - .0025
                bend.append(lib.tube(f"u{j}{p}{s}", [(m - r * math.cos(t), y + s * (r * math.sin(t) * .80), z) for t in np.linspace(0, math.pi, 13)], .0048, seg=16, mat="copper"))
    # the rear pair is joined across the strip, the front pair ends in the header
    x = xs[5]
    bend.append(lib.tube("u_x", [(x, y0 - .0020, z0 + .0140), (x, y0 - .0100, z0 + .0145), (x, y0 - .0130, (z0 + z1) / 2), (x, y0 - .0100, z1 - .0145), (x, y0 - .0020, z1 - .0140)], .0048, seg=16, fillet=.004, mat="copper"))
    lib.join("ev20_tubes", bend, k)
    h = xs[0]
    lib.tube("ev20_header", [(h, .1268, z0 + .0060), (h, .1268, .3850), (h + .0020, .0880, .3850)], .0070, seg=28, fillet=.0100, mat="copper", asm=k)
    for z in (z0 + .0140, z1 - .0140):
        lib.cyl(f"ev20_stub{z:.3f}", (h, y0, z), (h, .1275, z), .0046, seg=20, mat="copper", asm=k)
    # 7/8" flare fitting of the suction hose
    p = V((h + .0020, .0510, .3850))
    lib.lathe("ev20_hex", [(.0072, 0), (.0118, 0), (.0135, .0012), (.0135, .0110), (.0118, .0122), (.0072, .0122)], origin=(p.x, .0750, p.z), axis=(0, 1, 0), seg=6, closed=True, mat="brass", asm=k, smooth=25)
    T.thread("ev20_thread", (p.x, .0750, p.z), (p.x, .0565, p.z), .0111, k, mat="brass", pitch=.0018, seg=32)
    lib.lathe("ev20_flare", [(.0062, 0), (.0070, 0), (.0104, .0050), (.0104, .0066), (.0062, .0066)], origin=p, axis=(0, 1, 0), seg=32, closed=True, mat="brass", asm=k, smooth=30)
    lib.lathe("ev20_collar", [(.0071, 0), (.0096, 0), (.0096, .0060), (.0084, .0075), (.0071, .0075)], origin=(p.x, .0870, p.z), axis=(0, 1, 0), seg=32, closed=True, mat="brass", asm=k)
    # 19: four wire clips between the plate and the core
    for i, (y, s) in enumerate(((y0 + .0010, -1), (y1 - .0010, 1))):
        for j, x in enumerate((.2100, .2620)):
            P = [(x, y - s * .0060, .3842), (x, y + s * .0030, .3842), (x, y + s * .0034, .3700), (x, y + s * .0085, .3600), (x, y + s * .0034, .3500), (x, y + s * .0034, .3380), (x, y - s * .0040, .3376)]
            lib.tube(f"ev19_{i}{j}", lib.fillet3d(P, .0020, 4), .0008, seg=10, mat="steel_brushed", asm=k)
    return h


def valve(a, h):
    """21: thermostatic expansion valve at the left end; bulb under clip 22 and tape on the suction pipe; equaliser tube to a nut on the same pipe."""
    v = Asm("ac_expansion_valve", "Expansion valve", "ancillaries", info={"Meters": "Refrigerant into the evaporator", "Fittings": "3/4 in and 7/16 in"}, parent=a, out=(0, -1, .3))
    c = V((h + .0250, .0955, .4120))
    lib.lathe("ev21_body", [(0, -.0150), (.0062, -.0150), (.0072, -.0140), (.0072, -.0060), (.0088, -.0050), (.0088, .0090), (.0075, .0100), (.0075, .0140), (0, .0140)], origin=c, axis=(0, 0, 1), seg=36, mat="brass", asm=v, smooth=35)
    lib.lathe("ev21_head", [(0, .0140), (.0100, .0140), (.0155, .0165), (.0165, .0176), (.0165, .0190), (.0150, .0204), (.0060, .0222), (0, .0224)], origin=c, axis=(0, 0, 1), seg=48, mat="steel_brushed", asm=v, smooth=40)
    # inlet with a flare to the rear
    lib.lathe("ev21_hex_in", [(0, 0), (.0062, 0), (.0072, .0010), (.0072, .0070), (.0062, .0080), (0, .0080)], origin=c + V((.0080, 0, 0)), axis=(1, 0, 0), seg=6, mat="brass", asm=v, smooth=25)
    T.thread("ev21_thread", c + V((.0160, 0, 0)), c + V((.0250, 0, 0)), .0062, v, mat="brass", pitch=.0014, seg=28)
    lib.lathe("ev21_flare", [(.0030, .0046), (.0058, .0046), (.0058, .0036), (.0036, 0), (.0030, 0)][::-1], origin=c + V((.0296, 0, 0)), axis=(-1, 0, 0), seg=28, closed=True, mat="brass", asm=v)
    # outlet: nut 3/4" and pipe through the arch of the cover to the core
    lib.lathe("ev21_nut", [(0, 0), (.0100, 0), (.0110, .0010), (.0110, .0100), (.0100, .0110), (0, .0110)], origin=c - V((0, 0, .0250)), axis=(0, 0, 1), seg=6, mat="brass", asm=v, smooth=25)
    lib.tube("ev21_pipe", [tuple(c - V((0, 0, .0240))), (c.x, c.y, .3832), (c.x, .1228, .3832), (c.x, .1228, .3722), (CORE[1] - .0110, .1228, .3722), (CORE[1] - .0110, .1262, .3664)], .0045, seg=22, fillet=.0046, mat="copper", asm=v)
    # equaliser: hexagon nut 7/16" on a stub of the suction pipe
    q = V((h + .0013, .1000, .3850))
    lib.cyl("ev21_eq_stub", q + V((0, 0, .0066)), q + V((0, 0, .0140)), .0032, seg=20, mat="copper", asm=v)
    lib.lathe("ev21_eq_nut", [(0, 0), (.0064, 0), (.0074, .0010), (.0074, .0100), (.0060, .0112), (.0034, .0150), (0, .0150)], origin=q + V((0, 0, .0110)), axis=(0, 0, 1), seg=6, mat="brass", asm=v, smooth=25)
    e = q + V((0, 0, .0255))
    lib.tube("ev21_eq_tube", T.smooth_path([tuple(e), tuple(e + V((0, 0, .0100))), tuple(e + V((.0040, -.0060, .0180))), tuple(e + V((.0130, -.0110, .0120))), tuple(c + V((-.0100, -.0060, .0020))), tuple(c + V((-.0060, -.0020, .0010)))], 8), .0014, seg=12, mat="copper", asm=v)
    # capillary: two turns round the head, bulb on the suction pipe
    n = 40
    loop = [tuple(c + V((.0215 * k * math.cos(t), .0146 * k * math.sin(t) - .0010, .0121))) for t in np.linspace(.2, 2 * math.pi * 1.55, n) for k in [1 + .022 * t]]      # between the head and the nut of hose 813-45/20
    st = [tuple(c + V((0, 0, .0220))), tuple(c + V((.0060, .0020, .0262))), tuple(c + V((.0170, .0040, .0200)))]
    b0 = V((h + .0020, .0800, .3850))
    bulb0, bulb1 = V((h - .0092, .0965, .3932)), V((h - .0092, .1170, .3932))
    lib.tube("ev21_capillary", T.smooth_path(st + loop + [tuple(bulb1 + V((-.0020, .0100, .0060))), tuple(bulb1 + V((0, .0030, 0)))], 5), .0011, seg=10, mat="copper", asm=v)
    lib.cyl("ev21_bulb", bulb0, bulb1, .0046, seg=24, edge=.0010, mat="copper", asm=v)
    m = (V((h, .1005, .3850)) + (bulb0 + bulb1) / 2) / 2
    L = [(m.x + .0155 * math.cos(t) * .93 + .0004, m.z + .0125 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 40, endpoint=False)]
    I = [(m.x + .0148 * math.cos(t) * .93 + .0004, m.z + .0118 * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 40, endpoint=False)]
    lib.loft("ev22_clip", [[(x, .1040, z) for x, z in I], [(x, .1040, z) for x, z in L], [(x, .1110, z) for x, z in L], [(x, .1110, z) for x, z in I], [(x, .1040, z) for x, z in I]], cap=False, mat="steel_brushed", asm=v)
    # 23, 24: gaskets of the two unions
    lib.ring("ev23_gasket", c - V((0, 0, .0140)), c - V((0, 0, .0152)), .0098, .0050, seg=32, mat="copper", asm=v)
    lib.ring("ev24_gasket", q + V((0, 0, .0098)), q + V((0, 0, .0109)), .0060, .0033, seg=28, mat="copper", asm=v)
    # 4: guide tube for the capillary of the thermostat, through the cover into the fins
    g = Asm("ac_guide_tube", "Thermostat guide tube", "ancillaries", info={"Holds": "Capillary of the thermostat"}, parent=a, out=(0, 0, 1.3))
    lib.ring("ev4_tube", (.1905, .1455, .4350), (.1896, .1600, .3500), .0021, .0014, seg=18, mat="alu", asm=g)


def fixings(a, cover):
    """26, 27: angles with rubber sleeves 28, washers 2, bolt 3 M6 x 16 and nut 5; 17: blower lead."""
    g = Asm("ac_evaporator_brackets", "Evaporator brackets", "ancillaries", info={"Fixed with": "Bolt M6 x 16, nut M6"}, parent=a, out=(-.5, 0, .8))
    fl = float(B.floor_z(.1010)) if hasattr(B, "floor_z") else .3815
    z = fl + .0058
    x3, y3 = .1010, .1500
    P = [(.1810, .3898), (.1590, .3898), (.1480, z + .0016), (.0920, z + .0016)]
    w = .0075
    st = lib.loft("ev26_strip", [[(x, y3 - w, q), (x, y3 + w, q), (x, y3 + w, q + .0016), (x, y3 - w, q + .0016)] for x, q in P], mat=ZN, asm=g)
    lib.boolean_cut(st, [lib.cyl("k", (x3, y3, z - .01), (x3, y3, z + .02), .0050, seg=28), lib.cyl("k", (.1725, y3, .3800), (.1725, y3, .4000), .0033, seg=24)])
    lib.lathe("ev28_a", [(.0033, 0), (.0085, 0), (.0085, .0042), (.0049, .0046), (.0049, .0068), (.0085, .0072), (.0085, .0100), (.0033, .0100)], origin=(x3, y3, z - .0036 - .0014), axis=(0, 0, 1), seg=32, closed=True, mat="rubber", asm=g, smooth=30)
    T.bolt("ev3_bolt", (x3, y3, z + .0066), (0, 0, 1), .0100, g, mat=ZN, h=.0040, washer=.0090, shank=.0030, L=.0160, wt=.0016)
    # angle 27 at the right rear corner
    y7 = .3200
    T.pl("ev27_foot", lib.fillet2d([(.2665, y7 - .0080), (.2946, y7 - .0080), (.2946, y7 + .0080), (.2665, y7 + .0080)], .0030, 4), (0, 0, 0), (1, 0, 0), (0, 1, 0), .3893, .3909, holes=[(.2740, y7, .0033)], mat=ZN, asm=g, bevel=.0003)
    xw = B.X_WALL
    T.pl("ev27_up", lib.fillet2d([(y7 - .0080, .3893), (y7 + .0080, .3893), (y7 + .0080, .4140), (y7 - .0080, .4140)], .0030, 4), (0, 0, 0), (0, 1, 0), (0, 0, 1), .2944, .2960, n=(1, 0, 0), holes=[(y7, .4040, .0050)], mat=ZN, asm=g, bevel=.0003)
    lib.lathe("ev28_b", [(.0033, 0), (.0085, 0), (.0085, .0078), (.0049, .0082), (.0049, .0104), (.0080, .0108), (.0080, .0130), (.0033, .0130)], origin=(xw - .0008, y7, .4040), axis=(-1, 0, 0), seg=32, closed=True, mat="rubber", asm=g, smooth=30)
    T.nut("ev27_nut", (xw - .0139, y7, .4040), (-1, 0, 0), .0100, g, mat=ZN, h=.0050, bore=.0029, washer=.0090, stud=.0030)
    lib.cyl("ev27_stud", (xw - .0004, y7, .4040), (xw - .0200, y7, .4040), .0029, seg=20, mat=ZN, asm=g)
    # 17: two-core lead with a plug
    h = Asm("ac_blower_lead", "Evaporator blower lead", "electrics", info={"Part": "Plug, two cores"}, parent=a, out=(0, -1, .5))
    Q = [(SC[0] - .0130, SC[1], .3745), (SC[0] - .0150, SC[1] - .0150, .3772), (.2120, .1950, .3780), (.2152, .1500, .3805), (.2155, .1280, .3812), (.2200, .1080, .3870), (.2330, .0930, .3935), (.2350, .0790, .3950)]
    lib.tube("ev17_sleeve", T.smooth_path(Q, 6), .0024, seg=14, mat="loom", asm=h)
    lib.box("ev17_plug", .2275, .2425, .0520, .0800, .3905, .3995, bevel=.0012, mat="plastic_black", asm=h)
    lib.box("ev17_plug_b", .2290, .2410, .0350, .0525, .3915, .3985, bevel=.0010, mat="plastic_black", asm=h)


def inlet():
    """9: connection piece: frame on the footwell side of the wall, duct through the wall to the ring under the housing; 10 to 13: bracket with the bimetal switch of the blower."""
    a = Asm("ac_inlet", "Evaporator air inlet", "ancillaries", info={"Draws": "Cabin air from the footwell"}, out=(1, 0, -.2))
    from .panel import poly_sdf, round_poly
    P = round_poly([tuple(q) for q in C.AC_INLET], .0140, 8)
    A = np.array(P)
    m = A.mean(0)

    def inset(d, n=120):
        r = np.linspace(.004, .080, 400)
        t = np.linspace(0, 2 * math.pi, n, endpoint=False)
        X = m + np.stack([np.cos(t)[:, None] * r, np.sin(t)[:, None] * r], -1)
        s = poly_sdf(X.reshape(-1, 2), A).reshape(n, -1) + d
        i = np.argmax(s > 0, 1)
        return [(m[0] + math.cos(q) * r[k], m[1] + math.sin(q) * r[k]) for q, k in zip(t, i)]
    x = B.X_WALL + .0062                                            # on the damping mat's level, foam between
    inn = inset(.0190)
    scr = [(.1130, .3265), (.1995, .3265), (.1335, .2425), (.1765, .2425)]
    T.pl("ev9_frame", inset(.0004), (0, 0, 0), (0, 1, 0), (0, 0, 1), x, x + .0026, n=(1, 0, 0), holes=[inn] + [(y, z, .0024) for y, z in scr], mat=PL, asm=a, bevel=.0005)
    T.pl("ev9_seal", inset(.0010), (0, 0, 0), (0, 1, 0), (0, 0, 1), B.X_WALL + .0012, x - .0001, n=(1, 0, 0), holes=[inset(.0140)] + [(y, z, .0026) for y, z in scr], mat="foam", asm=a, bevel=0)
    for i, (y, z) in enumerate(scr):
        T.bolt(f"ev9_screw{i}", (x + .0027, y, z), (1, 0, 0), .0080, a, mat="zinc", h=.0034, shank=.0021, L=.0130)
    from .heating import shell
    top = lambda p, z: (p[0], min(p[1], z))                          # noqa: E731
    L = [[(x + .0004, *p) for p in inset(.0186)], [(x - .0050, *p) for p in inset(.0186)], [(.3055, *p) for p in inset(.0188)], [(.3010, *top(p, .3000)) for p in inset(.0190)], [(.2965, *top(p, .2880)) for p in inset(.0190)], [(.2940, *top(p, .2800)) for p in inset(.0190)]]
    shell("ev9_throat", L, .0018, a, PL, smooth=40)
    x0, x1, y0, y1, z0, z1 = .2170, .2960, .1170, .1930, .2528, .2802
    bx = lib.box("ev9_duct", x0, x1, y0, y1, z0, z1, bevel=.0040, mat=PL, asm=a)
    T.safe_cut(bx, [lib.box("k", x0 + .0020, x1 + .01, y0 + .0020, y1 - .0020, z0 + .0020, z1 - .0020, bevel=.0025), lib.cyl("k", (NK[0], NK[1], z1 - .01), (NK[0], NK[1], z1 + .01), .0262, seg=56)], "EXACT", keep=.03)
    b = Asm("ac_blower_resistor", "Blower resistor with bimetal switch", "electrics", info={"Under": "Toe board, passenger side", "Screws": "2 x M4 x 10"}, out=(1, .3, 0))
    X, yb, zb = B.X_WALL + .0062, .2620, .3270
    T.pl("ev10_plate", lib.fillet2d([(-.0245, -.0360), (.0100, -.0360), (.0245, -.0140), (.0245, .0360), (-.0245, .0360)], .0025, 3), (X + .0160, yb, zb), (0, 1, 0), (0, 0, 1), 0, .0012, n=(1, 0, 0),
         holes=[lib.rect2d(-.0130, .0130, -.0040, .0240, .0020, 3), (-.0180, -.0200, .0021), (-.0180, -.0290, .0021), (.0040, -.0200, .0021), (.0040, -.0290, .0021), (-.0180, .0290, .0021), (.0190, -.0080, .0021)], mat=ZN, asm=b, bevel=.0002)
    for s in (-1, 1):                                               # its two flanges stand on the wall
        T.pl(f"ev10_leg{s}", [(0, -.0200), (.0172, -.0200), (.0172, .0360), (0, .0360)], (X, yb + s * .0239, zb), (1, 0, 0), (0, 0, 1), -.0006, .0006, n=(0, 1, 0), mat=ZN, asm=b, bevel=.0002)
        T.pl(f"ev10_foot{s}", lib.rect2d(0, .0110, -.0200, .0300, .0015, 3), (X, yb + s * .0239, zb), (0, s, 0), (0, 0, 1), 0, .0012, n=(1, 0, 0), holes=[(.0060, .0200, .0022), (.0060, -.0100, .0022)], mat=ZN, asm=b, bevel=.0002)
        for q in (.0200, -.0100):
            lib.lathe(f"ev10_rivet{s}{q}", [(0, .0014), (.0024, .0012), (.0034, 0), (0, 0)][::-1], origin=(X + .0012, yb + s * .0299, zb + q), axis=(1, 0, 0), seg=20, mat="steel_dark", asm=b)
    c = V((X + .0172, yb, zb + .0100))
    T.pl("ev11_plate", lib.rect2d(-.0175, .0175, -.0205, .0205, .0040, 4), c, (0, 1, 0), (0, 0, 1), .0002, .0026, n=(1, 0, 0), holes=[lib.circle2d(0, 0, .0120, 28), (-.0140, .0170, .0021), (.0140, -.0170, .0021)], mat="plastic_black", asm=b, bevel=.0004)
    lib.ring("ev11_cup", c - V((.0110, 0, 0)), c + V((.0004, 0, 0)), .0122, .0108, seg=36, mat="plastic_black", asm=b)
    lib.cyl("ev11_floor", c - V((.0110, 0, 0)), c - V((.0096, 0, 0)), .0110, seg=36, mat="plastic_black", asm=b)
    for k, (dy, dz) in enumerate(((-.0055, .0050), (.0055, .0050), (0, -.0060))):
        lib.box(f"ev11_blade{k}", c.x - .0096, c.x + .0095, c.y + dy - .0031, c.y + dy + .0031, c.z + dz - .0004, c.z + dz + .0004, bevel=0, mat="brass", asm=b)
    for k, z in enumerate((c.z + .0085, c.z - .0085)):              # resistance coils behind the plate
        lib.spring(f"ev11_coil{k}", (c.x - .0118, c.y - .0100, z), .0030, .0006, .0200, turns=9, seg=8, axis=(0, 1, 0), mat="steel_brushed", asm=b)
    for k, (u, v) in enumerate(((-.0140, .0170), (.0140, -.0170))):
        T.bolt(f"ev12_{k}", (c.x + .0032, c.y + u, c.z + v), (1, 0, 0), .0070, b, mat="zinc", h=.0024, washer=.0040, shank=.0019, L=.0100, wt=.0009)


def build():
    a, cover, plate = housing()
    h = core(a)
    valve(a, h)
    fixings(a, cover)
    inlet()
