"""Porsche 911 SC (1983, USA): cruise control, catalogue section 907-00 (all but the lever on the column, which is in controls.py, and the
harness, which is in the wiring modules).

Drive link 7: the figure gives diameter 112 x 131 +-20 %; it is built 104 x 125, the largest that fits. The manual puts it "behind the throttle
housing"; the photograph of the engine bay (BaT-162 no. 207) shows its cable: from a square plated tab beside the throttle body over the left
end of the air filter lid and the black blower hose, in a loop round that hose and down to the front. That leaves the shelf over the left rear
shock absorber [E: the exact place]. Regulator 28: "in the luggage compartment" [manual]; place beside the brake booster [E]. Switch 31 with
support 32 at the pedals [E: the sources do not show it].
[P] published, [F] photo, [S] figure, [K] catalogue, [E] estimate.
"""
import math

import numpy as np

from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import spec as C
from .elec_kit import F, V, block, rings, spade
from .engine_intake import CR_ARM, CR_HOOK, CR_N, CR_TAB, CR_TEE, CR_TEE_A, DZ, XTH, YTH
from .fuel_vent import hose
from .harness_ways import WAYS
from .washers import tie

BLK = "plastic_black"
X, Y, Z = V((1, 0, 0)), V((0, 1, 0)), V((0, 0, 1))
M0 = V((2.3050, -.5245, .7320))                                      # mounting end of the drive link, its axis runs to the right [E]
SHELF = .6652                                                        # top of the shelf (pad of the shock mount) [model]


def eng(u, v, w, zero=(XTH, YTH, 0)):
    """Point of the throttle body's frame in the car."""
    return V(C.to_car((zero[0] + u, zero[1] + v, zero[2] + w + (DZ if zero[2] == 0 else 0))))


def servo():
    a = Asm("cruise_servo", "Cruise control servo", "ancillaries", info={"Size": "104 x 125 mm", "Works with": "Vacuum"}, out=(0, -.3, 1))
    lib.lathe("cs_body", [(0, 0), (.0430, 0), (.0495, .0018), (.0520, .0048), (.0520, .0390), (.0508, .0402), (.0500, .0415), (.0500, .0440), (.0508, .0452), (.0515, .0464), (.0515, .0740), (.0500, .0770), (0, .0770)], origin=M0, axis=Y, seg=72, mat=BLK, asm=a)
    lib.lathe("cs_steps", [(0, .0760), (.0478, .0760), (.0478, .0800), (.0464, .0814), (.0440, .0816), (.0438, .0852), (.0424, .0866), (.0402, .0868), (.0400, .0904), (.0386, .0918), (.0366, .0920), (.0364, .0962), (.0350, .0976), (0, .0976)], origin=M0, axis=Y, seg=72, mat="rubber", asm=a)
    lib.lathe("cs_nose", [(.0095, .0972), (.0330, .0972), (.0330, .0990), (.0320, .1000), (.0170, .1000), (.0156, .1012), (.0150, .1240), (.0142, .1250), (.0105, .1250), (.0095, .1240)], origin=M0, axis=Y, seg=60, closed=True, mat=BLK, asm=a)
    for i, t in enumerate((40, 220)):
        p = M0 + Y * .1000 + X * .0245 * math.cos(math.radians(t)) + Z * .0245 * math.sin(math.radians(t))
        T.bolt(f"cs_screw{i}", p, Y, .0070, a, h=.0022, shank=.0018, L=.0060)
    lib.cyl("cs_stud", M0 + Y * .0020, M0 - Y * .0150, .0040, seg=20, edge=.0006, mat="zinc", asm=a)
    # thick ribbed pipe, thin pipe and the plug with four pins on top [S]
    up = lambda h: M0 + Y * h + Z * .0500                                                                  # noqa: E731
    lib.lathe("cs_pipe15", [(.0030, 0), (.0062, 0), (.0062, .0040), (.0047, .0046)] + [q for k in range(4) for q in ((.0047, .0052 + k * .0036), (.0053, .0058 + k * .0036), (.0053, .0066 + k * .0036), (.0047, .0074 + k * .0036))] + [(.0044, .0205), (.0030, .0205)], origin=up(.0725), axis=Z, seg=28, closed=True, mat=BLK, asm=a)
    lib.lathe("cs_pipe42", [(.0012, 0), (.0040, 0), (.0040, .0040), (.0024, .0045), (.0024, .0180), (.0021, .0186), (.0012, .0186)], origin=up(.0580), axis=Z, seg=22, closed=True, mat=BLK, asm=a)
    lib.lathe("cs_socket", [(0, 0), (.0100, 0), (.0100, .0055), (.0092, .0062), (0, .0062)], origin=up(.0300), axis=Z, seg=36, mat=BLK, asm=a)
    for i, (u, v) in enumerate(((-.0035, -.0035), (.0035, -.0035), (.0035, .0035), (-.0035, .0035))):
        lib.cyl(f"cs_pin{i}", up(.0300) + X * u + Y * v + Z * .0050, up(.0300) + X * u + Y * v + Z * .0145, .0009, seg=12, edge=.0003, mat="brass", asm=a)
    # 9 support with a slot for the stud, nut 11, lock ring 10; bolts 13, rings 12 [S 92 x 109 x 28, K]
    b = Asm("cruise_servo_bracket", "Bracket of the servo", "ancillaries", parent=a, info={"Bolts": "2 x M6 x 12"}, out=(0, -.5, -1))
    t, w = .0025, .0140
    P = []
    y0 = M0.y - .0002
    P.append(T.pl("c9_leg", [(-w, 0), (w, 0), (w, .0750), (w - .0070, .0820), (-w + .0070, .0820), (-w, .0750)], V((M0.x, y0, SHELF + .0100)), X, Z, 0, t, n=-Y, holes=[lib.rect2d(-.0045, .0045, .0490, .0640, .0044)], mat="zinc", asm=b))
    P.append(T.pl("c9_high", lib.rect2d(-w, w, y0 - t - M0.y, .0420, 0), V((M0.x, M0.y, SHELF + .0085)), X, Y, 0, t, mat="zinc", asm=b, bevel=0))
    e = V((0, .0150, -.0085 + .0003)).normalized()
    P.append(T.pl("c9_step", lib.rect2d(-w, w, -.0006, .0172, 0), V((M0.x, M0.y + .0420, SHELF + .0087)), X, e, 0, t - .0002, mat="zinc", asm=b, bevel=0))
    P.append(T.pl("c9_low", [(-w, 0), (w, 0), (w, .0420), (w - .0070, .0490), (-w + .0070, .0490), (-w, .0420)], V((M0.x, M0.y + .0560, SHELF)), X, Y, 0, t, holes=[lib.rect2d(-.0033, .0033, .0085, .0185, .0032), (0, .0370, .0033)], mat="zinc", asm=b))
    P.append(lib.loft("c9_rib", [[V((M0.x + u * k, M0.y + v, SHELF + .0108 + h)) for u, v in lib.rect2d(-.0050, .0050, .0040 + d, .0400 - d, .0040, 5)] for k, d, h in ((1, 0, 0), (.8, .0012, .0012), (.5, .0026, .0015))], mat="zinc", asm=b, bevel=0))
    lib.join("cruise_bracket9", P, asm=b)
    T.nut("c9_nut11", M0 + V((0, -.0002 - t - .0020, 0)), -Y, .013, b, h=.0065, bore=.0040)
    lib.ring("c9_ring10", M0 + V((0, -.0002 - t, 0)), M0 + V((0, -.0002 - t - .0020, 0)), .0074, .0042, seg=32, mat="zinc", asm=b)
    for i, v in enumerate((.0560 + .0135, .0560 + .0370)):
        T.bolt(f"c9_bolt13_{i}", V((M0.x, M0.y + v, SHELF + t)), Z, .010, b, h=.0040, washer=.0059, wt=.0014, shank=.0030, L=.0120)


# sheath of the cable: from the tab at the throttle over the lid's end and the blower hose, round it and forward under it [F 207; the hidden part: E]
RUN = [(2.5330, -.1190, .8350), (2.5580, -.1370, .8470), (2.5830, -.1700, .8510), (2.6050, -.2150, .8450), (2.6250, -.2650, .8240), (2.6450, -.3250, .8000), (2.6560, -.3850, .7810), (2.6550, -.4250, .7620), (2.6450, -.4590, .7420),
       (2.6280, -.4800, .7190), (2.6060, -.4860, .6930), (2.5820, -.4830, .6680), (2.5570, -.4720, .6520), (2.5320, -.4640, .6420), (2.5092, -.4600, .6370), (2.4804, -.4515, .6345), (2.4585, -.4460, .6362), (2.4365, -.4412, .6410),
       (2.4120, -.4270, .6540), (2.3880, -.3900, .6800), (2.3720, -.3500, .7040), (2.3540, -.3220, .7210), (2.3320, -.3180, .7310), (2.3130, -.3380, .7320)]


def cable():
    a = Asm("cruise_cable", "Cruise control cable", "ancillaries", info={"From": "Servo", "To": "Throttle lever"}, out=(0, -.2, 1))
    n = V(C.turn(CR_N)).normalized()
    tab, hook = eng(*CR_TAB), eng(*CR_HOOK)
    boss = M0 + Y * .1250
    # rubber bell with its groove in the fork, hexagon and sleeve behind it [S, F 207]
    lib.lathe("cc_bell", [(.0010, -.0150), (.0026, -.0150), (.0034, -.0120), (.0052, -.0070), (.0082, -.0045), (.0082, -.0014), (.0074, -.0011), (.0034, -.0011), (.0034, .0011), (.0074, .0011), (.0080, .0014), (.0080, .0036), (.0040, .0040), (.0010, .0040)], origin=tab, axis=n, seg=36, closed=True, mat="rubber", asm=a)
    q = tab + n * .0040
    P = lib.circle2d(0, 0, .0063, 6)
    e1, e2, _ = T.basis(n, Y)
    rings("cc_hex", F(q, e1, e2, n), [([(u * .92, v * .92) for u, v in P], 0), (P, .0008), (P, .0132), ([(u * .92, v * .92) for u, v in P], .0140)], mat=BLK, asm=a)
    lib.lathe("cc_sleeve", [(0, .0170), (.0042, .0170), (.0042, .0215), (.0034, .0235), (0, .0235)], origin=tab, axis=n, seg=24, mat=BLK, asm=a)
    L = T.smooth_path([tab + n * .0160, tab + n * .0260] + [V(p) for p in RUN] + [boss + Y * .0260, boss + Y * .0080, boss - Y * .0060], 8)
    lib.tube("cc_sheath", L, .0030, seg=14, fillet=0, mat=BLK, asm=a)
    # 26: two tie-wraps hold the cable to the harness that runs beside it [the figure shows them loose: E]
    r, way = WAYS["bay.L"]
    way = T.smooth_path([V(p) for p in way], 6)
    for k, x in enumerate((2.4850, 2.4480)):
        i = min(range(1, len(way) - 1), key=lambda j: abs(way[j][0] - x) if way[j][1] < -.4 else 9)
        c, t = V(way[i]), (V(way[i + 1]) - V(way[i - 1])).normalized()
        q = min(L, key=lambda p: (V(p) - c).length)
        q = V(q) - t * (V(q) - c).dot(t)
        tie(f"cc_tie26_{k}", c, t, Z, [(c, r + .0004), (q, .0031)], a)
    s = float(np.sum(np.linalg.norm(np.diff(np.array([tuple(p) for p in L]), axis=0), axis=1)))
    print(f"[cruise] cable {s * 1000:.0f} mm")
    lib.lathe("cc_boot", [(.0031, -.0060), (.0092, -.0060), (.0092, 0), (.0135, .0002), (.0135, .0030), (.0100, .0040), (.0070, .0090), (.0044, .0160), (.0031, .0165)], origin=boss, axis=Y, seg=36, closed=True, mat="rubber", asm=a)
    lib.tube("cc_wire", [tab - n * .0130, tab.lerp(hook, .75), hook + n * .0010, hook - n * .0045], .0009, seg=8, fillet=0, mat="steel", asm=a)
    # end plate on the lever: two screws 23 with rings 24 and washers 25 [S, K]
    ex, ez = V(C.turn((1, 0, 0))), V(C.turn((0, 0, 1)))
    f = F(eng(0, -.0742, .7300), ex, ez, -Y)                           # outer face of the lever
    p0, p1 = (V((*q, 0)) for q in CR_ARM)
    d = (p1 - p0).normalized()
    s_ = V((d.y, -d.x, 0))
    top = p1 + d * .0095
    f.pl("cc_plate", [tuple((p0 - d * .0050 + s_ * u).xy) for u in (-.0050, .0050)] + [tuple((top + s_ * u).xy) for u in (.0050, -.0050)], 0, .0013, holes=[(*p0.xy, .0027), (*p1.xy, .0027)], mat="zinc_yellow", asm=a, bevel=0)
    g = F(f(*top.xy), s_.x * ex + s_.y * ez, d.x * ex + d.y * ez, -Y)
    g.pl("cc_plate_jog", [(-.0050, -.0008), (.0050, -.0008), (.0050, .0014), (-.0050, .0014)], 0, .0052, mat="zinc_yellow", asm=a, bevel=0)
    top_w = (hook - g.o).dot(g.y)
    g.pl("cc_plate_top", [(-.0050, .0002), (.0050, .0002), (.0050, top_w + .0045), (-.0050, top_w + .0045)], .0056, .0069, mat="zinc_yellow", asm=a, bevel=0)
    lib.lathe("cc_clip", [(0, -.0052), (.0022, -.0052), (.0022, .0040), (0, .0040)], origin=hook, axis=n, seg=16, mat="zinc_yellow", asm=a)
    for i, q in enumerate((p0, p1)):
        T.bolt(f"cc_screw23_{i}", f(*q.xy, .0013), -Y, .0080, a, h=.0030, washer=.0048, wt=.0018, shank=.0025, L=.0070)


def hoses():
    a = Asm("cruise_hoses", "Vacuum hoses of the cruise control", "ancillaries", info={"Sizes": "9 x 15 and 4.5 x 9.5 mm"}, out=(0, 0, 1))
    A_, Q = V(CR_TEE_A).normalized(), V(CR_TEE)
    tip = lambda h: V(C.to_car(tuple(Q + A_ * h)))                                                         # noqa: E731
    p42, p15 = M0 + Y * .0580 + Z * .0500, M0 + Y * .0725 + Z * .0500
    L, s = hose("cr_hose42", [tip(.0135), tip(.0290), tip(.0440)] + [V(p) for p in P42] + [p42 + Z * .0290, p42 + Z * .0200, p42 + Z * .0050], .00475, .00225, a, "rubber_hose", (.0150, .0140), .0002, seg=18)
    L, s2 = hose("cr_hose15", [p15 + Z * .0050, p15 + Z * .0200] + [V(p) for p in P15], .0075, .0045, a, "rubber_hose", (.0160, 0), .0003, seg=24)
    print(f"[cruise] hose 42 {s[-1] * 1000:.0f} mm, hose 15 {s2[-1] * 1000:.0f} mm")
    # 18: the open end of hose 15 tied to the fuel line [E: the figure ends with the tie-wrap]
    i = int(np.argmin([abs(p[0] - 2.4550) for p in L]))
    c, t = V(L[i]), (V(L[i + 1]) - V(L[i - 1])).normalized()
    fl = V((2.4550, -.5053, .8807)); fd = V((-.0125, -.0025, -.0012)).normalized()          # fuel line 63 and its direction here
    tie("cr_tie18", c, t, Z, [(c, .0076), (fl + fd * ((c - fl).dot(t) / fd.dot(t)), .0052)], a)


P42 = [(2.4080, -.2360, .7470), (2.3980, -.2640, .7470), (2.3860, -.3000, .7530), (2.3680, -.3250, .7560), (2.3340, -.3580, .7620), (2.3080, -.3880, .7800), (2.3000, -.4230, .8110)]
P15 = [(2.3140, -.4720, .8240), (2.3170, -.4850, .8330), (2.3300, -.4890, .8540), (2.3520, -.4850, .8740), (2.3800, -.4800, .8800), (2.4200, -.4800, .8810), (2.4550, -.4870, .8780), (2.4800, -.4870, .8780)]


def regulator():
    """28 with the two bolts 30 and washers 29, flat on the floor of the luggage compartment beside the brake booster [manual: luggage compartment; the spot: E]."""
    a = Asm("cruise_regulator", "Cruise control regulator", "ancillaries", info={"Size": "84 x 111 x 22 mm"}, out=(-.2, 0, 1))
    f = F((.1650, -.1550, .4692), V((.9766, 0, .2149)), Y)
    lift = .0046                                                      # stands clear of the raised edge round the lid of the brake booster's shaft
    P = lib.rect2d(-.0555, .0555, -.0420, .0420, .0030, 5)
    block("reg_box", f, P, lift, lift + .0220, .0014, .0006, mat=BLK, asm=a)
    for i, v in enumerate((-.0330, 0, .0330)):                        # feet of the open end [S]
        block(f"reg_foot{i}", F(f(.0550, v, lift + .0070), Y, f.n, f.x), lib.rect2d(-.0050, .0050, -.0025, .0050, .0010, 3), 0, .0032, .0006, mat=BLK, asm=a)
    f.pl("reg_seam", lib.rect2d(.0485, .0492, -.0422, .0422), lift + .0010, lift + .0212, mat="rubber", asm=a, bevel=0)
    for i, q in enumerate((-1, 1)):                                   # a tab on either side, bent down to the floor
        up = .0016 * i                                                # the floor rises towards the middle of the car
        g = F(f(-.0020, q * .0418, 0), f.x, Y * q, f.n)
        P = [g.pl("t0", [(-.0110, .0045), (.0110, .0045), (.0110, .0190), (.0080, .0220), (-.0080, .0220), (-.0110, .0190)], .0002 + up, .0017 + up, holes=[(0, .0130, .0029)], mat="zinc", asm=a, bevel=0),
             g.pl("t1", lib.rect2d(-.0110, .0110, .0030, .0046), .0002 + up, lift + .0020, mat="zinc", asm=a, bevel=0),
             g.pl("t2", lib.rect2d(-.0110, .0110, -.0006, .0032), lift + .0005, lift + .0020, mat="zinc", asm=a, bevel=0)]
        lib.join(f"reg_tab{i}", P, asm=a)
        T.bolt(f"reg_bolt30_{i}", g(0, .0130, .0017 + up), f.n, .0080, a, h=.0034, washer=.0050, wt=.0012, shank=.0025, L=.0100)


def cutoff():
    """31 switch with a lever, 32 support on the pedal bracket, 33, 34 screws, 36 plate behind the sheet, 37, 38 [S, K; the place: E]."""
    a = Asm("cruise_cutoff", "Cut-off switch of the cruise control", "ancillaries", info={"Opens": "When the brake pedal moves"}, out=(1, .3, .5))
    x0, y0, z1 = .3212, -.1860, .3060
    t = .0020
    P = [T.pl("co_32a", lib.rect2d(-.0135, .0135, -.0690, 0, .0015), (x0, y0, z1), Y, Z, 0, t, n=X, holes=[lib.rect2d(-.0050, .0050, -.0530, -.0465, .0032), lib.rect2d(-.0050, .0050, -.0250, -.0185, .0032)], mat="zinc", asm=a),
         T.pl("co_32b", lib.rect2d(0, .0450, -.0135, .0215, .0015), (x0, y0, z1 - t), X, Y, 0, t, holes=[(.0090, -.0040, .0022), (.0360, -.0040, .0022), (.0090, .0140, .0022), (.0360, .0140, .0022)], mat="zinc", asm=a),
         T.pl("co_32r", lib.rect2d(-.0135, -.0115, -.0600, -.0010, 0), (x0, y0, z1), Y, Z, 0, .0045, n=X, mat="zinc", asm=a, bevel=0)]
    lib.join("cutoff_support32", P, asm=a)
    T.pl("cutoff_plate36", lib.rect2d(-.0055, .0055, -.0587, -.0127, .0010), (.3178, y0, z1), Y, Z, 0, .0030, n=-X, holes=[(0, -.0498, .0030), (0, -.0218, .0030)], mat="zinc", asm=a)
    for i, w in enumerate((-.0498, -.0218)):
        p = V((x0 + t, y0, z1 + w))
        lib.cyl(f"cutoff_stud36_{i}", p - X * .0070, p + X * .0095, .0030, seg=18, edge=.0005, mat="zinc", asm=a)
        lib.ring(f"cutoff_ring37_{i}", p, p + X * .0014, .0058, .0031, seg=28, mat="zinc", asm=a)
        T.nut(f"cutoff_nut38_{i}", p + X * .0014, X, .010, a, h=.0050, bore=.0030)
    # switch: body between two ears, flat pins to the right, lever to the pedal arm
    f = F((x0 + .0225, y0 - .0040, z1), X, Y)
    block("cutoff_switch", f, lib.rect2d(-.0098, .0098, -.0100, .0180, .0012, 3), .0002, .0165, .0010, .0004, mat="bakelite", asm=a)
    for i, q in enumerate((-1, 1)):
        g = F(f(q * .0135, 0), X * q, Y, Z)
        g.pl(f"cutoff_ear{i}", [(-.0045, -.0060)] + [(.0060 * math.cos(w), .0060 * math.sin(w)) for w in np.linspace(-math.pi / 2, math.pi / 2, 13)] + [(-.0045, .0060)], .0002, .0032, holes=[(0, 0, .0022)], mat="bakelite", asm=a, bevel=0)
        T.bolt(f"cutoff_screw33_{i}", g(0, 0, .0032), Z, .0070, a, h=.0026, washer=.0040, wt=.0010, shank=.0020, L=.0100)
    for i, (u, w) in enumerate(((-.0050, .0050), (.0050, .0050), (0, .0120))):
        spade(f"cutoff_pin{i}", f(u, .0180, w), Y, X if i < 2 else Z, a, L=.0085)
    lib.cyl("cutoff_button", f(.0040, -.0098, .0100), f(.0040, -.0125, .0100), .0025, seg=16, mat=BLK, asm=a)
    P = np.array([(-.0080, -.0122), (-.0060, -.0131), (.0060, -.0134), (.0150, -.0150), (.0215, -.0200), (.0245, -.0260)])
    from .washers import thick
    f.pl("cutoff_lever", thick(P, .0008), .0070, .0125, mat="steel", asm=a, bevel=0)


def build():
    servo()
    cable()
    hoses()
    regulator()
    cutoff()
