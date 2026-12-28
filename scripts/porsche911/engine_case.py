"""Porsche 911 SC (1983, USA), engine 930/16: crankcase, crankshaft, connecting rods, cylinders and pistons.

Catalogue sections 101-05, 101-10, 102-00, 102-05. Frame: spec.py (Z_CRANK, CYL_X ...).
Size bases: [P] published, [K] catalogue, [S] measured on the diagram, [F] photo, [E] estimate.
"""
import math

import numpy as np
from mathutils import Vector

from carkit import lib
from . import kit as T
from .spec import Z_CRANK as ZC, X_BELL, X_CASE_R, CYL_X, Y_DECK, Y_TDC, Z_INTER, X_CHEST, X_BELT, FAN, X_CHAIN

SIDES = (("L", -1, "left"), ("R", 1, "right"))
MAIN_X = [2.5125 + .0590 * k for k in range(7)]             # seven main bearings between the six throws [K: pitch 118 / 2]
PIN_X = [2.5420 + .0590 * k for k in range(6)]              # throws from the flywheel: 3, 6, 2, 5, 1, 4
PIN_A = [60.0, 240.0, 300.0, 120.0, 180.0, 0.0]             # crank angle of every throw, 0 = right; cylinder 1 stands at top dead centre
RC = .0352                                                  # [P] stroke 70.4
ROD = .1278                                                 # [P]
CASE, STEEL = "case_alu", "steel_brushed"
SUMP = (2.7180, -.1860)                                     # x and height (from the crank) of the oil strainer lid's seat [F BaT-165 No 295 and 301: 2.718, lid at .213 without the nuts; D section: -.190]
STUD = .0430                                                # head studs, half pitch [E]
ROOT = {}


def root():
    """The engine itself: the right crankcase half stays on the stand, everything else comes off it."""
    if "e" not in ROOT:
        ROOT["e"] = T_asm("engine", "3.0 flat-six engine", None, dict([("Engine", "930/16, 2,994 cc"), ("Output", "172 hp SAE net")]), (0, 0, -1))
    return ROOT["e"]


def T_asm(key, label, parent, info=None, out=None):
    return lib.Asm(key, label, "powertrain", info=info or {}, parent=parent, out=out)


def oval(cx, cy, hx, hy, n=36):
    """Slot outline: half circles joined by straight sides, long side along the first axis."""
    r, d = min(hx, hy), abs(hx - hy)
    out = []
    for k in range(n):
        a = 2 * math.pi * (k + .5) / n
        c, q = math.cos(a), math.sin(a)
        out.append((cx + r * c + (math.copysign(d, c) if hx > hy else 0), cy + r * q + (math.copysign(d, q) if hy > hx else 0)))
    return out


# --------------------------------------------------------------------------------------------------- crankcase
E0 = -.0120                                                 # the castings run past the joint and are parted there cleanly
# half sections of the case, measured on the factory's section drawing [D]
OUTER = [(E0, .1140), (.0170, .1095), (.0620, .0860), (.0700, .0850), (.0970, .0645), (.1040, .0500), (.1080, .0440), (.1080, -.0540), (.1050, -.0560), (.1003, -.0875), (.0840, -.1680), (.0820, -.1790), (E0, -.1790)]
INNER = [(E0, .1085), (.0100, .1060), (.0570, .0790), (.0640, .0780), (.0910, .0590), (.0965, .0480), (.0990, .0420), (.0990, -.0520), (.0965, -.0560), (.0930, -.0860), (.0765, -.1650), (.0745, -.1735), (E0, -.1735)]


# under the seat of the fan housing the walls end at its shelf; behind the chain flange the case is narrower [F 295, fia_207 No D: .078 at -.149]
LOW = [(.0800, .0720), (.0990, .0700), (.1040, .0500), (.1080, .0440), (.1080, -.0540), (.1050, -.0560), (.1003, -.0875), (.0840, -.1680), (.0820, -.1790), (E0, -.1790)]
LOWIN = [(.0800, .0640), (.0910, .0590), (.0965, .0480), (.0990, .0420), (.0990, -.0520), (.0965, -.0560), (.0930, -.0860), (.0765, -.1650), (.0745, -.1735), (E0, -.1735)]
OUTER2 = [(E0, .0540), (.0550, .0640), (.0900, .0640), (.0980, .0500), (.0980, -.0120), (.0900, -.0400), (.0785, -.0600), (.0775, -.1500), (.0740, -.1790), (E0, -.1790)]
INNER2 = [(E0, .0470), (.0550, .0560), (.0830, .0560), (.0890, .0480), (.0890, -.0150), (.0820, -.0420), (.0715, -.0620), (.0705, -.1480), (.0680, -.1735), (E0, -.1735)]
OUTER2R = [(E0, .0540), (.0550, .0640), (.0700, .0740), (.0720, .0200), (.0950, .0165)] + OUTER2[4:]               # the right one ends beside the seat of the fan housing [S 101-10]
INNER2R = [(E0, .0470), (.0550, .0530), (.0640, .0530), (.0650, .0120), (.0860, .0060)] + INNER2[4:]
TOP = .1480                                                  # flat consoles on top of the case: breather lid, thermostat [F 198, heights unchanged by the crank]
Y_CHEST = .1520                                              # joint with the chain housings [F fia_207 No D: top and bottom corners at .151, .155]
# bolts 103-15/3 of the two chain guides, from behind [S 101-05, F: lower pair at -.141; the right half has the same two pairs of joined bosses, S 101-10]
RAIL = {"L": ((.0900, -.0803), (.1380, -.0757), (.0900, -.1394), (.1380, -.1262)), "R": ((.0965, -.1168), (.1400, -.0932), (.0926, -.0581), (.1386, -.0436))}
# M8 joint of the halves [F: joint face of the left half, photograph rectified by the bearing bores, .2 mm]: x, height above the crank, length of the stud,
# 101-10/4, 5, 12..15; the nut's seat lies L - 23 from the joint, on the left half ("L") or on the right one ("R"); 11 is the only bolt.
JOINT = (("A", 2.8373, .1048, 35, "L"), ("B", 2.7781, .1188, 32, "L"), ("C", 2.7184, .1235, 32, "L"), ("D", 2.6595, .1231, 32, "L"), ("E", 2.6091, .1347, 32, "L"),
         ("F", 2.5720, .1110, 32, "L"), ("G", 2.4845, .1387, 52, "L"), ("H", 2.9530, .0431, 32, "L"), ("J", 2.9561, -.0409, 78, "L"), ("K", 2.9630, -.0782, 78, "L"),
         ("M", 2.8079, -.1230, 108, "L"), ("N", 2.9641, -.1329, 78, "L"), ("O", 2.9543, -.1802, 45, "L"), ("P", 2.8677, -.1798, 32, "L"), ("Q", 2.8023, -.1792, 32, "L"),
         ("R", 2.6360, -.1791, 32, "L"), ("S", 2.5559, -.1787, 32, "L"), ("T", 2.5125, -.1943, 32, "L"), ("U", 2.4801, -.0684, 48, "L"), ("V", 2.4815, -.1037, 48, "L"),
         ("W", 2.9271, -.1796, 32, "R"), ("X", 2.4745, -.1802, 32, "L"))
# the joint face itself (x, height) [F: the same photograph]; V stands 6 further back than there, clear of the flywheel; the front edge follows the model's bell, 7 mm behind the photograph's
JTOP = [(2.976, .034), (2.976, .068), (2.958, .068), (2.957, .062), (2.950, .057), (2.888, .057), (2.887, .067), (2.882, .067), (2.883, .075), (2.875, .075), (2.868, .080), (2.867, .090), (2.857, .096), (2.849, .099),
        (2.844, .112), (2.838, .115), (2.831, .113), (2.827, .109), (2.819, .110), (2.798, .117), (2.789, .121), (2.783, .127), (2.777, .129), (2.770, .125), (2.766, .121), (2.740, .122), (2.725, .123), (2.7184, .131), (2.711, .123), (2.672, .123),
        (2.668, .131), (2.660, .132), (2.652, .130), (2.646, .124), (2.626, .123), (2.626, .148), (2.605, .148), (2.599, .140), (2.598, .131), (2.600, .117), (2.602, .110), (2.628, .110), (2.644, .110), (2.739, .110), (2.789, .105),
        (2.818, .098), (2.840, .090), (2.852, .089), (2.858, .083), (2.859, .046), (2.861, .032), (2.879, .033), (2.881, .044), (2.885, .046), (2.940, .046), (2.944, .042), (2.944, .033)]
JPOST = [(2.495, .148), (2.4738, .148), (2.4738, .060), (2.489, .033), (2.519, .034), (2.521, .050), (2.499, .062), (2.493, .089), (2.493, .133)]
JFRONT = [(2.520, -.032), (2.498, -.032), (2.489, -.053), (2.4738, -.056), (2.4738, -.198), (2.487, -.198), (2.512, -.202), (2.530, -.188), (2.644, -.188), (2.644, -.178), (2.661, -.178), (2.662, -.171), (2.602, -.172), (2.546, -.172),
          (2.489, -.169), (2.489, -.076), (2.523, -.053)]
JREAR = [(2.977, -.034), (2.946, -.033), (2.944, -.090), (2.982, -.086), (2.982, -.076), (2.968, -.074), (2.966, -.058), (2.974, -.046)]
JFOOT = [(2.973, -.117), (2.946, -.116), (2.944, -.144), (2.917, -.171), (2.776, -.171), (2.776, -.178), (2.791, -.181), (2.794, -.189), (2.937, -.190), (2.961, -.189), (2.966, -.170), (2.976, -.160), (2.977, -.148), (2.974, -.130), (2.982, -.129), (2.982, -.123)]
# 104-00/1 oil pump: it hangs on three M8 studs of the right half; two oil ways and one more in the joint lead to the left half [F: opened engine with the pump, camera fitted]
PUMP_STUDS = ((2.5100, -.0725), (2.5010, -.1647), (2.6020, -.1645))
PUMP_WAYS = ((2.5160, -.1175), (2.5630, -.1170))
Y_PUMP = .0305                                              # face of the ways, left of the joint
JOINT_WAY = (2.5280, -.1727)                                # O-ring between the halves
# 104-00/8 oil cooler: its seat stands out from the right half between the bell and the first cylinder [F: bare seat with the seals, F 295: nuts; S 101-10]
COOL_STUDS = ((2.4675, .5197), (2.5205, .5197), (2.4675, .2920), (2.5205, .2920))
COOL_WAYS = ((2.4790, .4900), (2.5090, .4900), (2.4940, .2880))
Y_COOL = .1680
CAP_X, CAP_Z = 2.5095, (.0420, -.0446)                      # 101-05/11 two studs beside the first main bearing, their cap nuts stand in the hollow of that seat [F]
UNION31 = ((2.8670, -.1020, .4975), (0, -.9063, .4226))     # 101-05/31: oil way to the left camshaft, at the left front end of the fan housing's seat [S 101-05, F long block from behind]
RELIEF = (2.5150, .0800, -.1845)                            # 101-10/32 plug of the relief valve, from below, right of the joint behind the bell [F 295]
BREATH = (2.5465, .0325, .0360)                             # breather lid across the joint: middle, half pitch of its studs [F: joint posts at 2.466-2.495 and 2.600-2.626]
THERMO = (2.5530, .0900)                                    # thermostat in the right half [F: long block from above]
SWITCH = (2.5060, .0600)                                    # 101-10/44 socket of the pressure switch between the two [S]
SENDER = (2.9130, .1290, .0900)                             # 101-10/48 block, above the right chest [S 2.928; 15 mm forward, clear of the heater hose of the A/C version, E]
TSENS = (2.9770, .0890, .0440)                              # 101-10/28 temperature sensor in the outer boss, plug 23 in the one beside the joint: next to the crank pulley there is no room for the sensor [S]
PLUG23 = (.0270, .0450)
R_REAR = ((2.8705, .0595), (2.8705, -.0400))                # through bolt and stud 101-10/16 beside the seventh bearing [F]


def half(sd, s, a):
    from .engine_fan import housing_profile                 # here, because the fan is written on top of the crankcase
    x0r, x1r = X_CHEST[sd]                                  # flange of the chain housing
    yz = lambda P: [(s * u, ZC + z) for u, z in P]                                                        # noqa: E731
    C = lambda x, u, z: (x, s * u, ZC + z)                                                                # noqa: E731
    P = []
    pr = lambda n, pts, d0, d1, holes=(): P.append(lib.prism(f"cc_{sd}_{n}", yz(pts), "YZ", d0, d1, holes=[yz(h) for h in holes]))  # noqa: E731
    xz = lambda n, pts, u0, u1: P.append(lib.prism(f"cc_{sd}_{n}", [(x, ZC + z) for x, z in pts], "XZ", *sorted((s * u0, s * u1))))   # noqa: E731
    bx = lambda n, x0, x1, u0, u1, z0, z1: P.append(lib.box(f"cc_{sd}_{n}", x0, x1, *sorted((s * u0, s * u1)), ZC + z0, ZC + z1))      # noqa: E731
    X_ROOF = 2.8620                                         # behind it the fan housing's seat closes the case
    pr("shell", OUTER + INNER[::-1], 2.4740, X_ROOF)
    pr("shell2", LOW + LOWIN[::-1], X_ROOF - .0100, x1r)
    O2, I2 = (OUTER2, INNER2) if sd == "L" else (OUTER2R, INNER2R)
    pr("shell3", O2 + I2[::-1], x1r - .0100, X_CASE_R)
    pr("step", LOW + I2[::-1], x1r - .0090, x1r)
    pr("roof", [(E0, .1140), (.0170, .1095), (.0620, .0860), (.0970, .0645), (.0990, .0420), (.0850, .0560), (.0570, .0700), (.0300, .0820), (E0, .0860)], 2.8520, X_ROOF)      # end wall under the front rim of the seat
    pr("front", OUTER, 2.4740, 2.4900)
    pr("rear", O2, X_CASE_R - .0110, X_CASE_R)
    # solid rear block with the bearings of the crank nose and of the intermediate shaft
    pr("rearblk", [(E0, -.0300), (.0790, -.0300), (.0790, -.1480), (E0, -.1480)], 2.9450, X_CASE_R - .0040)
    P.append(lib.cyl(f"cc_{sd}_nose", C(2.9450, 0, 0), C(X_CASE_R + .0040, 0, 0), .0410, seg=40))
    P.append(lib.cyl(f"cc_{sd}_irear", C(2.9450, 0, ZDI), C(X_CASE_R, 0, ZDI), .0290, seg=36))
    # seat of the fan housing: a shelf 11 thick, hollowed about the fan's axis, its front rim leaning over the roof [F: joint contour, S 101-05, 101-10]
    sec = [(2.850, .0980), (2.870, .0980), (2.870, .1200), (2.890, .1200), (2.890, .1400), (2.952, .1400), (2.952, .1555), (2.862, .1555), (2.859, .1120), (2.850, .1120)]
    t0, t1 = (207.0, 276.0) if sd == "L" else (264.0, 299.0)
    P.append(lib.loft(f"cc_{sd}_cradle", [[(x, r * math.cos(t), FAN[0] + r * math.sin(t)) for x, r in sec] for t in np.radians(np.linspace(t0, t1, 30))]))
    P.append(lib.box(f"cc_{sd}_crback", 2.9500, X_CASE_R - .0090, *sorted((s * E0, s * .0450)), ZC + .0400, ZC + .0680))
    if sd == "R":                                           # its end wall falls to the boss of the mounting stud
        bx("crend", 2.8900, X_CASE_R, .0620, .0720, .0100, .0745)
        pr("crback2", [(E0, .0420), (.0700, .0420), (.0700, .0740), (.0450, .0640), (E0, .0540)], 2.9480, X_CASE_R - .0020)
    else:                                                   # rib under the free end
        pr("crrib", [(.0850, .0300), (.0850, .0760), (.1240, .1240), (.1240, .1140), (.1000, .0560)], 2.8740, 2.8800)
    # webs with the main bearings; the first stands free of the front wall, the last ends above the way of the left chain
    web = [(E0, .0850), (.0600, .0830), (.0930, .0620), (.1030, .0460), (.1030, -.0540), (.1000, -.0600), (.0620, -.0860), (E0, -.0860)]
    pr("web0", [(E0, .0580), (.1000, .0580), (.1030, .0460), (.1030, -.0540), (.1000, -.0600), (E0, -.0600)], 2.4980, 2.5210)
    for k, x in enumerate(MAIN_X[1:6]):
        pr(f"web{k + 1}", web, x - .0100, x + .0100)
    pr("web6", [(E0, .0890), (.0300, .0880), (.0750, .0760), (.1000, .0580), (.1030, .0460), (.1030, -.0440), (.0600, -.0480), (.0250, -.0535), (E0, -.0550)], 2.8610, 2.8810)
    bx("ifront", 2.7950, 2.8185, E0, .0300, -.1345, -.0800)                                              # front bearing of the intermediate shaft, carried by the web of the sixth
    # faces of the joint
    xz("jtop", JTOP, E0, .0085)
    xz("jpost", JPOST, E0, .0090)
    xz("jfront", JFRONT, E0, .0085)
    xz("jrear", JREAR, E0, .0300)
    xz("jfoot", JFOOT, E0, .0085)
    xz("jcorner", [(2.940, -.150), (2.977, -.150), (2.974, -.167), (2.965, -.170), (2.961, -.189), (2.938, -.190)], E0, .0130)
    for n, x, z, L, side in JOINT:
        d = max(.0200, L / 1000 - .0230 + .0010) if side == sd or L > 60 else .0200
        if side != sd:
            d = .0200
        P.append(lib.cyl(f"cc_{sd}_lug{n}", C(x, E0, z), C(x, d, z), .0108, seg=22))
        if n in "PQRSTX" or n in "BCDW":                    # the lug falls away to the wall
            h = -.020 if z > 0 else .020
            pr(f"lugr{n}", [(E0, z), (d, z), (.0420, z + h), (E0, z + h)], x - .0040, x + .0040)
    for k, x in enumerate((2.5480, 2.5950, 2.8350, 2.8950)):                                              # ribs from the joint to the walls [F 295, 301]
        pr(f"cr{k}", [(E0, -.1745), (E0, -.1880), (.0064, -.1880), (.0720, -.1800), (.0720, -.1745)], x - .0028, x + .0028)
    for k, x in enumerate(MAIN_X[1:6]):                                                                    # long bosses of the through bolts
        for z in BOLT_Z:
            P.append(lib.cyl(f"cc_{sd}_bo{k}{z}", C(x, .0850, z), C(x, Y_DECK, z), .0120, seg=22))
    x, z = R_REAR[0]
    P.append(lib.cyl(f"cc_{sd}_bo5", C(x, .0600, z), C(x, Y_DECK if sd == "R" else .0850, z), .0120, seg=22))
    # breather chamber across the joint, open upwards, its floor pierced in front
    P.append(lib.prism(f"cc_{sd}_br", oval(2.5500, 0, .0765, .0460, 48), "XY", ZC + .0850, ZC + TOP))
    # bell: half ring round the flywheel, web to the case
    n = 30
    arc = lambda r, a0, a1: [(r * math.cos(q), r * math.sin(q)) for q in np.linspace(a0, a1, n)]           # noqa: E731
    h = math.pi / 2 + .15
    pr("bell", arc(.1520, h, -h) + arc(.1425, -h, h), X_BELL, 2.4830)
    pr("bellweb", arc(.1500, h, -h), 2.4735, 2.4830)
    for k, (t, r) in enumerate(((62, .1500), (24, .1510), (-28, .1510), (-66, .1500))):                    # ears of the four gearbox studs / nuts
        q = math.radians(t)
        P.append(lib.cyl(f"cc_{sd}_ear{k}", C(X_BELL, r * math.cos(q), r * math.sin(q)), C(2.4830, r * math.cos(q), r * math.sin(q)), .0145, seg=22))
    if sd == "R":                                                                                           # the starter's pinion reaches past the joint
        q = math.radians(35.0)
        yp, zp = .1490 * math.cos(q), .1490 * math.sin(q)
        P.append(lib.cyl("cc_R_pinion", C(X_BELL, yp, zp), C(2.4830, yp, zp), .0225, seg=36))
    # sump pad
    P.append(lib.prism(f"cc_{sd}_pad", [(SUMP[0] + .0770 * math.sin(q), s * .0770 * math.cos(q)) for q in np.linspace(-h - .1, h + .1, 40)], "XY", ZC + SUMP[1], ZC - .1700))
    # cylinder seats
    for k, x in enumerate(CYL_X[sd]):
        P.append(lib.cyl(f"cc_{sd}_seat{k}", C(x, .098, 0), C(x, Y_DECK, 0), .0640, seg=48))
    P.append(lib.box(f"cc_{sd}_deck", CYL_X[sd][2] - .056, CYL_X[sd][0] + .056, *sorted((s * .104, s * Y_DECK)), ZC - .056, ZC + .056))
    # sockets of the oil return tubes between the cylinders
    for k in (0, 1):
        x = (CYL_X[sd][k] + CYL_X[sd][k + 1]) / 2
        P.append(lib.cyl(f"cc_{sd}_ret{k}", C(x, .070, -.1115), C(x, .1160, -.1115), .0235, seg=32))
    # chest for the timing chain: flange with a window, narrow above it
    xz("chest", chest_outline(sd, -.0040), .0780, Y_CHEST)
    xz("chestfl", chest_outline(sd), .1400, Y_CHEST)
    P.append(lib.prism(f"cc_{sd}_flare", [(x0r - .0260, s * .0850), (x0r - .0240, s * .0980), (x0r + .0040, s * .1480), (x0r + .0040, s * .0850)], "XY", ZC - .1560, ZC - .0700))      # its front wall widens towards the case [F 295, 301]
    x, z = CHEST_STUDS(sd)[4]                               # long tapered lug of the lower front stud
    P.append(lib.cone(f"cc_{sd}_clug", C(x - .0060, .0950, z + .0040), C(x, Y_CHEST, z), .0125, .0090, seg=22))
    bx("shelf", 2.500, x0r, .080, .1040, .0700, .0750)
    # rear wall of the chest: bosses of the chain guides' bolts, joined in pairs, shelf of the tin over the mounting stud, rib between the two mounting studs
    x9 = X_CASE_R
    P.append(lib.prism(f"cc_{sd}_tin", [(x1r - .002, s * .1500), (min(x1r + .0420, x9 - .0020), s * .1480), (x9, s * (.1000 if sd == "L" else .1400)), (x9, s * .0850), (x1r - .002, s * .0850)], "XY", ZC + .0105, ZC + .0160))
    P.append(lib.prism(f"cc_{sd}_gus", [(x0r - .0290, s * .1030), (x0r - .0290, s * .1080), (x0r, s * .1500), (x0r + .010, s * .1500), (x0r + .010, s * .1030)], "XY", ZC - .0700, ZC - .0640))
    for k, (u, z) in enumerate(RAIL[sd]):
        P.append(lib.cyl(f"cc_{sd}_rail{k}", C(x1r - .0140, u, z), C(x1r + .0045, u, z), .0095, seg=22))
    for k in (0, 2):
        (u0, z0), (u1, z1) = RAIL[sd][k:k + 2]
        P.append(T.spine(f"cc_{sd}_railw{k}", [(C(x1r + .0010, u0, z0), .0030, .0052), (C(x1r + .0010, u1, z1), .0030, .0052)], up=(0, 0, 1), n=4))
    # engine mount bosses on the rear face, ribs of the lower part
    for k, (u, z) in enumerate(MOUNT):
        P.append(lib.cyl(f"cc_{sd}_mb{k}", C(X_CASE_R - .0350, u, z), C(X_CASE_R + .0030, u, z), .0140, seg=24))
    P.append(T.spine(f"cc_{sd}_diag", [(C(X_CASE_R - .0010, *MOUNT[0]), .0032, .0040), (C(X_CASE_R - .0010, *MOUNT[1]), .0032, .0040)], up=(1, 0, 0), n=4))
    for k, x in enumerate((2.548, 2.600, 2.655, 2.790, 2.842)):
        P.append(lib.prism(f"cc_{sd}_rib{k}", yz([(.0950, -.0800), (.1090, -.0800), (.0880, -.1770), (.0740, -.1770)]), "YZ", x - .0032, x + .0032))
    for k, z in enumerate((-.1300, -.1560)):
        P.append(lib.box(f"cc_{sd}_ribx{k}", 2.500, 2.850, *sorted((s * .070, s * (.1000 if k == 0 else .0935))), ZC + z - .0028, ZC + z + .0028))
    cut = []
    cy = lambda n, p, q, r, seg=40: cut.append(lib.cyl(f"cut_{sd}_{n}", p, q, r, seg=seg))                # noqa: E731
    cb = lambda n, x0, x1, u0, u1, z0, z1: cut.append(lib.box(f"cut_{sd}_{n}", x0, x1, *sorted((s * u0, s * u1)), ZC + z0, ZC + z1))      # noqa: E731
    if sd == "L":
        # distributor: collar in a boxy shoulder of the case, the boss of the clamp's stud beside it, behind [S 101-05, F]; relief valve; connection piece
        A = (Vector(DIST(1.0)) - Vector(DIST(0.0))).normalized()
        P.append(lib.cyl("cc_L_dist", DIST(.0450), DIST(.0970), .0215, seg=36))
        p, e = Vector(DIST(.0970)), Vector((1, 0, 0))
        P.append(T.spine("cc_L_distb", [(Vector(DIST(.0450)) + e * .0100, .0300, .0200), (Vector(DIST(.0880)) + e * .0100, .0290, .0190)], up=(1, 0, 0), n=5, smooth_pts=0))
        P.append(lib.cyl("cc_L_dists", p + e * DARM - A * .0420, p + e * DARM, .0088, seg=24))
        P.append(T.spine("cc_L_distw", [(p - A * .0220 + e * .0150, .0060, .0180), (p - A * .0220 + e * DARM, .0060, .0180)], up=tuple(A), n=4))
        P.append(lib.cyl("cc_L_rv", C(2.6900, .060, -.1415), C(2.6900, .1080, -.1415), .0170, seg=24))
        P.append(lib.cyl("cc_L_con", C(2.5960, .060, -.1495), C(2.5960, .1120, -.1495), .0190, seg=24))
        cy("dist", DIST(.0150), DIST(.1300), .0164)
        cy("dbowl", DIST(.1290), DIST(.2100), .0409, 72)                                                  # room for the bowl of the distributor in the seat of the fan housing
        cy("dneck", DIST(SEATD), DIST(.1400), .0250, 48)
        va = A.cross(e)
        cut.append(T.pl("cut_L_dseat", [(0, -.0250), (.0700, -.0170), (.0700, .0170), (0, .0250)], p, e, va, 0, .0450, n=A))      # milled seat of its clamp arm
        cy("rv", C(2.6900, .0500, -.1415), C(2.6900, .1200, -.1415), .0095)
        cy("con", C(2.5960, .0500, -.1495), C(2.5960, .1200, -.1495), .0105)
        cy("conf", C(2.5960, .1120, -.1495), C(2.5960, .1250, -.1495), .0190)
        # thin wall between the way of the left chain and the room of the gears [F]
        pr("thin", [(E0, -.0500), (.0720, -.0420), (.0720, -.1720), (E0, -.1720)], 2.8836, 2.8860)
        # seats of the pump's oil ways
        for k, (x, z) in enumerate(PUMP_WAYS):
            P.append(lib.cyl(f"cc_L_pumpw{k}", C(x, Y_PUMP, z), C(x, .0960, z), .0165, seg=30))
            cy(f"pumpw{k}", C(x, Y_PUMP - .0100, z), C(x, .0800, z), .0080, 24)
        # flat deck in front with two short studs [S 101-05/10, 13]
        bx("deckf", 2.4760, 2.5620, .0400, .0960, .0600, .0930)
        for k, x in enumerate((2.4960, 2.5400)):
            P.append(lib.cyl(f"cc_L_deckb{k}", C(x, .0760, .0850), C(x, .0760, .0985), .0085, seg=22))
        q, d = Vector(UNION31[0]), Vector(UNION31[1]).normalized()
        P.append(lib.cyl("cc_L_u31", q - d * .0340, q + d * .0060, .0120, seg=26))
        cy("u31", q - d * .0140, q + d * .0200, .0056, 22)
        for k in (1, 2):                                    # room for the pump's lower ears and their nuts
            cy(f"pumpear{k}", C(PUMP_STUDS[k][0], -.0100, PUMP_STUDS[k][1]), C(PUMP_STUDS[k][0], .0320, PUMP_STUDS[k][1]), .0125, 28)
        cy("u31f", q + d * .0060, q + d * .0300, .0125, 28)
    else:
        # console of the thermostat and of the oil cooler; bosses of the senders
        bx("con", 2.4760, 2.5890, .0400, .1180, .0600, TOP)
        P.append(lib.cyl("cc_R_well", C(*THERMO, .0800), C(*THERMO, TOP), .0285, seg=40))
        P.append(lib.box("cc_R_conb", 2.4615, 2.5265, .0850, Y_COOL, .3000, .5300))
        P.append(lib.box("cc_R_conc", 2.4615, 2.4760, .1300, Y_COOL, .2860, .3100))                          # corner of the rim with the front lower stud
        x, z = COOL_WAYS[2]
        P.append(lib.cyl("cc_R_conp", (x, .0800, z), (x, Y_COOL, z), .0170, seg=36))
        P.append(T.spine("cc_R_cone", [((x, .1590, z), .0090, .0120), ((COOL_STUDS[3][0], .1590, COOL_STUDS[3][1]), .0090, .0078)], up=(0, 1, 0), n=4))
        P.append(T.spine("cc_R_conf", [((2.4920, .0800, .2800), .0220, .0120), ((2.4920, .1300, .3080), .0250, .0140)], up=(0, 0, 1), n=4))
        P.append(lib.cyl("cc_R_sen", C(TSENS[0] - .0450, *TSENS[1:]), C(*TSENS), .0125, seg=26))
        P.append(lib.cyl("cc_R_sen2", C(SENDER[0], .0600, SENDER[2] - .0200), C(*SENDER), .0125, seg=22))
        P.append(lib.box("cc_R_sen2f", SENDER[0] - .0040, SENDER[0] + .0040, .0800, .1230, ZC + .0450, ZC + SENDER[2] - .0060))
        P.append(lib.cyl("cc_R_plug", C(X_CASE_R - .0200, *PLUG23), C(X_CASE_R - .0010, *PLUG23), .0125, seg=22))
        P.append(lib.cyl("cc_R_gnd", C(*GROUND[:2], .0900), C(*GROUND), .0080, seg=20))                      # boss of the alternator's ground strap
        for k, (x, z) in enumerate(PUMP_STUDS):                                                             # seats of the oil pump, level with the joint
            P.append(lib.cyl(f"cc_R_pump{k}", C(x, -.0005, z), C(x, .0950, z), .0098, seg=22))
        cy("th", C(*THERMO, .0980), C(*THERMO, TOP + .0120), .0232, 48)
        cy("gnd", C(*GROUND[:2], GROUND[2] - .0130), C(*GROUND[:2], GROUND[2] + .0100), .0041, 18)
        cy("sw", C(*SWITCH, TOP - .0140), C(*SWITCH, TOP + .0100), .0086, 28)
        cb("sen2f", SENDER[0] - .0160, SENDER[0] + .0160, SENDER[1], .1600, .0785, .1200)
        q = Vector(C(*RELIEF))
        cy("rv", q - Vector((0, 0, .0070)), q + Vector((0, 0, .0680)), .0095)
        P.append(lib.cyl("cc_R_rv", q, q + Vector((0, 0, .0860)), .0165, seg=24))
        for k, (x, z) in enumerate(COOL_WAYS):
            cy(f"oil{k}", (x, .1200, z), (x, Y_COOL + .0040, z), .0077 if k < 2 else .0088, 24)
        for k, (z0, z1) in enumerate(((.3160, .4070), (.4095, .4740))):                                       # the hollow with a thin rib across it; at the front it is shallower over the flywheel
            cut.append(lib.box(f"cut_R_tray{k}", 2.4785, 2.5205, .1240, Y_COOL + .0040, z0, z1, bevel=.0030))
            cut.append(lib.box(f"cut_R_trayf{k}", 2.4680, 2.4830, .1490, Y_COOL + .0050, z0 + .0002, z1 - .0002, bevel=.0024))
        cut.append(lib.box("cut_R_trayu", 2.4785, 2.5095, .1480, Y_COOL + .0040, .5040, .5340, bevel=.0024))    # pocket between the upper studs
        cut.append(lib.box("cut_R_trayr", 2.5190, 2.5300, .1560, Y_COOL + .0040, .3240, .3600, bevel=.0020))    # gap in the rear rim
        cb("pocket", 2.8960, 2.9270, .0140, .0480, .0535, .0900)                                               # recess in the seat of the fan housing [S 101-10]
    x, z = JOINT_WAY                                        # oil way across the joint with its counterbore on the left
    P.append(lib.cyl(f"cc_{sd}_jway", C(x, E0, z), C(x, .0300, z), .0140, seg=28))
    cy("jway", C(x, -.0100, z), C(x, .0260, z), .0070, 24)
    if sd == "L":
        cy("jwayo", C(x, -.0100, z), C(x, .0014, z), .0106, 30)
    # machined places
    cy("main", C(2.4880, 0, 0), C(2.8840, 0, 0), .0325)
    cy("nose", C(2.9400, 0, 0), C(X_CASE_R + .0200, 0, 0), .0315)
    cy("nose2", C(X_CASE_R - .0090, 0, 0), C(X_CASE_R + .0200, 0, 0), .0342)
    O = (0, 0, FAN[0])
    prof = housing_profile(.0005)
    prof = [(.0600, prof[0][1])] + prof + [(prof[-1][0], 3.0200), (.0600, 3.0200)]
    cut.append(lib.lathe(f"cut_{sd}_fan", prof, origin=O, axis=(1, 0, 0), seg=160, closed=True))
    cy("fanpad", (2.8880, 0, FAN[0]), (2.9505, 0, FAN[0]), .1445, 160)
    front = [(.0400, 2.8300), (.0895, 2.8440), (.1025, 2.8490), (.1055, 2.8570), (.1115, 2.8670), (.1265, 2.8750), (.1345, 2.8830), (.1345, 2.8960), (.0400, 2.8960)]
    cut.append(lib.lathe(f"cut_{sd}_fanf", front, origin=O, axis=(1, 0, 0), seg=160, closed=True))
    cb("rtop", X_CASE_R - .0085, X_CASE_R + .02, -.02, .0450, .0425, .0750)
    cut.append(lib.prism(f"cut_{sd}_br", oval(2.5475, 0, .0525, .0300, 48), "XY", ZC + .1030, ZC + TOP + .0120))
    cb("bro", 2.4965, 2.5140, -.02, .0220, .0500, .1050)
    cb("brf", 2.5145, 2.6090, -.02, .0320, .0780, .0965)                                                   # under the floor
    cy("seal", C(2.4700, 0, 0), C(2.4870, 0, 0), .0550, 60)
    cy("flg", C(2.4860, 0, 0), C(2.5000, 0, 0), .0412, 60)
    cy("sh0", C(2.4860, 0, 0), C(2.5040, 0, 0), .0394, 60)
    cy("sh1", C(2.5210, 0, 0), C(2.5400, 0, 0), .0394, 60)
    for k, x in enumerate(CYL_X[sd]):
        cy(f"bore{k}", C(x, .0700, 0), C(x, .1300, 0), .0517, 72)
        cy(f"face{k}", C(x, Y_DECK, 0), C(x, .1800, 0), .0632, 72)
    cy("sump", C(SUMP[0], 0, -.2000), C(SUMP[0], 0, -.1450), .0616, 64)
    cy("sumpf", C(SUMP[0], 0, -.2150), C(SUMP[0], 0, SUMP[1]), .0785, 64)
    for k in (0, 1):
        x = (CYL_X[sd][k] + CYL_X[sd][k + 1]) / 2
        cy(f"ret{k}", C(x, .0600, -.1115), C(x, .1250, -.1115), .0177, 32)
    cy("int", C(2.7900, 0, ZDI), C(2.8250, 0, ZDI), .0136)
    cy("intr", C(2.9400, 0, ZDI), C(X_CASE_R + .0200, 0, ZDI), .0154)
    cy("intf", C(2.9649, 0, ZDI), C(X_CASE_R + .0200, 0, ZDI), .0200)
    cy("intg", C(2.9400, 0, ZDI), C(2.9551, 0, ZDI), .0200)
    cb("brlid", 2.4735, 2.6300, -.02, .0500, TOP, TOP + .0200)                                              # the breather lid lies flat behind the ridge of the bell
    xc = X_CHAIN[sd]
    cb("clip", xc - .0080, xc + .0080, .0790, .1010, -.1480, -.1360)                                        # round the foot of the lower guide rail
    cy("gear", C(2.8863, 0, ZDI), C(2.9440, 0, ZDI), .0695, 72)                                            # room of the intermediate shaft's gear and of the right sprocket
    cy("cgear", C(2.8818, 0, 0), C(2.9440, 0, 0), .0400, 48)
    if sd == "L":
        cy("thin", C(2.8800, 0, ZDI), C(2.8900, 0, ZDI), .0200, 36)
        cb("way", 2.8600, 2.8834, .0300, .0720, -.1660, -.0560)
    else:                                                   # way of the right chain from its sprocket to the window
        cb("way", 2.9130, 2.9442, .0300, .0780, -.1466, -.0200)
    cy("spr", C(2.8590, 0, ZDI), C(2.8835, 0, ZDI), .0445, 48)                                              # the left sprocket turns in both halves
    cut.append(lib.prism(f"cut_{sd}_win", [(x, ZC + z) for x, z in chest_window(sd)], "XZ", *sorted((s * .0700, s * .1620))))
    if sd == "L":                                           # pockets for the nuts at the seventh bearing, reached through the window
        for x, z in R_REAR:
            cy(f"pocket{z}", C(x, .0850, z), C(x, .1200, z), .0112, 26)
            cb(f"pocketx{z}", x - .0112, x + .0180, .0850, .1140, z - .0112, z + .0112)
    for k, (u, z) in enumerate(RAIL[sd]):
        cy(f"rail{k}", C(x1r - .0200, u, z), C(x1r + .0100, u, z), .0045, 16)
        cy(f"railf{k}", C(x1r + .0045, u, z), C(x1r + .0160, u, z), .0092, 22)                             # spot face
    for n, x, z, L, side in JOINT:
        d = L / 1000 - .0230
        cy(f"lug{n}", C(x, -.01, z), C(x, (d if side == sd else .0165) + .0100, z), .0044, 16)
        if n == "O" and side != sd:
            cy(f"lugf{n}", C(x, .0200, z), C(x, .0400, z), .0092, 24)
        if side == sd:
            cy(f"lugf{n}", C(x, d, z), C(x, d + (.0460 if L > 60 else .0170), z), .0092, 24)               # spot face, room for the nut
    for n, r, z in (("rb0", .0056, R_REAR[0][1]), ("rb1", .0056, R_REAR[1][1])):                           # through holes of the rear web
        cy(n, C(R_REAR[0][0], -.02, z), C(R_REAR[0][0], .1200 if n == "rb0" else (.1000 if sd == "L" else .0300), z), r, 18)
    for x, z in [(x, z) for x in MAIN_X[1:6] for z in BOLT_Z] + ([R_REAR[0]] if sd == "R" else []):            # spot faces of the through bolts
        cy(f"sp{x:.3f}{z:+.2f}", C(x, Y_DECK, z), C(x, .1400, z), .0108, 28)
    if sd == "L":                                           # hexagonal collar let into the joint round the upper hole [F, use unknown]
        cut.append(lib.cyl("cut_L_hexc", C(R_REAR[0][0], -.0100, R_REAR[0][1]), C(R_REAR[0][0], .0060, R_REAR[0][1]), .01365, seg=6))
    for z in CAP_Z:                                         # dowel sleeves 101-10/19 in the joint
        cy(f"dow19{z}", C(CAP_X, -.0100, z), C(CAP_X, .0062, z), .0067, 28)
        cy(f"dow19h{z}", C(CAP_X, -.0100, z), C(CAP_X, .0720, z), .0051, 20)
    for x, z in CHEST_STUDS(sd)[1:4:2]:                     # dowel sleeves 101-05/15 round two studs of the flange
        cy(f"dow{z}", C(x, Y_CHEST - .0060, z), C(x, Y_CHEST + .01, z), .0061, 24)
    for t in (62, 24, -28, -66):
        q, r = math.radians(t), .1500 if abs(t) > 50 else .1510
        cy(f"ear{t}", C(2.44, r * math.cos(q), r * math.sin(q)), C(2.50, r * math.cos(q), r * math.sin(q)), .0053, 16)
    if sd == "R":
        cy("pinion", C(2.4400, yp, zp), C(2.4765, yp, zp), .0170, 32)
        q = Vector(C(*TSENS))
        cy("sen", q - Vector((.0200, 0, 0)), q + Vector((.0100, 0, 0)), .0071, 20)
        cy("plug", C(X_CASE_R - .0180, *PLUG23), C(X_CASE_R + .0100, *PLUG23), .0087, 24)
    cy("pinionr", C(2.4400, 0, 0), C(2.4733, 0, 0), .1423, 120)                                              # flywheel
    # the joint is cut first: a hole that ends blind in the metal is a closed void, and a later cut would turn it into a loose plug
    cut.insert(0, lib.box("cut_split", 2.40, 3.02, *sorted((0, -s * .06)), ZC - .30, ZC + .20))
    ob = T.cast("crankcase_" + sd, P, a, CASE, voxel=.0021, it=7, cut=cut)
    # 101-05/3: head studs M10, upper and lower rows
    for k, x in enumerate(CYL_X[sd]):
        for i, (dx, dz) in enumerate(((-STUD, STUD), (STUD, STUD), (-STUD, -STUD), (STUD, -STUD))):
            lib.cyl(f"headstud_{sd}{k}{i}", C(x + dx, .0950, dz), C(x + dx, .2480, dz), .0044, seg=14, mat="steel_dark" if dz > 0 else "stud_dilavar", asm=a)
            T.thread(f"headstud_t_{sd}{k}{i}", C(x + dx, .2470, dz), C(x + dx, .2660, dz), .0050, a, "steel_dark", pitch=.0015, seg=16)
            T.thread(f"headstud_b_{sd}{k}{i}", C(x + dx, .1130, dz), C(x + dx, .1185, dz), .0050, a, "steel_dark", seg=16)
    if sd == "L":
        lib.ring("case_hexcollar", C(R_REAR[0][0], .0002, R_REAR[0][1]), C(R_REAR[0][0], .0058, R_REAR[0][1]), .01355, .0063, seg=6, mat="steel", asm=a)
        for k, x in enumerate((2.4960, 2.5400)):
            T.thread(f"deck_stud{k}", C(x, .0760, .0975), C(x, .0760, .1150 if k else .1260), .0030, a, "zinc", seg=14)
    else:
        lib.cyl("roll_pin18", (2.9620, .0090, ZC + .0560), (2.9620, .0090, ZC + .0686), .0040, seg=24, mat="steel", asm=a)      # 101-10/18 locates the fan housing
        for k, (x, z) in enumerate(PUMP_STUDS):
            T.thread(f"pump_stud{k}", C(x, .0010, z), C(x, -.0270, z), .0040, a, "zinc", seg=16)
        for k, (x, z) in enumerate(COOL_STUDS):
            T.thread(f"cooler_stud{k}", (x, Y_COOL - .0010, z), (x, Y_COOL + .0180, z), .0040, a, "zinc", seg=16)
    # studs of the chain housing flange 5, 7, 9, 12 with two dowel sleeves 15, and of the engine mount 2, 2A, 3, 6
    zz = CHEST_STUDS(sd)
    for k, (x, z) in enumerate(zz):
        T.thread(f"chest_stud_{sd}{k}", C(x, Y_CHEST - .0010, z), C(x, Y_CHEST + .0210, z), .0040, a, "zinc", seg=16)
        if k in (1, 3):
            lib.ring(f"chest_dowel15_{sd}{k}", C(x, Y_CHEST - .0058, z), C(x, Y_CHEST + .0045, z), .0060, .0046, seg=26, mat="steel", asm=a)
    for k, (u, z) in enumerate(MOUNT):
        T.thread(f"mount_stud_{sd}{k}", C(X_CASE_R, u, z), C(X_CASE_R + .0300, u, z), .0050, a, "zinc", seg=16)
    for k, (t, r) in enumerate(((62, .1500), (24, .1510), (-28, .1510), (-66, .1500))):
        if (sd, k) in (("L", 1), ("L", 3), ("R", 3)):                                                     # three studs, the fourth screw comes from the gearbox side
            q = math.radians(t)
            p = C(X_BELL, r * math.cos(q), r * math.sin(q))
            T.thread(f"bell_stud_{sd}{k}", (2.4800, p[1], p[2]), (X_BELL - .0450, p[1], p[2]), .0050, a, "zinc", seg=16)


ZDI = Z_INTER - ZC
BOLT_Z = (.0582, -.0582)                                     # through bolts beside the main bearings [F: joint face]
GROUND = (2.8450, .0300, .1115)                              # screw of the alternator's ground strap [E]
SEATD = .0970                                                # seat of its clamp arm, from the middle of the pinion [F]
DARM = .0475                                                 # clamp stud of the distributor, behind its axis
MOUNT = ((.0800, -.0015), (.0600, -.1265))                   # studs of the engine bracket on the rear face


def DIST(q):
    """Axis of the distributor, 42 degrees up to the left, passing 40 mm below the crankshaft [F: bare case and long block from behind, cameras fitted]:
    the centre distance of the crossed helical gears 6 : 12 (the distributor turns at half the speed); q runs from their point of contact."""
    return (2.9225, -.0268 - .7431 * q, ZC - .0297 + .6691 * q)


def CHEST_STUDS(sd):
    """Five studs of the chain housing's joint: one above, two behind, two below [S 101-05, 103-05/5, F BaT-165 No 295]."""
    x0, x1 = X_CHEST[sd]
    return ((x0 + .0190, .0450), (x1 - .0070, -.0050), (x1 - .0070, -.0880), (x1 - .0070, -.1520), (x0 + .0190, -.1520))


def chest_outline(sd, g=0.0):
    """Joint face of the chain housing (x, height above the crank): above the window only a narrow strip in front, the distributor stands behind it [S 103-05/5]."""
    x0, x1 = X_CHEST[sd]
    return [(x0 - .0030 - g, -.1655 - g), (x1 + min(g, 0), -.1655 - g), (x1 + min(g, 0), .0100 + g), (x0 + .0320 + g, .0200 + g), (x0 + .0320 + g, .0780 + g), (x0 - .0030 - g, .0780 + g)]


def chest_window(sd):
    """Opening of that joint: the chain runs close behind the front wall; at the rear the frame widens round the two studs."""
    x0, x1 = X_CHEST[sd]
    a, b, r = x0 + .0100, x1 - .0112, .0040
    out = [(a + r - r * math.cos(t), -.1430 + r - r * math.sin(t)) for t in np.linspace(0, math.pi / 2, 5)]
    out += [(b - r + r * math.sin(t), -.1430 + r - r * math.cos(t)) for t in np.linspace(0, math.pi / 2, 5)]
    for z in (-.0880, -.0050):
        out += [(b, z - .0110), (x1 - .0155, z - .0060), (x1 - .0155, z + (.0060 if z < -.05 else .0080))] + ([(b, z + .0110)] if z < -.05 else [])
    out += [(x0 + .0275, .0140), (x0 + .0265, .0180), (x0 + .0235, .0210), (a + r, .0210), (a + .0010, .0200), (a, .0170)]
    return out


def crankcase():
    e = root()
    half("R", 1, e)
    a = T_asm("crankcase_left", "Crankcase, left half", e, {"Material": "aluminium"}, (0, -1, 0))
    half("L", -1, a)
    C = lambda x, y, z: (x, y, ZC + z)                                                                    # noqa: E731
    # 101-10/25 through bolts with washers 27 and O-rings 26, cap nuts 101-05/26 on the left: beside every main bearing
    b = T_asm("case_bolts", "Crankcase through bolts", e, {"Size": "M10, 11 bolts and three studs"}, (0, 1, 0))
    for k, x, z in [(k, x, z) for k, x in enumerate(MAIN_X[1:6]) for z in BOLT_Z] + [(5, *R_REAR[0])]:
        u, v = Y_DECK + .0002, Y_DECK + .0002 if k < 5 else .0852                                         # the left end of the last one lies inside the chain chest
        T.bolt(f"case_bolt{k}{z:+.2f}", C(x, u, z), (0, 1, 0), .015, b, mat="zinc", h=.0090, washer=.0100, shank=.0046, L=u + v)
        lib.ring(f"case_oring{k}{z:+.2f}", C(x, -v, z), C(x, -v - .0012, z), .0080, .0050, seg=20, mat="rubber", asm=b)
        lib.cyl(f"case_nutw{k}{z:+.2f}", C(x, -v, z), C(x, -v - .0018, z), .0100, seg=24, mat="zinc", asm=b)
        lib.lathe(f"case_capnut{k}{z:+.2f}", [(0, 0), (.0087, 0), (.0087, .0085), (.0080, .0092)], origin=C(x, -v - .0018, z), axis=(0, -1, 0), seg=6, mat="zinc", asm=b, smooth=25)
        lib.sphere(f"case_capdome{k}{z:+.2f}", C(x, -v - .0098, z), .0074, seg=18, rings=10, mat="zinc", asm=b)
    x, z = R_REAR[1]                                                                                       # stud 101-10/16 with the plain nut 101-05/23 and the spring washer 22
    lib.cyl("case_stud16", C(x, .0250, z), C(x, -.0860, z), .0046, seg=14, mat="zinc", asm=b)
    lib.ring("case_springw22", C(x, -.0852, z), C(x, -.0874, z), .0090, .0052, seg=24, mat="zinc", asm=b)
    T.nut("case_nut23", C(x, -.0874, z), (0, -1, 0), .015, b, h=.0080, bore=.0050, stud=.003)
    for z in CAP_Z:                                                                                        # studs 11 of the left half
        u = .1240
        lib.cyl(f"case_stud11{z:+.2f}", C(CAP_X, -.0750, z), C(CAP_X, u + .0080, z), .0046, seg=14, mat="zinc", asm=b)
        lib.cyl(f"case_nut11w{z:+.2f}", C(CAP_X, u, z), C(CAP_X, u + .0018, z), .0098, seg=24, mat="zinc", asm=b)
        lib.lathe(f"case_nut11{z:+.2f}", [(0, 0), (.0087, 0), (.0087, .0085), (.0080, .0092)], origin=C(CAP_X, u + .0018, z), axis=(0, 1, 0), seg=6, mat="zinc", asm=b, smooth=25)
        lib.sphere(f"case_nut11d{z:+.2f}", C(CAP_X, u + .0098, z), .0074, seg=18, rings=10, mat="zinc", asm=b)
        lib.ring(f"case_dowel19{z:+.2f}", C(CAP_X, -.0060, z), C(CAP_X, .0060, z), .0066, .0051, seg=26, mat="steel", asm=a)      # 101-10/19 sleeves round the two studs
    # joint of the halves, 101-10/4, 5, 12..15 with washers 20 and lock nuts 21; 11 the bolt at the lower rear corner
    f = T_asm("case_flange_nuts", "Crankcase flange nuts", e, {"Size": "M8"}, (0, -1, 0))
    for n, x, z, L, side in JOINT:
        w = -1 if side == "L" else 1                                                                      # side of the nut
        d = L / 1000 - .0230
        lib.cyl(f"flange_stud{n}", C(x, -w * .0140, z), C(x, w * (d + .0080), z), .0039, seg=14, mat="zinc", asm=f if n == "O" else e)
        T.nut(f"flange_nut{n}", C(x, w * (d + .0001), z), (0, w, 0), .013, f, h=.0065, bore=.0040, washer=.0080, nyloc=True)
        if n == "O":
            T.bolt("flange_bolt11", C(x, .0201, z), (0, 1, 0), .013, f, mat="zinc", h=.0055, washer=.0080, shank=.0039, L=.0100)
    # 103-15/3 bolts of the two chain guides in the left half, rings 4
    g = T_asm("chain_guide_bolts", "Chain guide bolts", e, {"Size": "8 bolts with sealing rings"}, (1, 0, 0))
    for sd, s, _ in SIDES:
        x = X_CHEST[sd][1] + .0045
        for k, (u, z) in enumerate(RAIL[sd]):
            lib.ring(f"guide_bolt_seal_{sd}{k}", C(x, s * u, z), C(x + .0015, s * u, z), .0080, .0050, seg=22, mat="copper", asm=g)
            T.bolt(f"guide_bolt_{sd}{k}", C(x + .0015, s * u, z), (1, 0, 0), .013, g, mat="zinc", h=.0060, shank=.0040, L=.0360)
    sump(e)
    breather(e)
    senders(e)


def sump(e):
    """101-05/38..42: strainer between two gaskets, lid with the drain plug set off the middle, eight nuts."""
    x, z = SUMP[0], ZC + SUMP[1]
    a = T_asm("sump_lid", "Oil strainer lid", e, {"Diameter": "152 mm"}, (0, 0, -1))
    hol = [(.0666 * math.cos(q), .0666 * math.sin(q)) for q in np.linspace(math.pi / 8, 2 * math.pi + math.pi / 8, 8, endpoint=False)]
    disc = lambda r: [(x + p, q) for p, q in lib.circle2d(0, 0, r, 72)]                                   # noqa: E731
    hh = [lib.circle2d(x + p, q, .0033, 14) for p, q in hol]
    b = T_asm("oil_strainer", "Oil strainer", e, None, (0, 0, -1))
    lib.prism("strainer_gasket0", disc(.0757), "XY", z - .0006, z, holes=hh + [lib.circle2d(x, 0, .0583, 60)], mat="gasket", asm=b)
    lib.prism("strainer_plate", disc(.0760), "XY", z - .0016, z - .0006, holes=hh + [lib.circle2d(x, 0, .0440, 48)], mat="zinc", asm=b)
    lib.lathe("strainer_cup", [(.0588, -.0010), (.0605, 0), (.0583, .0060), (.0555, .0170), (.0506, .0215), (.0108, .0232), (.0108, .0219), (.0497, .0202), (.0543, .0162), (.0572, .0050)], origin=(x, 0, z - .0006), axis=(0, 0, 1), seg=60, closed=True, mat="mesh_steel", asm=b)
    lib.lathe("strainer_rim", [(.0583, 0), (.0613, 0), (.0611, .0045), (.0581, .0050)], origin=(x, 0, z - .0006), axis=(0, 0, 1), seg=60, closed=True, mat="zinc", asm=b)
    lib.prism("strainer_gasket1", disc(.0757), "XY", z - .0022, z - .0016, holes=hh + [lib.circle2d(x, 0, .0583, 60)], mat="gasket", asm=b)
    # lid 40: black painted plate; the middle is pressed out in the shape of a kidney round the flat seat of the plug on the left [F BaT-165 No 295]
    p = (x, -.0340, z)
    R, rb, f = .0545, .0240, .0077                          # the kidney's circle, the bay round the plug, rounding of its horns
    ld = lib.prism("sump_lid_plate", disc(.0760), "XY", z - .0050, z - .0022, holes=hh, mat="black_paint", asm=a, bevel=.0008)
    d = -p[1]                                               # u: from the plug to the right
    # a horn's circle of radius f touches the kidney's circle from inside and the bay from outside
    r1, r2 = R - f, rb + f
    c = (r1 * r1 - r2 * r2 + d * d) / (2 * d)               # measured from the lid's middle towards the plug
    hq = math.sqrt(r1 * r1 - c * c)
    a1, a2 = math.atan2(hq, -c), math.atan2(hq, d - c)      # directions of the horn's centre from the middle and from the plug
    K = [(R * math.cos(q), R * math.sin(q)) for q in np.linspace(-a1, a1, 60)]
    K += [(-c + f * math.cos(q), hq + f * math.sin(q)) for q in np.linspace(a1, a2 + math.pi, 12)[1:-1]]
    K += [(-d + rb * math.cos(q), rb * math.sin(q)) for q in np.linspace(a2, -a2, 26)]
    K += [(-c + f * math.cos(q), -hq + f * math.sin(q)) for q in np.linspace(-a2 - math.pi, -a1, 12)[1:-1]]
    lib.prism("sump_lid_kidney", [(x + v, u) for u, v in K], "XY", z - .0112, z - .0040, mat="black_paint", asm=a, bevel=.0024)
    lib.lathe("sump_lid_boss", [(0, -.0040), (.0195, -.0040), (.0195, -.0062), (.0185, -.0070), (0, -.0070)], origin=p, axis=(0, 0, 1), seg=40, mat="black_paint", asm=a)
    lib.ring("sump_plug_seal", (p[0], p[1], z - .0070), (p[0], p[1], z - .0085), .0135, .0108, seg=36, mat="copper", asm=a)
    T.bolt("sump_plug", (p[0], p[1], z - .0083), (0, 0, -1), .019, a, mat="zinc", h=.0085, washer=.0138, shank=.0108, L=.0130, wt=.0030)
    for k, (u, v) in enumerate(hol):
        lib.cyl(f"sump_stud{k}", (x + u, v, z + .0100), (x + u, v, z - .0060), .0029, seg=12, mat="zinc", asm=e)
        T.nut(f"sump_nut{k}", (x + u, v, z - .0050), (0, 0, -1), .010, a, h=.0055, bore=.0030, washer=.0058, stud=.0022)
    return ld


def breather(e):
    """101-05/36, 37: oval lid with the hose stub, 37A and 37B temperature switches, four M6 nuts."""
    a = T_asm("breather_lid", "Crankcase breather lid", e, None, (0, 0, 1))
    x, y, z = BREATH[0], 0.0, ZC + TOP
    T.pl("breather_gasket", oval(0, 0, .0705, .0450), (x, y, z), (1, 0, 0), (0, 1, 0), 0, .0006, holes=[oval(.0010, 0, .0525, .0300)], mat="gasket", asm=a, bevel=0)
    P = [lib.prism("br_pl", oval(x, y, .0705, .0450), "XY", z + .0006, z + .0066)]
    P.append(lib.loft("br_dome", [[(x + p, y + q, z + h) for p, q in oval(0, 0, m, w)] for m, w, h in ((.0560, .0300, .004), (.0540, .0285, .012), (.0490, .0245, .0180), (.0400, .0180, .0205))]))
    d = Vector((.10, .78, .62)).normalized()                                                              # the stub leans to the right [S 101-05/37]
    c = Vector((x + .014, y, z + .010))
    P.append(lib.cyl("br_neck", c, c + d * .0330, .0140, seg=28))
    for k, dx in enumerate((-.030, -.006)):
        P.append(lib.cyl(f"br_b{k}", (x + dx, y - .010, z + .010), (x + dx, y - .010 - .0100, z + .0290), .0098, seg=22))
    st = [(p * BREATH[1], q * BREATH[2]) for q in (1, -1) for p in (-1, 1)]
    for k, (u, v) in enumerate(st):
        P.append(lib.cyl(f"br_e{k}", (x + u, y + v, z + .0006), (x + u, y + v, z + .0082), .0085, seg=20))
    T.cast("breather_body", P, a, "arm_cast", voxel=.0011, it=7)
    lib.lathe("breather_stub", [(.0098, .030), (.0138, .030), (.0138, .0440), (.0146, .0460), (.0140, .0480), (.0098, .0480)], origin=c, axis=d, seg=32, closed=True, mat="arm_cast", asm=a)
    for k, (u, v) in enumerate(st):
        lib.cyl(f"breather_stud{k}", (x + u, y + v, z - .0100), (x + u, y + v, z + .0095), .0029, seg=12, mat="zinc", asm=e)
        T.nut(f"breather_nut{k}", (x + u, y + v, z + .0082), (0, 0, 1), .010, a, h=.0050, bore=.0030, washer=.0060, stud=.002)
    for k, dx in enumerate((-.030, -.006)):                                                               # 37A sensor with a blade, 37B thermo valve with two hose nipples; sealing rings 37C
        p, d2 = Vector((x + dx, y - .0200, z + .0290)), Vector((0, -.0100, .0190)).normalized()
        lib.ring(f"breather_sens_seal{k}", p, p + d2 * .0015, .0092, .0062, seg=24, mat="copper", asm=a)
        T.bolt(f"breather_sens{k}", p + d2 * .0015, d2, .017, a, mat="brass", h=.0070)
        lib.cyl(f"breather_sens_b{k}", p + d2 * .008, p + d2 * .0170, .0062, seg=20, mat="plastic_black" if k else "brass", asm=a)
        if k == 0:
            T.pl("breather_sens_blade", [(-.0032, 0), (.0032, 0), (.0032, .0090), (-.0032, .0090)], p + d2 * .0165, (1, 0, 0), d2, -.0004, .0004, mat="brass", asm=a, bevel=0)
        else:
            for w in (-1, 1):
                lib.cyl(f"breather_valve_n{w}", p + d2 * .0150, p + d2 * .0300 + Vector((.0060 * w, 0, 0)), .0021, seg=12, mat="brass", asm=a)


def senders(e):
    """Right half: thermostat 37, switch 47 in socket 44, sender 45 on block 48, sensor 28 and plug 23, valves, cover 39. Left: valve, connection 18."""
    C = lambda x, y, z: (x, y, ZC + z)                                                                    # noqa: E731
    a = T_asm("oil_thermostat", "Oil thermostat", e, {"Opens at": "83 °C"}, (0, 0, 1))
    p = C(*THERMO, TOP)
    lib.lathe("thermostat_body", [(0, -.0380), (.0180, -.0380), (.0200, -.0365), (.0200, -.0320), (.0226, -.0300), (.0226, -.0060), (.0215, -.0050), (.0215, 0), (0, 0)], origin=p, axis=(0, 0, 1), seg=44, mat="arm_cast", asm=a)
    lib.lathe("thermostat_oring", [(.0208, -.0036), (.0238, -.0036), (.0238, -.0010), (.0208, -.0010)], origin=p, axis=(0, 0, 1), seg=40, closed=True, mat="rubber", asm=a)
    T.pl("thermostat_flange", [(q[0], q[1]) for q in oval(0, 0, .0340, .0235)], p, (.8, .6, 0), (-.6, .8, 0), 0, .0055, mat="arm_cast", asm=a, bevel=.0008)
    lib.lathe("thermostat_top", [(0, .0050), (.0200, .0050), (.0195, .0085), (.0150, .0090), (.0145, .0120), (.0080, .0125), (.0080, .0160), (0, .0165)], origin=p, axis=(0, 0, 1), seg=36, mat="zinc", asm=a)
    lib.cyl("thermostat_pin", (p[0], p[1], p[2] + .0160), (p[0], p[1], p[2] + .0230), .0035, seg=16, mat="brass", asm=a)
    for k, w in enumerate((-1, 1)):
        q = (p[0] + .8 * .0275 * w, p[1] + .6 * .0275 * w, p[2] + .0055)
        T.nut(f"thermostat_nut{k}", q, (0, 0, 1), .010, a, h=.0050, bore=.0030, washer=.0060, stud=.002)
        lib.cyl(f"thermostat_stud{k}", (q[0], q[1], p[2] - .010), (q[0], q[1], q[2] + .003), .0029, seg=12, mat="zinc", asm=e)
    b = T_asm("oil_senders", "Oil pressure and temperature senders", e, None, (0, .3, 1))
    # 43 ring, 44 reducing socket, 47 pressure switch, on the console
    q = Vector(C(*SWITCH, TOP))
    lib.ring("switch_seal", q, q + Vector((0, 0, .0015)), .0118, .0090, seg=28, mat="copper", asm=b)
    T.bolt("switch_socket", q + Vector((0, 0, .0015)), (0, 0, 1), .022, b, mat="zinc", h=.0085, washer=.0133, shank=.0088, L=.012, wt=.0020)
    T.bolt("switch_hex", q + Vector((0, 0, .0120)), (0, 0, 1), .019, b, mat="zinc", h=.0065)
    lib.lathe("switch_body", [(0, .0180), (.0085, .0180), (.0085, .0260), (.0065, .0290), (.0065, .0350), (0, .0355)], origin=q, axis=(0, 0, 1), seg=24, mat="plastic_black", asm=b)
    lib.box("switch_blade", q.x - .0004, q.x + .0004, q.y - .0032, q.y + .0032, q.z + .0350, q.z + .0430, mat="brass", asm=b)
    # 48 block with rings 49, 45 pressure sender, 50 socket with 33, 34
    d = Vector((0, 1, 0))
    q = Vector(C(*SENDER))
    lib.ring("sender_seal", q, q + d * .0015, .0088, .0060, seg=24, mat="copper", asm=b)
    lib.box("sender_block", q.x - .0125, q.x + .0125, q.y + .0015, q.y + .0430, q.z - .0112, q.z + .0125, mat="zinc", asm=b, bevel=.0012)
    lib.ring("sender_seal2", (q.x, q.y + .0305, q.z + .0125), (q.x, q.y + .0305, q.z + .0140), .0088, .0060, seg=24, mat="copper", asm=b)
    r = Vector((q.x, q.y + .0305, q.z + .0140))                              # clear of the fan housing
    T.bolt("sender_hex", r, (0, 0, 1), .017, b, mat="zinc", h=.0070)
    lib.lathe("sender_can", [(0, .0070), (.0160, .0070), (.0195, .0100), (.0205, .0130), (.0205, .0165), (.0192, .0175), (.0192, .0355), (.0175, .0380), (0, .0390)], origin=r, axis=(0, 0, 1), seg=44, mat="zinc_yellow", asm=b)
    lib.cyl("sender_isol", r + Vector((0, 0, .0385)), r + Vector((0, 0, .0430)), .0075, seg=20, mat="plastic_black", asm=b)
    T.thread("sender_post", r + Vector((0, 0, .0420)), r + Vector((0, 0, .0490)), .0024, b, "brass")
    T.nut("sender_nut", r + Vector((0, 0, .0435)), (0, 0, 1), .007, b, h=.003, bore=.0024, mat="brass")
    w = q + d * .0430
    T.bolt("sender_union", w, d, .014, b, mat="zinc_yellow", h=.0070)
    T.bolt("sender_union_nut", w + d * .0090, d, .014, b, mat="zinc_yellow", h=.0100)
    # 28 temperature sensor, 22 rings, 23 plug
    q, d = Vector(C(*TSENS)), Vector((1, 0, 0))
    lib.ring("tsens_seal", q, q + d * .0015, .0088, .0070, seg=24, mat="copper", asm=b)
    T.bolt("tsens_hex", q + d * .0015, d, .017, b, mat="brass", h=.0070, shank=.0069, L=.0100)
    lib.cyl("tsens_isol", q + d * .008, q + d * .0150, .0065, seg=20, mat="plastic_black", asm=b)
    lib.box("tsens_blade", q.x + .015, q.x + .0230, q.y - .0004, q.y + .0004, q.z - .0032, q.z + .0032, mat="brass", asm=b)
    q, d = Vector(C(X_CASE_R - .0010, *PLUG23)), Vector((1, 0, 0))                                    # 22, 23
    lib.ring("plug23_seal", q, q + d * .0015, .0118, .0090, seg=26, mat="copper", asm=e)
    T.bolt("plug23", q + d * .0015, d, .017, e, mat="zinc", h=.0045, washer=.0120, shank=.0085, L=.009)
    # relief and bypass valves: piston, spring, guide, ring, plug
    v = T_asm("oil_relief_valve", "Oil pressure relief valve", e, None, (0, 0, -1))
    q = Vector(C(*RELIEF))
    lib.lathe("relief_piston", [(0, .0650), (.0085, .0650), (.0090, .0640), (.0090, .0400), (.0070, .0400), (.0070, .0620), (0, .0620)], origin=q, axis=(0, 0, 1), seg=28, mat=STEEL, asm=v)
    lib.spring("relief_spring", (q.x, q.y, q.z + .0110), .0062, .0009, .0480, turns=11, mat="steel", asm=v)
    lib.lathe("relief_guide", [(0, .0020), (.0085, .0020), (.0085, .0050), (.0042, .0055), (.0042, .0500), (0, .0505)], origin=q, axis=(0, 0, 1), seg=24, mat="zinc", asm=v)
    lib.ring("relief_seal", q, q - Vector((0, 0, .0015)), .0118, .0090, seg=28, mat="copper", asm=v)
    T.bolt("relief_plug", q - Vector((0, 0, .0015)), (0, 0, -1), .017, v, mat="zinc", h=.0080, washer=.0125, shank=.0088, L=.0060, wt=.0025)
    v = T_asm("oil_bypass_valve", "Oil bypass valve", e, None, (0, -1, 0))
    q, d = Vector(C(2.6900, -.1080, -.1415)), Vector((0, -1, 0))
    lib.lathe("bypass_piston", [(0, -.0560), (.0085, -.0560), (.0090, -.0550), (.0090, -.0270), (.0070, -.0270), (.0070, -.0530), (0, -.0530)], origin=q, axis=d, seg=28, mat=STEEL, asm=v)
    lib.spring("bypass_spring", tuple(q - d * .0520), .0060, .0010, .0480, turns=10, axis=tuple(d), mat="steel", asm=v)
    lib.ring("bypass_seal", q, q + d * .0015, .0118, .0090, seg=28, mat="copper", asm=v)
    T.bolt("bypass_plug", q + d * .0015, d, .017, v, mat="zinc", h=.0080, washer=.0125, shank=.0088, L=.0060, wt=.0025)
    v = T_asm("oil_connection", "Oil line connection piece", e, None, (0, -1, 0))
    q = Vector(C(2.5960, -.1120, -.1495))     # [F 295, 301: triangulated 2.592]
    lib.ring("connection_seal", q, q + d * .0015, .0134, .0110, seg=28, mat="copper", asm=v)
    T.bolt("connection_hex", q + d * .0015, d, .027, v, mat="zinc", h=.0090, shank=.0104, L=.0130)
    T.thread("connection_thread", q + d * .0100, q + d * .0280, .0130, v, "zinc")
    # cover 39 of the intermediate shaft: three-armed casting, gasket 40, nuts 41
    v = T_asm("intermediate_cover", "Intermediate shaft cover", e, None, (1, 0, 0))
    x, z = X_CASE_R, Z_INTER
    ang = [math.radians(t) for t in (90, 210, 330)]
    out = []
    for k in range(72):
        t = 2 * math.pi * k / 72
        out.append((max(.0270, max(.0355 - .0175 * (abs((t - q + math.pi) % (2 * math.pi) - math.pi) / .45) ** 2 for q in ang)) * math.cos(t),
                    max(.0270, max(.0355 - .0175 * (abs((t - q + math.pi) % (2 * math.pi) - math.pi) / .45) ** 2 for q in ang)) * math.sin(t)))
    ex, ey, n = (0, 1, 0), (0, 0, 1), (1, 0, 0)
    T.pl("inter_gasket", out, (x, 0, z), ex, ey, 0, .0005, n=n, holes=[lib.circle2d(0, 0, .0205, 32)], mat="gasket", asm=v, bevel=0)
    T.pl("inter_cover", out, (x, 0, z), ex, ey, .0005, .0060, n=n, mat="arm_cast", asm=v, bevel=.0008)
    lib.ring("inter_cover_rib", (x + .0055, 0, z), (x + .0100, 0, z), .0165, .0130, seg=36, mat="arm_cast", asm=v, bevel=.0006)
    for k, t in enumerate(ang):
        c = Vector((x + .0060, .0292 * math.cos(t), z + .0292 * math.sin(t)))
        T.pl(f"inter_cover_web{k}", [(-.0018, .0010), (.0018, .0010), (.0018, .0140), (-.0018, .0140)], (x, 0, z), (0, -math.sin(t), math.cos(t)), (0, math.cos(t), math.sin(t)), .0056, .0098, n=n, mat="arm_cast", asm=v, bevel=.0004)
        T.nut(f"inter_nut{k}", c, n, .010, v, h=.0055, bore=.0030, washer=.0060, stud=.002, nyloc=True)
        lib.cyl(f"inter_stud{k}", c - Vector((.015, 0, 0)), c + Vector((.003, 0, 0)), .0029, seg=12, mat="zinc", asm=e)


# --------------------------------------------------------------------------------------------------- crankshaft
def crankshaft():
    e = root()
    a = T_asm("crankshaft", "Crankshaft", e, {"Stroke": "70.4 mm", "Main bearings": "8"}, (0, -1, 0))
    F = "steel_forged"
    X = lambda x: (x, 0, ZC)                                                                              # noqa: E731
    lib.lathe("crank_flange", [(.0140, 0), (.0390, 0), (.0400, .0010), (.0400, .0270), (.0300, .0280), (.0300, .0420), (.0140, .0420)], origin=X(2.4700), axis=(1, 0, 0), seg=60, closed=True, mat=STEEL, asm=a)
    for k, x in enumerate(MAIN_X):
        lib.cyl(f"crank_main{k}", X(x - .0118), X(x + .0118), .0300, seg=56, mat=STEEL, asm=a)
    for k, (x, t) in enumerate(zip(PIN_X, PIN_A)):
        q = math.radians(t)
        c, r = math.cos(q), math.sin(q)
        lib.cyl(f"crank_pin{k}", (x - .0112, RC * c, ZC + RC * r), (x + .0112, RC * c, ZC + RC * r), .0280, seg=52, mat=STEEL, asm=a)
        # web: pear round the pin and the journal; counterweights on six of the twelve [S 102-00]
        for w in (-1, 1):
            big = (w < 0) == (k % 2 == 0)
            o = [(RC + .0330 * math.cos(v), .0330 * math.sin(v)) for v in np.linspace(-1.35, 1.35, 18)]
            if big:
                o += [(-.0785 * math.cos(v), .0785 * math.sin(v)) for v in np.linspace(1.32, -1.32, 30)]
            else:
                o += [(-.0345 * math.cos(v), .0345 * math.sin(v)) for v in np.linspace(1.1, -1.1, 18)]
            pts = [(u * c - v * r, u * r + v * c) for u, v in o]
            lo, hi = sorted((x + w * .0110, x + w * .0178))
            lib.prism(f"crank_web{k}{w}", [(p, ZC + z) for p, z in pts], "YZ", lo, hi, mat=F, asm=a, bevel=.0014)
    # nose: seats of the gears, bearing 8, pulley; thread for the bolt
    lib.lathe("crank_nose", [(0, 0), (.0290, 0), (.0290, .0080), (.0210, .0083), (.0210, .0560), (.0205, .0570), (.0155, .0580), (.0155, .1308), (.0145, .1318), (.0062, .1318), (.0062, .1000), (0, .1000)], origin=X(MAIN_X[6] + .0110), axis=(1, 0, 0), seg=48,
              mat=STEEL, asm=a)
    xg = 2.8862                                             # [F: right half with the shafts, cameras fitted: gears at 2.896 and 2.9225, +-3]
    g = T_asm("timing_gear", "Timing gear", a, {"Teeth": "28"}, (1, 0, 0))
    gear("timing_gear_w", (xg, 0, ZC), (1, 0, 0), 28, .0405, .0353, .0210, .0200, g, "steel_gear", helix=.08, bore=.0212, at=((0, 0, -1), .5))
    lib.ring("timing_ring", X(xg + .0202), X(xg + .0281), .0265, .0212, seg=40, mat=STEEL, asm=g)             # 9
    gear("distributor_gear", (xg + .0283, 0, ZC), (1, 0, 0), 6, .0307, .0267, .0212, .0160, g, "bronze", helix=2.19, bore=.0212, steps=26, sub=5)
    lib.ring("timing_circlip", X(xg + .0445), X(xg + .0461), .0245, .0205, seg=36, mat="steel", asm=g)
    lib.box("timing_key", xg + .001, xg + .044, -.0025, .0025, ZC + .0190, ZC + .0240, mat="steel", asm=g)
    # 21: shells I..VII and the sleeve VIII
    for k, x in enumerate(MAIN_X):
        w = .0110
        for sd, s, _ in SIDES:
            m = T_asm(f"main_bearings_{sd}", f"Main bearing shells, {_}", e, {"Journal": "60 mm"}, (0, s, 0)) if k == 0 else next(z for z in lib.ASSEMBLIES if z.key == "main_bearings_" + sd)
            half_shell(f"main_shell_{sd}{k}", X(x), (1, 0, 0), s, .0301, .0324, w * .98, m, flange=.0385 if k == 0 else 0)
    n8 = T_asm("bearing_8", "Main bearing No. 8", e, None, (1, 0, 0))
    x8 = 2.9362                                             # [F: right half with the shafts: 2.937 ... 2.973, +-3]
    lib.lathe("bearing8_sleeve", [(.0156, 0), (.0305, 0), (.0313, .0010), (.0313, .0170), (.0290, .0174), (.0290, .0214), (.0313, .0218), (.0313, .0270), (.0290, .0274), (.0290, .0314), (.0313, .0318), (.0313, .0396), (.0260, .0396), (.0260, .0300), (.0156, .0300)],
              origin=X(x8), axis=(1, 0, 0), seg=52, closed=True, mat="arm_cast", asm=n8)
    for k, d in enumerate((.0194, .0294)):
        T.clip_ring(f"bearing8_oring{k}", X(x8 + d), (1, 0, 0), .0303, n8, mat="rubber", w=.0020)
    lib.lathe("crank_seal_rear", [(.0152, .0010), (.0165, 0), (.0250, 0), (.0252, .0010), (.0252, .0095), (.0225, .0095), (.0225, .0030), (.0175, .0030)], origin=X(X_CASE_R - .0090), axis=(1, 0, 0), seg=48, closed=True, mat="rubber", asm=n8)
    s1 = T_asm("crank_seal_front", "Crankshaft seal, flywheel side", e, None, (-1, 0, 0))
    lib.lathe("crank_seal", [(.0402, .0020), (.0425, 0), (.0545, 0), (.0549, .0010), (.0549, .0110), (.0510, .0110), (.0510, .0030), (.0440, .0030)], origin=X(2.4745), axis=(1, 0, 0), seg=64, closed=True, mat="seal_red", asm=s1)
    # 12A pulley with the timing marks and a second groove for the compressor belt [K 930 102 023 05: 81-, SC, M559], 13 pin, 14 washer, 15 bolt; 114 mm [S; D section 114-119], which also fits the belt of 695 mm over the 85 mm pulley of the fan
    p = T_asm("crank_pulley", "Crankshaft pulley", e, dict([("Diameter", "114 mm"), ("Belt grooves", "2")]), (1, 0, 0))
    x = X_BELT - .0041
    lib.lathe("pulley_body", [(.0158, -.0060), (.0240, -.0060), (.0240, .0020), (.0415, .0030), (.0445, .0010), (.0465, -.0030), (.0565, -.0030), (.0570, -.0022), (.0570, -.0012), (.0473, .0023), (.0473, .0059), (.0570, .0094), (.0570, .0108), (.0473, .0153), (.0473, .0189), (.0570, .0234), (.0570, .0250), (.0563, .0256),
                              (.0460, .0256), (.0445, .0240), (.0430, .0070), (.0240, .0060), (.0220, .0130), (.0070, .0130), (.0070, .0070), (.0158, .0070)], origin=X(x), axis=(1, 0, 0), seg=72, closed=True, mat="zinc_yellow", asm=p)
    for t in (90, 85, 65, 330, 210):
        q = math.radians(t)
        lib.box(f"pulley_mark{t}", x + .0247, x + .0257, -.0004, .0004, .0480, .0566, rot=None, mat="black_paint", asm=p)
        o = lib.ASSEMBLIES and p.parts[-1]
        T_rot(o, X(0), q - math.pi / 2)
    T.bolt("pulley_bolt", X(x + .0130), (1, 0, 0), .019, p, mat="zinc", h=.0080, washer=.0140, shank=.0058, L=.0330, wt=.0030)
    lib.cyl("pulley_pin", (x + .0080, .0090, ZC), (x + .0135, .0090, ZC), .0030, seg=12, mat="steel", asm=p)
    # 2 flywheel with the ring of nine screws, 3 pilot bearing with three screws
    f = T_asm("flywheel", "Flywheel", e, {"Diameter": "267 mm"}, (-1, 0, 0))
    x = 2.4700
    disc = lib.lathe("flywheel_disc", [(.0210, 0), (.0400, 0), (.0415, -.0010), (.0800, -.0010), (.0830, .0008), (.1330, .0008), (.1335, .0002), (.1335, -.0110), (.1328, -.0118), (.0800, -.0118), (.0780, -.0100), (.0425, -.0080), (.0405, -.0060), (.0210, -.0060)], origin=X(x), axis=(1, 0, 0),
              seg=110, closed=True, mat=STEEL, asm=f)
    for k in range(9):                                                                                      # threads for the screws of the clutch
        q = 2 * math.pi * k / 9 + .17
        T.cut_each(disc, [lib.cyl(f"fwcut{k}", (x - .0200, .1240 * math.cos(q), ZC + .1240 * math.sin(q)), (x + .0100, .1240 * math.cos(q), ZC + .1240 * math.sin(q)), .0042, seg=20)])
    lib.ring("flywheel_face", X(x - .0117), X(x - .0121), .1130, .0750, seg=96, mat="disc_face", asm=f)
    for k in range(9):
        q = 2 * math.pi * k / 9
        T.allen(f"flywheel_screw{k}", (x - .0058, .0305 * math.cos(q), ZC + .0305 * math.sin(q)), (-1, 0, 0), .0078, f, mat="steel_dark", h=.0085, L=.0280)
    lib.lathe("pilot_bearing", [(.0108, -.0095), (.0205, -.0095), (.0208, -.0090), (.0208, -.0062), (.0138, -.0060), (.0138, .0120), (.0108, .0120)], origin=X(x), axis=(1, 0, 0), seg=40, closed=True, mat=STEEL, asm=f)
    for k in range(12):
        q = 2 * math.pi * k / 12
        lib.cyl(f"pilot_needle{k}", (x - .008, .0109 * math.cos(q), ZC + .0109 * math.sin(q)), (x + .011, .0109 * math.cos(q), ZC + .0109 * math.sin(q)), .0011, seg=8, mat="chrome", asm=f)
    for k in range(3):
        q = 2 * math.pi * k / 3 + .5
        T.allen(f"pilot_screw{k}", (x - .0095, .0165 * math.cos(q), ZC + .0165 * math.sin(q)), (-1, 0, 0), .0032, f, mat="steel_dark", h=.0025)


def T_rot(ob, c, q):
    """Turns a finished mesh about the crank axis direction x through c."""
    from mathutils import Matrix
    c = Vector(c)
    ob.data.transform(Matrix.Translation(c) @ Matrix.Rotation(q, 4, "X"))
    return ob


def gear(name, c, axis, z, ra, rf, hub, w, asm, mat, helix=0.0, bore=0.0, steps=5, web=None, holes=0, at=None, sub=1):
    """Toothed wheel: tip ra, root rf, width w from c along axis; helix - turn over the width (rad); at = (direction, .5 a tooth | 0 a gap points there)."""
    c, d = Vector(c), Vector(axis).normalized()
    u, v, _ = T.basis(d)
    a0 = 0.0 if at is None else math.atan2(Vector(at[0]).dot(v), Vector(at[0]).dot(u)) - 2 * math.pi * at[1] / z
    n = z * 8
    prof = []
    for i in range(n):
        ph = (i % 8) / 8
        r = {0: rf, 1: rf, 2: rf + (ra - rf) * .55, 3: ra, 4: ra, 5: ra, 6: rf + (ra - rf) * .55, 7: rf}[i % 8]
        prof.append((r, a0 + 2 * math.pi * (i // 8 + ph) / z))
    if sub > 1:                                                                                           # few teeth: more points round the arcs
        q = [p for a_, b_ in zip(prof, prof[1:] + [(prof[0][0], prof[0][1] + 2 * math.pi)]) for p in [(a_[0] + (b_[0] - a_[0]) * f / sub, a_[1] + (b_[1] - a_[1]) * f / sub) for f in range(sub)]]
        prof = q
    st = 2 if not helix else steps
    secs = []
    for k in range(st):
        t = k / (st - 1)
        secs.append([tuple(c + d * (w * t) + (u * math.cos(q + helix * t) + v * math.sin(q + helix * t)) * r) for r, q in prof])
    if bore:                                                                                              # closed ring body: outer sections, then the bore
        b = [[tuple(c + d * (w * t) + (u * math.cos(q) + v * math.sin(q)) * bore) for _, q in prof] for t in (1, 0)]
        ob = lib.loft(name, secs + b + [secs[0]], cap=False, mat=mat, asm=asm, smooth=35)
    else:
        ob = lib.loft(name, secs, mat=mat, asm=asm, smooth=35)
    return ob


def half_shell(name, c, axis, s, ri, ro, hw, asm, flange=0.0, mat="bearing_shell"):
    c, d = Vector(c), Vector(axis).normalized()
    Q = np.linspace(-math.pi / 2 + .004, math.pi / 2 - .004, 28)
    if flange:
        rz = [(ri, -hw), (flange, -hw), (flange, -hw + .0022), (ro, -hw + .0024), (ro, hw - .0024), (flange, hw - .0022), (flange, hw), (ri, hw)]
    else:
        rz = [(ri, -hw), (ro, -hw), (ro, hw), (ri, hw)]
    secs = [[tuple(c + d * z + Vector((0, s * math.cos(q), math.sin(q))) * r) for r, z in rz] for q in Q]
    return lib.loft(name, secs, mat=mat, asm=asm, smooth=30)


# --------------------------------------------------------------------------------------------------- rods, pistons, cylinders
def piston_pos(k):
    """Crank pin and piston pin of throw k (from the flywheel)."""
    s = -1 if k % 2 == 0 else 1
    q = math.radians(PIN_A[k])
    y, z = RC * math.cos(q), RC * math.sin(q)
    return s, Vector((PIN_X[k], y, ZC + z)), Vector((PIN_X[k], y + s * math.sqrt(ROD ** 2 - z * z), ZC))


NUM = {0: 3, 1: 6, 2: 2, 3: 5, 4: 1, 5: 4}


def rods():
    e = root()
    for k in range(6):
        s, A, B = piston_pos(k)
        n = NUM[k]
        d = (B - A).normalized()
        side = Vector((1, 0, 0)).cross(d)
        x = Vector((1, 0, 0))
        a = T_asm(f"rod_{n}", f"Connecting rod, cylinder {n}", e, {"Length": "127.8 mm between centres"}, (0, s, 0))
        P2 = lambda u, v: (u, v)                                                                          # noqa: E731, F841
        # big end: ring with the shoulders of the bolts, cap split off by a fine joint
        cs = [(.0385 * math.cos(q), .0385 * math.sin(q)) for q in np.linspace(math.pi * .74, math.pi * 1.26, 14)]
        cap = [(-.0006, .0445), (-.0170, .0445), (-.0175, .0350)] + cs + [(-.0175, -.0350), (-.0170, -.0445), (-.0006, -.0445)]
        hole = lib.circle2d(0, 0, .0301, 48)
        half_h = [(.0301 * math.cos(q), .0301 * math.sin(q)) for q in np.linspace(-math.pi / 2 - .02, -3 * math.pi / 2 + .02, 30)]
        T.pl(f"rod{n}_cap", cap + half_h, A - x * .0109, d, side, 0, .0218, n=x, mat="steel_forged", asm=a, bevel=.0008)
        rod_o = [(.0006, -.0445), (.0220, -.0445), (.0300, -.0330), (.0420, -.0170), (.1100, -.0105), (.1165, -.0155)] + \
                [(ROD + .0185 * math.cos(q), .0185 * math.sin(q)) for q in np.linspace(-2.2, 2.2, 22)] + [(.1165, .0155), (.1100, .0105), (.0420, .0170), (.0300, .0330), (.0220, .0445), (.0006, .0445)]
        half_r = [(.0301 * math.cos(q), .0301 * math.sin(q)) for q in np.linspace(math.pi / 2 - .02, -math.pi / 2 + .02, 30)]
        T.pl(f"rod{n}_ends", rod_o + half_r, A - x * .0060, d, side, 0, .0120, n=x, holes=[lib.circle2d(ROD, 0, .0126, 32)], mat="steel_forged", asm=a, bevel=.0010)
        for w, (u0, u1) in enumerate(((.0006, .0230),)):
            T.pl(f"rod{n}_big{w}", [(u0, -.0445), (.0215, -.0445), (.0290, -.0330), (.0330, -.0180), (.0330, .0180), (.0290, .0330), (.0215, .0445), (u0, .0445)] + half_r, A - x * .0109, d, side, 0, .0218, n=x, mat="steel_forged", asm=a, bevel=.0008)
        for i, t in enumerate((-.0085, .0085)):
            T.pl(f"rod{n}_flange{i}", [(.0310, t - .0022 + (t > 0) * 0), (.1140, t * .85 - .0022), (.1140, t * .85 + .0022), (.0310, t * 1.6 + .0022)], A - x * .0100, d, side, 0, .0200, n=x, mat="steel_forged", asm=a, bevel=.0008)
        lib.ring(f"rod{n}_small", B - x * .0110, B + x * .0110, .0180, .0125, seg=40, mat="steel_forged", asm=a, bevel=.0008)
        lib.ring(f"rod{n}_bush", B - x * .0110, B + x * .0110, .0126, .0111, seg=36, mat="bronze", asm=a)
        for i, w in enumerate((-1, 1)):                                                                   # 18 bolts, 19 nuts
            q = A + side * (w * .0372)
            lib.cyl(f"rod{n}_bolt{i}", q - d * .0230, q + d * .0270, .0043, seg=14, mat="steel_dark", asm=a)
            T.bolt(f"rod{n}_bolthead{i}", q + d * .0215, d, .0125, a, mat="steel_dark", h=.0060)
            T.nut(f"rod{n}_nut{i}", q - d * .0172, -d, .0130, a, mat="steel_dark", h=.0080, bore=.0045, stud=.001)
        for w in (-1, 1):                                                                                 # 20 shells
            Q = np.linspace(-math.pi / 2 + .01, math.pi / 2 - .01, 24)
            secs = [[tuple(A + x * z + (d * (w * math.cos(q)) + side * math.sin(q)) * r) for r, z in ((.0281, -.0105), (.0300, -.0105), (.0300, .0105), (.0281, .0105))] for q in Q]
            lib.loft(f"rod{n}_shell{w}", secs, mat="bearing_shell", asm=a, smooth=30)
        # piston 102-05/1 with rings 2, pin and circlips 4
        p = T_asm(f"piston_{n}", f"Piston, cylinder {n}", e, {"Bore": "95 mm"}, (0, s, 0))
        ax = (0, s, 0)
        o = B
        g = lambda z: [(.0474, z), (.0432, z), (.0432, z + .0017), (.0474, z + .0017)]                    # noqa: E731
        lib.lathe(f"piston{n}_crown", [(0, .0350), (.0360, .0350), (.0405, .0100), (.0410, -.0010), (.0474, -.0010)] + g(.0110) + g(.0185) + g(.0262) + [(.0473, .0375), (.0465, .0391), (.0440, .0391), (.0420, .0400), (.0280, .0455), (.0140, .0478), (0, .0484)], origin=o, axis=ax, seg=80,
                  mat="arm_cast", asm=p)
        for i, z in enumerate((.0112, .0187, .0264)):
            lib.ring(f"piston{n}_ring{i}", tuple(o + Vector((0, s * z, 0))), tuple(o + Vector((0, s * (z + .0014), 0))), .04748, .0440, seg=72, mat="steel_dark" if i else "steel", asm=p)
        for i, m in enumerate((-1, 1)):                                                                   # skirts on the thrust sides, cut away round the pin
            sec = []
            for t in np.linspace(-1.02, 1.02, 22):
                lo = -.0240 + .0080 * (abs(t) / 1.02) ** 3
                sec.append([tuple(o + Vector((r * math.sin(t), s * y, m * r * math.cos(t)))) for r, y in ((.0474, 0), (.0474, lo), (.0440, lo), (.0430, 0))])
            lib.loft(f"piston{n}_skirt{i}", sec, mat="arm_cast", asm=p, smooth=50)
            lib.ring(f"piston{n}_boss{i}", tuple(o + x * (m * .0135)), tuple(o + x * (m * .0350)), .0178, .0110, seg=36, mat="arm_cast", asm=p, bevel=.0008)
            lib.box(f"piston{n}_bossweb{i}", *sorted((o.x + m * .0150, o.x + m * .0340)), *sorted((o.y + s * .0090, o.y + s * .0250)), o.z - .0150, o.z + .0150, mat="arm_cast", asm=p)
            T.clip_ring(f"piston{n}_clip{i}", tuple(o + x * (m * .0338)), (1, 0, 0), .0100, p, mat="steel", w=.0009)
        w = T_asm(f"piston_pin_{n}", f"Piston pin, cylinder {n}", p, {"Diameter": "22 mm"}, (1, 0, 0))
        lib.ring(f"piston{n}_pin", tuple(o - x * .0325), tuple(o + x * .0325), .0109, .0068, seg=36, mat="steel_brushed", asm=w, bevel=.0008)


def bitten(P, bolts, r0):
    """Outline P pulled back towards the centre where a round (x, z, r) lies across it, never inside r0."""
    out = []
    for a, b in zip(P, P[1:] + P[:1]):
        for f in np.linspace(0, 1, 6, endpoint=False):
            u, v = a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f
            d = math.hypot(u, v)
            for x, z, r in bolts:
                t, w = (u * x + v * z) / d, abs(u * z - v * x) / d
                if t > 0 and w < r and d > t - math.sqrt(r * r - w * w):
                    q = max(r0, t - math.sqrt(r * r - w * w))
                    u, v, d = u * q / d, v * q / d, q
            out.append((u, v))
    return out


def scallop(r, bite, n=144):
    """Circle with four bites for the head studs."""
    R0, out = STUD * math.sqrt(2), []
    for q in np.linspace(0, 2 * math.pi, n, endpoint=False):
        d = (q % (math.pi / 2)) - math.pi / 4
        h = bite ** 2 - (R0 * math.sin(d)) ** 2
        t = min(r, R0 * math.cos(d) - math.sqrt(h)) if h > 0 else r
        out.append((t * math.cos(q), t * math.sin(q)))
    return out


def cylinders():
    """The lower flange and the first two fins are cut away round the through bolts of the crankcase, which end between the cylinders."""
    e = root()
    for sd, s, nm in SIDES:
        for k, x in enumerate(CYL_X[sd]):
            n = k + 1 + (3 if sd == "R" else 0)
            a = T_asm(f"cylinder_{n}", f"Cylinder {n}", e, {"Bore": "95 mm", "Wall": "Nikasil"}, (0, s, 0))
            o, ax = (x, 0, ZC), (0, s, 0)
            lib.lathe(f"cylinder{n}_barrel", [(.0475, .0870), (.0510, .0870), (.0515, .0880), (.0515, Y_DECK + .0004), (.0545, Y_DECK + .0004), (.0545, .1235), (.0540, .1960), (.0540, Y_TDC - .0020), (.0535, Y_TDC - .0020), (.0535, Y_TDC), (.0475, Y_TDC)],
                      origin=o, axis=ax, seg=80, closed=True, mat="cyl_alu", asm=a)
            bolts = [(xb - x, z, .0112) for xb, z in [(xb, z) for xb in MAIN_X[1:6] for z in BOLT_Z] + [R_REAR[0]] if abs(xb - x) < .08]
            for nm, r, y0, y1 in (("foot", .0605, Y_DECK + .0004, .1225), ("top", .0612, .1962, Y_TDC - .0020)):
                T.pl(f"cylinder{n}_{nm}", bitten(scallop(r, .0062), bolts if nm == "foot" else (), .0545), (x, s * y0, ZC), (1, 0, 0), (0, 0, 1), 0, y1 - y0, n=(0, s, 0), holes=[lib.circle2d(0, 0, .0538, 64)], mat="cyl_alu", asm=a, bevel=.0004)
            lib.ring(f"cylinder{n}_bore", (x, s * .0875, ZC), (x, s * (Y_TDC - .0002), ZC), .0477, .04752, seg=72, mat="nikasil", asm=a)
            # fins: round, cut flat towards the neighbours, notched for the four studs [S 102-05]
            fin = []
            for q in np.linspace(0, 2 * math.pi, 72, endpoint=False):
                u, v = .0700 * math.cos(q), .0700 * math.sin(q)
                fin.append((max(-.0572, min(.0572, u)), max(-.0660, min(.0660, v))))
            holes = [lib.circle2d(0, 0, .0535, 48)] + [lib.circle2d(i * STUD, j * STUD, .0068, 14) for i in (-1, 1) for j in (-1, 1)]
            notch = [(i * STUD, j * STUD, .0068) for i in (-1, 1) for j in (-1, 1)]                        # the two small fins end at the studs
            for i in range(13):
                y = .1262 + i * .00535
                T.pl(f"cylinder{n}_fin{i}", fin if i > 3 else bitten([(u * .915 if abs(v) > .03 else u, v * .915) for u, v in fin] if i < 2 else fin, bolts + (notch if i < 2 else []), .0545), (x, s * y, ZC), (1, 0, 0), (0, 0, 1), 0, .0019, n=(0, s, 0), holes=holes[:1] if i < 2 else holes, mat="cyl_alu", asm=a, bevel=0)
            g = T_asm(f"cylinder_seal_{n}", f"Cylinder base gasket {n}", a, {"Thickness": "0.25 mm"}, (0, s, 0))
            rim = bitten(scallop(.0605, .0060), bolts, .0545)
            T.pl(f"cylinder{n}_gasket", rim, (x, s * Y_DECK, ZC), (1, 0, 0), (0, 0, 1), .0001, .0004, n=(0, s, 0), holes=[lib.circle2d(0, 0, .0518, 48)], mat="copper", asm=g, bevel=0)
            lib.ring(f"cylinder{n}_ce", (x, s * (Y_TDC - .0021), ZC), (x, s * (Y_TDC + .0003), ZC), .0562, .0540, seg=64, mat="steel", asm=g)


def build():
    ROOT.clear()
    crankcase()
    crankshaft()
    rods()
    cylinders()
