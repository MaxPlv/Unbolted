"""Ignition of the 930.16: catalogue 901-00 (distributor, leads, plugs, coil, CDI box).
The steering lock (27..34) and the control unit of the oxygen sensor (37..41) belong to the cabin."""
import math

import bpy
import numpy as np
from mathutils import Matrix, Vector

from carkit import lib
from . import kit as T
from .engine_case import gear, oval, DIST, DARM, SEATD, T_asm, root
from .engine_fan import COIL, coil_point, sheet
from .engine_head import PLUG, Bank
from .spec import *  # noqa: F401,F403

ZC = Z_CRANK
AX = (Vector(DIST(1.0)) - Vector(DIST(0.0))).normalized()                   # axis of the distributor, up to the left
U, V = Vector((1, 0, 0)), AX.cross(Vector((1, 0, 0))).normalized()          # to the rear; upwards to the right
SEAT = SEATD                                                # clamp arm on the crankcase; all heights along the axis from the middle of the pinion [F: Bosch 0 237 306 001 lying on its side]
LEAD = .0036                                                # screened lead OD 7.2 [E: standard 7 mm lead]


def D(q, x=0.0, v=0.0):
    return Vector(DIST(q)) + U * x + V * v


def way(deg):
    """Unit vector across the axis, 0 = to the rear, counted towards V."""
    t = math.radians(deg)
    return U * math.cos(t) + V * math.sin(t)


VW = way(-33.0)                                             # the vacuum unit looks to the rear and down [F: distributor in place, from behind]
VC, VL = D(.1610) + VW * .0520, AX.cross(VW).normalized()
VAC = VC + VW * .0320 + VL * .0170                          # end of its nipple


def lathe(name, prof, q, **kw):
    return lib.lathe(name, prof, origin=D(q), axis=AX, **kw)


def ubox(name, q, r, deg, hr, ht, hq, asm, mat, bevel=.0008):
    """Block on the distributor: at height q, r from its axis in the direction deg, half sizes outwards, sideways, along the axis."""
    ob = lib.box(name, -hr, hr, -ht, ht, -hq, hq, mat=mat, asm=asm, bevel=bevel)
    o, m = way(deg), Matrix.Identity(4)
    m.col[0][:3], m.col[1][:3], m.col[2][:3] = o, AX.cross(o), AX
    m.translation = D(q) + o * r
    ob.data.transform(m)
    return ob


def hose(name, P, r, asm, mat="lead_dark", seg=12, k=9):
    return lib.tube(name, T.smooth_path(P, k), r, seg=seg, mat=mat, asm=asm)


# --------------------------------------------------------------------------------------------------- distributor
PIN = (1, .0035)                                            # hand and phase of the pinion's teeth
TOWER, TOW0 = .0330, 8.0                                    # circle of the towers and the place of the first [F]
TOP = .2520                                                 # end of the towers along the axis
CLIPS = (35.0, 215.0)


def distributor(e):
    a = T_asm("distributor", "Distributor", e, {"Make": "Bosch", "Triggering": "contactless"}, (0, -.743, .669))
    # shaft housing with the groove of ring 4, neck, bowl, clamp arm
    lathe("dist_shank", [(.0060, .0230), (.0122, .0230), (.0128, .0236), (.0128, .0328), (.0151, .0332), (.0151, .0610), (.0134, .0614), (.0134, .0666), (.0151, .0670), (.0151, .0818), (.0161, .0822), (.0161, SEAT + .0004), (.0061, SEAT + .0004)], 0, seg=48, closed=True, mat="cyl_alu", asm=a)
    lathe("dist_ring4", [(.0134 + .0011 + .0012 * math.cos(q), .0640 + .0022 * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 14, endpoint=False)], 0, seg=44, closed=True, mat="rubber", asm=a)
    P = [lathe("dist_neck", [(.0062, SEAT), (.0225, SEAT), (.0232, SEAT + .0008), (.0232, .1290), (.0250, .1345), (.0062, .1345)], 0, seg=60, closed=True, mat="cyl_alu", asm=a)]
    q = [(0, -.0205), (.0180, -.0200), (.0340, -.0135), (.0540, -.0105)] + [(.0540 + .0105 * math.cos(t), .0105 * math.sin(t)) for t in np.linspace(-1.2, 1.2, 9)] + [(.0540, .0105), (.0340, .0135), (.0180, .0200), (0, .0205)]
    P.append(T.pl("dist_arm", q, D(SEAT), U, V, .0001, .0130, holes=[oval(DARM, 0, .0072, .0047, 24)], n=AX, mat="cyl_alu", asm=a, bevel=.0010))
    P.append(ubox("dist_block", .1210, .0170, 0, .0090, .0150, .0120, a, "cyl_alu"))
    ob = lib.join("dist_foot", P, asm=a)
    T.safe_cut(ob, [lib.cyl("cut_dfoot", D(.09), D(.14), .0062, seg=30)])
    lathe("dist_bowl", [(.0062, .1335), (.0235, .1335), (.0300, .1345), (.0335, .1365), (.0346, .1400), (.0346, .1535), (.0395, .1545), (.0395, .1788), (.0406, .1794), (.0406, .1848), (.0372, .1850), (.0372, .1888), (.0352, .1890), (.0352, .1560), (.0310, .1530), (.0310, .1420), (.0280, .1385), (.0062, .1385)], 0, seg=80, closed=True, mat="cyl_alu", asm=a, smooth=35)
    ubox("dist_boss", .1455, .0325, 82, .0050, .0125, .0085, a, "cyl_alu", .0012)                         # boss with the oval plug beside the marks
    T.pl("dist_plug", oval(0, 0, .0072, .0048), D(.1455) + way(82) * .0374, AX.cross(way(82)), AX, 0, .0009, n=way(82), mat="zinc", asm=a, bevel=.0002)
    lib.cyl("dist_shaft", D(-.0123), D(.2020), .0058, seg=24, mat="steel_brushed", asm=a)
    # 36 pinion with pin 35: twelve teeth, driven by the six of the gear on the crankshaft
    gear("dist_pinion", D(-.0085), AX, 12, .0127, .0087, .0059, .0170, a, "steel_gear", helix=PIN[0] * .29, bore=.0059, steps=8, at=(tuple(V * math.cos(PIN[1]) + U * math.sin(PIN[1])), .5))
    lib.ring("dist_pinion_hub", D(.0086), D(.0224), .0085, .0059, seg=32, mat="steel_gear", asm=a)
    lib.cyl("dist_pin", D(.0135, -.0092), D(.0135, .0092), .0018, seg=12, mat="steel", asm=a)
    # stud of the crankcase behind the axis with the washers 5, 6 and the nut 7 on the slotted arm
    T.thread("dist_stud", D(SEAT - .0120, DARM), D(SEAT + .0270, DARM), .0040, a, "zinc", seg=16)
    lib.ring("dist_washer6", D(SEAT + .0130, DARM), D(SEAT + .0146, DARM), .0085, .0043, seg=28, mat="zinc", asm=a)
    lib.ring("dist_washer5", D(SEAT + .0146, DARM), D(SEAT + .0164, DARM), .0070, .0042, seg=28, mat="zinc", asm=a)
    T.nut("dist_nut7", D(SEAT + .0164, DARM), AX, .013, a, h=.0065, bore=.0041)
    # 2 vacuum unit: its bent foot is screwed to the bowl, its rod runs inside
    v = T_asm("dist_vacuum", "Vacuum unit", a, None, tuple(VW))
    lib.lathe("vac_can", [(0, 0), (.0110, 0), (.0150, .0015), (.0270, .0040), (.0305, .0062), (.0305, .0082), (.0270, .0092), (.0240, .0145), (.0200, .0200), (.0110, .0235), (0, .0240)], origin=VC, axis=VW, seg=56, mat="zinc", asm=v, smooth=30)
    lib.cyl("vac_rod", VC - VW * .0170, VC + VW * .001, .0022, seg=12, mat="steel", asm=v)
    T.pl("vac_bracket", [(-.0150, -.0080), (.0150, -.0080), (.0150, .0080), (-.0150, .0080)], VC, VL, AX, -.0016, -.0001, n=VW, mat="zinc", asm=v, bevel=.0003)
    for k in (-1, 1):
        T.pl(f"vac_leg{k}", [(-.0145, -.0050), (0, -.0080), (0, .0080), (-.0145, .0050)], VC + VL * k * .0142, VW, AX, -.0008, .0008, mat="zinc", asm=v, bevel=.0003)
        T.pl(f"vac_foot{k}", [(0, -.0050), (.0100, -.0050), (.0100, .0050), (0, .0050)], VC - VW * .0145 + VL * k * .0142, VL * k, AX, -.0008, .0008, n=VW, mat="zinc", asm=v, bevel=.0003)
    lib.tube("vac_nipple", T.smooth_path([VC + VW * .0225 + VL * .0010, VC + VW * .0275 + VL * .0020, VC + VW * .0310 + VL * .0070, VAC], 6), .0028, seg=12, mat="zinc", asm=v)
    # 9 lead of the pulse generator with its plug, from the socket in front
    ubox("dist_line9_clip", .1700, .0415, 150, .0050, .0080, .0060, a, "plastic_black", .0010)
    o = way(150)
    P = [D(.1700) + o * .0455, D(.1730) + o * .0500, D(.1810) + o * .0540, D(.1920) + o * .0560, D(.2000) + o * .0570]
    hose("dist_line9", P, .0025, a, mat="plastic_black")
    d = (P[-1] - P[-2]).normalized()
    lib.cone("dist_line9_boot", P[-1] - d * .001, P[-1] + d * .0080, .0045, .0085, mat="rubber", asm=a)
    lib.cyl("dist_line9_plug", P[-1] + d * .0080, P[-1] + d * .0250, .0085, seg=26, mat="plastic_black", asm=a)
    # clips of the cap with their long lever ends
    for s, w in zip((1, -1), CLIPS):
        o = way(w)
        path = [D(q) + o * r for r, q in ((.0402, .1480), (.0422, .1530), (.0424, .1760), (.0440, .1900), (.0438, .2020), (.0422, .2050), (.0450, .2110), (.0480, .2290))]
        T.spine(f"dist_clip{s}", [(p, .0055, .0006) for p in path], up=tuple(o), k=12, n=8, mat="steel_dark", asm=a)
        lib.cyl(f"dist_clipr{s}", D(.1535) + o * .0395, D(.1535) + o * .0436, .0018, seg=14, mat="steel", asm=a)
    # 10 dust cover, 3 rotor
    b = T_asm("rotor", "Rotor", a, None, (0, -.743, .669))
    lathe("dist_dust10", [(.0070, .1862), (.0345, .1862), (.0345, .1880), (.0300, .1885), (.0265, .1900), (.0120, .1902), (.0070, .1890)], 0, seg=56, closed=True, mat="plastic_black", asm=b)
    lathe("rotor_hub", [(.0059, .1915), (.0125, .1915), (.0125, .2015), (.0180, .2030), (.0180, .2075), (.0110, .2095), (0, .2105), (0, .2022), (.0059, .2022)], 0, seg=40, closed=True, mat="bakelite", asm=b)
    T.pl("rotor_arm", lib.fillet2d([(-.0220, -.0110), (.0170, -.0110), (.0235, -.0060), (.0235, .0060), (.0170, .0110), (-.0220, .0110)], .003), D(.2030), way(128), way(218), 0, .0045, n=AX, mat="bakelite", asm=b, bevel=.0006)
    T.pl("rotor_blade", [(-.0040, -.0030), (.0278, -.0045), (.0278, .0045), (-.0040, .0030)], D(.2077), way(128), way(218), 0, .0010, n=AX, mat="brass", asm=b, bevel=0)
    # 8 cap: skirt with a high rim, six towers level with it and the taller one in the middle [F]
    k = T_asm("distributor_cap", "Distributor cap", a, {"Material": "Bakelite"}, (0, -.743, .669))
    P = [lathe("dcp_shell", [(.0415, .1852), (.0415, .1970), (.0400, .1980), (.0394, .2090), (.0372, .2180), (.0330, .2220), (.0120, .2230), (0, .2230), (0, .2180), (.0100, .2180), (.0290, .2170), (.0333, .2120), (.0345, .2030), (.0375, .1985), (.0375, .1852)], 0, seg=72, closed=True, mat="bakelite", asm=k)]
    ring = [math.radians(TOW0 + 60 * j) for j in range(6)]
    for j, t in enumerate(ring):
        P.append(lib.cone(f"dcp_tower{j}", D(.2140, TOWER * math.cos(t), TOWER * math.sin(t)), D(TOP, TOWER * math.cos(t), TOWER * math.sin(t)), .0092, .0078, seg=30, mat="bakelite", asm=k))
    P.append(lib.cone("dcp_centre", D(.2190), D(TOP + .0090), .0100, .0078, seg=30, mat="bakelite", asm=k))
    for w in CLIPS:
        P.append(ubox(f"dcp_lug{w:.0f}", .1995, .0400, w, .0030, .0060, .0030, k, "bakelite", .0006))
    cap = lib.join("dist_cap8", P, asm=k)
    T.safe_cut(cap, [lib.cyl(f"cut_dc{j}", D(TOP - .0180, TOWER * math.cos(t), TOWER * math.sin(t)), D(TOP + .01, TOWER * math.cos(t), TOWER * math.sin(t)), .0042, seg=20) for j, t in enumerate(ring)] + [lib.cyl("cut_dcc", D(TOP - .0090), D(TOP + .02), .0042, seg=20)])
    return a


def tower(j):
    if j is None:
        return D(TOP + .0090)
    t = math.radians(TOW0 + 60 * j)
    return D(TOP, TOWER * math.cos(t), TOWER * math.sin(t))


def boot23(name, p, d, asm):
    """23 suppression connector on a tower: metal sleeve with a rubber collar and boot, L47 OD25 at the collar [S]; slimmer where six stand in a ring."""
    p, d = Vector(p), Vector(d).normalized()
    q = p - d * .0170
    lib.lathe(name, [(.0084, 0), (.0104, 0), (.0104, .0160), (.0112, .0166), (.0112, .0200), (.0104, .0206), (.0104, .0250), (.0118, .0262), (.0118, .0320), (.0090, .0345), (.0070, .0400), (.0056, .0470), (.0036, .0470), (.0036, .0195), (.0084, .0185)], origin=q, axis=d, seg=32, closed=True, mat="rubber", asm=asm, smooth=30)
    lib.ring(name + "_ring", q + d * .0040, q + d * .0140, .0107, .01045, seg=32, mat="zinc", asm=asm)
    return q + d * .0470


# --------------------------------------------------------------------------------------------------- plugs, connectors, leads
def plug_axis(b, k):
    x = b.x[k]
    A, B = Vector(b(x + b.d * PLUG[0][0], *PLUG[0][1:])), Vector(b(x + b.d * PLUG[1][0], *PLUG[1][1:]))
    return A, (B - A).normalized(), (B - A).length


def plugs(e):
    out = {}
    for sd, s in (("L", -1), ("R", 1)):
        b = Bank(sd)
        a = T_asm(f"spark_plugs_{sd}", f"Spark plugs, {'left' if s < 0 else 'right'} bank", e, {"Type": "Bosch W 3 CC"}, (0, s, .3))
        c = T_asm(f"plug_connectors_{sd}", f"Spark plug connectors, {'left' if s < 0 else 'right'}", e, None, (0, s, .3))
        for k in range(3):
            A, d, L = plug_axis(b, k)
            A = A + d * .0008                               # the thread ends flush with the chamber
            seat = .0202
            T.thread(f"plug_{sd}{k}_thr", A, A + d * (seat - .0020), .0068, a, mat="zinc", pitch=.00125)
            lib.lathe(f"plug_{sd}{k}_body", [(0, seat - .0021), (.0066, seat - .0021), (.0066, seat - .0001), (.0092, seat), (.0096, seat + .0015), (.0088, seat + .0030), (.0100, seat + .0034), (.0100, seat + .0070), (0, seat + .0070)], origin=A, axis=d, seg=36, mat="zinc", asm=a)
            T.nut(f"plug_{sd}{k}_hex", A + d * (seat + .0072), d, .0208, a, h=.0090, bore=.0060)
            lib.lathe(f"plug_{sd}{k}_cer", [(0, seat + .0100), (.0078, seat + .0100), (.0078, seat + .0190), (.0062, seat + .0210), (.0050, seat + .0215), (.0050, .0610 - .0070), (0, .0610 - .0070)], origin=A, axis=d, seg=30, mat="ceramic", asm=a)
            lib.cyl(f"plug_{sd}{k}_term", A + d * .0535, A + d * .0640, .0031, seg=18, edge=.0006, mat="zinc", asm=a)
            lib.cyl(f"plug_{sd}{k}_el", A - d * .0016, A + d * .0010, .0013, seg=12, mat="steel", asm=a)
            w = Vector((1, 0, 0))
            w = (w - d * w.dot(d)).normalized()
            lib.tube(f"plug_{sd}{k}_gnd", [A + w * .0058 + d * .0010, A + w * .0058 - d * .0026, A - d * .0026 - w * .0010], .0008, seg=8, fillet=.0012, mat="steel", asm=a)
            # 21: lower sleeve over the hexagon, tube, sealing disc on the valve cover, elbow with the lead
            q0 = seat + .0172
            top = L + .0185                                 # outer face of the cover's boss
            n = f"conn_{sd}{k}"
            lib.lathe(n + "_sleeve", [(.0080, q0), (.0103, q0), (.0103, q0 + .0260), (.0092, q0 + .0280), (.0080, q0 + .0290)], origin=A, axis=d, seg=32, closed=True, mat="rubber", asm=c)
            lib.lathe(n + "_tube", [(.0046, q0 + .0200), (.0067, q0 + .0200), (.0067, top + .0110), (.0046, top + .0110)], origin=A, axis=d, seg=28, closed=True, mat="plastic_black", asm=c)
            lib.lathe(n + "_disc", [(.0068, top - .0100), (.0130, top - .0100), (.0134, top + .0004), (.0195, top + .0010), (.0200, top + .0026), (.0188, top + .0042), (.0125, top + .0060), (.0105, top + .0100), (.0068, top + .0105)], origin=A, axis=d, seg=44, closed=True, mat="rubber", asm=c)
            up = Vector((0, 0, 1))
            f = Vector(((.55 if s < 0 else -.55), -s * .10, 1.0))
            f = (f - d * f.dot(d)).normalized()             # way the lead leaves the elbow
            E0, E1 = A + d * (top + .0085), A + d * (top + .0200)
            lib.tube(n + "_elbow", [E0, E1, E1 + f * .0190], .0082, seg=22, fillet=.0075, mat="rubber", asm=c)
            lib.lathe(n + "_cap", [(0, 0), (.0070, 0), (.0070, .0030), (.0050, .0042), (0, .0042)], origin=E1 + d * .0075, axis=d, seg=24, mat="rubber", asm=c)
            lib.cone(n + "_neck", E1 + f * .0180, E1 + f * .0340, .0078, .0048, seg=22, mat="rubber", asm=c)
            out[sd, k] = (E1 + f * .0320, f, d)
    return out


def leads(e, ends):
    """17 left, 17A right: every lead with its ground wire, holders 22, connectors 23."""
    out = {}
    # firing order 1-6-2-4-3-5 round the cap anticlockwise from above; tower of cylinder 1 towards the strap of the fan housing [P Bentley P983 280-2, forum]
    order = {("L", 0): 2, ("R", 2): 3, ("L", 1): 4, ("R", 0): 5, ("L", 2): 0, ("R", 1): 1}
    lane = {0: (0, 0), 1: (.0080, 0), 2: (.0040, .0072)}
    # left: from the cap over the end of the bank and forward above the upper valve cover
    a = T_asm("leads_L", "Ignition leads, cylinders 1 to 3", e, {"Type": "screened"}, (0, -1, .5))
    for k in range(3):
        q, f, d = ends["L", k]
        p = boot23(f"lead_L{k}_b23", tower(order["L", k]), AX, a)
        i, j = lane[k]
        B = lambda x, y, z: Vector((x, y - i, z + j))       # noqa: E731
        P = [p - AX * .0050, p + AX * .0160]
        if k == 0:
            P += [Vector((2.8930, -.3050, .5800)), Vector((2.8620, -.3420, .5560)), q + f * .0260 + Vector((.014, .006, 0)), q]
        else:
            P += [B(2.8900, -.2950, .5770), B(2.8500, -.3180, .5600), B(2.7900, -.3260, .5560), B(2.7420, -.3260, .5540)]
            if k == 2:
                P += [B(2.6500, -.3260, .5540), B(2.6250, -.3300, .5540)]
            P += [q + f * .0240 + Vector((.018, .008, 0)), q]
        out["L", k] = P
    for n, x in enumerate((2.7700, 2.6900)):                # 22 holders
        holder(f"lead_L_hold{n}", Vector((x, -.3300, .5575)), (1, 0, 0), (0, 0, 1), a)
    # right: round the end of the grid, along the left side of the hump, across in front of it, between the intake pipes to the plugs
    b = T_asm("leads_R", "Ignition leads, cylinders 4 to 6", e, {"Type": "screened"}, (0, .5, 1))
    for k in range(3):
        q, f, d = ends["R", k]
        p = boot23(f"lead_R{k}_b23", tower(order["R", k]), AX, b)
        i, j = lane[k]
        B = lambda x, y, z: Vector((x - i, y, z + j))       # noqa: E731
        P = [p - AX * .0050, p + AX * .0150, Vector((2.8930 + i, -.2620, .6060 + j)), Vector((2.8600, -.2690 - i, .5860 + j)), Vector((2.8280 - i, -.2350, .5820 + j)), Vector((2.7950, -.1900 - i, .5800 + j)), Vector((2.7300, -.1650 - i, .5850 + j)), B(2.6860, -.1150, .5880), B(2.6640, -.0500, .5900), B(2.6640, .0300, .5900), B(2.6640, .0900, .5850)]
        gap = {0: 2.7780, 1: 2.6640, 2: 2.6540}[k]
        if k == 0:
            P += [B(2.6780, .1500, .5700), Vector((2.7300, .1860, .5560)), Vector((gap - .012, .2150, .5600)), Vector((gap, .2700, .5700))]
        elif k == 1:
            P += [B(2.6660, .1600, .5650), Vector((gap, .2200, .5640)), Vector((gap, .2700, .5700))]
        else:
            P += [B(2.6620, .1550, .5700), Vector((gap, .2150, .5715)), Vector((gap - .004, .2700, .5760))]
        P += [Vector((q.x + (gap - q.x) * .5, .3300, .5520)), q + f * .0220 + Vector((-.006, -.010, 0)), q]
        out["R", k] = P
    holder("lead_R_hold0", Vector((2.6600, -.0100, .5930)), (0, 1, 0), (0, 0, 1), b)
    holder("lead_R_hold1", Vector((2.7600, -.1820, .5860)), (1, .28, 0), (0, 0, 1), b)
    keys = list(out)
    for (sd, k), P in zip(keys, T.untangle([T.smooth_path(out[q], 9) for q in keys], [LEAD] * 6, fix=("has_duct", "dist_cap8", "coil_cap12", "lead18", "lead18_b23", "lead18_cap20"))):
        lib.tube(f"lead_{sd}{k}", P, LEAD, seg=12, mat="lead_dark", asm=a if sd == "L" else b)
        out[sd, k] = [P[0], P[5], P[8]]
    n_, ax = Vector((0, *COIL["n"])), Vector((0, *COIL["a"]))
    # ground wires of the screens: three braids of each set end in one eyelet
    G = []
    for sd, asm, E, W in (("L", a, Vector((2.9050, -.2980, .6500)), Vector((0, -.2, 1))), ("R", b, Vector((2.8960, -.2930, .6590)), Vector((0, -.2, 1)))):
        eye = coil_point(COIL["foot"], COIL["h"] + (.0043 if sd == "L" else .0056), COIL["fx"][0])     # under the front nut of the coil [E]
        lib.ring(f"lead_{sd}_eye", eye - n_ * .0005, eye + n_ * .0005, .0075, .0042, seg=24, mat="copper", asm=asm)
        w = (-ax + U * (-.42 if sd == "L" else .42)).normalized()          # the two barrels side by side
        lib.tube(f"lead_{sd}_eyeb", [eye + w * .0068, eye + w * .0170], .0024, seg=12, mat="copper", asm=asm)
        for k in range(3):
            P = out[sd, k]
            s0 = P[1] + (P[2] - P[1]) * .35
            v = Vector((.0012 * (k - 1), 0, .0012 * (k == 1)))
            G.append((f"lead_{sd}{k}_gnd", asm, T.smooth_path([s0, s0 + Vector((.004, -.004, .010)), E + v * 2, E + Vector((-.012, .024, .024)) + v * 2, eye + w * .0280 + n_ * .0040 + v, eye + w * .0120 + v * .5], 6)))
    names = [f"lead_{sd}{k}" for sd, k in keys] + ["coil_cap12", "lead18", "lead18_b23", "lead18_cap20", "coil_can", "coil_strap", "coil_plate", "dist_cap8"]
    for (nm, asm, _), P in zip(G, T.untangle([q[2] for q in G], [.0014] * 6, fix=names, hold=.007)):
        lib.tube(nm, P, .0014, seg=8, mat="braid", asm=asm)
    return out


def holder(name, c, along, up, asm):
    """22 rubber holder for three leads."""
    ex = Vector(along).normalized()
    ez = Vector(up).normalized()
    ey = ez.cross(ex).normalized()
    pts = lib.fillet2d([(-.0160, -.0070), (.0085, -.0070), (.0085, .0085), (.0010, .0140), (-.0085, .0140), (-.0160, .0085)], .004)
    T.pl(name, pts, c - ex * .0045 + ey * .0036, ey, ez, 0, .0090, n=ex, mat="rubber", asm=asm, bevel=.0008)


# --------------------------------------------------------------------------------------------------- coil
def coil(e):
    a = T_asm("ignition_coil", "Ignition coil", e, {"Make": "Bosch"}, (0, -.85, .5))
    n, ax = Vector((0, *COIL["n"])), Vector((0, *COIL["a"]))
    R = .0320                                               # [F 200] OD 64 beside the vacuum unit and the cap; the diagram gives 74 +-25 %
    H, SF, (X0, X1) = COIL["h"], COIL["foot"], COIL["fx"]
    XO, T_ = (X0 + X1) / 2, .0022
    # 11A plate 99 x 86 on the two studs of the fan housing; at its other edge two studs of its own for the feet of the coil's strap [K, S 901-00]
    O = coil_point(0, H, 0)
    T.pl("coil_plate", lib.rect2d(XO - .0480, XO + .0510, -.0855, .0005, .003), O, U, ax, 0, T_, holes=[(x, COIL["s"], .0042) for x in COIL["x"]], n=n, mat="black_paint", asm=a)
    for k, x in enumerate(COIL["x"]):
        T.nut(f"coil_nut{k}", coil_point(COIL["s"], H + T_, x), n, .013, a, h=.0080, bore=.0041, washer=.0080)
    C = Vector((XO, O.y, O.z)) + n * (T_ + .0016 + .0002 + R)               # axis of the can: it lies on the plate [F: h .175 from the fan's axis]
    top = -.0100                                            # end of the can beside the fan [F]
    lo, hi = C + ax * (top - .1260), C + ax * top
    lib.lathe("coil_can", [(0, 0), (R - .0060, 0), (R - .0070, .0014), (R - .0030, .0014), (R, .0040), (R, .1190), (R + .0018, .1196), (R + .0018, .1230), (R - .0030, .1240), (R - .0030, .1260), (0, .1260)], origin=hi, axis=-ax, seg=64, mat="enamel_black", asm=a)
    # yellow warning labels on the side that faces the lid: one on the strap, one below it [F 198, 200]
    for nm, t0, t1, g0, g1, up_ in (("a", .0305, .0525, 68, 122, .0014), ("b", .0640, .0800, 66, 118, 0)):
        on = lambda u, t, h: tuple(hi - ax * u + (U * math.cos(t) + n * math.sin(t)) * (R + up_ + h))      # noqa: E731
        sheet(f"coil_label_{nm}", [[on(u, t, .0002) for u in (t0, (t0 + t1) / 2, t1)] for t in np.radians(np.linspace(g0, g1, 12))], .0002, "mark_yellow", a, up=tuple(n))
        # red flash: a zigzag of three strokes
        w, um = (t1 - t0) * .36, (t0 + t1) / 2
        c = (g0 * .72 + g1 * .28, (g1 - g0) * .20)
        Z = [(-1.0, .9), (.25, .1), (-.25, -.1), (1.0, -.9)]
        for i, ((u0, v0), (u1, v1)) in enumerate(zip(Z, Z[1:])):
            G = [[on(um + w * (u0 + (u1 - u0) * f) + s_ * .0009, math.radians(c[0] + c[1] * (v0 + (v1 - v0) * f) + s_ * 1.4), .0004) for s_ in (-1, 1)] for f in np.linspace(0, 1, 5)]
            sheet(f"coil_flash_{nm}{i}", G, .0002, "enamel_red", a, up=tuple(n))
    # strap: over the can, down to the plate in front of and behind it, a foot on either side
    ps = coil_point(SF, 0, 0)
    M = lambda u, h: (u, h)                                 # noqa: E731
    hc = H + T_ + .0018 + R                                 # height of the can's axis
    g = np.radians(np.linspace(180, 0, 33))
    outer = [((R + .0014) * math.cos(t), hc + (R + .0014) * math.sin(t)) for t in g]
    inner = [((R + .0001) * math.cos(t), hc + (R + .0001) * math.sin(t)) for t in g[::-1]]
    t_, fo, h0 = .0014, .0500, H + T_
    leg = [(R + .0014, h0 + .0030), (R + .0024, h0 + .0018), (R + .0036, h0 + t_), (fo, h0 + t_), (fo, h0), (R + .0030, h0), (R + .0008, h0 + .0010), (R + .0001, h0 + .0028)]
    strap = [(-q[0], q[1]) for q in leg[::-1]] + outer + leg + inner
    # one closed outline: left foot, over the can, right foot and back inside
    T.pl("coil_strap", strap, Vector((XO, ps.y, ps.z)) - ax * .0135, U, n, 0, .0270, n=ax, mat="zinc_yellow", asm=a, bevel=.0002)
    for k, x in enumerate((X0, X1)):                        # 13, 14, 15 on the plate's studs
        q = coil_point(SF, H + T_ + t_, x)
        T.nut(f"coil_fnut{k}", q + n * (.0026 if k == 0 else 0), n, .013, a, h=.0065, bore=.0041, washer=.0080, stud=.0040)
        T.thread(f"coil_fstud{k}", coil_point(SF, H + .0010, x), q + n * .0125, .0040, a, "zinc", seg=16)
    # clamping screw through the leg behind [F 198, 200]
    q = Vector((XO + R + .0014, 0, 0)) + coil_point(SF + .0060, H + .0190, 0)
    T.bolt("coil_clamp", q, U, .0080, a, "zinc", h=.0035, washer=.0060, shank=.0025, L=.0012, wt=.0010)
    # top of the coil: insulator with the high tension tower and two terminals
    d = -ax
    lib.lathe("coil_top", [(0, 0), (R - .0040, 0), (R - .0040, .0035), (.0180, .0060), (.0120, .0100), (.0100, .0230), (.0095, .0290), (0, .0290)], origin=lo, axis=d, seg=48, mat="plastic_black", asm=a)
    for s in (-1, 1):
        lib.cyl(f"coil_term{s}", lo + U * s * .0190 + d * .0035, lo + U * s * .0190 + d * .0125, .0022, seg=14, mat="brass", asm=a)
        T.nut(f"coil_termn{s}", lo + U * s * .0190 + d * .0062, d, .0070, a, h=.0030, bore=.0022, mat="brass")
    # 12 protection cap: a rubber dome in two steps
    b = T_asm("coil_cap", "Protection cap", a, None, (0, -.55, -.85))
    k = R + .0021
    lib.lathe("coil_cap12", [(k, -.0220), (k + .0018, -.0220), (k + .0020, .0040), (k + .0012, .0060), (k - .0045, .0075), (k - .0060, .0160), (k - .0090, .0180), (k - .0105, .0285), (.0180, .0340), (.0112, .0350), (.0112, .0400), (.0060, .0400), (.0060, .0335), (.0170, .0322), (k - .0123, .0272), (k - .0108, .0167), (k - .0078, .0147), (k - .0063, .0060), (k, .0045)], origin=lo, axis=d, seg=56, closed=True, mat="rubber", asm=b)
    # 18 lead from the middle of the cap to the coil with 19, 20
    c_ = T_asm("coil_lead", "Ignition lead, coil to distributor", e, None, (0, -1, .3))
    p = boot23("lead18_b23", tower(None), AX, c_)
    t = lo + d * .0400
    lib.lathe("lead18_cap20", [(.0037, .0200), (.0062, .0200), (.0070, .0130), (.0100, .0100), (.0108, .0060), (.0108, .0002), (.0061, .0002), (.0061, .0060), (.0037, .0080)], origin=t, axis=d, seg=28, closed=True, mat="rubber", asm=c_)
    q = t + d * .0190
    hose("lead18", [p - AX * .005, p + AX * .0180, Vector((2.9240, -.3000, .6220)), Vector((2.9560, -.3020, .6160)), Vector((2.9660, -.2720, .6100)), q + d * .0120 + Vector((.004, -.004, 0)), q], .0035, c_, mat="plastic_black")
    return a


# --------------------------------------------------------------------------------------------------- CDI box
CDI = dict(c=(2.6400, -.5377, .7640), turn=0)            # on the left wall of the engine compartment, turned with it [F E; size P]


def cdi():
    """24: aluminium housing 140 x 90 x 60 with cooling fins, three screws 25 with washers 26."""
    a = lib.Asm("cdi_unit", "Ignition control unit (CDI)", "powertrain", info={"Size": "140 x 90 x 60 mm"}, parent=None, out=(0, 1, .3))
    a.in_car = True                                         # bolted to the body: written in the car's frame
    old = set(bpy.data.objects)
    x0, x1, z0, z1 = -.0700, .0700, -.0450, .0450
    lib.box("cdi_core", x0 + .0100, x1 - .0100, .0020, .0300, z0 + .0020, z1 - .0020, mat="cyl_alu", asm=a, bevel=.0010)
    lib.box("cdi_back", x0, x1, 0, .0050, z0, z1, mat="cyl_alu", asm=a, bevel=.0010)
    n = 9
    for k in range(n):                                      # upright fins, the ones in the middle lower under the band with the type plate
        x = x0 + .0012 + (x1 - x0 - .0024) * k / (n - 1)
        h = .0600 if k not in (3, 4, 5) else .0440
        q = [(.0040, z0), (h, z0 + .0060), (h, z1 - .0060), (.0040, z1)]
        lib.prism(f"cdi_fin{k}", lib.fillet2d(q, .004, 4), "YZ", x - .0012, x + .0012, mat="cyl_alu", asm=a, bevel=.0004)
    lib.box("cdi_plate", -.0290, .0290, .0441, .0449, -.0100, .0100, mat="zinc", asm=a)
    lib.box("cdi_plate_print", -.0265, .0265, .0450, .0452, -.0078, .0078, mat="black_paint", asm=a)
    p = Vector((x0 + .0300, .0180, z0 + .0030))             # six-pin socket below with the plug's boot
    lib.cyl("cdi_socket", p, p - Vector((0, 0, .0120)), .0140, seg=30, mat="plastic_black", asm=a)
    lib.lathe("cdi_plug", [(.0050, .0300), (.0080, .0290), (.0155, .0200), (.0160, .0010), (.0142, 0), (.0142, .0110), (0, .0110), (0, .0300)], origin=p - Vector((0, 0, .0020)), axis=(0, 0, -1), seg=30, mat="rubber", asm=a)
    for k, (x, z) in enumerate(((x0 + .0100, z1 - .0100), (x1 - .0100, z1 - .0100), (.0090, z0 + .0100))):
        lib.cyl(f"cdi_screw{k}_shank", (x, .0052, z), (x, -.0130, z), .0030, seg=14, mat="zinc", asm=a)
        lib.lathe(f"cdi_screw{k}", [(0, .0096), (.0030, .0096), (.0052, .0086), (.0056, .0068), (.0056, .0066), (0, .0066)], origin=(x, 0, z), axis=(0, 1, 0), seg=24, mat="zinc", asm=a)
        lib.ring(f"cdi_washer{k}", (x, .0051, z), (x, .0066, z), .0062, .0032, seg=26, mat="zinc", asm=a)
    M = Matrix.Translation(CDI["c"]) @ Matrix.Rotation(math.radians(-CDI["turn"]), 4, "Z")
    for ob in set(bpy.data.objects) - old:
        if ob.type == "MESH":
            ob.data.transform(M)
    return a


def build():
    e = root()
    distributor(e)
    ends = plugs(e)
    coil(e)
    leads(e, ends)
    cdi()
