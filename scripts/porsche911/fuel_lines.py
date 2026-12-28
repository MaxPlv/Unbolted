"""Porsche 911 SC (1983, USA): fuel pump, filter, accumulator and the lines between tank and engine (catalogue 201-00/21-40 and 201-05).

Shapes and order of the parts follow the two figures [S]; filter 74 x 168.5 and accumulator 83 x 158 are published sizes [P]. Filter and accumulator
stand in the left front corner of the engine bay (BaT-162 no. 198, BaT-165 no. 257 [F]). The pump sits behind the steering rack, its exact place and the
run of the lines through the tunnel and over the gearbox are laid by the room between the parts [E]: no photo shows them.
"""
import math

import numpy as np
from mathutils import Vector

from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import spec as C
from .engine_intake import hose, lbox, worm
from .fuel_tank import OUTLET, RETURN, duct
from .panel import resample

PIPE, HOSE = "line_steel", "rubber_hose"
R8, R14 = .0040, .0070                                              # pipe 8, hose 14 outside
PC = Vector((.1170, 0, .2690))                                      # axis of the pump, across the car [E]
PN = Vector((.809, 0, .588)).normalized()                           # square to the panel over it
PR = .0300                                                          # Bosch 0 580 254 984: 60 mm [P]
PY = (.0470, .1660)                                                 # ends of the pump's can; 119 long, published 129: there is no more room here
FILT, ACC = Vector((2.5200, -.4930, .6620)), Vector((2.4180, -.4920, .6180))        # lower ends of filter and accumulator
WALL_Y = -.5455                                                     # wall of the wheel housing


def line(P, step=.0030, rounds=6):
    """Even points along a drawn pipe."""
    L = np.array(resample(np.array(T.smooth_path(P, 10)), step, False))
    for _ in range(rounds):
        L[1:-1] = (L[:-2] + L[2:] + 2 * L[1:-1]) / 4
    return L


def split(L, p):
    """Index of the point of the line nearest to p."""
    return int(np.argmin(np.linalg.norm(L - np.array(p), axis=1)))


def pipe(name, L, asm, r=R8, mat=PIPE, seg=14):
    return lib.tube(name, [tuple(p) for p in L], r, seg=seg, mat=mat, asm=asm, smooth=70)


def male(name, p, d, asm, mat="zinc_yellow"):
    """End of a line with an outer thread: two beads, hexagon, thread; p - end face of the hexagon, d - out of the line."""
    p, d = Vector(p), Vector(d).normalized()
    for k, h in enumerate((-.0290, -.0200)):
        lib.lathe(f"{name}_bead{k}", [(.0038, 0), (.0056, 0), (.0062, .0008), (.0062, .0024), (.0056, .0032), (.0038, .0032)], origin=p + d * h, axis=d, seg=24, closed=True, mat=PIPE, asm=asm)
    T.nut(name + "_hex", p - d * .0085, d, .0140, asm, mat=mat, h=.0085, bore=.0040)
    T.thread(name + "_thread", p, p + d * .0110, .0060, asm, mat=mat)


def union(name, p, d, asm, mat="zinc_yellow", af=.0170, bore=R8):
    """Union nut over a thread: p - its open face, d - back along the line that carries it."""
    p, d = Vector(p), Vector(d).normalized()
    R = af / math.sqrt(3)
    lib.lathe(name, [(.0071, 0), (R * .94, 0), (R, .0008), (R, .0122), (R * .93, .0130), (bore * 1.16, .0130), (bore * 1.16, .0112), (.0071, .0112)], origin=p, axis=d, seg=6, closed=True, mat=mat, asm=asm, smooth=25)
    lib.lathe(name + "_collar", [(bore + .0001, .0130), (.0078, .0130), (.0076, .0165), (.0062, .0172), (bore + .0001, .0172)], origin=p, axis=d, seg=28, closed=True, mat=mat, asm=asm)


def ferrule(name, p, d, asm, r=R14, L=.0200, mat="zinc_yellow", inner=None):
    """Crimped sleeve on the end of a hose, three grooves [S]."""
    p, q = Vector(p), Vector(d).normalized()
    a, b = r + .0014, r + .0005
    i = r + .0001 if inner is None else inner
    prof = [(i, 0), (a, 0)]
    for k in range(3):
        u = L * (.24 + .24 * k)
        prof += [(a, u - .0014), (b, u - .0006), (b, u + .0006), (a, u + .0014)]
    prof += [(a, L), (i, L)]
    lib.lathe(name, prof, origin=p - q * L / 2, axis=q, seg=30, closed=True, mat=mat, asm=asm)


def tan(L, i):
    a, b = L[max(i - 1, 0)], L[min(i + 1, len(L) - 1)]
    return Vector(b - a).normalized()


def grommet(name, p, d, asm, hole=.0110, bore=R8):
    """36: rubber sleeve with a wide collar; p - middle of the sheet, d - to the side of the collar."""
    prof = [(bore + .0001, -.0145), (hole - .0008, -.0145), (hole + .0006, -.0120), (hole + .0006, -.0022), (hole - .0002, -.0008), (hole - .0002, .0008), (.0130, .0010), (.0140, .0030), (.0140, .0070), (.0128, .0085), (bore + .0001, .0085)]
    lib.lathe(name, prof, origin=p, axis=d, seg=40, closed=True, mat="rubber", asm=asm)


def under(name, p, d):
    """Distance from p along d to the body part of that name, or None in a build without a body."""
    from . import fit
    try:
        return fit.tree((name,)).ray_cast(Vector(p), Vector(d).normalized())[3]
    except RuntimeError:
        return None


# ------------------------------------------------------------------------------------------------ 201-00/21-32, 34, 35 pump
def pump():
    a = Asm("fuel_pump", "Fuel pump", "ancillaries", info={"Type": "Bosch, electric roller cell", "Diameter": "60 mm"}, out=(-.4, 0, -1))
    y0, y1 = PY
    o, ax = Vector((PC.x, y0, PC.z)), (0, 1, 0)
    L = y1 - y0
    lib.lathe("pump_can", [(0, 0), (.0255, 0), (.0285, .0010), (PR, .0035), (PR, L * .40), (PR - .0009, L * .405), (PR - .0009, L * .70), (PR - .0026, L * .71), (PR - .0026, L * .745), (PR - .0006, L * .76), (PR - .0006, L * .80),
                           (PR - .0020, L * .815), (PR - .0020, L - .0030), (.0262, L), (0, L)], origin=o, axis=ax, seg=72, mat="zinc", asm=a)
    lib.lathe("pump_inlet", [(.0040, -.0200), (.0058, -.0200), (.0061, -.0190), (.0061, .0004), (.0040, .0004)], origin=o, axis=ax, seg=28, closed=True, mat="zinc", asm=a)
    q = Vector((PC.x, y1, PC.z))
    lib.lathe("pump_outlet", [(0, -.0010), (.0145, -.0010), (.0145, .0130), (.0138, .0140), (0, .0140)], origin=q, axis=ax, seg=6, mat="zinc", asm=a, smooth=25)
    for k, (s, r) in enumerate(((-1, .0024), (1, .0020))):          # plus and minus, of two sizes
        p = q + Vector((s * .0205, 0, -.0060))
        lib.cyl(f"pump_insulator{k}", p - Vector((0, .0005, 0)), p + Vector((0, .0028, 0)), .0048, seg=24, edge=.0004, mat="plastic_black", asm=a)
        T.nut(f"pump_terminal{k}", p + Vector((0, .0028, 0)), ax, r * 3.3, a, mat="zinc", h=.0030, bore=r, washer=r * 2.1, wt=.0008, stud=.0040)
    # 34, 34A check valve, 35, 35A
    f = Asm("fuel_check_valve", "Fuel check valve", "ancillaries", parent=a, info={"Thread": "M 12 x 1.5"}, out=(0, 1, 0))
    at = lambda h: q + Vector((0, h, 0))                             # noqa: E731
    lib.ring("valve_seal34", at(.0140), at(.0155), .0078, .0062, seg=36, mat="copper", asm=f)
    T.nut("valve_hex", at(.0155), ax, .0190, f, mat="zinc_yellow", h=.0070, bore=.0050)
    lib.cyl("valve_bolt", at(.0145), at(.0420), .0058, seg=28, mat="zinc_yellow", asm=f)
    lib.ring("valve_seal35a", at(.0225), at(.0240), .0080, .0062, seg=36, mat="copper", asm=f)
    lib.ring("valve_seal35b", at(.0360), at(.0375), .0080, .0062, seg=36, mat="copper", asm=f)
    R = .0170 / math.sqrt(3)
    lib.lathe("valve_cap_nut", [(.0070, 0), (R * .94, 0), (R, .0008), (R, .0090), (R * .93, .0098), (0, .0098), (0, .0085), (.0070, .0085)], origin=at(.0375), axis=ax, seg=6, mat="zinc_yellow", asm=f, smooth=25)
    lib.lathe("valve_cap_dome", [(.0078, 0), (.0078, .0012), (.0060, .0034), (0, .0040)], origin=at(.0473), axis=ax, seg=28, mat="zinc_yellow", asm=f)
    eye = Vector((PC.x, q.y + .0300, PC.z))
    support(a)
    # 31 suction hose from the tank, clamps 32
    h = Asm("pump_hose", "Pump suction hose", "ancillaries", parent=a, info={"Size": "12 x 18.5 mm"}, out=(-1, 0, -.4))
    P = [(OUTLET[1][0] + .0030, .0120, .2120), (-.0360, .0100, .2070), (-.0100, .0060, .2015), (.0200, .0020, .2015), (.0480, -.0080, .2060), (.0750, -.0210, .2220), (.0960, -.0280, .2400), (.1110, -.0240, .2580), (.1170, -.0080, .2675), (.1170, .0140, .2690), (.1170, y0 - .0010, .2690)]
    # hose starts over the stub: the first two points lie on its axis
    P[0:2] = [(OUTLET[1][0] + .0010, OUTLET[1][1], OUTLET[1][2]), (OUTLET[1][0] + .0260, OUTLET[1][1], OUTLET[1][2])]
    Q = line(P, .0035, 10)
    duct("pump_hose_body", Q, .00925, .0063, h, "rubber_hose", seg=32)
    worm("pump_hose_clamp0", Q[3], Q[4] - Q[2], .0093, h, to=(0, .3, -1), w=.0080)
    worm("pump_hose_clamp1", Q[-4], Q[-3] - Q[-5], .0093, h, to=(-.8, 0, -.5), w=.0080)
    return a, eye


def support(a):
    """23 bent plate, 24 rubber buffers, bolts 25/26 through the panel of the body and 29 through the plate. The band is an estimate: the catalogue's
    clamp 22 belongs to the Turbo, yet the plate has the slots for one."""
    s = Asm("fuel_pump_support", "Fuel pump support", "ancillaries", parent=a, info={"Mounts": "2 rubber buffers"}, out=(.5, 0, 1))
    u = Vector((-PN.z, 0, PN.x))                                     # round the pump
    D = under("steering_housing_panel", Vector((PC.x, .1050, PC.z)), PN) or .0615
    h0, t, r = .0372, .0018, PR + .0015
    A = [math.radians(v) for v in (-76, -50, -24)]
    side = [(r / math.cos(math.radians(13)) * math.sin(q), r / math.cos(math.radians(13)) * math.cos(q)) for q in A]
    inner = side + [(-.0120, h0)] + [(.0120, h0)] + [(-x, y) for x, y in side[::-1]]
    P = [Vector((x, y)) for x, y in inner]
    out = []
    for i, p in enumerate(P):
        d = (P[min(i + 1, len(P) - 1)] - P[max(i - 1, 0)]).normalized()
        out.append(p + Vector((-d.y, d.x)) * t)
    ym = (PY[0] + PY[1]) / 2 - .0010
    pl = T.pl("support_plate", [tuple(p) for p in P] + [tuple(p) for p in out[::-1]], Vector((PC.x, ym, PC.z)), u, PN, -.0400, .0400, n=(0, 1, 0), mat="zinc", asm=s, bevel=.0004)
    band = (ym - .0070, ym + .0070)
    cut = []
    for q in (1, -1):                                               # slots for the band
        d = (u * (q * math.sin(math.radians(63))) + PN * math.cos(math.radians(63))).normalized()
        e = d.cross(Vector((0, 1, 0)))
        cut.append(lbox(f"cut_slot{q}", Vector((PC.x, 0, PC.z)), e, d, (-.0030, .0030), (.020, .045), (band[0] - .0010, band[1] + .0010), n=(0, 1, 0), bevel=0))
    T.safe_cut(pl, cut)
    lib.ring("pump_band", (PC.x, band[0], PC.z), (PC.x, band[1], PC.z), PR + .0009, PR + .0001, seg=72, mat="zinc", asm=s)
    d = (PN * -.35 - u).normalized()
    e = d.cross(Vector((0, 1, 0)))
    for k in (-1, 1):
        lbox(f"pump_band_ear{k}", Vector((PC.x, 0, PC.z)) + e * (.0040 * k), d, e, (PR + .0006, PR + .0130), (-.0006, .0006), band, n=(0, 1, 0), mat="zinc", asm=s, bevel=.0002)
    c = Vector((PC.x, ym, PC.z)) + d * (PR + .0075)
    T.bolt("pump_band_bolt", c + e * .0046, e, .0080, s, h=.0038, shank=.0024, L=.0150)
    T.nut("pump_band_nut", c - e * .0046, -e, .0080, s, h=.0040, bore=.0025)
    b = Asm("fuel_pump_buffers", "Pump rubber buffers", "ancillaries", parent=s, info={"Quantity": "2"}, out=PN)
    for k, y in enumerate((ym - .0270, ym + .0270)):
        o = Vector((PC.x, y, PC.z))
        z0, z1 = h0 + t, D - .0001
        lib.lathe(f"pump_buffer{k}", [(0, 0), (.0132, 0), (.0135, .0010), (.0135, z1 - z0 - .0010), (.0132, z1 - z0), (0, z1 - z0)], origin=o + PN * z0, axis=PN, seg=44, mat="rubber", asm=b)
        for j, w in enumerate((z0, z1 - .0018)):                    # vulcanised plates
            lib.ring(f"pump_buffer_plate{k}{j}", o + PN * w, o + PN * (w + .0018), .0139, .0128, seg=44, mat="zinc", asm=b)
        T.bolt(f"pump_bolt29{k}", o + PN * h0, -PN, .0100, s, h=.0040, washer=.0055, wt=.0012, shank=.0030, L=.0080)
        T.bolt(f"pump_bolt2{5 + k}", o + PN * (D + .0012), PN, .0100, b, h=.0042, washer=.0062, wt=.0016 if k else .0028, shank=.0030, L=.0100)


# ------------------------------------------------------------------------------------------------ 201-00/33, 36-40 lines through the tunnel
F33, F38 = C.FUEL_FLOOR
REAR33, REAR38 = Vector((1.7150, -.0180, .3280)), Vector((1.7200, .0130, .3230))
REAR_D = Vector((.0200, 0, .0290)).normalized()                      # both joints point up between floor and cross tube
CLIP_X = .5600


def tunnel_lines(eye):
    zc = under("floor_pan", (CLIP_X, .0140, .2700), (0, 0, 1))
    zc = .2700 + zc if zc else .2985
    zl = zc - .0018 - R8 - .0002
    a = Asm("fuel_line_feed", "Fuel pressure line", "ancillaries", info={"Pipe": "8 mm", "Hose": "14 mm"}, out=(0, .2, -1))
    e = Vector(eye)
    d0 = Vector((.62, 0, -.78)).normalized()
    P = [tuple(e + d0 * .0100), tuple(e + d0 * .0300), (.1500, .1920, .2370), (.1740, .1640, .2380), (.1930, .1200, .2400), (.2100, .0780, .2410), (.2260, .0450, .2390), (.2440, .0260, .2330), (.2630, .0215, .2300), (.2760, .0218, .2360), (*F33, .2490), (*F33, .2600), (.2850, .0215, .2780), (.3000, .0205, .2870), (.3300, .0190, .2880),
         (.4000, .0150, .2870), (.4700, .0100, .2890), (CLIP_X - .0300, .0092, zl), (CLIP_X, .0092, zl), (CLIP_X + .0300, .0085, zl - .0006), (.6500, -.0060, .2780), (.7000, -.0190, .2670), (.8000, -.0220, .2630), (1.1500, -.0180, .2610), (1.2900, -.0220, .2620), (1.5000, -.0170, .2640), (1.5800, -.0120, .2665), (1.6300, -.0130, .2650), (1.6620, -.0150, .2660), tuple(REAR33 - REAR_D * .0340), tuple(REAR33)]
    L = line(P)
    i = split(L, (.2440, .0260, .2330))
    lib.lathe("line33_eye", [(.0063, -.0058), (.0100, -.0058), (.0105, -.0050), (.0105, .0050), (.0100, .0058), (.0063, .0058)], origin=e, axis=(0, 1, 0), seg=40, closed=True, mat="zinc_yellow", asm=a)
    lib.lathe("line33_neck", [(0, .0090), (.0050, .0090), (.0050, .0200), (0, .0200)], origin=e, axis=d0, seg=24, mat="zinc_yellow", asm=a)
    pipe("line33_hose", L[1:i + 1], a, R14, HOSE, seg=20)
    ferrule("line33_ferrule0", e + d0 * .0250, d0, a)
    ferrule("line33_ferrule1", L[i - 3], tan(L, i - 3), a)
    pipe("line33_pipe", L[i:], a)
    male("line33_end", REAR33, REAR_D, a)
    b = Asm("fuel_line_return", "Fuel return line", "ancillaries", info={"Pipe": "8 mm", "Hose": "14 mm"}, out=(0, .3, -1))
    r0, r1 = (Vector(v) for v in RETURN)
    d1 = (r1 - r0).normalized()
    s = r0 + d1 * .0515
    P = [tuple(s), tuple(s + d1 * .0250), (-.0180, .1480, .2090), (.0100, .1400, .2070), (.0400, .1180, .2070), (.0600, .0850, .2120), (.0760, .0550, .2210), (.0980, .0340, .2300), (.1450, .0370, .2280), (.1900, .0480, .2215), (.2300, .0550, .2215), (.2620, .0560, .2250), (.2755, .0560, .2350), (*F38, .2500), (*F38, .2600), (.2850, .0555, .2780), (.3000, .0545, .2870), (.3300, .0500, .2880),
         (.4000, .0400, .2870), (.4700, .0260, .2890), (CLIP_X - .0300, .0188, zl), (CLIP_X, .0188, zl), (CLIP_X + .0300, .0195, zl - .0004), (.6500, .0320, .2790), (.7200, .0420, .2670), (.9000, .0450, .2620), (1.1500, .0480, .2580), (1.3000, .0510, .2500), (1.4000, .0520, .2480), (1.4800, .0540, .2510), (1.5200, .0520, .2520), (1.5800, .0400, .2560), (1.6200, .0340, .2610), (1.6550, .0305, .2595), (1.6800, .0212, .2672), tuple(REAR38 - REAR_D * .0330), tuple(REAR38)]
    L = line(P)
    i = split(L, (.2380, .0556, .2218))
    union("line38_nut", s - d1 * .0120, d1, b, af=.0190, bore=.0050)
    ferrule("line38_ferrule0", s + d1 * .0160, d1, b, L=.0180)
    pipe("line38_hose", L[1:i + 1], b, R14, HOSE, seg=20)
    ferrule("line38_ferrule1", L[i - 3], tan(L, i - 3), b)
    pipe("line38_pipe", L[i:], b)
    male("line38_end", REAR38, REAR_D, b)
    # 36 in the floor of the luggage compartment, 37 over the pipes where they pass the wall into the tunnel
    for asm, n, (x, y), y3 in ((a, 33, F33, .0190), (b, 38, F38, .0500)):
        z = .2502
        grommet(f"line{n}_sleeve", (x, y, z), (0, 0, 1), asm)
        k = [j for j in range(len(asm.parts)) if asm.parts[j].name == f"line{n}_pipe"]
        Q = P if n == 38 else None
        M = np.array([v.co for v in asm.parts[k[0]].data.vertices]).reshape(-1, 14, 3).mean(1) if k else None
        M = M[(M[:, 0] > .3000) & (M[:, 0] < .3640) & (M[:, 2] > .26)]
        duct(f"line{n}_cover", M, .0070, R8 + .0002, asm, "rubber", seg=24)
    # 39 clip round both lines, 40 its screw in the tunnel's roof
    c = Asm("fuel_line_clip", "Fuel line clip", "ancillaries", info={"Screw": "B 4.8 x 13"}, out=(0, 0, -1))
    zt, zb, t = zc - .0006, zl - R8 - .0002, .0010
    yl, yr = .0092 - R8 - .0012, .0188 + R8 + .0012
    o = Vector((CLIP_X, 0, 0))
    prof = [(.0420, zt), (yl + .0030, zt), (yl, zt - .0030), (yl, zb + .0025), (yl + .0025, zb), (yr - .0030, zb), (yr, zb + .0030), (yr + .0022, zt - t - .0030), (yr + .0050, zt - t - .0002), (.0420, zt - t - .0002)]
    P = [Vector(p) for p in prof]
    w = []
    for k, p in enumerate(P):
        n = P[(k + 1) % len(P)] - P[k - 1]
        n.normalize()
        w.append(p + Vector((-n.y, n.x)) * t)
    top = [(.0420, zt), (yl + .0030, zt), (yl - t * .3, zt - .0014), (yl - t, zt - .0034), (yl - t, zb + .0020), (yl - t * .3, zb - t * .5), (yl + .0025, zb - t), (yr - .0030, zb - t), (yr + t * .6, zb + .0022), (yr + .0032, zt - 2 * t - .0030), (yr + .0056, zt - 2 * t), (.0420, zt - 2 * t),
           (.0420, zt - t), (yr + .0046, zt - t), (yr + .0020, zt - t - .0028), (yr - .0004, zb + .0026), (yr - .0034, zb), (yl + .0028, zb), (yl + .0006, zb + .0008), (yl, zb + .0026), (yl, zt - .0036), (yl + .0008, zt - t - .0006), (yl + .0032, zt - t), (yr + .0040, zt - t + .00002), (.0420, zt - t + .00002)]
    ob = T.pl("line_clip_strap", top, o, (0, 1, 0), (0, 0, 1), -.0075, .0075, n=(1, 0, 0), mat="zinc", asm=c, bevel=0)
    T.safe_cut(ob, [lib.cyl("cut_clip", (CLIP_X, .0350, zt - .01), (CLIP_X, .0350, zt + .01), .0026, seg=24)])
    T.bolt("line_clip_screw", (CLIP_X, .0350, zt - 2 * t), (0, 0, -1), .0080, c, h=.0036, washer=.0055, wt=.0008, shank=.0024, L=.0130)


# ------------------------------------------------------------------------------------------------ 201-05/1, 3 lines over the gearbox; 2, 4 hoses
def rear_lines():
    (x1, y1), (x3, y3) = C.FUEL_PASS
    zt = .6600
    P1 = [tuple(REAR33), tuple(REAR33 + REAR_D * .0340), (1.7560, -.0190, .3850), (1.7900, -.0200, .4130), (1.8500, -.0220, .4400), (1.8900, -.0240, .4660), (1.9300, -.0260, .4780), (2.0000, -.0350, .5050), (2.0600, -.0500, .5320), (2.1100, -.0750, .5470), (2.1700, -.1400, .5500), (2.2300, -.2150, .5530), (2.2650, -.2420, .5580), (2.2830, y1, .5750), (x1, y1, .6000), (x1, y1, .6900)]
    P3 = [tuple(REAR38), tuple(REAR38 + REAR_D * .0340), (1.7610, .0125, .3850), (1.7950, .0110, .4150), (1.8500, .0100, .4400), (1.8900, .0090, .4670), (1.9300, .0080, .4790), (2.0000, 0, .5050), (2.0600, -.0150, .5320), (2.1100, -.0400, .5470), (2.1700, -.1000, .5500), (2.2300, -.1700, .5530), (2.2650, -.1940, .5580), (2.2830, y3, .5750), (x3, y3, .6000), (x3, y3, .6900)]
    for n, key, lab, P in ((1, "fuel_line_feed_rear", "Rear fuel pressure line", P1), (3, "fuel_line_return_rear", "Rear fuel return line", P3)):
        a = Asm(key, lab, "ancillaries", info={"Pipe": "8 mm"}, out=(0, 0, -1))
        L = line(P)
        d = REAR_D
        pipe(f"rline{n}_pipe", np.vstack([np.array(Vector(L[0]) + d * .0114), L[np.linalg.norm(L - L[0], axis=1) > .0130]]), a)
        union(f"rline{n}_nut0", Vector(L[0]) + d * .0003, d, a)
        # the upper nut stands with its open side up, a fitting of the hose comes from above
        union(f"rline{n}_nut1", Vector(L[-1]) + Vector((0, 0, .0125)), (0, 0, -1), a)
        grommet(f"rline{n}_sleeve", (P[-1][0], P[-1][1], zt), (0, 0, 1), a)
    return (Vector(P1[-1]), Vector(P3[-1]))


def feed_hose(top):
    """2: from the pressure line over the wheel housing to the accumulator; its upper end is a bent pipe with a union nut."""
    a = Asm("fuel_hose_feed", "Fuel hose to accumulator", "ancillaries", info={"Hose": "14 mm"}, out=(0, .3, 1))
    s = top + Vector((0, 0, .0135))
    male("hose2_end", s, (0, 0, -1), a)
    b = PORT_IN + Vector((0, 0, .0125))
    P = [tuple(s + Vector((0, 0, .0080))), tuple(s + Vector((0, 0, .0330))), (2.2890, -.2640, .7720), (2.3030, -.3000, .7850), (2.3260, -.3500, .7900), (2.3530, -.4050, .7970), (2.3740, -.4420, .8090), (2.3860, -.4620, .8210), (2.3960, -.4780, .8280), (2.4035, -.4890, .8220), (b.x, b.y, .8080), tuple(b)]
    L = line(P, .0025, 4)
    i = split(L, (2.3800, -.4520, .8150))
    pipe("hose2_hose", L[:i + 1], a, R14, HOSE, seg=20)
    pipe("hose2_pipe", L[i:], a)
    ferrule("hose2_ferrule0", s + Vector((0, 0, .0190)), (0, 0, 1), a)
    ferrule("hose2_ferrule1", L[i - 3], tan(L, i - 3), a)
    union("hose2_nut", PORT_IN + Vector((0, 0, .0006)), (0, 0, 1), a)


def return_hose(top):
    """4: from the return pipe on the engine (107-10/62) in a loop to line 3, both ends with outer threads."""
    a = Asm("fuel_hose_return", "Fuel return hose", "ancillaries", info={"Hose": "14 mm"}, out=(0, .3, 1))
    s = top + Vector((0, 0, .0135))
    q, d = Vector(C.FUEL_RETURN), Vector((0, 1, 0))                   # open face of the nut on the engine's pipe, it looks to the left
    male("hose4_end0", s, (0, 0, -1), a)
    e = q - d * .0010
    male("hose4_end1", e, d, a)
    P = [tuple(s + Vector((0, 0, .0080))), tuple(s + Vector((0, 0, .0330))), (2.2920, -.2150, .7620), (2.3060, -.2360, .7730), (2.3260, -.2610, .7700), (2.3460, -.2800, .7500), (2.3640, -.2850, .7160), (2.3810, -.2820, .6780), (2.3960, -.2750, .6470), (2.4090, -.2660, .6240), tuple(e - d * .0330), tuple(e - d * .0080)]
    L = line(P, .0025, 4)
    pipe("hose4_hose", L, a, R14, HOSE, seg=20)
    ferrule("hose4_ferrule0", s + Vector((0, 0, .0190)), (0, 0, 1), a)
    ferrule("hose4_ferrule1", e - d * .0190, d, a)


# ------------------------------------------------------------------------------------------------ 201-05/5-13 filter and accumulator
PORT_IN, PORT_OUT = ACC + Vector((-.0120, 0, .1650)), ACC + Vector((.0120, 0, .1650))                   # upper faces of the hexagons on the accumulator
FILT_IN, FILT_OUT = FILT + Vector((0, 0, -.0100)), FILT + Vector((0, 0, .1850))
SEATS = ((ACC, .0290), (FILT, .0370))
Z5 = (.6420, .6900)                                                 # bracket 5, lower and upper edge


def corner():
    up = Vector((0, 0, 1))
    f = Asm("fuel_filter", "Fuel filter", "ancillaries", info={"Type": "Bosch", "Size": "74 x 168.5 mm"}, out=(0, .5, 1))
    lib.lathe("filter_can", [(0, .0010), (.0240, 0), (.0350, .0015), (.0395, .0045), (.0415, .0080), (.0415, .0125), (.0372, .0150), (.0360, .0230), (.0360, .0290), (.0372, .0310), (.0372, .1010), (.0378, .1030), (.0366, .1055), (.0366, .1540), (.0350, .1610), (.0300, .1655), (.0150, .1685), (0, .1690)],
              origin=FILT, axis=up, seg=88, mat="alu", asm=f)
    for nm, p, d in (("in", FILT, -up), ("out", FILT + up * .1680, up)):
        T.nut(f"filter_boss_{nm}", p - d * .0005, d, .0220, f, mat="alu", h=.0075, bore=.0050)
        q = p + d * .0070
        lib.ring(f"filter_seal_{nm}", q, q + d * .0012, .0098, .0062, seg=32, mat="copper", asm=f)
        T.nut(f"filter_fitting_{nm}", q + d * .0012, d, .0170, f, mat="zinc_yellow", h=.0050, bore=.0040)
        T.thread(f"filter_thread_{nm}", q + d * .0010, q + d * .0148, .0060, f, mat="zinc_yellow")
    k = Asm("fuel_accumulator", "Fuel accumulator", "ancillaries", info={"Type": "Bosch", "Size": "83 x 158 mm"}, out=(0, .5, 1))
    lib.lathe("accumulator_can", [(0, -.0050), (.0050, -.0050), (.0060, -.0030), (.0070, .0015), (.0225, .0020), (.0245, .0040), (.0245, .0100), (.0262, .0125), (.0290, .0145), (.0290, .0640), (.0305, .0660), (.0345, .0680), (.0345, .0905), (.0365, .0925), (.0405, .0930), (.0415, .0945), (.0415, .1030), (.0400, .1045), (.0365, .1050), (.0355, .1070),
                                  (.0355, .1430), (.0335, .1500), (.0280, .1550), (.0180, .1575), (0, .1580)], origin=ACC, axis=up, seg=88, mat="zinc_yellow", asm=k)
    for nm, p in (("in", PORT_IN), ("out", PORT_OUT)):
        T.nut(f"accumulator_hex_{nm}", p - up * .0085, up, .0140, k, mat="zinc_yellow", h=.0085, bore=.0040)
        T.thread(f"accumulator_thread_{nm}", p - up * .0010, p + up * .0110, .0060, k, mat="zinc_yellow")
    # 10 bent pipe between them. The drawn one is about 490 high, here it ends under the lid
    b = Asm("fuel_filter_line", "Line accumulator to filter", "ancillaries", info={"Pipe": "8 mm"}, out=(0, .8, .3))
    x0, x1, x2, y = PORT_OUT.x, 2.4690, FILT.x, ACC.y
    arc = lambda xa, xb, z, s, n=14: [((xa + xb) / 2 - (xb - xa) / 2 * math.cos(q), y + (FILT.y - y) * (s < 0) * (q / math.pi), z + s * (xb - xa) / 2 * math.sin(q)) for q in np.linspace(0, math.pi, n)]      # noqa: E731
    e0, e1 = PORT_OUT + up * .0125, FILT_IN - up * .0200
    L = [tuple(e0)] + arc(x0, x1, .8260, 1) + arc(x1, x2, .6235, -1) + [tuple(FILT + up * -.0240)]
    lib.tube("line10_pipe", L, R8, seg=14, mat=PIPE, asm=b, smooth=70)
    union("line10_nut0", PORT_OUT + up * .0006, up, b)
    union("line10_nut1", FILT - up * .0135, -up, b)
    bracket5()


def bracket5():
    up = Vector((0, 0, 1))
    a = Asm("fuel_filter_bracket", "Filter and accumulator bracket", "ancillaries", info={"Mounts": "3 rubber pieces"}, out=(0, 1, 0))
    yb, t = -.5285, .0016
    w = math.radians(46)
    seat = lambda c, r: [(c.x + (r + .0014) * math.sin(q), c.y - (r + .0014) * math.cos(q)) for q in np.linspace(-w, w, 17)]         # noqa: E731
    foot = lambda c, r, s: (c.x + s * ((r + .0014) * math.sin(w) + .0060), yb)                                                        # noqa: E731
    (c0, r0), (c1, r1) = SEATS
    ends = C.FUEL_STUDS[0][0] - .0110, C.FUEL_STUDS[2][0] + .0100
    m0, m1 = foot(c0, r0, 1), foot(c1, r1, -1)
    # strips of one sheet: the seat of the accumulator stands lower than the one of the filter, both keep clear of the steps of the cans
    parts = [([(ends[0], yb), foot(c0, r0, -1)] + seat(c0, r0) + [m0, (m0[0] + .0020, yb)], .6400, .6800), ([(m0[0] + .0005, yb), (m1[0] - .0005, yb)], .6400, .7220),
             ([(m1[0] - .0020, yb), m1] + seat(c1, r1) + [foot(c1, r1, 1), (foot(c1, r1, 1)[0] + .0030, yb)], .6785, .7220), ([(foot(c1, r1, 1)[0] + .0010, yb), (ends[1], yb)], .6500, .6870)]
    strips = []
    for k, (prof, z0, z1) in enumerate(parts):
        P = np.array(prof)
        g = np.gradient(P, axis=0)
        Q = P + np.stack([g[:, 1], -g[:, 0]], 1) / np.linalg.norm(g, axis=1)[:, None] * t
        strips.append(lib.loft(f"filter_bracket_{k}", [[(*p, z0), (*q, z0), (*q, z1), (*p, z1)] for p, q in zip(P, Q)], mat="black_paint", smooth=25))
    # 11, 12, 13 rubber pieces in the wall, washers and lock nuts on the wheel side
    b = Asm("fuel_filter_rubbers", "Bracket rubber pieces", "ancillaries", parent=a, info={"Quantity": "3"}, out=(0, -1, 0))
    L = .0340
    for k, (x, z) in enumerate(C.FUEL_STUDS):
        o, ax = Vector((x, yb - t, z)), Vector((0, -1, 0))
        m = -(WALL_Y - yb + t) + .0002                               # depth of the wall's middle
        lib.cyl(f"filter_stud_head{k}", o + ax * -t - ax * .0014, o - ax * t, .0060, seg=24, edge=.0004, mat="zinc", asm=a)
        lib.cyl(f"filter_stud{k}", o - ax * t, o + ax * (L + .0100), .0029, seg=16, mat="zinc", asm=a)
        lib.lathe(f"filter_rubber{k}", [(.0031, 0), (.0092, 0), (.0100, .0010), (.0100, m - .0022), (.0074, m - .0008), (.0074, m + .0008), (.0100, m + .0022), (.0100, L - .0010), (.0092, L), (.0031, L)], origin=o, axis=ax, seg=36, closed=True, mat="rubber", asm=b)
        T.nut(f"filter_nut{k}", o + ax * L, ax, .0100, b, h=.0050, bore=.0030, washer=.0068, wt=.0014, nyloc=True)
    # 7, 9 clamps round the bodies, behind the seats and through slots at their sides
    for nm, (c, r), z, lab, ob in (("7", SEATS[0], .6620, "Accumulator clamp", strips[0]), ("9", SEATS[1], .7000, "Filter clamp", strips[2])):
        s = Asm("fuel_clamp_" + nm, lab, "ancillaries", parent=a, info={"Diameter": f"{2000 * r:.0f} mm"}, out=(0, 1, 0))
        q = np.linspace(-math.pi, math.pi, 121)[:-1]
        wide = np.clip((math.radians(62) - np.abs(q)) / math.radians(18), 0, 1)
        ri = r + .0003 + .0032 * wide ** 2 * (3 - 2 * wide)
        ring = lambda e: [(c.x + (v + e) * math.sin(h), c.y - (v + e) * math.cos(h)) for v, h in zip(ri, q)]            # noqa: E731
        side = [[k for k, h in enumerate(q) if math.radians(15) < h * j < math.radians(125)] for j in (1, -1)]
        T.safe_cut(ob, [T.pl(f"cut_slot{j}", [ring(.0022)[k] for k in I] + [ring(-.0004)[k] for k in I[::-1]], (0, 0, 0), (1, 0, 0), (0, 1, 0), z - .0085, z + .0085, n=(0, 0, 1), bevel=0) for j, I in enumerate(side)])
        T.pl("fuel_clamp_band" + nm, ring(.0010), (0, 0, 0), (1, 0, 0), (0, 1, 0), z - .0065, z + .0065, holes=[ring(0)], n=(0, 0, 1), mat="zinc", asm=s, bevel=0)
        d = Vector((-.30, 1, 0)).normalized()
        e = d.cross(up)
        o = Vector((c.x, c.y, z))
        for k in (-1, 1):
            lbox(f"fuel_clamp_ear{nm}{k}", o + e * (.0045 * k), d, up, (r + .0004, r + .0135), (-.0060, .0060), (-.0006, .0006), n=e, mat="zinc", asm=s, bevel=.0002)
        p = o + d * (r + .0080)
        T.bolt("fuel_clamp_bolt" + nm, p + e * .0051, e, .0080, s, h=.0038, shank=.0024, L=.0170)
        T.nut("fuel_clamp_nut" + nm, p - e * .0051, -e, .0080, s, h=.0040, bore=.0025)
    lib.join("filter_bracket_plate", strips, a)


def build():
    _, eye = pump()
    tunnel_lines(eye)
    t1, t3 = rear_lines()
    feed_hose(t1)
    return_hose(t3)
    corner()
    print("fuel_lines: ok")
