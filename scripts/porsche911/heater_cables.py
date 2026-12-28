"""Porsche 911 SC (1983, USA): cables and wiring of the heater control, catalogue 813-00/15, 37-39 and the harness 911 612 172 01.

The figure shows the control 15 with three sheathed cables that leave it to the left and with its harness that leaves it to the right (dash_fit.heater_mechanism): a round plug, two single round sockets,
a loose end and a small lamp socket. The two separate Bowden controls 37 join the control boxes of both sides: the levers in the dash move the left box, a cable behind and
below the blower passes the movement on to the right one, the lever for warm air sits on the side of the bulkhead [forum reports, see research/porsche911_audit.md].
Seven terminals 38 agree with that: one at the blower, two each at the front and the back of the left box, one each on the right.
At the left box a sheath of bare spring steel with a green end [F BaT-162 nos. 230, 231, 233]. The ways, the hole for grommet 39 and the joints with the dash harness: [E].
"""
import math

import numpy as np

from carkit import lib
from carkit.lib import Asm

from . import heating as H
from . import kit as T
from .ac_wiring import bullet
from .dash_fit import HEATER_CONTACTS, HEATER_ENDS, HEATER_EYES, heater_axes
from .engine_oil_lines import hollow
from .harness import A
from .harness_kit import WAYS, F, V, bundle, line, pair_round, tap, wrap

R, RW = .0022, .0007                                                # sheath, wire
HOLE = V((.6130, -.1840, .7330))                                    # grommet 39 in the bulkhead
CTRL = {
  "air": [
    (0.6398, -0.0945, 0.7306), (0.6398, -0.1380, 0.7306), (0.6472, -0.1850, 0.7415), (0.6030, -0.1850, 0.7415), (0.5820, -0.1960, 0.7400), (0.5560, -0.2230, 0.7560),
    (0.5200, -0.2420, 0.7760), (0.4800, -0.2720, 0.8100), (0.4450, -0.2830, 0.8290), (0.4100, -0.2550, 0.8300), (0.3850, -0.2250, 0.8290), (0.3755, -0.1950, 0.8270),
    (0.3740, -0.1500, 0.8260), (0.3730, -0.1050, 0.8280), (0.3711, -0.0720, 0.8330), (0.3905, -0.0392, 0.8330), (0.3911, -0.0390, 0.8030), (0.3911, -0.0390, 0.7770)],
  "fresh": [
    (0.6313, -0.0965, 0.7119), (0.6313, -0.1400, 0.7119), (0.6386, -0.1775, 0.7285), (0.6030, -0.1775, 0.7285), (0.5840, -0.1940, 0.7310), (0.5580, -0.2280, 0.7530),
    (0.5220, -0.2750, 0.7680), (0.4900, -0.3350, 0.7680), (0.4680, -0.3850, 0.7800), (0.4350, -0.4250, 0.7940), (0.4000, -0.4480, 0.7960), (0.3720, -0.4620, 0.7650),
    (0.3600, -0.4500, 0.7250), (0.3600, -0.4250, 0.7010), (0.3650, -0.4100, 0.6930), (0.3704, -0.4000, 0.6888), (0.3704, -0.3945, 0.6850)],
  "warm": [
    (0.6368, -0.0795, 0.7077), (0.6368, -0.1450, 0.7077), (0.6442, -0.1905, 0.7285), (0.6030, -0.1905, 0.7285), (0.5830, -0.2040, 0.7250), (0.5600, -0.2320, 0.7330),
    (0.5400, -0.2620, 0.7350), (0.5360, -0.2950, 0.7120), (0.5160, -0.3130, 0.6850), (0.4850, -0.3260, 0.6600), (0.4692, -0.3420, 0.6530), (0.4692, -0.3580, 0.6530)],
  "link_fresh": [
    (0.3704, -0.3420, 0.6455), (0.3704, -0.3260, 0.6455), (0.3640, -0.3000, 0.6440), (0.3640, -0.2650, 0.6380), (0.3740, -0.2300, 0.6340), (0.3880, -0.1700, 0.6340),
    (0.3980, -0.0800, 0.6330), (0.4300, -0.0100, 0.6200), (0.4420, 0.0600, 0.6100), (0.4400, 0.1500, 0.6100), (0.4200, 0.2100, 0.6100), (0.3850, 0.2550, 0.6120),
    (0.3680, 0.2920, 0.6260), (0.3690, 0.3180, 0.6440), (0.3704, 0.3260, 0.6455), (0.3704, 0.3420, 0.6455)],
  "link_warm": [
    (0.4692, -0.3580, 0.6330), (0.4692, -0.3420, 0.6330), (0.4740, -0.3120, 0.6420), (0.4780, -0.2700, 0.6580), (0.4640, -0.2200, 0.6750), (0.4550, -0.1600, 0.6800),
    (0.4450, -0.0850, 0.6720), (0.4300, -0.0200, 0.6520), (0.4260, 0.0500, 0.6460), (0.4270, 0.1500, 0.6460), (0.4420, 0.2150, 0.6460), (0.4600, 0.2600, 0.6440),
    (0.4692, 0.3050, 0.6370), (0.4692, 0.3420, 0.6330), (0.4692, 0.3580, 0.6330)]
}
LOOM = [(.5830, .0170, .7130), (.5700, .0280, .7160), (.5500, .0480, .7190), (.5200, .0790, .7120), (.4940, .0940, .7030), (.4500, .0950, .6930), (.4180, .0880, .6680),
        (.3950, .0800, .6540), (.3830, .0720, .6520), (.3830, .0590, .6520)]
MOTOR = [(.3880, .0105, .7440), (.3850, .0100, .7360), (.3765, .0070, .7180), (.3755, .0030, .6950), (.3780, .0030, .6700), (.3830, .0090, .6530), (.3830, .0230, .6520)]


def smooth(P, n=3, h=.006):
    """Corners cut three times: straight stretches between points in line stay straight."""
    Q = np.array(P, float)
    for _ in range(n):
        q = [Q[0]]
        for a, b in zip(Q[:-1], Q[1:]):
            q += [a * .75 + b * .25, a * .25 + b * .75]
        Q = np.array(q + [Q[-1]])
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1))]
    t = np.linspace(0, s[-1], max(int(s[-1] / h), 2) + 1)
    return np.stack([np.interp(t, s, Q[:, k]) for k in range(3)], 1)


WAYS["heat.loom"] = (.0030, [tuple(p) for p in smooth(LOOM, h=.012)])
WAYS["heat.motor"] = (.0021, [tuple(p) for p in smooth(MOTOR, h=.006)])


def end(name, P, asm, mat, L=.0100, r=.0024):
    """Moulded end of a sheath at the first point of P."""
    p, d = V(P[0]), (V(P[0]) - V(P[1])).normalized()
    lib.lathe(name, [(RW + .0001, .0004), (r - .0006, .0004), (r, 0), (r, -L + .0010), (r - .0004, -L), (R - .0002, -L)], origin=tuple(p), axis=tuple(d), seg=20, closed=True, mat=mat, asm=asm)
    return p, d


def wire(name, P, asm):
    lib.tube(name, [tuple(q) for q in P], RW, seg=8, fillet=.0008, mat="steel_brushed", asm=asm)


def hole(sd, s, i):
    """Bent end of the wire in a lever: front (i 0 high, 1 low), back (2 high, 3 low). Points in front of the hole and in it."""
    if i < 2:
        f = F((.3753, s * H.BOX[1], H.DRUM[1]), (0, s, 0), (0, 0, 1), (-1, 0, 0))
        u, v = H.LINK[i]
        return [f(u, v, .0070), f(u, v, .0051)]
    g = F((H.BOX[0] + .0518, s * H.BOX[1], .6450), (0, s, 0), (0, 0, 1), (1, 0, 0))
    v = (.0080, -.0120)[i - 2]
    return [g(0, v, .0044), g(0, v, .0018)]


def cables():
    a = Asm("heater_cables", "Heater control cables", "ancillaries", info={"To": "Blower flaps, fresh-air and warm-air doors of the left control box"}, out=(-.3, -.6, .8))
    for k, mat in (("air", "plastic_black"), ("fresh", "steel_brushed"), ("warm", "plastic_black")):
        h = heater_axes()
        u, d, v = HEATER_ENDS[k]
        C = [tuple(h(u, d, v)), tuple(h(-.0900 if k == "warm" else -.0790, d, v))] + CTRL[k][2:]                                                       # straight along the shelf of the control
        P = smooth(C)
        a_, b_ = np.diff(P, axis=0)[:-1], np.diff(P, axis=0)[1:]
        rad = np.linalg.norm(a_, axis=1) / np.maximum(np.arccos(np.clip((a_ * b_).sum(1) / np.linalg.norm(a_, axis=1) / np.linalg.norm(b_, axis=1), -1, 1)), 1e-6)
        print(f"[heater_cables] {k} {np.linalg.norm(np.diff(P, axis=0), axis=1).sum() * 1000:.0f} mm, smallest radius {rad.min() * 1000:.0f} mm at {np.round(P[rad.argmin() + 1], 3).tolist()}")
        if k == "fresh":                                            # wound spring steel: turns 2 mm apart
            P = smooth(C, h=.0010)
            r = [R - .0003 * (i % 2) for i in range(len(P))]
            lib.tube("hct_" + k, [tuple(p) for p in P], r, seg=12, fillet=0, mat=mat, asm=a)
        else:
            lib.tube("hct_" + k, [tuple(p) for p in P], R, seg=12, fillet=0, mat=mat, asm=a)
        o, e = end(f"hct_{k}_start", P, a, "plastic_black", L=.0060)
        u, d, v = HEATER_EYES[k]
        s_ = -1 if k == "warm" else 1                               # hooked into the lever from above, the lowest one from below
        wire(f"hct_{k}_pull", [o - e * .003, o + e * .0025, h(u, d, v + s_ * .0018), h(u, d, v - s_ * .0010)], a)
        Q = [V(q) for q in P[::-1]]
        if k == "air":                                              # eye on the pin of the blower's link
            p, d = V(Q[0]), (V(Q[0]) - V(Q[1])).normalized()
            c = V((.3903, -.0330, .7355))
            lib.ring("hct_air_eye", c + V((.0006, 0, 0)), c - V((.0008, 0, 0)), .0036, .0022, seg=24, mat="steel_brushed", asm=a)
            wire("hct_air_wire", [p - d * .003, p + d * .006, V((.3902, -.0360, .7500)), c + V((-.0001, -.0030, .0010))], a)
            continue
        p, d = end(f"hct_{k}_end", Q, a, "wire_green" if k == "fresh" else "plastic_black")
        h = hole("L", -1, 0 if k == "fresh" else 2)
        if k == "fresh":
            box = next((x for x in lib.ASSEMBLIES if x.key == "heater_box_left"), a)
            i = next(i for i, q in enumerate(Q) if (q - Q[0]).length > .0115)
            H.clip38("hcL_38_0", Q[i], Q[i + 1] - Q[i - 1], (-1, 0, 0), box)
            h = [V((.3690, -.3860, .6790))] + h
        wire(f"hct_{k}_wire", [p - d * .003, p + d * .0025] + h, a)
    for k, i, label in (("link_fresh", 1, "fresh-air doors"), ("link_warm", 3, "warm-air doors")):
        b = Asm("heater_" + k, "Heater cable, left to right box, " + label, "ancillaries", info={"Part number": "911 572 114 00"}, out=(-.6, 0, .6))
        P = [V(q) for q in smooth(CTRL[k])]
        lib.tube(f"hcb_{k}", [tuple(p) for p in P], R, seg=12, fillet=0, mat="plastic_black", asm=b)
        for sd, s, Q in (("L", -1, P), ("R", 1, P[::-1])):
            p, d = Q[0], (Q[0] - Q[1]).normalized()
            wire(f"hcb_{k}_wire{sd}", [p - d * .003, p + d * .0025] + hole(sd, s, i), b)


def grommet():
    """39: dome with three nipples on a wide foot, the sleeve 914 571 151 10 in the hole of 37 mm."""
    a = Asm("heater_grommet", "Grommet, heater control cables", "ancillaries", info={"Part numbers": "911 612 863 00, 914 571 151 10"}, out=(-.4, 0, .4))
    X, Y, Z = V((1, 0, 0)), V((0, 1, 0)), V((0, 0, 1))
    c = HOLE
    lib.ring("hcg_pass", c - X * .0012, c + X * .0034, .0184, .0168, seg=40, mat="rubber", asm=a, bevel=0)
    lib.lathe("hcg_rim", [(.0168, .0011), (.0230, .0011), (.0230, .0021), (.0215, .0031), (.0180, .0035), (.0168, .0035)], origin=tuple(c), axis=(-1, 0, 0), seg=48, closed=True, mat="rubber", asm=a)
    f = F(c - X * .0037, -Y, Z, -X)
    Q = [smooth(CTRL[k], h=.0010)[::-1] for k in ("air", "fresh", "warm")]
    at = lambda q, x: V([float(np.interp(x, q[:, 0], q[:, j])) for j in range(3)])                                            # noqa: E731
    G = [(-(at(q, .6085).y - c.y), at(q, .6085).z - c.z, R + .0004) for q in Q]
    f.pl("hcg_foot", lib.circle2d(0, 0, .0235, 48), 0, .0016, holes=G, mat="rubber", asm=a, bevel=.0004)
    f.pl("hcg_dome", lib.circle2d(0, 0, .0158, 48), .0012, .0042, holes=G, mat="rubber", asm=a, bevel=.0012)
    for i, q in enumerate(Q):
        P = [at(q, x) for x in np.linspace(.6062, .5985, 9)]
        hollow(f"hcg_nipple{i}", P, [R + .0024, R + .0022, R + .0020, R + .0018, R + .0015, R + .0013, R + .0011, R + .0009, R + .0006], R + .0001, a, "rubber", seg=24)


def wiring():
    """911 612 172 01: four wires of the fan switch, taped together, to the round plug under the blower; two sockets and a loose end to the dash harness; the lamp of the plate."""
    a = A("heater_harness", "Wiring harness, heater control", "911 612 172 01", "Fan switch, blower motor, dash harness, lamp of the control", out=(-.3, .3, .6))
    m = next((x for x in lib.ASSEMBLIES if x.key == "fresh_air_motor"), a)
    s, e = bundle("heat.loom", a)
    wrap("heat.loom", .0060, a, L=.0100, name="hcw_tape")
    h = heater_axes()
    for i, u in enumerate(HEATER_CONTACTS[::-1]):
        p = h(u, .0800, -.0006)
        q = V(s[0]) + V((.0010, (1.5 - i) * .0011, .0005 * (-1) ** i))
        line(f"hcw_switch{i}", [p, p + h.n * .0022 + h.y * .0012, p + h.n * .0040 + h.y * .0060, q, q + V((-.0050, .0040, 0))], .0010, a, ("wire_red", "wire_yellow", "wire_white", "wire_brown")[i])
    # round plug at the blower
    t, _ = bundle("heat.motor", m)
    lib.lathe("fbm_boot", [(.0021, -.0080), (.0030, -.0080), (.0044, .0020), (.0044, .0060), (.0021, .0060)], origin=(.3880, .0105, .7460), axis=(0, 0, 1), seg=24, closed=True, mat="rubber", asm=m)
    pair_round("hcw_plug", e[0], WAYS["heat.motor"][1][-1], .0078, .0370, a, m)
    # two sockets (feed and lamp) and the loose end (ground) on bullet pins of the dash harness
    d = next((x for x in lib.ASSEMBLIES if x.key == "harness_luggage"), a)
    for i, y in enumerate((-.0430, -.0520, -.0610)):
        lo, hi = bullet(f"hcw_joint{i}", (.6480, y, .7800), (0, 0, 1), a, d, R=.0032, L=.0260)
        w = ("wire_red", "wire_grey", "wire_brown")[i]
        q = V(s[0]) + V((0, -.0015 + .0010 * i, .0022))
        p = V(lo[0])
        line(f"hcw_branch{i}", [q + V((-.0050, .0040, 0)), q, V((.6000, .0040 - .0020 * i, .7320)), V((.6200, -.0060 - .0025 * i, .7450)), V((.6340, -.0200 - .0040 * i, .7580)), p + V((-.0030, .0060, -.0060)), p + V((0, 0, .0010))], .0010, a, w)
        tap(f"hcw_dash{i}", "lugg", [(tuple(hi[0]), tuple(hi[1]))], d, rad=.0010, mats=[w])
    # lamp in the back plate, at its upper right corner
    ax = tuple(h.y)
    p = h(.0660, .0088, .0140)
    lib.lathe("hcw_lamp_pass", [(.0034, -.0016), (.0044, -.0016), (.0044, .0002), (.0034, .0002)], origin=tuple(p), axis=ax, seg=28, closed=True, mat="zinc", asm=a)
    lib.lathe("hcw_bulb", [(0, -.0013), (.0012, -.0010), (.0024, .0004), (.0029, .0020), (.0029, .0060), (0, .0060)], origin=tuple(p), axis=ax, seg=24, mat="glass", asm=a)
    lib.lathe("hcw_lamp_socket", [(.0034, 0), (.0060, 0), (.0060, .0014), (.0050, .0022), (.0048, .0100), (.0036, .0118), (0, .0120), (0, .0050), (.0034, .0050)], origin=tuple(p), axis=ax, seg=28, mat="plastic_black", asm=a)
    for i in (0, 1):
        o = p + h.y * .0112 + h.x * (.0015 * (2 * i - 1))
        q = V(s[0]) + V((.0010, -.0022 - .0010 * i, .0012))
        line(f"hcw_lamp{i}", [o, o + h.y * .0050, V((.6240, .0085, .7290 + .0021 * i)), V((.6000, .0110, .7200 + .0021 * i)), q, q + V((-.0050, .0040, 0))], .0009, a, ("wire_grey", "wire_brown")[i])


def build():
    cables()
    grommet()
    wiring()
