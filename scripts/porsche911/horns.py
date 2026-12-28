"""Porsche 911 SC (1983, USA): two fanfare horns, catalogue 903-00/32..35, body supports 801-30 and 802-00 "911 635 107 00".

The table lists two horns, a long low one and a short high one, and photo BaT-162 no. 247 shows two in the space ahead of the right front wheel, the bells to the
front and down, bright straps above. The picture gives 277 x 103 mm for the long one [S, +-20 %]; between the wheel-arch wall, the headlamp casing and the bumper
240 mm is left, so both stand at 0.87 of it, the short one is 174.5 mm long [E]. The supports are drawn as one stepped strap; the short horn stands further out, its strap is longer [E].
"""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from .elec_kit import F, spade

V = Vector
A = V((-1, 0, -1)).normalized()                                     # towards the bell
UP = V((-1, 0, 1)).normalized()
WALL = .4890                                                        # outer side of the luggage compartment's wall


def horn(key, name, back, L, bell, strap):
    a = Asm(key, name, "ancillaries", info={"Voltage": "12 V", "Length": f"{L * 1000:.0f} mm"}, out=(-.4, .6, -.3))
    f = F(back, (0, 1, 0), UP, A)
    k = "horn_" + key[-1]
    # sound driver: two domes with a bolted rim between them
    lib.lathe(k + "_dome", [(0, .0040), (.0150, .0044), (.0250, .0070), (.0310, .0120), (.0330, .0180), (.0332, .0230), (.0400, .0238), (.0418, .0250), (.0418, .0262), (0, .0262)], origin=back, axis=A, seg=56, mat="black_paint", asm=a)
    lib.lathe(k + "_rim", [(0, .0264), (.0424, .0264), (.0430, .0272), (.0430, .0290), (.0424, .0298), (.0340, .0300), (.0330, .0330), (.0290, .0400), (.0200, .0450), (.0125, .0470), (.0125, .0600), (.0110, .0610), (0, .0610)], origin=back, axis=A, seg=56, mat="black_paint", asm=a)
    lib.lathe(k + "_cap", [(0, .0034), (.0041, .0034), (.0041, .0004), (.0100, .0004), (.0108, .0012), (.0108, .0042), (0, .0042)], origin=back, axis=A, seg=28, mat="zinc", asm=a)
    for i in range(6):
        t = math.radians(60 * i + 30)
        p = f(.0378 * math.cos(t), .0378 * math.sin(t))
        T.bolt(f"{k}_screw{i}", p + A * .0238, -A, .0055, a, h=.0026, shank=.0015, L=.0070)
        T.nut(f"{k}_screwnut{i}", p + A * .0299, A, .0055, a, h=.0022, bore=.0015)
    # trumpet: a slightly tapering pipe that opens into the bell; wall 1 mm
    z0, z1 = .0560, L
    q = np.linspace(0, 1, 40)
    r = .0098 + .0026 * q + (bell - .0124) * np.clip((q - .62) / .38, 0, 1) ** 2.6
    zz = z0 + (z1 - z0) * q
    out = list(zip(r, zz))
    rim = [(bell + .0010, z1 + .0004), (bell + .0016, z1 + .0014), (bell + .0010, z1 + .0024), (bell, z1 + .0022)]
    inn = [(max(b - .0012, .003), w + .0006) for b, w in out[::-1]]
    lib.lathe(k + "_trumpet", out + rim + inn, origin=back, axis=A, seg=64, closed=True, mat="black_paint", asm=a)
    lib.lathe(k + "_collar", [(.0126, .0560), (.0142, .0564), (.0142, .0640), (.0126, .0646), (.0112, .0646), (.0112, .0615), (.0126, .0612)], origin=back, axis=A, seg=36, closed=True, mat="black_paint", asm=a)
    # terminals on an insulated foot beside the cap
    g = f.move(0, -.0225 if key[-1] == "L" else .0225, .0062)
    g.pl(k + "_term_foot", lib.rect2d(-.0110, .0110, -.0050, .0050, .0015, 3), -.0050, .0012, mat="bakelite", asm=a, bevel=.0003)
    for i, u in enumerate((-.0060, .0060)):
        spade(f"horn_term{key[-1]}{i}", g(u, 0, -.0048), -A, f.y, a, L=.0095)
    # support 33: stepped strap from the cap to the bracket on the body
    n = -A
    p0, p1 = back, strap
    d = (p1 - p0)
    d = (d - n * d.dot(n))
    ln = d.length
    e = d.normalized()
    s = Asm(key + "_support", "Horn support", "ancillaries", parent=a, info={"Finish": "zinc"}, out=(0, .3, .4))
    h = (p1 - p0).dot(n)
    side = n.cross(e)
    st = [(-.0100, 0), (.0150, 0), (.0225, h), (ln + .0095, h)] if abs(h) > .0005 else [(-.0100, 0), (ln + .0095, 0)]
    t = .0022
    F_ = F(p0, e, side, n)
    sec = []
    for i, (u, w) in enumerate(st):
        a0 = st[max(i - 1, 0)]
        a1 = st[min(i + 1, len(st) - 1)]
        m = V((-(a1[1] - a0[1]), a1[0] - a0[0]))
        m.normalize()
        sec.append((u, w, m * t))
    # flat ends with real holes, joined by the step
    first, last = st[1][0] if len(st) == 4 else ln + .0095, st[2][0] if len(st) == 4 else None
    if last is None:
        F_.pl(k + "_strap", lib.rect2d(-.0100, ln + .0095, -.0090, .0090, .0050, 4), .0002, .0002 + t, holes=[(0, 0, .0043), (ln, 0, .0043)], mat="zinc_yellow", asm=s, bevel=.0003)
    else:
        o = [F_.pl(k + "_strap_a", lib.rect2d(-.0100, first, -.0090, .0090), .0002, .0002 + t, holes=[(0, 0, .0043)], mat="zinc_yellow", asm=s, bevel=0),
             lib.loft(k + "_strap_b", [[F_(u, b, .0002 + w + c) for b, c in ((-.0090, 0), (.0090, 0), (.0090, t), (-.0090, t))] for u, w in st[1:3]], mat="zinc_yellow", asm=s, bevel=0),
             F_.pl(k + "_strap_c", lib.rect2d(last, ln + .0095, -.0090, .0090), h + .0002, h + .0002 + t, holes=[(ln, 0, .0043)], mat="zinc_yellow", asm=s, bevel=0)]
        lib.join(k + "_strap", o, s)
    for i, (p, w) in enumerate(((p0, 0), (p0 + e * ln, h))):         # M8 x 16 with lock ring, the outer one into the bracket's weld nut
        c = p + n * (w + .0002 + t)
        lib.lathe(f"{k}_ring{i}", [(.0042, 0), (.0072, 0), (.0072, .0020), (.0042, .0020)], origin=c, axis=n, seg=28, closed=True, mat="zinc", asm=s)
        T.bolt(f"{k}_bolt{i}", c + n * .0020, n, .0130, s, h=.0055, shank=.0039, L=.0066 if i == 0 else .0160)
    # body bracket: an angle welded to the wall, with the nut on its far side
    q = p0 + e * ln + n * h
    b = Asm(f"horn_bracket_{key[-1]}", "Horn bracket", "body", info={"Part number": "911 635 107 00"}, out=(0, -.1, .1))
    r_ = q.y - WALL
    G = F(V((q.x, WALL, q.z)), (0, 1, 0), n.cross(V((0, 1, 0))), n)
    G.pl(f"horn_bracket_{key[-1]}_leg", lib.rect2d(.0002, r_ + .0140, -.0140, .0140, .0030, 3), -.0020, 0, holes=[(r_, 0, .0043)], mat="paint_inner", asm=b, bevel=.0002)
    # 911 635 107 00 with its fixings: M6 nut and lock ring on a stud of the wall, washer 8.4 and nut M8 under the horn's strap [which goes where: E]
    H = F(V((q.x, WALL, q.z)), G.y, n, (0, 1, 0))
    H.pl(f"horn_bracket_{key[-1]}_foot", lib.rect2d(-.0140, .0140, -.0260, -.0020), .0002, .0022, holes=[(0, -.0160, .0033)], mat="paint_inner", asm=b, bevel=.0002)
    c = H(0, -.0160, .0022)
    lib.ring(f"horn_bracket_{key[-1]}_m6ring0", c, c + H.n * .0014, .0057, .0032, seg=28, mat="zinc", asm=b)
    T.nut(f"horn_bracket_{key[-1]}_m6nut0", c + H.n * .0014, H.n, .0100, b, h=.0050, bore=.0030, stud=.0020)
    T.nut(f"horn_bracket_{key[-1]}_nut", q - n * .0020, -n, .0130, b, h=.0062, bore=.0041, washer=.0080, wt=.0014)
    return a


def build():
    out = []
    out.append(horn("horn_L", "Horn, low note", V((-.5045, .5800, .5165)), .2400, .0440, V((-.4980, .5130, .5230))))
    out.append(horn("horn_H", "Horn, high note", V((-.4689, .6635, .5434)), .1745, .0408, V((-.4689, .6640, .5434)) + V((0, -.1500, 0)) + UP * .0440 - A * .0100))
    return out
