"""Porsche 911 SC (1983, USA): cold air of the air conditioning, catalogue 813-10.

    evaporator - hose 17 - connecting piece 10 (under the shelf) - distributor 7 (above it) - hose 2 - duct 24 to the middle nozzle
                                  |- outlet 15 in the passenger's footwell              |- hose 8 - tee 40 left  - side nozzle left
                                  |- hose 13 - tee 40 right - side nozzle right         warm air from the elbows 35, 36 joins in the tees through hoses 37, 38
Shapes [S]: figure 813-10. No photo shows these parts in place; they stand where the car leaves room between the known ends (mouth of the evaporator, nozzles of the
dash, elbows of the hot air) [E]. Hoses 8 and 13 are sold by the metre and cut to length.
"""
import math

import numpy as np
from mathutils import Vector

from carkit import lib
from carkit.lib import Asm
from . import bootfloor as B
from . import dash
from . import heating as H
from . import kit as T
from . import spec as C
from .engine_intake import hull, resample, worm
from .fuel_tank import duct, fine

V = Vector
PL, ZN, RUB = "plastic_black", "zinc_yellow", "rubber_hose"
Zs = float(B.shelf(np.array([C.AIR_F[0]]), np.array([C.AIR_F[1]]))[0])
PF = V((*C.AIR_F, Zs))                                              # middle of the opening, on the sheet
_g = float(B.shelf(np.array([C.AIR_F[0] + .02]), np.array([C.AIR_F[1]]))[0] - B.shelf(np.array([C.AIR_F[0] - .02]), np.array([C.AIR_F[1]]))[0]) / .04
NF = V((-_g, 0, 1)).normalized()                                    # off the shelf, up
EU = V((1, 0, _g)).normalized()                                     # up the slope
EV = V((0, 1, 0))


def at(u, v, w):
    return PF + EU * u + EV * v + NF * w


def tube(name, P, ro, wall, asm, mat, seg=48, step=.004, rounds=6, smooth=50):
    """Pipe with a radius that runs through the values of ro along the length."""
    L = fine([tuple(p) for p in P], step, rounds)
    u = np.linspace(0, 1, len(L))
    r = np.interp(u, np.linspace(0, 1, len(np.atleast_1d(ro))) if np.ndim(ro) else [0, 1], ro if np.ndim(ro) else [ro, ro])
    duct(name, L, r, r - wall, asm, mat, seg=seg, smooth=smooth)
    return np.array(L)


def soft(name, P, ri, asm, wall=.0022, mat=RUB, seg=44):
    """Smooth rubber hose."""
    L = fine([tuple(p) for p in P], .006, 8)
    duct(name, L, ri + wall, ri, asm, mat, seg=seg)
    return np.array(L)


def flange(name, asm, w0, w1, mat, inner=0.0, r=.0068):
    """Three-cornered flange round the oval opening."""
    a, b = C.AIR_OPEN
    k = np.linspace(0, 2 * math.pi, 48, endpoint=False)
    f = lambda g: [((a + g) * math.copysign(abs(math.cos(t)) ** (2 / 2.4), math.cos(t)), (b + g) * math.copysign(abs(math.sin(t)) ** (2 / 2.4), math.sin(t))) for t in k]      # noqa: E731
    pts = f(.0052)
    for p, q in C.AIR_SCREWS:
        pts = pts + lib.circle2d(p, q, r, 20)
    return T.pl(name, hull(pts), PF, EU, EV, w0, w1, n=NF, holes=[f(-.0012 + inner)] + [(p, q, .0027) for p, q in C.AIR_SCREWS], mat=mat, asm=asm, bevel=.0004)


# ------------------------------------------------------------------------------------------------ 7, 9 above the shelf; 10, 12, 15 below it; screws 11
MB, DB = V((.5000, .1760, .6680)), V((.02, .60, .80)).normalized()                # big mouth of 7
MS, DS = V((.5010, .0790, .6560)), V((.10, -.98, .10)).normalized()               # small mouth of 7
M10, D10 = V((.4660, .1400, .5290)), V((-.80, .03, -.60)).normalized()            # mouth of 10 for hose 17
SB, DSB = V((.5250, .1900, .5760)), V((0, 1, .02)).normalized()                   # side stub of 10


def distributor():
    a = Asm("ac_distributor", "Cold-air distributor", "ancillaries", info={"Part of": "Air conditioning", "Feeds": "Centre and left nozzles"}, out=(0, .2, 1))
    m0, m1 = MB - DB * .0165, MS - DS * .0200                       # straight under the hoses, one even bend between them over the neck
    B = [m0, m0 - DB * .0230 - V((.0040, 0, 0)) + NF * .0010, m1 - DS * .0290 - V((.0040, 0, 0)), m1]
    P = [MB, MB - DB * .0060, MB - DB * .0120] + [B[0] * (1 - t) ** 3 + B[1] * 3 * t * (1 - t) ** 2 + B[2] * 3 * t * t * (1 - t) + B[3] * t ** 3 for t in np.linspace(0, 1, 37)] + [MS - DS * .0130, MS - DS * .0060, MS]
    P = np.array([tuple(p) for p in P])
    k = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])
    k = np.clip((k - .0165) / (k[-1] - .0365), 0, 1)
    duct("ad7_body", P, .0305 - .0104 * k * k * (3 - 2 * k), .0285 - .0104 * k * k * (3 - 2 * k), a, PL, seg=64)
    S_ = []
    A, Bb = C.AIR_OPEN
    for w, g in ((.0030, .0010), (.0080, .0008), (.0160, .0), (.0260, -.0030), (.0360, -.0070)):
        S_.append([tuple(at((A + g) * math.copysign(abs(math.cos(t)) ** .85, math.cos(t)), (Bb + g) * math.copysign(abs(math.sin(t)) ** .85, math.sin(t)), w)) for t in np.linspace(0, 2 * math.pi, H.N, endpoint=False)])
    H.shell("ad7_neck", S_, .0020, a, PL)
    flange("ad7_flange", a, .0030, .0058, PL)
    for m, d, r in ((MB, DB, .0305), (MS, DS, .0201)):              # beads that hold the hoses
        lib.ring(f"ad7_bead{r:.3f}", m - d * .0036, m - d * .0016, r + .0004, r - .0006, seg=56, mat=PL, asm=a)
    b = Asm("ac_distributor_gasket", "Distributor gasket", "ancillaries", info={"Material": "Foam"}, out=(0, .1, .6))
    flange("ad9_gasket", b, .0002, .0029, "foam")
    s = Asm("ac_distributor_screws", "Distributor screws", "ancillaries", info={"Quantity": "3"}, out=(0, .3, 1.3))
    for i, (p, q) in enumerate(C.AIR_SCREWS):                       # 11 hexagon tapping screws, 12 speed nuts on the flange below
        T.bolt(f"ad11_{i}", at(p, q, .0060), NF, .0080, s, mat="zinc", h=.0036, washer=.0052, shank=.0020, L=.0180, wt=.0010)
        o = V((p, q)).normalized()
        ex = EU * o.x + EV * o.y
        ey = NF.cross(ex)
        T.pl(f"ad12_{i}", lib.rect2d(-.0052, .0072, -.0050, .0050, .0010, 3), at(p, q, 0), ex, ey, -.0061, -.0054, n=NF, holes=[(0, 0, .0021)], mat="steel_dark", asm=s, bevel=.0001)
        T.pl(f"ad12b_{i}", lib.rect2d(-.0052, .0072, -.0050, .0050, .0010, 3), at(p, q, 0), ex, ey, -.0025, -.0019, n=NF, holes=[(0, 0, .0030)], mat="steel_dark", asm=s, bevel=.0001)
        T.pl(f"ad12c_{i}", lib.rect2d(.0068, .0075, -.0050, .0050), at(p, q, 0), ex, ey, -.0061, -.0019, n=NF, mat="steel_dark", asm=s, bevel=0)


SPOUT = [V((.5200, .1240, .5700)), V((.5270, .1080, .5480)), V((.5330, .0960, .5270)), V((.5360, .0915, .5060))]
D15 = V((.10, -.16, -.98)).normalized()


def connector():
    a = Asm("ac_connector", "Cold-air connecting piece", "ancillaries", info={"Under": "Luggage compartment floor"}, out=(.1, .1, -1))
    A, Bb = C.AIR_OPEN
    S_ = []
    for w, g in ((-.0028, .0012), (-.0070, .0010), (-.0140, .0004), (-.0230, 0)):
        S_.append([tuple(at((A + g) * math.copysign(abs(math.cos(t)) ** .85, math.cos(t)), (Bb + g) * math.copysign(abs(math.sin(t)) ** .85, math.sin(t)), w)) for t in np.linspace(0, 2 * math.pi, H.N, endpoint=False)])
    H.shell("ac10_neck", S_, .0020, a, PL)
    flange("ac10_flange", a, -.0052, -.0026, PL)
    tube("ac10_body", [at(0, 0, -.0120), at(.0010, .0020, -.0260), at(-.0060, .0060, -.0400), M10 - D10 * .0200, M10], [.0265, .0285, .0308, .0318, .0318, .0318], .0022, a, PL, seg=56)
    lib.ring("ac10_bead", M10 - D10 * .0036, M10 - D10 * .0016, .0321, .0310, seg=60, mat=PL, asm=a)
    tube("ac10_stub", [at(.0060, .0120, -.0300), SB - DSB * .0250, SB], .0168, .0018, a, PL, seg=40)
    lib.ring("ac10_stub_bead", SB - DSB * .0034, SB - DSB * .0016, .0171, .0160, seg=40, mat=PL, asm=a)
    # flat outlet towards the tunnel: grille 15 closes it
    L = fine([tuple(p) for p in SPOUT], .0030, 5)
    D = np.gradient(L, axis=0)
    D[-1] = D15
    Q = []
    for i, (p, d) in enumerate(zip(L, D)):
        u = H.st(np.array(i / (len(L) - 1) * 1.15))
        d = d / np.linalg.norm(d)
        Q.append(H.sup(p, d, .0180 + .0050 * float(u), .0180 - .0075 * float(u), V((1, 0, 0)) - V(d) * V(d).x, p=2.2 + 1.2 * float(u)))
    H.shell("ac10_spout", Q, .0018, a, PL)
    g = Asm("ac_footwell_outlet", "Footwell cold-air outlet", "interior", info={"Screws": "2 x M5 x 12"}, out=(.2, -.4, -1))
    o, ex = SPOUT[-1], (V((1, 0, 0)) - D15 * D15.x).normalized()
    ey = D15.cross(ex)
    P = lib.fillet2d([(-.0320, -.0070), (-.0250, -.0118), (.0250, -.0118), (.0320, -.0070), (.0320, .0070), (.0250, .0118), (-.0250, .0118), (-.0320, .0070)], .0024, 4)
    w = lambda s: lib.fillet2d([(s * .0215, -.0075), (s * .0100, -.0075), (s * .0085, 0), (s * .0100, .0075), (s * .0215, .0075)][::s], .0012, 3)       # noqa: E731
    T.pl("ac15_grille", P, o, ex, ey, .0004, .0022, n=D15, holes=[(0, 0, .0062), w(1), w(-1), (.0282, 0, .0027), (-.0282, 0, .0027)], mat=PL, asm=g, bevel=.0004)
    lib.ring("ac15_rim", o + D15 * .0022, o + D15 * .0052, .0078, .0062, seg=36, mat=PL, asm=g)
    for s in (-1, 1):                                               # screws 16 in two lugs of the outlet
        q = o + ex * (.0282 * s)
        lib.ring(f"ac10_lug{s}", q + D15 * .0002, q - D15 * .0100, .0052, .0024, seg=28, mat=PL, asm=a)
        T.pl(f"ac10_web{s}", [(s * .0200, -.0016), (s * .0246, -.0016), (s * .0246, .0016), (s * .0200, .0016)][::s], o, ex, ey, -.0100, -.0004, n=D15, mat=PL, asm=a, bevel=.0002)
        T.bolt(f"ac16_{s}", q + D15 * .0023, D15, .0080, g, mat="zinc", h=.0035, shank=.0024, L=.0120)


# ------------------------------------------------------------------------------------------------ hoses 17, 2, 8, 13, 37, 38, 41, 43, 44, tees 40
def wormed(name, L, back, r, asm, to, w=.0100):
    """Worm clamp `back` metres from the start (positive) or the end (negative) of a hose's middle line."""
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(L, axis=0), axis=1))]
    i = int(np.argmin(np.abs(s - (back if back > 0 else s[-1] + back))))
    i = min(max(i, 1), len(L) - 2)
    worm(name, tuple(L[i]), tuple(L[i + 1] - L[i - 1]), r, asm, to=to, w=w, mat=ZN)


def tee(sd, c, ax, ds, L=.0480, stem=.0520):
    a = Asm(f"ac_tee_{sd}", "Air tee, " + ("left" if sd == "L" else "right"), "ancillaries", info={"Joins": "Cold and hot air"}, out=(-.2, -1 if sd == "L" else 1, .4))
    duct(f"at{sd}_run", [tuple(c + ax * u) for u in np.linspace(-L, L, 13)], [.0195] * 3 + [.0205, .0220, .0225, .0228, .0225, .0220, .0205] + [.0195] * 3, [.0175] * 13, a, PL, seg=48, smooth=50)
    duct(f"at{sd}_stem", [tuple(c + ds * u) for u in np.linspace(.0100, stem, 9)], [.0225, .0225, .0215, .0205, .0198, .0195, .0195, .0195, .0195], [.0175] * 9, a, PL, seg=48, smooth=50)
    for k, (p, d) in enumerate(((c + ax * L, ax), (c - ax * L, -ax), (c + ds * stem, ds))):
        lib.ring(f"at{sd}_bead{k}", p - d * .0032, p - d * .0014, .0202, .0186, seg=48, mat=PL, asm=a)
    return a


TL, AL, SL = V((.5570, -.4710, .7030)), V((.66, -.74, .14)).normalized(), V((-.92, -.38, -.10)).normalized()
TR, AR, SR = V((.5540, .4600, .6010)), V((.30, .93, .20)).normalized(), V((-.573, 0, .819)).normalized()


def side_end(sd, s, P, name, a):
    """Corrugated hose that ends flat on the box of the side nozzle."""
    Q_ = dash.VENT_L if sd == "L" else dash.VENT_R
    FA = dash.FA
    W = np.array([(y, FA.v(z)) for y, z in Q_])
    e0, e1 = (W[0] + W[1]) / 2, (W[3] + W[2]) / 2
    Le = float(np.hypot(*(e1 - e0)))
    d = (e1 - e0) / Le
    w = np.array([-d[1], d[0]])
    c = (e0 + e1) / 2
    EY = V((0, 1, 0))
    o, eu, ew = FA.O + EY * c[0] + FA.U * c[1], EY * d[0] + FA.U * d[1], EY * w[0] + FA.U * w[1]
    m, b = Le / 2 - .0165, abs(float((W[1] - W[0]) @ w)) / 2
    n = V(FA.N)
    p1, p0 = o - n * .0145, o - n * .0250
    L = resample(np.array(fine([tuple(p) for p in P] + [tuple(p0 - n * .0080), tuple(p0), tuple(p1)], .0040, 5)), 800)
    ln = float(np.linalg.norm(np.diff(L, axis=0), axis=1).sum())
    k = int(ln / .0045) * 2 + 1
    L = resample(L, k)
    D = np.gradient(L, axis=0)
    D[-1] = n
    G, u_ = [], np.linspace(0, ln, k)
    e = V((1, 0, 0))
    for i, (p, dd) in enumerate(zip(L, D)):
        t = float(H.st(np.array((u_[i] - (ln - (.0660 if sd == "L" else .0460))) / (.0340 if sd == "L" else .0300))))
        dd = V(dd).normalized()
        x = (eu - dd * eu.dot(dd)).normalized()
        cor = 0 if u_[i] < .0140 or u_[i] > ln - .0110 else .0012 * (i % 2)
        cor += .0024 * math.exp(-((p[0] - B.X_BULK - .001) / .0140) ** 2)                      # the rim of the opening presses into the hose
        ra, rb = .0215 * (1 - t) + (m + .0040) * t - cor, .0215 * (1 - t) + (b + .0012) * t - cor
        G.append(H.sup(p, dd, ra, rb, x, p=2 + 6 * t))
    H.shell(name, G, .0016, a, RUB, smooth=40)
    return L, ln


def hoses():
    y, z, _ = C.AC_MOUTH
    a = Asm("ac_hose_evaporator", "Cold-air hose", "ancillaries", info={"Diameter": "72 mm", "From": "Evaporator"}, out=(.3, .3, -.8))
    L = soft("ah17", [(B.X_WALL + .0125, y, z), (.3270, y, z + .0024), (.3500, y, z + .0165), (.3950, .1450, .4760), tuple(M10 - D10 * -.0160), tuple(M10 - D10 * .0200)], .0321, a, wall=.0026, seg=56)
    print("[ac_air] hose 17 %.0f mm" % (1000 * np.linalg.norm(np.diff(L, axis=0), axis=1).sum()))
    wormed("ah18a", L, .0095, .0348, a, (0, 1, .2))
    wormed("ah18b", L, -.0100, .0348, a, (0, .6, 1))
    a = Asm("ac_hose_centre", "Centre nozzle hose", "ancillaries", info={"Diameter": "60 mm"}, out=(-.3, .6, 1))
    di, dn = V(H.DUCT_IN), V(H.DUCT_N)
    L = soft("ah2", [MB - DB * .0170, MB - DB * .0080, MB, MB + DB * .0140, (.5030, .2000, .7060), (.5080, .2010, .7340), di + dn * .0160, di, di - dn * .0180], .0310, a, wall=.0024, seg=56)
    print("[ac_air] hose 2 %.0f mm" % (1000 * np.linalg.norm(np.diff(L, axis=0), axis=1).sum()))
    wormed("ah2_a", L, .0095, .0334, a, (1, .6, .4))
    wormed("ah2_b", L, -.0085, .0334, a, (-1, 0, .2))
    a = Asm("ac_hose_left", "Cold-air hose, left", "ancillaries", info={"Diameter": "40 mm", "To": "Left side nozzle"}, out=(-.3, -.4, 1))
    q = TL - AL * .0480
    L = soft("ah8", [MS - DS * .0180, MS - DS * .0090, MS, MS + DS * .0150, (.5300, .0280, .6880), (.5320, -.0400, .6900), (.5300, -.1000, .6930), (.5060, -.1420, .7180), (.4930, -.1900, .7270), (.4920, -.3100, .7270), (.4980, -.3500, .7120), q - AL * .0560, q - AL * .0430, q - AL * .0340], .0205, a, wall=.0022)
    print("[ac_air] hose 8 %.0f mm" % (1000 * np.linalg.norm(np.diff(L, axis=0), axis=1).sum()))
    wormed("ah8_a", L, .0085, .0227, a, (-1, 0, .3), w=.0090)
    # 41 left: corrugated pieces on both ends of the tee
    a = Asm("ac_bellows_left", "Corrugated hoses, left", "ancillaries", info={"To": "Left side nozzle"}, out=(.1, -.8, .8))
    H.corr("ah41a", [tuple(q - AL * .0420), tuple(q - AL * .0160), tuple(q + AL * .0140)], .0246, a, mat=RUB, pitch=.0042, depth=.0012, seg=44, wall=.0014)
    wormed("ah8_b", np.array([q - AL * u for u in np.linspace(.0420, .0160, 9)]), .0080, .0247, a, (0, 0, 1), w=.0085)
    p = TL + AL * .0480
    yl, zl = C.AIR_LEFT[:2]
    side_end("L", -1, [p - AL * .0160, p, p + AL * .0120, V((B.X_BULK + .0010, yl, zl)), V((.6335, -.5680, .7203))], "ah41b", a)
    wormed("ah39_L", np.array([p - AL * u for u in np.linspace(.0160, 0, 9)]), .0080, .0218, a, (0, 0, 1), w=.0080)
    # 13 below the shelf, 43 and 44 on the tee
    a = Asm("ac_hose_right", "Cold-air hose, right", "ancillaries", info={"Diameter": "39 mm", "To": "Right side nozzle"}, out=(.2, .5, -.8))
    q = TR - AR * .0480
    L = soft("ah13", [SB - DSB * .0180, SB, (.5230, .2100, .5760), (.5180, .2800, .5720), (.5180, .3300, .5725), (.5220, .3600, .5760), (.5290, .3860, .5820)], .0172, a, wall=.0022)
    wormed("ah13_a", L, .0085, .0194, a, (0, 0, -1), w=.0090)
    a = Asm("ac_bellows_right", "Corrugated hoses, right", "ancillaries", info={"To": "Right side nozzle"}, out=(.2, 1, -.4))
    H.corr("ah43", [(.5222, .3610, .5761), (.5290, .3860, .5820), tuple(q - AR * .0120), tuple(q), tuple(q + AR * .0160)], .0216, a, mat=RUB, pitch=.0042, depth=.0012, seg=44, wall=.0014)
    wormed("ah39_R0", np.array([q + AR * u for u in np.linspace(.0160, 0, 9)]), .0080, .0218, a, (0, 0, -1), w=.0080)
    wormed("ah13_b", np.array([(.5222, .3610, .5761), (.5240, .3680, .5777), (.5258, .3750, .5793)]), .0060, .0217, a, (0, 0, -1), w=.0085)
    p = TR + AR * .0480
    side_end("R", 1, [p - AR * .0160, p, p + AR * .0120, V((.5860, .5450, .6130)), V((.6130, .5720, .6320)), V((.6380, .5800, .6680))], "ah44", a)
    wormed("ah39_R1", np.array([p - AR * u for u in np.linspace(.0160, 0, 9)]), .0080, .0218, a, (0, 0, -1), w=.0080)
    # warm air: 37 foam-covered, left; 38 smooth, right
    for sd, s, c, ds, nm, mid, mat in (("L", -1, TL, SL, "37", [], "foam"), ("R", 1, TR, SR, "38", [(.4960, .4830, .6820), (.5110, .4660, .6640)], RUB)):
        a = Asm("ac_warm_hose_" + sd, "Warm-air hose, " + ("left" if s < 0 else "right"), "ancillaries", info={"To": "Side nozzle"}, out=(-.6, s * .5, .8))
        o, d = V(H.STUB) * 1, V(H.STUB_D).normalized()
        o, d = V((o.x, s * o.y, o.z)), V((d.x, s * d.y, d.z))
        t = c + ds * .0520
        L = soft("ah" + nm, [o + d * .0310, o + d * .0480, *mid, t + ds * .0080, t, t - ds * (.0145 if s > 0 else .0120)], .0198, a, wall=.0020 if s > 0 else .0030, mat=mat)
        print("[ac_air] hose %s %.0f mm" % (nm, 1000 * np.linalg.norm(np.diff(L, axis=0), axis=1).sum()))
        wormed("ah39_s" + sd, L, -.0080, .0218 if s > 0 else .0228, a, (0, 0, 1) if s < 0 else (0, 1, -.4), w=.0080)


def build():
    distributor()
    connector()
    tee("L", TL, AL, SL)
    tee("R", TR, AR, SR)
    hoses()
