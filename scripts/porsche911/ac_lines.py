"""Porsche 911 SC (1983, USA): the five refrigerant hoses of the air conditioning with fittings, clamps and rubber sleeves, catalogue 813-45/18..21 and 813-55/16..29, 813-10/14.

    45/18  front condenser -> drier (NW 8)              45/20  drier -> expansion valve (NW 8)
    55/16  rear condenser -> front condenser (NW 10)    55/24  compressor -> rear condenser (NW 10)    55/26  evaporator -> compressor (NW 13)

Course [F BaT-162 nos. 235, 240, 241, 244, 245, 249-251; BaT-165 no. 252], shape of the ends [S figures 813-45 and 813-55].  Only hose 16 has a published length (5000 mm), the model
needs 4.65 m.  [E]: the exact course between the clamps, hose 26 over the evaporator housing and under the compressor, wording of the lettering.
Rubber sleeves 45/21 and 55/18 (901 573 143 00): no source shows where they sit, therefore not modelled.
"""
import math

import numpy as np
from mathutils import Vector

from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import spec as C
from .ac_lines_ways import CLAMPS, HOSES
from .engine_oil import printed
from .engine_oil_lines import ferrule, frames, hollow, sheet
from .washers import tie

V = Vector
ZN, ZY, GZ = "zinc", "zinc_yellow", "gold_zinc"
ARCH = .0380                                                        # distance of the two hoses on the wheel arch, their clips share one bolt


def u(v):
    return V(v).normalized()


# ports: tip, direction out of the port, thread radius; nut across flats, direction of the hose, radius of the bend (0 - straight), length before it, pipe radius, materials nut / pipe / sleeve
PORTS = {
    "cond_in": ((-.6762, -.2445, .2680), (0, -1, 0), .0073, .019, None, 0, .004, .0047, ZN, ZN, ZN),
    "cond_out": ((-.6370, -.2400, .2715), (-.47, -.86, .20), .0073, .019, None, 0, .004, .0047, ZN, ZN, ZN),
    "drier_top": ((.2741, -.6592, .6748), (.0353, .9707, -.2376), .0073, .019, (-.8, -.05, -.6), .011, .004, .0047, ZN, ZN, ZN),
    "drier_side": ((.2801, -.6415, .6346), (.0353, .9707, -.2376), .0073, .019, (-.72, .05, .69), .020, .004, .0047, ZN, ZN, ZN),
    "valve": ((.2310, .0955, .4118), (1, 0, 0), .0062, .017, (.1, -1, -.25), .012, .004, .0042, ZN, ZN, ZN),
    "lid_out": ((2.7288, -.4020, .8455), (-.978, 0, -.208), .0088, .024, None, 0, .004, .0058, ZN, ZN, GZ),
    "lid_in": ((2.6813, .3900, .8216), (-.4545, 0, -.8907), .0088, .024, (-1, .12, .02), .016, .004, .0058, ZN, ZY, GZ),
    "discharge": ((2.8632, .4260, .6291), (-.9987, 0, -.0503), .0094, .024, (-.72, -.69, .03), .014, .004, .0058, ZN, ZN, GZ),
    "suction": ((2.8561, .4280, .7089), (-.9987, 0, -.0503), .0110, .027, (-.78, -.25, -.57), .016, .004, .0075, GZ, ZN, GZ),
    "evaporator": ((.1830, .0565, .3850), (0, -1, 0), .0111, .027, (-.93, .05, .36), .013, .002, .0075, ZN, ZN, ZN),
}


def fitting(nm, port, R, a, gasket=True):
    """Swivel nut, copper ring, bent pipe and crimped sleeve on a port; gives the start and the direction of the hose."""
    p, d, rt, af, out, rb, st, rp, mn, mp, ms = PORTS[port]
    p, d = V(p), u(d)
    H = af / math.sqrt(3)
    if gasket:
        lib.ring(nm + "_gasket", p, p + d * .0008, rt - .0006, rp - .0012, seg=32, mat="copper", asm=a)
    lib.ring(nm + "_flare", p + d * .0008, p + d * .0026, rt - .0003, rp - .0005, seg=32, mat=mp, asm=a)
    b0, b1 = (rt + .0008) / .866, (rp + .0004) / .866                # the bore is turned with six sides as well
    lib.lathe(nm + "_nut", [(b0, -.0125), (max(H * .93, b0 + .0004), -.0125), (H, -.0114), (H, .0040), (max(H * .86, b1 + .0010), .0070), (b1, .0070), (b1, .0030), (b0, .0030)], origin=p, axis=d,
              seg=6, closed=True, mat=mn, asm=a, smooth=25)
    s = p + d * (.0070 + st)
    if out is None:
        o, c, P = d, s + d * .0100, [p + d * .0010, s + d * .0100]
    else:
        o = u(out)
        k = s + d * rb
        c = k + o * (rb + .0040)
        P = [p + d * .0010, k, c + o * .0010]
    hollow(nm + "_pipe", lib.fillet3d(P, rb * .92, 10) if len(P) > 2 else P, rp, rp - .0012, a, mp, 28)
    lib.lathe(nm + "_collar", [(rp, -.0036), (R * .86, -.0036), (R * .98, -.0028), (R * .98, -.0004), (R * .92, .0002), (rp, .0002)], origin=c, axis=o, seg=6, closed=True, mat=ms, asm=a, smooth=25)
    ferrule(nm + "_sleeve", c, o, rp, R, a, L=.0300, mat=ms)
    return c, o


def course(h, c0, o0, c1, o1):
    """Smooth centre line of a hose: starts and ends inside the crimped sleeves."""
    P = [V(p) for p in HOSES[h][1]]
    assert (P[0] - c0).length < 5e-4 and (P[-1] - c1).length < 5e-4, (h, P[0] - c0, P[-1] - c1)
    return [V(q) for q in T.smooth_path([c0 + o0 * .0080] + P[1:-1] + [c1 + o1 * .0080], 4)]


def hose(h, key, label, ports, ri, info, out, mat="rubber_hose"):
    R = HOSES[h][0]
    a = Asm(key, label, "ancillaries", info=info, out=out)
    E = [fitting(f"{h}_{'ab'[k]}", q, R, a) for k, q in enumerate(ports)]
    L = course(h, *E[0], *E[1])
    hollow(f"{h}_hose", L, R, ri, a, mat, 26)
    s = [0.0]
    for p, q in zip(L, L[1:]):
        s.append(s[-1] + (q - p).length)
    print("[ac_lines] %s: %.0f mm between the sleeves" % (key, s[-1] * 1000))
    return a, L, s


def letter(nm, L, s, R, at, body, a, face, size=.0062):
    """White lettering along a hose [F BaT-162 nos. 235, 251]; at - distance of its middle from the start, face - side it looks to."""
    F = frames(L)
    S = np.array(s)

    def f(x, y, h):
        q = at + x
        i = min(max(int(np.searchsorted(S, q)) - 1, 0), len(L) - 2)
        k = (q - S[i]) / (S[i + 1] - S[i])
        p, t = F[i][0].lerp(F[i + 1][0], k), F[i][1].lerp(F[i + 1][1], k).normalized()
        g = V(face)
        g = (g - t * g.dot(t)).normalized()
        b = g.cross(t)
        w = y / R
        return p + (g * math.cos(w) + b * math.sin(w)) * (R + .00012 + h)
    printed(nm, f, body, size, .00012, "tape_white", a)


def clip(nm, h, c, ax, R, e, n, w, asm, hole=.0100, drop=0.0, liner=0.0, W=.0150, t=.0012, mat=ZN, tip=.0072, rim=0.0):
    """Clip of one strip closed round a hose: c - centre of the hose, w - its distance from the panel along n, e - to the screw; drop - lowers the two ears away from the panel.
    Gives the point under the screw head."""
    c, n = V(c), u(n)
    ax = u(ax)
    e = (V(e) - ax * V(e).dot(ax)).normalized()
    n = (n - ax * n.dot(ax) - e * n.dot(e)).normalized()
    rm = R + .0003 + liner + t / 2
    h0 = w - .0002 - t / 2 - drop                                    # middle of the ear on the panel side
    h1 = h0 - t - .0001
    xe = rim + .0026 if rim else R + liner + .0010
    end = R + hole + tip
    if h0 < rm:                                                      # panel close to the hose: the ears run into the strip
        x0, a1 = math.sqrt(rm * rm - h0 * h0), math.acos(min(1, max(h1 / rm, -1)))
        a0 = math.asin(x0 / rm)
        P = [(xe + .0004, h0), ((xe + x0) / 2, h0)] + [(rm * math.sin(q), rm * math.cos(q)) for q in np.linspace(a0, a1 - 2 * math.pi, 40)] + [(rm * math.sin(a1) + .0016, h1), (xe + .0004, h1)]
    elif rim:                                                        # the panel is a tray with a rim: both strips pass its edge at the distance rim
        P = [(xe + .0004, h0), (rim + .0010, h0 - .0005), (rim + .0010, rm + .0012), (rim - .0020, rm + .0004)] + [(rm * math.sin(q), rm * math.cos(q)) for q in np.linspace(.10, math.pi / 2 - 2 * math.pi, 38)]
        P += [(rim + .0023, .0040), (rim + .0023, h1 - .0006), (xe + .0008, h1)]
    else:                                                            # stepped clip
        P = [(xe + .0004, h0), (xe - .0012, h0 - .0002), (.0035, rm + .0009)] + [(rm * math.sin(q), rm * math.cos(q)) for q in np.linspace(-.10, math.pi / 2 - 2 * math.pi, 36)] + [(rm, h1 - .0022), (rm + .0007, h1 - .0006), (xe + .0014, h1)]
    # the loop follows the bend of the hose, the ears stay flat
    K = T.smooth_path([V(q) for q in HOSES[h][1] if (V(q) - c).length < .0450], 12)
    off = []
    for f in (-.5, 0, .5):
        q = min(K, key=lambda q: abs((V(q) - c).dot(ax) - W * f)) if f else c
        d = V(q) - c
        off.append(d - ax * d.dot(ax))
    G = [[tuple(c + e * x + n * z + ax * (W * f) + o * min(1, max(0, (h1 - z) / (.6 * rm)))) for f, o in zip((-.5, 0, .5), off)] for x, z in P]
    sheet(nm, G, t, mat, asm, up=tuple(n))
    if liner:
        hollow(nm + "_liner", [c + off[0] * 1.15 - ax * (W / 2 + .0010), c, c + off[2] * 1.15 + ax * (W / 2 + .0010)], R + .0002 + liner, R + .0002, asm, "rubber", 40)
    x0, x1 = xe, end
    o = c + e * (R + hole)
    q = lib.rect2d(x0 - R - hole, x1 - R - hole, -W / 2, W / 2, .0020, 4)
    for i, h in enumerate((h0, h1)):
        T.pl(f"{nm}_ear{i}", q, o + n * h, e, ax, -t / 2, t / 2, holes=[(0, 0, .0030)], n=n, mat=mat, asm=asm, bevel=.0002)
    return o + n * (h1 - t / 2)


def on_floor(key, k, R, a, n0):
    """Clip under the body with a tapping screw 5.5 and a sealing washer 23A between clip and panel."""
    q = CLAMPS[k]
    b = Asm(f"ac_clamp_{key}", "Refrigerant hose clamp", "ancillaries", parent=a, info={"Screw": "B 5.5 x 16"}, out=tuple(-V(q["n"])))
    n = u(q["n"])
    p = clip(f"acl{n0}_{k}", k[:3], q["c"], q["ax"], R, q["e"], n, R + .0016, b, hole=.0083, drop=.0010)
    o = p + n * (.0012 * 2 + .0001)
    lib.ring(f"acl{n0}_{k}_seal", o + n * .0001, o + n * .0010, .0070, .0028, seg=28, mat="rubber", asm=b)
    T.bolt(f"acl{n0}_{k}_screw", p, -n, .0080, b, h=.0046, washer=.0072, shank=.0027, L=.0085, wt=.0010)


def on_arch(k, a16, a18):
    """Two clips on one bolt M5 x 16 between the two hoses on the wheel arch [F BaT-162 no. 235]."""
    q = CLAMPS[k]
    n, e, c = u(q["n"]), u(q["e"]), V(q["c"])
    b = Asm(f"ac_clamp_{k}", "Double clamp on the wheel arch", "ancillaries", parent=a16, info={"Bolt": "M5 x 16"}, out=(0, -1, 0))
    w = .0095 + .0016
    clip(f"acl19_{k}", "h16", c, q["ax"], .0095, -e, n, w, b, hole=.0100, mat=GZ)
    p = clip(f"acl20_{k}", "h18", c - e * ARCH, q["ax"], .0085, e, n, w, b, hole=ARCH - .0195 - .0085, drop=.0026, mat=GZ)
    T.bolt(f"acl20_{k}_bolt", p, -n, .0080, b, h=.0035, washer=.0050, shank=.0025, L=.0140, wt=.0010)
    T.nut(f"acl20_{k}_nut", c - e * .0195 + n * (w + .0013), n, .0080, b, h=.0040, bore=.0025)


def on_hinge(sd, h, c, e, hole, R, liner, a, rim=0.0):
    """Clip on the inner side of a lid hinge arm with bolt 20 M5 x 12, spring ring 21 and nut 22 [F BaT-165 no. 252]."""
    s = -1 if sd == "L" else 1
    b = Asm(f"ac_clamp_lid_{sd}", "Refrigerant hose clamp on the lid hinge", "ancillaries", parent=next((x for x in lib.ASSEMBLIES if x.key == "lid_hinge_" + sd), a), info={"Bolt": "M5 x 12"}, out=(0, -s, -.3))
    c, n = V(c), V((0, s, 0))
    P = [V(p) for p in HOSES[h][1]]
    i = min(range(1, len(P) - 1), key=lambda k: (P[k] - c).length)
    assert (P[i] - c).length < .001, (sd, P[i], c)
    t = P[i + 1] - P[i - 1]
    t = u((t.x, 0, t.z))
    e = u(V(e) - t * V(e).dot(t))
    p = clip(f"acl25_{sd}", h, c, t, R, e, n, .4405 - abs(c.y), b, hole=hole, liner=liner, W=.0100 if rim else .0130, tip=.0045 if rim else .0060, rim=rim)
    T.bolt(f"acl25_{sd}_bolt", p - n * .0012, -n, .0080, b, h=.0035, shank=.0025, L=.0110)
    lib.ring(f"acl25_{sd}_spring", p - n * .0012, p, .0044, .0026, seg=26, mat=ZN, asm=b)
    o = c + e * (R + hole)
    T.nut(f"acl25_{sd}_nut", V((o.x, s * .4432, o.z)), n, .0080, b, h=.0040, bore=.0025)


def build():
    h16, L16, s16 = hose("h16", "ac_hose_liquid", "Refrigerant hose, rear to front condenser", ("cond_out", "lid_out"), .0052, {"Length": "5 m", "Bore": "10 mm"}, (0, -1, -.2))
    h18, L18, s18 = hose("h18", "ac_hose_drier", "Refrigerant hose, condenser to drier", ("cond_in", "drier_side"), .0042, {"Bore": "8 mm"}, (-.3, -1, 0))
    h20, L20, s20 = hose("h20", "ac_hose_valve", "Refrigerant hose, drier to expansion valve", ("drier_top", "valve"), .0042, {"Bore": "8 mm"}, (0, -.8, -.6))
    h24, L24, s24 = hose("h24", "ac_hose_pressure", "Refrigerant hose, compressor to condenser", ("lid_in", "discharge"), .0052, {"Bore": "10 mm"}, (-.5, .6, .8))
    h26, L26, s26 = hose("h26", "ac_hose_suction", "Refrigerant hose, evaporator to compressor", ("evaporator", "suction"), .0067, {"Bore": "13 mm"}, (0, 1, -.2))
    TXT = "REFRIGERANT HOSE  5/16  SAE J51"
    for k, x in enumerate((.36, .86, 1.10)):
        letter(f"h18_text{k}", L18, s18, .0085, x, TXT, h18, (0, -1, -.15) if k else (-1, -.2, .6))
    for k, x in enumerate((.22, .62)):
        letter(f"h20_text{k}", L20, s20, .0085, x, TXT, h20, (0, -1, 0) if k == 0 else (0, 0, -1))
    for k in "abcdefg":
        on_floor("L" + k, "h16" + k, .0095, h16, 19)
        if k != "a":
            on_floor("R" + k, "h26" + k, .0115, h26, 28)
    for k in "ab":
        on_floor("F" + k, "h20" + k, .0085, h20, 20)
    on_arch("arF", h16, h18)
    on_arch("arR", h16, h18)
    on_hinge("L", "h16", (2.6290, -.4195, .8245), (-.10, 0, -1), .0100, .0095, 0, h16)
    on_hinge("R", "h24", (2.5770, .4175, .8045), (-.02, 0, -1), .0102, .0095, .0014, h24, rim=.0137)
    # tie-wrap round the hoses in front of the wheel arch [F BaT-162 no. 235]
    X = -.1900
    cut = []
    for L, r in ((L16, .0095), (L18, .0085)):
        i = min(range(1, len(L) - 1), key=lambda k: abs(L[k].x - X) + (9 if L[k].z < .6 or L[k].y > -.5 else 0))
        cut.append((L[i], r, (L[i + 1] - L[i - 1]).normalized()))
    m = (cut[0][0] + cut[1][0]) / 2
    t = cut[0][2] + cut[1][2] * (1 if cut[0][2].dot(cut[1][2]) > 0 else -1)
    tie("ac_hose_tie", m, u(t), (0, -1, 0), [(q, r) for q, r, _ in cut], h16)
    # 813-10/14: rubber sleeves in the floor of the luggage box
    for sd, (x, y), L, R, a in (("L", C.AC_LIQUID, L20, .0085, h20), ("R", C.AC_SUCTION, L26, .0115, h26)):
        b = Asm("ac_sleeve_" + sd, "Rubber sleeve of the refrigerant hose", "ancillaries", parent=a, info={"Material": "Rubber"}, out=(0, 0, 1))
        r0, r1, H = R - .0010, .0225, C.AC_SLEEVE                    # the edge of the hole is turned down by 4 mm
        lib.lathe("ac14_sleeve_" + sd, [(r0, -.0135), (H - .0006, -.0135), (H + .0014, -.0105), (H + .0014, -.0062), (H - .0014, -.0052), (H - .0014, .0009), (r1 - .0012, .0011), (r1, .0028), (r1, .0048),
                                        (r1 - .0014, .0060), (r0 + .0016, .0066), (r0, .0056)], origin=(x, y, .2505), axis=(0, 0, 1), seg=44, closed=True, mat="rubber", asm=b)
        near = [p for p in L if (p - V((x, y, .2505))).length < .0300]
        T.safe_cut(lib.bpy.data.objects["ac14_sleeve_" + sd], [lib.tube("cut_s", [tuple(p) for p in near], R + .0001, seg=26)], keep=.3)
