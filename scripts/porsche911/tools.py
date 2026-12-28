"""Porsche 911 SC (1983, USA): tool bag, jack and what holds them (catalogue 001-00, tool kit 911 721 002 14).

Shapes by the diagram of 001-00 and the open kit of BaT-165 (no. 405); places by three photos of a car with air conditioning in the thread
"Jack Tie Down Strap" (Pelican Parts): the jack lies across, right behind the nose panel, under the latch and the harness, its head on the left beside
the condenser blower, its foot in a sheet bracket on the right; the rolled bag lies under it between the blower and the spare tyre, its rear end on the tank."""
import math
import numpy as np
from mathutils import Matrix, Vector
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from .elec_kit import F, block, rings

V = Vector
BAG = (V((-.5698, -.0935, .4353)), (-1.096, .732, -.682), (.2400, .1120, .0470))       # middle, yaw / pitch / roll, length x width x thickness [free space, measured]
JA, JB = V((-.6425, -.1497, .4970)), V((-.6361, .3803, .4980))                       # axis of the jack: top of its head, underside of its foot [F; L 530 S]


def turned(o, r):
    M = Matrix.Rotation(r[0], 3, "Z") @ Matrix.Rotation(-r[1], 3, "Y") @ Matrix.Rotation(r[2], 3, "X")
    return F(o, M @ V((1, 0, 0)), M @ V((0, 1, 0)))


def bag_frame():
    return turned(BAG[0], BAG[1])


def pose(f, p):
    """Frame of a tool in the bag: p = (u, v, w, turn end for end, quarter turns about its length)."""
    s = -1 if p[3] else 1
    a = p[4] * math.pi / 2
    y0, z0 = f.y * s, f.n
    return F(f(*p[:3]), f.x * s, y0 * math.cos(a) + z0 * math.sin(a))


def hexa(af, n=48, a0=0.0):
    out = []
    for i in range(n):
        a = 2 * math.pi * i / n
        r = af / 2 / math.cos((a - a0 + math.pi / 6) % (math.pi / 3) - math.pi / 6)
        out.append((r * math.cos(a), r * math.sin(a)))
    return out


def circ(r, n=48):
    return [(r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n)) for i in range(n)]


# ---------------------------------------------------------------- the tools, each along the x axis of its own frame
def jaw(af, th, s):
    """Open jaw at the origin, pointing along +x turned by th: outline from the lower to the upper edge of the shank (half width s)."""
    R, h = af * 1.05, af / 2
    al, ph = math.asin(s / R), math.asin(h / R)
    c, d = math.cos(th), math.sin(th)
    rot = lambda x, y: (x * c - y * d, x * d + y * c)                                # noqa: E731
    out = [(R * math.cos(a), R * math.sin(a)) for a in np.linspace(-math.pi + al, th - ph - .16, 16)]
    tip = R * math.cos(ph)
    out += [rot(tip * 1.02, -h * 1.22), rot(tip * 1.02, -h)]
    out += [rot(-.16 * af, -h), rot(-.40 * af, -h * .52), rot(-.40 * af, h * .52), rot(-.16 * af, h)]
    out += [rot(tip * 1.02, h), rot(tip * 1.02, h * 1.22)]
    return out + [(R * math.cos(a), R * math.sin(a)) for a in np.linspace(th + ph + .16, math.pi - al, 16)]


def spanner(f, a, k, af1, af2, L, t, s):
    th = math.radians(15)
    x1, x2 = L / 2 - af1 * 1.05, -L / 2 + af2 * 1.05
    P = [(x + x1, y) for x, y in jaw(af1, th, s)] + [(-x + x2, -y) for x, y in jaw(af2, th, s)]
    f.pl(k, P, -t / 2, t / 2, mat="chrome", asm=a, bevel=.0005)
    # raised web of the shank with the sizes on it
    f.pl(k + "_web", lib.fillet2d(lib.rect2d(x2 + af2 * 1.35, x1 - af1 * 1.35, -s * .62, s * .62), s * .5, 4), -t / 2 - .0004, t / 2 + .0004, mat="chrome", asm=a, bevel=.0002)


def socket(f, a, k, p, d, up, af, ro, L, neck, mat="chrome", deep=.75):
    """Hexagon socket: p - where the bar enters, d - to its open end."""
    d = V(d).normalized()
    g = F(p, V(up), d.cross(V(up)), d)
    S = [(circ(neck), 0), (circ(neck), L * .12), (circ(ro), L * .42), (circ(ro), L - .0008), (circ(ro - .0008), L), (hexa(af + .0014), L), (hexa(af), L - .0010), (hexa(af), L * (1 - deep)), (hexa(af * .3), L * (1 - deep) - .0020)]
    rings(k, g, S, mat=mat, asm=a, smooth=35)


def rim_wrench(f, a, k):
    L, W, r, q = .2140, .0800, .0068, .0165                                          # [F no. 405, S; scale +-15 %]
    P = [V(p) for p in ((-L / 2, 0, 0), (L / 2 - .0130, 0, 0), (L / 2 - .0130, W - .0320, 0))]
    P = [p - V((0, W / 2 - .0070, 0)) for p in P]
    lib.tube(k + "_bar", [f(*p) for p in P], r, seg=28, fillet=q, fillet_n=10, mat="chrome", asm=a, bevel=.0008)
    socket(f, a, k + "_socket", f(*(P[2] - V((0, .0040, 0)))), f.y, f.n, .0190, .0129, .0340, .0070)


def box_tool(f, a, k):
    """999 571 046 02, SW 24: thick tube with a bent, widened hexagon."""
    L, W = .1500, .0560
    P = [V((-L / 2, -W / 2 + .0085, 0)), V((L / 2 - .0165, -W / 2 + .0085, 0)), V((L / 2 - .0165, W / 2 - .0240, 0))]
    lib.tube(k + "_bar", [f(*p) for p in P], .0083, seg=32, fillet=.0170, fillet_n=10, mat="chrome", asm=a, bevel=.0008)
    socket(f, a, k + "_socket", f(*(P[2] - V((0, .0040, 0)))), f.y, f.n, .0240, .0163, .0280, .0085, deep=.6)


def pulley_tool(f, a, k):
    """999 571 047 02: flat bar with a curved hook and a pin, holds the fan pulley [S, F]."""
    c, R, w = (.0330, -.0200), .0300, .0070
    q = np.radians(np.linspace(97, -38, 26))
    # bar, swelling to the root of the hook, then the hook round the pulley
    O_ = [(c[0] + (R + w * (1 - .35 * i / 25)) * math.cos(t), c[1] + (R + w * (1 - .35 * i / 25)) * math.sin(t)) for i, t in enumerate(q)]
    I_ = [(c[0] + (R - w * (1 - .35 * i / 25)) * math.cos(t), c[1] + (R - w * (1 - .35 * i / 25)) * math.sin(t)) for i, t in enumerate(q)]
    P = [(-.0750, -.0110), (-.0100, -.0110), (.0080, -.0020)] + I_[4:] + O_[::-1] + [(.0100, .0150), (-.0080, .0110), (-.0750, .0110)]
    f.pl(k + "_bar", P, -.0020, .0020, holes=[(-.0680, .0005, .0030)], mat="zinc", asm=a, bevel=.0004)
    t = q[-2]
    p = f(c[0] + R * math.cos(t), c[1] + R * math.sin(t), 0)
    lib.cyl(k + "_pin", p - f.n * .0018, p + f.n * .0095, .0034, seg=24, edge=.0006, mat="zinc", asm=a)


def pliers(f, a, k):
    """999 107 004 02: universal pliers, 180 mm, pressed ribs on the handles [S, F]."""
    H = [(.0420, -.0095), (.0560, -.0125), (.0640, -.0110), (.0880, -.0058), (.0900, -.0040), (.0900, -.0004), (.0420, -.0004)]
    for i, s in enumerate((1, -1)):
        f.pl(f"{k}_jaw{i}", [(x, -s * y) for x, y in H][::s], -.0048, .0048, mat="chrome", asm=a, bevel=.0008)
        P = [(.0440, s * .0050), (.0300, -s * .0040), (.0140, -s * .0125), (-.0100, -s * .0185), (-.0400, -s * .0195), (-.0700, -s * .0165), (-.0890, -s * .0140)]
        L = [V(p) for p in T.smooth_path([(u, v, 0) for u, v in P], 6)]
        S = []
        for j, p in enumerate(L):
            d = (L[min(j + 1, len(L) - 1)] - L[max(j - 1, 0)]).normalized()
            n = V((-d.y, d.x, 0))
            m = j / (len(L) - 1)
            hw = float(np.interp(m, [0, .2, .5, .95, 1], [.0060, .0062, .0052, .0046, .0036]))
            ht = float(np.interp(m, [0, .25, .5, 1], [.0022, .0024, .0046, .0042]))
            z = float(np.interp(m, [0, .3, .5], [s * .0025, s * .0025, 0]))
            S.append([f(*(p + n * hw * x + V((0, 0, z + ht * y)))) for x, y in T.rounded(1, 1, 3.2, 20)])
        lib.loft(f"{k}_handle{i}", S, mat="chrome", asm=a, smooth=40, bevel=0)
        for j in range(7):                                                             # ribs of the grip
            x = -.0220 - .0055 * j
            y = -s * float(np.interp(-x, [.01, .04, .07], [.0185, .0195, .0165]))
            for z in (-1, 1):
                lib.cyl(f"{k}_rib{i}_{j}_{z}", f(x, y - .0038, z * .0043), f(x, y + .0038, z * .0043), .0009, seg=8, mat="chrome", asm=a)
    lib.cyl(k + "_rivet", f(.0370, 0, -.0062), f(.0370, 0, .0062), .0066, seg=32, edge=.0008, mat="chrome", asm=a)


def plug_wrench(f, a, k):
    """477 012 203 A: hexagon tube, spring joint, lower tube with the slotted foot [F no. 405]."""
    ax = f.x
    g = F(f(-.0605, 0, 0), f.y, f.n, ax)
    rings(k + "_hex", g, [(hexa(.0206), .1000), (hexa(.0206), .1206), (hexa(.0212), .1210), (hexa(.0236), .1210), (hexa(.0240), .1204), (hexa(.0240), .0990), (circ(.0126), .0960), (circ(.0126), .0560), (circ(.0118), .0550), (circ(.0050), .0550), (circ(.0050), .0600), (circ(.0112), .0600), (circ(.0112), .0980)],
          mat="chrome", asm=a, smooth=35)
    lib.spring(k + "_spring", g(0, 0, .0270), .0102, .0013, .0285, turns=6, seg=8, axis=ax, mat="chrome", asm=a)
    lib.lathe(k + "_foot", [(.0070, 0), (.0115, 0), (.0122, .0008), (.0122, .0040), (.0112, .0050), (.0086, .0056), (.0086, .0275), (.0070, .0275)], origin=g(0, 0), axis=ax, seg=40, closed=True, mat="chrome", asm=a)


def screwdriver(L, r, hl, hr, kind="flat"):
    def build(f, a, k):
        x = -L / 2
        prof = [(0, 0), (hr * .80, .0004), (hr * .96, .0040), (hr, .0100), (hr * .92, hl * .45), (hr, hl * .74), (hr * .78, hl - .0060), (hr * .62, hl), (0, hl)]
        lib.lathe(k + "_grip", prof, origin=f(x, 0, 0), axis=f.x, seg=36, mat="plastic_black", asm=a)
        for i in range(6):
            q = math.radians(60 * i)
            lib.cyl(f"{k}_flute{i}", f(x + .0120, hr * .93 * math.cos(q), hr * .93 * math.sin(q)), f(x + hl * .70, hr * .93 * math.cos(q), hr * .93 * math.sin(q)), .0014, seg=10, edge=.0005, mat="plastic_black", asm=a)
        g = F(f(x + hl - .0030, 0, 0), f.y, f.n, f.x)
        m = L - hl + .0030
        rings(k + "_blade", g, [(circ(r, 24), 0), (circ(r, 24), m - .0130), ([(u * 1.25, v * .55) for u, v in circ(r, 24)], m - .0060), ([(u * 1.25, v * .18) for u, v in circ(r, 24)], m)], mat="chrome", asm=a, smooth=40)
    return build


def angular(L, W, r):
    """Bent screwdriver: a flat blade at one end, a cross at the other."""
    def build(f, a, k):
        P = [V((-L / 2, -W / 2 + r, 0)), V((L / 2 - r, -W / 2 + r, 0)), V((L / 2 - r, W / 2, 0))]
        lib.tube(k + "_bar", [f(*p) for p in (P[0] + V((.0100, 0, 0)), P[1], P[2] - V((0, .0070, 0)))], r, seg=20, fillet=.0085, fillet_n=8, mat="chrome", asm=a, bevel=0)
        g = F(f(*(P[0] + V((.0102, 0, 0)))), f.y, f.n, -f.x)
        rings(k + "_flat", g, [(circ(r, 24), 0), ([(u * 1.10, v * .30) for u, v in circ(r, 24)], .0080), ([(u * 1.05, v * .16) for u, v in circ(r, 24)], .0102)], mat="chrome", asm=a, smooth=40)
        g = F(f(*(P[2] - V((0, .0072, 0)))), f.x, f.n, f.y)
        cr = [(r * (.42 + .58 * abs(math.cos(2 * t)) ** 2.5) * math.cos(t), r * (.42 + .58 * abs(math.cos(2 * t)) ** 2.5) * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 48, endpoint=False)]
        rings(k + "_cross", g, [(circ(r), 0), (cr, .0020), ([(u * .45, v * .45) for u, v in cr], .0072)], mat="chrome", asm=a, smooth=40)
    return build


def rod(f, a, k):
    """911 721 235 00: extension for the spark plug wrench, square at its end."""
    L = .1900
    lib.cyl(k + "_bar", f(-L / 2, 0, 0), f(L / 2 - .0140, 0, 0), .0055, seg=28, edge=.0008, mat="chrome", asm=a)
    g = F(f(L / 2 - .0145, 0, 0), f.y, f.n, f.x)
    block(k + "_square", g, lib.rect2d(-.0036, .0036, -.0036, .0036, .0006, 2), 0, .0145, r=.0006, mat="chrome", asm=a)
    lib.cyl(k + "_cross", f(-L / 2 + .0120, -.0085, 0), f(-L / 2 + .0120, .0085, 0), .0022, seg=16, edge=.0004, mat="chrome", asm=a)


def tow_lug(f, a, k):
    """996 721 151 00: long eye with a spring on its shank [S]."""
    x, h, R, r = .0720, .0170, .0142, .0040
    E = [(V((x + math.copysign(h, math.cos(t)) + R * math.cos(t), R * math.sin(t), 0)), V((math.cos(t), math.sin(t), 0))) for t in np.linspace(.03, 2 * math.pi + .03, 48, endpoint=False)]
    S = [[f(*(c + m * r * math.cos(q) + V((0, 0, r * math.sin(q))))) for q in np.linspace(0, 2 * math.pi, 16, endpoint=False)] for c, m in E]
    lib.loft(k + "_eye", S + [S[0]], cap=False, mat="zinc", asm=a, smooth=60, bevel=0)
    lib.cyl(k + "_shank", f(-.1070, 0, 0), f(.0420, 0, 0), .0060, seg=28, edge=.0010, mat="zinc", asm=a)
    T.thread(k + "_thread", f(-.1060, 0, 0), f(-.0760, 0, 0), .0066, a, mat="zinc", pitch=.0017)
    lib.lathe(k + "_collar", [(0, 0), (.0100, 0), (.0104, .0006), (.0104, .0026), (.0096, .0032), (0, .0032)], origin=f(-.0290, 0, 0), axis=f.x, seg=32, mat="zinc", asm=a)
    lib.spring(k + "_spring", f(-.0256, 0, 0), .0086, .0011, .0640, turns=9, seg=8, axis=f.x, mat="zinc", asm=a)


def belt(f, a, k):
    """999 192 176 50: V-belt 9.5 x 710, the spare for the alternator, laid in three turns."""
    n, L = 3, .7100
    d = .0480
    s = (L / n - math.pi * d) / 2
    C = []
    N = 240
    per = 2 * s + math.pi * d
    for i in range(N):
        q = i / N * n * per
        t, tq = q % per, int(q // per)
        if t < s:
            p, m = (t - s / 2, -d / 2), (0, -1)
        elif t < s + math.pi * d / 2:
            w = (t - s) / (d / 2)
            p, m = (s / 2 + d / 2 * math.sin(w), -d / 2 * math.cos(w)), (math.sin(w), -math.cos(w))
        elif t < 2 * s + math.pi * d / 2:
            p, m = (s / 2 - (t - s - math.pi * d / 2), d / 2), (0, 1)
        else:
            w = (t - 2 * s - math.pi * d / 2) / (d / 2)
            p, m = (-s / 2 - d / 2 * math.sin(w), d / 2 * math.cos(w)), (-math.sin(w), math.cos(w))
        # climbs by one belt width a turn; the last turn crosses back over the others on the outside
        u = i / N * n
        z, out = min(u, n - 1) * .0102, 0.0
        if u > n - 1:
            b = u - (n - 1)
            e = min(max((b - .15) / .70, 0), 1)
            z = (n - 1) * .0102 * (1 - e * e * (3 - 2 * e))
            out = .0092 * math.sin(math.pi * min(max((b - .02) / .96, 0), 1)) ** .6
        C.append((V((p[0] + m[0] * out, p[1] + m[1] * out, z - .0102)), V((m[0], m[1], 0))))
    Q = [(.0000, -.0047), (.0000, .0047), (-.0062, .0029), (-.0074, .0024), (-.0074, -.0024), (-.0062, -.0029)]           # wide side outside
    S = [[f(*(c + m * x + V((0, 0, z)))) for x, z in Q] for c, m in C]
    lib.loft(k + "_belt", S + [S[0]], cap=False, mat="rubber", asm=a, smooth=35, bevel=0)


# key, name, info, shape; sizes of the small tools are estimates from photo no. 405 (+-15 %), the openings of the spanners are printed in the catalogue
TOOLS = (
    ("tool_rim_wrench", "Wheel nut wrench", {"Size": "SW 19"}, rim_wrench),
    ("tool_sw24", "Socket wrench, fan pulley nut", {"Size": "SW 24"}, box_tool),
    ("tool_pliers", "Universal pliers", {"Length": "180 mm"}, pliers),
    ("tool_plug_wrench", "Spark plug wrench", {"Joint": "Spring"}, plug_wrench),
    ("tool_belt", "Spare V-belt", {"Size": "9.5 x 710 mm"}, belt),
    ("tool_tow_lug", "Towing lug", {"Fixed with": "Thread"}, tow_lug),
    ("tool_pulley_holder", "Fan pulley holder", {"Holds": "Fan pulley"}, pulley_tool),
    ("tool_spanner_17", "Double open-end spanner", {"Size": "17 x 19"}, lambda f, a, k: spanner(f, a, k, .0190, .0170, .1960, .0052, .0082)),
    ("tool_spanner_14", "Double open-end spanner", {"Size": "14 x 15"}, lambda f, a, k: spanner(f, a, k, .0150, .0140, .1650, .0046, .0070)),
    ("tool_spanner_12", "Double open-end spanner", {"Size": "12 x 13"}, lambda f, a, k: spanner(f, a, k, .0130, .0120, .1480, .0042, .0062)),
    ("tool_spanner_10", "Double open-end spanner", {"Size": "10 x 11"}, lambda f, a, k: spanner(f, a, k, .0110, .0100, .1300, .0038, .0055)),
    ("tool_spanner_8", "Double open-end spanner", {"Size": "8 x 9"}, lambda f, a, k: spanner(f, a, k, .0090, .0080, .1130, .0034, .0047)),
    ("tool_rod", "Extension rod", {"For": "Spark plug wrench"}, rod),
    ("tool_driver_1", "Screwdriver", {"Blade": "Flat"}, screwdriver(.1700, .0032, .0700, .0088)),
    ("tool_driver_2", "Screwdriver, small", {"Blade": "Flat"}, screwdriver(.1200, .0022, .0540, .0068)),
    ("tool_angular_1", "Angular screwdriver", {"Blades": "Flat and cross"}, angular(.1150, .0360, .0036)),
    ("tool_angular_2", "Angular screwdriver, small", {"Blades": "Flat and cross"}, angular(.0900, .0290, .0028)),
)
# places in the rolled bag, found by packing the shapes (2 mm grid) so that nothing runs through anything; the belt and the lug do not fit in: they lie under the jack [E]
POSE = {
    "tool_rim_wrench": (0.0026, 0.01, -0.0061, 1, 0),
    "tool_sw24": (0.0347, -0.0232, -0.0047, 0, 0),
    "tool_pliers": (0.0192, 0.0237, 0.0072, 0, 2),
    "tool_plug_wrench": (0.0155, -0.0204, -0.0071, 1, 2),
    "tool_spanner_17": (0.0112, -0.0171, 0.016, 1, 0),
    "tool_driver_1": (0.024, 0.0258, -0.0095, 1, 1),
    "tool_pulley_holder": (-0.0415, -0.0321, 0.009, 1, 0),
    "tool_angular_1": (-0.0522, 0.0334, 0.0046, 1, 2),
    "tool_spanner_12": (-0.0356, 0.0286, 0.0135, 1, 0),
    "tool_rod": (0.014, 0.0105, -0.0125, 0, 3),
    "tool_spanner_14": (-0.0144, -0.0133, 0.0097, 1, 2),
    "tool_spanner_10": (0.0201, 0.0086, 0.0173, 1, 0),
    "tool_spanner_8": (-0.0444, 0.0325, -0.0149, 1, 0),
    "tool_angular_2": (0.064, 0.0198, -0.0022, 1, 2),
    "tool_driver_2": (0.011, -0.0021, -0.0013, 1, 3),
}
BESIDE = {"tool_belt": F((-.6630, .2140, .3691), (0, 1, 0), (0, 0, 1)), "tool_tow_lug": F((-.6400, .2160, .3330), (0, 1, 0), (-1, 0, 0))}


def bag():
    f = bag_frame()
    L, W, H = BAG[2]
    a = Asm("tool_bag", "Tool bag", "ancillaries", info={"Tools": str(len(POSE))}, out=(0, -.2, 1))
    sec = lambda x, k, d=0.0: [f(x, u, w) for u, w in T.rounded((W / 2) * k - d, (H / 2) * k - d, 3.2, 64)]                  # noqa: E731
    lip = .0085
    S = [sec(-L / 2 + lip, .90, .0030), sec(-L / 2 + .0008, .93, .0022), sec(-L / 2, .94, .0010), sec(-L / 2 + .0008, .955), sec(-L / 2 + .0110, .975), sec(-L * .30, 1), sec(0, .990), sec(L * .30, 1),
         sec(L / 2 - .0110, .975), sec(L / 2 - .0008, .955), sec(L / 2, .94, .0010), sec(L / 2 - .0008, .93, .0022), sec(L / 2 - lip, .90, .0030)]
    lib.loft("tool_bag_roll", S, mat="leather", asm=a, smooth=50, bevel=0)
    # layers of the roll at both ends: teal cloth between the leatherette
    for e in (-1, 1):
        for i, (k, m) in enumerate(((.80, "leather"), (.64, "cloth_teal"), (.48, "leather"), (.32, "cloth_teal"))):
            x = e * (L / 2 - lip)
            P = T.rounded(W / 2 * k, H / 2 * k, 3.0, 64)
            Q = T.rounded(W / 2 * k - .0026, H / 2 * k - .0026, 3.0, 64)
            rings(f"tool_bag_layer{(e + 1) // 2}_{i}", F(f(x, 0, 0), f.y, f.n, f.x), [(P, -e * (.0012 - .0003 * i)), (P, e * (.0050 - .0008 * i)), (Q, e * (.0050 - .0008 * i)), (Q, -e * (.0012 - .0003 * i))], mat=m, asm=a, smooth=40)
    # free edge of the flap: bound with leatherette, one row of stitches, three snaps
    R = T.rounded(W / 2, H / 2, 3.2, 256)
    R = R[int(np.argmin([(u + .012) ** 2 + (w - H / 2) ** 2 for u, w in R])):] + R[:int(np.argmin([(u + .012) ** 2 + (w - H / 2) ** 2 for u, w in R]))]
    s = [0.0]
    for p, q in zip(R[:-1], R[1:]):
        s.append(s[-1] + math.hypot(q[0] - p[0], q[1] - p[1]))
    at = lambda d, h: _off(R, s, d, h)                                                   # noqa: E731
    G = []
    for x in np.linspace(-L / 2 + .0060, L / 2 - .0060, 30):
        k = 1 if abs(x) < L * .30 else 1 - .025 * (abs(x) - L * .30) / (L * .20)
        G.append([f(x, *(np.array(at(d, h)) * k)) for d, h in ((0, -.0004), (0, .0012), (.0008, .0021), (.0060, .0024), (.0112, .0021), (.0120, .0014), (.0300, .0012), (.0310, -.0004))])
    lib.loft("tool_bag_edge", G, mat="leather", asm=a, smooth=40, bevel=0)
    from .soft import stitches
    P = [f(x, *at(.0095, .0023)) for x in np.linspace(-L / 2 + .0140, L / 2 - .0140, 60)]
    stitches("tool_bag_stitch", P, [f.n] * len(P), a, mat="stitch")
    for i, x in enumerate((-L * .34, 0, L * .34)):
        p, q = V(f(x, *at(.0200, .0012))), V(f(x, *at(.0200, .0112)))
        lib.lathe(f"tool_bag_snap{i}", [(0, -.0004), (.0062, -.0004), (.0064, .0004), (.0056, .0012), (.0036, .0014), (.0030, .0008), (0, .0008)], origin=p, axis=(q - p), seg=32, mat="chrome", asm=a)
    return a


def _off(R, s, d, h):
    i = int(np.searchsorted(s, d)) or 1
    t = (d - s[i - 1]) / (s[i] - s[i - 1])
    p, q = np.array(R[i - 1]), np.array(R[i])
    g = (q - p) / np.linalg.norm(q - p)
    n = np.array([-g[1], g[0]])
    c = p + (q - p) * t
    return tuple(c + (n if n @ c > 0 else -n) * h)


def tools(parent):
    f = bag_frame()
    for i, (k, nm, info, fn) in enumerate(TOOLS):
        if k in BESIDE:
            fn(BESIDE[k], Asm(k, nm, "ancillaries", info=info, out=(.3, 0, 1)), k)
            continue
        d = f.n * (.6 + .1 * (i % 3)) + f.y * ((i % 5) - 2) * .3
        fn(pose(f, POSE[k]), Asm(k, nm, "ancillaries", parent=parent, info=info, out=tuple(d)), k)


# ---------------------------------------------------------------- jack
def jack():
    """2: column of channel section, spindle, carriage with its folding arm, ratchet head with the folding crank [S, F Pelican].
    It lies with its open side down, the arm folded under the column [E: the photos show only the closed side]."""
    a = Asm("jack", "Jack", "ancillaries", info={"Height": "530 mm", "Drive": "Folding crank"}, out=(0, 0, 1))
    ax = (JB - JA).normalized()
    ex = V((1, 0, 0)) - ax * ax.x                                                          # rearward
    ez = ex.cross(ax)                                                                      # up
    if ez.z < 0:
        ez = -ez
    f = F(JA, ex, ez, ax)                                                                  # w runs from the head to the foot
    B, L = "black_paint", .5300
    # channel 36 wide, 31 deep, 2.5 mm sheet, lips turned in; open below
    O = [(-.0100, -.0155), (-.0180, -.0155), (-.0180, .0130), (-.0155, .0155), (.0155, .0155), (.0180, .0130), (.0180, -.0155), (.0100, -.0155), (.0100, -.0130), (.0155, -.0130), (.0155, .0120), (.0145, .0130), (-.0145, .0130), (-.0155, .0120), (-.0155, -.0130), (-.0100, -.0130)]
    f.pl("jack_column", O, .0230, L - .0030, mat=B, asm=a, bevel=.0004)
    # foot plate with two rivets of the column's tabs
    f.move(0, 0, L).pl("jack_foot", lib.fillet2d(lib.rect2d(-.0305, .0305, -.0305, .0305), .0030, 4), -.0035, 0, mat=B, asm=a, bevel=.0005)
    # spindle in its two bearings
    lib.cyl("jack_spindle_core", f(0, 0, .0180), f(0, 0, L - .0040), .0058, seg=24, mat="steel_dark", asm=a)
    T.thread("jack_spindle", f(0, 0, .0300), f(0, 0, L - .0200), .0070, a, mat="steel_dark", pitch=.0040)
    lib.cyl("jack_bearing", f(0, 0, L - .0180), f(0, 0, L - .0034), .0105, seg=32, edge=.0008, mat="steel_dark", asm=a)
    # ratchet head
    lib.lathe("jack_head", [(0, -.0010), (.0100, -.0010), (.0106, 0), (.0110, .0020), (.0225, .0026), (.0262, .0040), (.0280, .0070), (.0280, .0205), (.0268, .0225), (.0190, .0232), (0, .0232)], origin=f(0, 0), axis=ax, seg=64, mat="zinc", asm=a)
    lib.lathe("jack_head_nut", [(0, -.0052), (.0050, -.0052), (.0060, -.0042), (.0060, -.0004), (0, -.0004)], origin=f(0, 0), axis=ax, seg=32, mat="steel_dark", asm=a)
    # folded crank: joint on the edge of the head, arm along the rear of the column, grip square to it
    g = F(f(.0225, .0040, .0135), ax, ez, ex)                                             # u along the column, w rearward
    c = Asm("jack_crank", "Jack crank", "ancillaries", parent=a, info={"Position": "Folded"}, out=(1, 0, .2))
    P = [*lib.arc2d(0, 0, .0105, math.radians(90), math.radians(270), 14), (.1480, -.0060), *lib.arc2d(.1510, 0, .0075, math.radians(-80), math.radians(80), 10), (.1480, .0060)]
    g.pl("jack_crank_arm", P, .0060, .0108, holes=[(.1510, 0, .0030)], mat=B, asm=c, bevel=.0008)
    lib.lathe("jack_crank_cap", [(0, .0040), (.0118, .0040), (.0130, .0050), (.0130, .0118), (.0118, .0130), (0, .0130)], origin=g(0, 0), axis=g.n, seg=40, mat="cap_green", asm=c)
    g.move(0, 0, .0131).pl("jack_crank_slot", lib.fillet2d(lib.rect2d(-.0080, .0080, -.0012, .0012), .0010, 3), -.0002, .0003, mat=B, asm=c, bevel=0)
    lib.cyl("jack_crank_pin", g(.1510, 0, .0055), g(.1510, 0, .0200), .0029, seg=20, mat="steel_dark", asm=c)
    lib.lathe("jack_crank_grip", [(0, .0115), (.0058, .0115), (.0066, .0125), (.0070, .0300), (.0066, .0600), (.0058, .0640), (0, .0645)], origin=g(.1510, 0), axis=g.n, seg=32, mat="plastic_black", asm=c)
    # carriage and arm, folded towards the foot
    y0 = .2450
    block("jack_carriage", f.move(0, 0, y0), lib.rect2d(-.0142, .0142, -.0120, .0116, .0020, 3), 0, .0360, r=.0012, foot=.0012, mat="steel_dark", asm=a)
    q = f.move(0, -.0205, y0 + .0180)
    for s in (-1, 1):
        T.pl(f"jack_carriage_ear{(s + 1) // 2}", [(-.0120, .0095), (.0120, .0095), (.0100, -.0070), (0, -.0110), (-.0100, -.0070)], q(s * .0083, 0, 0), ax, ez, -.0013, .0013, mat="steel_dark", asm=a, bevel=.0003)
    b = Asm("jack_arm", "Jack lifting arm", "ancillaries", parent=a, info={"Fits": "Jack socket of the sill"}, out=(0, -.3, -1))
    m = F(q(0, -.0010, 0), ax, ez, ax.cross(ez))
    A = [(-.0070, -.0080), (.0800, -.0085), (.1720, -.0085), (.1900, .0070), (.0800, .0070), (-.0040, .0050), (-.0090, 0)]
    m.pl("jack_arm_tube", A, -.0066, .0066, holes=[lib.fillet2d(lib.rect2d(.1420, .1660, -.0040, .0030), .0030, 4)], mat=B, asm=b, bevel=.0010)
    m.pl("jack_arm_sleeve", [(.0100, -.0100), (.0780, -.0100), (.0840, -.0040), (.0840, .0084), (.0100, .0084)], -.0082, .0082, mat=B, asm=b, bevel=.0010)
    lib.cyl("jack_arm_pin", q(-.0112, 0, 0), q(.0112, 0, 0), .0034, seg=20, edge=.0006, mat="zinc", asm=b)
    # 4: felt strip between column and bracket, glued to the closed side near the head
    k = Asm("jack_felt", "Jack felt strip", "ancillaries", parent=a, info={"Size": "77 x 25 mm"}, out=(0, 0, 1))
    f.pl("jack_felt_strip", lib.rect2d(-.0125, .0125, .0156, .0176), .0920, .1690, mat="felt_grey", asm=k, bevel=.0002)
    strap(f, ax, ez)
    # 5: rubber wedge in the foot bracket, keeps the foot from rattling
    w = Asm("jack_wedge", "Jack clamping piece", "ancillaries", parent=a, info={"Material": "Rubber"}, out=(0, .3, 1))
    d = f.move(0, 0, L)
    T.pl("jack_wedge_body", [(-.0290, .0002), (.0290, .0002), (.0290, .0030), (.0200, .0062), (-.0290, .0062)], d(0, -.0250, 0), ex, ax, 0, .0400, n=ez, mat="rubber", asm=w, bevel=.0008)
    return a


def strap(f, ax, ez):
    """3: ribbed rubber band with a wire loop at each end, round the column beside the head, hooked to the tab of the nose panel."""
    a = Asm("jack_strap", "Jack rubber strap", "ancillaries", info={"Ends": "Wire loops"}, out=(.4, 0, 1))
    y = .0640
    t = .0032
    P = [(-.0205, -.0490), (-.0203, -.0180), (-.0201, .0100), (-.0165, .0168), (-.0100, .0180), (0, .0180), (.0120, .0184), (.0280, .0176), (.0343, .0120), (.0343, -.0060), (.0280, -.0200), (.0060, -.0380), (-.0050, -.0480)]
    L = [V(p) for p in T.smooth_path([(u, v, 0) for u, v in P], 6)]
    S = []
    for i, p in enumerate(L):
        d = (L[min(i + 1, len(L) - 1)] - L[max(i - 1, 0)]).normalized()
        n = V((-d.y, d.x, 0))
        S.append([f(p.x + n.x * h, p.y + n.y * h, y + w) for w, h in ((-.0110, 0), (-.0110, t), (-.0070, t), (-.0055, t + .0010), (-.0040, t), (-.0015, t), (0, t + .0010), (.0015, t), (.0040, t), (.0055, t + .0010), (.0070, t), (.0110, t), (.0110, 0))])
    lib.loft("jack_strap_band", S, mat="rubber", asm=a, smooth=35, bevel=0)
    for i, (p, d) in enumerate(((L[0], (L[0] - L[1]).normalized()), (L[-1], (L[-1] - L[-2]).normalized()))):
        n = V((-d.y, d.x, 0)) * (1 if i else -1) * t / 2
        m = p + n
        W = [(-.0080, -.0060), (-.0080, .0050), (-.0030, .0150), (.0030, .0150), (.0080, .0050), (.0080, -.0060)]
        lib.tube(f"jack_strap_loop{i}", [f(m.x + d.x * h, m.y + d.y * h, y + w) for w, h in W], .0011, seg=10, fillet=.0025, mat="zinc", asm=a, bevel=0)


def build():
    b = bag()
    tools(b)
    jack()
