"""Porsche 911 SC (1983, USA): trim of the front luggage compartment (catalogue 807-00/1-4, 29-32).

The carpet is a height field: it lies on what stands below it (spare wheel, shelf, brake unit, steering cover), hangs softly in between and climbs
the board behind the box lid. Outlines by the picture of 807-00, places by the photos of BaT-165 (nos 235-242) and BaT-162 (no. 162, carpet out).
"""
import math
import os
import re
import numpy as np
import bpy
from carkit import lib
from carkit.lib import Asm
from . import bootfloor as B
from . import fit
from . import kit as T
from . import surface as S
from .cowl import lip
from .panel import Sheet, bead, poly_sdf, region, round_poly

TK = .0050                                                          # needle felt [E]
X_FACE = .3385                                                      # visible face of the carpet on the board
X_LIP = .4240                                                       # end of its outline; the upper edge lies back over the brackets of the board and stops 10 mm before the lip of the cowl [F nos 239, 240]
X_BOARD = .3520                                                     # front face of the board [F BaT-162 nos. 231, 232: .35 ... .36]
TANK = .4620                                                        # lowest carpet over the fuel tank and the battery; the high places of the tank push it up themselves [E]
SIDES = (("L", -1), ("R", 1))
FLOOR = r"^(luggage_floor|luggage_shelf|box_lid|box_side|booster_|bracket_|check_valve|lever_|line8|line9|master_|overflow_|reservoir_hose|reservoir_outlet|socket_|switch_(body|hex|tab)\d|steering_cover|spare_|vacuum_|tank_(upper|filler|vent|clamp|nut)|filler_|sender_|vent_(box|hose|clamp|tee|tie|grommet|pipe)|compressor_|tool_bag|jack_|cb15_|bat_(body|rim|lid|deck|cap|cover|plus|minus|ground))"
WALL = r"^(luggage_floor|mount_|pressure_plate_|shoulder_plug|fuse_(lid|plate))"


def parts(rx):
    """Names of the car's parts, built in this run or lying in the ready body."""
    n = [o.name for o in bpy.data.objects if o.type == "MESH"]
    f = os.environ.get("P911_SHELL")
    if f and "luggage_floor" not in n:
        with bpy.data.libraries.load(f) as (a, _):
            n += list(a.objects)
    return tuple(sorted({q for q in n if re.match(rx, q)}))


def wall(x):
    return np.asarray(B.wall_y(x), float)


def edge(x):
    """Half width of the carpet: a step narrower ahead of the shelf [K picture], wide again behind the ends of the side trims."""
    x = np.asarray(x, float)
    n = wall(np.minimum(x, .280)) - .0200 - .0060 * B.step((-.2200 - x) / .0300)
    return n + (.4780 - n) * B.step((x - .3080) / .0280)


def top(y):
    return .8530 - .0360 * (np.abs(y) / .466) ** 3                  # just below the rail in front of the cowl [F no. 239]


def field():
    """Heights of the carpet over a grid (x, y)."""
    h = .0070
    X, Y = np.arange(-.660, X_FACE + .0101, h), np.arange(-.483, .4831, h)
    A, C = np.meshgrid(X, Y, indexing="ij")
    # what stands in the way, seen from above
    P = np.stack([A, C, np.full_like(A, .620)], -1)
    d = fit.depth(P, (0, 0, 1), .235, parts(FLOOR))
    Z = np.where(d > 5, .20, .620 - d)
    walls = np.abs(C) > wall(A) - .006                              # the side walls belong to the side trims
    Z = np.where(walls & (A < .285), .20, np.where(Z > .80, .20, Z))
    m = np.pad(Z, 1, "edge")
    Z = np.maximum.reduce([m[i:i + Z.shape[0], j:j + Z.shape[1]] for i in range(3) for j in range(3)]) + .0070 + TK
    shelf = np.array([float(B.shelf0(x)) for x in X]) + .0050 + TK
    base = np.where(X < .0100, TANK, np.maximum(shelf, TANK))[:, None]
    # dome over the brake unit, a pressing of its own with an opening for the reservoir [K picture, F nos 235, 239]
    r = ((np.abs(C + .2720) / .1360) ** 4 + (np.minimum(A - .1700, 0) / .1850) ** 4) ** .25
    dome = base + (.7120 - base) * np.sqrt(np.clip(1 - r ** 5, 0, 1))
    Z = np.maximum.reduce([Z, np.broadcast_to(base, Z.shape), np.where(r < 1, dome, 0)])
    # hangs between the high places like felt does, radius about 0.4 m
    q = Z.copy()
    for _ in range(2500):
        p = np.pad(q, 1, "edge")
        q = np.maximum(Z, (p[:-2, 1:-1] + p[2:, 1:-1] + p[1:-1, :-2] + p[1:-1, 2:]) / 4 - 3.0e-5)
    # the pile is soft: no sharp edges, slight waves
    q += .0016 * np.sin(A * 21 + 1.3 * np.sin(C * 17)) * np.sin(C * 15 + 1.1 * np.sin(A * 13)) + .0016
    for _ in range(3):
        p = np.pad(q, 1, "edge")
        q = (p[:-2, 1:-1] + p[2:, 1:-1] + p[1:-1, :-2] + p[1:-1, 2:] + 2 * q) / 6
    return X, Y, q


def button(name, p, n, asm):
    """807-00/4: two-part push button, silver head in a dark collar [F no. 238]."""
    lib.lathe(name + "_collar", [(0, -.0050), (.0062, -.0050), (.0068, 0), (.0094, .0002), (.0098, .0010), (.0090, .0016), (0, .0016)], origin=p, axis=n, seg=36, mat="plastic_grey", asm=asm)
    lib.lathe(name, [(0, .0014), (.0078, .0014), (.0082, .0020), (.0074, .0032), (.0045, .0040), (0, .0043)], origin=p, axis=n, seg=36, mat="alu", asm=asm)


def carpet():
    a = Asm("boot_carpet", "Front luggage compartment carpet", "interior", info={"Opening": "Brake fluid reservoir"}, out=(-.3, 0, 1))
    X, Y, Z = field()
    R = .0420
    i1 = int(np.searchsorted(X, X_FACE - R))
    n1, n2, n3 = 9, 44, 16
    G = np.zeros((i1 + n1 + n2 + n3, len(Y), 3))
    t = np.linspace(0, 1, n1 + 1)[1:] * math.pi / 2
    for j, y in enumerate(Y):
        G[:i1, j] = np.stack([X[:i1], np.full(i1, y), Z[:i1, j]], 1)
        x0, z0 = X[i1 - 1], max(Z[i1 - 1:, j].max() - .012, Z[i1 - 1, j])
        G[i1:i1 + n1, j] = np.stack([x0 + (X_FACE - x0) * np.sin(t), np.full(n1, y), Z[i1 - 1, j] + (z0 - Z[i1 - 1, j]) * np.sin(t) + min(R, .92 * (top(y) - z0)) * (1 - np.cos(t))], 1)
        zb = G[i1 + n1 - 1, j, 2]
        s = np.linspace(0, 1, n2 + 1)[1:]
        zt, xl = top(y) - .0100, float(lip(y)[0]) - .0100
        G[i1 + n1:i1 + n1 + n2, j] = np.stack([np.full(n2, X_FACE), np.full(n2, y), zb + (zt - zb) * s], 1)
        s = np.linspace(0, 1, n3 + 1)[1:]
        L = np.array(T.smooth_path([(X_FACE, 0, zt - .010), (X_FACE, 0, zt), (X_FACE + .0060, 0, zt + .0085), (X_FACE + .0190, 0, zt + .0130), (xl, 0, zt + .0130 + .21 * (xl - X_FACE - .0190))], 6))[:, [0, 2]]
        L = L[np.argmin(np.abs(L[:, 1] - zt)):]
        l = np.r_[0, np.cumsum(np.linalg.norm(np.diff(L, axis=0), axis=1))]
        G[i1 + n1 + n2:, j] = np.stack([np.interp(s * l[-1], l, L[:, 0]), np.full(n3, y), np.interp(s * l[-1], l, L[:, 1])], 1)
    # smooth the way up over the obstacles in the corner
    for _ in range(4):
        g = G[i1 - 6:i1 + n1 + 14]
        g[1:-1, 1:-1, 2] = (g[:-2, 1:-1, 2] + g[2:, 1:-1, 2] + g[1:-1, :-2, 2] + g[1:-1, 2:, 2] + 2 * g[1:-1, 1:-1, 2]) / 6
    out = np.zeros_like(G)
    out[..., 0], out[..., 2] = -.55, .83
    sh = Sheet.patch(G, out)
    # outline: rounded corners in front, on the wall rounded corners above
    xs = np.concatenate([np.linspace(-.6400, -.3000, 8), np.linspace(-.2800, -.1900, 10), np.linspace(-.1500, .2800, 8), np.linspace(.3060, .3370, 9), [.4240]])
    side = [(x, float(edge(x))) for x in xs]
    # on the left the edge steps in beside the lid of the fuse box, whose face stands at y -.373 in front and -.356 at its rear end
    xl = np.unique(np.r_[xs[1:], np.linspace(-.3700, -.3300, 6), np.linspace(.0200, .0600, 6)])
    left = [(x, min(float(edge(x)), .3640 - .0524 * float(np.clip(x + .3000, 0, .3200)) + .1200 * (1 - float(B.step((x + .3700) / .0400)) * float(B.step((.0600 - x) / .0400))))) for x in xl]
    Q = np.array(round_poly([(-.6400, -side[0][1], .050), *[(x, -y, .004) for x, y in left], *[(x, y, .004) for x, y in side[:0:-1]], (-.6400, side[0][1], .050)], .004, 5), float)
    sh = sh.cut(lambda P: poly_sdf(P[:, :2], Q))
    # corners rounded off beside the gas springs
    sh = sh.cut(lambda P: np.where(P[:, 0] > X_FACE + .0040, np.abs(P[:, 1]) - .4780 + .0300 * np.clip((P[:, 0] - X_FACE - .0040) / (X_LIP - X_FACE), 0, 1), -1.0))
    # opening for the reservoir in the dome
    hole = region(round_poly([(.0890, -.3490), (.2110, -.3490), (.2110, -.2210), (.0890, -.2210)], .022, 6), "XY")
    sh = sh.without(lambda P: np.maximum(hole(P), .640 - P[:, 2]))
    sh.solid("bt_carpet", "boot_felt", a, thick=TK, flange=TK, inner="felt")
    # upturned rim all round, low on the board [K picture]
    from .panel import edge_line
    line = edge_line(sh, step=.008, pick=lambda q: len(q) + 0.0)

    def rim(p, n, o):
        h = .0260 - .0205 * float(B.step((p[0] - .300) / .036))
        return [(-.0060, -.0048), (.0010, -.0048), (.0042, -.0030), (.0056, .0004), (.0060, h - .0030), (.0046, h), (.0022, h), (.0008, h - .0030), (.0004, .0022), (-.0010, .0006), (-.0060, .0002)]
    bead("bt_carpet_rim", line, rim, "boot_felt", a, smooth=70)
    # push buttons in the brackets of the board [F nos 239, 240]
    for k, y in enumerate((-.1660, .2520)):
        button(f"bt_button_b{k}", (X_FACE - .0002, y, .8300), (-1, 0, 0), a)
    return sh


def over_cables(g):
    """The felt lies on the harnesses that run across the shelf behind the strut mount: it is lifted where they need it and falls off softly beside them."""
    from .harness_ways import WAYS
    from .harness_kit import hermite
    up = np.zeros(g.shape[:2])
    for k in ("fog", "headwash.D", "window", "sunroof", "mirror", "tunnel.dash"):
        r, P = WAYS[k]
        Q = hermite(P, .003)
        for p in Q[(Q[:, 0] > .095) & (Q[:, 0] < .285) & (Q[:, 2] > .70)]:
            d = np.hypot(g[..., 0] - p[0], g[..., 1] - p[1])
            R = r + .0018 + TK
            need = p[2] + np.sqrt(np.maximum(R * R - d * d, 0)) - g[..., 2]
            up = np.where((d < R) & (g[..., 2] > .735), np.maximum(up, need), up)
    for _ in range(14):
        a = np.pad(up, 1, mode="edge")
        up = np.maximum(up, (a[:-2, 1:-1] + a[2:, 1:-1] + a[1:-1, :-2] + a[1:-1, 2:] + 2 * up) / 6)
    g = g.copy()
    g[..., 2] += np.clip(up, 0, .020)
    print("[felt] left side trim lifted over the harnesses by up to %.1f mm" % (up.max() * 1000))
    return g


def side_trims():
    """2 and 3: from behind the carpet's rim up the wall, over the strut mount and under the gutter of the seal."""
    H = S.row(2, 0, 3, 80)
    names = parts(WALL)
    X = np.linspace(-.6560, .3300, 141)
    hy, hz = np.interp(X, H[:, 0], H[:, 1]), np.interp(X, H[:, 0], H[:, 2])
    rows = []
    for x, y, z in zip(X, hy, hz):
        w = float(wall(min(x, .290))) - .0056
        zb = z - np.interp(x, [-.660, -.42, -.20, -.02, .10, .20, .33], [.062, .062, .098, .078, .080, .078, .084]) - .19 * max(y - .021 - w, 0) + .0040
        A, C = np.array([y - .0240 - .0110 * (1 - float(B.step((.130 - abs(x - .047)) / .060))), z - .0345]), np.array([w, .4300])       # its edge ends just below the fender bolts
        K0 = np.array([w, min(zb, A[1] - .004)])
        r = .022                                                    # rounded shoulder
        u, v = (A - K0) / max(np.linalg.norm(A - K0), 1e-6), np.array([0, -1.0])
        r = min(r, .8 * np.linalg.norm(A - K0))
        a0, a1 = K0 + u * r, K0 + v * r
        q = np.linspace(0, 1, 9)[:, None]
        arc = a0 * (1 - q) ** 2 + 2 * K0 * q * (1 - q) + a1 * q ** 2
        up = A + (a0 - A) * np.linspace(0, 1, 15)[:-1, None]
        dn = a1 + (C - a1) * np.linspace(0, 1, 34)[1:, None]
        L = np.vstack([up, arc, dn])
        rows.append(np.column_stack([np.full(len(L), x), L]))
    G = np.array(rows)
    D = np.zeros_like(G)
    k = np.clip(np.arange(G.shape[1]) - 13, 0, 9) / 9               # over the shoulder the metal is below, further down beside it
    D[..., 1], D[..., 2] = -np.sin(k * math.pi / 2) - .15, np.cos(k * math.pi / 2) + .02
    G = fit.clear(G, D, gap=TK + .0048, reach=.060, names=names, soft=8)
    G[..., 1] += .0012 * np.sin(G[..., 0] * 23) * np.sin((G[..., 2] - .43) * 14) - .0012
    out = np.zeros_like(G)
    out[..., 1], out[..., 2] = -1, .6
    zs = lambda x: float(np.interp(x, H[:, 0], H[:, 2]))            # noqa: E731
    low = [(-.6560, .5440), (-.5980, .5440), (-.5860, .4620), (-.5100, .4600), (-.4700, .4820), (-.3300, .4820), (-.2900, .4600), (-.1700, .4540), (-.1300, .4560), (.0200, .4720), (.1200, .4900), (.2300, .5140), (.2900, .5400), (.3180, .5560)]
    back = [(.3260, .5800, .01), (.3260, .7700, .02), (.2960, .8000, .03), (.2560, .8150, .02), (.2480, .9000, .001)]
    # on the left it ends above the battery, whose outer side reaches behind it, and above the filler pipe, and hose 9 of the tank ventilation passes through a slot from the rear edge; both lie below the carpet [E]
    low_l = [(-.6560, .5520), (-.3500, .5520), (-.3050, .5000), (-.2900, .4600), (-.1700, .4540), (-.1350, .4600), (-.1000, .5300), (.0600, .5400), (.1800, .5560), (.2100, .5900), (.2420, .6480), (.3150, .6560)]
    back_l = [(.3260, .6680, .01), (.3260, .7320, .003), (.2720, .7320, .008), (.2720, .7610, .008), (.3260, .7610, .003), *back[1:]]
    for sd, s in SIDES:
        lo, bk = (low_l, back_l) if s < 0 else (low, back)
        Q = round_poly([(-.6560, lo[0][1], .004), *[(x, z, .010) for x, z in lo[1:]], *bk, (-.6560, .9000, .001)], .01, 6)
        a = Asm("boot_side_" + sd, "Luggage compartment side trim", "interior", info={"Fixed with": "Push buttons"} if s > 0 else {"Opening": "Fuse box"}, out=(-.2, -s, .8))
        g = G * [1, s, 1]
        if s < 0:                                                   # it rides over the cables that cross the strut mount below it [E]
            w = np.clip(np.minimum(G[..., 0] + .1100, .0450 - G[..., 0]) / .0500, 0, 1) * np.clip((17 - np.arange(G.shape[1])) / 6, 0, 1)
            g[..., 2] += .0040 * w * w * (3 - 2 * w)
            g = over_cables(g)
        sh = Sheet.patch(g, out * [1, s, 1]).cut(region(Q, "XZ"))
        if s < 0:                                                   # opening for the lid of the fuse box: front edge and height F BaT-165 nos 235, 405; the lid is 297 long by the catalogue, so it runs back past the edge seen there (-.111)
            f = region(round_poly([(-.3240, .5200), (-.2080, .5200), (-.2000, .5440), (.0260, .5440), (.0260, .6880), (-.3240, .6720)], .006, 5), "XZ")
            sh = sh.without(lambda P: np.maximum(f(P), np.abs(P[:, 1]) - .4300))
        sh.solid("bt_side_" + sd, "boot_felt", a, thick=TK - .0010, flange=TK - .0010, inner="felt")
        for i, x in enumerate((-.5900, -.1750, .1700) if s > 0 else (-.5900,)):       # 6 buttons in all: 3 on the right, 2 on the board, 1 on the left [K count, F nos 237, 238]
            c = np.argmin(np.abs(sh.V[:, 0] - x) * 2 + np.abs(sh.V[:, 2] - (zs(x) - .0345 - np.interp(x, [-.59, -.17, .17], [.012, .020, .020]))))
            button(f"bt_button_{sd}{i}", tuple(sh.V[c] + sh.N[c] * .0004), tuple(sh.N[c]), a)


def board():
    """29: board behind the box lid with its four brackets, 30-32: bolts M6 x 16."""
    a = Asm("boot_board", "Luggage compartment rear board", "interior", info={"Fixed with": "4 bolts M6 x 16"}, out=(-.6, 0, .8))
    # top edge stepped; lower edge above the cover of the steering shaft [the photo's .56 would run through the cover]
    # outline by the photos with the carpet out [F BaT-162 nos. 231, 232]: cut-out 205 wide in front of the wiper motor, step of 65 on the right; its shelf ends at the gas strut
    P = [(.4430, .5960), (.4760, .6400), (.4760, .7270), (.3490, .7280), (.3490, .7930), (.0700, .8085), (.0700, .7680), (-.1350, .7680), (-.1350, .8060), (-.2700, .8040), (-.2620, .7400), (-.2300, .6500), (-.2020, .5960)]
    T.pl("bb_board", round_poly(P, .006, 4), (X_BOARD, 0, 0), (0, 1, 0), (0, 0, 1), 0, .0030, n=(1, 0, 0), mat="board_black", asm=a, bevel=.0006)
    # flap beside the brake unit, bent back [K picture]
    y0 = lambda z: float(np.interp(z, [.65, .74, .804], [-.2295, -.2615, -.2695]))                                   # noqa: E731
    U, Z = np.linspace(0, 1, 12), np.linspace(.6600, .8000, 18)
    G = np.array([[(X_BOARD + .0190 * u ** 2, y0(z) - (.0460 + .010 * (z - .66) / .14) * u, z) for z in Z] for u in U])
    Sheet.patch(G, np.broadcast_to(np.array([-1.0, 0, 0]), G.shape)).solid("bb_flap", "board_black", a, thick=.0024, flange=.0024)
    zt = lambda y: .8430                                                                                            # noqa: E731
    for k, y in enumerate((-.1710, .2570)):
        # upper bracket: one prong stands behind the carpet's button, the other goes back and up to a tab under the lip of the cowl
        x = X_BOARD + .0030
        T.pl(f"bb_top{k}", [(y - .0180, .7300), (y + .0180, .7300), (y + .0180, .8200), (y + .0145, .8200), (y + .0145, zt(y) - .002), (y - .0050, zt(y) - .002), (y - .0050, .8200), (y - .0180, .8200)], (x, 0, 0), (0, 1, 0), (0, 0, 1), 0, .0014, n=(1, 0, 0),
             holes=[(y + .0050, .8300, .0055)], r=.0015, mat="enamel_black", asm=a, bevel=.0003)
        s = [(x + .0014, .7960), (x + .0014, .8120), (x + .0040, .8160), (.3812, .8180), (.3857, .8210), (.3871, .8255), (.3871, .8420)]      # back and up to a tab of the lip [F BaT-162 no. 231]
        L = np.array(T.smooth_path([(p, 0, q) for p, q in s], 5))[:, [0, 2]]
        t = np.gradient(L, axis=0)
        n = np.stack([-t[:, 1], t[:, 0]], 1) / np.linalg.norm(t, axis=1)[:, None]
        lib.loft(f"bb_arm{k}", [[(p[0], v, p[1]) for v in (y - .0180, y + .0180)] + [(p[0] + m[0] * .0014, v, p[1] + m[1] * .0014) for v in (y + .0180, y - .0180)] for p, m in zip(L, n)], mat="enamel_black", asm=a)
        T.bolt(f"bb_bolt{k}", (.3857, y, .8325), (-1, 0, 0), .010, a, h=.0040, washer=.0088, shank=.0030, L=.0120)
        # rivets, two columns of four [K picture]
        for j, z in enumerate((.7600, .7050, .6500)):
            lib.lathe(f"bb_rivet{k}{j}", [(0, -.0016), (.0024, -.0012), (.0036, 0), (0, 0)], origin=(X_BOARD, y + (.0210 if y > 0 else -.0190) * (j > 0), z), axis=(1, 0, 0), seg=18, mat="alu", asm=a)
    for k, y in enumerate((-.1950, .2800)):
        # lower bracket: down behind the board, its foot forward on the shelf
        zf = [float(B.shelf0(q)) + (.0016 if y < 0 else .0068) for q in (.3260, .3480)]     # on the right the shelf has a rib
        x = X_BOARD + .0030
        s = [(x, .6420), (x, .6100), (x, zf[1] + .0060), (x - .0050, zf[1] + .0016), (.3260, zf[0])]
        L = np.array(s)
        t = np.gradient(L, axis=0)
        n = np.stack([-t[:, 1], t[:, 0]], 1) / np.linalg.norm(t, axis=1)[:, None]
        lib.loft(f"bb_foot{k}", [[(p[0], v, p[1]) for v in (y - .0120, y + .0120)] + [(p[0] + m[0] * .0014, v, p[1] + m[1] * .0014) for v in (y + .0120, y - .0120)] for p, m in zip(L, n)], mat="enamel_black", asm=a)
        T.bolt(f"bb_bolt{k + 2}", (.3370, y, sum(zf) / 2 + .0014), (0, 0, 1), .010, a, h=.0040, washer=.0062, shank=.0030, L=.0120)
        lib.lathe(f"bb_rivet_f{k}", [(0, -.0016), (.0024, -.0012), (.0036, 0), (0, 0)], origin=(X_BOARD, y, .6260), axis=(1, 0, 0), seg=18, mat="alu", asm=a)


def melange():
    """Needle felt of dark and light fibres: the colour is speckled, seen from half a metre as grey [F nos 235-242]."""
    from carkit import mats
    nt = mats.get("boot_felt").node_tree
    if "fibres" in nt.nodes:
        return
    bsdf = next(n for n in nt.nodes if n.type == "BSDF_PRINCIPLED")
    tc = next(n for n in nt.nodes if n.type == "TEX_COORD")
    a = nt.nodes.new("ShaderNodeTexNoise")
    a.name = "fibres"
    a.inputs["Scale"].default_value, a.inputs["Detail"].default_value, a.inputs["Roughness"].default_value = 780, 3.0, .75
    r = nt.nodes.new("ShaderNodeValToRGB")
    r.color_ramp.elements[0].position, r.color_ramp.elements[0].color = .36, (.0085, .0085, .0090, 1)
    r.color_ramp.elements[1].position, r.color_ramp.elements[1].color = .70, (.1500, .1475, .1440, 1)
    e = r.color_ramp.elements.new(.52)
    e.color = (.0300, .0300, .0308, 1)
    nt.links.new(tc.outputs["Object"], a.inputs["Vector"])
    nt.links.new(a.outputs["Fac"], r.inputs["Fac"])
    nt.links.new(r.outputs["Color"], bsdf.inputs["Base Color"])


def build():
    melange()
    board()
    side_trims()
    carpet()
