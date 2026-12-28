"""Porsche 911 SC (1983, USA): carpets of the cabin, pedal floor boards, scuff plates (catalogue 807-00/5-28, 807-05/1-5).

The rear pieces follow the floor pan itself (tub.cabin_sheet), the loose front mats lie flat on the ribs of the floor. Outlines by the pictures of 807-00 and
807-05 and the photos of BaT-165 (nos 137, 152, 166, 232).
"""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import bootfloor as B
from . import fit
from . import kit as T
from . import levers
from . import soft as Q
from . import spec as C
from . import tub
from .body import door_line, m_line
from .panel import Sheet, bead, edge_line, oval, region, round_poly, score  # noqa: F401

TK = .0060                                                          # pile and backing [E]
_L = lambda x: np.interp(x, [B.X_WALL, .740, 1.100, 1.560, 1.640], [.2125, .206, .200, .199, .222])                 # noqa: E731
FLOOR = lambda x: _L(x) + .0170 + .0006                             # tops of the ribs                               # noqa: E731
SIDES = (("L", -1), ("R", 1))


def bind(name, sh, asm, r=.0024, mat="carpet_edge", step=.006, pick=None):
    """Bound edge of a carpet."""
    P, N, O = edge_line(sh, step=step, pick=pick)
    return bead(name, (P, N, O), oval(r * .75, TK / 2 + .0009, 12, 0, -TK / 2 + .0002), mat, asm, smooth=70)


def grid(U, W, f, out=(0, 0, 1)):
    A, C = np.meshgrid(np.asarray(U, float), np.asarray(W, float), indexing="ij")
    G = np.stack(f(A, C), -1)
    return Sheet.patch(G, np.broadcast_to(np.asarray(out, float), G.shape))


def calm(sh, name, metal, gap):
    """A sheet moved outwards by more than the radius of a hollow runs through itself there: cells turn over and show as black slits. Their corners are drawn to the middle of their neighbours,
    those on the rim along the rim only; none comes closer to the metal than the gap."""
    from mathutils import Vector
    from mathutils.bvhtree import BVHTree
    tree = BVHTree.FromPolygons(metal.V.tolist(), metal.F)
    V, N, moved = sh.V.copy(), sh.N.copy(), np.zeros(len(sh.V), bool)
    F4 = np.array([[f[0], f[1], f[len(f) // 2], f[-1]] for f in sh.F])
    E, uses = np.unique(np.sort(np.array([(a, b) for f in sh.F for a, b in zip(f, f[1:] + f[:1])]), axis=1), axis=0, return_counts=True)
    rim = np.zeros(len(V), bool)
    rim[E[uses == 1]] = True
    E = E[(uses == 1) | ~rim[E].any(1)], E[(uses > 1) & (rim[E].sum(1) == 1)]
    pull = np.vstack([E[0], E[0][:, ::-1], np.where(rim[E[1][:, :1]], E[1], E[1][:, ::-1])[:, ::-1]])                     # (whom, by whom): the rim pulls the inside, not the other way round
    out, first = N[F4].mean(1), 0

    def relax(m):
        A, w = np.zeros_like(V), np.zeros(len(V))
        np.add.at(A, pull[:, 0], V[pull[:, 1]])
        np.add.at(w, pull[:, 0], 1)
        m &= w > 0
        V[m] = A[m] / w[m][:, None]
        for i in np.flatnonzero(m):
            q, n, _, _ = tree.find_nearest(Vector(V[i]))
            n = np.array(n) * (1 if np.dot(n, sh.N[i]) > 0 else -1)
            h = float(np.dot(V[i] - np.array(q), n))
            if h < gap:
                V[i] += n * (gap - h)

    for step in range(60):
        n = np.cross(V[F4[:, 2]] - V[F4[:, 0]], V[F4[:, 3]] - V[F4[:, 1]])
        size = np.linalg.norm(n, axis=1)
        bad = (np.sum(n * out, 1) < .25 * size) & (size > 1e-11)
        if not step:
            first = int(bad.sum())
        if not bad.any():
            break
        m = np.zeros(len(V), bool)
        m[F4[bad]] = True
        relax(m)
        moved |= m
    if moved.any():                                                                                       # no step where the moved cells meet the others: a crease shows as a scratch
        for _ in range(3):
            m = np.zeros(len(V), bool)
            m[F4[moved[F4].any(1)]] = True
            moved |= m & ~rim
        for _ in range(8):
            relax(moved & ~rim)
    for _ in range(6):                                                                                    # the thickness follows the mean direction in the hollow
        A = N.copy()
        np.add.at(A, pull[:, 0], N[pull[:, 1]])
        N[moved] = (A / np.linalg.norm(A, axis=1)[:, None])[moved]
    if first:
        print(f"[carpet] {name}: {first} cells turned over, {int(bad.sum())} left after {step} rounds, moved up to {np.linalg.norm(V - sh.V, axis=1).max() * 1e3:.1f} mm")
    return Sheet(V, N, sh.F)


def rug(name, sh, asm, edge=True, tk=TK, mat="carpet", hollow=False):
    if hollow:
        sh = calm(sh, name, tub.cabin_sheet(), tk + .0016)
    ob = sh.solid(name, mat, asm, thick=tk, flange=tk, inner="felt")
    if edge:
        bind(name + "_edge", sh, asm)
    return ob


# ---------------------------------------------------------------------- front
# the board over the pedal bracket: from the floor behind the accelerator steeply up, then on over the bracket [F no. 166; heights by the pedals]
BOARD = np.array(T.smooth_path([(.5650, 0, .2374), (.5300, 0, .2384), (.5080, 0, .2456), (.4800, 0, .2960), (.4580, 0, .3420), (.4380, 0, .3560), (.3950, 0, .3730), (.3520, 0, .3960)], 6))[:, [0, 2]]
TOE = np.array(T.smooth_path([(1.0100, 0, 0), (.7000, 0, 0), (.5250, 0, 0), (.4850, 0, .0060), (.4400, 0, .0520), (.3850, 0, .1180), (.3370, 0, .1780)], 8))[:, [0, 2]]


def outline(sh, pts, r=.012):
    return sh.cut(region(round_poly(pts, r, 5), "XY"))


def inside(x, d):
    """Half width at the distance d from the footwell side, square to the metal (the side runs obliquely round the wheel housing)."""
    u = np.linspace(-d, d, 41)
    x = np.asarray(x, float)
    q = x[..., None] + u
    return np.min(np.minimum(B.foot_y(q.ravel()).reshape(q.shape), .6320) - np.sqrt(np.maximum(d * d - u * u, 0)), axis=-1)


def wall(x, gap):
    """Half width inside the footwell side carpet."""
    return float(inside(x, gap))


def floor_line(x, y=.6270):
    """Height of the floor pan beside the sill; it climbs to the seat pan behind x 1.60."""
    from . import rear_seats
    x = np.asarray(x, float)
    return np.nan_to_num(rear_seats.floor_z(x, np.full(x.shape, y)), nan=0.0)


def scoop(P):
    """Cold-air hose of the air conditioning passes over the top edge of the toe board [E]."""
    x, y, a, b = C.AIR_SCOOP
    return (np.hypot((P[:, 0] - x) / a, (P[:, 1] - y) / b) - 1) * a


def front():
    # 5 driver's side: lies between tunnel and sill, its tongue runs back between the seat rails
    a = Asm("carpet_front_L", "Front carpet", "interior", info={"Lies on": "Floor pan"}, out=(0, 0, 1))
    xs, ys = np.arange(.5300, 1.0120, .010), np.arange(.100, .632, .010)
    fl = grid(xs, ys, lambda x, y: (x, y, FLOOR(x) + TK))
    tail = [(.9100, .1085), (.9100, .1590), (1.0050, .1650), (1.0050, .4750), (.9100, .4810), (.9100, .6262)]
    sh = outline(fl, [(.5460, .1085), *tail, (.6070, .6262), (.6000, .6215), (.5480, wall(.548, .0110))])            # up to the side carpets, no paint between them [F BaT-165 nos 167, 168]
    m = Sheet(sh.V * [1, -1, 1], sh.N * [1, -1, 1], [f[::-1] for f in sh.F])
    rug("cf_mat_L", m, a)
    # ribbed heel pad of rubber
    pad = [(.5680, -.1350), (.7650, -.1550), (.7650, -.3650), (.5680, -.3850)]
    q = round_poly(pad, .012, 5)
    T.pl("cf_heel_pad", q, (0, 0, float(FLOOR(.66)) + TK - .0006), (1, 0, 0), (0, 1, 0), 0, .0022, mat="rubber", asm=a)
    for i in range(24):
        x = .5800 + i * .0077
        z = float(FLOOR(x)) + TK
        lib.box(f"cf_heel_rib{i}", x - .0017, x + .0017, -.3680 + (x - .568) * .10 + .0100, -.1500 - (x - .568) * .10 + .0040, z, z + .0036, mat="rubber", asm=a, bevel=.0007)
    # 8 passenger's side: runs up the toe board
    a = Asm("carpet_front_R", "Front carpet", "interior", info={"Lies on": "Floor pan, toe board"}, out=(0, 0, 1))
    V = np.arange(.100, .632, .010)
    X, Y = np.meshgrid(np.arange(len(TOE)), V, indexing="ij")
    G = np.stack([TOE[X, 0], Y, FLOOR(np.maximum(TOE[X, 0], .47)) + TOE[X, 1] + TK], -1)
    sh = Sheet.patch(G, np.broadcast_to(np.array([.4, 0, 1.0]), G.shape))
    side = [(x, wall(x, .0110)) for x in (.600, .560, .520, .475, .430, .400, .385, .338)]
    sh = sh.cut(region(round_poly([(.3380, .1085), *tail, (.6070, .6262), *side], .010, 4), "XY")).without(scoop)
    rug("cf_mat_R", sh, a)


def boards():
    """15 and 16: boards under the carpet, held by M6 nuts 18 with washers 17; 6 carpet of the driver's board with a slot for every pedal."""
    a = Asm("pedal_board_L", "Pedal floor board", "interior", info={"Fixed with": "2 nuts M6"}, out=(1, 0, 1))
    V = -np.arange(.1000, .6260, .010)
    X, Y = np.meshgrid(np.arange(len(BOARD)), V, indexing="ij")
    G = np.stack([BOARD[X, 0], Y, BOARD[X, 1]], -1)
    sh = Sheet.patch(G, np.broadcast_to(np.array([.6, 0, 1.0]), G.shape))
    side = [(x, -wall(x, g)) for x, g in ((.345, .0130), (.385, .0130), (.400, .0130), (.430, .0120), (.468, .0120), (.480, .0225), (.505, .0225), (.513, .0120), (.520, .0115), (.560, .0115))]      # clear of the map pocket
    side[3:4] = [(.4000, -.4340), (.4470, -.4340), (.4470, -wall(.447, .0120))]                                # corner cut away: the tunnel harness and the starter cable go down behind the board [E]
    # room for the strut of the bracket and for the accelerator's hinge
    sh = sh.cut(region(round_poly([(.3700, -.1080), (.3700, -.1580), (.3450, -.1580), *side, (.5600, -.1720), (.5050, -.1720), (.4870, -.1690), (.4870, -.1080)], .006, 4), "XY"))
    for x0, x1, y0, y1 in ((.352, .432, -.2380, -.1900), (.352, .432, -.3315, -.2985), (.362, .436, -.1550, -.1200)):
        sh = sh.without(region(round_poly([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], .010, 5), "XY"))
    sh.offset(-TK).solid("pb_board_L", "board_black", a, thick=.0030, flange=.0030)
    b = Asm("pedal_board_carpet", "Pedal board carpet", "interior", info={"Openings": "Three pedals"}, parent=a, out=(1, 0, 1))
    rug("pb_carpet", sh, b)
    c = Asm("pedal_board_R", "Toe board", "interior", info={"Fixed with": "2 nuts M6"}, out=(1, 0, 1))
    k = [i for i in range(len(TOE)) if TOE[i, 0] < .500]
    V = np.arange(.1150, .4600, .010)
    X, Y = np.meshgrid(k, V, indexing="ij")
    G = np.stack([TOE[X, 0], Y, FLOOR(np.maximum(TOE[X, 0], .47)) + TOE[X, 1]], -1)
    s2 = Sheet.patch(G, np.broadcast_to(np.array([.4, 0, 1.0]), G.shape))
    s2 = s2.cut(region(round_poly([(.3400, .1200), (.4860, .1200), (.4860, .4400), (.4200, .4400), (.3950, .4050), (.3400, .4050)], .008, 4), "XY")).without(scoop)
    s2.offset(-.0006).solid("pb_board_R", "board_black", c, thick=.0040, flange=.0040)
    # tabs on the studs of the wall
    for nm, asm, ys, z, x1, z1 in (("L", a, (-.2050, -.3850), .4120, .3560, .3860), ("R", c, (.2150, .3500), .4180, .3440, .3830)):
        for i, y in enumerate(ys):
            lib.loft(f"pb_tab_{nm}{i}", [[(x, y + q, zz) for x, zz in ((B.X_WALL + .0014, z + .014), (B.X_WALL + .0030, z + .014), (B.X_WALL + .0030, z - .008), (x1, z1), (x1 - .001, z1 - .0018), (B.X_WALL + .0014, z - .0095))] for q in (-.0130, .0130)],
                     mat="enamel_black", asm=asm)
            T.nut(f"pb_nut_{nm}{i}", (B.X_WALL + .0030, y, z + .0030), (1, 0, 0), .0100, asm, mat="enamel_black", h=.0050, bore=.0030, washer=.0060, stud=.0040)


def kicks():
    """23 L and R: footwell sides with a map pocket."""
    for sd, s in SIDES:
        a = Asm(f"carpet_kick_{sd}", "Footwell side carpet", "interior", info={"With": "Map pocket"}, out=(0, -s, 0))
        xs, k = np.linspace(.3170, .5980, 40), np.linspace(0, 1, 40)
        y = np.minimum(inside(xs, TK + .0024), np.minimum(B.foot_y(xs), .6320) - .0030 - TK)
        lo, hi = FLOOR(xs) + .0010, np.minimum(B.shelf0(xs) - .0140, .6440)
        G = np.stack([np.repeat(xs[:, None], 40, 1), np.repeat(y[:, None], 40, 1), lo[:, None] + k[None] * (hi - lo)[:, None]], -1)
        G = G * [1, s, 1]
        sh = Sheet.patch(G, np.broadcast_to(np.array([0, -s, 0.0]), G.shape))
        rug(f"ck_side_{sd}", sh, a)
        # its end round the hinge pillar up to the door seal; above it the pillar is covered in vinyl
        zp = np.linspace(.3530, .8000, 60)                                                                         # rows of the sheet metal behind it
        for nm, zs, off, mat in (("post", np.linspace(.3466, .6440, 40), .0010, "carpet"), ("cover", np.r_[.6450, zp[zp > .6470], .8016], .0014, "vinyl_black")):
            g = tub.a_post(zs, off) * [1, s, 1]
            e = np.stack([np.stack([np.full(len(g), x), np.full(len(g), s * y), g[:, 0, 2]], -1) for x, y in ((.6046, .6250), (.6050, .6300))], 1)
            g = np.concatenate([e, g], 1)                                                                          # laid round the end of the side carpet
            Sheet.patch(g, np.broadcast_to(np.array([1.0, s, 0]), g.shape)).solid(f"ck_{nm}_{sd}", mat, a, thick=TK if nm == "post" else .0016, flange=.0016, inner="felt")
        # its narrow hem over the end of the lip, up against the foot of the door seal
        q = tub.a_post(np.linspace(.3466, .7200, 120))[:, -1]
        q = q[q[:, 0] < .5699]
        g = np.stack([q + [.0042, -.0010, 0], q + [.0034, .0008, 0], q + [.0024, .0018, 0], q + [.0014, .0028, 0]], 1) * [1, s, 1]
        Sheet.patch(g, np.broadcast_to(np.array([1.0, s, 0]), g.shape)).offset(.0005).solid(f"ck_hem_{sd}", "vinyl_black", a, thick=.0005, flange=.0005, inner="felt")
        # pocket: stands off at the top, bound edge
        u, v = np.linspace(0, 1, 26), np.linspace(0, 1, 18)
        A, C = np.meshgrid(u, v, indexing="ij")
        X = .4700 + .1180 * A
        Z = .2420 + .1850 * C
        off = .0040 + .0230 * np.sin(np.pi * np.clip(A, 0, 1)) ** .7 * C ** .8
        Y = np.interp(X, xs, y) - TK - off
        g = np.stack([X, s * Y, Z], -1)
        ps = Sheet.patch(g, np.broadcast_to(np.array([0, -s, 0.0]), g.shape))
        ps.solid(f"ck_pocket_{sd}", "carpet", a, thick=.0040, flange=.0040, inner="felt")
        P = g[:, -1]
        lib.tube(f"ck_pocket_edge_{sd}", [tuple(p + np.array([0, s * .0020, .0004])) for p in P], .0034, seg=12, mat="vinyl_black", asm=a)


# ---------------------------------------------------------------------- tunnel and sills
def arch(P):
    """< 0: the opening for the tunnel in the riser carpet of the rear seat; the tunnel carpet fills it."""
    return np.hypot(P[:, 1] / 1.02, np.maximum(P[:, 2] - .2650, 0)) - np.interp(P[:, 2], [.2600, .3000], [.1110, .1150])


def rounded_foot(sh, d, r=.0024):
    """The tunnel's foot in the metal is tighter than the carpet is thick: moved outwards the sheet runs through itself there. In every cross row the flank is carried on straight
    down to the level of the floor, and a small round leads over to the floor."""
    W = 1 + int(np.argmax(np.abs(np.diff(sh.V[:, 1])) > .4))
    metal, V, N = sh.V.reshape(-1, W, 3), sh.offset(d).V.reshape(-1, W, 3).copy(), sh.N.reshape(-1, W, 3).copy()
    for M, row, nor in zip(metal, V, N):
        if M[W // 2, 0] > 1.7050:
            continue
        for side, s in ((slice(W // 2, W), 1), (slice(W // 2, None, -1), -1)):
            m, P, Q = M[side][:, 1] * s, row[side], nor[side]
            q = P[:, 1:] * [s, 1]
            z = float(np.interp(.1040, m, q[:, 1]))                                                       # the floor beside the tunnel
            a = int(np.argmax((m > .060) & (q[:, 1] < z + r))) - 1
            t = q[a] - q[a - 1]
            if a < 1 or -t[1] < .5 * np.linalg.norm(t) or t[1] == 0:                                      # the tunnel runs out in the seat pan: no steep flank, no loop
                continue
            C = q[a] + t * (z - q[a, 1]) / t[1]
            b = int(np.argmax((m > .0982) & (q[:, 0] > C[0] + r)))
            if b <= a + 1:
                continue
            u = np.linspace(0, 1, b - a + 1)[1:-1, None]
            P[a + 1:b, 1:] = ((1 - u) ** 2 * q[a] + 2 * u * (1 - u) * C + u * u * q[b]) * [s, 1]
            Q[a + 1:b] = Q[a] * (1 - u) + Q[b] * u
            Q[a + 1:b] /= np.linalg.norm(Q[a + 1:b], axis=1)[:, None]
    return Sheet(V.reshape(-1, 3), N.reshape(-1, 3), sh.F)


def tunnel():
    """11 with the ribbed roll beside the accelerator, slots for gear lever, hand brake and buckles; snap fasteners 12-14."""
    a = Asm("carpet_tunnel", "Tunnel carpet", "interior", info={"Openings": "Gear lever, hand brake, belts"}, out=(0, 0, 1))
    sh = rounded_foot(tub.cabin_sheet(), .0010 + TK).cut(lambda P: np.maximum.reduce([np.abs(P[:, 1]) - np.interp(P[:, 0], [1.3640, 1.3900], [.1062, .1120]), .3125 - P[:, 0], P[:, 0] - 1.6985, P[:, 2] - .41]))
    sh = sh.cut(lambda P: np.where(P[:, 0] > 1.5500, arch(P) + .0008, -.0100))
    sh = sh.without(lambda P: np.maximum(P[:, 0] - .4860, P[:, 1] + .0800))                                         # room for the pedal bracket
    sh = sh.without(lambda P: np.maximum.reduce([P[:, 0] - .4990, P[:, 1] + .0800, P[:, 2] - .2790]))               # and for the loom and its grommets beside it
    sh = sh.without(lambda P: np.maximum(np.where(P[:, 2] > .2262, np.hypot(P[:, 0] - 1.0450, P[:, 2] - .2262), np.abs(P[:, 0] - 1.0450)) - .0110, .0840 - P[:, 1]))     # slit in its foot for the lead of the oxygen sensor
    for x0, x1, y0, y1, r in ((.6585, .9025, -.0580, .0580, .010), (1.4250, 1.5250, -.0390, .0390, .012)):
        sh = sh.without(region(round_poly([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], r, 5), "XY", where=lambda P: P[:, 2] > .27))
    # over the lid of the gear shift coupling (801-10/17, body_bits.tunnel_lid) the carpet lies 3.6 mm higher
    d = np.hypot(np.maximum(np.maximum(1.5750 - sh.V[:, 0], sh.V[:, 0] - 1.6555), 0) / .0080, np.maximum(np.abs(sh.V[:, 1]) - .0780, 0) / .0180) + 9 * (sh.V[:, 2] < .262)
    d = np.clip(1 - d, 0, 1)
    sh = Sheet(sh.V + np.outer(.0036 * d * d * (3 - 2 * d), [0, 0, 1]), sh.N, sh.F)
    # round the foot of the hand brake's sleeve
    sh = sh.without(region([(x, y) for x, y in levers.BOOT_FOOT(-.0004)], "XY", where=lambda P: P[:, 2] > .27))
    rug("ct_tunnel", sh, a, edge=False, hollow=True)
    # ribbed roll [F no. 166]
    xs = np.linspace(.5000, .6600, 9)
    for i in range(11):
        k = i / 10
        y0 = float(np.interp(k, [0, .16, .4, .7, 1], [-.0815, -.0930, -.0967, -.0983, -.0994]))
        dz = float(np.interp(k, [0, .16, .4, .7, 1], [.0095, .0000, -.0220, -.0460, -.0680]))
        lib.tube(f"ct_roll{i}", [(x, y0, float(tub.tun(x)) + dz) for x in xs], .0052, seg=12, mat="vinyl_black", asm=a)
    for i, (x, y) in enumerate(((.5800, .0450), (.9870, -.0450))):
        z = max(float(tub.tun(x)), tub.Z_HB if .95 < x < 1.33 else 0) + TK
        lib.lathe(f"ct_button12_{i}", [(0, .0044), (.0050, .0042), (.0076, .0030), (.0085, .0010), (.0085, 0), (0, 0)], origin=(x, y, z), axis=(0, 0, 1), seg=28, mat="enamel_black", asm=a)


def sill():
    for sd, s in SIDES:
        a = Asm(f"carpet_sill_{sd}", "Sill carpet", "interior", info={"Glued to": "Sill"}, out=(0, -s, 0))
        path = np.array(T.smooth_path([(.6318, 0, .2240), (.6318, 0, .3180), (.6340, 0, .3340), (.6440, 0, .3404), (.6750, 0, .3404)], 7))[:, [0, 2]]
        xs = np.r_[np.arange(.5580, .6060, .008), np.arange(.6060, 1.6960, .012)]
        X, J = np.meshgrid(xs, np.arange(len(path)), indexing="ij")
        G = np.stack([X, s * path[J, 0], np.maximum(path[J, 1], np.minimum(np.maximum(floor_line(xs), floor_line(xs + .0060)) + .0040, .3340)[:, None] + .0002 * J)], -1)                 # its foot climbs with the floor
        sh = Sheet.patch(G, np.broadcast_to(np.array([0, -s * .5, 1.0]), G.shape)).offset(TK - .0010)
        sh = sh.without(lambda P: np.maximum(1.6720 - P[:, 0], np.abs(P[:, 1]) - .6350))                               # where the floor has reached the height of the sill
        sh = sh.without(lambda P: np.maximum(P[:, 0] - .5985, P[:, 2] - .3405))                                       # its top runs on under the lining of the hinge pillar
        rug(f"cs_sill_{sd}", sh, a, tk=TK - .0014)
        # its rear end runs up behind the foot of the lock pillar cover, where the door opening climbs away from the sill
        rows = []
        for x in np.linspace(1.4000, 1.6900, 30):
            q = fit.cut("door_jamb_R", 0, float(x), lambda c: (c[:, 1] < .7000) & (c[:, 2] < .60))
            top = min(.3620, float(q[:, 2].min()) - .0016) if len(q) else .3620
            rows.append([(x, s * u, min(w, top)) for u, w in ((.6740, .3398), (.6790, .3402), (.6850, .3440), (.6896, .3510), (.6908, .3570), (.6912, .3620))])
        g = np.array(rows)
        rug(f"cs_foot_{sd}", Sheet.patch(g, np.broadcast_to(np.array([0, -s * .7, .7]), g.shape)), a, edge=False, tk=.0012)
        # 26 scuff plate with its rubber pad, 27 polished strip with screws 28
        b = Asm(f"scuff_plate_{sd}", "Scuff plate", "interior", info={"Pad": "Ribbed rubber"}, out=(0, 0, 1))
        # it lies on the painted floor of the opening, outside the door seal [F BaT-165 no. 211]: narrow ribbed roll, then the wide ribbed field
        line = m_line(door_line(), s)
        on_sill = lambda P: (P[:, 2] < .3370) & (P[:, 0] > .5560) & (P[:, 0] < 1.4900)                                 # noqa: E731
        w0, w1 = -.0120, -.0660
        bead(f"sp_plate_{sd}", line, [(.0028, w0), (.0028, w1), (.0014, w1), (.0014, w0)], "alu", b, closed=False, pick=on_sill)
        prof = [(.0014, w0 - .0004), (-.0014, w0 - .0004), (-.0026, w0 - .0020), (-.0028, w0 - .0042), (-.0020, w0 - .0062), (0, w0 - .0070)]
        n = 11
        for i in range(n):
            a0, w = w0 - .0076 - .0460 * i / n, .0460 / n
            prof += [(0, a0), (-.0024, a0 - w * .16), (-.0024, a0 - w * .66), (0, a0 - w * .82)]
        prof += [(0, w1 + .0006), (.0014, w1 + .0006)]
        bead(f"sp_pad_{sd}", line, prof, "rubber", b, closed=False, pick=on_sill)
        c = Asm(f"sill_strip_{sd}", "Sill cover strip", "interior", info={"Fixed with": "5 screws"}, parent=b, out=(0, 0, 1))
        x0, x1 = .5520, 1.5960
        lib.loft(f"ss_strip_{sd}", [[(x, s * y, z) for y, z in ((.6580, .3458), (.6610, .3474), (.6750, .3474), (.6785, .3462), (.6785, .3448), (.6580, .3448))] for x in (x0, x1)], mat="alu", asm=c, bevel=.0004)
        for i in range(5):
            T.allen(f"ss_screw_{sd}{i}", (x0 + .030 + (x1 - x0 - .060) * i / 4, s * .6680, .3474), (0, 0, 1), .0034, c, mat="chrome", h=.0014)


# ---------------------------------------------------------------------- rear
def behind():
    """9 and 10: between the seat rails back to the rear seat."""
    for sd, s in SIDES:
        a = Asm(f"carpet_rear_floor_{sd}", "Carpet under the seat", "interior", info={"Lies on": "Floor pan"}, out=(0, 0, 1))
        # from the tunnel to the sill, cut out round the feet of the seat rails, over the lower edge of the riser carpet [F BaT-165 no. 228, BaT-162 no. 171]
        sh = grid(np.arange(.9000, 1.6400, .010), np.arange(.106, .634, .008), lambda x, y: (x, s * y, FLOOR(x) + TK * (1 + 1.1 * B.step((x - 1.4550) / .0300)) + .0026 * B.step((x - 1.5250) / .0300)))
        out = [(1.0120, .1720), (1.3350, .1720), (1.3350, .1130), (1.5050, .1130), (1.6020, .1850), (1.6120, .2200), (1.6120, .5200), (1.6020, .5560), (1.5050, .6245), (.9140, .6245), (.9140, .5575), (1.3350, .5575), (1.3350, .4830), (1.0120, .4800)]
        rug(f"cb_mat_{sd}", sh.cut(region([(x, s * y) for x, y in round_poly(out, .012, 6)], "XY")), a)


def rear():
    base = tub.cabin_sheet()
    foot = lambda x: np.interp(x, *tub.SEAT_FOOT)                                                                   # noqa: E731
    lift = TK + .0009
    # 1: front of the seat pan with an arch for the tunnel
    a = Asm("carpet_rear_front", "Rear seat riser carpet", "interior", info={"Glued to": "Seat pan"}, out=(-1, 0, 0))
    y = lambda P: np.abs(P[:, 1])                                                                                   # noqa: E731
    sh = tub.cabin_sheet(flat=True).cut(lambda P: np.maximum.reduce([1.4900 - P[:, 0], P[:, 0] - 1.7390, P[:, 2] - .47, y(P) - .6255]))      # its front edge lies on the ribs of the floor
    sh = sh.without(lambda P: np.maximum(1.6950 - P[:, 0], .5430 - y(P)))                                           # its edge stays in front of the wall beside the seat pan
    sh = sh.offset(lift).without(lambda P: np.maximum(arch(P), P[:, 0] - 1.6990))
    rug("cr_riser", sh, a, hollow=True)
    # 4: hump between the seats
    b = Asm("carpet_rear_hump", "Rear tunnel carpet", "interior", info={"Glued to": "Seat pan"}, out=(0, 0, 1))
    back = lambda P: 2.0300 - .0300 * B.step((y(P) - .140) / .080)                                                  # noqa: E731
    sh = base.cut(lambda P: np.maximum.reduce([1.7410 - P[:, 0], P[:, 0] - back(P), y(P) - np.maximum(foot(P[:, 0]) + .0200, .1360)]))
    rug("cr_hump", sh.offset(lift + .0006), b, hollow=True)
    # 5: wall behind the cushions and the ledge up to the back wall
    c = Asm("carpet_rear_heel", "Rear heel board carpet", "interior", info={"Glued to": "Seat pan"}, out=(-1, 0, 1))
    sh = base.cut(lambda P: np.maximum.reduce([back(P) + .0020 - P[:, 0], P[:, 0] - 2.2400, P[:, 2] - .6180, y(P) - .5400]))                                    # up behind the lower edge of the back wall lining
    # passages for the bolts of the rear belts (belts.rear)
    # the cells of the pan are long and narrow here: divided by height first, or they would span the whole opening
    for za in np.arange(.4460, .4870, .0030):
        sh = score(sh, lambda P, za=za: P[:, 2] - za)
    for ya, za in ((.4780, .4600), (.1830, .4700)):
        sh = sh.without(lambda P, ya=ya, za=za: np.maximum(np.hypot(y(P) - ya, (P[:, 2] - za) * 1.16) - .0145, P[:, 0] - 2.10))
    rug("cr_heel", sh.offset(lift + .0004), c, hollow=True)
    # 25: lower sides next to the seats, with the corner towards the door
    for sd, s in SIDES:
        d = Asm(f"carpet_rear_side_{sd}", "Rear side carpet", "interior", info={"Glued to": "Wheel housing"}, out=(0, -s, 0))
        path = np.array(T.smooth_path([(1.7130, .5400, 0), (1.7600, .5400, 0), (1.9000, .5400, 0), (2.0800, .5400, 0), (2.2260, .5400, 0)], 8))[:, :2]
        n = 24
        lo = np.interp(path[:, 0], [1.690, 1.705, 1.76, 1.90, 1.93, 2.0, 2.022, 2.05, 2.095, 2.215], [.3440, .4080, .4185, .4130, .4120, .4570, .5060, .5520, .5830, .5920])
        hi = np.interp(path[:, 0], [1.712, 1.760, 1.900, 2.050, 2.230], [.4350, .4500, .5200, .6200, .7120])        # tucked under the side trim
        U, K_ = np.meshgrid(np.arange(len(path)), np.linspace(0, 1, n), indexing="ij")
        G = np.stack([path[U, 0], s * path[U, 1], lo[U] + (hi - lo)[U] * K_], -1)
        O = np.zeros_like(G)
        O[..., 0], O[..., 1] = -.5, -s
        rug(f"cr_side_{sd}", Sheet.patch(G, O).offset(TK - .0010), d)
        low = base.cut(lambda P, s=s: np.maximum.reduce([1.7440 - P[:, 0], P[:, 0] - np.where(s * P[:, 1] > .5080, 1.9995, 1.9740), .4830 - s * P[:, 1], s * P[:, 1] - .5370, P[:, 2] - .4900]))
        y_, k_ = np.meshgrid(np.linspace(.5495, .6900, 48), np.linspace(0, 1, 14), indexing="ij")
        z_ = .4250 - (1 - k_) * (.0800 - .0385 * np.clip((.6470 - y_) / .0060, 0, 1))                               # above the floor pan, further out down into the door opening
        g = np.stack([np.full_like(y_, 1.6982), s * y_, z_], -1)
        rug(f"cr_side_front_{sd}", Sheet.patch(g, np.broadcast_to(np.array([-1.0, 0, 0]), g.shape)).offset(.0026), d, edge=False, tk=.0024)        # its return on the wall below the side trim
        rug(f"cr_side_low_{sd}", low.offset(lift), d, edge=False)                                                    # its foot on the seat pan beside the cushion


def damping():
    """807-15/1, 2: damping mats on the front wall of the footwells, on under the shelf and up the bulkhead; cut out round the pedal opening and the fastenings of the boards."""
    for sd, s in SIDES:
        a = Asm(f"damping_mat_{sd}", "Footwell damping mat", "interior", info={"Glued to": "Front wall"}, out=(1, 0, 0))
        y, k = np.linspace(.0006, .4200, 96), np.linspace(0, 1, 40)
        top = np.minimum(B.wall_top(s * y) - .0022, np.where(y < .3850, B.shelf(np.full(len(y), B.X_WALL + .0045), s * y) - .0020, 1))
        Z = .2350 + k[:, None] * (top - .2350)[None]
        G = np.stack([np.full_like(Z, B.X_WALL + .0012), np.repeat(s * y[None], len(k), 0), Z], -1)
        sh = Sheet.patch(G, np.broadcast_to(np.array([1.0, 0, 0]), G.shape))
        sh = sh.without(region(round_poly([(-.1150, .1), (.1150, .1), (.0970, .2480), (.0880, .3000), (.0850, .3480), (.0760, .3690), (-.0760, .3690), (-.0850, .3480), (-.0880, .3000), (-.0970, .2480)], .006, 4), "YZ"))        # round the tunnel
        if sd == "L":
            sh = sh.without(region(round_poly([(-.0945, .4105), (-.0755, .4105), (-.0755, .4295), (-.0945, .4295)], .006, 4), "YZ"))
        cuts = [((.2050, .3850), .4005, .4266, .0135)] if sd == "L" else [((.2150, .3500), .4058, .4326, .0135)]        # just the tabs of the boards
        for ys, z0, z1, w in cuts:
            for v in ys:
                sh = sh.without(region(round_poly([(s * v - w, z0), (s * v + w, z0), (s * v + w, z1), (s * v - w, z1)], .0015, 3), "YZ"))
        if sd == "L":
            sh = sh.without(region(round_poly([(-.2380, .2900), (-.1920, .2900), (-.1920, .3450), (-.2380, .3450)], .016, 5), "YZ"))
        if sd == "R":
            sh = sh.without(lambda P: B.ac_wall(P, .0030))                          # evaporator, its inlet from the footwell, drain hose
        rug(f"dm_mat_{sd}", sh.offset(.0030), a, edge=False, tk=.0028, mat="felt_black")
        # their upper ends are folded back (pleats in the diagram): along the underside of the shelf, up the bulkhead behind the dash, and on the side wall above
        # the carpet; on a white car nothing white shows there [F BaT-165 no. 160 brightened, BaT-162 no. 145; outline E]
        x, k = np.linspace(.3114, .6106, 90), np.linspace(0, 1, 100)
        Y = s * (.0006 + k[None] * (B.foot_y(x) - .0012 - .0006)[:, None])
        X = np.repeat(x[:, None], 100, 1)
        sh = Sheet.patch(np.stack([X, Y, B.shelf(X, Y) - .0014], -1), np.broadcast_to(np.array([0, 0, -1.0]), (90, 100, 3))).without(lambda P: B.column_hole(P) + .0014)
        sh = sh.without(lambda P: np.minimum.reduce([B.heat_oval(P, .0125)] + [np.hypot(P[:, 0] - x, np.abs(P[:, 1]) - y) - .0115 for x, y in C.HEAT_EARS + C.VENT_EARS]))        # round the grille of the control box 813-00/33
        for x0, y0, r in ((.3735, -.0032, .0130), (.4770, -.2150, .0130), (B.HOOD_CABLE[0], B.HOOD_CABLE[1], .0125), (B.HOOD_CABLE[0] + .0140, B.HOOD_CABLE[1] - .0030, .0110), (.3530, -.1300, .0150)):  # nuts of the steering cover, hood cable, lug of the pedals
            sh = sh.without(lambda P, x0=x0, y0=y0, r=r: np.hypot(P[:, 0] - x0, P[:, 1] - y0) - r)
        sh = sh.without(lambda P: np.maximum.reduce([.6010 - P[:, 0], P[:, 0] - .6060, .6200 - np.abs(P[:, 1])]))       # end of the vinyl round the hinge pillar
        sh = sh.without(lambda P: B.air_shelf(P, .0030, True))
        rug(f"dm_shelf_{sd}", sh.offset(.0028), a, edge=False, tk=.0026, mat="felt_black")
        z = np.linspace(float(B.shelf0(B.X_BULK)) + .0010, .8200, 50)
        Z, Y = np.meshgrid(z, s * np.linspace(.0006, .5740, 180), indexing="ij")
        sh = Sheet.patch(np.stack([np.full_like(Z, B.X_BULK + .0014), Y, Z], -1), np.broadcast_to(np.array([1.0, 0, 0]), (*Z.shape, 3))).without(lambda P: B.column_hole(P) + .0014)
        for y0, z0, y1, z1 in ((.2370, .690, .5370, .803), (-.1540, .682, .2210, .764)):                             # openings of the bulkhead: glove box, radio with the heater levers
            sh = sh.without(lambda P, c=((y0 + y1) / 2, (z0 + z1) / 2), h=((y1 - y0) / 2, (z1 - z0) / 2): np.maximum(np.abs(P[:, 1] - c[0]) - h[0], np.abs(P[:, 2] - c[1]) - h[1]) - .0040)
        left = lambda P: (np.hypot((P[:, 1] - C.AIR_LEFT[0]) / C.AIR_LEFT[2], (P[:, 2] - C.AIR_LEFT[1]) / C.AIR_LEFT[3]) - 1) * C.AIR_LEFT[3] - .0015          # noqa: E731
        sh = sh.without(left)
        rug(f"dm_bulk_{sd}", sh.offset(.0026), a, edge=False, tk=.0024, mat="felt_black")
        # where the two meet, the mat goes round the turned-down edges of both sheets
        q = np.array([(.6080, .6790), (.6130, .6795), (.6165, .6808), (.6200, .6865), (.6200, .6920), (.6176, .6948), (.6176, .6985)])
        t = np.r_[0, np.cumsum(np.hypot(*np.diff(q, axis=0).T))]
        t, y = np.interp(np.linspace(0, t[-1], 22), t, t), s * np.linspace(.0006, .6404, 190)
        k = np.r_[0, np.cumsum(np.hypot(*np.diff(q, axis=0).T))]
        G = np.stack([np.repeat(np.interp(t, k, q[:, 0])[:, None], 190, 1), np.repeat(y[None], 22, 0), np.repeat(np.interp(t, k, q[:, 1])[:, None], 190, 1)], -1)
        sh = Sheet.patch(G, np.broadcast_to(np.array([.7, 0, -.7]), G.shape)).without(lambda P: B.column_hole(P) + .0014)
        sh = sh.without(lambda P: np.maximum(P[:, 0] - .6066, .6220 - np.abs(P[:, 1])))                              # beside the vinyl of the hinge pillar only the outer edge
        sh = sh.without(lambda P: np.maximum(np.maximum(.6845 - P[:, 2], P[:, 1] - .2250), -.1580 - P[:, 1]))
        sh = sh.without(left)
        rug(f"dm_fold_{sd}", sh, a, edge=False, tk=.0010, mat="felt_black")
        Z, X = np.meshgrid(np.linspace(.6985, .8000, 24), np.linspace(.5880, .6150, 8), indexing="ij")               # and round the outer end of the bulkhead
        rug(f"dm_end_{sd}", Sheet.patch(np.stack([X, np.full_like(Z, s * .5784), Z], -1), np.broadcast_to(np.array([0, s, 0.0]), (*Z.shape, 3))), a, edge=False, tk=.0012, mat="felt_black")
        Z, X = np.meshgrid(np.linspace(.6765, .7000, 6), np.linspace(.6070, .6216, 6), indexing="ij")               # and the outer end of the shelf's edge, below the end of the dash
        rug(f"dm_tip_{sd}", Sheet.patch(np.stack([X, np.full_like(Z, s * .6412), Z], -1), np.broadcast_to(np.array([0, s, 0.0]), (*Z.shape, 3))), a, edge=False, tk=.0008, mat="felt_black")
        x = np.linspace(.3120, .5950, 60)
        lo, hi = np.minimum(B.shelf0(x) - .0140, .6440) + .0022, B.shelf(x, s * (B.foot_y(x) - .0030)) - .0010
        k = np.linspace(0, 1, 16)
        Z = lo[:, None] + k[None] * (hi - lo)[:, None]
        W = B.foot_y(x)[:, None] - .0002 - .0026 * np.clip((Z - hi[:, None] + .0125) / .0045, 0, 1)                 # stands off over the turned-down edge of the shelf
        G = np.stack([np.repeat(x[:, None], 16, 1), s * W, Z], -1)
        rug(f"dm_side_{sd}", Sheet.patch(G, np.broadcast_to(np.array([0, -s, 0.0]), G.shape)).renormal().offset(.0010), a, edge=False, tk=.0008, mat="felt_black")
        if sd == "L":                                                                                               # 807-15/3: thin sheet on the floor and on the side of the tunnel round the pedal bracket
            fl = tub.cabin_sheet().cut(lambda P: np.maximum.reduce([.3125 - P[:, 0], P[:, 0] - .5420, P[:, 1] + .0740, -.4150 - P[:, 1], P[:, 2] - .3680])).offset(.0018)
            fl = fl.without(region([(.3165, -.2610), (.4445, -.2610), (.4445, -.0995), (.3165, -.0995)], "XY", where=lambda P: P[:, 2] < .245))
            for x, z, r in ((.3660, .2550, .0150), (.4000, .2920, .0140)):                                          # clutch shaft and the neck of its cable
                fl = fl.without(lambda P, x=x, z=z, r=r: np.maximum(np.hypot(P[:, 0] - x, P[:, 2] - z) - r, -.1500 - P[:, 1]))
            fl = fl.without(lambda P: np.maximum(.5080 - P[:, 0], P[:, 1] + .1780))                                  # behind the pedal board
            rug("dm_floor_L", fl.without(lambda P: np.maximum(.4860 - P[:, 0], P[:, 1] * -1 - .1120)), a, edge=False, tk=.0012, mat="felt_black")


def build():
    boards()
    damping()
    front()
    kicks()
    tunnel()
    sill()
    behind()
    rear()
