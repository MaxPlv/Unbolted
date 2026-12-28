"""Porsche 911 SC (1983, USA): the small parts of the body - catalogue 801-05, 801-10, 801-30, 801-35, 802-00 and the aerial 003-00.

Runs after the body, the trim, the tub, the dash and the tools, because these parts sit on them. Sizes: research/porsche911_parts.csv
(diagrams 801-05, 801-10, 801-35, +-20 %); [F] - photos of BaT-162 and BaT-165, [E] - place or size estimated, listed as gaps in the audit.
"""
import math
import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from carkit import lib
from carkit.lib import Asm
from . import kit as T
from . import skins as K
from . import stickers
from .body import SIDES, INNER, PAINT, _pt
from .elec_kit import wire
from .kit import V
from .lamps import through

EX, EY, EZ = V((1, 0, 0)), V((0, 1, 0)), V((0, 0, 1))
_bv = {}


def shell():
    """The assembly of the welded body; a unit build without the body gets one of its own."""
    a = next((x for x in lib.ASSEMBLIES if x.key == "body_shell"), None)
    return a or Asm("body_shell", "Body shell", "body")


def hit(name, p, d, reach=.3):
    """First point of a ready part along a ray, or None when the part is not in this build."""
    if name not in _bv:
        o = bpy.data.objects.get(name)
        _bv[name] = None if o is None else BVHTree.FromPolygons([o.matrix_world @ v.co for v in o.data.vertices], [tuple(q.vertices) for q in o.data.polygons])
    h = _bv[name].ray_cast(V(p), V(d).normalized(), reach) if _bv[name] else (None,)
    return h[0]


def bent(name, path, t, asm, mat=INNER, r=.004, n=5):
    """Folded strip: path of (x, z, y0, y1) along it, sheet t thick, laid to the right of the way."""
    P = [np.array(p, float) for p in path]
    Q = [P[0]]
    for a, b, c in zip(P, P[1:], P[2:]):                        # rounded folds
        u, v = a - b, c - b
        k = min(r, .45 * np.linalg.norm(u[:2]), .45 * np.linalg.norm(v[:2]))
        s, e = b + u * k / np.linalg.norm(u[:2]), b + v * k / np.linalg.norm(v[:2])
        Q += [s * (1 - q) ** 2 + 2 * b * q * (1 - q) + e * q * q for q in np.linspace(0, 1, n)]
    Q = np.array(Q + [P[-1]])
    d = np.gradient(Q[:, :2], axis=0)
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    m = np.column_stack([d[:, 1], -d[:, 0]]) * t
    return lib.loft(name, [[(q[0], q[2], q[1]), (q[0], q[3], q[1]), (q[0] + w[0], q[3], q[1] + w[1]), (q[0] + w[0], q[2], q[1] + w[1])] for q, w in zip(Q, m)], mat=mat, asm=asm, smooth=30, bevel=.0002)


# ------------------------------------------------------------------------------------------------ 801-05: supports of the jack
def jack_supports():
    a = shell()
    # 21: angle on the right side member that takes the foot of the jack with its rubber wedge; notch in the upper edge, hole, gusset at the lower corner
    P = [(-.6640, .4038), (-.6100, .4002), (-.6100, .5085), (-.6290, .5085), (-.6300, .5030), (-.6335, .5005), (-.6370, .5030), (-.6380, .5085), (-.6640, .5085)]
    T.pl("jack_support_foot", P, (0, .3870, 0), EX, EZ, 0, .0012, holes=[(-.6360, .4540, .0042)], n=EY, mat=INNER, asm=a, bevel=.0002)
    T.pl("jack_support_lip", [(.3882, .4160), (.3960, .4240), (.3960, .4700), (.3882, .5085)], (-.6640, 0, 0), EY, EZ, 0, .0012, n=EX, mat=INNER, asm=a, bevel=.0002)
    T.pl("jack_support_gusset", [(.3870, .4000), (.3720, .3828), (.3720, .3880), (.3870, .4260)], (-.6112, 0, 0), EY, EZ, 0, .0012, n=EX, mat=INNER, asm=a, bevel=.0002)
    T.pl("jack_support_base", lib.rect2d(-.0270, .0270, -.0010, .0225, .0015), (-.6370, .3870, .4004), (1, 0, -.060), (0, -1, -1.168), .0002, .0014, n=V((1, 0, -.06)).cross(V((0, 1, 1.168))), mat=INNER, asm=a, bevel=.0002)
    # 21A: folded bracket under the column between the head and the wedge; the wires and the hoses along the nose panel run through its bend. Its foot stands on the pillar
    # between two openings of the panel, so it is narrower than the shelf [E place; the shape by the diagram]
    y0, y1 = -.0600, -.0160
    o = bent("jack_support_shelf", [(-.6625, .4905, y0, y1), (-.6625, .4798, y0, y1), (-.6320, .4798, y0, y1), (-.6320, .4495, y0, y1), (-.6640, .4335, y0 + .006, y1), (-.6891, .4130, -.0325, y1), (-.6891, .3985, -.0325, y1)], -.0012, a)
    T.safe_cut(o, [lib.cyl(f"cut_shelf{k}", (-.6420, y, .4660), (-.6220, y, .4660), .0030, 20, 0) for k, y in enumerate((-.0490, -.0270))])
    # tab of the nose panel that holds the strap: its end stands in the wire loop
    T.pl("jack_strap_tab", [(-.6906, -.1080), (-.6660, -.0905), (-.6595, -.0892), (-.6595, -.0815), (-.6660, -.0805), (-.6800, -.0926), (-.6906, -.0926)], (0, 0, .4385), EX, EY, 0, .0012, n=EZ, mat=INNER, asm=a, bevel=.0002)


# ------------------------------------------------------------------------------------------------ 801-35: support tubes of the rear side panels
def flat_end(name, E, n, d, P, dP, r, asm, w=.0100, L=.0120, bore=.0033):
    """End of a tube pressed flat: eye E lying with its normal n, the flat runs along d and swells to the round section at P, whose way is dP."""
    E, n, P = V(E), V(n).normalized(), V(P)
    d = V(d)
    d = (d - n * d.dot(n)).normalized()
    T.pl(name + "_eye", [(w * math.cos(t), w * math.sin(t)) for t in np.linspace(math.pi / 2, 1.5 * math.pi, 14)] + [(L, -w), (L, w)], E, d, n.cross(d), 0, .0026, holes=[(0, 0, bore)], n=n, mat="black_paint", asm=asm, bevel=.0003)
    a, b = E + d * (L - .0010) + n * .0013, P
    k = (b - a).length * .40
    H = [a, a + d * k, b - V(dP).normalized() * k, b]
    S = []
    for q in np.linspace(0, 1, 9):
        c = H[0] * (1 - q) ** 3 + 3 * H[1] * q * (1 - q) ** 2 + 3 * H[2] * q * q * (1 - q) + H[3] * q ** 3
        g = ((H[1] - H[0]) * (1 - q) ** 2 + 2 * (H[2] - H[1]) * q * (1 - q) + (H[3] - H[2]) * q * q).normalized()
        u = n.cross(g).normalized()
        v = g.cross(u)
        f = min(1, q / .75)
        f = f * f * (3 - 2 * f)
        x, y, m = w + (r - w) * f, .0013 + (r - .0013) * f, 5 - 3 * f
        S.append([tuple(c + u * math.copysign(abs(math.cos(t)) ** (2 / m), math.cos(t)) * x + v * math.copysign(abs(math.sin(t)) ** (2 / m), math.sin(t)) * y) for t in np.linspace(0, 2 * math.pi, 24, endpoint=False)])
    lib.loft(name + "_neck", S, mat="black_paint", asm=asm, smooth=40, bevel=0)


def tab_bolt(name, E, n, asm):
    """Nut on the tube's eye; from below the bolt M6 x 12 with lock ring and washer (18, 19, 20)."""
    E, n = V(E), V(n).normalized()
    T.nut(name + "_nut", E + n * .0026, n, .0100, asm, h=.0050, bore=.0030)
    q = E - n * .0014
    lib.cyl(name + "_washer", q, q - n * .0014, .0062, seg=24, edge=.0002, mat="zinc", asm=asm)
    lib.ring(name + "_lock", q - n * .0014, q - n * .0030, .0053, .0032, seg=24, mat="zinc", asm=asm)
    T.bolt(name + "_bolt", q - n * .0030, -n, .0100, asm, h=.0040, shank=.0029, L=.0128)


def side_stays():
    for sd, s, nm in SIDES:
        W = lambda x, y, z: V((x, s * y, z))                                # noqa: B023, E731
        sheet = shell()
        # 12: front tube, its threaded end stands in a bracket of the wheel housing [E: the bracket is not drawn]
        a = Asm("side_stay_front_" + sd, "Rear side panel support tube, front " + nm, "body", info={"Thread": "M20 x 1.5"}, out=(0, .4 * s, -1))
        n = V((0, s * .387, .922)).normalized()                             # slope of the panel's lower flange
        inw = V((0, -s * .922, .387)).normalized()
        O = W(2.6500, .7340, .2544) + n * .0014                             # lies on the flange, spot-welded
        T.pl(f"side_tab_front_{sd}", [(-.0125, -.0100), (.0125, -.0100), (.0125, .0110)] + [(.0125 * math.cos(t), .0110 + .0125 * math.sin(t)) for t in np.linspace(0, math.pi, 14)[1:-1]] + [(-.0125, .0110)], O, EX, inw, -.0012, 0,
             holes=[(0, .0110, .0034)], n=n, mat=PAINT, asm=next((x for x in lib.ASSEMBLIES if x.key == "rear_side_" + sd), sheet), bevel=.0002)
        E = O + inw * .0110 + n * .0002
        x, y = (2.5940, .5780) if s < 0 else (2.6020, .6360)                # on the right the oil hose of the thermostat runs there
        B, D = W(x, y, .4160), W(2.6385, .6830, .2920)
        lib.tube(f"side_stay_front_tube_{sd}", [W(x, y, .4660), B, D], .0065, seg=20, fillet=.0220, mat="black_paint", asm=a)
        flat_end(f"side_stay_front_{sd}", E, n, D - E, D, D - B, .0065, a, w=.0095, L=.0110)
        tab_bolt(f"side_stay_front_{sd}", E, n, a)
        lib.lathe(f"side_stay_front_collar_{sd}", [(0, 0), (.0118, 0), (.0135, .0012), (.0135, .0030), (0, .0030)], origin=W(x, y, .4632), axis=EZ, seg=32, mat="black_paint", asm=a)
        T.thread(f"side_stay_front_thread_{sd}", W(x, y, .4660), W(x, y, .4920), .0098, a, "zinc", .0015)
        lib.ring(f"side_stay_front_seal_{sd}", W(x, y, .4662), W(x, y, .4698), .0150, .0100, seg=32, mat="rubber", asm=a)
        lib.ring(f"side_stay_front_ring_{sd}", W(x, y, .4722), W(x, y, .4742), .0160, .0104, seg=32, mat="zinc", asm=a)
        T.nut(f"side_stay_front_big_{sd}", W(x, y, .4743), EZ, .0270, a, h=.0080, bore=.0102)
        P = lib.fillet2d([(x - .0220, .5468), (x + .0220, .5468), (x + .0220, y + .0200), (x - .0220, y + .0200)], .0040, 4)
        T.pl(f"side_stay_shelf_{sd}", [(u, s * v) for u, v in P], (0, 0, .4700), EX, EY, 0, .0020, holes=[(x, s * y, .0104)], n=EZ, mat=INNER, asm=sheet, bevel=.0002)
        for k, u in enumerate((x - .0220, x + .0206)):
            T.pl(f"side_stay_rib_{sd}{k}", [(s * .5466, .4718), (s * (y + .0150), .4718), (s * (y + .0150), .4740), (s * .5466, .4980)], (u, 0, 0), EY, EZ, 0, .0014, n=EX, mat=INNER, asm=sheet, bevel=.0002)
        # 16: rear tube from the wall of the engine compartment
        a = Asm("side_stay_rear_" + sd, "Rear side panel support tube, rear " + nm, "body", out=(.2, .5 * s, -1))
        n, inw = V((0, s * .224, .975)).normalized(), V((0, -s * .975, .224)).normalized()
        O = W(2.8420, .6985, .2641) + n * .0014
        T.pl(f"side_tab_rear_{sd}", [(-.0125, -.0100), (.0125, -.0100), (.0125, .0110)] + [(.0125 * math.cos(t), .0110 + .0125 * math.sin(t)) for t in np.linspace(0, math.pi, 14)[1:-1]] + [(-.0125, .0110)], O, EX, inw, -.0012, 0,
             holes=[(0, .0110, .0034)], n=n, mat=PAINT, asm=next((x for x in lib.ASSEMBLIES if x.key == "rear_side_" + sd), sheet), bevel=.0002)
        E = O + inw * .0110 + n * .0002
        L = [(2.8850, .5300, .4950), (2.8750, .5600, .4650), (2.8450, .5950, .4250), (2.8450, .6300, .3550), (2.8430, .6480, .3000)] if s < 0 else \
            [(2.9150, .5250, .4950), (2.9150, .5500, .4600), (2.9150, .5560, .3650), (2.9130, .5900, .3150), (2.8860, .6250, .2850)]
        L = [W(*p) for p in L]
        lib.tube(f"side_stay_rear_tube_{sd}", L, .0080, seg=22, fillet=.0250, mat="black_paint", asm=a)
        flat_end(f"side_stay_rear_{sd}", E, n, L[-1] - E, L[-1], L[-1] - L[-2], .0080, a)
        tab_bolt(f"side_stay_rear_{sd}", E, n, a)
        m = V((.2935, s * .956, 0))                                         # out of the wall
        U = W(2.9050, .4830, .5250) + m * .0004
        flat_end(f"side_stay_rear_top_{sd}", U, m, (0, 0, -1), L[0], L[0] - L[1], .0080, a, L=.0100)
        T.nut(f"side_stay_rear_top_{sd}", U + m * .0026, m, .0100, a, h=.0060, bore=.0030, washer=.0062, stud=.0030, nyloc=True)
        lib.cyl(f"side_stay_rear_top_{sd}_shank", U - m * .0060, U + m * .0060, .0029, seg=16, mat="zinc", asm=a)


# ------------------------------------------------------------------------------------------------ 801-35/21: covers over the torsion bars
def torsion_covers():
    for sd, s, nm in SIDES:
        c, n = V((K.TORSION[0], s * K.TORSION[1], K.TORSION[2])), V((K.TORSION_N[0], s * K.TORSION_N[1], K.TORSION_N[2])).normalized()
        for nm2, r, d0, d1 in (("inner_sill_" + sd, .0300, -.1500, -.0100), ("sill_cover_" + sd, .0402, -.0100, .0037)):
            o = bpy.data.objects.get(nm2)
            if o:                                                           # way for the torsion bar through the longitudinal; the strip's legs leave room for the ring
                T.safe_cut(o, [lib.cyl("cut_torsion_" + nm2, c + n * d0, c + n * d1, r, 48, 0)])
        a = Asm("torsion_cover_" + sd, "Torsion bar access cover, " + nm, "body", info={"Fixed with": "Spring strip, M5 nut"}, out=(0, s, 0))
        lib.lathe(f"torsion_ring_{sd}", [(.0190, -.0068), (.0306, -.0068), (.0308, -.0002), (.0392, .0002), (.0395, .0008), (.0390, .0016), (.0376, .0020), (.0357, .0018), (.0355, .0003), (.0190, .0003)], origin=c, axis=n, seg=72, closed=True, mat="rubber", asm=a)
        lib.lathe(f"torsion_cap_{sd}", [(0, .0005), (.0350, .0005), (.0352, .0010), (.0346, .0015), (.0300, .0020), (0, .0022)], origin=c, axis=n, seg=72, mat=PAINT, asm=a)
        u, v, w = T.basis(n, (0, 0, 1))
        T.pl(f"torsion_strip_{sd}", [(-.0335, -.0085), (-.0305, -.0115), (.0305, -.0115), (.0335, -.0085), (.0335, .0085), (.0305, .0115), (-.0305, .0115), (-.0335, .0085)], c, u, v, -.0086, -.0071, holes=[(0, 0, .0028)], n=n, mat="zinc", asm=a, bevel=.0002)
        T.thread(f"torsion_stud_{sd}", c + n * .0016, c - n * .0160, .0024, a, "zinc", .0008)
        T.nut(f"torsion_nut_{sd}", c - n * .0087, -n, .0080, a, h=.0040, bore=.0025)


# ------------------------------------------------------------------------------------------------ 801-10, 801-30: valves, sleeves, caps, the lid on the tunnel
VALVES = ((-.5145, -.1200), (-.5145, 0), (-.5145, .1200))                   # [F: three black plugs in the nose floor ahead of the tank; E: exact places]


def valves():
    a = Asm("nose_valves", "Floor drain valves", "body", info={"Quantity": "3"}, out=(-.2, 0, -1))
    for i, (x, y) in enumerate(VALVES):
        z = .2714
        lib.ring(f"nose_valve{i}_pass", (x, y, z - .0012), (x, y, z + .0024), .0100, .0060, seg=36, mat="rubber", asm=a, bevel=0)
        lib.lathe(f"nose_valve{i}_lip", [(.0062, .0012), (.0118, .0012), (.0113, .0024), (.0096, .0036), (.0062, .0036)], origin=(x, y, z), axis=EZ, seg=36, closed=True, mat="rubber", asm=a)
        lib.lathe(f"nose_valve{i}_disc", [(0, .0004), (.0122, .0004), (.0126, .0011), (.0120, .0024), (.0098, .0032), (0, .0040)], origin=(x, y, z - .0001), axis=-EZ, seg=40, mat="rubber", asm=a)
        lib.loft(f"nose_valve{i}_bill", [[(x + u * k, y + v * m, z - h) for u, v in lib.rect2d(-.0082, .0082, -.0052, .0052, .0018)] for h, k, m in ((.0030, 1, 1), (.0070, .95, .55), (.0098, .90, .22), (.0102, .84, .14))], mat="rubber", asm=a, smooth=40)
        lib.box(f"nose_valve{i}_slit", x - .0058, x + .0058, y - .0003, y + .0003, z - .01045, z - .0098, mat="hole_black", asm=a, bevel=0)


def floor_caps():
    """801-10/24, 25: rubber caps in the holes of the floor and of the tunnel panel [F BaT-162 nos. 244, 245]. Seen are six black ones, 28 wide, and nine small ones."""
    from . import tub
    a = Asm("floor_caps", "Floor plugs, rubber", "body", info={"Quantity": str(len(tub.FLOOR_CAPS) + len(tub.TUNNEL_CAPS))}, out=(0, 0, -1))
    for nm, sh, P, big in (("floor_cap", tub.cabin_sheet(), tub.FLOOR_CAPS, 1), ("tunnel_cap", tub.tunnel_panel(), tub.TUNNEL_CAPS, 0)):
        if not big:
            sh = sh.cut(lambda Q: np.abs(Q[:, 1]) - .030)
        else:
            sh = sh.cut(lambda Q: np.maximum(Q[:, 2] - .262, .50 - np.abs(Q[:, 1])))
        for i, (x, y) in enumerate(P):
            p, n = tub.floor_point(sh, x, y)
            p = p - n * .0006                                                # middle of the 1.2 sheet
            if big:                                                          # flat head below, groove, lip above
                prof = [(0, -.0034), (.0105, -.0034), (.0132, -.0026), (.0140, -.0014), (.0138, -.0007), (.0109, -.0007), (.0109, .0007), (.0121, .0007), (.0120, .0011), (.0106, .0016), (.0080, .0016), (.0074, .0002), (0, .0002)]
            else:                                                            # head with a dimple
                prof = [(0, -.0010), (.0026, -.0010), (.0030, -.0030), (.0064, -.0030), (.0078, -.0022), (.0080, -.0007), (.0049, -.0007), (.0049, .0007), (.0062, .0007), (.0060, .0016), (.0044, .0040), (0, .0040)]
            lib.lathe(f"{nm}{i}", prof, origin=V(p), axis=V(n), seg=40 if big else 28, mat="rubber", asm=a)


def sleeves():
    a = Asm("floor_sleeves", "Front floor rubber sleeves", "body", info={"Quantity": "2"}, out=(-.3, 0, -1))
    for sd, x, y in (("L", -.6040, -.4050), ("R", -.6040, .3334)):
        p = V((x, y, .3214))
        lib.lathe(f"floor_sleeve_{sd}_head", [(.0036, .0007), (.0104, .0007), (.0104, .0092), (.0096, .0100), (.0052, .0100), (.0048, .0060), (.0036, .0056)], origin=p, axis=EZ, seg=32, closed=True, mat="rubber", asm=a)
        for k in range(16):                                                 # ribbed rim
            t = 2 * math.pi * k / 16
            lib.box(f"floor_sleeve_{sd}_rib{k}", .0099, .0110, -.0008, .0008, .0020, .0088, mat="rubber", asm=a, bevel=0).data.transform(_turn(p, t))
        lib.ring(f"floor_sleeve_{sd}_pass", p - EZ * .0190, p + EZ * .0012, .0088, .0036, seg=28, mat="rubber", asm=a, bevel=0)
        lib.ring(f"floor_sleeve_{sd}_tail", p - EZ * .0350, p - EZ * .0188, .0058, .0036, seg=24, mat="rubber", asm=a, bevel=0)


def _turn(p, t):
    from mathutils import Matrix
    return Matrix.Translation(p) @ Matrix.Rotation(t, 4, "Z")


def sill_caps():
    a = Asm("sill_caps", "Sill drain caps", "body", info={"Quantity": "4"}, out=(0, 0, -1))
    for sd, s, _ in SIDES:
        o = bpy.data.objects.get("inner_sill_" + sd)
        for k, x in enumerate((.6000, 1.6000)):                             # one near each end of the longitudinal [E]
            p = V((x, s * .6900, .1985))
            if o:
                T.safe_cut(o, [lib.cyl(f"cut_cap_{sd}{k}", p - EZ * .002, p + EZ * .0240, .0118, 32, 0)])
            lib.lathe(f"sill_cap_{sd}{k}", [(0, .0026), (.0100, .0026), (.0132, .0018), (.0140, .0006), (.0136, .0002), (.0114, .0002), (.0114, -.0060), (.0090, -.0060), (.0090, .0006), (0, .0006)], origin=p, axis=-EZ, seg=40, mat="plastic_black", asm=a)
            for j in range(4):                                              # snap tongues
                t = [(r * math.cos(q), r * math.sin(q)) for r, q in [(.0114, q) for q in np.linspace(-.5, .5, 7)] + [(.0090, q) for q in np.linspace(.5, -.5, 7)]]
                c, e = math.cos(j * math.pi / 2), math.sin(j * math.pi / 2)
                T.pl(f"sill_cap_{sd}{k}_tongue{j}", [(u * c - v * e, u * e + v * c) for u, v in t], p, EX, EY, .0058, .0150, n=EZ, mat="plastic_black", asm=a, bevel=0)


LID = [(1.5770, -.0715), (1.6540, -.0715), (1.6540, .0480), (1.6050, .0755), (1.5770, .0755)]
LID_SCREWS = ((1.5840, -.0625), (1.6470, -.0625), (1.6285, .0495), (1.5840, .0675))


def tunnel_lid():
    """17: lid over the coupling of the gear shift. 164 x 72 by the diagram (+-20 %); here 147 x 77, the flat place on top of the tunnel ends there [E]."""
    a = Asm("tunnel_lid", "Shift coupling cover", "body", info={"Fixed with": "4 tapping screws B4.8 x 22"}, out=(0, 0, 1))
    ex, n = V((1, 0, -.0152)).normalized(), V((.0152, 0, 1)).normalized()
    O = V((1.6150, 0, .2796))
    q = lambda x, y: (x - 1.6150, y)                                        # noqa: E731
    T.pl("tunnel_lid_plate", lib.fillet2d([q(*p) for p in LID], .0090, 6), O, ex, EY, .0002, .0014, holes=[(*q(*p), .0040) for p in LID_SCREWS], n=n, mat=INNER, asm=a, bevel=.0003)
    for k, p in enumerate(LID_SCREWS):
        u, v = q(*p)
        c = O + ex * u + EY * v
        lib.lathe(f"tunnel_lid_cup{k}", [(.0031, .0008), (.0064, .0015), (.0068, .0019), (.0060, .0028), (.0045, .0026), (.0031, .0014)], origin=c, axis=n, seg=28, closed=True, mat="zinc", asm=a)
        lib.lathe(f"tunnel_lid_head{k}", [(0, .0014), (.0030, .0016), (.0046, .0029), (.0040, .0036), (0, .0042)], origin=c, axis=n, seg=28, mat="zinc", asm=a)
        T.pl(f"tunnel_lid_cross{k}", [(-.0024, -.0004), (-.0004, -.0004), (-.0004, -.0024), (.0004, -.0024), (.0004, -.0004), (.0024, -.0004), (.0024, .0004), (.0004, .0004), (.0004, .0024), (-.0004, .0024), (-.0004, .0004), (-.0024, .0004)], c, ex, EY, .0034, .00425, n=n, mat="hole_black", asm=a, bevel=0)
        T.thread(f"tunnel_lid_screw{k}", c + n * .0016, c - n * .0130, .0022, a, "zinc", .0016)
        T.pl(f"tunnel_lid_cage{k}", lib.rect2d(-.0055, .0055, -.0055, .0055, .001), c, ex, EY, -.0024, -.0014, holes=[(0, 0, .0024)], n=n, mat="zinc", asm=a, bevel=0)


# ------------------------------------------------------------------------------------------------ 802-00: strips at the front apron side pieces, plate fasteners
def side_strips():
    for sd, s, nm in SIDES:
        a = next((x for x in lib.ASSEMBLIES if x.key == "front_side_" + sd), None)
        if a is None:
            return
        # 52 over the upper flange, 53 under the lower one: thin strips with a notch for the screw
        for nm2, L, up, w in (("over", [(x, float(np.interp(x, [-.41, -.40, -.37, -.35], [.7795, .7805, .7850, .7890])), .4500) for x in np.linspace(-.4040, -.3480, 18)], -1, .0033),
                              ("under", [(x, .7775, .3100) for x in np.linspace(-.3985, -.3815, 12)], 1, .0045)):
            S = []
            for i, (x, y, z) in enumerate(L):
                q = i / (len(L) - 1)
                b = w * (.35 if abs(q - .5) < .10 else 1)                   # the notch
                c = []
                for v in (-w, b):
                    if up < 0:                                              # upper flange: seen from above, through the gap under the fender
                        h = hit("front_side_skin_" + sd, (x, s * (y + v), .5432), (0, 0, -1), .02)
                    else:
                        h = hit("front_side_skin_" + sd, (x, s * (y + v), z), (0, 0, 1), .06)
                    c.append(h)
                if None in c:
                    continue
                e = V((0, 0, -up))
                S.append([c[0] + e * .0001, c[1] + e * .0001, c[1] + e * (.0008 if up < 0 else .0011), c[0] + e * (.0008 if up < 0 else .0011)])
            if len(S) > 6:
                lib.loft(f"front_side_{nm2}_{sd}", S, mat="rubber", asm=a, smooth=30, bevel=0)
            else:
                print("[bits] strip", nm2, sd, "has no seat:", len(S))
        x, y = -.3900, s * .7775
        h = hit("front_side_skin_" + sd, (x, y, .3100), (0, 0, 1), .06)
        if h:                                                               # 54, 55: hexagon tapping screw with washer from below
            T.bolt(f"front_side_bolt_{sd}", h - EZ * .0012, -EZ, .0080, a, h=.0035, washer=.0052, wt=.0010, shank=.0020, L=.0110)


def plate_mount():
    """Special nuts 999 591 498 40 in the rear bumper with their oval-head screws, for the licence plate; no plate on the car [the same decision as for the first two cars]."""
    if hit("bumper_r_skin", (3.45, .0890, .4650), (-1, 0, 0)) is None:
        return
    a = Asm("plate_mount", "License plate screws", "body", info={"Thread": "M5 x 16", "Quantity": "2"}, out=(1, 0, 0))
    for k, y in enumerate((-.0890, .0890)):                                 # 7 in apart, the pitch of the American plate
        c = hit("bumper_r_skin", (3.45, y, .4650), (-1, 0, 0))
        d = hit("bumper_r_skin", (3.45, y, .4720), (-1, 0, 0))
        n = V((d.z - c.z, 0, -(d.x - c.x))).normalized()
        u = EY
        v = n.cross(u)
        T.pl(f"plate_nut{k}", lib.rect2d(-.0070, .0070, -.0070, .0070, .0015), c, u, v, .0002, .0018, holes=[(0, 0, .0027)], n=n, mat="plastic_white", asm=a, bevel=.0003)
        lib.ring(f"plate_nut{k}_pass", c - n * .0130, c + n * .0004, .0046, .0027, seg=20, mat="plastic_white", asm=a, bevel=0)
        lib.ring(f"plate_washer{k}", c + n * .0019, c + n * .0029, .0050, .0027, seg=24, mat="zinc", asm=a)
        lib.lathe(f"plate_head{k}", [(0, .0028), (.0026, .0030), (.0046, .0036), (.0040, .0050), (0, .0058)], origin=c, axis=n, seg=28, mat="zinc", asm=a)
        T.pl(f"plate_slot{k}", lib.rect2d(-.0040, .0040, -.0005, .0005), c, u, v, .0046, .00585, n=n, mat="hole_black", asm=a, bevel=0)
        T.thread(f"plate_screw{k}", c + n * .0030, c - n * .0125, .0024, a, "zinc", .0008)


def tie_loops():
    """Loops welded under the front floor for tying the car down, outside the clamps of the control arms [F BaT-162 nos. 249, 250, BaT-165 no. 306; not in the catalogue]."""
    a = shell()
    for sd, s, _ in SIDES:
        y = s * .3490
        P = [(-.5480, y, .2708), (-.5480, y, .2520), (-.5410, y, .2390), (-.5290, y, .2350), (-.5170, y, .2390), (-.5100, y, .2520), (-.5100, y, .2708)]
        lib.tube("tie_loop_" + sd, P, .0045, seg=16, fillet=.0070, mat="underseal", asm=a)
        for k, x in enumerate((-.5480, -.5100)):
            lib.lathe(f"tie_loop_weld_{sd}{k}", [(0, 0), (.0070, 0), (.0056, .0018), (.0044, .0030), (0, .0030)], origin=(x, y, .2708), axis=-EZ, seg=20, mat="underseal", asm=a)


# ------------------------------------------------------------------------------------------------ 003-00: automatic aerial
def antenna():
    """Automatic aerial 911 645 033 04 in the right front fender. The head is by the photos, the tube and the motor stand in the free slot
    between the wheel housing and the hinge pillar [E], the lead goes through the wall of the luggage compartment to the radio."""
    b = Asm("antenna", "Automatic antenna", "body", info={"Position": "Right front fender", "Drive": "Electric motor"}, out=(0, .3, 1))
    p, n = _pt(K.skin("R"), .395, .690, "XY")
    p, n = V(p), V(n)
    lib.lathe("antenna_base", [(0, .014), (.0062, .0140), (.0095, .0105), (.0130, .0030), (.0165, .0006), (.0165, -.0002), (0, -.0002)], origin=p, axis=n, seg=28, mat="plastic_black", asm=b)
    lib.lathe("antenna_nut", [(0, .024), (.0036, .0235), (.0046, .021), (.0046, .013), (0, .013)], origin=p, axis=n, seg=20, mat="chrome", asm=b)
    lib.cyl("antenna_rod", p + n * .022, p + n * .044, .0016, seg=10, mat="chrome", asm=b)
    lib.sphere("antenna_tip", p + n * .045, .0030, mat="chrome", asm=b)
    q = V((.4003, .6900, .5980))
    d = (q - p).normalized()
    lib.ring("antenna_pass", p - n * .0060, p + n * .0002, .0100, .0084, seg=32, mat="rubber", asm=b, bevel=0)
    lib.lathe("antenna_ball", [(.0084, 0), (.0150, .0004), (.0140, .0040), (.0100, .0065), (.0084, .0065)], origin=p - n * .0014, axis=-n, seg=32, closed=True, mat="rubber", asm=b)
    lib.cyl("antenna_tube", p - n * .0010, q, .0082, seg=28, edge=.0010, mat="zinc", asm=b)
    # drum with the cable of the mast and the motor beside the tube
    c = V((.3940, .6320, .7530))
    lib.lathe("antenna_drum", [(0, -.0120), (.0395, -.0120), (.0415, -.0100), (.0415, .0100), (.0395, .0120), (0, .0120)], origin=c, axis=EX, seg=56, mat="plastic_black", asm=b)
    for k in range(4):
        t = math.radians(45 + 90 * k)
        T.allen(f"antenna_drum_screw{k}", c + V((.0120, .0345 * math.cos(t), .0345 * math.sin(t))), EX, .0022, b, h=.0014)
    m = c + V((.0010, -.0180, -.0360))
    lib.lathe("antenna_motor", [(0, 0), (.0110, 0), (.0118, .0010), (.0118, .0480), (.0100, .0500), (.0040, .0510), (.0040, .0540), (0, .0540)], origin=m, axis=-EZ, seg=36, mat="zinc", asm=b)
    lib.box("antenna_foot", .3895, .4000, .6705, .6840, .7340, .7720, mat="plastic_black", asm=b, bevel=.001)
    # clamp on the tube, screwed to the pillar behind it
    g = V((.4000, .6900, .6400))
    lib.ring("antenna_clamp", g - EZ * .0060, g + EZ * .0060, .0098, .0082, seg=28, mat="zinc", asm=b)
    T.pl("antenna_clamp_tab", lib.rect2d(.6600, .6960, .6340, .6460, .002), (.4103, 0, 0), EY, EZ, 0, .0014, holes=[(.6660, .6400, .0024)], n=EX, mat="zinc", asm=b, bevel=.0002)
    T.bolt("antenna_clamp_bolt", (.4103, .6660, .6400), (-1, 0, 0), .0080, b, h=.0036, shank=.0022, L=.0080)
    # lead to the radio and the wires of the motor in one sleeve, 911 645 111 14
    L = [(.3940, .5895, .7350), (.3965, .5700, .7120), (.3980, .5480, .7030), (.3995, .5200, .7010), (.4150, .4950, .7000), (.4300, .4750, .6980), (.4500, .4550, .6930), (.4710, .4350, .6850), (.4900, .4150, .6760), (.5000, .3850, .6750),
         (.5020, .3000, .6750), (.5120, .2720, .6750), (.5300, .2550, .6760), (.5500, .2350, .6850), (.5680, .2100, .6940), (.5760, .1800, .6990), (.5820, .1600, .7120), (.5900, .1540, .7200)]
    wire("antenna_wire_lead", L, .0024, b)
    wire("antenna_wire_motor", [(x, y, z + .0042) for x, y, z in L[:-1]] + [(.5900, .1600, .7200)], .0015, b)
    lib.box("antenna_plug0", .3890, .3990, .5875, .5945, .7300, .7430, mat="plastic_black", asm=b, bevel=.0006)
    lib.cyl("antenna_plug1", (.5880, .1540, .7200), (.6022, .1540, .7200), .0046, seg=20, edge=.0004, mat="zinc", asm=b)
    lib.box("antenna_plug2", .5890, .6022, .1590, .1650, .7165, .7235, mat="plastic_white", asm=b, bevel=.0005)
    through("antenna_grommet", (.3980, .5480, .7048), (0, -1, 0), .0085, .0048, b, up=.0040, low=.0050)


def build():
    stickers.paint_plate()
    jack_supports()
    side_stays()
    torsion_covers()
    valves()
    floor_caps()
    sleeves()
    sill_caps()
    tunnel_lid()
    side_strips()
    plate_mount()
    tie_loops()
    antenna()
