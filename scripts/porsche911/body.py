"""Porsche 911 SC (1983, USA): painted panels, doors, glass, seals.

The shape is surface.py, the shut lines are skins.py. Here the cut-outs become parts with thickness, hems and
fasteners. Catalogue sections: 801-30, 801-35 (fenders, roof, quarters), 803-00/05 (lids), 804-00..15 (doors),
805-00/05 (glass), 811-00 (sunroof). Bumpers, lamps and mouldings: trim.py; floor and inner panels: tub.py.
"""
import math
import bmesh
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import skins as K
from . import surface as S
from . import sunroof_mech
from . import cowl
from . import spec as C
from . import kit as T
from .panel import Sheet, bead, strip, edge_line, oval, rect, region, grow, half, inter, minus, union, round_poly, punch  # noqa: F401
from .spec import FUEL_CABLE, WELL_DRAIN, Z_SEAM_F, Z_SEAM_R, Z_SILL, Z_SILL_LOW

PAINT, INNER = "paint_body", "paint_inner"
SIDES = (("L", -1, "left"), ("R", 1, "right"))


def m_line(line, s):
    """Line of edge_line for the side s."""
    if s > 0:
        return line
    k = np.array([1, -1, 1.0])
    return tuple(a * k for a in line)


def m_sheet(sh, s):
    return sh if s > 0 else sh.mirror()


def P3(p, s):
    return (p[0], p[1] * s, p[2])


_st = lambda t: (lambda u: u * u * (3 - 2 * u))(np.clip(t, 0.0, 1.0))                                                # noqa: E731


def door_face(x, z):
    """|y| of the flat part of the door's inner panel. The door is about 125 mm thick: points of the trim (handle, opener, switches, rosette)
    triangulated from three photos of the cabin [F BaT-165 nos 187, 202, 203], rear face [F BaT-162 no. 164]; behind x 1.25 it follows the seal of the
    lock pillar, which stands 92-95 mm inside the corner of the body [F BaT-162 no. 167, BaT-165 no. 165]."""
    x, z = np.asarray(x, float), np.asarray(z, float)
    return .6635 + (.625 - z) * .0932 + .018 * _st((x - 1.25) / .42)


def jamb_depth(p, o=None):
    """Door opening at the point p of its edge line: depth of the lip that carries the seal, recess of the hinge pillar, height of the seal,
    how far the lip reaches further into the opening than along the windows.

    Below the belt the lip lies as deep as the door is thick: the hinges stand outside it on the front pillar, the lock striker on the rear one [F BaT-162 no. 164, 166].
    On the sill it stands inside the ribbed scuff plate [F BaT-165 no. 211]; round the window the opening is shallow."""
    x, y, z = float(p[0]), abs(float(p[1])), float(p[2])
    D = y - float(door_face(x, z))
    st = lambda t: float(_st(t))                                                                                      # noqa: E731
    if x < 1.0:
        w, u = st((z - .338) / .040), 1 - st((z - .884) / .055)
        r = min(.070, .92 * D)
        d = .088 + (r + .59 * (D - r) + .015 - .088) * w
        c = 0.0 if o is None else max(st((float(o[2]) - .15) / .45), st((z - .850) / .020))                                                       # over the front corner of the door there is no room for the wide lip,
        w, d = w * (1 - c), d + (max(y - float(np.interp(x, [.600, .640, .720, .780], [.617, .627, .6385, .6420])), .040) - d) * c                                                        # and inboard of it stands the rubber of the windscreen
        return .033 + (d - .033) * u, .0177 * st((z - .345) / .025) * (1 - st((z - .785) / .025)), 1.0, .028 * w * u
    w, u = st((z - .345) / .075), 1 - st((z - .850) / .055)
    d = .088 + (D + .010 - .088) * w
    return .033 + (d - .033) * u, 0.0, 1 - .17 * w * u, .010 * w * u


def door_line(step=.010):
    """Edge line of the right door opening for the jamb and all that stands on it. Below the belt the wall runs straight across the car, not square to the
    leaning skin: over the upper front corner of the door it would cut through the door otherwise."""
    P, N, O = [np.array(a) for a in edge_line(K.skin("R").cut(grow(K.door_all, .001)), step=step)]
    u = np.where(P[:, 0] < 1.0, 1 - _st((P[:, 2] - .884) / .055), 1 - _st((P[:, 2] - .850) / .055)) * _st((P[:, 2] - .60) / .10)
    M = N.copy()
    M[:, 2] = np.where(M[:, 2] > 0, M[:, 2] * (1 - u), M[:, 2])
    M /= np.linalg.norm(M, axis=1)[:, None]
    T_ = np.cross(N, O)
    Q = np.cross(T_, M)
    Q /= np.linalg.norm(Q, axis=1)[:, None]
    Q *= np.sign((Q * O).sum(1))[:, None]
    # at the foot of the windscreen pillar the edge steps in over the belt: the wall turns there in one sweep
    i = np.flatnonzero((P[:, 0] > .772) & (P[:, 0] < .798) & (P[:, 2] > .870) & (P[:, 2] < .908))
    a, b = i[0] - 1, i[-1] + 1
    for A in (M, Q):
        w = _st((i - a) / (b - a))[:, None]
        A[i] = A[a] * (1 - w) + A[b] * w
    Q -= M * (Q * M).sum(1, keepdims=True)
    return P, M / np.linalg.norm(M, axis=1, keepdims=True), Q / np.linalg.norm(Q, axis=1, keepdims=True)


# Free edge of the lip under the front run of the door seal, right side: up to z .50 it follows the edge of the door, then it runs diagonally backwards to the foot of the
# windscreen pillar; ahead of it the painted flange widens upwards [F BaT-165 no. 219 through a solved camera, no. 157; BaT-162 no. 165, 166]. Last number: height of the seal, 1 = 18 mm.
LIP = np.array([(.5570, .6722, .5600, 1.0), (.5610, .6610, .6100, .92), (.5700, .6530, .6450, .70), (.5860, .6480, .6750, .58), (.6120, .6440, .7080, .56), (.6400, .6405, .7330, .55), (.6680, .6365, .7550, .50), (.6950, .6340, .7760, .46),
                (.7190, .6320, .7970, .44), (.7400, .6300, .8180, .46), (.7600, .6310, .8395, .45), (.7830, .6355, .8622, .36), (.8040, .6405, .8768, .25), (.8230, .6405, .8868, .45), (.8370, .6360, .8980, .85)])
ROOT = ((.50, .6762), (.60, .6680), (.70, .6570), (.76, .6520), (.80, .6480), (.84, .6450))                      # where the flange meets the wall of the opening: height, |y| [E: a few mm clear of the closed door]
_LIPS = {}


def lip_frames(line):
    """Lip of the door opening, right side, station by station of door_line(): its free edge E, direction U in the lip towards the wall, normal M towards the door,
    foot R of the wall, height k of the seal, which stations belong to the diagonal front run."""
    if "f" in _LIPS:
        return _LIPS["f"]
    P, N, O = line
    J = [jamb_depth(p, o) for p, o in zip(P, O)]
    E = np.array([p - o * (.0125 + j[3]) - n * j[0] for p, n, o, j in zip(P, N, O, J)])
    R = np.array([p + o * (.0030 + max(j[1], 2e-5)) - n * j[0] for p, n, o, j in zip(P, N, O, J)])
    U, M, k = O.copy(), N.copy(), np.array([j[2] for j in J])
    f = np.flatnonzero((P[:, 0] < .60) & (P[:, 2] > .50) & (P[:, 2] < .70))
    a = f[np.argmin(P[f, 2])]
    I = [a]
    while not (P[I[-1], 2] > .9250 and P[I[-1], 0] > .80):
        I.append((I[-1] + 1) % len(P))
    I = np.array(I)
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P[I], axis=0), axis=1))]
    s /= s[-1]
    C = np.vstack([E[I[0]], LIP[:, :3], E[I[-1]]])
    kc = np.r_[1.0, LIP[:, 3], 1.0]
    pre, post = E[I[0] - 3], E[(I[-1] + 3) % len(P)]                                                                  # the curve leaves both ends in the old direction
    Q = np.array([tuple(v) for v in T.smooth_path([tuple(v) for v in np.vstack([pre, C, post])], 12)])
    i0, i1 = [int(np.argmin(np.linalg.norm(Q - e, axis=1))) for e in (E[I[0]], E[I[-1]])]
    Q = Q[i0:i1 + 1]
    q = np.r_[0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1))]
    qc = np.array([q[int(np.argmin(np.linalg.norm(Q - c, axis=1)))] for c in C])
    E1 = np.stack([np.interp(s * q[-1], q, Q[:, i]) for i in range(3)], 1)
    k[I] = np.interp(s * q[-1], qc, kc)
    # foot of the wall: straight down from the edge of the door to the plane of the flange, towards the pillar it goes over to the old depth
    y = np.interp(P[I, 2], *zip(*ROOT))
    past = np.maximum.accumulate(P[I, 0]) > .53
    y[past] = ROOT[-1][1]
    w = _st((s - .80) / .18)
    old = R[I].copy()
    d = (P[I, 1] - y) / np.maximum(N[I, 1], .5)
    R1 = P[I] + O[I] * np.array([.0030 + max(J[i][1], 2e-5) for i in I])[:, None] - N[I] * d[:, None]
    R1 = R1 * (1 - w[:, None]) + old * w[:, None]
    c = np.flatnonzero((P[I, 0] > .755) & (P[I, 0] < .815) & (P[I, 2] > .87))
    for _ in range(12):                                                                                               # round the corner in one curve
        R1[c] = (R1[c - 1] + R1[c] * 2 + R1[c + 1]) / 4
    R[I], E[I] = R1, E1
    T_ = np.gradient(E[I], axis=0)
    T_ /= np.linalg.norm(T_, axis=1, keepdims=True)
    u = R[I] - E[I]
    u -= T_ * (u * T_).sum(1, keepdims=True)
    u /= np.linalg.norm(u, axis=1, keepdims=True)
    m = np.cross(T_, u)
    m *= np.sign((m * N[I]).sum(1, keepdims=True))
    e = np.minimum(_st(s / .06), _st((1 - s) / .06))[:, None]                                                         # both ends meet the old frames
    u, m = U[I] * (1 - e) + u * e, M[I] * (1 - e) + m * e
    U[I], M[I] = [v / np.linalg.norm(v, axis=1, keepdims=True) for v in (u, m)]
    front = np.zeros(len(P), bool)
    front[I] = True
    _LIPS["f"] = E, U, M, R, k, front
    return _LIPS["f"]


def flange_y(x, z):
    """|y| of the diagonal front flange of the lip at (x, z), its side towards the door."""
    if "g" not in _LIPS:
        E, _, _, R, _, f = lip_frames(door_line())
        t = np.linspace(0, 1, 25)[:, None, None]
        G = (R[f] * (1 - t) + E[f] * t).reshape(-1, 3)
        xs, zs = np.linspace(.46, .88, 141), np.linspace(.48, .94, 154)
        A = np.stack(np.meshgrid(xs, zs, indexing="ij"), -1).reshape(-1, 2)
        Y = np.empty(len(A))
        for k in range(0, len(A), 2000):
            d = np.hypot(A[k:k + 2000, None, 0] - G[None, :, 0], A[k:k + 2000, None, 1] - G[None, :, 2])
            n = np.argpartition(d, 8, axis=1)[:, :8]
            w = 1 / (np.take_along_axis(d, n, 1) + 1e-3) ** 2
            Y[k:k + 2000] = (G[n, 1] * w).sum(1) / w.sum(1)
        _LIPS["g"] = xs, zs, Y.reshape(len(xs), len(zs))
    xs, zs, Y = _LIPS["g"]
    x, z = np.broadcast_arrays(np.asarray(x, float), np.asarray(z, float))
    a, b = np.clip((x - xs[0]) / (xs[1] - xs[0]), 0, len(xs) - 1.001), np.clip((z - zs[0]) / (zs[1] - zs[0]), 0, len(zs) - 1.001)
    i, j = a.astype(int), b.astype(int)
    a, b = a - i, b - j
    return (Y[i, j] * (1 - a) + Y[i + 1, j] * a) * (1 - b) + (Y[i, j + 1] * (1 - a) + Y[i + 1, j + 1] * a) * b


def inside_flange(x, z, gap=.0025):
    """Largest |y| a part of the dashboard may have at (x, z) to stay inside the front flange of the lip; free behind its edge."""
    if "h" not in _LIPS:
        E, _, _, R, _, f = lip_frames(door_line())
        i = np.flatnonzero(f)
        i = np.roll(i, -int(np.flatnonzero(~f[i - 1])[0]))
        _LIPS["h"] = region([tuple(v) for v in np.vstack([E[i][:, [0, 2]], [(.86, .95), (.40, .95), (.40, .50)]])], "XZ")
    x, z = np.broadcast_arrays(np.asarray(x, float), np.asarray(z, float))
    d = _LIPS["h"](np.stack([x.ravel(), np.zeros(x.size), z.ravel()], 1)).reshape(x.shape)
    return flange_y(x, z) - .0018 - gap + 1.5 * np.maximum(0, d - .0020)


def _pt(sheet, x, z, plane="XZ", n=6):
    """Point and normal of a sheet at (x, z) or (x, y): inverse-distance mean of the nearest vertices."""
    ax = {"XZ": (0, 2), "XY": (0, 1)}[plane]
    d = np.hypot(sheet.V[:, ax[0]] - x, sheet.V[:, ax[1]] - z)
    i = np.argsort(d)[:n]
    w = 1 / (d[i] + 1e-5)
    w /= w.sum()
    p = (sheet.V[i] * w[:, None]).sum(0)
    q = (sheet.N[i] * w[:, None]).sum(0)
    q /= np.linalg.norm(q)
    # slide along the tangent plane to the exact spot
    if plane == "XZ":
        dx, dz = x - p[0], z - p[2]
        dy = -(q[0] * dx + q[2] * dz) / (q[1] if abs(q[1]) > .1 else .1)
        p = p + [dx, dy, dz]
    else:
        dx, dy = x - p[0], z - p[1]
        p = p + [dx, dy, -(q[0] * dx + q[1] * dy) / q[2]]
    return p, q


def screw(name, p, n, r, asm, mat="steel_dark", h=.0022, slot=True):
    """Oval-head cross-slot screw seen from outside: head on the surface, axis n."""
    p, n = np.array(p, float), np.array(n, float)
    lib.lathe(name, [(0, h), (r * .45, h * .93), (r * .8, h * .6), (r, 0), (r, -.001), (0, -.001)], origin=p, axis=n, seg=20,
              mat=mat, asm=asm)
    if slot:
        a = np.cross(n, [0, 0, 1.0]) if abs(n[2]) < .9 else np.cross(n, [1.0, 0, 0])
        a /= np.linalg.norm(a)
        b = np.cross(n, a)
        for u, w in ((a, b), (b, a)):
            c = p + n * (h * .93)
            q = [c + u * i * r * .55 + w * j * r * .10 + n * k * .0004 for k in (-1, 1) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            lib.loft(name + "_slot", [[tuple(v) for v in q[:4]], [tuple(v) for v in q[4:]]], mat="enamel_black", asm=asm)


def hexhead(name, p, n, af, asm, mat="zinc", h=.005, washer=0.0, lug=0.0):
    """Hexagon-head bolt (af - across flats) with an optional washer radius. lug: room for a cable lug between washer and head."""
    p, n = np.array(p, float), np.array(n, float)
    t = .0015 if washer else 0
    if washer:
        lib.cyl(name + "_w", p, p + n * t, washer, seg=20, mat=mat, asm=asm)
    lib.lathe(name, [(0, h), (af * .46, h), (af / math.sqrt(3), h * .82), (af / math.sqrt(3), 0), (0, 0)], origin=p + n * (t + lug), axis=n,
              seg=6, mat=mat, asm=asm, smooth=25)


# ------------------------------------------------------------------------------------------------ shell
def build_shell():
    a = Asm("body_shell", "Body shell", "body", info={"Construction": "Steel unibody, hot-dip galvanized"}, out=(0, 0, 1))
    lower = lambda P: (P[:, 2] < 1.0) | (np.abs(P[:, 1]) > .30)                                 # noqa: E731
    turn = lambda P: np.where(P[:, 0] < .4450, .0028 + .0112 * np.clip((np.abs(P[:, 1]) - .2800) / .0080, 0, 1), .014)                       # noqa: E731
    # openings in the cowl for the wiper shafts and the washer nozzles
    small = lambda P: np.min([np.hypot(P[:, 0] - x, P[:, 1] - y) - r for r, Q in ((.0118, C.P_WIPER), (.0078, C.P_JET)) for x, y in Q], 0) + 9 * (P[:, 2] < .85)          # noqa: E731
    K.shell().without(small).without(lambda P: K.torsion(P, .0312)).solid("shell_skin", PAINT, a, thick=.0011, flange=turn, inner=INNER,
                                   flange_if=lambda P: (lower(P) | ((P[:, 0] > 1.08) & (P[:, 0] < 1.57))) & (small(P) > .003) & (K.torsion(P, .0312) > .003))
    # door sills between the wheel arches, 801-30/31
    for sd, s, _ in SIDES:
        q = K.skin("R").cut(lambda P: P[:, 2] - Z_SILL + .001).cut(lambda P: .39 - P[:, 0]).cut(lambda P: P[:, 0] - 1.90)
        q = q.without(K.arches).without(lambda P: K.torsion(P, .0312))
        m_sheet(q, s).solid("sill_" + sd, PAINT, a, thick=.0012, flange=.018, inner=INNER, flange_if=lambda P: K.torsion(P, .0312) > .003)
    # drip rail: black anodised strip on the roof edge from the pillar foot to the engine lid's corner, 801-20/19
    t, v, G = S.grid()
    j = int(np.argmin(np.abs(v - 3)))
    i = np.flatnonzero((t >= 4.10) & (t <= 8.02))
    P = G[i, j]
    T = np.gradient(P, axis=0)
    T /= np.linalg.norm(T, axis=1, keepdims=True)
    up = G[i, j - 2] - P
    N = np.cross(T, up)
    N /= np.linalg.norm(N, axis=1, keepdims=True)
    N[N[:, 1] < 0] *= -1
    N = N * .55 + np.array([0, .8, .1])
    N /= np.linalg.norm(N, axis=1, keepdims=True)
    O = np.cross(N, T)
    O /= np.linalg.norm(O, axis=1, keepdims=True)
    O[O[:, 2] < 0] *= -1
    prof = [(-.0050, -.004), (-.0050, .0042), (-.0036, .0070), (-.0016, .0078), (-.0008, .0060), (.0012, .0036), (.0034, .0030),
            (.0046, .0010), (.0046, -.004)]
    line = (P, N, O)
    for sd, s, _ in SIDES:
        bead("drip_rail_" + sd, m_line(line, s), prof, PAINT, a, closed=False)
    return a


# ------------------------------------------------------------------------------------------------ fenders
def build_fenders(shell):
    f = K.fender()
    fl = f.without(grow(K.flap, .0018)).mirror()
    no_lamp = lambda P: np.hypot(P[:, 0] - K.LC[0], P[:, 2] - K.LC[2]) > .16                     # noqa: E731
    out = {}
    for sd, s, nm in SIDES:
        a = Asm("fender_" + sd, "Front fender, " + nm, "body", info={"Attached": "Bolted to the body"}, out=(-.25, s, .35))
        sh = f if s > 0 else fl
        sh.solid("fender_skin_" + sd, PAINT, a, thick=.0011, flange=.016, inner="underseal", flange_if=no_lamp)
        # headlamp casing welded into the fender, D250, 120 deep: 801-30/26
        c, n = np.array(P3(K.LC, s)), np.array([K.LN[0], 0, K.LN[2]])
        lib.lathe("lamp_casing_" + sd, [(.1262, .0005), (.1235, -.002), (.1190, -.012), (.1165, -.060), (.1050, -.100), (.060, -.120),
                                        (0, -.120), (0, -.1212), (.0607, -.1212), (.1060, -.1010), (.1177, -.0605), (.1202, -.012),
                                        (.1240, -.004)], origin=c, axis=n, seg=72, closed=True, mat=PAINT, asm=a)
        out[sd] = a
    # body-coloured piping between fender and body is hidden; the fender bolts (32 x BZ 6,3 x 19) show with the lid open
    row = S.row(2, .3, 2.85, 18)
    for sd, s, nm in SIDES:
        for k in range(1, 17):
            q = {11: 10.48, 12: 12.95, 13: 13.9, 14: 14.7, 15: 15.45, 16: 16.2}.get(k, k)                                        # clear of the strut mount
            p = row[int(q)] * (1 - q % 1) + row[int(q) + 1] * (q % 1)
            hexhead(f"fender_bolt_{sd}{k}", (p[0], s * (p[1] - .020), p[2] - .0230), (0, 0, 1), .010, out[sd], mat=PAINT, washer=.009, h=.0014 if k in (3, 4, 5) else .0030)
    # sealing strap 801-30/4 (25 x 2) on the body flange under the fender, and piping 801-30/5 (bead 5 mm) in the joint
    # between the fender and the cowl
    H = S.row(2, 0, 3, 80)
    x = np.linspace(-.610, .440, 60)
    y, z = np.interp(x, H[:, 0], H[:, 1]), np.interp(x, H[:, 0], H[:, 2])
    joint = edge_line(K.skin("R"), K.cowl, .01)
    for sd, s, nm in SIDES:
        u = Asm("fender_seal_" + sd, "Fender joint seal, " + nm, "body", out=(-.2, s * .7, .5))
        lib.loft("fender_strap_" + sd, [[(q, s * (v + b), w + c) for b, c in ((.0065, -.0224), (.0215, -.0220), (.0215, -.0200), (.0065, -.0204))]
                                        for q, v, w in zip(x, y, z)], mat="rubber", asm=u)
        bead("fender_piping_" + sd, m_line(joint, s), [(-K.g / 2 + (K.g / 2 - .0001) * math.cos(q), -.0026 + .0025 * math.sin(q)) for q in np.linspace(0, 2 * math.pi, 14, endpoint=False)],
             "rubber", u, pick=lambda P: (P[:, 0] > .452) & (P[:, 0] < .792) & (np.abs(P[:, 1]) > .600) & (np.abs(P[:, 1]) < .700) & (P[:, 2] > .85))
    # fuel flap, left fender only: 801-30/12
    a = Asm("fuel_flap", "Fuel filler flap", "body", parent=out["L"], out=(0, -.5, 1))
    K.fender().cut(K.flap).mirror().solid("fuel_flap_skin", PAINT, a, thick=.0011, flange=.008, inner=INNER)
    from . import kit as T
    # hinge across the front end of the flap [F BaT-165 nos. 78, 79, BaT-162 no. 66]: stiffening plate under the flap with a lug at each end, two lugs of the
    # body leaf between them, the torsion spring 801-30/13 in the middle; the leaf is held on the front wall of the well by three screws 14
    hx, hy = .2440, -.6845
    hz = _pt(f, hx, -hy, "XY")[0][2] - .0083
    R_ = [(.2475, .6565), (.2475, .7125)] + [(.2475 + .0420 * math.cos(q), .6845 + .0400 * math.sin(q)) for q in np.linspace(1.10, -1.10, 15)]
    K.fender().cut(region(R_, "XY", where=lambda P: P[:, 2] > .78)).mirror().offset(-.0014).solid("flap_stiffener", PAINT, a, thick=.0011, flange=.0013, inner=INNER)
    for k, (y0, y1) in enumerate(((.0195, .0285), (-.0285, -.0190))):
        lib.ring(f"flap_lug{k}", (hx, hy + y0, hz), (hx, hy + y1, hz), .0047, .0023, seg=28, mat=PAINT, asm=a)
        ym = [hy + y0, hy + y1]
        lib.loft(f"flap_lug_web{k}", [[(hx + u, y, hz + w + (_pt(f, hx + u, -y, "XY")[0][2] - hz - .0026 - w) * q) for u, w, q in ((-.0005, .0046, 0), (.0035, .0030, 0), (.0075, .0052, 1), (.0040, .0058, 1))] for y in ym], mat=PAINT, asm=a, bevel=0)
    lib.cyl("flap_pin", (hx, hy - .0292, hz), (hx, hy + .0292, hz), .0022, seg=18, edge=.0004, mat="zinc", asm=a)
    lib.spring("flap_spring", (hx, hy - .0062, hz), .0052, .0011, .0125, turns=6, axis=(0, 1, 0), mat=PAINT, asm=a)
    zz = lambda x, y: _pt(f, x, -y, "XY")[0][2] - .0040                                           # noqa: E731
    lib.tube("flap_spring_leg", [(hx, hy + .0064, hz + .0052), (hx + .0100, hy + .0066, zz(hx + .0100, hy) + .0002), (hx + .0170, hy + .0060, zz(hx + .0170, hy)), (hx + .0190, hy + .0010, zz(hx + .0190, hy)), (hx + .0165, hy - .0030, zz(hx + .0165, hy))], .0010, seg=10, fillet=.003, mat=PAINT, asm=a)
    # catch under the rear end of the flap: a bridge 38 mm wide that narrows to the bent tongue
    qz = lambda x, y: _pt(f, x, -y, "XY")[0][2] - .0012                                           # noqa: E731
    cz = qz(.400, hy)
    S_ = [(.4035, .0190, None), (.4030, .0165, cz - .0035), (.4005, .0085, cz - .0105), (.3985, .0068, cz - .0140), (.3940, .0062, cz - .0152)]
    lib.loft("flap_catch", [[(x + dx, hy + b, (z if z is not None else qz(x, hy + b)) + dz) for b, dx, dz in ((-w, 0, 0), (w, 0, 0), (w, -.0012, -.0008), (-w, -.0012, -.0008))] for x, w, z in S_], mat=PAINT, asm=a, bevel=.0003)
    t = Asm("fuel_tray", "Fuel filler well", "body", parent=out["L"], out=(0, -.3, 1))
    # well under the flap: from the edge of the opening down to a flat floor square to the neck [E: only its opening is in the sources]
    c = np.array([.325, -.680, .800])
    ring = np.array(K.FLAP_XY)
    m = ring.mean(0)
    k = np.where(ring[:, 1] < m[1], 1 - .0045 / .056, 1 + .0045 / .056)                          # the inner side hangs inside the edge, clear of the inner wing
    fr = np.clip((m[0] - ring[:, 0]) / .0875, 0, 1)[:, None] * [1, 0]                             # the front wall stands upright: it carries the hinge, the washer's filler stands behind it
    L = [m + (ring - m) * np.column_stack([1 + .0085 / .0875 * np.where(ring[:, 1] < m[1], -.4, 1), k])] + [np.array([.3235, .6860]) + (ring - m) * (k + (.930 - k) * fr) for k in (.88, .80, .77)]
    top = np.array([max(_pt(K.skin("R"), *q, "XY")[0][2], .8200) for q in L[0]]) - .0195
    flat = lambda q: c[2] - .0106 - .25 * (q[:, 1] - .680)                                        # noqa: E731
    # a lip runs out from the wall under the folded edge of the opening, so that nothing shows between them; it follows the skin every 3 mm
    G = np.stack([np.column_stack([q[:, 0], -q[:, 1], z]) for q, z in zip([ring] + L, (top, top, top * .35 + (flat(L[1]) + .004) * .65, flat(L[2]) + .0035, flat(L[3])))])
    nx = np.roll(G, -1, 1)
    G = np.concatenate([(G[:, i] + (nx[:, i] - G[:, i]) * t_)[:, None] for i in range(len(ring))
                        for t_ in np.linspace(0, 1, 1 + int(np.hypot(*(np.roll(ring, -1, 0)[i] - ring[i])) / .003), endpoint=False)], 1)
    G[0, :, 2] = [max(_pt(K.skin("R"), x, -y, "XY")[0][2], .8200) - .0162 for x, y, _ in G[0]]
    G[0, :, :2] = [.3235, -.6860] + (G[0, :, :2] - [.3235, -.6860]) * [1 + .0028 / .0875, 1 + .0028 / .056]
    G = np.concatenate([G, G[:, :1]], 1)
    cy, cz = FUEL_CABLE[5][1:]
    Sheet.patch(G, np.broadcast_to(np.array([0, 0, 1.0]), G.shape)).without(lambda P: np.where(P[:, 0] > c[0], np.hypot(P[:, 1] - cy, P[:, 2] - cz), 1) - .0050).solid("fuel_well_wall", INNER, t, thick=.0010, flange=.0004)
    ax = np.array([0, -.25, 1]) / math.hypot(.25, 1)
    ey = np.array([0, 1, .25]) / math.hypot(.25, 1)
    T.pl("fuel_well_floor", [((x - c[0]), (-y - c[1]) * math.hypot(.25, 1)) for x, y in L[3][::-1]], c - ax * .0106, (1, 0, 0), ey, -.0010, 0, holes=[lib.circle2d(0, 0, .0362, 40), (WELL_DRAIN, 0, .0068), (C.P_WASH_LID[0] - c[0], (C.P_WASH_LID[1] - c[1]) * math.hypot(.25, 1), .0152)], n=ax, mat=INNER, asm=t, bevel=0)         # the lip of the sleeve 201-00/15 sits in it
    # body leaf of the hinge on the front wall of the well
    T.pl("flap_leaf", [(-.0185, 0), (-.0185, -.0100), (-.0225, -.0140), (-.0225, -.0330), (.0225, -.0330), (.0225, -.0140), (.0185, -.0100), (.0185, 0), (.0085, 0), (.0085, -.0085), (-.0085, -.0085), (-.0085, 0)],
         (.2424, hy, hz), (0, 1, 0), (0, 0, 1), 0, .0014, n=(1, 0, 0), mat=PAINT, asm=t, bevel=.0002)
    for k, (y0, y1) in enumerate(((.0088, .0185), (-.0180, -.0078))):
        lib.ring(f"flap_leaf_lug{k}", (hx, hy + y0, hz), (hx, hy + y1, hz), .0047, .0023, seg=28, mat=PAINT, asm=t)
    for k, (u, w) in enumerate(((-.0150, -.0200), (.0150, -.0200), (0, -.0270))):
        T.allen(f"flap_screw{k}", (.2438, hy + u, hz + w), (1, 0, 0), .0042, t, h=.0030, L=.0060)
    # latch 801-30/24 (W39) with buffer 25 (16 x 19); its place under the rear edge of the flap is an estimate [E]
    q, _ = _pt(f, .384, .680, "XY")
    lib.box("flap_latch", .374, .394, -.6995, -.6605, q[2] - .062, q[2] - .0215, mat="zinc", asm=t, bevel=.0015)
    lib.cyl("flap_buffer", (.384, -.680, q[2] - .0215), (.384, -.680, q[2] - .0046), .008, seg=24, edge=.002, mat="rubber", asm=t)
    return out


# ------------------------------------------------------------------------------------------------ lids
def build_hood():
    a = Asm("hood", "Front hood", "body", info={"Opens": "Forward hinged at the windshield, luggage and fuel tank below"},
            out=(-.2, 0, 1))
    src = K.skin("B", True)
    sh = src.cut(grow(K.hood, -K.g))
    # flat hem at the rear edge: the lid turns about a pivot 50 mm below it and has to pass the edge of the cowl
    hem = lambda P: np.where(np.abs(P[:, 1]) < .592, .011 - .0086 * np.clip((P[:, 0] - .4180) / .0140, 0, 1), .011)                                                 # noqa: E731
    sh.without(cowl.notch).solid("hood_skin", PAINT, a, thick=.0010, flange=hem, inner=INNER)
    # stamped inner frame: one rim round a single large opening, its inner edge raised to the skin [F BaT-165 nos. 243, 244]
    rim = src.cut(grow(K.hood, -.016))
    op = region(round_poly([(-.633, -.3577, .060), (-.199, -.4215, .050), (.213, -.4120, .055), (.213, .4120, .055), (-.199, .4215, .050), (-.633, .3577, .060)], .05, 9), "XY")
    pl = region(round_poly([(-.7330, -.1080), (-.7330, .1200), (-.6530, .1080), (-.6530, -.0960)], .010, 5), "XY")                    # field of the lock
    pr = region(round_poly([(.2700, .3750), (.2700, .4850), (.3530, .4850), (.3530, .3650)], .012, 5), "XY", sym=True)               # field of the lamp, empty on the left
    st = lambda u: np.clip(u, 0, 1) ** 2 * (3 - 2 * np.clip(u, 0, 1))                          # noqa: E731
    V = rim.V
    q = .0125 * st((.022 - op(V)) / .020) + .0030 * st(.5 - pl(V) / .008) - .0025 * st(.5 - pr(V) / .008)
    fr = rim.offset(-.016 + q).flip().without(op)
    oval = lambda x, y, a_, b_: (lambda P: (np.hypot((P[:, 0] - x) / a_, (P[:, 1] - y) / b_) - 1) * min(a_, b_))                      # noqa: E731
    for h in (oval(-.643, .020, .0070, .0085), oval(-.643, -.014, .0070, .0085), oval(-.658, .158, .0080, .0105), oval(-.658, -.150, .0080, .0105)):
        fr = fr.without(h)
    for (x0, y0), (x1, y1) in (((-.617, .410), (-.566, .417)), ((-.515, .426), (-.466, .433)), ((-.134, .470), (-.089, .468)), ((.147, .461), (.200, .461))):
        fr = fr.without(region(round_poly([(x0, y0 - .0045), (x1, y1 - .0045), (x1, y1 + .0045), (x0, y0 + .0045)], .004, 4), "XY", sym=True))
    for x0, y0, y1 in ((.262, -.025, .025), (.345, .231, .280), (.345, -.280, -.231)):
        fr = fr.without(region(round_poly([(x0 - .0040, y0), (x0 + .0040, y0), (x0 + .0040, y1), (x0 - .0040, y1)], .0035, 4), "XY"))
    fr = fr.without(region(round_poly([(.2885, .4110), (.3300, .4110), (.3300, .4670), (.2885, .4670)], .006, 4), "XY"))                # for the lamp 997 632 201 00
    fr = fr.without(grow(cowl.notch, .0048))
    fr.solid("hood_frame", INNER, a, thick=.0010, flange=.0135, flange_if=lambda P: K.hood(P) > -.0260)
    build_crest(a)
    boot_lamp(a, src)
    return a


def boot_lamp(hood, src):
    """803-00: light of the luggage compartment 997 632 201 00, 75 x 53 [P], two screws, at the right end of the rear rail [F BaT-165 no. 244, BaT-162 no. 162]."""
    from . import kit as T
    a = Asm("boot_lamp", "Luggage compartment light", "electrics", parent=hood, out=(0, 0, -1))
    p, n = _pt(src, .3090, .4390, "XY")
    O = p - n * .0189
    u = np.cross(n, [1.0, 0, 0])
    u /= np.linalg.norm(u)
    if u[1] < 0:
        u = -u
    v = np.cross(u, n)
    if v[0] < 0:
        v = -v
    F = [(-.0260, -.0265), (.0260, -.0265), (.0300, -.0110), (.0375, -.0070), (.0375, .0060), (.0280, .0120), (.0130, .0250), (-.0130, .0250), (-.0280, .0120), (-.0375, .0060), (-.0375, -.0070), (-.0300, -.0110)]
    S = [(-.0230, -.0240), (.0230, -.0240), (.0255, -.0060), (.0215, .0100), (.0110, .0205), (-.0110, .0205), (-.0215, .0100), (-.0255, -.0060)]
    ax = dict(n=-n, asm=a)
    T.pl("boot_lamp_base", F, O, u, v, 0, .0022, r=.004, mat="plastic_white", holes=[(-.0320, -.0005, .0018), (.0320, -.0005, .0018)], **ax)
    T.pl("boot_lamp_case", [(-.0240, -.0170), (.0240, -.0170), (.0240, .0170), (-.0240, .0170)], O, u, v, -.0125, .0010, r=.003, mat="plastic_white", **ax)
    T.pl("boot_lamp_plate", [(-.0190, -.0190), (.0190, -.0190), (.0190, .0070), (-.0190, .0070)], O, u, v, .0014, .0027, r=.002, mat="steel", **ax)
    # clear cover, higher at the front edge
    Q = lib.fillet2d(S, .003, 4)
    sec = []
    for k, (g, h) in enumerate(((1.0, .0022), (1.0, .0085), (.94, .0118), (.80, .0128))):
        sec.append([tuple(O + u * (x * g) + v * (-.004 + (y + .004) * g) - n * (h * (1 - .28 * max(0, (y + .006) / .03) * (k > 0)))) for x, y in Q])
    lib.loft("boot_lamp_lens", sec, mat="lamp_clear", asm=a, smooth=40)
    c = O - n * .0066 - v * .0070
    lib.lathe("boot_lamp_bulb", [(0, -.0155), (.0026, -.0140), (.0030, .0140), (0, .0155)], origin=tuple(c), axis=tuple(u), seg=20, mat="lamp_clear", asm=a)
    for k in (-1, 1):
        lib.cyl(f"boot_lamp_cap{k:+d}", tuple(c + u * k * .0125), tuple(c + u * k * .0170), .0034, seg=16, mat="brass", asm=a)
        T.pl(f"boot_lamp_spring{k:+d}", [(-.0035, .0022), (.0035, .0022), (.0035, .0095), (-.0035, .0095)], O - v * .0070 + u * k * .0174, v, -n, -.0004, .0004, mat="steel", asm=a)
        screw(f"boot_lamp_screw{k:+d}", O + u * k * .0320 - v * .0005 - n * .0022, -n, .0032, a, mat="steel")
        lib.cyl(f"boot_lamp_shank{k:+d}", tuple(O + u * k * .0320 - v * .0005 - n * .0020), tuple(O + u * k * .0320 - v * .0005 + n * .0095), .0014, seg=12, mat="steel", asm=a)


def build_crest(hood):
    """810-00/1: enamelled crest 70 x 50 on a pad, two nuts below."""
    a = Asm("hood_crest", "Hood crest", "body", parent=hood, out=(-.3, 0, 1))
    src = K.skin("B", True)
    c, n = _pt(src, -.672, 0.0, "XY", 4)
    n = np.array([n[0], 0, n[2]]) / np.hypot(n[0], n[2])
    u = np.array([0, 1.0, 0])                         # to the car's right = to the left for the one looking at it
    w = np.array([n[2], 0, -n[0]])                    # up the hood
    if w[2] < 0:
        w = -w
    crest(a, c, u, w, n, .035, .0255)


def crest(a, c, u, w, n, H, B, pre="", k0=1.0, pad=True):
    """Coat of arms at c: u - to the left of the viewer, w - up, n - toward the viewer; half height H, half width B, relief scale k0."""
    def shield(k=1.0):
        q = [(-1, .72), (-.86, .86), (-.60, .93), (-.30, .95), (0, 1.0), (.30, .95), (.60, .93), (.86, .86), (1, .72), (1.0, .2),
             (.93, -.25), (.72, -.62), (.40, -.87), (0, -1.0), (-.40, -.87), (-.72, -.62), (-.93, -.25), (-1.0, .2)]
        return [(x * B * k, z * H * k) for x, z in q]

    def plate(name, pts, h0, h1, mat, bulge=.0022):
        """prism on the curved badge: height grows to the middle."""
        def at(x, z, h):
            r2 = (x / B) ** 2 + (z / H) ** 2
            return tuple(c + u * x + w * z + n * (h + bulge * (1 - min(r2, 1))) * k0)
        import bmesh
        bm = bmesh.new()
        top = [bm.verts.new(at(x, z, h1)) for x, z in pts]
        bot = [bm.verts.new(at(x, z, h0)) for x, z in pts]
        cx, cz = np.mean(pts, 0)
        vc = bm.verts.new(at(cx, cz, h1))
        vb = bm.verts.new(at(cx, cz, h0))
        m = len(pts)
        for i in range(m):
            j = (i + 1) % m
            bm.faces.new((top[i], top[j], vc))
            bm.faces.new((bot[j], bot[i], vb))
            bm.faces.new((bot[i], bot[j], top[j], top[i]))
        return lib.obj_from_bm(pre + name, bm, mat=mat, asm=a, smooth=35)
    if pad:
        plate("crest_pad", shield(1.06), .0002, .0014, "rubber")
    plate("crest_body", shield(1.0), .0010, .0036, "gold")
    # quarters: red-black stripes upper left / lower right (as seen), antlers in the other two
    def quarter(sx, sz):
        pts = [(sx * .06 * B, sz * (.74 if sz > 0 else .06) * H)]
        return pts
    for sx, sz in ((1, 1), (-1, -1)):
        for k in range(3):
            z0 = (.62 - k * .24) if sz > 0 else (-.16 - k * .24)
            z1 = z0 - .13
            f = lambda z: (.86 if z > -.2 else .86 - (-.2 - z) * .95)                              # noqa: E731
            x0 = .10 if not (abs(z0) < .42) else .44
            q = [(sx * x0 * B, z0 * H), (sx * f(z0) * B, z0 * H), (sx * f(z1) * B, z1 * H), (sx * x0 * B, z1 * H)]
            plate(f"crest_stripe{sx}{sz}{k}", q, .003, .0042, "enamel_red" if k % 2 == 0 else "enamel_black")
    for sx, sz in ((-1, 1), (1, -1)):
        for k in range(3):
            z0 = (.60 - k * .20) if sz > 0 else (-.18 - k * .20)
            f = .82 if z0 > -.2 else .82 - (-.2 - z0) * .95
            x0 = .10 if not (abs(z0) < .42) else .46
            q = [(sx * x0 * B, z0 * H), (sx * f * B, (z0 + .03) * H), (sx * f * B, (z0 - .02) * H), (sx * x0 * B, (z0 - .05) * H)]
            plate(f"crest_antler{sx}{sz}{k}", q, .003, .0041, "enamel_black")
    plate("crest_top", [(-.72 * B, .70 * H), (-.72 * B, .84 * H), (.72 * B, .84 * H), (.72 * B, .70 * H)], .003, .0040, "gold")
    inner = [(x * .40, z * .44 + .02 * H) for x, z in shield(1.0)]
    plate("crest_heart", inner, .003, .0050, "gold")
    horse = [(-.10, -.26), (-.02, -.10), (-.14, .02), (-.16, .16), (-.06, .30), (.02, .33), (.10, .24), (.04, .18), (.10, .06), (.20, .10),
             (.14, -.04), (.10, -.14), (.14, -.28), (.06, -.28), (.02, -.16), (-.02, -.28)]
    plate("crest_horse", [(x * B, (z + .02) * H) for x, z in horse], .0045, .0058, "enamel_black", .0022)


def build_lid():
    a = Asm("engine_lid", "Engine lid", "body", info={"Grille": "Cooling air for the engine enters here"}, out=(.35, 0, 1))
    src = K.skin("B")
    sh = src.cut(grow(K.lid, -K.g))
    sh.without(K.grille).solid("lid_skin", PAINT, a, thick=.0010, inner=INNER,
                               flange=lambda P: .0035 + .0085 * np.clip((P[:, 0] - 2.662) / .020, 0, 1))              # low front lip: a deeper one catches the cowl when the lid swings up
    # its opening is narrower than the grille: the end nuts of the grille sit on a flange 8 cm wide [F BaT-162 no. 217, BaT-165 no. 279]
    fr = src.cut(grow(K.lid, -.017)).without(inter(grow(K.grille, .004), lambda P: np.abs(P[:, 1]) - .362)).offset(-.017).flip()
    pk = region(round_poly([(2.965, .04), (3.105, .04), (3.105, .335), (2.965, .375)], .04, 8), "XY", sym=True)
    fr.without(pk).solid("lid_frame", INNER, a, thick=.0010, flange=.0145)
    # grille 803-05/6: black frame, 14 fins standing proud of the skin, lengthwise stays
    v = Asm("lid_grille", "Engine lid grille", "body", parent=a, out=(.3, 0, 1))
    P, N, O = edge_line(src, K.grille, .010, pick=lambda q: -abs(q[:, 0].mean() - 2.80))
    bead("grille_frame", (P, N, O), [(-.0025, .0004), (-.0020, .0024), (.0010, .0032), (.0060, .0026), (.0070, .0010), (.0070, -.012),
                                     (.0048, -.012), (.0045, .0002)], "plastic_black", v)
    hole = grow(K.grille, -.004)
    for k in range(14):
        x = 2.7055 + k * .01485
        s = src.cut(hole).cut(half(0, x)).cut(half(0, x + .0050, -1))
        s.offset(.0052).solid(f"grille_fin{k}", "plastic_black", v, thick=.0014, flange=.0135)
        if k < 13:
            s = src.cut(hole).cut(half(0, x + .0085)).cut(half(0, x + .0105, -1))
            s.offset(-.0090).solid(f"grille_low{k}", "plastic_black", v, thick=.0014, flange=.004)
    for y in (-.40, -.24, -.08, .08, .24, .40):
        src.cut(hole).cut(half(1, y - .004)).cut(half(1, y + .004, -1)).offset(-.0065).solid(f"grille_stay{y:+.2f}", "plastic_black", v, thick=.0018, flange=.008)
    grille_mesh(src, hole, v)
    build_badge(a, src)
    return a


def grille_mesh(src, hole, asm):
    """Expanded metal under the fins [F photo 79]: zigzag strands 1.6 wide, diamonds about 16 x 15."""
    V = src.V[hole(src.V) < 0]
    mon = lambda x, y: np.stack([(x - 2.8) ** i * y ** (2 * j) for i in range(4) for j in range(4)], -1)       # noqa: E731
    co = np.linalg.lstsq(mon(V[:, 0], V[:, 1]), V[:, 2], rcond=None)[0]
    vs, fs = [], []
    y = np.arange(-.448, .4481, .008)
    for r in range(28):
        x = 2.700 + r * .00745 + .0037 * np.where((np.arange(len(y)) + r) % 2, 1, -1)
        P = np.stack([x, y, mon(x, y) @ co - .0130], 1)
        ok = hole(P + [0, 0, .013]) < -.001
        for i in np.flatnonzero(ok[:-1] & ok[1:]):
            d = P[i + 1] - P[i]
            w = np.array([-d[1], d[0], 0]) / np.hypot(d[0], d[1]) * .0008
            n = len(vs)
            for q in (P[i], P[i + 1]):
                vs += [q - w, q + w, q + w - [0, 0, .0012], q - w - [0, 0, .0012]]
            fs += [(n + a, n + (a + 1) % 4, n + 4 + (a + 1) % 4, n + 4 + a) for a in range(4)] + [(n, n + 3, n + 2, n + 1), (n + 4, n + 5, n + 6, n + 7)]
    bm = bmesh.new()
    vv = [bm.verts.new(tuple(map(float, q))) for q in vs]
    for f in fs:
        bm.faces.new([vv[i] for i in f])
    lib.obj_from_bm("grille_mesh", bm, mat="plastic_black", asm=asm, smooth=0)


# "911 SC": outlines in letter cells, two lines of slab letters as on the car (262 x 46 over all) [F]
# 810-00/2 "911 SC" [F photo 81]: outlines in mm, left edge and upper edge of the plate = 0; 911 is one piece with
# bridges between the digits, SC stands lower and overlaps the last digit
BADGE = [
    [(0, 0), (49, 0), (49, -5), (62.5, -5), (62.5, 0), (95, 0), (95, -5), (108, -5), (108, 0), (141.5, 0), (141.5, -14), (119, -14), (119, -22.5),
     (108, -22.5), (108, -10), (95, -10), (95, -22.5), (62.5, -22.5), (62.5, -10), (49, -10), (49, -22.5), (0, -22.5), (0, -16), (32, -16), (32, -11.5), (0, -11.5)],
    [(120, -15), (190.5, -15), (190.5, -21), (146, -21), (146, -23), (190.5, -23), (190.5, -38.5), (120, -38.5), (120, -31.5), (160, -31.5), (160, -28.5), (120, -28.5)],
    [(191.7, -15), (262, -15), (262, -22), (213, -22), (213, -31.5), (262, -31.5), (262, -38.5), (191.7, -38.5)]]


def build_badge(lid, src):
    a = Asm("lid_badge", "Model badge", "body", parent=lid, out=(.5, 0, 1))
    cx, cy = 2.993, .0                                   # just below the grille, a little left of the plate's middle [F]
    p, n = _pt(src, cx, .001, "XY", 6)
    n = np.array([n[0], 0, n[2]]) / np.hypot(n[0], n[2])
    w = np.array([-n[2], 0, n[0]])                       # up the lid
    if w[2] < 0:
        w = -w
    u = np.array([0, 1.0, 0])                            # to the right for the one standing behind the car
    for k, o in enumerate(BADGE):
        q = [(-.131 + y / 1000, z / 1000 + .0193) for y, z in o]
        ob = lib.prism(f"badge_{k}", q, plane="XY", d0=0, d1=.0034, bevel=.0004, mat="trim_black", asm=a)
        if ob:
            for vtx in ob.data.vertices:
                x, y, z = vtx.co
                P0 = p + u * x + w * y
                drop = _sag(src, P0[0], P0[1], P0[2], n)
                vtx.co = tuple(P0 + n * (z + drop + .0002))
    return a


def _sag(src, x, y, z, n):
    """Height of the skin over the badge plane at (x, y)."""
    p, q = _pt(src, x, y, "XY", 6)
    return (p[2] - z) * n[2] / max(q[2] * n[2] + q[0] * n[0], .2) * 1.0


# ------------------------------------------------------------------------------------------------ doors
def door_outer():
    return K.skin("R").cut(grow(K.door, -K.g))


DOOR_BOLTS = ((.9550, .7930), (.9790, .7930), (1.0220, .6140), (1.0500, .6140),                                        # grab handle
              (1.0850, .6050), (1.0850, .6850), (1.1900, .6050), (1.1900, .6850), (1.4100, .6350), (1.5400, .6350))  # window lifter 804-10/13


FRAME_FOOT = ((.8800, .8000), (.9050, .7700))                                                                       # screws 804-15/4 at the front lower end of the window frame [S]


MIRROR_BOLTS = ((.6930, .8280), (.7510, .8280))                                                                      # two holes and a slot for the wires in 809-10/11, 12 [S]
_mslot = round_poly([(.7060, .8330), (.7300, .8330), (.7300, .8440), (.7060, .8440)], .0054, 6)


def mirror_holes(sh, grow_=0.0):
    """Holes under the foot of the outside mirror."""
    return punch(sh, [(x, z, .0076 + 2 * grow_) for x, z in MIRROR_BOLTS] + [_mslot])


def no_dish(o, inn):
    """The inner panel does not follow the dish under the outside handle: 70 mm inside the skin that dish would fold it. There it goes on as smooth as around."""
    x, z = o.V[:, 0], o.V[:, 2]
    r = np.maximum(np.abs(x - 1.575) / .165, np.abs(z - .745) / .100)
    ring = (r > 1) & (r < 1.45) & (x < 1.70)
    t = lambda a, b: np.stack([a ** i * b ** j for i in range(4) for j in range(4 - i)], 1)                            # noqa: E731
    M = t((x - 1.575) / .2, (z - .745) / .12)
    w = np.clip((1.12 - r) / .12, 0, 1)[:, None]
    w = w * w * (3 - 2 * w)
    fit = lambda A: M @ np.linalg.lstsq(M[ring], A[ring], rcond=None)[0]                                              # noqa: E731
    N = inn.N * (1 - w) + fit(inn.N) * w
    return Sheet(inn.V * (1 - w) + fit(inn.V) * w, N / np.linalg.norm(N, axis=1)[:, None], inn.F)


def inner_panel():
    """Stamped inner panel of the right door, seen from the cabin, and its depth under the skin at points P. In front and below it falls off towards the rim [F BaT-162 no. 165]."""
    V = K.skin("R").cut(grow(K.door, -.006))
    V = no_dish(V, V).V
    V = V[V[:, 2] < .876]
    f = lambda x, z: ((x - 1.1) / .6, (z - .6) / .25)                                                                 # noqa: E731
    E = [(i, j) for i in range(6) for j in range(9) if i + j < 10]
    u, v = f(V[:, 0], V[:, 2])
    c, *_ = np.linalg.lstsq(np.stack([u ** i * v ** j for i, j in E], 1), V[:, 1], rcond=None)
    sky = lambda x, z: sum(k * f(x, z)[0] ** i * f(x, z)[1] ** j for k, (i, j) in zip(c, E))                           # noqa: E731
    print(f"[body] fit of the door skin: max {np.abs(sky(V[:, 0], V[:, 2]) - V[:, 1]).max() * 1000:.2f} mm")

    above = region([(.70, .78), (1.80, .78), (1.80, 1.00), (.70, 1.00)], "XZ")

    def depth(x, z):
        D = sky(x, z) - door_face(x, z)
        Q = np.stack([x, np.full_like(x, .7), z], -1).reshape(-1, 3)
        e = -np.minimum(K.door(Q), above(Q)).reshape(x.shape)                                                         # distance from the rim; the top edge under the glass is none
        back = _st((x - np.interp(z, [.34, .398, .5, .595, .72, .85], [1.500, 1.545, 1.587, 1.625, 1.677, 1.7145]) + .100) / .050)      # the rear face is as wide as the door is thick [F 164]
        w = np.maximum(back, _st((e - .014) / (.024 + .016 * _st((z - .355) / .050))))
        r = np.minimum(.070, .92 * D)
        return r + (D - r) * w
    X, Z = np.meshgrid(np.arange(.490, 1.7341, .006), np.arange(.330, .8741, .006), indexing="ij")
    y = lambda x, z: sky(x, z) - depth(x, z)                                                                           # noqa: E731
    G = np.stack([X, y(X, Z), Z], -1)
    h = .0015
    N = np.stack([(y(X + h, Z) - y(X - h, Z)) / (2 * h), -np.ones_like(X), (y(X, Z + h) - y(X, Z - h)) / (2 * h)], -1)
    sh = Sheet.patch(G, N).cut(grow(K.door, -.013)).cut(half(2, .872, -1))
    m = K.door(sh.V) > -.017
    sh.N[m] = np.array([0, -1.0, 0])                                                                                  # the flange goes straight across the car
    return sh, depth


PLUGS = ((.6840, .8320), (.6840, .8030), (.7350, .4400))                                                             # 804-00/12 in the rear face, |y| and z [F BaT-162 no. 163, 164, BaT-165 no. 219]
PLUGS_F = ((.6400, .8090), (.6600, .8440))                                                                           # and in the inner face beside the front end of the top roll, x and z [F BaT-162 no. 165, 166]
LOCK_SCREWS = ((.0300, -.0030), (.0238, .0700), (-.0104, -.0290))                                                   # 804-05/25 from the shaft of the lock: inboard, up [F BaT-162 no. 163, 164]
_REAR = {}


def lock_axis(s=1):
    """Shaft of the lock's cam: point on the wall of the lock pillar in the middle of the claw's bay, directions inboard, up along the edge, forward."""
    from . import tub
    p0, ex, ey, ez = tub.striker_frame(door_line(), s)
    return p0 + ex * .0150 - ey * .0003, ex, ey, ez


def rear_wall():
    """Rear face of the right door: its own sheet, because it is pressed. A flat raised panel round the lock, lower flank along the inner edge, groove along the outer one
    [F BaT-162 no. 163, 164, BaT-165 no. 219]; the step is drawn shallower than it looks there, the gap to the pillar is only 17 mm.
    Gives the sheet with its holes and x(|y|, z) of the face."""
    if _REAR:
        return _REAR["sheet"], _REAR["x"]
    sh, depth = inner_panel()
    L = max(sh.loops(), key=len)
    V = sh.V[L]
    V = V[(V[:, 0] > 1.45) & (V[:, 2] > .385) & (V[:, 2] < .871)]
    V = V[np.argsort(V[:, 2])]
    xr, y0 = [(lambda z, k=k: np.interp(z, V[:, 2], V[:, k])) for k in (0, 1)]
    y1 = lambda z: y0(z) + depth(np.asarray(xr(z), float), np.asarray(z, float)) - .0110                               # noqa: E731
    c, ex, ey, ez = lock_axis()
    h = .017
    for _ in range(12):
        q = c + ez * h
        h += (q[0] - float(xr(q[2])) - .0015) / -ez[0]
    q = c + ez * h
    scr = [(q + ex * u + ey * v)[1:] for u, v in LOCK_SCREWS]

    def relief(y, z):
        t, w = y - y0(z), y1(z) - y
        up = _st((z - .581) / .008) * (1 - _st((z - .776) / .008))
        d = np.maximum(np.maximum(.585 - z, z - .780), 0)
        face = .0015 * up - .0028 * (1 - up) * (1 - _st((d - .012) / .036))
        k = _st((t - .012) / .008)
        r = (face * k - .0010 * _st(t / .004) * (1 - k)) * _st((w - .005) / .010) - .0012 * np.clip(1 - np.abs(w - .0065) / .0045, 0, 1) ** 2
        r = r * _st((z - .402) / .020) * (1 - _st((z - .846) / .018))
        for py, pz in PLUGS:                                                                                            # flat under the plugs
            m = 1 - _st((np.hypot(y - py, z - pz) - .0135) / .0050)
            r = r * (1 - m) - .0006 * m
        for py, pz in scr:                                                                                              # the screws sit in dimples
            r = r - .0014 * (1 - _st((np.hypot(y - py, z - pz) - .0066) / .0060))
        return r

    def x(y, z, r=None):
        g = (xr(z + .004) - xr(z - .004)) / .008
        return xr(z) + (relief(y, z) if r is None else r) * np.hypot(1, g) + .00015
    Z = np.linspace(.4010, .8658, 232)
    T_ = np.linspace(0, 1, 56)
    Y = y0(Z)[:, None] * (1 - T_) + y1(Z)[:, None] * T_
    ZZ = np.repeat(Z[:, None], len(T_), 1)
    G = np.stack([x(Y, ZZ), Y, ZZ], -1)
    s = Sheet.patch(G, np.broadcast_to(np.array([1.0, 0, 0]), G.shape))
    for (y, z), r in [((q[1], q[2]), .0200)] + [(p, .0101) for p in PLUGS] + [(p, .0034) for p in scr]:
        o = np.array([float(x(y, z)), y, z])
        s = s.without(lambda P: np.linalg.norm(P - o, axis=1) - r)
    _REAR.update(sheet=s, x=x, q=q, gap=h)
    return s, x


def build_doors():
    R = K.skin("R")
    d = door_outer()
    out = {}
    # inner panel: stamped sheet with the openings of diagram 804-00/1
    holes = [round_poly([(1.115, .440), (1.45, .452), (1.52, .56), (1.115, .590)], .050, 8),
             round_poly([(1.40, .700), (1.60, .705), (1.62, .800), (1.40, .795)], .042, 8),
             round_poly([(.835, .445), (.935, .445), (.935, .545), (.835, .545)], .048, 10),
             round_poly([(.695, .475), (.805, .475), (.805, .585), (.695, .585)], .054, 10),
             round_poly([(.735, .700), (.865, .700), (.865, .815), (.735, .815)], .015, 5),
             round_poly([(1.030, .69), (1.055, .69), (1.055, .81), (1.030, .81)], .010, 5)]
    # behind the trims: spindle of the inner handle with its 2 screws, clips, grab handle, base plate and guide of the window lifter, relay lever, speaker clamps
    dot = lambda x, z, d: round_poly([(x + d / 2 * np.cos(t), z + d / 2 * np.sin(t)) for t in np.linspace(0, 2 * np.pi, 20, endpoint=False)], 0, 1)      # noqa: E731
    small = [(1.1075, .759, .030), (1.005, .566, .020)] + [(x, z, .0202) for x, z in PLUGS_F] + [(x, z, .0210) for x, z in FRAME_FOOT] + [(x, z, .0082) for x, z in ((1.630, .745), (1.575, .610), (.602, .600))] + [(x, z, .0066) for x, z in DOOR_BOLTS] + [(x, z, .0040) for x, z in ((.992, .561), (1.060, .561))] + [(1.650, .838, .0206)]
    inn, depth = inner_panel()
    inn = punch(inn, small)
    for q in holes:
        inn = inn.without(region(q, "XZ"))
    rim = lambda P: np.where((P[:, 2] < .866) & ~((P[:, 0] > 1.5) & (P[:, 2] > .4020)), K.door(P) + .024, -1.0)       # noqa: E731  the rear face is a sheet of its own
    inn = inn + rear_wall()[0]
    bored = lambda P: np.any([np.hypot(P[:, 0] - x, P[:, 2] - z) < q / 2 + .0015 for x, z, q in small], axis=0)      # edges of the bores stay plain, also next to the rim      # noqa: E731
    for sd, s, nm in SIDES:
        a = Asm("door_" + sd, "Door, " + nm, "body", out=(0, s, .05))
        m_sheet(mirror_holes(d), s).solid("door_skin_" + sd, PAINT, a, thick=.0010, flange=.012, inner=INNER,
                                          flange_if=lambda P: ~((P[:, 0] > .672) & (P[:, 0] < .772) & (P[:, 2] > .811) & (P[:, 2] < .855)))
        m_sheet(inn, s).solid("door_inner_" + sd, PAINT, a, thick=.0010, flange=lambda P: depth(P[:, 0], P[:, 2]) - .0110, flange_if=lambda P: (rim(P) > 0) & ~bored(P))
        out[sd] = a
        # weather strip on the outer belt line and the black moulding, 804-05/10 and 13: L1100 x 12
        line = _belt_line(R)
        bead("belt_moulding_" + sd, m_line(line, s), [(-.0070, -.002), (-.0066, .0016), (-.0030, .0034), (.0020, .0036), (.0052, .0026),
                                                       (.0058, -.001), (.0058, -.010), (.0040, -.010), (.0036, -.002)], "trim_black", a, closed=False)
        bead("belt_seal_" + sd, m_line(line, s), oval(.0032, .0052, 10, .0078, -.0055), "rubber", a, closed=False)
        _hinges(a, sd, s)
        build_window(a, sd, s, nm, R)
        build_handle(a, sd, s, nm, d)
        build_mirror(a, sd, s, nm, R)
    return out


def _belt_line(R):
    """Along the upper edge of the door skin, O upward."""
    P, N, O = edge_line(R.cut(K.door), step=.010)              # O points away from the door skin: up
    m = (P[:, 2] > .868) & (P[:, 0] > .615) & (P[:, 0] < 1.701)
    P, N, O = P[m], N[m], O[m]
    i = np.argsort(P[:, 0])
    return P[i], N[i], O[i]


door_front = lambda z: .5275 - .0576 * (z - .332)                                                                   # noqa: E731  front edge of the door skin
HINGE = (.5064, .7500)                                                                                              # axis of the door


def _hinges(a, sd, s):
    """804-00/2: the door half of the hinge is welded to the front face of the door, the pins 4 with bushes 5 [F BaT-162 no. 164]; the bolted half is in tub.py."""
    from . import kit as T
    for k, z in enumerate((.735, .425)):
        x, y = HINGE
        T.pl(f"hinge_plate_{sd}{k}", [(.7140, -.0190), (.7230, -.0340), (.7480, -.0340), (.7480, .0340), (.7230, .0340), (.7140, .0190)], (door_front(z) + .0125, 0, z), (0, s, 0), (0, 0, 1), 0, .0025, n=(-1, 0, 0), r=.006, holes=[lib.rect2d(.7215, .7345, -.0110, .0110, .0060, 5)], mat=INNER, asm=a, bevel=.0005)
        lib.box(f"hinge_{sd}{k}", x, door_front(z) + .0110, s * (y - .0060), s * (y + .0060), z - .0130, z + .0130, mat=INNER, asm=a, bevel=.0015)
        lib.ring(f"hinge_eye_{sd}{k}", (x, s * y, z - .0135), (x, s * y, z + .0135), .0092, .0052, seg=24, mat=INNER, asm=a)
        lib.cyl(f"hinge_pin_{sd}{k}", (x, s * y, z - .0360), (x, s * y, z + .0350), .0050, seg=20, edge=.001, mat="zinc", asm=a)
        lib.cyl(f"hinge_pin_head_{sd}{k}", (x, s * y, z + .0322), (x, s * y, z + .0360), .0075, seg=20, edge=.0008, mat="zinc", asm=a)


# lifter rail: channel open towards the cabin, the rollers of the lifter run in it
RAIL = [(.004, -.0035), (.004, -.0145), (-.0070, -.0145), (-.0070, -.0130), (-.0030, -.0130), (-.0030, -.0050), (-.0270, -.0050), (-.0270, -.0130), (-.0230, -.0130), (-.0230, -.0145), (-.0300, -.0145), (-.0300, -.0035)]


def build_window(door, sd, s, nm, R):
    """804-15/1 black aluminium frame, 805-00/6..9 vent glass and door glass, 804-15/2 guide channel, seals."""
    a = Asm("window_frame_" + sd, "Window frame, " + nm, "body", parent=door, out=(0, .3 * s, 1))
    fr = R.cut(grow(K.frame, -.0005)).without(K.vent).without(K.main).offset(.0020)
    m_sheet(fr, s).solid("frame_" + sd, "trim_black", a, thick=.0018, flange=.021, inner="trim_black")
    # legs of the frame inside the door
    for end, x0, x1, z1 in (("front", 1.0565, 1.010, .60), ("rear", 1.6860, 1.580, .52)):
        p0, _ = _pt(R, x0, .8880)
        p1, n1 = _pt(R, x1, z1)
        q = p1 - n1 * (.045 if end == "front" else .062)
        lib.tube(f"frame_leg_{sd}_{end}", [P3(p0 - [0, .0180, 0], s), P3((p0 + q) / 2 + [0, .012 if end == "front" else .006, 0], s), P3(q, s)], .0085, seg=8, mat="trim_black", asm=a)
    # guide channel (felt) on three sides of the door glass
    P, N, O = edge_line(R, K.main, .008, pick=lambda q: -abs(q[:, 0].mean() - 1.42) - 5 * (len(q) < 60))
    top = lambda q: q[:, 2] > .896                                                                  # noqa: E731
    bead("glass_channel_" + sd, m_line((P, N, O), s), rect(-.001, .0036, -.012, .0002, .001), "rubber", a, pick=top)
    # vent window 805-00/6, 7
    v = Asm("vent_glass_" + sd, "Vent window, " + nm, "body", parent=door, out=(-.3, s, .3))
    m_sheet(R.cut(grow(K.vent, -.0035)).offset(-.0045), s).solid("vent_pane_" + sd, "glass", v, thick=.0040, flange=.0040)
    P, N, O = edge_line(R, K.vent, .008, pick=lambda q: -abs(q[:, 0].mean() - 1.02) - 5 * (len(q) < 40))
    bead("vent_seal_" + sd, m_line((P, N, O), s), rect(-.001, .0062, -.012, .0012, .0018), "rubber", v)
    # door glass 805-00/9 in its lifter rail 805-00/11
    g = Asm("door_glass_" + sd, "Door glass, " + nm, "body", parent=door, out=(0, .35 * s, 1))
    low = region(round_poly([(1.0745, .8930), (1.6715, .8930), (1.654, .8450), (1.057, .8450)], .004, 4), "XZ", where=K.side)
    pane = R.cut(union(grow(K.main, -.0012), low)).offset(-.0070)
    m_sheet(pane, s).solid("door_pane_" + sd, "glass", g, thick=.0040, flange=.0040)
    P, N = zip(*[_pt(R, x, .852) for x in np.linspace(1.085, 1.610, 24)])
    P, N = np.array(P), np.array(N)
    bead("lifter_rail_" + sd, m_line((P, N, np.tile([0, 0, 1.0], (24, 1))), s), RAIL, "zinc", g, closed=False)
    return a


def build_handle(door, sd, s, nm, d):
    """804-00/16: black lever handle 200 x 45 over the recess, the lock button at its rear end [F photo 16, 14]."""
    a = Asm("door_handle_" + sd, "Outer door handle, " + nm, "body", parent=door, out=(0, s, .1))
    z, x0, x1 = .7615, 1.4660, 1.6660
    y = [(_pt(d, x, z)[0][1], x) for x in (x0 + .010, 1.560, x1 - .018)]
    f = lambda x: np.interp(x, [y[0][1], y[2][1]], [y[0][0], y[2][0]])                              # noqa: E731
    secs = []
    for k, (x, h, t, off) in enumerate(((x0, .0050, .0060, .0135), (x0 + .004, .0085, .0100, .0140), (x0 + .016, .0100, .0125, .0155),
                                        (x0 + .050, .0105, .0125, .0205), (1.560, .0110, .0130, .0230), (x1 - .062, .0125, .0145, .0220),
                                        (x1 - .046, .0165, .0185, .0190), (x1 - .024, .0185, .0200, .0185), (x1 - .008, .0165, .0180, .0180),
                                        (x1, .0100, .0110, .0180))):
        c = f(x) + off
        secs.append([(x, s * (c + t * .62 * np.cos(q) * (abs(np.cos(q)) ** -.25 if abs(np.cos(q)) > .02 else 1)),
                      z + h * np.sin(q) * (abs(np.sin(q)) ** -.25 if abs(np.sin(q)) > .02 else 1)) for q in np.linspace(0, 2 * np.pi, 24, endpoint=False)])
    lib.loft("handle_lever_" + sd, secs, mat="plastic_black", asm=a, smooth=50)
    lib.lathe("handle_button_" + sd, [(0, .0052), (.0085, .0050), (.0098, .0036), (.0098, -.004), (0, -.004)],
              origin=(x1 - .024, s * (f(x1 - .024) + .0300), z), axis=(0, s, 0), seg=28, mat="chrome", asm=a)
    lib.box("handle_key_" + sd, x1 - .0252, x1 - .0228, s * (f(x1 - .024) + .0340), s * (f(x1 - .024) + .0356), z - .0045, z + .0045, mat="enamel_black", asm=a, bevel=0)
    for k, (x, w, h) in enumerate(((x0 + .014, .028, .017), (x1 - .024, .059, .039))):
        p, n = _pt(d, x, z)
        lib.box(f"handle_pad_{sd}{k}", x - w / 2, x + w / 2, s * (p[1] - .0030), s * (p[1] + .0030), z - h / 2, z + h / 2, mat="rubber", asm=a, bevel=.002)
        lib.cyl(f"handle_foot_{sd}{k}", (x, s * (p[1] + .001), z), (x, s * (p[1] + .017), z), .0075 if k == 0 else .0145, seg=20, mat="plastic_black", asm=a)
        T.nut(f"handle_nut_{sd}{k}", (x, s * (p[1] - .0031), z), (0, -s, 0), .008, a, h=.0050, bore=.0025, washer=.0060, stud=.0030, nyloc=True)      # 21, 22: M5 inside the door
    return a


def build_mirror(door, sd, s, nm, R):
    """Outside mirror in body colour, black rim round the glass; sizes off photos 16 (side: x 672..804, z 880..993,
    foot down to z 817) and 32 (front: 175 wide) [F]."""
    a = Asm("mirror_" + sd, "Outside mirror, " + nm, "body", parent=door, out=(-.2, s, .3))
    p, n = _pt(R, .722, .832)
    y0 = p[1]
    base = region(round_poly([(.676, .8150), (.768, .8180), (.764, .8500), (.678, .8500)], .010, 5), "XZ", where=K.side)
    m_sheet(mirror_holes(R.cut(grow(base, .002)), .0010).offset(.0022), s).solid("mirror_pad_" + sd, "rubber", a, thick=.0020, flange=.0004)
    # 809-10/12 reinforcement behind the skin with the nuts of the two studs
    b = Asm("mirror_plate_" + sd, "Mirror reinforcement", "body", parent=door, out=(0, -s, 0))
    m_sheet(mirror_holes(R.cut(grow(base, .0035)), -.0004).offset(-.0014), s).solid("mirror_reinf_" + sd, "zinc", b, thick=.0015, flange=.0004)
    for k, (x, z) in enumerate(MIRROR_BOLTS):
        q, m = _pt(R, x, z)
        q, m = Vector((q[0], s * q[1], q[2])), Vector((m[0], s * m[1], m[2])).normalized()
        T.nut(f"mirror_nut_{sd}{k}", tuple(q - m * .0031), tuple(-m), .0100, b, h=.0050, bore=.0031, stud=0)
        lib.cyl(f"mirror_stud_{sd}{k}", tuple(q + m * .0060), tuple(q - m * .0110), .0030, seg=18, mat="zinc", asm=a)

    def oct_(x0, x1, z0, z1, y, tilt=0.0, r=.012):
        """rounded section of the foot in the plane y = const (tilted by z)."""
        return [(x, s * (y + (z - z0) * tilt), z) for x, z in lib.fillet2d([(x0, z0, r), (x1, z0, r), (x1, z1, r), (x0, z1, r)], r, 6)]
    seat = [(x, s * (_pt(R, x, z)[0][1] + .0026), z) for x, _, z in oct_(.676, .768, .8150, .8500, y0)]                  # stands on the pad
    lib.loft("mirror_foot_" + sd, [seat, oct_(.676, .766, .8160, .8520, y0 + .012, -.25),
                                   oct_(.677, .752, .8200, .8740, y0 + .030, .0), oct_(.678, .742, .8300, .8930, y0 + .046, .15),
                                   oct_(.681, .742, .8500, .9050, y0 + .064, .25, .010), oct_(.688, .745, .8850, .9100, y0 + .088, .25, .008)],
             mat=PAINT, asm=a, smooth=60)
    cy, z0, z1 = y0 + .116, .8800, .9930

    def ring_(x, k, kz=1.0, dz=0.0):
        c = (z0 + z1) / 2 + dz
        h = (z1 - z0) / 2
        q = lib.fillet2d([(-.087 * k, -h * kz, .014 * k), (.080 * k, -h * .86 * kz, .024 * k), (.088 * k, h * .92 * kz, .024 * k), (-.074 * k, h * kz, .020 * k)], .02, 7)
        return [(x, s * (cy + u), c + v) for u, v in q]
    lib.loft("mirror_head_" + sd, [ring_(.6735, .62, .55, -.008), ring_(.6755, .80, .74, -.006), ring_(.6810, .905, .87, -.003), ring_(.6930, .965, .945),
                                   ring_(.7150, .995, .985), ring_(.7400, 1.0, 1.0), ring_(.7740, 1.0, 1.0)], mat=PAINT, asm=a, smooth=60)
    lib.loft("mirror_rim_" + sd, [ring_(.7738, .995, .99), ring_(.7750, 1.015, 1.02), ring_(.7980, 1.015, 1.02), ring_(.8035, .985, .98), ring_(.8030, .90, .88),
                                  ring_(.7960, .885, .86)], mat="plastic_black", asm=a, smooth=40)
    lib.loft("mirror_glass_" + sd, [ring_(.7930, .888, .863), ring_(.7985, .888, .863)], mat="reflector", asm=a, smooth=30)
    return a


# ------------------------------------------------------------------------------------------------ fixed glass
def build_glass():
    B, R = K.skin("B"), K.skin("R")
    mid = lambda x: (lambda q: -abs(q[:, 0].mean() - x))                                            # noqa: E731
    # windshield 805-00/1: laminated, 1320 x 585; rubber 805-00/2; black trim halves 805-00/3, 4 with clips 5
    a = Asm("windshield", "Windshield", "body", info={"Glass": "Laminated safety glass"}, out=(-.6, 0, 1))
    B.cut(grow(K.windshield, -.012)).offset(-.0020).solid("ws_pane", "glass", a, thick=.0050, flange=.0050)
    sl = Asm("windshield_seal", "Windshield seal", "body", parent=a, out=(-.6, 0, 1))
    line = edge_line(B, K.windshield, .010, pick=mid(.78))
    bead("ws_rubber", line, [(-.0075, .0008), (-.0060, .0030), (-.0010, .0050), (.0060, .0052), (.0130, .0040), (.0190, .0008), (.0195, -.0015), (.0135, -.0018),
                             (.0125, -.0072), (.0190, -.0085), (.0150, -.0130), (.0030, -.0166), (-.0022, -.0162), (-.0040, -.0130), (-.0030, -.0012)], "rubber", sl)                  # its inner lip hides the metal edge from the cabin [F BaT-165 no. 188]
    tr = Asm("windshield_trim", "Windshield trim", "body", parent=a, out=(-.6, 0, 1))
    bead("ws_trim", line, [(.0010, .0046), (.0020, .0070), (.0050, .0082), (.0085, .0078), (.0108, .0060), (.0112, .0044)], "trim_black", tr)
    trim_covers("ws", line, [(.0004, .0046), (.0014, .0076), (.0048, .0089), (.0088, .0085), (.0114, .0065), (.0118, .0044)], tr)
    # rear window 805-00/12..15, heated
    b = Asm("rear_window", "Rear window", "body", info={"Glass": "Tempered, electrically heated"}, out=(.6, 0, 1))
    pane = B.cut(grow(K.rear_glass, -.014)).offset(-.0035)
    pane.solid("rw_pane", "glass", b, thick=.0040, flange=.0040)
    for k in range(13):
        x = 2.075 + k * .0385
        q = pane.cut(half(0, x)).cut(half(0, x + .0011, -1)).cut(lambda P: np.abs(P[:, 1]) - .425)
        q.offset(-.0044).obj(f"rw_heater{k}", "copper", b)
    # bus bars at both ends of the strips, in two halves, each with a soldered tab: four cable ends [F catalogue 902-16/2]; where the halves part is an estimate [E]
    for h, (x0, x1, xt) in enumerate(((2.0700, 2.2740, 2.1500), (2.2990, 2.5400, 2.3200))):
        for sd, s in (("L", -1), ("R", 1)):
            q = pane.cut(half(0, x0)).cut(half(0, x1, -1)).cut(lambda P, s=s: np.abs(P[:, 1] * s - .4280) - .0040).offset(-.0044)
            q.obj(f"rw_bus_{sd}{h}", "copper", b)
            i = np.argmin(np.abs(q.V[:, 0] - xt) + np.abs(q.V[:, 1] - s * .4280))
            p, n = Vector(q.V[i]), Vector(q.N[i]).normalized()
            n = n if n.z < 0 else -n
            side = (Vector((1, 0, 0)) - n * n.x).normalized()
            y = n.cross(side) * (1 if n.cross(side).y * s > 0 else -1)
            T.pl(f"rw_tab_{sd}{h}", lib.rect2d(-.0031, .0031, -.0045, .0010, .0006, 3), p, side, y, .0002, .0010, n=n, mat="brass", asm=b)
            T.pl(f"rw_blade_{sd}{h}", [(-.0031, 0), (.0031, 0), (.0031, .0068), (.0019, .0080), (-.0019, .0080), (-.0031, .0068)], p + n * .0006 + y * .0004, side, (Vector((0, s, -.64)) - side * side.dot(Vector((0, s, -.64)))).normalized(), -.0004, .0004, holes=[(0, .0050, .0009)], mat="brass", asm=b)
    sl = Asm("rear_window_seal", "Rear window seal", "body", parent=b, out=(.6, 0, 1))
    line = edge_line(B, K.rear_glass, .010, pick=mid(2.30))
    bead("rw_rubber", line, [(-.0075, .0008), (-.0060, .0032), (-.0010, .0054), (.0070, .0056), (.0150, .0040), (.0220, .0000), (.0225, -.0025), (.0155, -.0028),
                             (.0145, -.0080), (.0210, -.0095), (.0160, -.0140), (.0020, -.0150), (-.0030, -.0130), (-.0015, -.0012)], "rubber", sl)
    tr = Asm("rear_window_trim", "Rear window trim", "body", parent=b, out=(.6, 0, 1))
    bead("rw_trim", line, [(.0020, .0050), (.0030, .0075), (.0062, .0088), (.0100, .0082), (.0125, .0062), (.0128, .0046)], "trim_black", tr)
    trim_covers("rw", line, [(.0014, .0050), (.0024, .0081), (.0060, .0095), (.0103, .0089), (.0131, .0067), (.0134, .0046)], tr)
    # rear side windows 805-05/1..3
    line = edge_line(R, K.quarter, .008, pick=mid(2.0))
    for sd, s, nm in SIDES:
        c = Asm("quarter_glass_" + sd, "Rear side window, " + nm, "body", out=(.2, s, .3))
        m_sheet(R.cut(grow(K.quarter, -.013)).offset(-.0035), s).solid("qg_pane_" + sd, "glass", c, thick=.0040, flange=.0040)
        bead("qg_rubber_" + sd, m_line(line, s), [(-.0050, .0006), (-.0035, .0026), (.0010, .0042), (.0080, .0044), (.0150, .0030), (.0205, -.0005), (.0205, -.0028),
                                                   (.0145, -.0032), (.0138, -.0080), (.0200, -.0092), (.0150, -.0125), (.0010, -.0130), (-.0012, -.0012)], "rubber", c)
        # trim 805-05/3 covers the top, the tip and the bottom; along the pillar its place is taken by the moulding 7
        front = lambda P: P[:, 0] - (1.7235 + (P[:, 2] - .8895) * .4226)                            # noqa: E731
        ln = m_line(line, s)
        bead("qg_trim_" + sd, ln, [(.0008, .0038), (.0016, .0060), (.0045, .0072), (.0085, .0068), (.0106, .0052), (.0108, .0038)], "trim_black", c,
             pick=lambda P: front(P) > .0120)
        bead("qg_cover_" + sd, ln, [(.0002, .0038), (.0010, .0066), (.0043, .0079), (.0088, .0075), (.0112, .0057), (.0114, .0038)], "trim_black", c,
             pick=lambda P: (front(P) > .0120) & (front(P) < .0420) & (P[:, 2] < .95))              # corner cover 805-05/6
        pillar_moulding(R, sd, s, nm, c)


def trim_covers(name, line, prof, asm):
    """805-00/5: covers of the joints of the two trim halves, 20 x 14, at the top and at the bottom of the car's centre line."""
    P, N, O = line
    x = P[np.abs(P[:, 1]) < .02][:, 0]
    m = (x.min() + x.max()) / 2
    for k, f in enumerate((lambda q: q[:, 0] < m, lambda q: q[:, 0] > m)):
        i = np.flatnonzero((np.abs(P[:, 1]) < .3) & f(P))
        i = i[np.argsort(P[i, 1])]
        y = np.linspace(-.010, .010, 5)
        q = [np.stack([np.interp(y, P[i, 1], A[i, j]) for j in range(3)], 1) for A in (P, N, O)]
        bead(f"{name}_trim_cover{k}", q, prof, "trim_black", asm, closed=False)


def pillar_moulding(R, sd, s, nm, parent):
    """805-05/7 with the sealing strap 8: black moulding on the pillar between the door frame and the rear side window.
    No body colour is seen there [F photos 2, 14, 16]."""
    a = Asm("pillar_moulding_" + sd, "Door pillar moulding, " + nm, "body", parent=parent, out=(0, s, .2))
    prof = [(0, -.0025), (0, .0056), (.06, .0068), (.14, .0068), (.22, .0060), (.85, .0066), (1, .0056), (.99, .0047), (.34, .0047), (.30, .0011), (.008, .0011), (.008, -.0025)]     # the lip hides the body's edge in the gap
    secs = []
    for t in np.linspace(0, 1, 24):
        zl, zr = .8868 + (1.1725 - .8868) * t, .8868 + (1.1640 - .8868) * t
        A = np.array([1.7045 + (zl - .8845) * .3997 + .0016, zl])            # the door frame's edge plus the gap
        B = np.array([1.7235 + (zr - .8895) * .4226 + .0095, zr])            # over the outer half of the rubber
        sec = []
        for u, h in prof:
            x, z = A + (B - A) * u
            p, n = _pt(R, x, z)
            sec.append(P3(p + n * h, s))
        secs.append(sec)
    lib.loft("pillar_moulding_skin_" + sd, secs, mat="trim_black", asm=a, smooth=40)


# ------------------------------------------------------------------------------------------------ sunroof
def build_sunroof():
    B = K.skin("B")
    a = Asm("sunroof", "Sunroof panel", "body", info={"Drive": "Electric"}, out=(0, 0, 1))
    B.cut(grow(K.sunroof, -.0005)).solid("sunroof_skin", PAINT, a, thick=.0010, flange=.014, inner=INNER)
    # strips on the edge of the opening: velvet in front and at the sides (17) and at the rear (50), rubber under it (51); the edge of the lid is bare [F BaT-162 nos 194, 195]
    line = edge_line(B.cut(grow(K.sunroof, -.0005)), step=.012)
    c = Asm("sunroof_seal", "Sunroof edge strips", "body", info={"Material": "Velvet, rubber"}, out=(0, 0, 1))
    strip = [(.0004, -.0135), (.0026, -.0135), (.0026, -.0030), (.0018, -.0018), (.0008, -.0022)]
    bead("sunroof_velvet", line, strip, "felt_black", c, pick=lambda P: P[:, 0] < 1.5250)
    bead("sunroof_velvet_rear", line, strip, "felt_black", c, pick=lambda P: P[:, 0] > 1.5262)
    bead("sunroof_rubber", line, oval(.0012, .0014, 8, .0014, -.0153), "rubber", c, pick=lambda P: P[:, 0] > 1.5262)
    sunroof_mech.tray()
    sunroof_mech.liner(a)
    # 15 in front, 16 at the sides: strips the lining frame rests on
    for nm, x0, x1, y0, y1 in (("front", 1.1556, 1.1620, -.3700, .3700), ("L", 1.1950, 1.5150, -.4095, -.4035), ("R", 1.1950, 1.5150, .4035, .4095)):
        sunroof_mech.field(x0, x1, y0, y1, .0060 if nm == "front" else .0058, lambda X, Y: np.full(X.shape, -.0277)).solid("sunroof_strip_" + nm, "rubber", c, thick=.0020, flange=.0002)


# ------------------------------------------------------------------------------------------------ seals on the shell
def build_seals(shell):
    B, R = K.skin("B"), K.skin("R")
    # luggage compartment seal 803-00/2: a hollow profile on the edge of the opening, all round
    a = Asm("hood_seal", "Hood seal", "body", out=(-.2, 0, 1))
    line, W, foot = cowl.seal_line(edge_line(B.cut(grow(K.hood, .001)), step=.012))                                # its rear run lies ahead of the grille
    def hood_prof(p, n, o):                      # along the wings the seal stands on the shelf of the luggage compartment, 23.5 mm under the skin
        k = min(max((abs(o[1]) - .35) / .35, 0), 1)
        b = -.0300 + .0068 * k * k * (3 - 2 * k)
        i = int(np.argmin(np.linalg.norm(line[0] - p, axis=1)))
        b = b * (1 - W[i]) + foot[i]
        return [(-.012, b + .0006 * W[i]), (-.012, -.0170), (-.0085, -.0128), (-.0035, -.0135), (-.0010, -.0170), (-.0020, -.0210), (-.0060, -.0225), (-.0060, min(b + .0058 * W[i], -.0228))]
    bead("hood_seal_profile", line, hood_prof, "rubber", a)
    a = Asm("lid_seal", "Engine lid seal", "body", parent=next(q for q in lib.ASSEMBLIES if q.key == "engine_lid"), out=(-.3, 0, -1))      # glued into the lid, it lifts with it [F 198]
    P, N, O = edge_line(B.cut(grow(K.lid, .001)), step=.012)
    bead("lid_seal_profile", (P, N, O), [(-.012, -.0300), (-.012, -.0180), (-.0085, -.0138), (-.0035, -.0140), (-.0010, -.0180), (-.0060, -.0225), (-.0060, -.0300)],
         "rubber", a, pick=lambda q: q[:, 0] < 3.05)
    # door seals 804-00/24 round the opening (hollow), 804-00/25 the sealing rail under the drip rail
    P, N, O = door_line()
    for sd, s, nm in SIDES:
        a = Asm("door_seal_" + sd, "Door seal, " + nm, "body", out=(0, s, .1))
        def seal(p, n, o, k):
            d, _, _, e = jamb_depth(p, o)
            q = 1 - float(_st((float(p[2]) - .356) / .034))                                                          # along the sill and at the lower corners its inner leg shows in the cabin
            q += .55 * math.exp(-((float(p[2]) - .350) / .012) ** 2) * (float(p[0]) < .66)                           # wider at the front lower corner
            a1, a2 = -.0002 - .0026 * min(q, 1), -.0004 - .0040 * min(q, 1)
            w = .0076 * q + .0062 * float(1 - _st((float(p[2]) - .350) / .010))                                      # on the sill it reaches down to the strip that holds the carpet [F BaT-165 no. 160]
            leg = [(-.0132, .001), (-.0132, .001 + a1), (-.0132 + w, .001 + a1), (-.0132 + w, .001 + a2), (-.0135 - .0012 * q, .001 + a2), (-.0135 - .0012 * q, .0025)]
            return leg + [(u, .001 + (v + .032) * k) for u, v in ((-.013, -.0190), (-.0090, -.0140), (-.0040, -.0140), (-.0010, -.0185), (-.0060, -.0235), (-.0060, -.0320))]
        E, U, M, _, k_, _ = lip_frames((P, N, O))                                                                    # measured from the free edge of the lip
        flip = np.array([1, s, 1])
        S_ = [[tuple((c + u * (a_ + .0125) + m * b_) * flip) for a_, b_ in seal(p, n, o, k)] for p, n, o, c, u, m, k in zip(P, N, O, E, U, M, k_)]
        strip("door_seal_profile_" + sd, S_, "rubber", a)
        _rail(a, sd, m_line((P, N, O), s))


def _rail(a, sd, line):
    """Sealing rail 804-00/25: a rubber strip with a lip, from the foot of the windscreen pillar along the roof, not on the door pillar [K]. It lies in the opening beside the seal,
    painted pillar stays bare outside it; 15 tapping screws with cup washers hold it, the first one 20 mm above its cut end [F BaT-165 no. 160, BaT-162 no. 166]."""
    P, N, O = line
    m = (P[:, 2] > .930) & ((P[:, 2] > 1.150) | (P[:, 0] < 1.40)) & (P[:, 0] < 1.770)
    bead("door_rail_" + sd, line, [(.0029, -.0142), (.0008, -.0134), (-.0004, -.0140), (-.0008, -.0156), (0, -.0168), (.0010, -.0172), (.0010, -.0312), (.0029, -.0312)], "rubber", a, pick=lambda q: m)
    P, N, O = P[m], N[m], O[m]
    t = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    for i, u in enumerate(np.linspace(.020, t[-1] - .020, 15)):
        p, n, o = [np.array([np.interp(u, t, A[:, k]) for k in range(3)]) for A in (P, N, O)]
        q = p - n * .0238 + o * .0010
        lib.lathe(f"door_rail_washer_{sd}{i}", [(.0018, 0), (.0043, 0), (.0040, .0006), (.0029, .0009), (.0018, .0004)], origin=q, axis=-o, seg=24, mat="chrome", asm=a, closed=True)
        screw(f"door_rail_screw_{sd}{i}", q - o * .0005, -o, .0028, a, mat="chrome", h=.0011)
        lib.cyl(f"door_rail_screw_{sd}{i}_shank", q, q + o * .0042, .00145, seg=10, mat="zinc", asm=a)


def build():
    sh = build_shell()
    build_fenders(sh)
    build_hood()
    cowl.ledge(sh)
    cowl.grille()
    build_lid()
    build_doors()
    build_glass()
    build_sunroof()
    build_seals(sh)
