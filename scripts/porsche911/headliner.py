"""Porsche 911 SC (1983, USA): roof lining with its wire bows, pillar linings (catalogue 807-06), sun visors (809-05/14-20), interior mirror (809-10/1),
interior lights (905-05/1), coat hooks (807-05/18-20).

The lining is perforated leatherette [F BaT-165 nos 221, 225, 229]. Its edges follow the rubbers of the glasses and the door frame of the body model.
"""
import math
import bmesh
import bpy
import numpy as np
from mathutils import Vector
from carkit import lib
from carkit.lib import Asm
from . import fit
from . import kit as T
from . import sunroof_mech
from .body import door_line, lip_frames
from .dash import pad_z
from .panel import Sheet, bead, edge_line, grow, oval
from .trims import GAP, WALL, relax

SIDES = (("L", -1), ("R", 1))
LIGHT = 1.5900, .4950
# under the roof skin: below the frame of the sunroof, down to its gear behind it, up again to the rubbers of the glasses [E, room for the mechanism]
drop = lambda x: np.interp(x, [1.000, 1.050, 1.100, 1.550, 1.600, 1.760, 1.800, 1.870, 1.890, 1.930, 1.960, 2.000], [.0225, .0300, .0360, .0360, .0385, .0390, .0398, .0398, .0385, .0320, .0270, .0225])     # noqa: E731
_i = lambda *k: (lambda x: np.interp(x, k[0::2], k[1::2]))                                                          # noqa: E731
# edge over the door frame, then over the quarter window
EY = _i(1.00, .5480, 1.03, .5390, 1.06, .5340, 1.30, .5310, 1.62, .5330, 1.75, .5290, 1.80, .5360, 1.82, .5400, 1.90, .5420, 2.00, .5320, 2.12, .5200, 2.22, .5250, 2.30, .5370)
EZ = _i(1.00, 1.1010, 1.03, 1.1290, 1.06, 1.1490, 1.30, 1.2030, 1.62, 1.1890, 1.72, 1.1770, 1.78, 1.1560, 1.82, 1.1260, 1.90, 1.1330, 2.00, 1.1030, 2.12, 1.0560, 2.22, 1.0060, 2.30, .9480)
XF = _i(0, .9920, .10, .9920, .20, .9930, .30, .9970, .40, 1.0050, .45, 1.0110, .50, 1.0200, .54, 1.0350)           # lips of the glass rubbers
ZF = _i(0, 1.2690, .10, 1.2660, .20, 1.2610, .30, 1.2550, .40, 1.2440, .45, 1.2310, .50, 1.2050, .54, 1.1700)
XR = _i(0, 1.9900, .20, 1.9930, .30, 1.9950, .40, 1.9980, .45, 2.0000, .60, 2.0000)
ZR = _i(0, 1.2430, .10, 1.2400, .20, 1.2340, .30, 1.2300, .40, 1.2180, .45, 1.2020)
PITCH = .0090


def shelf_top(x):
    """Surface of the rear shelf lining."""
    return float(np.interp(x, WALL[:, 0], WALL[:, 1])) + GAP


def hull(P, away):
    """Tight cloth over the points P: the part of their convex hull that faces the direction `away`, from the first point to the last."""
    a, b = P[0], P[-1]
    t = (b - a) / np.hypot(*(b - a))
    n = np.array([-t[1], t[0]])
    n = n if n @ np.asarray(away) > 0 else -n
    q = np.stack([(P - a) @ t, (P - a) @ n], 1)
    L = np.hypot(*(b - a))
    q = q[(q[:, 0] >= -1e-7) & (q[:, 0] <= L + 1e-7) & (q[:, 1] >= -1e-7)]
    q = q[np.argsort(q[:, 0], kind="stable")]
    h = []
    for p in q:
        while len(h) > 1 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) >= 0:
            h.pop()
        h.append(p)
    return np.array([a + t * u + n * v for u, v in h])


def even(P, n):
    d = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    t = np.linspace(0, d[-1], n)
    return np.stack([np.interp(t, d, P[:, 0]), np.interp(t, d, P[:, 1])], 1)


_edge = {}


def edge(x):
    """Edge of the lining at the side (y, z): under the inner lip of the door frame, behind it along the quarter window."""
    x = round(float(x), 4)
    if x not in _edge:
        if x < 1.780:
            p = fit.cut("door_jamb_R", 0, max(x, 1.030), lambda q: (q[:, 2] > 1.05) & (q[:, 1] < .57))
            q = p[np.argmin(p[:, 2])]
            _edge[x] = q[1] - .0022, q[2] - .0022
        else:
            _edge[x] = float(EY(x)), float(EZ(x))
    return _edge[x]


_lip = {}


def lip(x, g=.0021):
    """Inner lip of the door opening at the station x (right side; y, z): its bend, its middle, its end and the point under the end, just clear of the metal.
    The linings go round the bend down to the door seal, no paint shows between them [F BaT-165 nos 136, 139, 223, 225]."""
    x = round(float(x), 4)
    if x not in _lip:
        up = x > 1.030
        if x < .850:                                                                                                  # foot of the pillar: here the flange of the front run of the seal begins
            E, _, M, R, _, _ = lip_frames(door_line())
            i = np.flatnonzero((E[:, 0] > .70) & (E[:, 0] < .92) & (E[:, 2] > .77))
            i = i[np.argsort(E[i, 0])]
            c, t = [np.array([np.interp(x, Q[:, 0], Q[:, k]) for k in (1, 2)]) for Q in ((R - M * .0018)[i], (E - M * .0018)[i])]
            p = np.array([c, t])
        else:
            p = fit.cut("door_jamb_R", 0, x, lambda q: (q[:, 2] > (1.05 if up else .84)) & (q[:, 1] > .45) & ((q[:, 1] < .57) | (not up)))[:, 1:]
            c, t = p[np.argmin(p[:, 0])], p[np.argmin(p[:, 1])]
            if np.hypot(*(t - c)) < .003:                                                                             # an upright lip: its lower end is also its innermost point
                q = p[p[:, 0] < c[0] + .0010]
                c = q[np.argmax(q[:, 1])]
        d = (t - c) / np.hypot(*(t - c))
        n = np.array([d[1], -d[0]])
        n = n if n @ np.array([-.6, -1.0]) > 0 else -n
        e = c + d * ((p - c) @ d).max()
        o = .0004 + .0012 * max(0.0, 1 - abs(x - .8383) / .0070)
        _lip[x] = np.array([c + n * g - d * .0004, (c + e) / 2 + n * g, e + n * g + d * o, e + d * (o + .0014) - n * .0008])
    return _lip[x]


def roof(x, y):
    t = fit.tree(("shell_skin", "sunroof_skin", "ws_rubber", "rw_rubber"))
    h = t.ray_cast(Vector((x, y, 1.0)), Vector((0, 0, 1)))
    return h[0].z if h[0] else np.nan


def main_grid():
    ns, nv = 101, 45
    s = np.linspace(0, 1, ns)
    v = np.linspace(0, 1, nv)
    G = np.zeros((ns, nv, 3))
    ok = np.zeros((ns, nv), bool)
    for i, a in enumerate(s):
        xb = 1.000 + a * 1.000
        ye = edge(max(xb, 1.03))[0]
        y = v * ye
        x = XF(y) + (XR(y) - XF(y)) * a
        z = np.array([roof(p, q) for p, q in zip(x, y)])
        good = (y < .455) & np.isfinite(z) & (z > 1.16) & (np.abs(x - 1.111) > .012) & (np.abs(x - 1.543) > .012)
        z = np.where(good, z - drop(x), np.nan)
        G[i] = np.stack([x, y, z], 1)
        ok[i] = good
    # holes of the table (joint of the sunroof, rubbers): straight across
    for j in range(nv):
        m = np.isfinite(G[:, j, 2])
        if m.sum() > 8:
            G[:, j, 2] = np.interp(G[:, j, 0], G[m, j, 0], G[m, j, 2])
    for i, a in enumerate(s):
        m = np.isfinite(G[i, :, 2])
        xb = float(G[i, -1, 0])
        e = edge(max(xb, 1.03))
        q = np.r_[G[i, m, 1], e[0] - .012, e[0]]
        w = np.r_[G[i, m, 2], e[1] + .024, e[1]]
        G[i, :, 2] = np.interp(G[i, :, 1], q, w)
        # meets the lips of the glass rubbers in front and at the rear
        y = G[i, :, 1]
        f, r = np.exp(-a / .030), np.exp(-(1 - a) / .030)
        side = np.clip((.50 - y) / .05, 0, 1)
        G[i, :, 2] += (np.minimum(ZF(y) - G[0, :, 2], .02) * f * side if i else 0)
    for _ in range(5):
        G[1:-1, 1:-1, 2] = (G[1:-1, 1:-1, 2] * 2 + G[:-2, 1:-1, 2] + G[2:, 1:-1, 2] + G[1:-1, :-2, 2] + G[1:-1, 2:, 2]) / 6
        G[1:-1, 0, 2] = G[1:-1, 1, 2]
    # tight over the inner strip of the side panel and the lip of the door frame
    for i in range(ns):
        P = [G[i, :, 1:]]
        for n in ("quarter_inner_R", "door_jamb_R"):
            p = fit.cut(n, 0, float(G[i, -1, 0]), lambda c: (c[:, 2] > G[i, -1, 2] + .002) & (c[:, 1] < G[i, -1, 1] + .01))
            if len(p):
                P.append(p[:, 1:] - [.0022, .0038])
        P = np.vstack(P)
        j = int(np.argmin(np.abs(G[i, :, 1] - np.interp(G[i, -1, 0], [1.54, 1.66], [.485, .425]))))
        Q = np.vstack([G[i, j, 1:], P[P[:, 0] > G[i, j, 1]], G[i, -1, 1:]])
        h = even(hull(Q, (-.6, -1)), nv - j)
        G[i, j:, 1:] = relax(h, 3)
    for _ in range(2):
        G[1:-1, :, 1:] = (G[1:-1, :, 1:] * 2 + G[:-2, :, 1:] + G[2:, :, 1:]) / 4
    D = np.zeros_like(G)
    k = np.clip((v - .80) / .2, 0, 1)
    D[..., 1], D[..., 2] = -1.2 * k, -1
    G = fit.clear(G, D, .0030, .12, ("shell_skin", "door_jamb_R", "quarter_inner_R", "sunroof_liner", "tray_pan", "tray_wall", "ws_rubber", "rw_rubber"), soft=8)
    G[:, 0, 1] = 0
    # the rear corners of the tray lie between the points of the grid: the lining is stretched over them
    c = fit.mesh("tray_pan")[0]
    c = c[(c[:, 0] > 1.55) & (c[:, 1] > .30)]
    for _ in range(6):
        low = np.zeros(G.shape[:2])
        for p in c:
            i = int(np.clip(np.searchsorted(G[:, 20, 0], p[0]) - 1, 0, ns - 2))
            j = int(np.clip(np.searchsorted(G[i, :, 1], p[1]) - 1, 0, nv - 2))
            (z0, z1), (z2, z3) = G[i:i + 2, j:j + 2, 2]
            u = min(max((p[0] - G[i, j, 0]) / (G[i + 1, j, 0] - G[i, j, 0]), 0), 1)
            w = min(max((p[1] - G[i, j, 1]) / (G[i, j + 1, 1] - G[i, j, 1]), 0), 1)
            t1 = z0 + (z2 - z0) * u + (z3 - z2) * w if u > w else z0 + (z1 - z0) * w + (z3 - z1) * u          # either way of splitting the cell
            t2 = z0 + (z2 - z0) * u + (z1 - z0) * w if u + w < 1 else z3 + (z1 - z3) * (1 - u) + (z2 - z3) * (1 - w)
            need = max(t1, t2) - (p[2] - .0030)
            low[i:i + 2, j:j + 2] = np.maximum(low[i:i + 2, j:j + 2], need)
        if low.max() < 1e-5:
            break
        m = low
        for _ in range(10):
            q = np.pad(m, 1, "edge")
            m = np.maximum(low, (q[:-2, 1:-1] + q[2:, 1:-1] + q[1:-1, :-2] + q[1:-1, 2:] + 2 * q[1:-1, 1:-1]) / 6)
        G[..., 2] -= m
    # behind the tray it comes up again without a fold
    near = (G[..., 0] > 1.70) & (G[..., 0] < 1.84) & (G[..., 1] > .28) & (G[..., 1] < .47)
    for _ in range(8):
        q = np.pad(G[..., 2], 1, "edge")
        G[..., 2] = np.where(near, np.minimum(G[..., 2], (q[:-2, 1:-1] + q[2:, 1:-1]) / 2), G[..., 2])
    # over the door: round the bend of the lip, along it and under its end
    for i in range(ns):
        x = float(G[i, -1, 0])
        if not 1.0301 < x < 1.7700:
            continue
        L = lip(x)
        j = nv - 12
        t = L[2] - L[0]
        P = np.vstack([G[i, j:-3, 1:][(G[i, j:-3, 1:] - L[0]) @ t < 0], L[0][None], L[2][None]])
        Q = hull(P, (-.6, -1))
        bend = len(Q) > 2 and np.hypot(*(Q - L[0]).T).min() < 1e-6                # the cloth touches the bend
        if bend:
            m = 7                                                                # rows j..j+m on the way to the bend, then 3 along the lip
            q = Q[:int(np.argmin(np.hypot(*(Q - L[0]).T))) + 1]
            G[i, j:j + m + 1, 1:] = even(q, m + 1)
            G[i, j + m:-1, 1:] = even(L[[0, 2]], nv - 1 - j - m)
        else:
            G[i, j:-1, 1:] = even(Q, nv - 1 - j)
        G[i, -1, 1:] = L[3]
    return G


def wing_grid():
    """Rear quarters beside the back window, down to the shelf (right side)."""
    xs = np.linspace(2.0000, 2.5780, 64)
    n = 26
    G = np.zeros((len(xs), n, 3))
    for i, x in enumerate(xs):
        p = fit.cut("rw_rubber", 0, max(x, 2.012), lambda q: q[:, 1] > .40)
        q = p[np.argmin(p[:, 2])]
        A = np.array([q[1] - .0060, q[2] - .0030])
        B = np.array(edge(x)) if x < 2.30 else np.array([np.interp(x, [2.30, 2.345, 2.440, 2.496, 2.533, 2.561, 2.578], [.5400, .5420, .5400, .5340, .5220, .5090, .4980]), max(np.interp(x, [2.30, 2.335], [.9480, .9150]), shelf_top(x) + .0010)])
        M = [A, B]
        for k in ("quarter_inner_R", "housing_wall_R"):
            c = fit.cut(k, 0, x, lambda q: (q[:, 2] > B[1] + .004) & (q[:, 2] < A[1] + .01) & (q[:, 1] < .60))
            if len(c):
                M.insert(1, c[:, 1:] - [.0055, .0030])
        F = relax(even(hull(np.vstack(M), (-.8, -.6)), n), 5)
        G[i] = np.stack([np.full(n, x), F[:, 0], F[:, 1]], 1)
    for _ in range(3):
        G[1:-1] = (G[1:-1] * 2 + G[:-2] + G[2:]) / 4
    G = fit.clear(G, (0, -.8, -.6), .0030, .10, ("shell_skin", "quarter_inner_R", "housing_wall_R", "rw_rubber"), soft=8)
    # the lower edge rests on the shelf lining: a gap here shows the red quarter panel behind it
    drop = np.array([max(0, z - shelf_top(x) + .0006) for x, z in G[:, -1, [0, 2]]]) * np.interp(xs, [2.34, 2.40], [0, 1])
    G[..., 2] -= drop[:, None] * np.interp(np.arange(n), [n - 9, n - 1], [0, 1])[None]
    return G


def dots(name, P, N, asm, r=.00075, lift=.00025):
    """Perforation: small dark discs."""
    bm = bmesh.new()
    for p, n in zip(P, N):
        n = Vector(n).normalized()
        u = n.orthogonal().normalized()
        w = n.cross(u)
        o = Vector(p) + n * lift
        bm.faces.new([bm.verts.new(o + u * r * math.cos(a) + w * r * math.sin(a)) for a in (.4, 1.66, 2.91, 4.17, 5.43)])
    return lib.obj_from_bm(name, bm, mat="hole_black", asm=asm, bevel=0, smooth=False)


def raster(G, keep=None):
    """Points and normals of a grid at the pitch of the perforation."""
    du = np.gradient(G, axis=0)
    dv = np.gradient(G, axis=1)
    N = np.cross(du, dv)
    N /= np.maximum(np.linalg.norm(N, axis=2, keepdims=True), 1e-9)
    if N[..., 2].mean() > 0:
        N = -N
    mid = G.shape[1] // 2
    L = np.r_[0, np.cumsum(np.linalg.norm(np.diff(G[:, mid], axis=0), axis=1))]
    P_, N_ = [], []
    for a in np.arange(PITCH / 2, L[-1], PITCH):
        i = np.interp(a, L, np.arange(len(L)))
        i0 = min(int(i), len(L) - 2)
        f = i - i0
        row = G[i0] * (1 - f) + G[i0 + 1] * f
        nr = N[i0] * (1 - f) + N[i0 + 1] * f
        w = np.r_[0, np.cumsum(np.linalg.norm(np.diff(row, axis=0), axis=1))]
        t = np.arange(PITCH / 2, w[-1] - .003, PITCH)
        P_.append(np.stack([np.interp(t, w, row[:, c]) for c in range(3)], 1))
        N_.append(np.stack([np.interp(t, w, nr[:, c]) for c in range(3)], 1))
    P, N = np.vstack(P_), np.vstack(N_)
    if keep is not None:
        m = keep(P)
        P, N = P[m], N[m]
    return P, N


def lining():
    a = Asm("roof_lining", "Headliner", "interior", info={"Material": "Perforated leatherette", "Bows": 4}, out=(0, 0, -1))
    H = main_grid()
    F = np.concatenate([H[:, :0:-1] * [1, -1, 1], H], 1)
    O = np.broadcast_to(np.array([0, 0, -1.0]), F.shape)
    hole = sunroof_mech.at(sunroof_mech.LINING)
    sh = Sheet.patch(F, O).without(hole)
    slots = []
    for s in (1, -1):                                               # openings for the interior lights
        p, v, n = frame_at(H, *LIGHT, s)
        slots.append(lambda P, p=np.array(p), v=np.array(v), n=np.array(n): np.maximum(np.maximum(np.abs(P[:, 0] - p[0]) - .0430, np.abs((P - p) @ v) - .0150), np.abs((P - p) @ n) - .03))
        sh = sh.without(slots[-1])
    sh.solid("rl_main", "headliner", a, thick=.0014, flange=.0060, inner="felt", flange_if=lambda P: (np.abs(P[:, 1]) < .5150) | (P[:, 0] < 1.0320) | (P[:, 0] > 1.7850))
    P, N = raster(H, lambda p: (hole(p) > .004) & (slots[0](p) > .003) & (np.hypot(p[:, 0] - 1.7660, p[:, 2] - 1.1390) > .0300))                 # none under the belt guide's cover
    for s in (1, -1):
        dots(f"rl_dots{s:+d}", P * [1, s, 1], N * [1, s, 1], a)
    W = wing_grid()
    for sd, s in SIDES:
        g = W * [1, s, 1]
        Sheet.patch(g, np.broadcast_to(np.array([0, -s * .8, -.6]), g.shape)).solid(f"rl_wing_{sd}", "headliner", a, thick=.0014, flange=.0050, inner="felt")
        P, N = raster(W)
        dots(f"rl_wing_dots_{sd}", P * [1, s, 1], N * [1, s, 1], a)
        q = W[0] * [1, s, 1]
        lib.tube(f"rl_seam_{sd}", [tuple(p) for p in q], .0014, seg=8, mat="headliner", asm=a)
        # reveal over the quarter window, from the edge out to the rubber
        rows = []
        for x in np.linspace(1.8150, 2.3000, 44):
            p = fit.cut("qg_rubber_R", 0, x, lambda c: c[:, 2] > 1.0 - .45 * max(x - 2.1, 0) * (1 if x > 2.1 else 0) - (.08 if x > 2.2 else 0))
            e = np.array(edge(x))
            r = p[np.argmin(p[:, 1])] if len(p) else np.array([x, e[0] + .03, e[1]])
            r = np.array([max(r[1] + .0015, e[0] + .004), r[2]])
            rows.append([(x, s * (e[0] + (r[0] - e[0]) * k), e[1] + (r[1] - e[1]) * k) for k in np.linspace(0, 1, 6)])
        g = np.array(rows)
        Sheet.patch(g, np.broadcast_to(np.array([0, -s * .3, -1.0]), g.shape)).solid(f"rl_reveal_{sd}", "headliner", a, thick=.0012, flange=.0012, inner="felt")
    # the sunroof panel carries the same material
    sun = next((q for q in lib.ASSEMBLIES if q.key == "sunroof_frame"), None)
    if sun:
        t = fit.tree(("sunroof_liner",))
        P = []
        for x in np.arange(1.16, 1.55, PITCH):
            for y in np.arange(-.45, .45, PITCH):
                h = t.ray_cast(Vector((x, y, 1.0)), Vector((0, 0, 1)))
                if h[0]:
                    P.append(tuple(h[0]))
        dots("sunroof_liner_dots", P, [(0, 0, -1)] * len(P), sun)
    # bows 5, 6, 7 in their rubber profiles 8, clamps 4
    b = Asm("roof_bows", "Headliner bows", "interior", info={"Bows": "Spring wire", "Ends": "8 rubber profiles"}, parent=a, out=(0, 0, -1))
    for j, (x, r) in enumerate(((1.0650, .0020), (1.6000, .0020), (1.7300, .0015), (1.9050, .0020))):
        i = np.argmin(np.abs(H[:, 10, 0] - x))
        k = int(np.argmin(np.abs(H[i, :, 1] - .440)))
        half = [(x, y, z + .0014 + r + .0012) for y, z in H[i, :k, 1:]]
        P = [(p[0], -p[1], p[2]) for p in half[:0:-1]] + half
        lib.tube(f"rb_bow{j}", P, r, seg=8, mat="zinc", asm=b)
        for s in (-1, 1):
            c = half[-1]
            hy, hz = [p[1] for p in half], [p[2] for p in half]                                  # along the end of the bow, a little past it
            e = [(x, s * y, float(np.interp(y, hy, hz)) + .0010) for y in np.linspace(c[1] - .0110, c[1], 7)]
            e.append((x, e[-1][1] + s * .0035, 2 * e[-1][2] - e[-2][2] - (e[-2][2] - e[-1][2]) * .9))
            lib.tube(f"rb_rubber{j}{s:+d}", e, r + .0012, seg=16, mat="rubber", asm=b)
    for y in (-.32, -.16, 0, .16, .32):
        for nm, x, z, e in (("front", XF(abs(y)) + .012, None, 1), ("rear", XR(abs(y)) - .014, None, -1)):
            i, k = np.argmin(np.abs(H[:, 10, 0] - x)), np.argmin(np.abs(H[0, :, 1] - abs(y)))
            z = H[i, k, 2]
            lib.box(f"rb_clamp_{nm}{y:+.2f}", x - .007, x + .007, y - .008, y + .008, z + .0018, z + .0030, mat="zinc", asm=b, bevel=.0004)
    return a, H


def vin_plate(G, parent):
    """Plate with the vehicle's number at the left pillar beside the glass, two screws 33 apart [F BaT-165 nos 187, 202]; it is not in the catalogue. Left blank."""
    a = Asm("vin_plate", "Number plate", "interior", info={"Fixed with": "2 screws"}, parent=parent, out=(.3, 1, .3))
    c = np.array([.8520, -.5940, .9920])
    i, j = np.unravel_index(np.argmin(np.linalg.norm(G - c, axis=-1)), G.shape[:2])
    j = int(np.clip(j, 2, 9))
    u = G[i + 3, j] - G[i - 3, j]
    u /= np.linalg.norm(u)
    v = G[i, j + 2] - G[i, j - 2]
    v -= u * (v @ u)
    v /= np.linalg.norm(v)
    n = np.cross(u, v)
    n = n if n[1] > 0 else -n
    o = G[i, j] + n * max(float(((G[i - 6:i + 7, j - 2:j + 3] - G[i, j]) @ n).max()), .0002)
    print("[vin] centre", o.round(4), "photo", c, "normal", n.round(2))
    T.pl("vin_plate", [(-.0340, -.0060), (.0340, -.0060), (.0340, .0060), (-.0340, .0060)], tuple(o), tuple(u), tuple(v), .0002, .0012, n=tuple(n), r=.0012, mat="dash_plastic", asm=a, bevel=.0002)
    for k, w in enumerate((-.0165, .0165)):
        T.allen(f"vin_screw{k}", tuple(o + u * w + n * .0012), tuple(n), .0024, a, mat="zinc", h=.0012)


def pillars(parent):
    for sd, s in SIDES:
        a = Asm(f"a_pillar_lining_{sd}", "Windscreen pillar lining", "interior", info={"Glued to": "Windscreen pillar"}, out=(0, -s, -.3))
        rows, ends = [], []
        for x in np.linspace(.7420, 1.0180, 40):
            r = fit.cut("ws_rubber", 0, x, lambda q: (q[:, 1] > .50) & (q[:, 2] > .86))
            L = lip(x)
            r = r[r[:, 1] > r[np.argmin(r[:, 2]), 1] - .0215]
            w = min(max((x - .9700) / .0400, 0), 1)
            A, B = (r[np.argmin(r[:, 1])][1:] + np.array([0, -.0010])) * (1 - w) + (r[np.argmin(r[:, 2])][1:] + np.array([-.0060, -.0020])) * w, L[0]                                             # over the rubber, up to the glass [F BaT-165 nos 187, 202]
            n = np.array([-(A - B)[1], (A - B)[0]])
            n = n / np.hypot(*n)
            if n[0] > 0:
                n = -n
            k = np.linspace(0, 1, 13)
            q = A[None] * (1 - k[:, None]) + B[None] * k[:, None] + n[None] * (.0040 * (1 - k) + (.0060 - .0045 * float(np.clip((x - .97) / .04, 0, 1))) * np.sin(np.pi * k) ** .6)[:, None]
            rows.append(np.stack([np.full(13, x), s * q[:, 0], q[:, 1]], 1))
            ends.append([(x, s * u, w) for u, w in L[1:]])
        G = np.array(rows)
        for _ in range(2):
            G[1:-1] = (G[1:-1] * 2 + G[:-2] + G[2:]) / 4
        xs = np.unique(np.r_[G[:, 0, 0], .8350, .8370, .8380, .8386, .8395, .8410])                                      # the lip steps sideways at .8383: more stations there
        x0 = G[:, 0, 0].copy()
        G = np.stack([np.stack([np.interp(xs, x0, G[:, j, c]) for c in range(3)], 1) for j in range(G.shape[1])], 1)
        ends = [[(x, s * u, w) for u, w in lip(x)[1:]] for x in xs]
        G = fit.clear(G * [1, s, 1], (0, -.85, -.5), .0025, .08, ("shell_skin", "door_jamb_R", "ws_rubber"), soft=6) * [1, s, 1]
        E = np.array(ends)
        G = np.concatenate([G, E], 1)
        # its upper end is tucked under the headliner
        d = (G[-1] - G[-3]) / 2
        G = np.concatenate([G, np.array([G[-1] + d * u + np.array([0, s * .0006 * u, .0004 * u]) for u in (1, 2, 3)])], 0)
        E = G[:, -1]
        away = lambda P: (np.array([np.linalg.norm(E - p, axis=1).min() for p in P]) > .0040) & (P[:, 0] > .7850)      # noqa: E731
        # its lower end stands on the padding of the dashboard [F BaT-165 nos 187, 188, 202]
        sh = Sheet.patch(G, np.broadcast_to(np.array([0, -s, -.5]), G.shape)).without(lambda P: np.maximum(P[:, 2] - pad_z(P) - .0014, np.abs(P[:, 1]) - .6350))
        sh.solid(f"ap_lining_{sd}", "vinyl_black", a, thick=.0016, flange=.0045, inner="felt", flange_if=away)
        if sd == "L":
            vin_plate(G, a)
        a = Asm(f"b_pillar_lining_{sd}", "Door pillar lining", "interior", info={"Glued to": "Door pillar"}, out=(0, -s, 0))
        rows = []
        lip_at = lambda z: (lambda c: np.array([c[:, 0].min(), c[:, 1].min()]))(fit.cut("door_jamb_R", 2, z, lambda c: (c[:, 0] > 1.66) & (c[:, 0] < 1.88) & (c[:, 1] > .5)))      # noqa: E731
        for z in np.linspace(.8470, 1.1500, 40):                                                                        # its lower end stands on the cover of the lock pillar, under the end plate of the moulding
            j, q, r = [fit.cut(n, 2, min(max(z, .9150), 1.125), lambda c: (c[:, 0] > 1.66) & (c[:, 0] < 1.88) & (c[:, 1] > .5)) for n in ("door_jamb_R", "quarter_inner_R", "qg_rubber_R")]
            up = z - min(max(z, .9150), 1.125)
            sh = np.array([up * .40, -up * .47, up])
            if up < 0:                                                                                                  # below the window it follows the lip of the door opening
                sh[:2] = [lip_at(z)[0] - j[:, 0].min(), lip_at(max(z, .8620))[1] - j[:, 1].min()]
            j, q, r = j + sh, q + sh, r[r[:, 0] < r[:, 0].min() + .030] + sh
            x0, x1, x2 = j[:, 0].min(), q[:, 0].min(), r[:, 0].min()
            C = np.array([(x0 - .0022, j[:, 1].min() + .0040), (x0 - .0016, j[:, 1].min() - .0030), (x0 + .0060, j[:, 1].min() - .0062), (x1 + .0040, q[:, 1].min() - .0070), (q[:, 0].max() + .0060, q[:, 1].min() - .0040), (x2 + .0170, r[:, 1].min() - .0010)])
            d = np.r_[0, np.cumsum(np.hypot(*np.diff(C, axis=0).T))]
            t = np.linspace(0, d[-1], 21)
            F = relax(np.stack([np.interp(t, d, C[:, 0]), np.interp(t, d, C[:, 1])], 1), 3)
            rows.append(np.stack([F[:, 0], s * F[:, 1], np.full(21, z)], 1))
        G = np.array(rows)
        for _ in range(3):
            G[1:-1] = (G[1:-1] * 2 + G[:-2] + G[2:]) / 4
        O = np.broadcast_to(np.array([0, -s, 0.0]), G.shape)
        # below the window its rear edge ends behind the cover of the lock pillar, not outside the seal
        low = lambda P: np.maximum(np.maximum(P[:, 2] - .9020, .6655 + np.maximum(P[:, 2] - .8620, 0) * -.10 - np.abs(P[:, 1])), 1.7040 - P[:, 0])      # noqa: E731
        Sheet.patch(G, O).without(low).solid(f"bp_lining_{sd}", "vinyl_black", a, thick=.0016, flange=.0030, inner="felt")


def visors(parent, H):
    zl = lambda x, y: H[np.argmin(np.abs(H[:, 10, 0] - x)), np.argmin(np.abs(H[50, :, 1] - abs(y))), 2]              # noqa: E731
    for sd, s in SIDES:
        a = Asm(f"sun_visor_{sd}", "Sun visor", "interior", info={"Fixed with": "1 bracket, 2 screws"} | ({"With": "Mirror"} if s > 0 else {}), out=(0, 0, -1))
        # outline (across from the middle, rearwards), hinge edge at x = 0
        o = [(.0480, .0000), (.1000, .0000), (.1050, .0120), (.1230, .0120), (.1280, .0000), (.4550, .0000), (.4640, .0100), (.4600, .1180), (.4400, .1400), (.2050, .1400), (.1700, .1180), (.0620, .1000), (.0480, .0860)]
        P = [Vector((1.0300 + v, s * u, 0)) for u, v in o]
        q0, q1, q2 = Vector((1.0300, 0, zl(1.04, .10) - .0185)), Vector((1.1500, 0, zl(1.15, .10) - .0165)), Vector((1.0400, .44, zl(1.04, .44) - .0195))
        ex = (q1 - q0).normalized()
        ey = Vector((0, 1, (q2.z - q0.z - ex.z / ex.x * .01) / .44)).normalized() if s > 0 else Vector((0, 1, -(q2.z - q0.z - ex.z / ex.x * .01) / .44)).normalized()
        n = ex.cross(ey).normalized()
        if n.z > 0:
            n = -n
        poly = [(p.x - 1.0300, p.y) for p in P]
        T.pl(f"sv_board_{sd}", poly, q0, ex, ey, -.0065, 0, n=n, r=.0120, nseg=6, mat="headliner", asm=a, bevel=.0045)
        T.pl(f"sv_black_{sd}", poly, q0, ex, ey, 0, .0065, n=n, r=.0120, nseg=6, mat="vinyl_black", asm=a, bevel=.0045)
        if s > 0:
            c = q0 + ex * .0660 + ey * .2900
            T.pl("sv_mirror_frame", lib.rect2d(-.0320, .0320, -.0600, .0600, .0070, 5), c, ex, ey, .0060, .0078, n=n, mat="dash_plastic", asm=a, bevel=.0006)
            T.pl("sv_mirror", lib.rect2d(-.0275, .0275, -.0555, .0555, .0050, 5), c, ex, ey, .0076, .0082, n=n, mat="chrome", asm=a)
        # 18: bearing with its rod in the outer front corner
        rod = [q0 + ey * s * .4500 + ex * .0010, q0 + ey * s * .4800 + ex * .0010]
        g = zl(1.03, .485)
        foot = Vector((1.0420, s * .4840, g - .0030))
        lib.tube(f"sv_rod_{sd}", [tuple(rod[0]), tuple(rod[1]), tuple(foot + Vector((-.004, 0, -.006)))], .0034, seg=12, fillet=.006, mat="enamel_black", asm=a)
        m = Vector((0, -s * .62, -.78)).normalized()
        T.pl(f"sv_foot_{sd}", lib.rect2d(-.0240, .0240, -.0130, .0130, .0110, 8), foot, Vector((1, 0, 0)), Vector((1, 0, 0)).cross(m), -.0020, .0060, n=m, mat="dash_plastic", asm=a, bevel=.0020)
        for e in (-1, 1):
            T.allen(f"sv_screw_{sd}{e:+d}", foot + m * .0060 + Vector((e * .0160, 0, 0)), m, .0036, a, mat="enamel_black", h=.0010, L=.014)
    # 16: block in the middle with the pins for both visors, screws 17
    c = Asm("visor_block", "Sun visor centre bearing", "interior", info={"Fixed with": "2 screws"}, out=(0, 0, -1))
    z = zl(1.03, .0)
    o = Vector((1.0260, 0, z - .0010))
    nn = Vector((.04, 0, -1)).normalized()
    T.pl("vb_block", lib.rect2d(-.0140, .0200, -.0360, .0360, .0090, 6), o, Vector((1, 0, .04)).normalized(), Vector((0, 1, 0)), 0, .0190, n=nn, mat="dash_plastic", asm=c, bevel=.0040)
    for s in (-1, 1):
        lib.cyl(f"vb_pin{s:+d}", (1.0310, s * .0340, z - .0185), (1.0310, s * .0520, z - .0185), .0034, 12, 0, mat="enamel_black", asm=c)
        T.allen(f"vb_screw{s:+d}", o + nn * .0190 + Vector((.0040, s * .0240, 0)), nn, .0034, c, mat="enamel_black", h=.0010, L=.030)
    lib.lathe("vb_plug", [(0, .0022), (.0040, .0020), (.0056, .0004), (.0056, 0), (0, 0)], origin=tuple(o + nn * .0190 + Vector((.0040, 0, 0))), axis=tuple(nn), seg=24, mat="rubber", asm=c)
    # interior mirror
    m = Asm("interior_mirror", "Interior mirror", "interior", info={"Setting": "Day and night"}, out=(0, 0, -1))
    g = fit.cut("ws_pane", 1, .0005, lambda q: (q[:, 0] > .90) & (q[:, 0] < .96))
    p0 = Vector((.9450, 0, float(g[:, 2].min() + (0)) if len(g) else 1.24))
    t = fit.tree(("ws_pane",)).ray_cast(Vector((.9450, 0, 1.0)), Vector((0, 0, 1)))
    if t[0]:
        p0 = t[0]
        gn = t[1] if t[1].z < 0 else -t[1]
    else:
        gn = Vector((.55, 0, -.83))
    lib.lathe("im_foot", [(0, .0110), (.0080, .0106), (.0125, .0080), (.0140, .0030), (.0140, .0004), (0, .0004)], origin=tuple(p0), axis=tuple(gn), seg=36, mat="dash_plastic", asm=m)
    ball = Vector((.9900, 0, 1.1950))
    lib.tube("im_stem", [tuple(p0 + gn * .0080), tuple(p0 + gn * .0260 + Vector((.004, 0, -.004))), tuple(ball)], .0048, seg=16, fillet=.012, mat="dash_plastic", asm=m)
    f = Vector((.955, -.20, -.12)).normalized()                                                                     # turned to the driver
    up = (Vector((0, 0, 1)) - f * f.z).normalized()
    ex = up.cross(f)
    cc = ball + f * .0120
    out = lambda k: [(math.copysign(abs(math.cos(a)) ** .42, math.cos(a)) * (.1220 - k), math.copysign(abs(math.sin(a)) ** .55, math.sin(a)) * (.0290 - k)) for a in np.linspace(0, 2 * math.pi, 72, endpoint=False)]   # noqa: E731
    lib.loft("im_housing", [[tuple(cc + ex * u + up * v + f * d) for u, v in out(k)] for k, d in ((.0200, -.0100), (.0080, -.0070), (.0020, -.0010), (0, .0060), (.0004, .0120), (.0024, .0132))], mat="dash_plastic", asm=m, smooth=60)
    T.pl("im_glass", out(.0030), cc + f * .0128, ex, up, 0, .0008, n=f, mat="chrome", asm=m)
    T.pl("im_tab", [(-.0110, -.0330), (.0110, -.0330), (.0090, -.0440), (-.0090, -.0440)], cc + f * .0040, ex, up, -.0020, .0030, n=f, r=.0030, mat="dash_plastic", asm=m, bevel=.0008)


def frame_at(H, x, y, s):
    """Point and axes on the lining: along the car, downwards along the surface, normal."""
    i = int(np.argmin(np.abs(H[:, -6, 0] - x)))
    j = int(np.argmin(np.abs(H[i, :, 1] - y)))
    j = min(max(j, 2), H.shape[1] - 3)
    p, a, b = H[i, j], H[i, j - 2], H[i, j + 2]
    v = (b - a) / np.linalg.norm(b - a)
    n = np.array([0, -abs(v[2]), -abs(v[1])])
    return [Vector((q[0], s * q[1], q[2])) for q in (p, v, n)]


def lamps(H):
    for sd, s in SIDES:
        a = Asm(f"interior_light_{sd}", "Interior light", "electrics", info={"Switch": "Tilting lens"}, out=(0, -s, -1))
        p, v, n = frame_at(H, *LIGHT, s)
        a0, a1 = (frame_at(H, LIGHT[0] + e * .0400, LIGHT[1], s)[0] for e in (-1, 1))
        X = (a1 - a0).normalized()                                                              # the roof falls to the rear, the lamp lies along it
        v = (v - X * v.dot(X)).normalized()
        n = (n - X * n.dot(X) - v * n.dot(v)).normalized()
        p = p + n * max(0.0, max((a0 - p).dot(n), (a1 - p).dot(n)))
        T.pl(f"il_pad_{sd}", lib.rect2d(-.0495, .0495, -.0214, .0214, .0046, 5), p, X, v, .0001, .0020, holes=[lib.rect2d(-.0420, .0420, -.0144, .0144, .0032, 4)], n=n, mat="rubber", asm=a, bevel=0)          # 964 555 153 00
        T.pl(f"il_frame_{sd}", lib.rect2d(-.0500, .0500, -.0220, .0220, .0050, 5), p, X, v, .0021, .0085, holes=[lib.rect2d(-.0425, .0425, -.0150, .0150, .0030, 4)], n=n, mat="dash_plastic", asm=a, bevel=.0020)
        T.pl(f"il_lens_{sd}", lib.rect2d(-.0440, .0440, -.0165, .0165, .0030, 4), p, X, v, .0060, .0115, n=n, mat="lamp_clear", asm=a, bevel=.0020)
        T.pl(f"il_reflector_{sd}", lib.rect2d(-.0400, .0400, -.0125, .0125, .0030, 4), p, X, v, -.0115, -.0105, n=n, mat="plastic_white", asm=a)
        T.pl(f"il_can_{sd}", lib.rect2d(-.0415, .0415, -.0138, .0138, .0035, 4), p, X, v, -.0115, .0050, holes=[lib.rect2d(-.0400, .0400, -.0125, .0125, .0030, 4)], n=n, mat="plastic_white", asm=a)
        lib.lathe(f"il_bulb_{sd}", [(0, -.0150), (.0028, -.0135), (.0030, .0135), (0, .0150)], origin=tuple(p - n * .0045), axis=(1, 0, 0), seg=20, mat="lamp_clear", asm=a)
        for e in (-1, 1):
            lib.lathe(f"il_cap_{sd}{e:+d}", [(0, 0), (.0033, 0), (.0033, .0040), (.0010, .0060), (0, .0060)], origin=tuple(p - n * .0045 + X * e * .0140), axis=(e, 0, 0), seg=20, mat="brass", asm=a)
            T.pl(f"il_spring_{sd}{e:+d}", [(-.0040, -.0060), (.0040, -.0060), (.0040, .0045), (-.0040, .0045)], p + X * e * .0208 - n * .0045, v, n, -.0004, .0004, n=X, mat="brass", asm=a)
        for k in range(9):
            u = -.0320 + k * .0080
            T.pl(f"il_rib_{sd}{k}", lib.rect2d(u - .0012, u + .0012, -.0140, .0140, .0006, 2), p, X, v, .0110, .0122, n=n, mat="lamp_clear", asm=a)


def hooks(H):
    for sd, s in SIDES:
        a = Asm(f"coat_hook_{sd}", "Coat hook", "interior", info={"Fixed with": "1 screw M5"}, out=(0, -s, 0))
        p, v, n = frame_at(H, 1.8650, .5180, s)
        X = Vector((1, 0, 0))
        T.pl(f"ch_base_{sd}", lib.rect2d(-.0090, .0090, -.0125, .0125, .0030, 4), p, X, v, -.0004, .0016, n=n, mat="zinc", asm=a)
        T.bolt(f"ch_screw_{sd}", p + n * .0016 - v * .0040, n, .0070, a, "zinc", h=.0024)
        lib.loft(f"ch_hook_{sd}", [[tuple(p + X * (e * w) + v * (d + c) + n * h) for e, c in ((-1, -.0012), (1, -.0012), (1, .0012), (-1, .0012))] for d, h, w in ((.0070, .0010, .0060), (.0110, .0060, .0060), (.0130, .0140, .0055), (.0110, .0210, .0050), (.0060, .0230, .0045))], mat="zinc", asm=a)
        sec = []
        for d, h, w in ((-.0200, .0040, .0100), (-.0180, .0110, .0120), (-.0080, .0165, .0135), (.0040, .0200, .0140), (.0140, .0240, .0140), (.0190, .0250, .0125)):
            sec.append([tuple(p + X * (u * w) + v * d + n * (.0010 + (h - .0010) * k)) for u, k in ((-1, 0), (-1, .75), (-.80, 1), (.80, 1), (1, .75), (1, 0))])
        lib.loft(f"ch_cover_{sd}", sec, mat="dash_plastic", asm=a, bevel=.0010)


def build():
    a, H = lining()
    pillars(a)
    visors(a, H)
    lamps(H)
    hooks(H)
