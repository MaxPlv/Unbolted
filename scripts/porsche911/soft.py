"""Porsche 911 SC: helpers for upholstery - seams, piping, padded shapes."""
import math
import bmesh
import numpy as np
from mathutils import Vector
from carkit import lib


def resample(P, step):
    P = np.asarray(P, float)
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    n = max(2, int(round(d[-1] / step)) + 1)
    s = np.linspace(0, d[-1], n)
    return np.stack([np.interp(s, d, P[:, k]) for k in range(P.shape[1])], 1)


def stitches(name, P, N, asm, L=.0042, gap=.0022, r=.00042, lift=.0002, mat="stitch", slant=0.0):
    """Seam: a row of short threads along the line P, N - normal of the cover (one or per point). slant - threads across the seam, metres."""
    P = np.asarray(P, float)
    N = np.broadcast_to(np.asarray(N, float), P.shape)
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    at = lambda s, Q: np.array([np.interp(s, d, Q[:, k]) for k in range(3)])                                # noqa: E731
    bm = bmesh.new()
    s = gap / 2
    while s + L < d[-1]:
        a, b = at(s, P), at(s + L, P)
        n = at(s + L / 2, N)
        n /= np.linalg.norm(n) or 1
        t = b - a
        t /= np.linalg.norm(t) or 1
        w = np.cross(n, t)
        if slant:
            a, b = a - w * slant / 2, b + w * slant / 2
            t = (b - a) / np.linalg.norm(b - a)
            w = np.cross(n, t)
        rings = []
        for q, k, h in ((a, .5, -.6), (a + t * L * .18, 1, .4), (b - t * L * .18, 1, .4), (b, .5, -.6)):
            rings.append([bm.verts.new(q + n * (lift + h * r) + (w * math.cos(x) + n * math.sin(x)) * r * k) for x in np.linspace(0, 2 * math.pi, 6, endpoint=False)])
        for A, B in zip(rings, rings[1:]):
            for i in range(6):
                bm.faces.new((A[i], A[(i + 1) % 6], B[(i + 1) % 6], B[i]))
        bm.faces.new(rings[0][::-1])
        bm.faces.new(rings[-1])
        s += L + gap
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=60)


def piping(name, P, r, asm, mat="leather", closed=False, seg=10):
    P = [tuple(q) for q in P]
    if closed:
        P = P + [P[0]]
    return lib.tube(name, P, r, seg=seg, mat=mat, asm=asm)


def groove(d, w):
    """Bump profile of a seam: 1 in the middle, 0 at the distance w."""
    return np.exp(-(np.asarray(d) / (w * .5)) ** 2)


def ring_pts(c, u, v, r, n=96, a0=0.0, a1=2 * math.pi, end=False):
    return [Vector(c) + Vector(u) * r * math.cos(x) + Vector(v) * r * math.sin(x) for x in np.linspace(a0, a1, n, endpoint=end)]


def closed_curve(P, k=14):
    """Smooth closed line through 2-D points (Catmull-Rom)."""
    P = np.asarray(P, float)
    n, out = len(P), []
    t = np.linspace(0, 1, k, endpoint=False)[:, None]
    for i in range(n):
        a, b, c, d = P[i - 1], P[i], P[(i + 1) % n], P[(i + 2) % n]
        out.append(.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t * t + (3 * b - a - 3 * c + d) * t ** 3))
    return np.vstack(out)


def by_length(P, s, closed=True):
    """Points of a 2-D line at the arc lengths s."""
    P = np.asarray(P, float)
    Q = np.vstack([P, P[:1]]) if closed else P
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1))]
    return np.stack([np.interp(s, d, Q[:, k]) for k in range(Q.shape[1])], 1), d


def normals2(P):
    """Outward normals of a closed 2-D line, whichever way it runs."""
    T = np.roll(P, -1, 0) - np.roll(P, 1, 0)
    N = np.stack([T[:, 1], -T[:, 0]], 1)
    N /= np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-9)
    area = np.sum(P[:, 0] * np.roll(P[:, 1], -1) - np.roll(P[:, 0], -1) * P[:, 1])
    return N if area > 0 else -N


def pleat(s, seams, bulge=.0045, g=.0042, dep=.0030, w=.0020, edge=.030):
    """Height of a quilted cover along its line s: double seams (2 g apart) at `seams`, soft pillows between them."""
    s, q = np.asarray(s, float), np.sort(np.asarray(seams, float))
    d = np.abs(s[:, None] - q[None])
    i = np.searchsorted(q, s)
    lo = np.where(i > 0, q[np.maximum(i - 1, 0)], q[0] - 2 * edge)
    hi = np.where(i < len(q), q[np.minimum(i, len(q) - 1)], q[-1] + 2 * edge)
    p = np.maximum((hi - lo) / 2, g * 1.5)
    m = d.min(1)
    t = np.clip((m - g) / (p - g), 0, 1)
    out = bulge * (1 - (1 - t) ** 2.4) * (m > g) + bulge * .35 * (m <= g) * (1 - (m / g) ** 4)
    out = out - dep * np.exp(-((m - g) / w) ** 2)
    far = np.maximum(q[0] - s, s - q[-1])                            # beyond the last seam the pillow runs out smoothly
    f = np.clip((far - edge * .6) / (edge * 1.6), 0, 1)
    return out * (1 - f * f * (3 - 2 * f))


def skin(name, rings, asm, mat="leather", smooth=70, cap=True):
    return lib.loft(name, [[tuple(p) for p in r] for r in rings], cap=cap, mat=mat, asm=asm, smooth=smooth)


def round_ends(r, k=6):
    """(inset from the end, inset of the outline) for a rounded end of radius r."""
    return [(r * (1 - np.sin(a)), r * (1 - np.cos(a))) for a in np.linspace(0, np.pi / 2, k + 1)[::-1]]


def quilt(name, st, base, W, seams, place, asm, thick=.024, r=.009, dish=None, bottom=None, bulge=.0050, g=.0042, dep=.0030, rows=(-1, 1), mat="leather", vs=13, thread=True, L=.0050, nose=None):
    """Quilted pad. st - stations along it, base(s) - height of the cover, W(s) - half width, place(y, s, d) -> points of the car; dish(v) - extra height across, v = y / W;
    bottom(y, s) - lower side, by default base - thick."""
    st = np.asarray(st, float)
    n = len(st)
    lo = np.linspace(st[-1], st[0], max(12, n // 9))
    up = pleat(st, seams, bulge=bulge, g=g, dep=dep)
    dish = dish or (lambda v: 0 * v)
    ends = round_ends(r, 5)
    V = [(-1, e, i) for e, i in ends] + [(v, 0, 0) for v in np.linspace(-.90, .90, vs)] + [(1, e, i) for e, i in ends[::-1]]
    rings = []
    for v, e, i in V:
        w, wl = W(st), W(lo)
        y = v * w - math.copysign(e, v) * (abs(v) == 1)
        yl = v * wl - math.copysign(e, v) * (abs(v) == 1)
        k = np.clip((1 - np.abs(y) / w) / .10, 0, 1) ** .6
        # rounded front and rear ends of the pad
        n0, n1 = nose or (r, r)
        q0, q1 = np.minimum((st - st[0]) / n0, 1), np.minimum((st[-1] - st) / n1, 1)
        end = n0 * (1 - np.sqrt(np.maximum(1 - (1 - q0) ** 2, 0))) + n1 * (1 - np.sqrt(np.maximum(1 - (1 - q1) ** 2, 0)))
        d = base(st) + dish(y / w) + up * k - i - end
        b = (bottom(yl, lo) if bottom else base(lo) + dish(yl / wl) - thick) + i * .6
        rings.append(np.vstack([place(y, st, np.maximum(d, (bottom(y, st) + .004) if bottom else -9)), place(yl, lo, b)]))
    ob = skin(name, rings, asm, mat)
    if thread:
        for j, c in enumerate(seams):
            for o in rows:
                s = c + o * g
                if not st[0] + .008 < s < st[-1] - .008:
                    continue
                w = float(W(np.array([s]))[0]) - .010
                y = np.linspace(-w, w, 26)
                i = int(np.argmin(np.abs(st - s)))
                f = lambda t, h: place(y, np.full(26, t), base(np.full(26, t)) + dish(y / (w + .010)) + up[i] + h)     # noqa: E731
                P = f(s, 0)
                N = f(s, .001) - P
                stitches(f"{name}_thread{j}{o:+d}", P, N, asm, L=L, gap=L * .55)
    return ob
