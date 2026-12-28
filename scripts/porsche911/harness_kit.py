"""Pieces every wiring harness is made of: taped bundles along the ways of harness_ways.py, single wires, receptacles on the blades found in the model, grommets, connectors, ground eyes."""
import math
import numpy as np
from mathutils import Vector
from carkit import lib
from . import fit
from . import kit as T
from .elec_kit import F, inset, plug, rings
from .harness_ways import WAYS
from .lamps import through

V = Vector
COLS = ("wire_red", "wire_black", "wire_yellow", "wire_green", "wire_brown", "wire_white", "wire_blue", "wire_grey")
_way, USED = {}, {}


def hermite(P, h):
    """Smooth line through points that stand at uneven distances (tangents weighted by the lengths: no overshoot)."""
    P = np.array([tuple(p) for p in P], float)
    if len(P) == 2:
        n = max(int(np.linalg.norm(P[1] - P[0]) / h), 1)
        return P[0] + (P[1] - P[0]) * np.linspace(0, 1, n + 1)[:, None]
    l = np.maximum(np.linalg.norm(np.diff(P, axis=0), axis=1), 1e-6)
    s = np.diff(P, axis=0) / l[:, None]
    m = np.empty_like(P)
    m[1:-1] = (s[:-1] * l[1:, None] + s[1:] * l[:-1, None]) / (l[1:] + l[:-1])[:, None]
    m[0], m[-1] = 1.5 * s[0] - .5 * m[1], 1.5 * s[-1] - .5 * m[-2]
    out = []
    for i in range(len(l)):
        n = max(int(math.ceil(l[i] / h)), 1)
        t = (np.arange(n) / n)[:, None]
        out.append((2 * t ** 3 - 3 * t ** 2 + 1) * P[i] + (t ** 3 - 2 * t ** 2 + t) * l[i] * m[i] + (3 * t ** 2 - 2 * t ** 3) * P[i + 1] + (t ** 3 - t ** 2) * l[i] * m[i + 1])
    return np.vstack(out + [P[-1:]])


# small corrections of the ways where two harnesses or a harness and a part touched: distance along the run, half length, shift
NUDGE = {
    "front": [(.018, .045, (0, -.018, 0))], "eng.cdi": [(.060, .056, (0, -.019, 0))],
    "window.R": [(.112, .040, (.003, 0, 0)), (.540, .030, (-.0025, 0, -.0015))],
    "cc.rear": [(1.160, .030, (0, 0, .0025)), (1.190, .036, (0, -.0087, .0035))], "tunnel.C": [(.012, .012, (.0015, 0, 0))],
    "door.mir.L": [(.053, .030, (0, -.0005, -.0025))], "eng.breath": [(-.012, .014, (0, 0, -.0009))], "eng.cold": [(-.012, .012, (.0020, 0, -.0010))], "pump": [(.024, .022, (0, -.0010, 0))],
}


def way(run):
    """Radius, points at about 5 mm, their distances from the start."""
    if run not in _way:
        r, P = WAYS[run]
        Q = hermite(P, .005)
        for s0, h, u in NUDGE.get(run, ()):
            l = np.r_[0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1))]
            x = np.clip((1 - np.abs(l - (s0 if s0 >= 0 else l[-1] + s0)) / h) / .6, 0, 1)
            Q = Q + (x * x * (3 - 2 * x))[:, None] * np.array(u)
        _way[run] = r, Q, np.r_[0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1))]
    return _way[run]


def at(run, s):
    """Point and direction at a distance from the start (negative: from the end)."""
    r, Q, l = way(run)
    s = s if s >= 0 else l[-1] + s
    p = [V([float(np.interp(x, l, Q[:, k])) for k in range(3)]) for x in (s - .003, s, s + .003)]
    return p[1], (p[2] - p[0]).normalized()


def near(run, p):
    """Distance along the run of its point nearest to p."""
    r, Q, l = way(run)
    return float(l[int(np.linalg.norm(Q - np.array(tuple(p)), axis=1).argmin())])


def part(run, a=0., b=0.):
    r, Q, l = way(run)
    s = np.r_[a, l[(l > a + .001) & (l < l[-1] - b - .001)], l[-1] - b]
    P = np.stack([np.interp(s, l, Q[:, k]) for k in range(3)], 1)
    for i, j, x in ((0, 1, a), (-1, -2, b)):                # negative: straight on, into the boot
        if x < 0:
            d = P[i] - P[j]
            P[i] = P[i] + d / max(np.linalg.norm(d), 1e-9) * -x
    return P


def bundle(run, asm, a=0., b=0., mat="loom", r=None, seg=14):
    """Bundle wound with tape, a and b shorter at its ends. Returns ((point, outward direction) of the start, of the end)."""
    r = r or way(run)[0]
    USED[run] = max(r, USED.get(run, 0))
    P = part(run, a, b)
    lib.tube("w_" + run, [tuple(p) for p in P], r, seg=seg if r > .003 else 10, fillet=0, mat=mat, asm=asm)
    P = [V(p) for p in P]
    return (P[0], (P[0] - P[1]).normalized()), (P[-1], (P[-1] - P[-2]).normalized())


def wrap(run, s, asm, L=.024, dr=.0011, name=None, mat="loom"):
    """More layers of tape where a branch leaves."""
    r, Q, l = way(run)
    s = s if s >= 0 else l[-1] + s
    a, b = max(s - L / 2, .0005), min(s + L / 2, l[-1] - .0005)
    P = part(run, a, l[-1] - b)
    n = len(P)
    rr = [r + dr * min(1., .35 + 2. * min(i, n - 1 - i) / max(n - 1, 1)) for i in range(n)]
    lib.tube(name or f"w_{run}_tape{int(s * 1000)}", [tuple(p) for p in P], rr, seg=16, fillet=0, mat=mat, asm=asm)


def line(name, P, r, asm, mat, h=.0022, seg=8):
    lib.tube(name, [tuple(p) for p in hermite(P, h)], r, seg=seg, fillet=0, mat=mat, asm=asm)


def fan(name, end, r, targets, asm, rad=.0011, first=0, lead=.0035, k=.0080):
    """Single wires from the end of a bundle to their terminals: targets - (point, direction from the terminal to the cable[, points between])."""
    c, t = V(end[0]), V(end[1]).normalized()
    e1 = t.orthogonal().normalized()
    e2 = t.cross(e1)
    n = len(targets)
    ang = [math.atan2((V(q[0]) - c).dot(e2), (V(q[0]) - c).dot(e1)) for q in targets]
    order = sorted(range(n), key=lambda i: ang[i])
    mean = math.atan2(sum(math.sin(a) for a in ang), sum(math.cos(a) for a in ang))
    ro = 0 if n == 1 else max(r - rad - .0002, rad * .6)
    for j, i in enumerate(order):
        a = mean + 2 * math.pi * (j - (n - 1) / 2) / n
        o = (e1 * math.cos(a) + e2 * math.sin(a)) * ro
        q = targets[i]
        p, d = V(q[0]), V(q[1]).normalized()
        L = (p - c).length
        P = [c - t * .0060 + o, c + t * min(lead, .25 * L) + o] + [V(x) for x in (q[2] if len(q) > 2 else ())] + [p + d * min(k, .40 * L), p - d * .0012]
        line(f"{name}_wire{i}", P, rad, asm, COLS[(first + i) % len(COLS)])


class Blade:
    """Flat terminal of the finished car: centre, axis to its tip, width, thickness."""

    def __init__(self, name, toward=None, tip=None):
        X, _ = fit.mesh(name)
        c = (X.min(0) + X.max(0)) / 2
        _, _, A = np.linalg.svd(X - X.mean(0), full_matrices=False)
        ax, w, n = (V(a).normalized() for a in A)
        s = ax.dot(V(tip)) if tip is not None else ax.dot(V(toward) - V(c))
        self.ax = ax if s > 0 else -ax
        self.w, self.n = w, n
        e = (X - c) @ np.array([tuple(self.ax), tuple(w), tuple(n)]).T
        self.L, self.W, self.T = np.ptp(e, axis=0)
        self.c = V(c)
        self.tip = V(c) + self.ax * float(e[:, 0].max())


def recv(name, b, asm, mat="sleeve_grey", over=.78, out=None, slim=0.):
    """Receptacle in its insulating sleeve pushed on a blade. out: the wire leaves sideways (flag type). Returns where the wire starts and its direction."""
    f = F(b.tip, b.w, b.n, b.ax)
    w, h = b.W / 2 + .0011 - slim, b.T / 2 + .0016 - slim * .5
    P = lib.fillet2d(lib.rect2d(-w, w, -h, h), min(w, h) * .45, 3)
    hole = lib.rect2d(-b.W / 2 - .0003, b.W / 2 + .0003, -b.T / 2 - .0003, b.T / 2 + .0003)
    f.pl(name, P, -b.L * over, .0010, holes=[hole], mat=mat, asm=asm, bevel=0)
    if out is not None:
        rings(name + "_end", f, [(P, .0008), (inset(P, .0006), .0016)], mat=mat, asm=asm)
        o = V(out)
        o = (o - b.ax * o.dot(b.ax)).normalized()
        q = b.tip - b.ax * .0022
        reach = min(w / max(abs(o.dot(b.w)), 1e-6), h / max(abs(o.dot(b.n)), 1e-6))
        return q + o * (reach - .0004), o
    kw, kh = .0018 / w, .0018 / h
    m = lambda s: [(u * (1 + (kw - 1) * s), v * (1 + (kh - 1) * s)) for u, v in P]                          # noqa: E731
    rings(name + "_end", f, [(P, .0008), (m(.35), .0020), (m(1.), .0042), (m(1.), .0062)], mat=mat, asm=asm)
    return b.tip + b.ax * .0058, b.ax


def plugs(name, blades, end, r, asm, rad=.0011, first=0, tip=None, mat="sleeve_grey", out=None, slim=0., over=.78, via=None, lead=.0035):
    """A receptacle on every blade and the wires to them from the end of the bundle."""
    G = []
    for i, n in enumerate(blades):
        b = Blade(n, toward=end[0], tip=tip)
        p, d = recv(f"{name}_recv{i}", b, asm, mat, over, out, slim)
        G.append((p, d) + ((via,) if via else ()))
    fan(name, end, r, G, asm, rad, first, lead)
    return G


def hull(P):
    P = sorted(set((round(x, 7), round(y, 7)) for x, y in P))
    H = []
    for Q in (P, P[::-1]):
        h = []
        for p in Q:
            while len(h) > 1 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 1e-12:
                h.pop()
            h.append(p)
        H += h[:-1]
    return H


def crossing(run, p, d, R):
    r, Q, l = way(run)
    s = (Q - np.array(tuple(p))) @ np.array(tuple(d))
    best = None
    for i in np.where(s[:-1] * s[1:] <= 0)[0]:
        k = s[i] / (s[i] - s[i + 1]) if s[i] != s[i + 1] else 0
        x = Q[i] + (Q[i + 1] - Q[i]) * k
        e = np.linalg.norm(x - np.array(tuple(p)))
        if e < R and (best is None or e < best[0]):
            best = e, V(x), V((Q[i + 1] - Q[i]) / np.linalg.norm(Q[i + 1] - Q[i]))
    return best and (best[1], best[2])


def gland(name, p, d, hole, asm, up=.0050, low=.0050, R=None, runs=None, wide=None, mat="rubber"):
    """Grommet where bundles go through a sheet; what goes through is found from the ways themselves. One bundle: centred on it; several: a web of rubber with an opening round them."""
    p, d = V(p), V(d).normalized()
    H = [(k, crossing(k, p, d, wide or hole)) for k in (runs or USED)]
    H = [(k, x) for k, x in H if x]
    if not H:
        print("[gland]", name, "nothing goes through")
        return
    if len(H) == 1:
        k, (x, t) = H[0]
        r = USED.get(k, way(k)[0])
        through(name, x, d, hole, r / max(abs(t.dot(d)), .5) + .0004, asm, R, up, low, mat=mat)
        return
    e1 = d.orthogonal().normalized()
    f = F(p, e1, d.cross(e1), d)
    C = []
    for k, (x, t) in H:
        r = USED.get(k, way(k)[0]) + .0003
        q = x - p
        C.append((q.dot(f.x), q.dot(f.y), r / max(abs(t.dot(d)), .55)))
    # smallest circle round all of them: the grommet is centred on the bundles
    cu, cv = sum(c[0] for c in C) / len(C), sum(c[1] for c in C) / len(C)
    step = .5
    for _ in range(400):
        u, v, r = max(C, key=lambda c: math.hypot(c[0] - cu, c[1] - cv) + c[2])
        cu, cv = cu + (u - cu) * step * .1, cv + (v - cv) * step * .1
        step *= .985
    C = [(u - cu, v - cv, r) for u, v, r in C]
    p = p + f.x * cu + f.y * cv
    f = F(p, e1, d.cross(e1), d)
    far = max(math.hypot(u, v) + r for u, v, r in C)
    hole = far + .0026
    through(name, p, d, hole, max(min(hole - .0022, max(far + .0004, hole * .80)), .001), asm, R, up, low, mat=mat)
    f.pl(name + "_web", lib.circle2d(0, 0, max(min(hole - .0022, max(far + .0004, hole * .80)), .001) + .0003, 40), -.0012, .0012, holes=[hull([(u + r * math.cos(a), v + r * math.sin(a)) for u, v, r in C for a in np.linspace(0, 2 * math.pi, 25)[:-1]])], mat=mat, asm=asm, bevel=0)
    print(f"[gland] {name}: centre {[round(x, 4) for x in p]}, hole {hole * 1000:.1f} mm: {[k for k, _ in H]}")


def tie(name, members, asm, up=None, w=.0018):
    """Tie-wrap round bundles lying side by side: members - (run, distance)."""
    c, t = at(*members[0])
    P = [(at(k, near(k, c))[0] if i else c, USED.get(k, way(k)[0])) for i, (k, _) in enumerate(members)]
    m = sum((p for p, _ in P), V()) / len(P)
    u = V(up) if up else t.orthogonal()
    e1 = t.cross(u).normalized()
    e2 = e1.cross(t).normalized()
    f = F(m, e1, e2, t)
    G = lambda x: hull([((p - m).dot(e1) + (r + x) * math.cos(a), (p - m).dot(e2) + (r + x) * math.sin(a)) for p, r in P for a in np.linspace(0, 2 * math.pi, 37)[:-1]])          # noqa: E731
    A, B = G(.0015), G(.0002)
    f.pl(name, A, -w, w, holes=[B], mat="plastic_black", asm=asm, bevel=.0002)
    q = max(A, key=lambda x: x[1])
    f.pl(name + "_head", lib.rect2d(q[0] - .0032, q[0] + .0032, q[1] - .0004, q[1] + .0036), -.0026, .0026, mat="plastic_black", asm=asm, bevel=.0004)


def ribbon(name, P, w, t, asm, mat="braid", up=(0, 0, 1)):
    """Flat braided strap: width w, thickness t, lying across `up`."""
    Q = [V(p) for p in hermite(P, .006)]
    S = []
    for i, p in enumerate(Q):
        d = (Q[min(i + 1, len(Q) - 1)] - Q[max(i - 1, 0)]).normalized()
        s = d.cross(V(up)).normalized()
        n = s.cross(d)
        S.append([p + s * u + n * v for u, v in lib.fillet2d(lib.rect2d(-w / 2, w / 2, -t / 2, t / 2), t * .4, 2)])
    return lib.loft(name, S, mat=mat, asm=asm, bevel=0)


def strap(name, A, B, pts, w, t, asm, mat="braid", eye=.0010, neck=.010):
    """Braided earth strap between two bolts. A, B - (centre of the eye, its normal, direction of the lug, bore, outer radius[, reach]): with reach the lug is bent
    to the side of the normal at that distance from the bolt; pts - (point, normal of the braid) between the lugs. Returns the length of the braid."""
    ends = []
    for k, (p, n, d, bore, R, *bend) in enumerate((A, B)):
        p, n, d = V(p), V(n).normalized(), V(d)
        d = (d - n * d.dot(n)).normalized()
        f = F(p, d, n.cross(d), n)
        g, rb = w * .36, .0022
        a0 = math.asin(min(g / R, .99))
        x1 = bend[0] - rb if bend else R + neck
        P = [(R * math.cos(a), R * math.sin(a)) for a in np.linspace(a0, 2 * math.pi - a0, 40)]
        P = [q for q in P if q[0] < x1 - .0002] + [(x1, -g), (x1, g)]
        f.pl(f"{name}_lug{k}", P, -eye / 2, eye / 2, holes=[(0, 0, bore)], mat="zinc", asm=asm, bevel=.0001)
        if bend:
            L = [(x1 + rb * math.sin(a), rb * (1 - math.cos(a)), a) for a in np.linspace(0, math.pi / 2, 7)] + [(x1 + rb, rb + neck, math.pi / 2)]
            lib.loft(f"{name}_lug{k}_leg", [[f(x - v * math.sin(a), u, z + v * math.cos(a)) for u, v in ((-g, -eye / 2), (g, -eye / 2), (g, eye / 2), (-g, eye / 2))] for x, z, a in L], mat="zinc", asm=asm, bevel=0)
            q, n, d = f(x1 + rb, 0, rb + neck - .0010), -d, n
        else:
            q = p + d * (x1 - .0010)
        q, u = V(q), n.cross(d)
        lib.loft(f"{name}_crimp{k}", [[tuple(q + d * s + u * a + n * b) for a, b in lib.fillet2d(lib.rect2d(-w / 2 - .0006, w / 2 + .0006, -t / 2 - .0005, t / 2 + .0005), t * .3, 2)] for s in (-.0060, .0040)], mat="zinc", asm=asm, bevel=0)
        ends.append((q, n, d))
    (q0, n0, d0), (q1, n1, d1) = ends
    C = [q0, q0 + d0 * .006] + [V(p) for p, _ in pts] + [q1 + d1 * .006, q1]
    N = [n0, n0] + [V(n).normalized() for _, n in pts] + [n1, n1]
    X = np.array([tuple(p) for p in C])
    H = hermite(X, .003)
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(H, axis=0), axis=1))]
    k = [int(np.argmin(np.linalg.norm(H - x, axis=1))) for x in X]
    k[0], k[-1] = 0, len(H) - 1
    old = None
    for i, j in enumerate(k):               # the same edge of the braid stays on the same side all the way round a loop
        u = V(H[min(j + 1, len(H) - 1)] - H[max(j - 1, 0)]).cross(N[i])
        if old is not None and u.dot(old) < 0:
            N[i], u = -N[i], -u
        old = u
    M = np.stack([np.interp(s, s[k], [n[c] for n in N]) for c in range(3)], 1)
    S = []
    for i, p in enumerate(H):
        e = V(H[min(i + 1, len(H) - 1)] - H[max(i - 1, 0)]).normalized()
        n = V(M[i])
        n = (n - e * n.dot(e)).normalized()
        u = e.cross(n)
        S.append([tuple(V(p) + u * a + n * b) for a, b in lib.fillet2d(lib.rect2d(-w / 2, w / 2, -t / 2, t / 2), t * .4, 2)])
    lib.loft(name + "_braid", S, mat=mat, asm=asm, bevel=0)
    return s[-1]


def tap(name, run, targets, asm, rad=.0011, first=0, lead=.014, k=.0070, mats=None, s0=None, apart=0):
    """Single wires that leave the side of a bundle for their terminals: targets - (point, direction from the terminal to the cable)."""
    r, Q, l = way(run)
    for i, q in enumerate(targets):
        p, d = V(q[0]), V(q[1]).normalized()
        s = s0[i] if s0 else near(run, p + d * k)
        g = 1 if s > l[-1] * .5 else -1
        c, t = at(run, min(max(s - g * lead, .006), l[-1] - .006))
        t = t * g
        u = p + d * k - c
        u = (u - t * u.dot(t)).normalized()
        c = c + t.cross(u) * apart * (-1) ** i          # two wires to one lamp leave side by side
        line(f"{name}_wire{i}", [c - t * .0050 + u * (r - rad) * .5, c + t * .0030 + u * max(r - rad * .4, rad), p + d * min(k, .45 * (p - c).length), p - d * .0012], rad, asm, (mats or COLS)[(first + i) % len(mats or COLS)])


def tip(name, toward):
    b = Blade(name, toward=toward)
    return b.tip, b.ax


def cap(name, p, d, r, L, asm, tail=.0016, mat="rubber"):
    """Rubber cap over a terminal: p - on the shoulder it sits on, d - to the cable. Returns where the cable leaves."""
    p, d = V(p), V(d).normalized()
    lib.lathe(name, [(r - .0012, 0), (r, 0), (r, L * .55), (r * .82, L * .68), (tail + .0010, L * .90), (tail + .0010, L), (tail, L), (tail, L * .92), (r - .0012, L * .60)], origin=tuple(p), axis=tuple(d), seg=28, closed=True, mat=mat, asm=asm)
    return p + d * (L - .0010), d


def pair(name, p0, p1, up, size, a0, a1=None, mat="plastic_white", mat1=None):
    """Mated connector between the ends of two cables: the socket housing on the first, the smaller plug on the second. Returns both cable entries."""
    p0, p1 = V(p0), V(p1)
    m, d = (p0 + p1) / 2, (p1 - p0).normalized()
    w, h, L = size
    A = plug(name + "_socket", m, -d, up, (w, h, L * .54), a0, mat=mat)
    B = plug(name + "_plug", m + d * .0002, d, up, (w * .92, h * .90, L * .46), a1 or a0, mat=mat1 or mat)
    return A, B


def pair_round(name, p0, p1, R, L, a0, a1=None, mat="plastic_black"):
    """Mated round connector with a key rib and a union collar between two cable ends."""
    p0, p1 = V(p0), V(p1)
    m, d = (p0 + p1) / 2, (p1 - p0).normalized()
    a1 = a1 or a0
    lib.lathe(name + "_socket", [(0, 0), (R, 0), (R, L * .22), (R * .90, L * .24), (R * .86, L * .38), (R * .55, L * .50), (0, L * .50)], origin=tuple(m), axis=tuple(-d), seg=36, mat=mat, asm=a0)
    lib.lathe(name + "_plug", [(0, .0002), (R * 1.08, .0002), (R * 1.08, L * .16), (R * .92, L * .18), (R * .88, L * .36), (R * .50, L * .50), (0, L * .50)], origin=tuple(m), axis=tuple(d), seg=36, mat=mat, asm=a1)
    u = d.orthogonal().normalized()
    F(m, d.cross(u), u, d).pl(name + "_key", lib.rect2d(-.0016, .0016, R * .9, R * 1.08 + .0014), .0010, L * .17, mat=mat, asm=a1, bevel=.0002)
    return (m - d * (L * .5 - .001), -d), (m + d * (L * .5 - .001), d)


__all__ = ["V", "F", "WAYS", "USED", "COLS", "at", "near", "way", "part", "bundle", "wrap", "line", "fan", "tap", "tip", "cap", "Blade", "recv", "plugs", "plug", "pair", "pair_round", "gland", "tie", "ribbon", "strap", "crossing", "hermite", "through", "rings", "inset"]
