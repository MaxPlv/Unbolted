"""Листы металла, вырезанные из поверхности кузова (surface.grid).

Sheet - открытая сетка с точными нормалями. Её режут функции f(P) -> знаковое расстояние, метры
(`cut` оставляет f < 0), потом она становится деталью: `solid` даёт толщину и отбортовку кромки.
Нормали берутся от гладкой поверхности, поэтому разрез не портит блик на краске.
Правый борт y > 0, левый (водительский) - зеркало: `mirror`.
"""
import numpy as np


def _norm(v):
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-12)


class Sheet:
    def __init__(self, V, N, F):
        self.V, self.N, self.F = np.asarray(V, float), np.asarray(N, float), F

    @classmethod
    def patch(cls, G, out=None):
        """Лист из любой сетки точек (U, V, 3). out - вектор или точки: в какую сторону наружу."""
        G = np.asarray(G, float)
        du, dv = np.gradient(G, axis=0), np.gradient(G, axis=1)
        N = _norm(np.cross(du, dv))
        U, W = G.shape[:2]
        idx = np.arange(U * W).reshape(U, W)
        F = np.stack([idx[:-1, :-1], idx[1:, :-1], idx[1:, 1:], idx[:-1, 1:]], -1).reshape(-1, 4).tolist()
        s = cls(G.reshape(-1, 3), N.reshape(-1, 3), F)
        if out is not None and np.sum(N * np.asarray(out, float)) < 0:
            s = s.flip()
        return s

    @classmethod
    def from_grid(cls, G, both=False):
        """G: (U, V, 3), первая колонка на оси машины. both=True - обе половины одним листом."""
        if both:
            L = G[:, :0:-1] * [1, -1, 1]
            G = np.concatenate([L, G], 1)
        U, W = G.shape[:2]
        du = np.empty_like(G)
        du[1:-1], du[0], du[-1] = G[2:] - G[:-2], G[1] - G[0], G[-1] - G[-2]
        dv = np.empty_like(G)
        dv[:, 1:-1], dv[:, 0], dv[:, -1] = G[:, 2:] - G[:, :-2], G[:, 1] - G[:, 0], G[:, -1] - G[:, -2]
        if not both:
            dv[:, 0] = [0, 1, 0]
        N = _norm(np.cross(du, dv))
        idx = np.arange(U * W).reshape(U, W)
        F = np.stack([idx[:-1, :-1], idx[1:, :-1], idx[1:, 1:], idx[:-1, 1:]], -1).reshape(-1, 4)
        return cls(G.reshape(-1, 3), N.reshape(-1, 3), F.tolist())

    # ------------------------------------------------------------- разрезы
    def cut(self, f):
        """Оставить часть, где f(P) < 0."""
        V, N = self.V, self.N
        d = f(V)
        d = np.where(np.abs(d) < 2e-5, -2e-5, d)
        ins = d < 0
        out, newV, newN, cache = [], [], [], {}
        base = len(V)

        def mid(a, b):
            k = (a, b) if a < b else (b, a)
            if k not in cache:
                a, b = k
                cache[k] = base + len(newV)
                newV.append((a, b))
            return cache[k]

        for F in self.F:
            s = [ins[i] for i in F]
            if all(s):
                out.append(F)
            elif any(s):
                P = []
                for a, b, sa, sb in zip(F, F[1:] + F[:1], s, s[1:] + s[:1]):
                    if sa:
                        P.append(a)
                    if sa != sb:
                        P.append(mid(a, b))
                if len(P) >= 3:
                    out.append(P)
        if newV:
            ab = np.array(newV)
            A, B, da, db = V[ab[:, 0]], V[ab[:, 1]], d[ab[:, 0]].copy(), d[ab[:, 1]].copy()
            lo, hi = np.zeros(len(ab)), np.ones(len(ab))
            sa = da < 0
            for _ in range(12):                                   # корень f вдоль ребра
                m = (lo + hi) / 2
                dm = f(A + (B - A) * m[:, None]) < 0
                same = dm == sa
                lo, hi = np.where(same, m, lo), np.where(same, hi, m)
            k = ((lo + hi) / 2)[:, None]
            V = np.vstack([V, A + (B - A) * k])
            N = np.vstack([N, _norm(N[ab[:, 0]] * (1 - k) + N[ab[:, 1]] * k)])
        return Sheet(V, N, out).pack()

    def without(self, f):
        return self.cut(lambda P: -f(P))

    def pack(self):
        used = np.unique(np.concatenate([np.asarray(f) for f in self.F])) if self.F else np.zeros(0, int)
        m = np.full(len(self.V), -1)
        m[used] = np.arange(len(used))
        return Sheet(self.V[used], self.N[used], [[int(m[i]) for i in f] for f in self.F])

    def offset(self, d):
        """Сдвиг по нормали: d > 0 - наружу, метры (число или массив по вершинам)."""
        d = np.asarray(d, float)
        return Sheet(self.V + self.N * (d[:, None] if d.ndim else d), self.N, self.F)

    def move(self, fn):
        return Sheet(fn(self.V), self.N, self.F)

    def mirror(self):
        s = np.array([1, -1, 1.0])
        return Sheet(self.V * s, self.N * s, [f[::-1] for f in self.F])

    def dense(self, k):
        """Каждая четырёхугольная ячейка - k x k (точки по ячейке Безье из нормалей углов)."""
        V, N, F = [], [], []
        n = 0
        t = np.linspace(0, 1, k + 1)
        for f in self.F:
            if len(f) == 3:
                f = f + [f[-1]]
            if len(f) != 4:
                c = self.V[f].mean(0)
                V.append(np.vstack([self.V[f], c]))
                N.append(np.vstack([self.N[f], self.N[f].mean(0)]))
                F += [[n + i, n + (i + 1) % len(f), n + len(f)] for i in range(len(f))]
                n += len(f) + 1
                continue
            P, Q = self.V[f], self.N[f]
            u, w = np.meshgrid(t, t, indexing="ij")
            W = np.stack([(1 - u) * (1 - w), u * (1 - w), u * w, (1 - u) * w], -1).reshape(-1, 4)
            X = np.einsum("ij,jk->ik", W, P)
            # Phong tessellation: проекция на касательные плоскости углов
            pr = X[:, None] - np.sum((X[:, None] - P[None]) * Q[None], -1, keepdims=True) * Q[None]
            X = X * .4 + .6 * np.sum(pr * W[..., None], 1)
            V.append(X)
            N.append(_norm(np.einsum("ij,jk->ik", W, Q)))
            i = np.arange((k + 1) ** 2).reshape(k + 1, k + 1) + n
            F += np.stack([i[:-1, :-1], i[1:, :-1], i[1:, 1:], i[:-1, 1:]], -1).reshape(-1, 4).tolist()
            n += (k + 1) ** 2
        V, N = np.vstack(V), np.vstack(N)
        _, a, b = np.unique(np.round(V, 6), axis=0, return_index=True, return_inverse=True)
        b = b.reshape(-1)
        G = []
        for f in F:
            g = [int(b[i]) for i in f]
            g = [x for i, x in enumerate(g) if x != g[i - 1]]
            if len(g) > 2:
                G.append(g)
        return Sheet(V[a], N[a], G)

    def flip(self):
        """Лист, повёрнутый другой стороной (внутренняя панель: нормаль смотрит в салон)."""
        return Sheet(self.V, -self.N, [f[::-1] for f in self.F])

    def renormal(self):
        """Нормали по граням: после вдавливания (`move`)."""
        N = np.zeros_like(self.V)
        for f in self.F:
            P = self.V[f]
            n = np.zeros(3)
            for a, b in zip(P[1:-1], P[2:]):
                n += np.cross(a - P[0], b - P[0])
            for i in f:
                N[i] += n
        return Sheet(self.V, _norm(N), self.F)

    def __add__(self, o):
        n = len(self.V)
        return Sheet(np.vstack([self.V, o.V]), np.vstack([self.N, o.N]), self.F + [[i + n for i in f] for f in o.F])

    # ------------------------------------------------------------- кромка
    def loops(self):
        """Замкнутые контуры границы (индексы вершин), металл слева по ходу обхода граней."""
        cnt = {}
        for f in self.F:
            for a, b in zip(f, f[1:] + f[:1]):
                cnt[(a, b)] = cnt.get((a, b), 0) + 1
        nxt = {}
        for (a, b) in cnt:
            if (b, a) not in cnt:
                nxt.setdefault(a, []).append(b)
        res = []
        while nxt:
            a = next(iter(nxt))
            L = [a]
            while True:
                q = nxt.get(L[-1])
                if not q:
                    break
                b = q.pop()
                if not q:
                    del nxt[L[-1]]
                if b == L[0]:
                    break
                L.append(b)
            if len(L) > 2:
                res.append(L)
        return res

    def weld(self, eps=5e-5):
        """Points of the rim closer than eps become one: where two cuts meet they leave a face of no size, and its edge direction,
        taken from rounding errors, throws the flange out as a spike."""
        m = np.arange(len(self.V))
        for L in self.loops():
            for a, b in zip(L, L[1:] + L[:1]):
                while m[a] != a:
                    a = m[a]
                while m[b] != b:
                    b = m[b]
                if a != b and np.linalg.norm(self.V[a] - self.V[b]) < eps:
                    m[b] = a
        while (m[m] != m).any():
            m = m[m]
        if (m == np.arange(len(m))).all():
            return self
        F = []
        for f in self.F:
            q = [int(m[i]) for i in f]
            q = [u for u, w in zip(q, q[1:] + q[:1]) if u != w]
            if len(set(q)) >= 3 and len(set(q)) == len(q):
                F.append(q)
        return Sheet(self.V, self.N, F).pack()

    def edge_dirs(self, L):
        """Направление «наружу листа» вдоль контура (в касательной плоскости)."""
        P = self.V[L]
        T = _norm(np.roll(P, -1, 0) - np.roll(P, 1, 0))
        return _norm(np.cross(T, self.N[L]))

    def solid(self, name, mat, asm, thick=0.0010, flange=0.012, inner=None, flange_if=None):
        """Деталь: наружный лист, отбортовка вниз на flange, внутренний лист.
        flange_if(P) -> bool: где кромка отбортована (по умолчанию везде)."""
        self = self.weld()
        S = untwist(self.V, self.F, .15 * thick)
        V, N, F, M = [self.V], [self.N], list(S), [0] * len(S)
        n = len(self.V)
        V.append(self.V - self.N * thick)
        N.append(-self.N)
        F += [[i + n for i in f[::-1]] for f in S]
        M += [1 if inner else 0] * len(S)
        k = 2 * n
        for L in self.loops():
            L = np.array(L)
            m = len(L)
            O = self.edge_dirs(L)
            fl = np.asarray(flange(self.V[L]), float) if callable(flange) else np.full(m, flange)
            if flange_if is not None:
                fl = np.where(flange_if(self.V[L]), fl, thick * 1.01)
            fl = np.maximum(fl, thick * 1.01)[:, None]
            a = self.V[L]
            b, O = unfold(a, a - self.N[L] * fl, O, fl[:, 0] > 3 * thick)
            c = b - O * thick
            e = a - self.N[L] * thick - O * thick
            idx = np.arange(m)
            j = np.roll(idx, -1)
            for p, q, nn, mt in ((a, b, O, 0), (b, c, -self.N[L], 0), (c, e, -O, 1 if inner else 0)):
                V += [p, q]
                N += [nn, nn]
                F += [[int(k + u), int(k + m + u), int(k + m + w), int(k + w)] for u, w in zip(idx, j)]
                M += [mt] * m
                k += 2 * m
        return emit(name, np.vstack(V), np.vstack(N), F, [mat] + ([inner] if inner else []), asm, M)

    def obj(self, name, mat, asm):
        """Лист без толщины (наклейка, тонкая плёнка)."""
        return emit(name, self.V, self.N, self.F, [mat], asm)


def unfold(a, b, O, wide):
    """Foot line b of a turned-in edge a. Where a stray normal at a corner makes the foot run backwards the flange would fold through itself and show as a
    black tear: there the offsets are evened out with their neighbours."""
    t, u = np.roll(a, -1, 0) - a, np.roll(b, -1, 0) - b
    bad = (np.sum(t * u, 1) < 0) & wide & (np.linalg.norm(t, axis=1) > 2e-4)
    if not bad.any():
        return b, O
    w = bad | np.roll(bad, 1)
    for k in (1, 2, 3):
        w = w | np.roll(w, 1) | np.roll(w, -1)
    w &= wide
    d = b - a
    ln = np.linalg.norm(d, axis=1)
    for _ in range(40):
        d = np.where(w[:, None], (np.roll(d, 1, 0) + np.roll(d, -1, 0) + d) / 3, d)
    d = np.where(w[:, None], _norm(d) * ln[:, None], d)
    for _ in range(4):
        O = np.where(w[:, None], _norm(np.roll(O, 1, 0) + np.roll(O, -1, 0) + O), O)
    return a + d, O


def untwist(V, F, tol):
    """Twisted quads become two triangles, the same two on both sides of a sheet: otherwise its back can show through its face."""
    out = []
    for f in F:
        if len(f) == 4:
            a, b, c, d = (V[i] for i in f)
            m = np.cross(c - a, d - b)
            if abs(np.dot(a + c - b - d, m)) / 2 > tol * max(float(np.linalg.norm(m)), 1e-12):
                out += [[f[0], f[1], f[2]], [f[0], f[2], f[3]]] if np.linalg.norm(c - a) < np.linalg.norm(d - b) else [[f[0], f[1], f[3]], [f[1], f[2], f[3]]]
                continue
        out.append(f)
    return out


def emit(name, V, N, F, mats_, asm, M=None):
    import bpy
    from carkit import lib, mats
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(p) for p in V], [], F)
    for m in mats_:
        me.materials.append(mats.get(m))
    if M is not None and any(M):
        me.polygons.foreach_set("material_index", M)
    me.validate(clean_customdata=False)
    me.shade_smooth()
    if len(me.vertices) == len(N):
        me.normals_split_custom_set_from_vertices([tuple(p) for p in N])
    ob = bpy.data.objects.new(name, me)
    lib.get_col(lib.COLLECTION).objects.link(ob)
    if asm is not None:
        asm.add(ob)
    return ob


# ---------------------------------------------------------------------- контуры
AX = {"XZ": (0, 2), "XY": (0, 1), "YZ": (1, 2)}


def resample(P, step, closed=True, *more):
    """Ломаная через равный шаг; more - величины по вершинам, пересчитать вместе с ней."""
    P = np.asarray(P, float)
    R = np.vstack([P, P[:1]]) if closed else P
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(R, axis=0), axis=1))])
    n = max(int(round(s[-1] / step)), 4)
    q = np.linspace(0, s[-1], n, endpoint=False) if closed else np.linspace(0, s[-1], n + 1)
    res = []
    for A in (P,) + more:
        A = np.vstack([A, A[:1]]) if closed else A
        res.append(np.stack([np.interp(q, s, A[:, k]) for k in range(A.shape[1])], 1))
    return res if more else res[0]


def _avg(A, n, closed):
    for _ in range(n):
        if closed:
            A = (np.roll(A, 1, 0) + 2 * A + np.roll(A, -1, 0)) / 4
        else:
            A = np.vstack([A[:1], (A[:-2] + 2 * A[1:-1] + A[2:]) / 4, A[-1:]])
    return A


def edge_line(sheet, f=None, step=0.008, pick=None):
    """Край проёма на поверхности: точки P, нормали N, направления O «в проём» (от металла).
    sheet - металл с уже вырезанным проёмом (или f - вырезать здесь). pick(P) -> число: какой из
    контуров взять (наибольшее)."""
    s = sheet.without(f) if f is not None else sheet
    best, val = None, None
    for L in s.loops():
        w = pick(s.V[L]) if pick else len(L)
        if val is None or w > val:
            best, val = L, w
    P, N, O = resample(s.V[best], step, True, s.N[best], s.edge_dirs(best))
    N = _norm(_avg(N, 2, True))
    O = _avg(O, 1, True)
    O = _norm(O - N * np.sum(O * N, 1, keepdims=True))
    return P, N, O


def bead(name, line, prof, mat, asm, closed=True, smooth=45, pick=None):
    """Профиль вдоль линии: prof - замкнутый контур (o, n) в метрах: o - по O (в проём), n - наружу."""
    from carkit import lib
    P, N, O = line
    if pick is not None:                      # часть линии: самый длинный кусок, где pick(P) верно
        m = pick(P)
        if not m.all():
            k = np.flatnonzero(m & ~np.roll(m, 1))
            runs = []
            for a in k:
                b = a
                while m[b % len(m)] and b - a < len(m):
                    b += 1
                runs.append((b - a, a, b))
            _, a, b = max(runs)
            i = np.arange(a, b) % len(m)
            P, N, O, closed = P[i], N[i], O[i], False
    F = prof if callable(prof) else lambda p, n, o: prof                    # контур может меняться вдоль линии
    S = [[tuple(p + o * u + n * w) for u, w in F(p, n, o)] for p, n, o in zip(P, N, O)]
    if closed:
        return strip(name, S, mat, asm, smooth)
    return lib.loft(name, S, mat=mat, asm=asm, smooth=smooth)


def strip(name, S, mat, asm, smooth=45):
    """Closed ring of sections S (each the same number of 3D points)."""
    import bmesh
    from carkit import lib
    bm = bmesh.new()
    R = [[bm.verts.new(q) for q in s] for s in S]
    k = len(S[0])
    for A, B in zip(R, R[1:] + R[:1]):
        for j in range(k):
            bm.faces.new((A[j], A[(j + 1) % k], B[(j + 1) % k], B[j]))
    return lib.obj_from_bm(name, bm, mat=mat, asm=asm, smooth=smooth)


def oval(a, b, n=12, o=0.0, h=0.0):
    """Профиль-овал: полуоси a (по O), b (по N), центр (o, h)."""
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return [(o + a * np.cos(k), h + b * np.sin(k)) for k in t]


def rect(o0, o1, n0, n1, r=0.0):
    p = [(o0, n0), (o1, n0), (o1, n1), (o0, n1)]
    return [tuple(q) for q in round_poly(p, r, 4)] if r else p


def round_poly(pts, r=0.0, n=8):
    """Замкнутый контур со скруглёнными углами. Точка (x, y) или (x, y, r)."""
    P = [np.array(p[:2], float) for p in pts]
    R = [p[2] if len(p) > 2 else r for p in pts]
    out = []
    for i, p in enumerate(P):
        a, b = P[i - 1] - p, P[(i + 1) % len(P)] - p
        la, lb = np.linalg.norm(a), np.linalg.norm(b)
        a, b = a / la, b / lb
        ang = np.arccos(np.clip(a @ b, -1, 1))
        if R[i] <= 0 or ang > np.pi - .02:
            out.append(p)
            continue
        t = min(R[i] / np.tan(ang / 2), la * .49, lb * .49)
        rr = t * np.tan(ang / 2)
        c = p + _norm(a + b) * rr / np.sin(ang / 2)
        u, w = p + a * t - c, p + b * t - c
        th = np.arccos(np.clip(u @ w / rr ** 2, -1, 1))
        for k in np.linspace(0, 1, n):
            out.append(c + (u * np.sin((1 - k) * th) + w * np.sin(k * th)) / max(np.sin(th), 1e-9))
    return np.array(out)


def poly_sdf(p, Q):
    """Знаковое расстояние до замкнутого контура Q: < 0 внутри."""
    from .surface import in_poly
    best = np.full(len(p), 1e9)
    lo, hi = Q.min(0) - .15, Q.max(0) + .15
    near = np.all((p > lo) & (p < hi), 1)
    q = p[near]
    b = np.full(len(q), 1e9)
    for s, e in zip(Q, np.roll(Q, -1, 0)):
        d = e - s
        L2 = max(d @ d, 1e-18)
        w = q - s
        k = np.clip((w[:, 0] * d[0] + w[:, 1] * d[1]) / L2, 0, 1)
        b = np.minimum(b, np.hypot(w[:, 0] - k * d[0], w[:, 1] - k * d[1]))
    best[near] = np.where(in_poly(q, Q), -b, b)
    return best


def region(pts, plane="XZ", r=0.0, grow=0.0, where=None, sym=False):
    """Функция-область: внутри контура (проекция на plane) < 0. grow > 0 расширяет.
    where(P) - дополнительное условие (bool), sym - по |y|."""
    Q = round_poly(pts, r) if not isinstance(pts, np.ndarray) or r else pts
    ax = AX[plane]

    def f(P):
        q = P[:, ax].copy()
        if sym and 1 in ax:
            q[:, ax.index(1)] = np.abs(q[:, ax.index(1)])
        d = poly_sdf(q, Q) - grow
        return d if where is None else np.where(where(P), d, np.maximum(d, .02))
    f.Q = Q
    return f


def union(*fs):
    return lambda P: np.min([f(P) for f in fs], 0)


def inter(*fs):
    return lambda P: np.max([f(P) for f in fs], 0)


def minus(f, *gs):
    return lambda P: np.max([f(P)] + [-g(P) for g in gs], 0)


def grow(f, d):
    return lambda P: f(P) - d


def half(axis, v, keep=1):
    """keep=1: оставить координату больше v."""
    return lambda P: (v - P[:, axis]) * keep


def score(sh, f, only=None):
    """The same sheet with an extra line of points along f = 0 (f in metres). only: numbers of the cells to divide; the others get the points on their edges."""
    d = f(sh.V)
    d = np.where(np.abs(d) < 2e-5, 0.0, d)
    V, N, cache = [sh.V], [sh.N], {}
    n = len(sh.V)
    cells = range(len(sh.F)) if only is None else only
    for k in cells:
        g = sh.F[k]
        if d[g].min() < 0 < d[g].max():
            for a, b in zip(g, g[1:] + g[:1]):
                e = (min(a, b), max(a, b))
                if d[a] * d[b] < 0 and e not in cache:
                    t = d[e[0]] / (d[e[0]] - d[e[1]])
                    cache[e] = n + len(cache)
                    V.append((sh.V[e[0]] + (sh.V[e[1]] - sh.V[e[0]]) * t)[None])
                    N.append(_norm((sh.N[e[0]] * (1 - t) + sh.N[e[1]] * t)[None]))
    div = set(cells)
    F = []
    for k, g in enumerate(sh.F):
        q = []
        for a, b in zip(g, g[1:] + g[:1]):
            q.append(a)
            m = cache.get((min(a, b), max(a, b)))
            if m is not None:
                q.append(m)
        on = [i for i, p in enumerate(q) if p >= n or d[p] == 0]
        if k in div and len(on) == 2 and d[g].min() < 0 < d[g].max():
            i, j = on
            F += [q[i:j + 1], q[j:] + q[:i + 1]]
        else:
            F.append(q)
    return Sheet(np.vstack(V), np.vstack(N), F)


def punch(sh, holes, plane="XZ", where=None):
    """Small holes in a sheet whose cells are as large as the holes: the cells round each one are taken out and rebuilt as a ring of triangles.

    holes: (x, z, diameter) or a closed outline [(x, z), ...] that is star-shaped round its centre."""
    ax = AX[plane]
    O = []
    for h in holes:
        if np.ndim(h[0]) == 0:
            t = np.linspace(0, 2 * np.pi, 33)[:-1]
            O.append(np.array([h[0], h[1]]) + np.column_stack([np.cos(t), np.sin(t)]) * h[2] / 2)
        else:
            O.append(np.array(h, float))
    C = [q.mean(0) for q in O]
    lim = where or (lambda P: np.ones(len(P), bool))
    # a line of points half way between neighbours keeps their rings apart
    for a in range(len(O)):
        for b in range(a):
            d, m = C[a] - C[b], (O[a][np.argmin(np.hypot(*(O[a] - C[b]).T))] + O[b][np.argmin(np.hypot(*(O[b] - C[a]).T))]) / 2
            if np.hypot(*d) < .050:
                near = lim(sh.V) & (np.hypot(sh.V[:, ax[0]] - m[0], sh.V[:, ax[1]] - m[1]) < .060)
                k = [f for f, g in enumerate(sh.F) if near[g].all()]
                sh = score(sh, lambda P, d=d / np.hypot(*d), m=m: (P[:, list(ax)] - m) @ d, k)
    for q, c in zip(O, C):
        U = sh.V[:, list(ax)]
        ok = lim(sh.V)
        rad = np.hypot(*(q - c).T).max()
        hit = [f for f, g in enumerate(sh.F) if ok[g].all() and np.hypot(*(U[g].mean(0) - c)) < rad + .06 and _touch(U[g], q)]
        if not hit:
            print("punch: nothing at", c.round(4))
            continue
        side = {}
        for f in [f for f, g in enumerate(sh.F) if np.hypot(*(U[g].mean(0) - c)) < rad + .10 and ok[g].all()]:
            g = sh.F[f]
            for a, b in zip(g, g[1:] + g[:1]):
                side[a, b] = f
        for _ in range(12):
            edges = {(a, b) for f in hit for a, b in zip(sh.F[f], sh.F[f][1:] + sh.F[f][:1])}
            nxt = {a: b for a, b in edges if (b, a) not in edges}
            loop = [next(iter(nxt))]
            while nxt[loop[-1]] != loop[0] and len(loop) <= len(nxt):
                loop.append(nxt[loop[-1]])
            L = U[loop]
            ang = np.unwrap(np.arctan2(L[:, 1] - c[1], L[:, 0] - c[0]))
            turn = np.sign(ang[-1] - ang[0])
            st = np.diff(np.append(ang, ang[0] + turn * 2 * np.pi)) * turn
            # where the border folds back the next cell goes too
            more = {side.get((loop[(k + 1) % len(loop)], loop[k])) for k in np.where(st < 1e-3)[0]} - {None} - set(hit)
            if not more:
                break
            hit += list(more)
        if len(loop) != len(nxt) or st.min() < -1e-6:
            print("punch: the ring at", c.round(4), "is not clean", len(loop), len(nxt), st.min().round(4))
        if np.sign(_area(q)) != turn:
            q = q[::-1]
        # height and normal of the outline from the cells that were taken out
        n0 = len(sh.V)
        v, n = np.array([_on(sh, [sh.F[f] for f in hit], U, p) for p in q]).transpose(1, 0, 2)
        qa = np.arctan2(q[:, 1] - c[1], q[:, 0] - c[0])
        k0 = int(np.argmin(np.abs((qa - ang[0] + np.pi) % (2 * np.pi) - np.pi)))
        qi = np.roll(np.arange(len(q)), -k0)
        qa = ((np.unwrap(qa[qi]) - ang[0]) * turn + np.pi) % (2 * np.pi) - np.pi if len(q) == 1 else (np.unwrap(qa[qi]) - qa[qi][0]) * turn + ((qa[qi][0] - ang[0] + np.pi) % (2 * np.pi) - np.pi) * turn
        la = (ang - ang[0]) * turn
        la, qa = np.append(la, 2 * np.pi), np.append(qa, qa[0] + 2 * np.pi)
        a = b = 0
        T_ = []
        while a < len(loop) or b < len(q):
            i0, k = loop[a % len(loop)], n0 + int(qi[b % len(q)])
            if b >= len(q) or (a < len(loop) and la[a + 1] + la[a] <= qa[b + 1] + qa[b]):
                T_.append([i0, loop[(a + 1) % len(loop)], k])
                a += 1
            else:
                T_.append([i0, n0 + int(qi[(b + 1) % len(q)]), k])
                b += 1
        gone = set(hit)
        sh = Sheet(np.vstack([sh.V, v]), np.vstack([sh.N, _norm(n)]), [g for f, g in enumerate(sh.F) if f not in gone] + T_).pack()
    return sh


def _area(q):
    return .5 * float(np.sum(q[:, 0] * np.roll(q[:, 1], -1) - np.roll(q[:, 0], -1) * q[:, 1]))


def _touch(g, q):
    """Do a convex cell and an outline meet? (separating axis over the cell's edges, then the points of one in the other)"""
    if _area(g) < 0:
        g = g[::-1]
    e = np.roll(g, -1, 0) - g
    s = e[:, None, 0] * (q[None, :, 1] - g[:, None, 1]) - e[:, None, 1] * (q[None, :, 0] - g[:, None, 0])
    if (s >= 0).all(0).any():
        return True
    if (s.max(1) < 0).any():
        return False
    c = q.mean(0)
    for a, b in zip(g, np.roll(g, -1, 0)):                       # an edge that runs through the outline
        t = np.linspace(0, 1, 60)[:, None]
        if (poly_sdf(a + (b - a) * t, q) < 2e-4).any():
            return True
    return bool((poly_sdf(c[None], g) < 0).any())


def _on(sh, faces, U, p):
    """Point and normal over p: linear in the triangle of the cells that holds it."""
    best = None
    for g in faces:
        for k in range(1, len(g) - 1):
            t = [g[0], g[k], g[k + 1]]
            M = np.array([U[t[1]] - U[t[0]], U[t[2]] - U[t[0]]]).T
            if abs(np.linalg.det(M)) < 1e-14:
                continue
            w = np.linalg.solve(M, p - U[t[0]])
            w = np.array([1 - w.sum(), *w])
            if best is None or w.min() > best[0]:
                best = (w.min(), w, t)
    w, t = best[1], best[2]
    return w @ sh.V[t], w @ sh.N[t]


def curved(pts, k=5):
    """The same outline with the measured points joined by a curve instead of straight lines. Corners with a radius stay as they are."""
    n = len(pts)
    p = [np.array(q[:2], float) for q in pts]
    r = [q[2] if len(q) > 2 else 0.0 for q in pts]
    out = []
    for i in range(n):
        j = (i + 1) % n
        out.append(tuple(pts[i]))
        if max(r[i], r[j]) > .02:
            continue
        a = p[i] if r[i] else p[i - 1]
        b = p[j] if r[j] else p[(j + 1) % n]
        for t in np.linspace(0, 1, k + 1)[1:-1]:
            out.append(tuple(.5 * (2 * p[i] + (p[j] - a) * t + (2 * a - 5 * p[i] + 4 * p[j] - b) * t * t + (3 * p[i] - a - 3 * p[j] + b) * t ** 3)))
    return out
