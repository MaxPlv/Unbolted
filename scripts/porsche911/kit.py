"""Помощники для ходовой части: литьё со скруглёнными переходами, крепёж, шланги, резиновые чехлы.

Всё строится в мировых координатах. s = -1 левый борт, +1 правый; Y3(p, s) отражает точку.
"""
import math
import random

import bmesh
import bpy
import numpy as np
from mathutils import Vector, Matrix
from mathutils.bvhtree import BVHTree
from carkit import lib, mats
from . import plates  # noqa: F401  checked filling of flat outlines


def Y3(p, s):
    return (p[0], p[1] * s, p[2])


def V(p):
    return Vector(p)


def along(p, d, t):
    """Точка p + t * направление d."""
    d = Vector(d).normalized()
    return tuple(Vector(p) + d * t)


def basis(axis, up=(0, 0, 1)):
    """Тройка (u, v, w): w - ось, v ближе всего к up."""
    w = Vector(axis).normalized()
    v = Vector(up)
    v = v - w * v.dot(w)
    if v.length < 1e-4:
        v = Vector((1, 0, 0)) - w * w.x
    v.normalize()
    return v.cross(w), v, w


def rounded(a, b, n=4.0, k=28):
    """Суперэллипс с полуосями a, b: n = 2 - овал, 5 - почти прямоугольник."""
    out = []
    for i in range(k):
        t = 2 * math.pi * i / k
        c, q = math.cos(t), math.sin(t)
        out.append((a * math.copysign(abs(c) ** (2 / n), c), b * math.copysign(abs(q) ** (2 / n), q)))
    return out


def spine(name, st, n=4.0, k=28, up=(0, 0, 1), smooth_pts=6, **kw):
    """Тело вдоль линии. st: [(точка, полуширина, полувысота), ...]; высота - вдоль up, сечения сглажены сплайном."""
    P = np.array([list(p) + [a, b] for p, a, b in st], float)
    if smooth_pts and len(P) > 2:
        out = []
        for i in range(len(P) - 1):
            p0, p1, p2, p3 = P[max(i - 1, 0)], P[i], P[i + 1], P[min(i + 2, len(P) - 1)]
            for t in np.linspace(0, 1, smooth_pts, endpoint=False):
                out.append(.5 * (2 * p1 + (p2 - p0) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t + (3 * p1 - p0 - 3 * p2 + p3) * t ** 3))
        out.append(P[-1])
        P = np.array(out)
    secs = []
    for i in range(len(P)):
        d = P[min(i + 1, len(P) - 1), :3] - P[max(i - 1, 0), :3]
        u, v, _ = basis(d, up)
        c = Vector(P[i, :3])
        secs.append([tuple(c + u * x + v * y) for x, y in rounded(P[i, 3], P[i, 4], n, k)])
    return lib.loft(name, secs, **kw)


def plate(name, pts, origin, normal, up, t, r=0.0, holes=(), nseg=5, **kw):
    """Пластина толщиной t: контур pts в осях (u, v) плоскости с нормалью normal, v вдоль up; толщина - от origin по нормали."""
    u, v, w = basis(normal, up)
    p2 = lib.fillet2d(pts, r, nseg) if r > 0 else [q[:2] for q in pts]
    hs = [lib.circle2d(h[0], h[1], h[2], h[3] if len(h) > 3 else 20) if not isinstance(h[0], (tuple, list)) else h for h in holes]
    kw.setdefault("bevel", .0006)
    ob = lib.prism(name, p2, "XY", 0, t, holes=hs, **kw)
    M = Matrix((u, v, w)).transposed().to_4x4()
    M.translation = Vector(origin)
    ob.data.transform(M)
    if M.determinant() < 0:
        ob.data.flip_normals()
    return ob


def volume(ob):
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    v = abs(bm.calc_volume(signed=True))
    bm.free()
    return v


def _inside(bv, p):
    """Point inside a closed mesh: parity of crossings along three directions."""
    n = 0
    for d in (Vector((.577, .312, .755)), Vector((-.41, .83, .38)), Vector((.21, -.52, -.83))):
        q, c = p.copy(), 0
        for _ in range(64):
            h = bv.ray_cast(q, d)
            if h[0] is None:
                break
            c += 1
            q = h[0] + d * 1e-6
        n += c % 2
    return n >= 2


def _samples(me, n=36):
    """A few points well inside a cutter."""
    bv = BVHTree.FromPolygons([v.co for v in me.vertices], [tuple(f.vertices) for f in me.polygons])
    lo = [min(v.co[i] for v in me.vertices) for i in range(3)]
    hi = [max(v.co[i] for v in me.vertices) for i in range(3)]
    rnd, out = random.Random(7), []
    for _ in range(n * 6):
        p = Vector(tuple(rnd.uniform(lo[i], hi[i]) for i in range(3)))
        if _inside(bv, p) and bv.find_nearest(p)[3] > .0004:
            out.append(p)
        if len(out) >= n:
            break
    return out


def safe_cut(ob, cut, first="EXACT", keep=.2):
    """boolean_cut that notices a lost body or a piece left standing: both solvers sometimes fail without a word.

    keep: least share of the volume that has to stay (thin-walled housings: less than the usual fifth)."""
    v0, room, me0 = volume(ob), sum(volume(c) for c in cut), ob.data.copy()
    spare = [(c.name, c.data.copy()) for c in cut]
    pts = [(nm, _samples(me)) for nm, me in spare]

    def bad():
        v = volume(ob)
        if v < v0 - room * 1.02 - 1e-9 or v < keep * v0 or v > v0 * 1.0005:
            return "volume"
        bv = BVHTree.FromPolygons([w.co for w in ob.data.vertices], [tuple(f.vertices) for f in ob.data.polygons])
        for nm, P in pts:
            k = sum(_inside(bv, p) for p in P)
            if k > max(1, len(P) * .06):
                return nm
        return ""

    lib.boolean_cut(ob, cut, solver=first)
    why = bad()
    if why:
        ob.data = me0
        again = []
        for nm, me in spare:
            c = bpy.data.objects.new(nm, me)
            bpy.context.scene.collection.objects.link(c)
            again.append(c)
        lib.boolean_cut(ob, again, solver="EXACT" if first == "MANIFOLD" else "MANIFOLD")
        w2 = bad()
        if w2:
            raise RuntimeError(f"{ob.name}: the cut failed with both solvers ({why}; {w2})")
        print("[cut] second solver used for", ob.name, why)


def cut_each(ob, cut):
    """safe_cut one tool at a time: with overlapping tools the sum of their volumes hides a lost piece of the body."""
    for c in list(cut):
        safe_cut(ob, [c])
    return ob


def cast(name, obs, asm, mat, voxel=.0025, it=6, cut=(), fac=.5, bevel=0.0):
    """Отливка: части сливаются в одно тело, стыки получают литейные радиусы, потом режутся обработанные места (cut)."""
    ob = lib.join(name, obs) if len(obs) > 1 else obs[0]
    ob.modifiers.clear()
    me = ob.data
    m = ob.modifiers.new("R", "REMESH")
    m.mode, m.voxel_size, m.use_smooth_shade = "VOXEL", voxel, True
    if it:
        q = ob.modifiers.new("S", "SMOOTH")
        q.factor, q.iterations = fac, it
    dg = bpy.context.evaluated_depsgraph_get()
    dg.update()
    new = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    ob.modifiers.clear()
    ob.data = new
    bpy.data.meshes.remove(me)
    new.name = ob.name = name
    new.materials.clear()
    new.materials.append(mats.get(mat))
    new.polygons.foreach_set("material_index", [0] * len(new.polygons))
    if cut:
        safe_cut(ob, list(cut), "MANIFOLD")
    new = ob.data
    if "custom_normal" in new.attributes:                   # left by the cutting tools; with them the edges of the cuts are not marked sharp
        new.attributes.remove(new.attributes["custom_normal"])
    new.shade_smooth()
    new.set_sharp_from_angle(angle=math.radians(35))
    for a in lib.ASSEMBLIES:
        if ob in a.parts:
            a.parts.remove(ob)
    asm.add(ob)
    return ob


def paint(ob, mat, pred):
    """Второй материал на гранях, где pred(центр) верно (обработанные торцы отливки)."""
    lib.set_mat_faces(ob, mat, pred)
    return ob


# ------------------------------------------------------------------------------------------------ крепёж
def bolt(name, p, d, af, asm, mat="zinc", h=.0053, washer=0.0, shank=0.0, L=0.0, wt=.0016):
    """Болт с шестигранной головкой: p - опорная точка, d - наружу; шайба радиусом washer, стержень shank x L внутрь."""
    p, d = Vector(p), Vector(d).normalized()
    if L:
        lib.cyl(name + "_shank", p - d * L, p + d * .0005, shank, seg=16, mat=mat, asm=asm)
    if washer:
        lib.cyl(name + "_washer", p, p + d * wt, washer, seg=24, edge=.0003, mat=mat, asm=asm)
        p = p + d * wt
    lib.lathe(name, [(0, h), (af * .46, h), (af / math.sqrt(3), h * .84), (af / math.sqrt(3), 0), (0, 0)], origin=p, axis=d, seg=6, mat=mat, asm=asm,
              smooth=25)


def nut(name, p, d, af, asm, mat="zinc", h=.008, bore=.005, washer=0.0, stud=0.0, wt=.0016, nyloc=False):
    """Гайка; stud - выступ конца болта над ней."""
    p, d = Vector(p), Vector(d).normalized()
    if washer:
        lib.cyl(name + "_washer", p, p + d * wt, washer, seg=24, edge=.0003, mat=mat, asm=asm)
        p = p + d * wt
    R = af / math.sqrt(3)
    lib.lathe(name, [(bore, 0), (R * .94, 0), (R, h * .10), (R, h * .88), (R * .92, h), (bore, h)], origin=p, axis=d, seg=6, closed=True, mat=mat,
              asm=asm, smooth=25)
    if nyloc:
        lib.lathe(name + "_collar", [(bore, h), (af * .44, h), (af * .42, h + .0022), (bore, h + .0022)], origin=p, axis=d, seg=24, closed=True, mat=mat,
                  asm=asm)
    if stud:
        thread(name + "_stud", p + d * h * .3, p + d * (h + stud), bore, asm, mat)


def thread(name, p0, p1, r, asm, mat="zinc", pitch=.0015, seg=18):
    """Резьбовой конец: кольцевые витки, без настоящего винта (с такого расстояния неотличимо)."""
    p0, p1 = Vector(p0), Vector(p1)
    L = (p1 - p0).length
    n = max(int(L / pitch), 2)
    prof = [(0, 0)]
    for i in range(n):
        prof += [(r * .90, L * i / n), (r, L * (i + .5) / n)]
    prof += [(r * .86, L), (0, L)]
    lib.lathe(name, prof, origin=p0, axis=p1 - p0, seg=seg, mat=mat, asm=asm, smooth=70)


def allen(name, p, d, r, asm, mat="zinc", h=None, washer=0.0, L=0.0):
    """Винт с внутренним шестигранником: головка радиусом r, шестигранник выбран."""
    p, d = Vector(p), Vector(d).normalized()
    h = h or r * 1.25
    if L:
        lib.cyl(name + "_shank", p - d * L, p, r * .62, seg=16, mat=mat, asm=asm)
    if washer:
        lib.cyl(name + "_washer", p, p + d * .0018, washer, seg=24, edge=.0003, mat=mat, asm=asm)
        p = p + d * .0018
    seg = 24
    lib.lathe(name, [(0, 0), (r, 0), (r, h * .92), (r * .92, h), (r * .60, h), (r * .56, h * .45), (0, h * .45)], origin=p, axis=d, seg=seg, mat=mat,
              asm=asm, smooth=30)


def castle(name, p, d, af, asm, mat="zinc", h=.014, bore=.008, slots=6, stud=.004):
    """Корончатая гайка со шплинтом."""
    p, d = Vector(p), Vector(d).normalized()
    nut(name, p, d, af, asm, mat=mat, h=h * .62, bore=bore)
    u, v, w = basis(d)
    ro, q = af * .47, p + d * h * .62
    for k in range(slots):
        a0 = 2 * math.pi * k / slots + .22
        a1 = a0 + 2 * math.pi / slots - .44
        sec = [(ro * math.cos(a0 + (a1 - a0) * i / 4), ro * math.sin(a0 + (a1 - a0) * i / 4)) for i in range(5)]
        sec += [(bore * 1.02 * math.cos(a1 + (a0 - a1) * i / 4), bore * 1.02 * math.sin(a1 + (a0 - a1) * i / 4)) for i in range(5)]
        lib.loft(f"{name}_c{k}", [[tuple(q + u * x + v * y + w * z) for x, y in sec] for z in (0, h * .38)], mat=mat, asm=asm)
    if stud:                                                        # 0: the axle carries its own thread
        thread(name + "_stud", p + d * h * .2, p + d * (h + stud), bore, asm, mat)
    cotter(name + "_cotter", tuple(q + w * h * .20), tuple(u), tuple(w), ro, asm)


def cotter(name, c, axis, out, r, asm, wire=.0013):
    """Шплинт сквозь c вдоль axis: петля с одной стороны, отогнутые концы с другой."""
    c, a, o = Vector(c), Vector(axis).normalized(), Vector(out).normalized()
    b = a.cross(o)
    loop = [c + a * (r + .001), c + a * (r + .003) + b * .0024, c + a * (r + .0065) + b * .0020, c + a * (r + .0078), c + a * (r + .0065) - b * .0020,
            c + a * (r + .003) - b * .0024, c + a * (r + .001)]
    lib.tube(name + "_eye", loop, wire * .8, seg=8, fillet=.0015, mat="zinc", asm=asm)
    lib.tube(name, [c + a * (r + .001), c - a * (r + .0012), c - a * (r + .0022) + o * .008], wire * .8, seg=8, fillet=.0012, mat="zinc", asm=asm)
    lib.tube(name + "_leg", [c + a * (r * .2), c - a * (r + .0012), c - a * (r + .0022) - o * .006], wire * .8, seg=8, fillet=.0012, mat="zinc", asm=asm)


def bellows(name, p0, p1, r0, r1, n, asm, mat="rubber", depth=.18, wall=.0018, seg=48, ends=(.008, .008)):
    """Гофрированный чехол от p0 (радиус r0) до p1 (r1), n складок; внутри пустой."""
    p0, p1 = Vector(p0), Vector(p1)
    L = (p1 - p0).length
    out = [(r0 * (1 - depth), 0), (r0 * (1 - depth), ends[0])]
    for i in range(n):
        t0 = ends[0] + (L - ends[0] - ends[1]) * i / n
        dt = (L - ends[0] - ends[1]) / n
        for f, hi in ((.18, 0), (.42, 1), (.58, 1), (.82, 0)):
            z = t0 + dt * f
            r = r0 + (r1 - r0) * z / L
            out.append((r if hi else r * (1 - depth), z))
    out += [(r1 * (1 - depth), L - ends[1]), (r1 * (1 - depth), L)]
    inn = [(max(r - wall, .001), z) for r, z in reversed(out)]
    lib.lathe(name, out + inn, origin=p0, axis=p1 - p0, seg=seg, closed=True, mat=mat, asm=asm, smooth=70)


def clip_ring(name, c, axis, r, asm, mat="zinc", w=.0011):
    """Пружинное кольцо вокруг чехла."""
    lib.lathe(name, [(r + w * math.cos(a), w * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 8, endpoint=False)], origin=c, axis=axis, seg=40,
              closed=True, mat=mat, asm=asm, smooth=80)


def smooth_path(P, k=8):
    """Плавная линия через точки (Катмулл - Ром)."""
    P = [np.array(p, float) for p in P]
    out = []
    for i in range(len(P) - 1):
        p0, p1, p2, p3 = P[max(i - 1, 0)], P[i], P[i + 1], P[min(i + 2, len(P) - 1)]
        for t in np.linspace(0, 1, k, endpoint=False):
            out.append(tuple(.5 * (2 * p1 + (p2 - p0) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t + (3 * p1 - p0 - 3 * p2 + p3) * t ** 3)))
    out.append(tuple(P[-1]))
    return out


def tag(ob, asm):
    asm.add(ob)
    return ob


def pl(name, pts, O, ex, ey, t0, t1, holes=(), r=0.0, nseg=5, n=None, **kw):
    """Пластина в местных осях: контур pts и отверстия (u, v, радиус) в плоскости (ex, ey) от точки O, толщина от t0 до t1 по нормали."""
    ex, ey = Vector(ex).normalized(), Vector(ey).normalized()
    n = Vector(n).normalized() if n is not None else ex.cross(ey)
    p2 = lib.fillet2d(pts, r, nseg) if r > 0 else [q[:2] for q in pts]
    hs = [h if isinstance(h[0], (tuple, list)) else lib.circle2d(h[0], h[1], h[2], 20) for h in holes]
    kw.setdefault("bevel", .0006)
    ob = lib.prism(name, p2, "XY", t0, t1, holes=hs, **kw)
    M = Matrix((ex, ey, n)).transposed().to_4x4()
    M.translation = Vector(O)
    ob.data.transform(M)
    if M.determinant() < 0:
        ob.data.flip_normals()
    return ob


def splined(name, p0, p1, r, n, asm, mat="steel_dark", depth=.0011):
    """Шлицевой конец торсиона."""
    u, v, w = basis(Vector(p1) - Vector(p0))
    sec = []
    for k in range(n * 4):
        a = 2 * math.pi * k / (n * 4)
        q = r if k % 4 in (0, 1) else r - depth
        sec.append(u * q * math.cos(a) + v * q * math.sin(a))
    lib.loft(name, [[tuple(Vector(p) + c * f) for c in sec] for p, f in ((p0, .94), (tuple(Vector(p0) + w * .0015), 1), (tuple(Vector(p1) - w * .0015), 1), (p1, .94))],
             mat=mat, asm=asm, smooth=25)


def bearing(name, c, axis, ri, ro, w, asm, taper=.18, n=16):
    """Конический роликоподшипник: наружное и внутреннее кольца, ролики."""
    c, a = Vector(c), Vector(axis).normalized()
    m0, m1 = ri + (ro - ri) * .34, ri + (ro - ri) * .70
    k = (ro - ri) * taper
    lib.lathe(name + "_cup", [(m1 - k, 0), (ro - .0008, 0), (ro, .0008), (ro, w * .94), (ro - .0008, w), (m1 + k, w)], origin=c, axis=a, seg=48, closed=True,
              mat="steel_brushed", asm=asm)
    lib.lathe(name + "_cone", [(ri, 0), (m0 - k, 0), (m0 + k * .6, w * .92), (m0 + k * .6, w), (ri, w)], origin=c, axis=a, seg=48, closed=True, mat="steel_brushed",
              asm=asm)
    u, v, _ = basis(a)
    rr = (m1 - m0) * .47
    for i in range(n):
        q = 2 * math.pi * i / n
        d = u * math.cos(q) + v * math.sin(q)
        rm = (m0 + m1) / 2
        lib.cyl(f"{name}_roller{i}", tuple(c + d * (rm - k * .85) + a * w * .08), tuple(c + d * (rm + k * .85) + a * w * .90), rr, seg=10, mat="steel_brushed", asm=asm)


def untangle(paths, radii, fix=(), gap=.0004, it=160, step=.0035, hold=.012):
    """Pull hoses and leads apart until none runs through another or through the meshes named in `fix`.

    paths are smoothed centre lines; the ends (length `hold`) stay where they are. Returns the new centre lines."""
    from mathutils.bvhtree import BVHTree
    P, W = [], []
    for p in paths:
        p = np.array([tuple(q) for q in p], float)
        s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])
        n = max(8, int(round(s[-1] / step)) + 1)
        t = np.linspace(0, s[-1], n)
        P.append(np.stack([np.interp(t, s, p[:, k]) for k in range(3)], 1))
        W.append(np.clip((np.minimum(t, s[-1] - t) - hold * .4) / hold, 0, 1)[:, None])
    trees = []
    for nm in fix:
        o = bpy.data.objects[nm]
        trees.append(BVHTree.FromPolygons([o.matrix_world @ v.co for v in o.data.vertices], [f.vertices[:] for f in o.data.polygons]))
    for k in range(it):
        D = [np.zeros_like(p) for p in P]
        bad = 0.0
        for i in range(len(P)):
            for j in range(i):
                dmin = radii[i] + radii[j] + gap
                d = P[i][:, None] - P[j][None]
                L = np.linalg.norm(d, axis=2)
                A, B = np.nonzero(L < dmin)
                for a, b in zip(A, B):
                    f = dmin - L[a, b]
                    if L[a, b] < 2e-4:
                        ti, tj = np.gradient(P[i], axis=0)[a], np.gradient(P[j], axis=0)[b]
                        u = np.cross(ti, tj)
                        u = u / (np.linalg.norm(u) + 1e-12) if np.linalg.norm(u) > 1e-9 else np.array((0, 0, 1.0))
                    else:
                        u = d[a, b] / L[a, b]
                    if W[i][a] + W[j][b] > 0:
                        bad = max(bad, f)
                    for D_, q, m in ((D[i], a, .5), (D[j], b, -.5)):
                        if np.linalg.norm(D_[q]) < f * .5:
                            D_[q] = u * f * m
            for tr in trees:
                for a, p in enumerate(P[i]):
                    q, n, _, L1 = tr.find_nearest(Vector(p), radii[i] + .02)
                    if q is None:
                        continue
                    s = 1 if (Vector(p) - q).dot(n) > 0 else -1
                    if s * L1 < radii[i] + gap:
                        u = (Vector(p) - q).normalized() * s if L1 > 1e-5 else n
                        D[i][a] += np.array(u) * (radii[i] + gap - s * L1)
        for i, p in enumerate(P):
            d = D[i]
            for _ in range(3):                              # spread the push along the hose, so that it stays a smooth curve
                e = np.vstack([d[:1], d, d[-1:]])
                g = np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-12)
                s = (e[:-2] + 2 * e[1:-1] + e[2:]) / 4
                d = np.where(g > np.linalg.norm(s, axis=1, keepdims=True), d, s)
            p += d * W[i] * .7
            c = np.vstack([p[:1], (p[:-2] + p[2:]) / 2, p[-1:]])
            p += (c - p) * W[i] * .10
        if bad < 1.5e-4 and k > 8:
            break
    return [[Vector(q) for q in p] for p in P]


def t_handle(key, p, n, bar, asm, stem=.0200):
    """Pull handle 901 552 813 20 of both lid releases: slim bar on a round stem, its ends bent a little towards the car.

    p: where the stem leaves its guide, n: out of it, bar: direction of the bar. Bar 50 long [F BaT-162 no. 126, 167], shape BaT-165 no. 165."""
    p, n, b = Vector(p), Vector(n).normalized(), Vector(bar).normalized()
    w = n.cross(b)
    lib.lathe(f"{key}_stem", [(0, -.0040), (.0046, -.0040), (.0046, stem * .75), (.0056, stem + .0010), (.0056, stem + .0030), (0, stem + .0030)], origin=tuple(p), axis=tuple(n), seg=28, mat="plastic_black", asm=asm)
    secs = []
    for u in np.linspace(-1, 1, 17):
        a = abs(u)
        t = .0055 - .0022 * min(1, a / .85) ** 1.4 - (.0016 * ((a - .92) / .08) if a > .92 else 0)       # half thickness
        v = .0042 - (.0016 * ((a - .92) / .08) if a > .92 else 0)
        c = p + b * (u * .0250) + n * (stem + .0055 - .0022 * a ** 3)
        secs.append([tuple(c + n * (t * math.copysign(abs(math.cos(x)) ** .75, math.cos(x))) + w * (v * math.copysign(abs(math.sin(x)) ** .75, math.sin(x)))) for x in np.linspace(0, 2 * math.pi, 21)[:-1]])
    lib.loft(f"{key}_bar", secs, mat="plastic_black", asm=asm, smooth=60)
