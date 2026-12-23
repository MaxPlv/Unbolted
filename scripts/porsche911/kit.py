"""Помощники для ходовой части: литьё со скруглёнными переходами, крепёж, шланги, резиновые чехлы.

Всё строится в мировых координатах. s = -1 левый борт, +1 правый; Y3(p, s) отражает точку.
"""
import math
import bpy
import numpy as np
from mathutils import Vector, Matrix
from carkit import lib, mats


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
        lib.boolean_cut(ob, list(cut))
    new = ob.data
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
