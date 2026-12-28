"""Flat plates with holes, checked. bmesh triangle_fill, which lib.prism uses, sometimes leaves out part of the area when an outline has two or more
holes: the floor of the filler well lost two thirds of its metal and nothing complained. Here the same outline is filled a second time by a constrained
Delaunay triangulation; when the areas differ the second filling is taken and a line [plate] goes to the log. Imported by kit, replaces lib.prism for this car."""
import bmesh
from mathutils import Vector
from mathutils.geometry import delaunay_2d_cdt
from carkit import lib

_prism = lib.prism


def _area(t):
    a, b, c = t
    return abs((b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])) / 2


def true_fill(loops):
    """Triangles inside the first loop and outside the others: corner points and index triples."""
    pts, faces = [], []
    for q in loops:                                             # the triangulation knows a face only when it runs anticlockwise
        if sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(q, q[1:] + q[:1])) < 0:
            q = q[::-1]
        faces.append(list(range(len(pts), len(pts) + len(q))))
        pts += [Vector((p[0], p[1])) for p in q]
    vo, _, fo, _, _, of = delaunay_2d_cdt(pts, [], faces, 1, 1e-7)
    return vo, [f for f, o in zip(fo, of) if 0 in o and len(o) == 1]


def prism(name, pts, plane="XZ", d0=0.0, d1=0.01, holes=(), **kw):
    loops = [list(pts), *[list(h) for h in holes]]
    bm = bmesh.new()
    edges = []
    for q in loops:
        vs = [bm.verts.new((p[0], p[1], 0.0)) for p in q]
        edges += [bm.edges.new((vs[i], vs[(i + 1) % len(vs)])) for i in range(len(vs))]
    bmesh.ops.triangle_fill(bm, use_beauty=True, use_dissolve=False, edges=edges)
    have = sum(f.calc_area() for f in bm.faces)
    bm.free()
    vo, fo = true_fill(loops)
    want = sum(_area([vo[i] for i in f]) for f in fo)
    if want == 0 or abs(have - want) <= max(.004 * want, 2e-7):
        return _prism(name, pts, plane, d0, d1, holes, **kw)
    print(f"[plate] {name}: {have * 1e4:.2f} of {want * 1e4:.2f} cm2 filled, {len(holes)} holes, filled again", flush=True)
    bm = bmesh.new()
    vs = [bm.verts.new((p.x, p.y, 0.0)) for p in vo]
    for f in fo:
        q = bm.faces.new([vs[i] for i in f])
        q.normal_update()
        if q.normal.z < 0:
            q.normal_flip()
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
    res = bmesh.ops.extrude_face_region(bm, geom=bm.faces[:])
    top = [e for e in res["geom"] if isinstance(e, bmesh.types.BMVert)]
    bmesh.ops.translate(bm, vec=(0, 0, d1 - d0), verts=top)
    bmesh.ops.translate(bm, vec=(0, 0, d0), verts=bm.verts)
    f = lib._PLANES[plane]
    for v in bm.verts:
        v.co = Vector(f(v.co.x, v.co.y, v.co.z))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    kw.setdefault("bevel", 0.002)
    return lib.obj_from_bm(name, bm, **kw)


lib.prism = prism
