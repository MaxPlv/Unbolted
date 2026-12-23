"""Procedural modelling helpers shared by every car (Blender 5.x, headless).

Conventions (see <car>/spec.py): metres, +X = rearward, -Y = car's left, +Z = up,
origin on the ground under the front axle centre.

Every helper returns a mesh object built in WORLD coordinates. Pass asm=<Asm>
to register the part with an assembly; Asm.finish() recentres origins and
parents the parts to an Empty that the animation later moves.
"""
import bpy
import bmesh
import json
import math
from mathutils import Vector, Matrix

from . import mats

ASSEMBLIES = []
COLLECTION = "Defender"      # top collection of the model; build.py names it after the car


# --------------------------------------------------------------------------
# scene / collections
# --------------------------------------------------------------------------
def reset_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    ASSEMBLIES.clear()
    mats.make_all()


def get_col(name, parent=None):
    c = bpy.data.collections.get(name)
    if c is None:
        c = bpy.data.collections.new(name)
        (parent or bpy.context.scene.collection).children.link(c)
    return c


class Asm:
    """A named assembly = one thing that flies off the car (or out of its parent) as a unit.

    key    : unique id, e.g. 'door_L'
    label  : human title shown in the video, e.g. 'Front door, left'
    group  : 'chassis' | 'axles' | 'wheels' | 'powertrain' | 'ancillaries' | 'body' | 'interior'
    info   : dict of short spec lines for the on-screen caption (only facts you are sure of)
    parent : another Asm; gives a multi-level tear-down (car -> engine -> crankshaft ...)
    out    : (x, y, z) direction in which this assembly is naturally removed
             (door: sideways, engine: up, sump: down ...). Optional hint for the animation.

    Parts are added with asm=<Asm> on any lib helper. Parts added directly to an assembly
    that also has sub-assemblies stay with the parent (e.g. the bare engine block).
    Do not call anything at the end: build.py runs finish_all().
    """

    def __init__(self, key, label, group, info=None, parent=None, out=None):
        if any(a.key == key for a in ASSEMBLIES):
            raise ValueError("duplicate assembly key " + key)
        self.key, self.label, self.group = key, label, group
        self.info = info or {}
        self.parent = parent
        self.out = out
        self.parts = []
        self.empty = None
        self.lo = self.hi = None
        ASSEMBLIES.append(self)

    def add(self, ob):
        self.parts.append(ob)
        return ob

    def finish(self):  # kept for compatibility, finish_all() does the work
        return None

    def children(self):
        return [a for a in ASSEMBLIES if a.parent is self]

    def depth(self):
        d, a = 0, self
        while a.parent is not None:
            d, a = d + 1, a.parent
        return d


def _bbox_pts(ob, lo, hi):
    for v in ob.data.vertices:
        for i in range(3):
            lo[i] = min(lo[i], v.co[i])
            hi[i] = max(hi[i], v.co[i])


def finish_all():
    """Create one Empty per assembly, parent the hierarchy, recentre part origins."""
    car = get_col(COLLECTION)

    def bounds(a):
        lo = Vector((1e9, 1e9, 1e9))
        hi = Vector((-1e9, -1e9, -1e9))
        for ob in a.parts:
            _bbox_pts(ob, lo, hi)
        for c in a.children():
            clo, chi = bounds(c)
            for i in range(3):
                lo[i] = min(lo[i], clo[i])
                hi[i] = max(hi[i], chi[i])
        a.lo, a.hi = lo, hi
        return lo, hi

    for a in ASSEMBLIES:
        if a.parent is None:
            bounds(a)
    for a in sorted(ASSEMBLIES, key=lambda x: x.depth()):
        if a.empty is not None:
            continue
        col = get_col(a.group, car)
        c = (a.lo + a.hi) / 2
        em = bpy.data.objects.new("ASM_" + a.key, None)
        em.empty_display_size = 0.05
        em["label"] = a.label
        em["group"] = a.group
        em["info"] = json.dumps(a.info, ensure_ascii=False)
        em["bb_min"] = list(a.lo)
        em["bb_max"] = list(a.hi)
        em["depth"] = a.depth()
        if a.out is not None:
            em["out"] = list(a.out)
        col.objects.link(em)
        a.empty = em
        a.center = c
        if a.parent is not None:
            em.parent = a.parent.empty
            em.location = c - a.parent.center
        else:
            em.location = c
        for ob in a.parts:
            pl = Vector((1e9, 1e9, 1e9))
            ph = Vector((-1e9, -1e9, -1e9))
            _bbox_pts(ob, pl, ph)
            pc = (pl + ph) / 2
            ob.data.transform(Matrix.Translation(-pc))
            for uc in list(ob.users_collection):
                uc.objects.unlink(ob)
            col.objects.link(ob)
            ob.parent = em
            ob.location = pc - c
            ob["asm"] = a.key
    # anything not registered with an assembly is a bug in a module
    stray = [o.name for o in car.objects if o.type == "MESH"]
    if stray:
        print("[lib] WARNING: parts without an assembly:", stray[:20])


def export_registry(path):
    data = []
    for a in ASSEMBLIES:
        if a.empty is None:
            continue
        data.append(dict(key=a.key, label=a.label, group=a.group, info=a.info,
                         parent=a.parent.key if a.parent else None,
                         out=list(a.out) if a.out else None,
                         center=list(a.center), bb_min=list(a.lo), bb_max=list(a.hi),
                         parts=[p.name for p in a.parts]))
    with open(path, "w") as f:
        json.dump(data, f, indent=1, ensure_ascii=False)


# --------------------------------------------------------------------------
# object creation
# --------------------------------------------------------------------------
def _outward(bm):
    """Consistent outward normals. recalc alone gets thin dished shells inside out,
    so closed meshes are checked by signed volume."""
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    if bm.faces and all(e.is_manifold for e in bm.edges) and bm.calc_volume(signed=True) < 0:
        bmesh.ops.reverse_faces(bm, faces=bm.faces[:])


def obj_from_bm(name, bm, mat=None, asm=None, bevel=0.0, bevel_seg=2, smooth=40.0,
                weighted=True):
    """Finish a bmesh into an object.

    bevel  : width (m) of a live Bevel modifier on edges sharper than 30 deg
    smooth : auto-smooth angle in degrees (None = flat shading)
    """
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
    _outward(bm)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new(name, me)
    get_col(COLLECTION).objects.link(ob)
    if mat:
        me.materials.append(mats.get(mat))
    if smooth is not None:
        me.shade_smooth()
        me.set_sharp_from_angle(angle=math.radians(smooth))
    if bevel > 0:
        m = ob.modifiers.new("Bevel", "BEVEL")
        m.width = bevel
        m.segments = bevel_seg
        m.limit_method = "ANGLE"
        m.angle_limit = math.radians(30)
        m.miter_outer = "MITER_ARC"
        if weighted:
            w = ob.modifiers.new("WN", "WEIGHTED_NORMAL")
            w.keep_sharp = True
    if asm is not None:
        asm.add(ob)
    return ob


def set_mat_faces(ob, mat, pred):
    """Assign a second material to faces whose centre satisfies pred(Vector)."""
    me = ob.data
    me.materials.append(mats.get(mat))
    idx = len(me.materials) - 1
    for p in me.polygons:
        if pred(p.center):
            p.material_index = idx


def join(name, obs, asm=None):
    """Merge several helper objects into one mesh object (keeps materials)."""
    bm = bmesh.new()
    mat_names = []
    for ob in obs:
        tmp = bmesh.new()
        tmp.from_mesh(ob.data)
        me_tmp = bpy.data.meshes.new("tmp")
        # remap material indices
        remap = {}
        for i, m in enumerate(ob.data.materials):
            if m is None:
                continue
            if m.name not in mat_names:
                mat_names.append(m.name)
            remap[i] = mat_names.index(m.name)
        for f in tmp.faces:
            f.material_index = remap.get(f.material_index, 0)
        tmp.to_mesh(me_tmp)
        tmp.free()
        bm.from_mesh(me_tmp)
        bpy.data.meshes.remove(me_tmp)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    for n in mat_names:
        me.materials.append(bpy.data.materials[n])
    new = bpy.data.objects.new(name, me)
    get_col(COLLECTION).objects.link(new)
    src = obs[0]
    for m in src.modifiers:
        nm = new.modifiers.new(m.name, m.type)
        for p in m.bl_rna.properties:
            if not p.is_readonly and p.identifier not in ("name", "type"):
                try:
                    setattr(nm, p.identifier, getattr(m, p.identifier))
                except Exception:
                    pass
    me.shade_smooth()
    me.set_sharp_from_angle(angle=math.radians(40))
    for a in ASSEMBLIES:
        a.parts = [p for p in a.parts if p not in obs]
    for ob in obs:
        d = ob.data
        bpy.data.objects.remove(ob)
        if d.users == 0:
            bpy.data.meshes.remove(d)
    if asm is not None:
        asm.add(new)
    return new


def boolean_cut(ob, cutters, op="DIFFERENCE", solver="EXACT"):
    """Apply boolean(s) destructively; cutters are removed afterwards."""
    # the exact solver needs consistent outward normals on both operands
    for o in [ob] + list(cutters):
        bm = bmesh.new()
        bm.from_mesh(o.data)
        _outward(bm)
        bm.to_mesh(o.data)
        bm.free()
    for c in cutters:
        m = ob.modifiers.new("bool", "BOOLEAN")
        m.operation = op
        m.object = c
        m.solver = solver
    # booleans must come before bevel
    names = [m.name for m in ob.modifiers]
    keep = [(m.type, {p.identifier: getattr(m, p.identifier)
                      for p in m.bl_rna.properties
                      if not p.is_readonly and p.identifier not in ("name", "type")})
            for m in ob.modifiers if m.type != "BOOLEAN"]
    for m in list(ob.modifiers):
        if m.type != "BOOLEAN":
            ob.modifiers.remove(m)
    dg = bpy.context.evaluated_depsgraph_get()
    dg.update()
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    old = ob.data
    old_mats = [m for m in old.materials if m is not None]
    ob.modifiers.clear()
    ob.data = me
    bpy.data.meshes.remove(old)
    # the cutters carry no material: keep only the original slots
    n_old = len(old_mats)
    idx = [min(p.material_index, max(n_old - 1, 0)) for p in me.polygons]
    me.materials.clear()
    for m in old_mats:
        me.materials.append(m)
    me.polygons.foreach_set("material_index", idx)
    me.shade_smooth()
    me.set_sharp_from_angle(angle=math.radians(40))
    for t, props in keep:
        nm = ob.modifiers.new(t.title(), t)
        for k, v in props.items():
            try:
                setattr(nm, k, v)
            except Exception:
                pass
    for c in cutters:
        d = c.data
        for a in ASSEMBLIES:
            if c in a.parts:
                a.parts.remove(c)
        bpy.data.objects.remove(c)
        if d.users == 0:
            bpy.data.meshes.remove(d)
    return ob


# --------------------------------------------------------------------------
# 2D / 3D polyline utilities
# --------------------------------------------------------------------------
def fillet2d(pts, r=0.01, n=6):
    """Round the corners of a closed 2D polygon.

    pts items are (x, y) or (x, y, r_override); r_override=0 keeps a corner sharp.
    """
    out = []
    N = len(pts)
    for i in range(N):
        p = Vector(pts[i][:2])
        rr = pts[i][2] if len(pts[i]) > 2 else r
        a = Vector(pts[i - 1][:2])
        b = Vector(pts[(i + 1) % N][:2])
        d1, d2 = (a - p), (b - p)
        l1, l2 = d1.length, d2.length
        if rr <= 0 or l1 < 1e-9 or l2 < 1e-9:
            out.append((p.x, p.y))
            continue
        d1 /= l1
        d2 /= l2
        cosang = max(-1.0, min(1.0, d1.dot(d2)))
        ang = math.acos(cosang)
        if ang < 1e-3 or abs(ang - math.pi) < 1e-3:
            out.append((p.x, p.y))
            continue
        t = min(rr / math.tan(ang / 2), l1 * 0.49, l2 * 0.49)
        rr2 = t * math.tan(ang / 2)
        bis = (d1 + d2).normalized()
        c = p + bis * (rr2 / math.sin(ang / 2))
        s = p + d1 * t
        e = p + d2 * t
        a0 = math.atan2(s.y - c.y, s.x - c.x)
        a1 = math.atan2(e.y - c.y, e.x - c.x)
        da = a1 - a0
        while da > math.pi:
            da -= 2 * math.pi
        while da < -math.pi:
            da += 2 * math.pi
        for k in range(n + 1):
            aa = a0 + da * k / n
            out.append((c.x + rr2 * math.cos(aa), c.y + rr2 * math.sin(aa)))
    return out


def fillet3d(pts, r=0.03, n=6):
    """Round the interior corners of an open 3D polyline with true arcs."""
    P = [Vector(p) for p in pts]
    out = [P[0]]
    for i in range(1, len(P) - 1):
        p = P[i]
        d1, d2 = P[i - 1] - p, P[i + 1] - p
        l1, l2 = d1.length, d2.length
        d1 /= l1
        d2 /= l2
        ang = math.acos(max(-1.0, min(1.0, d1.dot(d2))))
        if ang < 1e-3 or abs(ang - math.pi) < 1e-3:
            out.append(p)
            continue
        t = min(r / math.tan(ang / 2), l1 * 0.49, l2 * 0.49)
        rr = t * math.tan(ang / 2)
        c = p + (d1 + d2).normalized() * (rr / math.sin(ang / 2))
        s, e = p + d1 * t, p + d2 * t
        vs, ve = (s - c), (e - c)
        tot = vs.angle(ve)
        axis = vs.cross(ve).normalized()
        for k in range(n + 1):
            out.append(c + Matrix.Rotation(tot * k / n, 3, axis) @ vs)
    out.append(P[-1])
    return out


def arc2d(cx, cy, r, a0, a1, n=16):
    """Points on an arc, angles in degrees, counter-clockwise if a1 > a0."""
    return [(cx + r * math.cos(math.radians(a0 + (a1 - a0) * k / n)),
             cy + r * math.sin(math.radians(a0 + (a1 - a0) * k / n))) for k in range(n + 1)]


def rect2d(u0, u1, v0, v1, r=0.0, n=5):
    p = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]
    return fillet2d(p, r, n) if r > 0 else p


def circle2d(cx, cy, r, n=24):
    return [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n))
            for k in range(n)]


# --------------------------------------------------------------------------
# primitives
# --------------------------------------------------------------------------
def _axis_matrix(origin, axis):
    q = Vector((0, 0, 1)).rotation_difference(Vector(axis).normalized())
    return Matrix.Translation(Vector(origin)) @ q.to_matrix().to_4x4()


def box(name, x0, x1, y0, y1, z0, z1, rot=None, **kw):
    """Axis-aligned box from min/max; rot = optional (axis 'X'|'Y'|'Z', degrees)
    applied about the box centre."""
    kw.setdefault("bevel", 0.003)
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    c = Vector(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
    S = Matrix.Diagonal((abs(x1 - x0), abs(y1 - y0), abs(z1 - z0), 1))
    R = Matrix.Rotation(math.radians(rot[1]), 4, rot[0]) if rot else Matrix.Identity(4)
    bm.transform(Matrix.Translation(c) @ R @ S)
    return obj_from_bm(name, bm, **kw)


def lathe(name, prof, origin=(0, 0, 0), axis=(0, 1, 0), seg=48, closed=False, **kw):
    """Revolve a profile of (radius, height-along-axis) points around an axis."""
    bm = bmesh.new()
    rings = []
    for r, h in prof:
        if r < 1e-7:
            v = bm.verts.new((0, 0, h))
            rings.append([v] * seg)
        else:
            rings.append([bm.verts.new((r * math.cos(2 * math.pi * j / seg),
                                        r * math.sin(2 * math.pi * j / seg), h))
                          for j in range(seg)])
    n = len(rings)
    for i in (range(n) if closed else range(n - 1)):
        A, B = rings[i], rings[(i + 1) % n]
        for j in range(seg):
            j2 = (j + 1) % seg
            vs = []
            for v in (A[j], A[j2], B[j2], B[j]):
                if v not in vs:
                    vs.append(v)
            if len(vs) >= 3:
                try:
                    bm.faces.new(vs)
                except ValueError:
                    pass
    if not closed:
        for ring in (rings[0], rings[-1]):
            if ring[0] is not ring[1]:
                try:
                    bm.faces.new(ring)
                except ValueError:
                    pass
    bm.transform(_axis_matrix(origin, axis))
    return obj_from_bm(name, bm, **kw)


def cyl(name, p0, p1, r, seg=32, edge=0.0, **kw):
    """Solid cylinder between two points. edge = chamfer size on both rims."""
    p0, p1 = Vector(p0), Vector(p1)
    L = (p1 - p0).length
    if edge > 0:
        prof = [(r - edge, 0), (r, edge), (r, L - edge), (r - edge, L)]
    else:
        prof = [(r, 0), (r, L)]
    return lathe(name, prof, origin=p0, axis=(p1 - p0), seg=seg, **kw)


def cone(name, p0, p1, r0, r1, seg=32, **kw):
    p0, p1 = Vector(p0), Vector(p1)
    return lathe(name, [(r0, 0), (r1, (p1 - p0).length)], origin=p0, axis=(p1 - p0),
                 seg=seg, **kw)


def ring(name, p0, p1, r_out, r_in, seg=32, **kw):
    """Hollow cylinder (tube with wall) between two points."""
    p0, p1 = Vector(p0), Vector(p1)
    L = (p1 - p0).length
    return lathe(name, [(r_in, 0), (r_out, 0), (r_out, L), (r_in, L)], origin=p0,
                 axis=(p1 - p0), seg=seg, closed=True, **kw)


def sphere(name, c, r, seg=32, rings=16, scale=(1, 1, 1), **kw):
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=seg, v_segments=rings, radius=r)
    bm.transform(Matrix.Translation(Vector(c)) @ Matrix.Diagonal((*scale, 1)))
    return obj_from_bm(name, bm, **kw)


_PLANES = {
    # (u, v, w) -> xyz ; w is the extrusion direction
    "XZ": lambda u, v, w: (u, w, v),
    "YZ": lambda u, v, w: (w, u, v),
    "XY": lambda u, v, w: (u, v, w),
}


def prism(name, pts, plane="XZ", d0=0.0, d1=0.01, holes=(), **kw):
    """Extrude a 2D polygon (with optional holes) between d0 and d1.

    plane 'XZ': pts are (x, z), extruded along Y   (side-view shapes)
    plane 'YZ': pts are (y, z), extruded along X   (front-view shapes)
    plane 'XY': pts are (x, y), extruded along Z   (plan-view shapes)
    """
    bm = bmesh.new()
    edges = []
    for loop in [pts] + list(holes):
        vs = [bm.verts.new((p[0], p[1], 0.0)) for p in loop]
        edges += [bm.edges.new((vs[i], vs[(i + 1) % len(vs)])) for i in range(len(vs))]
    bmesh.ops.triangle_fill(bm, use_beauty=True, use_dissolve=False, edges=edges)
    res = bmesh.ops.extrude_face_region(bm, geom=bm.faces[:])
    top = [e for e in res["geom"] if isinstance(e, bmesh.types.BMVert)]
    bmesh.ops.translate(bm, vec=(0, 0, d1 - d0), verts=top)
    bmesh.ops.translate(bm, vec=(0, 0, d0), verts=bm.verts)
    f = _PLANES[plane]
    for v in bm.verts:
        v.co = Vector(f(v.co.x, v.co.y, v.co.z))
    kw.setdefault("bevel", 0.002)
    return obj_from_bm(name, bm, **kw)


def loft(name, sections, cap=True, **kw):
    """Skin a list of closed rings (each a list of 3D points, equal counts)."""
    bm = bmesh.new()
    rings = [[bm.verts.new(Vector(p)) for p in s] for s in sections]
    n = len(rings[0])
    for A, B in zip(rings[:-1], rings[1:]):
        for j in range(n):
            j2 = (j + 1) % n
            try:
                bm.faces.new((A[j], A[j2], B[j2], B[j]))
            except ValueError:
                pass
    if cap:
        for ring_ in (rings[0], rings[-1]):
            try:
                bm.faces.new(ring_)
            except ValueError:
                pass
    return obj_from_bm(name, bm, **kw)


def loft_yz(name, stations, **kw):
    """Loft along X. stations = [(x, [(y, z), ...]), ...] with equal point counts."""
    return loft(name, [[(x, y, z) for (y, z) in sec] for x, sec in stations], **kw)


def tube(name, pts, r, seg=16, fillet=0.0, fillet_n=6, cap=True, **kw):
    """Round bar / pipe through 3D points. r may be a number or per-point list."""
    P = fillet3d(pts, fillet, fillet_n) if fillet > 0 else [Vector(p) for p in pts]
    # drop duplicates
    Q = [P[0]]
    for p in P[1:]:
        if (p - Q[-1]).length > 1e-6:
            Q.append(p)
    P = Q
    n = len(P)
    rs = r if isinstance(r, (list, tuple)) else [r] * n
    if len(rs) != n:
        rs = [rs[0]] * n
    tang = []
    for i in range(n):
        a = P[max(i - 1, 0)]
        b = P[min(i + 1, n - 1)]
        tang.append((b - a).normalized())
    up = Vector((0, 0, 1))
    if abs(tang[0].dot(up)) > 0.9:
        up = Vector((0, 1, 0))
    nrm = (up - tang[0] * up.dot(tang[0])).normalized()
    secs = []
    for i in range(n):
        if i > 0:
            ax = tang[i - 1].cross(tang[i])
            if ax.length > 1e-8:
                ang = tang[i - 1].angle(tang[i])
                nrm = Matrix.Rotation(ang, 3, ax.normalized()) @ nrm
            nrm = (nrm - tang[i] * nrm.dot(tang[i])).normalized()
        bi = tang[i].cross(nrm)
        secs.append([P[i] + (nrm * math.cos(2 * math.pi * j / seg)
                             + bi * math.sin(2 * math.pi * j / seg)) * rs[i]
                     for j in range(seg)])
    return loft(name, secs, cap=cap, **kw)


def spring(name, base, r, wire, height, turns=7, seg=10, per_turn=24, axis=(0, 0, 1), **kw):
    """Coil spring standing on `base`, with flattened end coils."""
    M = _axis_matrix(base, axis)
    pts = []
    n = int(turns * per_turn)
    for i in range(n + 1):
        t = i / n
        # ease pitch at both ends so the end coils close up
        z = height * (t - math.sin(2 * math.pi * t) / (2 * math.pi) * 0.35)
        a = 2 * math.pi * turns * t
        pts.append(M @ Vector((r * math.cos(a), r * math.sin(a), z)))
    return tube(name, pts, wire, seg=seg, **kw)


def bolt_circle(name, c, axis, pcd_r, n, bolt_r, length, hexagon=True, phase=0.0, **kw):
    """n bolt heads/nuts on a pitch circle, as one object."""
    M = _axis_matrix(c, axis)
    bm = bmesh.new()
    for k in range(n):
        a = phase + 2 * math.pi * k / n
        t = Matrix.Translation((pcd_r * math.cos(a), pcd_r * math.sin(a), 0))
        res = bmesh.ops.create_cone(bm, cap_ends=True, segments=6 if hexagon else 16,
                                    radius1=bolt_r, radius2=bolt_r, depth=length)
        bmesh.ops.transform(bm, matrix=M @ t @ Matrix.Translation((0, 0, length / 2)),
                            verts=res["verts"])
    kw.setdefault("smooth", None)
    return obj_from_bm(name, bm, **kw)


def mirror_pts(pts):
    """Mirror 3D points across the car centreline (Y -> -Y)."""
    return [(p[0], -p[1], p[2]) for p in pts]
