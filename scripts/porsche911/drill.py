"""Last step of the build: a real hole under every screw, bolt, stud, rivet and pin that belongs to another assembly.

The modules put their fasteners through sheets and castings; where a module did not cut the hole itself, the sheet would stay whole
when the screw is taken out. The hole is cut straight into the mesh: the faces under it are replaced, everything else, the normals
of the panels included, stays as it was. A hole that would break an edge of the part is left out and listed."""
import math
import re
import bmesh
import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from mathutils.geometry import delaunay_2d_cdt
from carkit import lib
from . import kit as T_

TOOL = re.compile(r"_shank(?![a-z])|stud|thread|screw|bolt|rivet|pin\d|_pin|shaft|_case_st_|bleeder|dash_clip\d|oxs_socket|_csk\d|^pb45[LR]_end|asl_pivot|vac_rod|^rl17_stem1|_pass$", re.I)
NOT_TOOL = re.compile(r"_washer$|_head$|_w$|_hex$|_cap|spring(?!\w*_pin)|_nut\d*$|hose|line\d*_(?!clip_screw)|cotter|_bearing$|^adjuster_screw|^rs_shaft|^cs11_shaft", re.I)
NOT_PART = re.compile(r"_shank(?![a-z])|_st_|^hp51|^br_cable|stud|thread|_screw|_bolt|hose|cotter", re.I)
PASS = re.compile(r"_pass$")                                       # grommets: the sheet opens, what runs through them stays whole
THROUGH = re.compile(r"^w_|^tg_|_wire|_cable|_loom|_sheath|_rope|reflector")
GAP, SEG = .00015, 20


class Skip(Exception):
    pass


def round_axis(v, short=False):
    """Axis of a round long part: middle point, direction, ends along it; None when it is not round or too short."""
    c = v.mean(0)
    w, E = np.linalg.eigh(np.cov((v - c).T))
    best = None
    for i in range(3):
        ax = E[:, i]
        h = (v - c) @ ax
        q = (v - c) - np.outer(h, ax)
        r = np.linalg.norm(q, axis=1)
        if best is None or r.max() < best[0]:
            best = (r.max(), ax, h.min(), h.max(), q, r)
    R, ax, h0, h1, q, r = best
    if R > (.026 if short else .020) or R < .0008 or h1 - h0 < (.2 if short else 1.4) * R:              # short: a grommet, wider than it is long
        return None
    u = np.cross(ax, [1, 0, 0] if abs(ax[0]) < .7 else [0, 1, 0])
    u /= np.linalg.norm(u)
    m = r > .9 * R
    k = np.sort(np.arctan2(q[m] @ np.cross(ax, u), q[m] @ u))
    if np.diff(np.r_[k, k[0] + 2 * math.pi]).max() > .9:
        return None                                                                         # a plate, a hexagon, a bent rod
    return c, ax, h0, h1, u, R


def radius(bv, p, ax, u, R):
    """Outer radius of the tool near the point p of its axis."""
    w = ax.cross(u)
    best = 0.0
    for dz in (-.0008, 0, .0008):
        for i in range(8):
            d = u * math.cos(i * math.pi / 4 + .2) + w * math.sin(i * math.pi / 4 + .2)
            h = bv.ray_cast(p + ax * dz + d * (R * 1.5 + .001), -d, R * 1.5 + .001)
            if h[0] is not None:
                best = max(best, R * 1.5 + .001 - h[3])
    return best


def seg_dist(a, b):
    d = b - a
    t = min(max(-a.dot(d) / max(d.length_squared, 1e-18), 0), 1)
    return (a + d * t).length


class Part:
    """The mesh being drilled, in world coordinates of the car."""

    def __init__(self, ob):
        self.ob, me = ob, ob.data
        self.bm = bmesh.new()
        self.bm.from_mesh(me)
        self.custom = me.has_custom_normals
        if self.custom:
            self.nl = self.bm.loops.layers.float_vector.new("drill_n")
            N = np.empty(len(me.loops) * 3)
            me.corner_normals.foreach_get("vector", N)
            N = N.reshape(-1, 3).tolist()
            i = 0
            for f in self.bm.faces:
                for lo in f.loops:
                    lo[self.nl] = N[i]
                    i += 1
        self.bm.transform(ob.matrix_world)
        self.M = ob.matrix_world.copy()
        self.Q = self.M.to_3x3().inverted().transposed()
        self.closed = all(len(e.link_faces) == 2 for e in self.bm.edges)
        self.done, self.bv = 0, None

    def fresh(self):
        self.bm.faces.ensure_lookup_table()
        self.bv, self.F = BVHTree.FromBMesh(self.bm), list(self.bm.faces)

    def hits(self, A, ax, L):
        """Faces along the axis: distance, face, entering or leaving."""
        for _ in range(3):
            if self.bv is None:
                self.fresh()
            out, t, stale = [], 0.0, False
            while t < L and len(out) < 24:
                p, n, i, d = self.bv.ray_cast(A + ax * t, ax, L - t)
                if p is None:
                    break
                if not self.F[i].is_valid:
                    stale = True
                    break
                t += d
                out.append((t, self.F[i], n.dot(ax) < 0))
                t += 2e-6
            if not stale:
                return out
            self.bv = None
        raise Skip("faces lost")

    def plan(self, A, ax, u, r, face, enter):
        """Works out a round window in the surface round the given face; nothing is changed yet."""
        w = ax.cross(u)
        flat = lambda p: Vector(((p - A).dot(u), (p - A).dot(w)))                                                 # noqa: E731
        sign = -1 if enter else 1
        T, todo = {face}, [face]
        while todo:
            f = todo.pop()
            for e in f.edges:
                if seg_dist(flat(e.verts[0].co), flat(e.verts[1].co)) >= r:
                    continue
                if len(e.link_faces) != 2:
                    raise Skip("runs over the rim")
                g = e.link_faces[0] if e.link_faces[1] is f else e.link_faces[1]
                if g in T:
                    continue
                if g.normal.dot(ax) * sign < .12 and g.calc_area() > 2e-8:
                    raise Skip("runs over an edge")
                T.add(g)
                todo.append(g)
                if len(T) > 6000:
                    raise Skip("too many faces")
        rim = [e for e in {e for f in T for e in f.edges} if sum(g in T for g in e.link_faces) == 1]
        inner = [e for e in {e for f in T for e in f.edges} if sum(g in T for g in e.link_faces) > 1]
        V = list({v for e in rim for v in e.verts})
        at = {v: i for i, v in enumerate(V)}
        tri = []                                                                                                  # old surface in 2D with heights and normals
        for f in T:
            q = [(flat(lo.vert.co), (lo.vert.co - A).dot(ax), Vector(lo[self.nl]) if self.custom else None) for lo in f.loops]
            if len(q) == 3:
                tri.append(q)
            else:
                from mathutils.geometry import tessellate_polygon
                tri += [[q[i] for i in s] for s in tessellate_polygon([[Vector((*p[0], 0)) for p in q]])]
        A2 = np.array([[(*p[0],) for p in q] for q in tri])
        den = (A2[:, 1, 1] - A2[:, 2, 1]) * (A2[:, 0, 0] - A2[:, 2, 0]) + (A2[:, 2, 0] - A2[:, 1, 0]) * (A2[:, 0, 1] - A2[:, 2, 1])
        den = np.where(np.abs(den) < 1e-16, 1e-16, den)

        def inside(p):
            a = ((A2[:, 1, 1] - A2[:, 2, 1]) * (p[0] - A2[:, 2, 0]) + (A2[:, 2, 0] - A2[:, 1, 0]) * (p[1] - A2[:, 2, 1])) / den
            b = ((A2[:, 2, 1] - A2[:, 0, 1]) * (p[0] - A2[:, 2, 0]) + (A2[:, 0, 0] - A2[:, 2, 0]) * (p[1] - A2[:, 2, 1])) / den
            m = np.minimum(np.minimum(a, b), 1 - a - b)
            i = int(m.argmax())
            return m[i], i, (a[i], b[i], 1 - a[i] - b[i])
        C, H, Nn = [], [], []
        for i in range(SEG):
            q = 2 * math.pi * (i + .37) / SEG
            p = (r * math.cos(q), r * math.sin(q))
            m, k, b = inside(p)
            if m < -1e-3:
                raise Skip("rim of the hole off the surface")
            C.append(p)
            H.append(sum(x * y[1] for x, y in zip(b, tri[k])))
            if self.custom:
                Nn.append(sum((y[2] * x for x, y in zip(b, tri[k])), Vector()))
        K = 1000.0
        pts = [flat(v.co) * K for v in V] + [Vector(p) * K for p in C]
        n = len(V)
        edges = [(at[e.verts[0]], at[e.verts[1]]) for e in rim] + [(n + i, n + (i + 1) % SEG) for i in range(SEG)]
        vo, _, fo, ov, _, _ = delaunay_2d_cdt(pts, edges, [], 0, 1e-6)
        if len(vo) != len(pts) or any(len(o) != 1 for o in ov):
            raise Skip("outline crosses itself")
        keep = []
        for f in fo:
            c = sum((vo[i] for i in f), Vector((0, 0))) / 3 / K
            if all(ov[i][0] >= n for i in f) or c.length < r * math.cos(math.pi / SEG) * .999:
                continue
            q = [vo[i] for i in f]
            flatness = abs((q[1] - q[0]).cross(q[2] - q[0])) / max((q[i] - q[j]).length_squared for i, j in ((0, 1), (1, 2), (2, 0)))
            if inside(c)[0] > -1e-6 and (flatness > .002 or not all(ov[i][0] < n for i in f)):
                keep.append([ov[i][0] for i in f])
        area = sum(abs((pts[f[1]] - pts[f[0]]).cross(pts[f[2]] - pts[f[0]])) / 2 for f in keep) / K ** 2
        was = float(np.abs(den).sum()) / 2
        hole = SEG / 2 * math.sin(2 * math.pi / SEG) * r * r
        if abs(was - hole - area) > .02 * hole + 1e-3 * was:
            raise Skip("window does not close")
        return T, rim, inner, V, C, H, Nn, keep, u, w, sign, face.smooth, face.material_index

    def cut(self, A, ax, plan):
        """Opens the planned window; gives the loop of new vertices and the material there."""
        T, rim, inner, V, C, H, Nn, keep, u, w, sign, smooth, mat = plan
        shut = [e for e in rim if len(e.link_faces) == 2]
        lone = {}
        if self.custom:
            for f in T:
                for lo in f.loops:
                    lone.setdefault(lo.vert, Vector(lo[self.nl]))
        nv = [self.bm.verts.new(A + u * p[0] + w * p[1] + ax * h) for p, h in zip(C, H)]
        every = {v for f in T for v in f.verts}
        for f in T:
            self.bm.faces.remove(f)
        for e in inner:
            self.bm.edges.remove(e)
        for v in every:
            if not v.link_edges:
                self.bm.verts.remove(v)
        allv, new, own = V + nv, set(), set(nv)
        for f in keep:
            q = [allv[i] for i in f]
            if (q[1].co - q[0].co).cross(q[2].co - q[0].co).dot(ax) * sign < 0:
                q.reverse()
            g = self.bm.faces.new(q)
            g.smooth, g.material_index = smooth, mat
            g.normal_update()
            new.update(g.edges)
            if self.custom:
                for lo in g.loops:
                    lo[self.nl] = lone[lo.vert] if lo.vert in lone else Nn[nv.index(lo.vert)].normalized()
        new = [e for e in new if e not in rim and not (e.verts[0] in own and e.verts[1] in own)]
        shut = [e for e in shut + new if len(e.link_faces) == 1]                                 # slivers without area in this view
        if shut:
            for f in bmesh.ops.holes_fill(self.bm, edges=shut, sides=0)["faces"]:
                f.smooth, f.material_index = smooth, mat
                f.normal_update()
                if self.custom:
                    for lo in f.loops:
                        lo[self.nl] = lone.get(lo.vert) or f.normal
        return nv, mat

    def solid(self, p, d):
        """The point p is inside material: the next surface along d is left, not entered."""
        if self.closed:
            return True
        n = self.bv.ray_cast(p, d)[1]
        return n is not None and n.dot(d) > 0

    def wall(self, A, ax, P, Q, mat):
        n = len(P)
        for i in range(n):
            q = [P[i], P[(i + 1) % n], Q[(i + 1) % n], Q[i]]
            m = sum((v.co for v in q), Vector()) / 4
            inw = A + ax * (m - A).dot(ax) - m
            if (q[1].co - q[0].co).cross(q[2].co - q[0].co).dot(inw) < 0:
                q.reverse()
            f = self.bm.faces.new(q)
            f.smooth, f.material_index = True, mat
            f.normal_update()
            if self.custom:
                for lo in f.loops:
                    d = A + ax * (lo.vert.co - A).dot(ax) - lo.vert.co
                    lo[self.nl] = (self.M.to_3x3().transposed() @ d).normalized()
        for R in (P, Q):
            for i in range(n):
                e = self.bm.edges.get((R[i], R[(i + 1) % n]))
                if e:
                    e.smooth = False

    def bottom(self, A, ax, P, t, mat, up):
        """Blind end of the hole at the distance t."""
        Q = [self.bm.verts.new(v.co + ax * (t - (v.co - A).dot(ax))) for v in P]
        self.wall(A, ax, P, Q, mat)
        q = list(Q)
        f = self.bm.faces.new(q)
        f.normal_update()
        if f.normal.dot(ax) * up < 0:
            f.normal_flip()
        f.material_index = mat
        if self.custom:
            for lo in f.loops:
                lo[self.nl] = (self.M.to_3x3().transposed() @ (ax * up)).normalized()

    def drill(self, A, ax, u, L, rad):
        """All layers of the part that the tool passes; A is the start of its axis, L the length, rad(t) the radius there."""
        H = self.hits(A - ax * .0001, ax, L + .0006)
        H = [(t - .0001, f, e) for t, f, e in H]
        if not H:
            return 0
        n, i = 0, 0
        while i < len(H):
            t, f, e = H[i]
            if not f.is_valid:                                                                                     # the window before took this face
                return n + self.drill(A, ax, u, L, rad)
            r = rad(t + (.0004 if e else -.0004))
            if r < .0007:
                i += 1
                continue
            r += GAP
            if e and i + 1 < len(H) and not H[i + 1][2]:
                a, b = self.plan(A, ax, u, r, f, True), self.plan(A, ax, u, r, H[i + 1][1], False)
                if a[0] & b[0]:
                    raise Skip("layers share faces")
                P, m = self.cut(A, ax, a)
                Q, _ = self.cut(A, ax, b)
                self.wall(A, ax, P, Q, m)
                i += 2
            else:
                deep = self.solid(A + ax * (L + .0005), ax) if e else self.solid(A - ax * .0005, -ax)
                P, m = self.cut(A, ax, self.plan(A, ax, u, r, f, e))
                if deep:
                    self.bottom(A, ax, P, L + .0004 if e else -.0004, m, -1 if e else 1)
                i += 1
            n += 1
        self.done += n
        return n

    def saw(self, A, ax, u, L, r):
        """Opening for a grommet over an edge or a rim of the sheet: the surface is split along the sides of a prism, what is inside goes, the two skins are joined."""
        w = ax.cross(u)
        flat = lambda p: ((p - A).dot(u), (p - A).dot(w), (p - A).dot(ax))                                         # noqa: E731
        ins = []
        for f in self.bm.faces:
            q = np.array([flat(v.co) for v in f.verts])
            if (q.min(0) < (r, r, L)).all() and (q.max(0) > (-r, -r, 0)).all():
                ins.append(f)
        old = {e for e in self.bm.edges if len(e.link_faces) != 2}
        planes = [(A + (u * math.cos(a) + w * math.sin(a)) * r, u * math.cos(a) + w * math.sin(a)) for a in np.linspace(0, 2 * math.pi, SEG + 1)[:-1]] + [(A, -ax), (A + ax * L, ax)]
        for co, no in planes:
            geom = list({v for f in ins for v in f.verts}) + list({e for f in ins for e in f.edges}) + ins
            got = bmesh.ops.bisect_plane(self.bm, geom=geom, dist=1e-6, plane_co=co, plane_no=no)["geom"]
            ins = [f for f in got if isinstance(f, bmesh.types.BMFace) and f.is_valid and (f.calc_center_median() - co).dot(no) < 0]
            if not ins:
                return 0
        mat, smooth = ins[0].material_index, ins[0].smooth
        bmesh.ops.delete(self.bm, geom=ins, context="FACES")
        lip = [[], []]                                                                                             # new edges of the two skins, by angle
        for e in self.bm.edges:
            if len(e.link_faces) == 1 and e not in old and all(math.hypot(*flat(v.co)[:2]) < r * 1.03 and -1e-4 < flat(v.co)[2] < L + 1e-4 for v in e.verts):
                lip[e.link_faces[0].normal.dot(ax) > 0].append(e)
        B = [sorted({v for e in s for v in e.verts}, key=lambda v: math.atan2(flat(v.co)[1], flat(v.co)[0])) for s in lip]
        if B[0] and B[1]:
            ang = lambda v: math.atan2(flat(v.co)[1], flat(v.co)[0])                                               # noqa: E731
            for s, o in ((0, 1), (1, 0)):
                for e in lip[s]:
                    c = min(B[o], key=lambda v: (v.co - (e.verts[0].co + e.verts[1].co) / 2).length)
                    if (c.co - e.verts[0].co).length > .006 or c in e.verts or abs(math.remainder(ang(c) - ang(e.verts[0]), 2 * math.pi)) > .7:
                        continue
                    try:
                        f = self.bm.faces.new((e.verts[1], e.verts[0], c) if e.link_loops[0].vert is e.verts[0] else (e.verts[0], e.verts[1], c))
                    except ValueError:
                        continue
                    f.smooth, f.material_index = False, mat
                    f.normal_update()
                    if self.custom:
                        for lo in f.loops:
                            lo[self.nl] = f.normal
        self.bv = None
        self.done += 1
        return 1

    def write(self):
        me = self.ob.data
        self.bm.transform(self.M.inverted())
        N = None
        if self.custom:
            N = [tuple(lo[self.nl]) for f in self.bm.faces for lo in f.loops]
            self.bm.loops.layers.float_vector.remove(self.nl)
        self.bm.to_mesh(me)
        self.bm.free()
        if N:
            me.normals_split_custom_set(N)
        me.update()


def pairs():
    """Tools and the parts of other assemblies whose box their axis touches."""
    bpy.context.view_layer.update()
    obs, lo, hi, key = [], [], [], []
    home = {o.name: a.key for a in lib.ASSEMBLIES for o in a.parts}                          # during the build the empties do not stand yet
    for o in bpy.data.objects:
        if o.type != "MESH" or not o.data.polygons:
            continue
        b = np.array([(o.matrix_world @ Vector(c))[:] for c in o.bound_box])
        k = o.parent
        while k is not None and k.type != "EMPTY":
            k = k.parent
        obs.append(o)
        lo.append(b.min(0))
        hi.append(b.max(0))
        key.append(home.get(o.name) or (k.name if k else "-"))
    lo, hi, key = np.array(lo), np.array(hi), np.array(key)
    free = np.array([not NOT_PART.search(o.name) for o in obs])
    for i, o in enumerate(obs):
        if not TOOL.search(o.name) or NOT_TOOL.search(o.name) or (hi[i] - lo[i]).max() > .6:
            continue
        v = np.empty(len(o.data.vertices) * 3)
        o.data.vertices.foreach_get("co", v)
        M = np.array(o.matrix_world)
        g = bool(PASS.search(o.name))
        a = round_axis(v.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3], g)
        if a is None:
            continue
        c, ax, h0, h1, u, R = a
        p, q = c + ax * h0, c + ax * h1
        near = ((lo < np.maximum(p, q) + 1e-4) & (hi > np.minimum(p, q) - 1e-4)).all(1) & (key != key[i]) & free
        if g:                                                       # a sheet with an opening may miss the axis
            w = np.cross(ax, u)
            C = np.array([m + (u * math.cos(t) + w * math.sin(t)) * R for m in (p, q) for t in np.linspace(0, 2 * math.pi, 9)[:-1]])
            near = ((lo < C.max(0)) & (hi > C.min(0))).all(1) & (key != key[i]) & free
        for j in np.nonzero(near)[0]:
            if g and THROUGH.search(obs[j].name):
                continue
            yield obs[j], o, Vector(p), Vector(ax), h1 - h0, Vector(u), R



def local(ob, p, q, r):
    """Cutter in the coordinates of the part."""
    c = lib.cyl("drill_cutter", tuple(p), tuple(q), r, SEG)
    c.data.transform(ob.matrix_world.inverted() @ c.matrix_basis)
    c.matrix_basis = ob.matrix_world.copy()
    return c


def calm_bevels(limit=.006):
    """The arc mitre of the bevel modifier can throw a vertex to infinity where two outline points almost coincide
    (the mesh itself stays clean, so checks of ob.data do not see it). Such parts get a sharp mitre, then a smaller width, then none."""
    dg = bpy.context.evaluated_depsgraph_get()

    def wild(ob):
        a = np.array([v.co for v in ob.data.vertices])
        ev = ob.evaluated_get(dg)
        me = ev.to_mesh()
        b = np.empty(len(me.vertices) * 3, np.float32)
        me.vertices.foreach_get("co", b)
        b = b.reshape(-1, 3)
        r = not np.isfinite(b).all() or (b.min(0) < a.min(0) - limit).any() or (b.max(0) > a.max(0) + limit).any()
        ev.to_mesh_clear()
        return r
    out = []
    todo = [(o, m) for o in bpy.data.objects if o.type == "MESH" and len(o.data.vertices) for m in o.modifiers if m.type == "BEVEL"]
    for ob, m in todo:
        if not wild(ob):
            continue
        for how, f in (("sharp mitre", 1), ("half width", .5), ("none", 0)):
            m.miter_outer = "MITER_SHARP"
            m.width *= f
            if not f:
                ob.modifiers.remove(m)
            dg.update()
            if not f or not wild(ob):
                break
        out.append(f"{ob.name}: {how}")
    print(f"[bevel] {len(todo)} bevels checked, {len(out)} calmed: {', '.join(out)}")


def build():
    todo, tools = {}, {}
    for p, o, A, ax, L, u, R in pairs():
        todo.setdefault(p.name, []).append((o.name, A, ax, L, u, R))
    holes, parts, left = 0, 0, []
    for name in sorted(todo):
        ob = bpy.data.objects[name]
        M = ob.matrix_world
        bv = BVHTree.FromPolygons([M @ v.co for v in ob.data.vertices], [tuple(f.vertices) for f in ob.data.polygons])
        T = [t for t in todo[name] if bv.ray_cast(t[1], t[2], t[3])[0] is not None]
        # grommets beside an opening: their axis misses the sheet, their rim does not
        late = [(*t, "beside an opening") for t in todo[name] if PASS.search(t[0]) and t not in T and any(
            bv.ray_cast(t[1] + (t[4] * math.cos(a) + t[2].cross(t[4]) * math.sin(a)) * t[5] * .93, t[2], t[3])[0] is not None for a in np.linspace(0, 2 * math.pi, 17)[:-1])]
        if not T and not late:
            continue
        part = Part(ob)
        late, side = [], late
        for tool, A, ax, L, u, R, why in side:
            if part.closed or not part.saw(A, ax, u, L, R + GAP):                                                  # solid parts keep their volume: subtracted below
                late.append((tool, A, ax, L, u, R, why))
        for tool, A, ax, L, u, R in T:
            if tool not in tools:
                o = bpy.data.objects[tool]
                tools[tool] = BVHTree.FromPolygons([o.matrix_world @ v.co for v in o.data.vertices], [tuple(f.vertices) for f in o.data.polygons])
            try:
                part.drill(A, ax, u, L, lambda t: radius(tools[tool], A + ax * min(max(t, .0009), L - .0009), ax, u, R))
            except Skip as e:
                if PASS.search(tool) and not part.closed and part.saw(A, ax, u, L, R + GAP):
                    continue
                late.append((tool, A, ax, L, u, R, str(e)))
        n, plain = part.done, part.closed
        if n:
            part.write()
        else:
            part.bm.free()
        # solid castings and plates: a hole that breaks an edge is subtracted, checked by the volume
        for tool, A, ax, L, u, R, why in late:
            if plain:
                r = (max(radius(tools[tool], A + ax * L * q, ax, u, R) for q in (.2, .5, .8)) if tool in tools else R) + GAP
                spare = ob.data.copy()
                try:
                    T_.safe_cut(ob, [local(ob, A - ax * .0003, A + ax * (L + .0004), r)], keep=.3)
                    n += 1
                    continue
                except Exception as e:                                                      # both solvers failed, the part stays as it was
                    ob.data = spare
                    why = f"{why}; {e}"
            left.append(f"{name} < {tool}: {why}")
        holes += n
        parts += n > 0
    print(f"[drill] {holes} holes in {parts} parts, {len(left)} left out")
    for x in left:
        print("[drill] left out", x)
    calm_bevels()
