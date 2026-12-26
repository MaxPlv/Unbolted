"""Body of the FJ40 hardtop (US market, model year 1977), rebuilt on 20 December 2026 after the factory
drawing and photos of 1977/78 cars (research/fj40_audit.md, table "Кузов").

The TUB is the welded shell: floor, firewall, cowl with its sides, sills, rear body sides with the
wheel boxes. Bolted to it: bib, front wings, bonnet, windscreen frame, doors, hardtop sides, roof
cap, rear doors, spare carrier.

The body tapers in plan: half width Y_NOSE at the bib, growing in a straight line to Y_BODY at the
B-post (yb(x)). Doors and side panels are built flat at |y| = YB and moved onto that line by side().

What the neighbours meet here (20 December 2026, nose at S.X_NOSE, firewall at S.X_FIREWALL):
  engine bay   : |Y| < 0.56 from X -0.05 back, below Z 0.89; ahead of X -0.05 the side panel itself is
                 the wall and closes in to |Y| 0.52 at the bib
  radiator     : two uprights behind the bib, rear face RAD_X (X0 + 0.019), |Y| 0.286..0.350, with holes
                 for the radiator's mounting bolts (RAD_BOLTS)
  firewall     : XF..XF + 0.004, flat, up to 12 mm under the bonnet; holes for the steering column, heater
                 hoses, brake and clutch pushrods and the accelerator rod; arch for the gearbox
                 Y -0.215..0.266 up to Z 0.831 (the wide tunnel cover) (it stands 45 mm left, S.Y_POWER)
  dashboard    : clear below the cowl back from the firewall; the cab's inner half width at x is
                 yb(x) - 0.080 at the A posts
  floor        : front Z 0.580..0.585 (S.Z_FLOOR) up to X_STEP_L (left of Y_STEP) / S.X_FLOOR_STEP (right of it,
                 under the tank box of interior.py), load floor Z 0.740..0.745 behind; the opening for the wide
                 tunnel cover reaches Y 0.278 on the right (photos 570418, 570429); open for the tunnel cover (TUN_HOLE_*)
                 from the firewall to X_TUN_END, oval hole for the two fuel pipes at FUEL_HOLE
  tank platform: Z S.Z_TANK_PAN - 0.005..S.Z_TANK_PAN (0.655..0.660) inside the tank box of interior.py, X 1.088..1.692, from
                 the box's inner wall to its outer wall (TANK_BOX_YI / _YO), on skirts down to the floor at the front, rear and
                 outside; the fuel tank's pads stand on it, the pipes pass its oval FUEL_HOLE; under it the transfer case
  fuel filler  : a lid in the right-hand body side behind the door, centre FILLER, with a cup and a
                 hole r 0.030 behind it
  spare wheel  : stud plate face at X = SPARE_CENTER.x + 0.040, six studs on the wheel's PCD
  body mounts  : the rubber cushions are chassis.py's; the body's cross-members end on their tops (BODY_MOUNTS here)
  rear frame   : the rear cross-member fills X 2.935..3.000, Z ..0.669, |Y| < 0.771: the body's lower rear edge
                 and the spare carrier's striker stay above it
"""
import math
import os
import bmesh
import bpy
from mathutils import Matrix, Vector

from carkit import lib, mats
from carkit.lib import Asm
from . import spec as S
from . import chassis as C

mats.PALETTE.setdefault("body_mirror", dict(color=(0.9, 0.9, 0.9), metallic=1.0, roughness=0.01))
mats.PALETTE.setdefault("body_lamp_white", dict(color=(0.86, 0.85, 0.80), roughness=0.22))
mats.PALETTE.setdefault("lamp_red_marker", dict(color=(0.32, 0.004, 0.004), roughness=0.08, transmission=0.55, ior=1.45))   # deep red side marker lens (the shared lamp_red read orange here)
mats.PALETTE.setdefault("body_badge", dict(color=(0.012, 0.012, 0.013), roughness=0.25, coat=0.8))
mats.PALETTE.setdefault("body_cream", dict(color=(0.80, 0.72, 0.48), roughness=0.35, coat=0.4))
mats.PALETTE.setdefault("body_mesh", dict(color=(0.018, 0.018, 0.019), roughness=0.45, coat=0.3,
                                          coat_rough=0.2))
mats.PALETTE.setdefault("body_vinyl", dict(color=(0.045, 0.047, 0.050), roughness=0.62,
                                           bump=(0.18, 500)))
mats.PALETTE.setdefault("body_headlining", dict(color=(0.60, 0.59, 0.54), roughness=0.80,
                                                bump=(0.15, 700)))
mats.PALETTE.setdefault("body_red", dict(color=(0.50, 0.012, 0.015), roughness=0.35, coat=0.6))

BODY = "paint_body"
ROOF = "paint_roof"
G = "body"
SK = 0.004                       # sheet thickness of the skins
SIDES = ((-1, "L", "left"), (1, "R", "right"))

X0 = S.X_NOSE
XF = S.X_FIREWALL
XH = S.X_HOOD_REAR
XR = S.X_BODY_REAR
YB = S.Y_BODY
YF = S.Y_FENDER
YW = S.Y_INNER_WING
ZW = S.Z_WING_TOP
ZC = S.Z_WAIST                   # the crease
X_PAN = 0.490                    # rear edge of the wing's side panel, front edge of the cowl side
# windscreen
X_SCR = 0.875                    # front face of the frame at its base
Z_SCR = S.Z_COWL
RAKE = 0.208
SCR_T = 0.035                    # frame thickness
# doors
X_D0, X_D1 = S.X_DOOR_FRONT + 0.004, S.X_DOOR_REAR - 0.004
Z_D0 = 0.660                     # bottom edge of the doors
Z_SLAB = 1.345                   # top of the door's lower half
Z_DT = 1.832                     # top of the door window frames
R_DOOR = 0.100                   # lower corners
Z_CHECK = 1.078                  # door check strap
DT = 0.045                       # door thickness
JOG = 0.021                      # the window frame's rear edge stands this far ahead of the door's own
# upper body
TUMBLE = (S.Y_BODY - S.Y_ROOF_GUTTER) / (S.Z_GUTTER - ZC)
RC = 0.100                       # plan radius of the rear corners
Y_POST = 0.555                   # half width of the rear door opening
Z_RD0 = 0.705                    # bottom edge of the rear doors
Z_RAIL = 1.836                   # underside of the roof rails over the doors (their hemmed outer edge)
DOOR_ROOF_BOLTS = (1.150, 1.420, 1.690)      # X of the bolts from the rail over the door into the roof
PIN = (1.8235, 0.0215)           # centring pin under the hardtop's front pillar: X, distance inboard of the body side
X_RAIL_F = 1.030                 # front ends of the roof rails
X_TUN_END = 1.443                # rear end of the tunnel opening in the floor
X_STEP_L = 1.460                 # riser to the load floor left of Y_STEP; right of it is the tank well
FUEL_HOLE = (1.122, S.P_FUEL_TANK_OUT[1])      # in the tank platform and in the floor under it; oval: fuel and return pipe pass through one two-hole grommet (chassis.py)
TANK_BOX_X = (1.088, 1.692)                     # inside the tank box of interior.py (front wall X 1.086..1.088, riser at S.X_FLOOR_STEP)
TANK_BOX_YI = lambda x: 0.1675 - 0.2173 * (x - 1.140)   # tank side of the box's inner wall (interior.py TC_YI + 0.002)
TANK_BOX_YO = lambda x: 0.6665 + 0.132 * (x - 1.145)    # inside face of the box's outer wall (interior.py TC_YO - 0.002)
Y_STEP, Y_STEP_F = 0.033, 0.087   # rear and front end of the riser beside the tank;                  # the tank box's inner wall reaches Y 0.046 at its rear end
# edge of the opening for the tunnel cover (interior.py TUN_L / TUN_R, 9..15 mm inside its feet): (X, Y)
TUN_HOLE_L, TUN_HOLE_R = -0.225, ((1.060, 0.278), (X_TUN_END, 0.278))   # the cover is wide and flat on top (570418, 570429)
X_IW = -0.050                    # front end of the inner wheel panels
FILLER = (1.888, 0.978)
# body mounts of chassis.py: (x, |y|, top of the cushion = underside of the body bracket)
BODY_MOUNTS = tuple((x, y, zt) for x, y, _, zt in C.BODY_MOUNTS)
Z_REAR_EDGE = 0.672              # lower edge of the rear panel over the rear cross-member (top 0.669)          # fuel filler lid, right-hand side (x, z)
# headlamps
Y_HL, Z_HL = 0.375, 0.880        # drawing: 750 apart, 880 high


# --------------------------------------------------------------------------
# small helpers
# --------------------------------------------------------------------------
def lerp(a, b, t):
    return a + (b - a) * t


def clamp(t, a=0.0, b=1.0):
    return min(max(t, a), b)


def smooth(t):
    t = clamp(t)
    return t * t * (3 - 2 * t)


def yb(x):
    """Half width of the body at x (below the crease)."""
    return lerp(S.Y_NOSE, YB, clamp((x - X0) / (S.X_TAPER - X0)))


def warp(ob, fn):
    for v in ob.data.vertices:
        v.co = Vector(fn(v.co.x, v.co.y, v.co.z))
    return ob


def side(ob):
    """Move a part built flat at |y| = YB onto the tapering side of the body, leaning in above ZC."""
    return warp(ob, lambda x, y, z: (x, y - math.copysign(YB - yb(x) + max(z - ZC, 0.0) * TUMBLE, y), z))


def _lean(y, z):
    w = clamp((abs(y) - Y_POST) / (YB - RC - Y_POST))
    return y - math.copysign(max(z - ZC, 0.0) * TUMBLE * w, y)


def tilt(ob):
    """Lean the rear of the hardtop inward. The rear door posts stay upright, the panel between
    them and the corner takes up the difference."""
    return warp(ob, lambda x, y, z: (x, _lean(y, z), z))


def rake(ob):
    """Lean a part built upright on the cowl back like the windscreen."""
    return warp(ob, lambda x, y, z: (x + (z - Z_SCR) * RAKE, y, z))


def offset_poly(pts, d, closed=False):
    """Offset a 2D polyline to its LEFT by d (mitred corners)."""
    P = [Vector(p[:2]) for p in pts]
    n = len(P)
    out = []
    for i in range(n):
        t1 = (P[i] - P[i - 1]) if (closed or i > 0) else None
        t2 = (P[(i + 1) % n] - P[i]) if (closed or i < n - 1) else None
        t1 = t1 if t1 is not None and t1.length > 1e-9 else t2
        t2 = t2 if t2 is not None and t2.length > 1e-9 else t1
        t1, t2 = t1.normalized(), t2.normalized()
        n1, n2 = Vector((-t1.y, t1.x)), Vector((-t2.y, t2.x))
        m = n1 + n2
        m = m.normalized() if m.length > 1e-6 else n1
        k = d / max(m.dot(n1), 0.35)
        out.append((P[i].x + m.x * k, P[i].y + m.y * k))
    return out


def inset(pts, d):
    """A closed polygon drawn in by d, whichever way round it is listed."""
    area = sum(pts[i - 1][0] * pts[i][1] - pts[i][0] * pts[i - 1][1] for i in range(len(pts)))
    return offset_poly(pts, d if area > 0 else -d, closed=True)


def wall(name, path, t, z0, z1, **kw):
    """Sheet standing on a plan-view path (x, y), thickness t to the LEFT of the path."""
    kw.setdefault("bevel", 0.0)
    return lib.prism(name, list(path) + list(reversed(offset_poly(path, t))), "XY", z0, z1, **kw)


def grow(quad, g, r):
    """A counter-clockwise polygon grown by g (shrunk if negative) with corners rounded to r + g."""
    return lib.fillet2d(offset_poly(quad, -g, closed=True), max(r + g, 0.004), 6)


def sheet(name, rows, thick=SK, out=(0, 0, 1), **kw):
    """Surface through rows of points (equal counts) with its thickness on the inside.
    `out` tells which way the first face looks from outside."""
    bm = bmesh.new()
    vs = [[bm.verts.new(p) for p in row] for row in rows]
    for a, b in zip(vs[:-1], vs[1:]):
        for j in range(len(a) - 1):
            bm.faces.new((a[j], a[j + 1], b[j + 1], b[j]))
    bm.normal_update()
    bm.faces.ensure_lookup_table()
    if bm.faces[0].normal.dot(Vector(out)) < 0:
        bmesh.ops.reverse_faces(bm, faces=bm.faces[:])
    _thicken(bm, thick)
    kw.setdefault("smooth", 35)
    return _finish(name, bm, **kw)


def _thicken(bm, thick):
    """Give an open surface thickness on the side its normals point away from."""
    bm.normal_update()
    res = bmesh.ops.solidify(bm, geom=bm.faces[:], thickness=thick)
    return res


def _finish(name, bm, mat=None, asm=None, smooth=35, bevel=0.0):
    """obj_from_bm without the normal recalculation (thin shells confuse it)."""
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new(name, me)
    lib.get_col(lib.COLLECTION).objects.link(ob)
    if mat:
        me.materials.append(mats.get(mat))
    me.shade_smooth()
    me.set_sharp_from_angle(angle=math.radians(smooth))
    if bevel > 0:
        m = ob.modifiers.new("Bevel", "BEVEL")
        m.width, m.segments, m.limit_method = bevel, 2, "ANGLE"
        m.angle_limit = math.radians(30)
    if asm is not None:
        asm.add(ob)
    return ob


def skin(ob, keep, thick=SK, smooth=35):
    """Turn a solid into a pressed sheet: keep the faces keep(centre, normal) accepts and give
    them thickness inward."""
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    bm.normal_update()
    dead = [f for f in bm.faces if not keep(f.calc_center_median(), f.normal)]
    bmesh.ops.delete(bm, geom=dead, context="FACES")
    _thicken(bm, thick)
    bm.to_mesh(ob.data)
    bm.free()
    ob.data.shade_smooth()
    ob.data.set_sharp_from_angle(angle=math.radians(smooth))
    return ob


def slice_mesh(ob, axis, values):
    """Cut a mesh along planes so that a warp has vertices to move inside big flat faces."""
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    for v in values:
        co, no = [0, 0, 0], [0, 0, 0]
        co[axis], no[axis] = v, 1
        bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], plane_co=co, plane_no=no)
    bm.to_mesh(ob.data)
    bm.free()
    return ob


def bevel_box(name, lo, hi, rounds, **kw):
    """Solid box with chosen edges rounded. rounds = [(pred(a, b), radius, segments), ...] where
    pred gets the two end points of an edge; they are applied one after another."""
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    lo, hi = Vector(lo), Vector(hi)
    bm.transform(Matrix.Translation((lo + hi) / 2) @ Matrix.Diagonal((*(hi - lo), 1)))
    for pred, r, seg in rounds:
        es = [e for e in bm.edges if pred(e.verts[0].co, e.verts[1].co)]
        bmesh.ops.bevel(bm, geom=es, offset=r, offset_type="OFFSET", segments=seg, profile=0.5,
                        affect="EDGES", clamp_overlap=True)
    kw.setdefault("bevel", 0.0)
    return lib.obj_from_bm(name, bm, **kw)


def on(**kw):
    idx = {"x": 0, "y": 1, "z": 2}
    return lambda a, b: all(abs(a[idx[k]] - v) < 1e-5 and abs(b[idx[k]] - v) < 1e-5
                            for k, v in kw.items())


def cbox(x0, x1, y0, y1, z0, z1):
    return lib.box("cut", x0, x1, y0, y1, z0, z1, bevel=0.0)


def ccyl(p0, p1, r, seg=32):
    return lib.cyl("cut", p0, p1, r, seg=seg)


def cprism(pts, plane, d0, d1):
    return lib.prism("cut", pts, plane, d0, d1, bevel=0.0)


def strip_along(name, pts, ring, ref, **kw):
    """Loft a small cross-section along an (x, z) polyline. ring = [(n_offset, y), ...] with
    n = the polyline's normal pointing away from the point `ref`."""
    secs = []
    for i, (x, z) in enumerate(pts):
        a = pts[max(i - 1, 0)]
        b = pts[min(i + 1, len(pts) - 1)]
        t = Vector((b[0] - a[0], b[1] - a[1])).normalized()
        n = Vector((-t.y, t.x))
        if n.dot(Vector((x - ref[0], z - ref[1]))) < 0:
            n = -n
        secs.append([(x + n.x * off, y, z + n.y * off) for off, y in ring])
    return lib.loft(name, secs, **kw)


def strip_plan(name, path, ring, **kw):
    """Loft a cross-section along a plan-view path (x, y). ring = [(n_offset, z), ...] with
    n = the path's LEFT normal."""
    secs = []
    for i, (x, y) in enumerate(path):
        a = path[max(i - 1, 0)]
        b = path[min(i + 1, len(path) - 1)]
        t = Vector((b[0] - a[0], b[1] - a[1])).normalized()
        n = Vector((-t.y, t.x))
        secs.append([(x + n.x * off, y + n.y * off, z) for off, z in ring])
    return lib.loft(name, secs, **kw)


def plan_points(path, d, dists):
    """Points d to the LEFT of a plan-view path, at the given distances along it (metres; negative = from its end)."""
    P = [Vector(p[:2]) for p in offset_poly(path, d)]
    arc = [0.0]
    for a, b in zip(P, P[1:]):
        arc.append(arc[-1] + (b - a).length)
    out = []
    for u in dists:
        u = clamp(u if u >= 0 else arc[-1] + u, 0.0, arc[-1])
        k = max(1, next((i for i, v in enumerate(arc) if v >= u), len(arc) - 1))
        out.append(P[k - 1].lerp(P[k], (u - arc[k - 1]) / max(arc[k] - arc[k - 1], 1e-9)))
    return [(q.x, q.y) for q in out]


def m6(name, pts, z, up, length, asm=None, r=0.0050, h=0.0032):
    """Hexagon-headed M6 screws with a pressed washer, standing on the plane z; up = +1: heads above it, shanks below."""
    obs = []
    for x, y in pts:
        obs.append(lib.cyl("b", (x, y, z), (x, y, z + up * 0.0010), 0.0075, seg=18, mat="zinc"))
        obs.append(lib.cyl("b", (x, y, z + up * 0.0010), (x, y, z + up * h), r, seg=6, mat="zinc", smooth=None))
        obs.append(lib.cyl("b", (x, y, z), (x, y, z - up * length), 0.0029, seg=10, mat="zinc"))
    return lib.join(name, obs, asm=asm)


def bolt_holes(ob, pts, z0, z1, r=0.0036):
    lib.boolean_cut(ob, [ccyl((x, y, z0), (x, y, z1), r, seg=12) for x, y in pts])


def _font(*names):
    for n in names:
        for d in ("/System/Library/Fonts/Supplemental/", "/Library/Fonts/",
                  "/usr/share/fonts/truetype/liberation/"):
            if os.path.exists(d + n):
                return bpy.data.fonts.load(d + n, check_existing=True)
    return None


def _text_bm(body, size, depth, font=None, spacing=1.0, offset=0.0):
    """Raised lettering as a bmesh lying in the XY plane, centred on the origin."""
    cu = bpy.data.curves.new("body_txt", "FONT")
    if font is not None:
        cu.font = font
    cu.space_character = spacing
    cu.body = body
    cu.size = size
    cu.extrude = depth / 2
    cu.offset = offset
    cu.align_x = "CENTER"
    cu.align_y = "CENTER"
    ob = bpy.data.objects.new("body_txt", cu)
    bpy.context.scene.collection.objects.link(ob)
    dg = bpy.context.evaluated_depsgraph_get()
    dg.update()
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    bpy.data.objects.remove(ob)
    bpy.data.curves.remove(cu)
    bm = bmesh.new()
    bm.from_mesh(me)
    bpy.data.meshes.remove(me)
    return bm


def mir(pts, sy):
    return [(sy * p[0], p[1]) for p in pts]


def open_sheet(name, bm, out, thick=SK, **kw):
    """Merge an open surface held in bm, turn its normals so that face 0 looks along `out`, thicken."""
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=2e-5)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.normal_update()
    bm.faces.ensure_lookup_table()
    if bm.faces[0].normal.dot(Vector(out)) < 0:
        bmesh.ops.reverse_faces(bm, faces=bm.faces[:])
    _thicken(bm, thick)
    kw.setdefault("smooth", 35)
    return _finish(name, bm, **kw)


def grid(bm, rows):
    vs = [[bm.verts.new(p) for p in row] for row in rows]
    for a, b in zip(vs[:-1], vs[1:]):
        for j in range(len(a) - 1):
            bm.faces.new((a[j], a[j + 1], b[j + 1], b[j]))


def mesh_net(name, x, y0, y1, z0, z1, py=0.0262, pz=0.0152, w=0.0018, t=0.0016, inside=None, **kw):
    """Expanded-metal mesh in the plane x: diamonds py wide and pz high with narrow joints (close-up of the 1976 museum truck)."""
    bm = bmesh.new()

    def bar(a, b):
        a, b = Vector(a), Vector(b)
        d = (b - a).normalized()
        n = Vector((-d.y, d.x)) * (w / 2)
        ring = [a - n, b - n, b + n, a + n]
        lo = [bm.verts.new((x, p.x, p.y)) for p in ring]
        hi = [bm.verts.new((x + t, p.x, p.y)) for p in ring]
        bm.faces.new(lo)
        bm.faces.new(hi[::-1])
        for i in range(4):
            j = (i + 1) % 4
            bm.faces.new((lo[i], hi[i], hi[j], lo[j]))

    n_z = int(round((z1 - z0) / (pz / 2)))               # every row is a zigzag that touches the next one, two rows make a diamond
    pz = (z1 - z0) / n_z
    n_y = int(round((y1 - y0) / (py / 2)))
    hy = (y1 - y0) / n_y
    for k in range(n_z + 1):
        zc = z0 + k * pz
        up = lambda i: zc + (pz if (i + k) % 2 else 0.0)
        for i in range(n_y):
            ya = y0 + i * hy
            za, zb = up(i), up(i + 1)
            if max(za, zb) > z1 + 1e-6 or (inside and not inside(ya + hy / 2, (za + zb) / 2)):
                continue
            bar((ya, za), (ya + hy * 0.10, za))
            bar((ya + hy * 0.10, za), (ya + hy, zb))
    return lib.obj_from_bm(name, bm, smooth=None, **kw)


def _grown_bm(bm, by, depth, step=0.00025):
    """The flat lettering in bm made fatter by `by` all round, with round corners. Blender's own curve offset leaves
    spikes where strokes meet, so the outline is read off a map of distances to the letters."""
    import numpy as np
    top = max(v.co.z for v in bm.verts)
    bmesh.ops.triangulate(bm, faces=[f for f in bm.faces if len(f.verts) > 3])
    cap = {f for f in bm.faces if all(v.co.z > top - 1e-6 for v in f.verts)}
    seg = np.array([[*e.verts[0].co.xy, *e.verts[1].co.xy] for e in bm.edges if sum(f in cap for f in e.link_faces) == 1])
    tri = np.array([[v.co.xy[:] for v in f.verts] for f in cap])
    lo = seg.reshape(-1, 2).min(0) - 2 * by; hi = seg.reshape(-1, 2).max(0) + 2 * by
    nx, ny = (int(q) + 2 for q in (hi - lo) / step)
    X, Y = np.meshgrid(lo[0] + np.arange(nx) * step, lo[1] + np.arange(ny) * step, indexing="ij")
    D = np.full((nx, ny), 9.0)
    for x0, y0, x1, y1 in seg:                       # only the grid points near each stretch of the outline
        i0, i1 = (int(((q) - lo[0]) / step) for q in (min(x0, x1) - 1.6 * by, max(x0, x1) + 1.6 * by))
        j0, j1 = (int(((q) - lo[1]) / step) for q in (min(y0, y1) - 1.6 * by, max(y0, y1) + 1.6 * by))
        w = np.s_[max(i0, 0):i1 + 2, max(j0, 0):j1 + 2]
        dx, dy = x1 - x0, y1 - y0
        t = np.clip(((X[w] - x0) * dx + (Y[w] - y0) * dy) / max(dx * dx + dy * dy, 1e-18), 0, 1)
        D[w] = np.minimum(D[w], np.hypot(X[w] - x0 - t * dx, Y[w] - y0 - t * dy))
    for a, b, c in tri:
        q = np.array((a, b, c)); i0, j0 = ((q.min(0) - lo) / step).astype(int); i1, j1 = ((q.max(0) - lo) / step).astype(int) + 2
        w = np.s_[max(i0, 0):i1, max(j0, 0):j1]
        s = [(e[0] - d[0]) * (Y[w] - d[1]) - (e[1] - d[1]) * (X[w] - d[0]) for d, e in ((a, b), (b, c), (c, a))]
        D[w][(np.minimum.reduce(s) >= 0) | (np.maximum.reduce(s) <= 0)] = 0
    # marching squares: every crossing of a grid edge is a point, cells join them in pairs
    F = D - by; nxt = {}
    def cut(i, j, k, l):
        t = F[i, j] / (F[i, j] - F[k, l]); return (lo[0] + (i + (k - i) * t) * step, lo[1] + (j + (l - j) * t) * step)
    P = {}
    I = F < 0
    mixed = I[:-1, :-1].astype(int) + I[1:, :-1] + I[1:, 1:] + I[:-1, 1:]
    for i, j in zip(*np.nonzero((mixed > 0) & (mixed < 4))):
        ring = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)]
        outs, ins = [], []
        for a, b in zip(ring, ring[1:] + ring[:1]):
            if I[a] != I[b]:
                key = (min(a, b), max(a, b)); P[key] = cut(*key[0], *key[1])
                (outs if I[a] else ins).append(key)
        if len(outs) == 2 and not I[ring[0]]:
            ins = ins[::-1] if outs[0][0] > outs[1][0] else ins
        for a, b in zip(outs, ins):
            nxt[a] = b
    cu = bpy.data.curves.new("grown", "CURVE"); cu.dimensions = "2D"; cu.fill_mode = "BOTH"; cu.extrude = depth / 2
    while nxt:
        a0, k = nxt.popitem(); loop = [P[a0]]
        while k != a0:
            loop.append(P[k]); k = nxt.pop(k)
        q = np.array(loop); area = abs(np.sum(q[:, 0] * np.roll(q[:, 1], 1) - q[:, 1] * np.roll(q[:, 0], 1))) / 2
        if area < 6e-7: continue                     # pinholes between strokes
        q = q[::2]
        sp = cu.splines.new("POLY"); sp.points.add(len(q) - 1); sp.use_cyclic_u = True
        for v, (x, y) in zip(sp.points, q): v.co = (x, y, 0, 1)
    ob = bpy.data.objects.new("grown", cu); bpy.context.scene.collection.objects.link(ob)
    dg = bpy.context.evaluated_depsgraph_get(); dg.update()
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    bpy.data.objects.remove(ob); bpy.data.curves.remove(cu)
    out = bmesh.new(); out.from_mesh(me); bpy.data.meshes.remove(me)
    return out


def letters(name, text, width, depth, font, frame, spacing=1.0, height=None, grow_by=0.0, **kw):
    """Raised lettering scaled to a width (and height). frame(u, v, n) maps text axes to the car.
    grow_by fattens the strokes by that much all round: the backing plate of a script badge."""
    bm = _text_bm(text, 0.1, depth, font, spacing)
    us = [v.co.x for v in bm.verts]
    vs = [v.co.y for v in bm.verts]
    cu, cv = (min(us) + max(us)) / 2, (min(vs) + max(vs)) / 2
    k = width / (max(us) - min(us))
    kv = height / (max(vs) - min(vs)) if height else k
    if grow_by:
        for v in bm.verts:
            v.co = ((v.co.x - cu) * k, (v.co.y - cv) * kv, v.co.z)
        flat = bm
        bm = _grown_bm(flat, grow_by, depth)
        flat.free()
        cu = cv = 0.0
        k = kv = 1.0
    for v in bm.verts:
        v.co = Vector(frame((v.co.x - cu) * k, (v.co.y - cv) * kv, v.co.z + depth / 2))
    kw.setdefault("smooth", 30)
    return lib.obj_from_bm(name, bm, **kw)


BOLD = ("Arial Black.ttf", "Arial Bold.ttf", "LiberationSans-Bold.ttf")
SCRIPT = ("SignPainter.ttc", "Brush Script.ttf", "SnellRoundhand.ttc", "Arial Bold Italic.ttf", "LiberationSans-BoldItalic.ttf")


# --------------------------------------------------------------------------
# bonnet: crowned, edges falling to a level seam, raised middle with an air slot at the front
# --------------------------------------------------------------------------
def z_seam(x):
    return lerp(S.Z_BONNET_FRONT, S.Z_BONNET_REAR, (x - X0) / (XH - X0))


def _ramp(x):
    return smooth((x - X0) / 0.085)


def hood_half(x):
    return yb(x) + 0.006


def hood_z(x, y, p=3.0):
    """Top of the bonnet: a crowned shell (a superellipse across) that rises steadily from the nose to the
    cowl, and on it the raised middle: its front edge is a crease 85 mm behind the nose, its sides run out
    toward the cowl. Every term only grows toward the rear faster than the raised part dies away, so the
    surface has no hollows."""
    u = clamp(abs(y) / hood_half(x))
    s = (1 - u ** p) ** (1 / p)
    nose = 1 - (1 - clamp((x - X0) / 0.12)) ** 2.6
    h = 0.004 + 0.078 * nose + 0.100 * clamp((x - X0 - 0.06) / (XH - X0 - 0.06))
    t = clamp((x - X0 - 0.085) / 0.75)
    yc, w = 0.375 + 0.045 * t, 0.040 + 0.170 * t
    r = _ramp(x)
    bul = 0.032 * r * (1 - smooth((x - X0 - 0.085) / 0.95)) * (1 - smooth((abs(y) - yc + w) / w))
    lip = 0.044 * (1 - r) * (1 - smooth((abs(y) - 0.185) / 0.095))
    rib = 0.0020 * r * (1 - smooth((x - X0 - 0.30) / 0.45)) * (1 - smooth((abs(y) - 0.020) / 0.012))
    return z_seam(x) + h * s + bul + lip + rib


PSI = [0.4, 1.2, 2.6, 4.5] + [7 + 83.0 * k / 42 for k in range(43)]


def half_us(p=3.0):
    """Edge -> centre line: dense at the edge, and even steps where the raised part has its sides."""
    us = [abs(math.cos(math.radians(a))) ** (2 / p) for a in PSI]
    us = [u for u in us if u > 0.93] + [0.93 - 0.93 * k / 62 for k in range(63)]
    return sorted(set(us), reverse=True)


def across(x, p=3.0, skirt=0.008):
    """One full section (y, z), left edge -> right edge, with a short upright edge."""
    h = hood_half(x)
    half = [(h, z_seam(x) - skirt)] + [(h * u, hood_z(x, h * u, p)) for u in half_us(p)]
    half[-1] = (0.0, half[-1][1])
    return [(-y, z) for y, z in half] + [(y, z) for y, z in reversed(half[:-1])]


def under(name, xa, xb, ya, yb_, d0=0.026, d1=0.0045, n=30, **kw):
    """Box section following the underside of the bonnet, d1..d0 below its lowest place across the section
    (the skin once let the front cross member through where it dips beside the raised middle)."""
    secs = []
    for k in range(n + 1):
        if abs(yb_ - ya) > abs(xb - xa):
            y = lerp(ya, yb_, k / n)
            low = min(hood_z(lerp(xa, xb, i / 8), y) for i in range(9))
            z = lambda x: min(hood_z(x, y), low + 0.002)
            secs.append([(xa, y, z(xa) - d1), (xb, y, z(xb) - d1), (xb, y, z(xb) - d0), (xa, y, z(xa) - d0)])
        else:
            x = lerp(xa, xb, k / n)
            secs.append([(x, ya, hood_z(x, ya) - d1), (x, yb_, hood_z(x, yb_) - d1),
                         (x, yb_, hood_z(x, yb_) - d0), (x, ya, hood_z(x, ya) - d0)])
    return lib.loft(name, secs, **kw)


def build_bonnet():
    a = Asm("body_bonnet", "Bonnet", G, out=(-0.2, 0, 1), info={
        "Material": "Pressed steel",
        "Hinges": "Two, at the cowl",
        "Latches": "One on each side",
    })
    xs = [X0 - 0.002, X0 + 0.003, X0 + 0.008, X0 + 0.015, X0 + 0.024, X0 + 0.034, X0 + 0.045, X0 + 0.056, X0 + 0.066, X0 + 0.076,
          X0 + 0.086, X0 + 0.098, X0 + 0.112, X0 + 0.13, X0 + 0.15, X0 + 0.18, X0 + 0.22, X0 + 0.27]
    xs += [lerp(X0 + 0.27, XH - 0.003, k / 16) for k in range(1, 17)]
    first = across(X0)
    rows = [[(X0 - 0.007, y, z - 0.013) for y, z in first], [(X0 - 0.007, y, z - 0.005) for y, z in first]]
    rows += [[(x, y, z) for y, z in across(max(x, X0))] for x in xs]
    bm = bmesh.new()
    grid(bm, rows)
    open_sheet("bonnet_skin", bm, (-1, 0, 0), mat=BODY, asm=a, smooth=50)

    ribs = [under("r", X0 + 0.070, 0.655, -0.028, 0.028, n=14, d1=0.003)]
    ribs += [under("r", x - 0.022, x + 0.022, s * 0.030, s * 0.44) for x in (X0 + 0.110, 0.10, 0.60) for s in (-1, 1)]
    lib.join("bonnet_bracing", [set_paint(r) for r in ribs], asm=a)
    # air slot: black mesh set back under the raised front lip
    xm = X0 + 0.0005                                          # right behind the lip: the radiator's cap is next
    ys = [-0.262 + 0.524 * k / 24 for k in range(25)]
    zb = S.Z_BONNET_FRONT - 0.002
    pl = lib.prism("m", [(ys[0], zb), (ys[-1], zb)] + [(y, hood_z(xm, y) - 0.005) for y in reversed(ys)], "YZ",
                   xm + 0.0015, xm + 0.0035, mat="body_mesh", bevel=0.0)
    net = mesh_net("m", xm - 0.0001, -0.255, 0.255, zb + 0.0005, hood_z(xm, 0.0) - 0.006, mat="body_mesh", inside=lambda y, z: z < hood_z(xm, y) - 0.013)
    lib.join("bonnet_air_slot_mesh", [pl, net], asm=a)
    # louvres pressed into the rear shoulders, eight a side
    for sy, sn, _ in SIDES:
        lv = []
        for k in range(8):
            x = 0.352 + 0.0265 * k
            secs, gap = [], []
            for j in range(9):
                t = j / 8
                y = sy * hood_half(x) * lerp(0.70, 0.885, t)
                e = math.sin(math.pi * (0.08 + 0.84 * t)) ** 0.5
                f = lambda dx, dz: (x + dx, y + sy * dz * 0.35, hood_z(x + dx, y) + dz)
                secs.append([f(-0.010, -0.002), f(-0.004, 0.0045 * e), f(0.005, 0.0075 * e), f(0.0075, 0.0065 * e),
                             f(0.0075, -0.002)])
                gap.append([f(0.0070, 0.0002), f(0.0070, 0.0055 * e), f(0.0082, 0.0050 * e), f(0.0082, 0.0002)])
            lv.append(lib.loft("l", secs, mat=BODY, smooth=45))
            lib.loft(f"bonnet_louvre_gap_{sn}_{k}", gap, mat="body_mesh", asm=a)
        lib.join(f"bonnet_louvres_{sn}", lv, asm=a)
    xs_, zs = X0 + 0.016, S.Z_BONNET_FRONT + 0.034
    lib.tube("bonnet_striker", [(xs_, -0.018, zs), (xs_, -0.018, zs - 0.030), (xs_, 0.018, zs - 0.030),
                                (xs_, 0.018, zs)], 0.0035, fillet=0.008, seg=8, mat="zinc", asm=a)

    h = Asm("body_bonnet_hinges", "Bonnet hinges", G, parent=a, out=(0.3, 0, 1))
    for k, y in enumerate((-0.330, 0.330)):                   # long pointed leaves, two screws each, knuckle over the gap (5354, photos)
        hz = lambda x, yy: hood_z(min(x, XH), yy) if x < XH else cowl_z(x, yy)
        for nm, xa, xb in (("bonnet", XH - 0.105, XH - 0.006), ("cowl", XH + 0.056, XH + 0.006)):
            q = [(xa, y, 0.010), (lerp(xa, xb, 0.55), y - 0.027, 0.03), (xb, y - 0.029, 0.003), (xb, y + 0.029, 0.003), (lerp(xa, xb, 0.55), y + 0.027, 0.03)]
            lf = lib.prism(f"{nm}_hinge_leaf_{k}", lib.fillet2d(q, n=5), "XY", 0.0004, 0.0038, mat=BODY, asm=h, bevel=0.0008)
            warp(lf, lambda x, yy, z: (x, yy, z + hz(x, yy)))
            lib.join(f"{nm}_hinge_screws_{k}", [lib.cyl("s", (x, yy, hz(x, yy) + 0.0035), (x, yy, hz(x, yy) + 0.0058), 0.0050, seg=14, edge=0.0008, mat="zinc")
                                                for x, yy in ((lerp(xa, xb, 0.30), y), (lerp(xa, xb, 0.72), y - 0.013), (lerp(xa, xb, 0.72), y + 0.013))],
                     asm=h)
        zk = hood_z(XH, y) + 0.0085
        lib.cyl(f"bonnet_hinge_knuckle_{k}", (XH, y - 0.026, zk), (XH, y + 0.026, zk), 0.0085, seg=18, edge=0.0015, mat=BODY, asm=h)
        lib.cyl(f"bonnet_hinge_pin_{k}", (XH, y - 0.029, zk), (XH, y + 0.029, zk), 0.0045, seg=12, mat="zinc", asm=h)

    lt = Asm("body_bonnet_latches", "Bonnet side latches", G, parent=a, out=(0, 0, 1), info={
        "Type": "Over-centre hook, one each side",
    })
    for sy, sn, _ in SIDES:
        x = X0 + 0.125
        zb = z_seam(x)
        yo = lambda d: sy * (yb(x) + d)
        # on the bonnet a riveted fastener with its lever, on the side panel the catch the spring hook pulls on (53305, 53506)
        lib.box(f"latch_base_{sn}", x - 0.011, x + 0.011, yo(0.0013), yo(0.0073), zb - 0.074, zb - 0.040, mat="chrome", asm=lt, bevel=0.002)
        lib.tube(f"latch_catch_{sn}", [(x, yo(0.004), zb - 0.056), (x, yo(0.015), zb - 0.066), (x, yo(0.024), zb - 0.055)], 0.0050, fillet=0.008, seg=12,
                 mat="chrome", asm=lt)
        lib.tube(f"latch_tee_{sn}", [(x - 0.019, yo(0.016), zb - 0.050), (x - 0.008, yo(0.018), zb - 0.056), (x + 0.008, yo(0.018), zb - 0.056),
                                     (x + 0.019, yo(0.016), zb - 0.050)], 0.0045, fillet=0.008, seg=10, mat="chrome", asm=lt)
        lib.tube(f"latch_link_{sn}", [(x, yo(0.018), zb - 0.054), (x, yo(0.018), zb + 0.012)], 0.0048, seg=12, mat="chrome", asm=lt)
        lib.prism(f"latch_lever_{sn}", lib.fillet2d([(x - 0.013, zb + 0.004, 0.004), (x + 0.013, zb + 0.004, 0.004), (x + 0.010, zb + 0.052, 0.008),
                                                     (x - 0.010, zb + 0.052, 0.008)], n=4), "XZ", yo(0.010), yo(0.021), mat="chrome", asm=lt, bevel=0.003)
        lib.prism(f"latch_bracket_{sn}", lib.fillet2d([(x - 0.017, zb + 0.004, 0.002), (x + 0.017, zb + 0.004, 0.002), (x + 0.014, zb + 0.030, 0.008),
                                                       (x - 0.014, zb + 0.030, 0.008)], n=3), "XZ", yo(0.0035), yo(0.0105), mat="zinc", asm=lt, bevel=0.001)
        lib.cyl(f"latch_pin_{sn}", (x - 0.018, yo(0.0145), zb + 0.020), (x + 0.018, yo(0.0145), zb + 0.020), 0.0048, seg=12, mat="zinc", asm=lt)

    build_screen_rests(a)

    p = Asm("body_bonnet_prop", "Bonnet prop rod", G, parent=a, out=(0, 0, -1))
    yp = 0.415
    pts = [(x, yp, hood_z(x, yp) - 0.034) for x in (-0.24, -0.06, 0.12, 0.30)]
    lib.tube("prop_rod", pts, 0.004, seg=8, mat="zinc", asm=p)
    for nm, (x, y, z) in (("prop_pivot", pts[0]), ("prop_clip", pts[-1])):
        lib.box(nm, x - 0.010, x + 0.010, y - 0.008, y + 0.008, z - 0.006, z + 0.030, mat=BODY, asm=p, bevel=0.001)


def build_screen_rests(bonnet):
    """What holds the windscreen folded onto the bonnet (cars from 1975 on). A stamped strip on two feet with two windows in it, low in front,
    a rubber block on its high rear end; ahead of it a clamp: pressed base on two bolts, rod in a barrel, two-horned claw.
    Shape: hj 60's photo of the pair (IH8MUD, 24 Dec 2026), a 1975 car close up (thread 227350, post 11) and photo 570376 of the 1978 car.
    Place and sizes: side view 570382 against the louvres, front view 570375 against the hinges, about 3 mm either way."""
    r = Asm("body_bonnet_rests", "Windscreen rests", G, parent=bonnet, out=(0, 0, 1), info={
        "Function": "Hold the windscreen when it is folded down onto the bonnet",
        "Type": "Stamped bracket with a rubber block, and a clamp with a claw",
        "Fixing": "Bracket on two bolts, clamp on two",
    })
    t, hw = 0.0030, 0.0235
    for k, yc in enumerate((-0.250, 0.250)):
        lay = lambda ob: warp(ob, lambda x, y, z: (x, y, z + hood_z(x, y)))         # built on a flat plane, laid on the crowned bonnet
        h = t / 2 + 0.0004
        line = lib.fillet3d([(0.3460, 0, h), (0.3680, 0, h), (0.3620, 0, 0.0345)], 0.0045, 5)[:-1]        # rear foot and leg
        line += lib.fillet3d([(0.3650, 0, 0.0180), (0.3620, 0, 0.0345), (0.3405, 0, 0.0345), (0.3300, 0, 0.0265), (0.3080, 0, 0.0232)], 0.0040, 5)[1:-1]
        line += lib.fillet3d([(0.3190, 0, 0.0249), (0.3080, 0, 0.0232), (0.2835, 0, 0.0195), (0.2835, 0, h), (0.3070, 0, h)], 0.0078, 7)[1:]      # shelf, curl, front foot
        line = [Vector(p) for p in line]
        secs = []
        for i, p in enumerate(line):
            d = (line[min(i + 1, len(line) - 1)] - line[max(i - 1, 0)]).normalized()
            n = Vector((-d.z, 0, d.x)) * t / 2
            e = min((p - line[0]).length, (p - line[-1]).length)
            w = hw - 0.004 * (1 - min(e / 0.004, 1.0)) if i in (0, len(line) - 1) else hw
            secs.append([(p.x + n.x, yc - w, p.z + n.z), (p.x + n.x, yc + w, p.z + n.z), (p.x - n.x, yc + w, p.z - n.z), (p.x - n.x, yc - w, p.z - n.z)])
        br = lib.loft(f"screen_rest_bracket_{k}", secs, mat=BODY, smooth=40)
        win = lambda xa, xb, wa, wb, z0, z1: lib.prism("c", lib.fillet2d([(xa, yc - wa, 0.005), (xb, yc - wb, 0.005), (xb, yc + wb, 0.005), (xa, yc + wa, 0.005)], n=5),
                                                      "XY", z0, z1, bevel=0.0)
        lib.boolean_cut(br, [win(0.2700, 0.3100, 0.0105, 0.0105, 0.0075, 0.0400), win(0.3190, 0.3385, 0.0090, 0.0130, 0.0100, 0.0500)]
                        + [lib.cyl("c", (x, yc, -0.01), (x, yc, 0.0060), 0.0034, seg=16) for x in (0.2965, 0.3530)])
        r.add(lay(br))
        r.add(lay(lib.box(f"screen_rest_pad_{k}", 0.3365, 0.3728, yc - 0.0280, yc + 0.0280, 0.0335, 0.0525, mat="rubber", bevel=0.004)))
        for m, x in enumerate((0.2965, 0.3530)):
            z = hood_z(x, yc) + 0.0004 + t
            lib.join(f"screen_rest_bolt_{k}{m}", [lib.cyl("w", (x, yc, z + 0.0002), (x, yc, z + 0.0016), 0.0075, seg=22, mat="zinc"),
                                                 lib.cyl("h", (x, yc, z + 0.0016), (x, yc, z + 0.0056), 0.0056, seg=6, mat="zinc", smooth=None),
                                                 lib.cyl("s", (x, yc, z - 0.0130), (x, yc, z + 0.0016), 0.0029, seg=12, mat="zinc")], asm=r)
        # clamp base: a thin plate pressed up into a hood over the eye of the rod
        tb, half, secs = 0.0022, 0.0285, []
        N = 32
        for i in range(N + 1):
            u = -half * math.cos(math.pi * i / N)
            a_ = abs(u)
            xf = 0.1980 + 0.0130 * smooth((a_ - 0.0060) / 0.0195)
            xr = 0.2320 - 0.0050 * smooth((a_ - 0.0090) / 0.0110)
            end = clamp((half - a_) / 0.0080)
            c = 0.0080 * (1 - math.sqrt(max(0.0, 1 - (1 - end) ** 2)))
            xf, xr = xf + c * 0.98, xr - c * 0.98
            ridge = (1 - smooth(a_ / 0.0165))
            f = lambda x: 0.0110 * ridge * smooth((x - 0.2010) / 0.0270)
            xs = [lerp(xf, xr, j / 12) for j in range(13)]
            secs.append([(x, yc + u, f(x) + 0.0004 + tb) for x in xs] + [(x, yc + u, f(x) + 0.0004) for x in reversed(xs)])
        base = lib.loft(f"screen_clamp_base_{k}", secs, mat="steel_brushed", smooth=40)
        r.add(lay(base))
        xb = 0.2175
        for m, d in enumerate((-0.0205, 0.0205)):
            z = hood_z(xb, yc + d) + 0.0004 + tb
            lib.join(f"screen_clamp_bolt_{k}{m}", [lib.cyl("h", (xb, yc + d, z + 0.0002), (xb, yc + d, z + 0.0042), 0.0058, seg=6, mat="zinc", smooth=None),
                                                  lib.cyl("s", (xb, yc + d, z - 0.0130), (xb, yc + d, z + 0.0010), 0.0029, seg=12, mat="zinc")], asm=r)
        # rod, barrel and claw, resting above the bracket
        p0 = Vector((0.2270, yc, hood_z(0.2270, yc) + 0.0070))
        p1 = Vector((0.3130, yc, hood_z(0.3130, yc) + 0.0425))
        e_ = (p1 - p0).normalized()
        n_ = Vector((-e_.z, 0, e_.x))
        L = (p1 - p0).length
        q = lambda s_, dy=0.0, dn=0.0: p0 + e_ * s_ + Vector((0, dy, 0)) + n_ * dn
        claw = []
        for i in range(25):
            s_ = -1 + i / 12
            m = abs(s_)
            c = q(L + 0.0030 - 0.0100 * m * m, 0.0312 * s_, -0.0015 * m * m)
            ra, rn = lerp(0.0078, 0.0040, m ** 0.7), lerp(0.0056, 0.0034, m ** 0.7)
            tx = Vector((0, 1, 0)) - e_ * (0.0200 / 0.0312 * m * (1 if s_ > 0 else -1))       # the horn runs square to its own arc
            tx.normalize()
            ax = (e_ - tx * e_.dot(tx)).normalized()
            claw.append([c + ax * ra * math.cos(2 * math.pi * j / 18) + n_ * rn * math.sin(2 * math.pi * j / 18) for j in range(18)])
        lib.join(f"screen_clamp_{k}", [
            lib.cyl("c", q(0.0), q(0.0260), 0.0030, seg=14, mat="steel_brushed"),
            lib.lathe("c", [(0.0, 0.0), (0.0040, 0.0), (0.0055, 0.0015), (0.0055, L - 0.0230), (0.0062, L - 0.0215), (0.0062, L - 0.0180), (0.0, L - 0.0180)],
                      origin=q(0.0210), axis=e_, seg=24, mat="steel_brushed", smooth=40),
            lib.cyl("c", q(L - 0.0060, 0.0, 0.0040), q(L - 0.0060, 0.0, 0.0072), 0.0020, seg=12, mat="steel_brushed"),
            lib.loft("c", claw, mat="steel_brushed", smooth=60)], asm=r)


def set_paint(ob, mat=BODY):
    if not ob.data.materials:
        ob.data.materials.append(mats.get(mat))
    return ob


# --------------------------------------------------------------------------
# front wings: a thin crowned shelf with a rolled edge, open underneath, its rear leg running
# down to the sill; with it the side panel under the bonnet and the inner wheel panel
# --------------------------------------------------------------------------
WING_PATH = [(X0 + 0.012, 0.784, 0), (X0 - 0.006, 0.838, 0.055), (-0.165, ZW, 0.170), (0.405, ZW, 0.230), (0.782, 0.446, 0)]


def wing_path():
    pts = [p for p in _fillet_path(WING_PATH)]
    out = [pts[0]]
    for a, b in zip(pts[:-1], pts[1:]):                       # no long steps: the width changes along it
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.05))
        out += [(lerp(a[0], b[0], k / n), lerp(a[1], b[1], k / n)) for k in range(1, n + 1)]
    return out


def _fillet_path(pts, n=8):
    """Round the corners of an open polyline [(x, z, r), ...]."""
    out = [pts[0][:2]]
    for i in range(1, len(pts) - 1):
        p = Vector(pts[i][:2])
        a, b = Vector(pts[i - 1][:2]) - p, Vector(pts[i + 1][:2]) - p
        la, lb = a.length, b.length
        a, b = a.normalized(), b.normalized()
        half = a.angle(b) / 2
        d = min(pts[i][2] / math.tan(half), la * 0.49, lb * 0.49)
        p0, p1 = p + a * d, p + b * d
        for k in range(n + 1):
            t = k / n
            q = p0 * (1 - t) ** 2 + p * 2 * t * (1 - t) + p1 * t ** 2
            out.append((q.x, q.y))
    out.append(pts[-1][:2])
    return out


def wing_top(x):
    """Height of the shelf at x (front part)."""
    P = wing_path()
    for a, b in zip(P[:-1], P[1:]):
        if a[0] <= x <= b[0] and b[0] > a[0]:
            return lerp(a[1], b[1], (x - a[0]) / (b[0] - a[0]))
    return ZW


X_FLAMP, Y_FLAMP = X0 + 0.030, 0.6575          # drawing: 1315 between the front turn signals


# front tyre at full steering lock (axles.py LOCK_IN 28.7, LOCK_OUT 25.5 deg: stops of the track rod ahead of the axle, photo 570433; king pins upright through (0, +-0.560, 0.370); tyre
# dia 0.740, width 0.202; 52 mm up to the bump stop: chassis agent, 20.12.2026). The panels round the front wheel are notched just
# clear of the tyre swept between the locks at any height up to the bump stop.
LOCK_IN, LOCK_OUT, Y_KP, Z_HUB, R_TYRE, HW_TYRE, BUMP, LOCK_GAP = 28.7, 25.5, 0.560, 0.370, 0.370, 0.101, 0.052, 0.012


def lock_cutter(sy, yfaces, x0, x1, z0, z1, step=0.004):
    """XZ prism (along Y) over the region of the panel plane(s) yfaces(x) -> |y| list that the steered tyre reaches, grown by LOCK_GAP."""
    ang = [math.radians(a) for a in [-LOCK_OUT + 1.5 * k for k in range(int((LOCK_IN + LOCK_OUT) / 1.5) + 1)] + [LOCK_IN]]
    ang = [sy * -a for a in ang]                         # left wheel: -25.5 (outer) .. +32 (inner); mirrored on the right
    cs = [(math.cos(a), math.sin(a)) for a in ang]
    rs = 0.040                                           # shoulder radius of the tyre section

    def inside(x, y, z):
        for c, s_ in cs:
            dx, dy = x, y - sy * Y_KP                    # back to the straight-ahead wheel
            lx, ly = c * dx + s_ * dy, -s_ * dx + c * dy
            u = abs(ly + sy * Y_KP - sy * S.Y_WHEEL)
            if u > HW_TYRE:
                continue
            rr = R_TYRE - rs + math.sqrt(max(rs * rs - max(0.0, u - (HW_TYRE - rs)) ** 2, 0.0)) if u > HW_TYRE - rs else R_TYRE
            for dz in (0.0, BUMP / 2, BUMP):
                if lx * lx + (z - Z_HUB - dz) ** 2 <= rr * rr:
                    return True
        return False
    top = {}
    n = int((x1 - x0) / step) + 1
    for i in range(n):
        x = x0 + i * step
        z = z1
        while z >= z0:
            if any(inside(x, sy * y, z) for y in yfaces(x)):
                top[x] = z
                break
            z -= step
    if not top:
        return None
    m = LOCK_GAP
    xs = sorted(top)
    pts = []
    for k in range(int((xs[-1] - xs[0] + 2 * m) / step) + 1):
        x = xs[0] - m + k * step
        e = max((top[q] + math.sqrt(max(m * m - (x - q) ** 2, 0.0)) for q in xs if abs(x - q) <= m), default=None)
        if e is not None:
            pts.append((x, e))
    poly = [(pts[0][0], z0 - 0.10)] + pts + [(pts[-1][0], z0 - 0.10)]
    ys = [y for x in (x0, x1) for y in yfaces(x)]
    return cprism(poly, "XZ", *sorted((sy * (min(ys) - 0.02), sy * (max(ys) + 0.02))))


def build_wing(sy, sn, side_):
    a = Asm(f"body_wing_{sn}", f"Front wing, {side_}", G, out=(-0.3, sy, 0.2), info={
        "Shape": "Thin shelf, open underneath",
        "Fixing": "Bolted to the bib and the cowl",
    })
    P = wing_path()
    rows = []
    dist = 0.0
    arc, raw = [0.0], []
    for i, (x, z) in enumerate(P):
        p, q = P[max(i - 1, 0)], P[min(i + 1, len(P) - 1)]
        t = Vector((q[0] - p[0], q[1] - p[1])).normalized()
        raw.append(Vector((-t.y, t.x)))                        # outward: forward at the nose, up on top
        if i:
            arc.append(arc[-1] + math.hypot(x - P[i - 1][0], z - P[i - 1][1]))

    def normal(i):
        """Outward direction averaged over the path: the lip hangs 70 mm below it and would fold up in tight corners."""
        n, N = Vector((0.0, 0.0)), 24
        for k in range(N + 1):
            u, w = arc[i] + 0.11 * (2 * k / N - 1), 1 - abs(2 * k / N - 1)
            j = max(1, next((m for m, v in enumerate(arc) if v >= u), len(arc) - 1))
            n += w * raw[j - 1].lerp(raw[j], clamp((u - arc[j - 1]) / max(arc[j] - arc[j - 1], 1e-9)))
        return n.normalized()

    for i, (x, z) in enumerate(P):
        n = normal(i)
        if i:
            dist += math.hypot(x - P[i - 1][0], z - P[i - 1][1])
        c = max(0.0, 0.17 - dist) / 0.17
        yo = YF - 0.080 * (1 - math.sqrt(max(1 - c * c, 0.0)))  # outer corner rounded in plan at the nose
        yi = yb(x) + 0.0003
        f = 0.12 + 0.88 * smooth(dist / 0.21)                   # the rolled edge runs out at the nose
        R = 0.052 * f
        prof = [(yi, 0.0), (lerp(yi, yo, 0.25), 0.0050), (lerp(yi, yo, 0.50), 0.0050), (yo - R, 0.0)]
        prof += [(yo - R + R * math.sin(b), -R + R * math.cos(b)) for b in (math.radians(15 * k) for k in range(1, 7))]
        prof += [(yo, -0.064 * f), (yo - 0.003, -0.070 * f), (yo - 0.014, -0.072 * f)]
        rows.append([(x + n.x * d, sy * y, z + n.y * d) for y, d in prof])
    bm = bmesh.new()
    grid(bm, rows)
    bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], plane_co=(0, 0, S.Z_SILL - 0.002), plane_no=(0, 0, -1),
                           clear_outer=True)                  # the leg ends level with the sill
    sh = open_sheet(f"wing_{sn}", bm, (-1, 0, 0), mat=BODY, thick=0.003, smooth=50)
    zl = wing_top(X_FLAMP)
    lib.boolean_cut(sh, [ccyl((X_FLAMP, sy * Y_FLAMP, zl - 0.06), (X_FLAMP, sy * Y_FLAMP, zl + 0.06), 0.013, seg=20)])
    sh.data.set_sharp_from_angle(angle=math.radians(50))
    a.add(sh)

    # fig. 53-53: the fender (53801/53802) is the shelf with the inner panels; the upright panel under the hood that carries the
    # badge (53303/53304) is a part of its own, bolted to it
    pn_ = Asm(f"body_wing_panel_{sn}", f"Front fender side panel, {side_}", G, parent=a, out=(0, -0.35 * sy, 1), info={
        "Fixing": "Bolted to the fender, the radiator surround and the cowl",
        "Carries": "The Land Cruiser badge",
    })
    # side panel under the bonnet, and below the shelf the inner panel round the wheel
    xf = X0 + 0.050
    zt = lambda x: z_seam(x) - 0.011
    wsp = side(lib.prism(f"wing_side_panel_{sn}", [(xf, 0.700), (xf + 0.020, 0.700), (-0.200, 0.795), (X_IW, 0.795), (X_IW, 0.895), (X_PAN - 0.0015, 0.895),
                                                   (X_PAN - 0.0015, zt(X_PAN)), (xf, zt(xf))], "XZ", sy * (YB - SK), sy * YB, mat=BODY,
                         asm=pn_, bevel=0.001))
    # fig. 53-53: the fender's own inner panel runs from the front end to the cowl, with one narrow arch near the front (closed by the
    # splash guard) and a second one behind it. The second one is where the steered tyre comes (LOCK_*, lock_cutter); heights by eye
    wif = lib.prism(f"wing_inner_front_{sn}", lib.fillet2d([(xf + 0.004, 0.600, 0.006), (-0.235, 0.600, 0.006), (-0.235, 0.800, 0.040), (-0.052, 0.800, 0.040), (-0.052, 0.640, 0.006),
                                                            (0.012, 0.640, 0.006), (0.012, 0.886, 0.006), (xf + 0.004, 0.886, 0.006)], n=6), "XZ",
                    *sorted((sy * (YB + 0.0003), sy * (YB + 0.0033))), mat=BODY, asm=a, bevel=0.0008)
    side(wif)
    wip = lib.prism(f"wing_inner_panel_{sn}", lib.fillet2d([(X_IW, 0.670, 0), (0.062, 0.670, 0.006), (0.062, 0.805, 0.055), (0.175, 0.805, 0.090), (0.345, 0.670, 0.030),
                                                            (XF - 0.003, 0.670, 0), (XF - 0.003, 0.895, 0), (X_IW, 0.895, 0)], n=8), "XZ",
                    sy * YW, sy * (YW + SK), mat=BODY, asm=a, bevel=0.001)
    for ob, yf_, xa, xb in ((wsp, lambda x: (yb(x) - SK, yb(x)), xf, X_PAN), (wip, lambda x: (YW, YW + SK), X_IW, XF)):
        c = lock_cutter(sy, yf_, xa, xb, 0.660, 0.900)
        if c is not None:
            n0 = len(ob.data.vertices)
            lib.boolean_cut(ob, [c])
            if len(ob.data.vertices) > n0 + 4:
                print(f"[fender] the steered tyre still reaches {ob.name}")
    led = lib.prism(f"wing_inner_ledge_{sn}", [(X_IW, sy * YW), (X_PAN - 0.002, sy * YW), (X_PAN - 0.002, sy * (yb(X_PAN) - SK)),
                                         (X_IW, sy * (yb(X_IW) - SK))], "XY", 0.892, 0.895, mat=BODY, asm=a, bevel=0.0)
    sp = lib.box(f"wing_splash_panel_{sn}", X_PAN - 0.004, X_PAN, sy * (YW + SK), sy * (yb(X_PAN) - SK), 0.670, 0.892, mat=BODY,
            asm=a, bevel=0.0)
    if sy < 0:
        # leads of the two vacuum switching valves (ancillaries.py): through the ledge, back along its underside, into the cowl side
        gx, gy, gz = 0.321, -0.583, 0.895
        lib.boolean_cut(led, [ccyl((gx, gy, gz - 0.02), (gx, gy, gz + 0.02), 0.0060, seg=20)])
        lib.boolean_cut(sp, [ccyl((X_PAN - 0.02, gy - 0.006, 0.874), (X_PAN + 0.02, gy - 0.006, 0.874), 0.0070, seg=20)])
        lw = [lib.tube("w", [(gx + d, gy, gz + 0.0021), (gx + d, gy, gz - 0.012), (gx + 0.030, gy - 0.004 + d, 0.874 + d * 0.4), (X_PAN + 0.030, gy - 0.006 + d, 0.874 + d * 0.4)], 0.0020,
                       seg=8, fillet=0.010, mat="rubber_hose") for d in (-0.0022, 0.0022)]
        lib.join("wing_valve_leads", lw + [lib.box("w", X_PAN + 0.028, X_PAN + 0.050, gy - 0.013, gy + 0.001, 0.868, 0.880, mat="plastic_white", bevel=0.001)], asm=a)
        lib.join("wing_valve_lead_grommets", [
            lib.ring("g", (gx, gy, gz - 0.0032), (gx, gy, gz - 0.0050), 0.0095, 0.0046, seg=20, mat="rubber"),
            lib.ring("g", (gx, gy, gz - 0.0034), (gx, gy, gz), 0.0059, 0.0046, seg=20, mat="rubber"),
            lib.ring("g", (X_PAN - 0.0060, gy - 0.006, 0.874), (X_PAN - 0.0041, gy - 0.006, 0.874), 0.0105, 0.0046, seg=20, mat="rubber"),
            lib.ring("g", (X_PAN - 0.0042, gy - 0.006, 0.874), (X_PAN + 0.0002, gy - 0.006, 0.874), 0.0069, 0.0046, seg=20, mat="rubber"),
            lib.ring("g", (X_PAN + 0.0001, gy - 0.006, 0.874), (X_PAN + 0.0020, gy - 0.006, 0.874), 0.0105, 0.0046, seg=20, mat="rubber")], asm=a)
    # flange the bonnet's edge rests above
    fl = [(x, sy * (yb(x) - SK)) for x in (xf, 0.0, X_PAN - 0.002)]
    lib.prism(f"wing_top_flange_{sn}", fl + [(x, y - sy * 0.018) for x, y in reversed(fl)], "XY", zt(xf) - 0.003, zt(xf),
              mat=BODY, asm=pn_, bevel=0.0)

    # the hood closes on a rubber strip inside the panel's upper edge: no daylight through the joint
    side(lib.prism(f"wing_hood_strip_{sn}", [(xf + 0.004, zt(xf) - 0.010), (X_PAN - 0.004, zt(X_PAN) - 0.010), (X_PAN - 0.004, zt(X_PAN) + 0.008), (xf + 0.004, zt(xf) + 0.008)], "XZ",
                   *sorted((sy * (YB - SK - 0.0028), sy * (YB - SK - 0.0003))), mat="rubber", asm=pn_, bevel=0.0))

    # 53752 with its retainer 53752A (fig. 53-53, five screws 91656-40618 a side): a rubber sheet on the wheel side that closes the
    # arch over the damper tower, with a slot for the tower; outline after the figure, size after the opening it covers
    sg = Asm(f"body_splash_guard_{sn}", f"Fender splash guard, {side_}", G, parent=a, out=(0, sy, -0.4), info={
        "Material": "Rubber, held by a steel retainer",
        "Fixing": "Five screws",
        "Function": "Keeps water and mud from the wheel out of the engine bay",
    })
    go = lib.fillet2d([(-0.258, 0.606, 0.006), (-0.258, 0.826, 0.020), (-0.030, 0.826, 0.020), (-0.030, 0.640, 0.006),
                       (-0.070, 0.640, 0.004), (-0.088, 0.772, 0.030), (-0.160, 0.772, 0.030), (-0.172, 0.606, 0.004)], n=6)
    side(lib.prism(f"splash_guard_rubber_{sn}", go, "XZ", *sorted((sy * (YB + 0.0035), sy * (YB + 0.0065))), mat="rubber", asm=sg, bevel=0.0008))
    ro = [(-0.2465, 0.622), (-0.2465, 0.8135), (-0.0415, 0.8135), (-0.0415, 0.656)]
    side(lib.prism(f"splash_guard_retainer_{sn}", lib.fillet2d(offset_poly(ro, 0.0075), 0.020, 5) + list(reversed(lib.fillet2d(offset_poly(ro, -0.0075), 0.020, 5))), "XZ",
                   *sorted((sy * (YB + 0.0066), sy * (YB + 0.0082))), mat="steel_dark", asm=sg, bevel=0.0004))
    bl = []
    for x, z in ((-0.2465, 0.640), (-0.2465, 0.745), (-0.1440, 0.8135), (-0.0415, 0.760), (-0.0415, 0.672)):
        bl.append(lib.cyl("b", (x, sy * (YB + 0.0082), z), (x, sy * (YB + 0.0093), z), 0.0072, seg=18, mat="zinc"))
        bl.append(lib.cyl("b", (x, sy * (YB + 0.0093), z), (x, sy * (YB + 0.0123), z), 0.0049, seg=6, mat="zinc", smooth=None))
    side(lib.join(f"splash_guard_screws_{sn}", bl, asm=sg))

    bd = Asm(f"body_badge_{sn}", f"Land Cruiser badge, {side_}", G, parent=pn_, out=(0, sy, 0))
    fr = lambda cx, cz: (lambda u, v, n: (cx - sy * u, sy * (YB + n), cz + v))
    # TOYOTA on a small framed plate, the script in heavy brush letters on a black backing (photo 9 of the 1978 car)
    xc, zc = 0.175, 1.023                  # script centre 1.021: 52-65 mm under the bonnet's lower edge, 50-54 mm over the flare (570382, 570383)
    tx = xc + sy * 0.085
    for nm, g, d0, d1, mt in (("edge", 0.0020, 0.0, 0.0030, "body_badge"), ("plate", 0.0, 0.0030, 0.0036, "steel_brushed")):
        side(lib.prism(f"badge_{nm}_{sn}", lib.rect2d(tx - 0.0275 - g, tx + 0.0275 + g, zc - 0.0070 - g, zc + 0.0070 + g, 0.0018 + g, 3), "XZ", sy * (YB + d0),
                       sy * (YB + d1), mat=mt, asm=bd, bevel=0.0))
    side(letters(f"badge_toyota_{sn}", "TOYOTA", 0.049, 0.0008, _font("Arial Bold.ttf", "LiberationSans-Bold.ttf"), lambda u, v, n: fr(tx, zc)(u, v, n + 0.0034),
                 1.05, height=0.0095, mat="body_badge", asm=bd))
    sx = xc - sy * 0.027
    side(letters(f"badge_script_back_{sn}", "Land Cruiser", 0.168, 0.0034, _font(*SCRIPT), fr(sx, zc - 0.002), 1.0, height=0.033, grow_by=0.0016,
                 mat="body_badge", asm=bd))
    side(letters(f"badge_script_{sn}", "Land Cruiser", 0.168, 0.0016, _font(*SCRIPT), lambda u, v, n: fr(sx, zc - 0.002)(u, v, n + 0.0032), 1.0, height=0.033,
                 mat="steel_brushed", asm=bd))

    lc = Asm(f"body_lamps_F_{sn}", f"Front lamp unit, {side_}", G, parent=a, out=(-0.2, 0, 1), info={
        "Upper Lens": "Clear, parking lamp",
        "Lower Lens": "Amber, direction indicator",
        "Mounting": "On a rubber foot on top of the wing",
    })
    cy, cz, w, h = sy * Y_FLAMP, zl + 0.099, 0.073, 0.059
    xl = X_FLAMP - 0.030                                      # joint between housing and lens
    lib.lathe(f"lamp_F_foot_{sn}", [(0.0, -0.004), (0.034, -0.004), (0.033, 0.006), (0.022, 0.022), (0.020, 0.040), (0.0, 0.040)],
              origin=(X_FLAMP, cy, zl), axis=(-0.12, 0, 1), seg=28, mat="rubber", asm=lc, smooth=50)
    lib.cyl(f"lamp_F_stud_{sn}", (X_FLAMP, cy, zl - 0.030), (X_FLAMP, cy, zl + 0.012), 0.008, seg=14, mat="zinc", asm=lc)
    lib.ring(f"lamp_F_nut_{sn}", (X_FLAMP, cy, zl - 0.024), (X_FLAMP, cy, zl - 0.014), 0.018, 0.0082, seg=6, mat="zinc", asm=lc,
             smooth=None)
    # 81511 housing: full section in front, drawn in towards the back (fig. 81-51, photo 16)
    secs = []
    for x, f, r in ((xl, 1.0, 0.010), (xl + 0.044, 0.97, 0.014), (xl + 0.056, 0.90, 0.018), (xl + 0.062, 0.78, 0.018)):
        secs.append([(x, cy + u * f, cz + v * f) for u, v in lib.fillet2d([(-w, -h, r), (w, -h, r), (w - 0.004, h, r), (-w + 0.004, h, r)], n=5)])
    lib.loft(f"lamp_F_housing_{sn}", secs, mat="plastic_black", asm=lc, smooth=35)
    lib.box(f"lamp_F_reflector_{sn}", xl - 0.004, xl + 0.001, cy - w + 0.006, cy + w - 0.006, cz - h + 0.004, cz + h - 0.004,
            mat="reflector", asm=lc, bevel=0.0)
    # 81512 lens: clear upper third, the amber part stands 5 mm further out; a grid on both, a screw in every corner
    zs = cz + 0.020
    wt, ws = w - 0.004, w - 0.0026
    park = lib.prism("k", [(cy + u, v) for u, v in lib.fillet2d([(-ws, zs + 0.0006, 0.001), (ws, zs + 0.0006, 0.001), (wt, cz + h, 0.009), (-wt, cz + h, 0.009)], n=5)],
                     "YZ", xl - 0.025, xl, mat="lamp_clear", bevel=0.003, bevel_seg=3)
    turn = lib.prism("k", [(cy + u, v) for u, v in lib.fillet2d([(-w, cz - h, 0.009), (w, cz - h, 0.009), (ws, zs - 0.0006, 0.002), (-ws, zs - 0.0006, 0.002)], n=5)],
                     "YZ", xl - 0.030, xl, mat="lamp_amber", bevel=0.003, bevel_seg=3)
    zp, zt = (zs + cz + h) / 2, (zs + cz - h) / 2
    lib.join(f"lamp_F_lens_park_{sn}", [park, lens_grid("k", (xl - 0.025, cy, zp), (0, -1, 0), (0, 0, 1), w - 0.012, (cz + h - zs) / 2 - 0.005, "lamp_clear")], asm=lc)
    lib.join(f"lamp_F_lens_turn_{sn}", [turn, lens_grid("k", (xl - 0.030, cy, zt), (0, -1, 0), (0, 0, 1), w - 0.010, (zs - cz + h) / 2 - 0.006, "lamp_amber")], asm=lc)
    # 81518 side marker: an amber lens in a raised rim on the outer side of the housing
    ym = cy + sy * w * 0.985
    ms = lib.rect2d(xl + 0.005, xl + 0.043, cz - 0.030, cz + 0.030, 0.006)
    lib.prism(f"lamp_F_side_rim_{sn}", inset(ms, -0.0035), "XZ", *sorted((ym - sy * 0.003, ym + sy * 0.0055)), holes=[ms], mat="plastic_black", asm=lc, bevel=0.001)
    sl = lib.prism("k", inset(ms, 0.0003), "XZ", *sorted((ym - sy * 0.003, ym + sy * 0.0085)), mat="lamp_amber", bevel=0.002, bevel_seg=3)
    lib.join(f"lamp_F_lens_side_{sn}", [sl, lens_grid("k", (xl + 0.024, ym + sy * 0.0085, cz), (-sy, 0, 0), (0, 0, 1), 0.015, 0.026, "lamp_amber")], asm=lc)
    scr = []
    for u in (-1, 1):
        for x, z in ((xl - 0.0250, cz + h - 0.0115), (xl - 0.0300, cz - h + 0.0115)):
            c = Vector((x, cy + u * (w - 0.0145), z))
            scr.append(lib.cyl("k", c + Vector((0.001, 0, 0)), c - Vector((0.0016, 0, 0)), 0.0042, seg=18, edge=0.0006, mat="zinc"))
            scr.append(lib.box("k", c.x - 0.0018, c.x - 0.0014, c.y - 0.0027, c.y + 0.0027, c.z - 0.0004, c.z + 0.0004, mat="plastic_black", bevel=0.0))
            scr.append(lib.box("k", c.x - 0.0018, c.x - 0.0014, c.y - 0.0004, c.y + 0.0004, c.z - 0.0027, c.z + 0.0027, mat="plastic_black", bevel=0.0))
    lib.join(f"lamp_F_screws_{sn}", scr, asm=lc)


# --------------------------------------------------------------------------
# bib (radiator surround) with bezel, grille and headlamps
# --------------------------------------------------------------------------
X_BIB_R = X0 + 0.008
Z_BIB_T = S.Z_BONNET_FRONT - 0.004
Z_BIB_B = 0.628                  # bottom edge (photo 8: 0.632)
RAD_X = X0 + 0.019                # front face of the radiator's side flanges (ancillaries.py) ...
RAD_BOLTS = (0.317, (0.740, 0.834, 0.928))   # ... and its mounting bolts: |Y|, heights
# The bezel (53111), its grille and the slots below: read off photos of an all-original 1976 US truck, landcruiserhm.com museum no. 52 (pictures
# 001 from the front, 004, 018 close-up), scaled by the headlamps (750 apart); 1002 x 253 and the screws agree with the 1978 truck's front photo
BZ = 0.030                       # how far the bezel stands out
R_BEZEL = 0.1265                 # its outline: half circles round the lamps
BEZEL_SCREW = (0.295, 0.1175)    # its four screws from the middle: |Y|, |Z|
MESH = (0.2400, 0.076)           # half width (at the top corners) and height of the grille opening
Z_OPEN = -0.014                  # its middle is lower than the lamps (15 mm on photo 001, 14 on the 1978 truck)
SLOT = (0.1755, 0.7035, 0.0995, 0.0252)     # slots below the bezel: |Y|, Z, half width and height


def stadium(cy, cz, half, r, n=28, d=None):
    """Half circles joined by straight edges; d (how far inside the bezel's outline) makes the straight edges go round the bezel's screws."""
    ys = {0.0}
    for k in range(-20, 21):
        ys |= {s * BEZEL_SCREW[0] + 0.001 * k for s in (-1, 1)}
    edge = R_BEZEL - BEZEL_SCREW[1]

    def dent(y):
        if d is None or d < 0.006:
            return 0.0
        e, rho = abs(abs(y) - BEZEL_SCREW[0]), 0.0110 + d - 0.0128
        q = edge + math.sqrt(max(0.0, rho * rho - e * e))
        h = max(0.0, 0.0045 - abs(q - d)) / 0.0045 if e < rho + 0.004 else 0.0
        return max(0.0, max(q, d) + h * h * 0.0045 / 4 - d)
    ys = sorted(ys)
    return ([(cy + half + r * math.cos(t), cz + r * math.sin(t)) for t in (math.radians(-90 + 180.0 * k / n) for k in range(n + 1))] +
            [(cy + y, cz + r - dent(y)) for y in reversed(ys)] +
            [(cy - half + r * math.cos(t), cz + r * math.sin(t)) for t in (math.radians(90 + 180.0 * k / n) for k in range(n + 1))] +
            [(cy + y, cz - r + dent(y)) for y in ys])


def grille_opening(g=0.0, n=20, m=6, r=0.006):
    """Opening between the headlamps: its ends are hollowed round the lamps (narrowest level with them), wider at the bottom, corners rounded."""
    zc = MESH[1] - r
    wave = lambda z, end, wide: 0.230 + wide * 0.5 * (1.0 - math.cos(math.pi * (z + Z_OPEN) / (end + Z_OPEN)))
    at = lambda z: g + (wave(z, zc, 0.0100) if z > -Z_OPEN else wave(z, -zc, 0.0170))
    q = r + g
    half = [(at(-zc) - q + q * math.sin(t), -zc - q * math.cos(t)) for t in (math.pi / 2 * k / m for k in range(m))]
    half += [(at(z), z) for z in (lerp(-zc, zc, k / n) for k in range(n + 1))]
    half += [(at(zc) - q + q * math.cos(t), zc + q * math.sin(t)) for t in (math.pi / 2 * k / m for k in range(1, m + 1))]
    return [(y, Z_HL + Z_OPEN + z) for y, z in half] + [(-y, Z_HL + Z_OPEN + z) for y, z in reversed(half)]


def pressed(name, loops, thick, **kw):
    """A pressed sheet facing -X: every loop is a list of (outline, x) from its free edge to the flat face, the last rings are filled across."""
    bm, rims = bmesh.new(), []
    for rows in loops:
        rings = [[bm.verts.new((x, y, z)) for y, z in ring] for ring, x in rows]
        for p, q in zip(rings[:-1], rings[1:]):
            for k in range(len(p)):
                bm.faces.new((p[k], p[(k + 1) % len(p)], q[(k + 1) % len(p)], q[k]))
        rims += [bm.edges.get((rings[-1][k], rings[-1][(k + 1) % len(rings[-1])])) for k in range(len(rings[-1]))]
    flat = bmesh.ops.triangle_fill(bm, use_beauty=True, use_dissolve=False, edges=rims, normal=(-1, 0, 0))["geom"]
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.normal_update()
    if next(f for f in flat if isinstance(f, bmesh.types.BMFace)).normal.x > 0:
        bmesh.ops.reverse_faces(bm, faces=bm.faces[:])
    _thicken(bm, thick)
    kw.setdefault("smooth", 40)
    return _finish(name, bm, **kw)


def rounded_path(pts, n=5):
    """An open line [(d, h, radius)] with its corners rounded."""
    out = [pts[0][:2]]
    for (ax, ay, _), (bx_, by_, r), (cx, cy, _) in zip(pts, pts[1:], pts[2:]):
        b = Vector((bx_, by_))
        u, w = Vector((ax, ay)) - b, Vector((cx, cy)) - b
        ang = u.angle(w)
        t = r / math.tan(ang / 2)
        assert t < min(u.length, w.length), ("corner too round", bx_, by_, t, u.length, w.length)
        c = b + (u.normalized() + w.normalized()).normalized() * (r / math.sin(ang / 2))
        p, q = b + u.normalized() * t - c, b + w.normalized() * t - c
        for k in range(n + 1):
            v = p.lerp(q, k / n).normalized() * r + c
            out.append((v.x, v.y))
    return out + [pts[-1][:2]]


def build_bib():
    a = Asm("body_bib", "Bib (radiator surround)", G, out=(-1, 0, 0), info={
        "Function": "Carries the grille and headlamps",
        "Headlamps": "Two 7-inch round sealed beams",
    })
    yn = S.Y_NOSE
    half = [(yn, Z_BIB_T), (yn, 0.790), (yn - 0.012, 0.758), (0.368, Z_BIB_B)]
    outline = [(y, z) for y, z in half] + [(-y, z) for y, z in reversed(half)]
    ob = lib.prism("bib_panel", outline, "YZ", X0, X0 + 0.049, mat=BODY, bevel=0.0)
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    es = [e for e in bm.edges if all(abs(v.co.x - X0) < 1e-5 for v in e.verts) and len(e.link_faces) == 2
          and e.calc_face_angle(0) > 0.5 and not all(v.co.z > Z_BIB_T - 1e-4 for v in e.verts)]
    bmesh.ops.bevel(bm, geom=es, offset=0.011, offset_type="OFFSET", segments=4, profile=0.5, affect="EDGES")
    bm.to_mesh(ob.data)
    bm.free()
    skin(ob, lambda c, n: n.x < -0.05 or (n.x < 0.5 and abs(c.y) > 0.36 and n.z < 0.5))
    ys_, zs_, hs_, vs_ = SLOT
    slots = [(s * ys_, zs_) for s in (-1, 1)]
    pill = lambda d: lib.rect2d(-0.3445 + d, 0.3445 - d, zs_ - 0.0300 + d, zs_ + 0.0300 - d, 0.0275 - d, 8)
    cut = [ccyl((X0 - 0.02, s * Y_HL, Z_HL), (X0 + 0.03, s * Y_HL, Z_HL), 0.0955, seg=48) for s in (-1, 1)]
    cut += [cprism(grille_opening(0.012), "YZ", X0 - 0.02, X0 + 0.03), cprism(pill(0.0), "YZ", X0 - 0.02, X0 + 0.03)]
    lib.boolean_cut(ob, cut)
    # points all over the flat face: on the web page its shading runs from point to point, long triangles gave dark wedges round the bezel
    slice_mesh(ob, 1, [0.025 * k for k in range(-20, 21)])
    slice_mesh(ob, 2, [Z_HL + 0.0125 + 0.025 * k for k in range(-9, 7)])
    a.add(warp(ob, lambda x, y, z: (x, y + math.copysign(yb(x) - yn, y) if abs(y) > 0.48 else y, z)))
    # one long pressed recess with both slots in it, their edges turned in; black mesh behind them
    slot = lambda y, d: lib.rect2d(y - hs_ - d, y + hs_ + d, zs_ - vs_ - d, zs_ + vs_ + d, 0.0190 + d, 6)
    edge = [(0.0, X0 + 0.0105), (0.0, X0 + 0.0068), (0.0004, X0 + 0.0054), (0.0013, X0 + 0.0045), (0.0026, X0 + 0.0041)]
    pressed("bib_slot_recess", [[(pill(d), x) for d, x in ((0.0, X0 + 0.0001), (0.0004, X0 + 0.0008), (0.0012, X0 + 0.0030), (0.0017, X0 + 0.0038), (0.0021, X0 + 0.0041))]]
            + [[(slot(y, d), x) for d, x in edge] for y, _ in slots], 0.0012, mat=BODY, asm=a)
    for k, (y, z) in enumerate(slots):
        mesh_net(f"bib_slot_mesh_{k}", X0 + 0.0110, y - hs_ - 0.004, y + hs_ + 0.004, z - vs_ - 0.003, z + vs_ + 0.003, mat="body_mesh", asm=a)
    # 53152 "hinge, radiator cover support" (photos 8, 41 and 63 of the 1978 car): a leaf with two bolts on the cover, a barrel with a pin just
    # below the cover's lower edge and a forked foot that reaches back onto the top flange of the frame's first cross-member (chassis.py Z_CM1,
    # X_CM1), two bolts down through it. Heights measured on photo 8 from the headlamps (750 apart, 880 high): foot's underside at Z 0.5785,
    # pin 0.613, bolts 0.654, top 0.667
    xh_, zh_, zf_, xr_, xb_ = X0 - 0.0020, 0.613, 0.5785, -0.350, -0.367
    lib.join("bib_support_hinge", [
        lib.prism("g", lib.rect2d(-0.040, 0.040, 0.612, 0.667, 0.010), "YZ", X0 - 0.0045, X0 - 0.0002, mat=BODY, bevel=0.0012),
        lib.cyl("g", (xh_, -0.0365, zh_), (xh_, 0.0365, zh_), 0.0080, seg=24, edge=0.001, mat=BODY)], asm=a)
    ear = lib.fillet2d([(xh_ - 0.0125, zf_), (xr_, zf_), (xr_, zf_ + 0.010), (xh_ + 0.0115, zh_ + 0.004), (xh_ + 0.004, zh_ + 0.0105), (xh_ - 0.004, zh_ + 0.0105), (xh_ - 0.0125, zh_ + 0.002)], 0.003, 3)
    lib.join("bib_support_foot", [lib.prism("g", ear, "XZ", y0_, y0_ + 0.005, mat=BODY, bevel=0.001) for y0_ in (-0.0425, 0.0375)]
             + [lib.box("g", xh_ - 0.0125, xr_, -0.0425, 0.0425, zf_, zf_ + 0.005, mat=BODY, bevel=0.0012),
                lib.cyl("g", (xh_, -0.0515, zh_), (xh_, 0.0515, zh_), 0.0062, seg=20, edge=0.0015, mat=BODY)], asm=a)
    lib.box("bib_support_shim", -0.388, xr_ - 0.002, -0.040, 0.040, zf_ - 0.0014, zf_ - 0.0001, mat="zinc", bevel=0.0, asm=a)   # 53154
    lib.bolt_circle("bib_support_bolts", (X0 - 0.0045, 0, 0.654), (-1, 0, 0), 0.027, 2, 0.0062, 0.004, mat="zinc", asm=a, phase=math.pi / 2)
    lib.bolt_circle("bib_support_foot_bolts", (xb_, 0, zf_ + 0.005), (0, 0, 1), 0.021, 2, 0.0058, 0.004, mat="zinc", asm=a, phase=math.pi / 2)
    lib.bolt_circle("bib_support_foot_nuts", (xb_, 0, 0.5729), (0, 0, -1), 0.021, 2, 0.0064, 0.007, mat="zinc", asm=a)
    # radiator support: two uprights the radiator's side flanges bolt to, tied across
    zb, zt = Z_BIB_B + 0.002, Z_BIB_T - 0.004
    by, bzs = RAD_BOLTS
    fr = []
    for s in (-1, 1):
        ya, yb_ = sorted((s * 0.286, s * 0.350))
        fr.append(lib.prism("f", lib.rect2d(ya, yb_, zb, zt, 0.004), "YZ", X_BIB_R, RAD_X,
                            holes=[lib.circle2d(s * by, z, 0.0048, 12) for z in bzs], mat=BODY, bevel=0.0015))
    fr += [lib.box("f", X_BIB_R, RAD_X - 0.004, -0.286, 0.286, z0, z1, mat=BODY, bevel=0.0015)
           for z0, z1 in ((zb, 0.662), (1.043, zt))]
    fr = lib.join("bib_radiator_frame", fr, asm=a)
    bz = Asm("body_bezel", "Headlamp bezel", G, parent=a, out=(-1, 0, 0), info={
        "Shape": "Oval ends round the headlamps, grille between them",
        "Colour": "White on every body colour",
    })
    # a pressed plate: a flat flange all round that the screws go through, a step up to the raised face, a dent in the step at every screw,
    # wide round edges at the lamps and a tighter one at the grille
    lip = rounded_path([(0.0, 0.0012, 0), (0.0, 0.0120, 0.0028), (0.0128, 0.0120, 0.0035), (0.0182, BZ, 0.0042), (0.0216, BZ, 0)])
    well = lambda r, n, low: [(0.0, X0 - low)] + [(r * (1 - math.cos(t)), X0 - BZ + r * (1 - math.sin(t))) for t in (math.pi / 2 * k / n for k in range(n + 1))] + [(r + 0.0010, X0 - BZ)]
    pressed("bezel", [[(stadium(0.0, Z_HL, Y_HL, R_BEZEL - d, d=d), X0 - h) for d, h in lip]]
            + [[(lib.circle2d(s * Y_HL, Z_HL, 0.0965 + d, 72), x) for d, x in well(0.0070, 6, 0.0070)] for s in (-1, 1)]
            + [[(grille_opening(d), x) for d, x in well(0.0050, 5, 0.0010)]], 0.0012, mat=ROOF, asm=bz)
    xs_ = X0 - 0.0120
    scr = []
    for sy_, sz_ in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
        y, z = sy_ * BEZEL_SCREW[0], Z_HL + sz_ * BEZEL_SCREW[1]
        scr.append(lib.lathe("s", [(0.0, 0.0), (0.0050, 0.0), (0.0050, 0.0008), (0.0043, 0.0021), (0.0026, 0.0029), (0.0, 0.0031)], origin=(xs_, y, z), axis=(-1, 0, 0),
                             seg=20, mat=ROOF, smooth=50))
        scr += [lib.box("s", xs_ - 0.0033, xs_ - 0.0020, y - a_, y + a_, z - b_, z + b_, mat="steel_dark", bevel=0.0) for a_, b_ in ((0.0024, 0.0005), (0.0005, 0.0024))]
    lib.join("bezel_screws", scr, asm=bz)

    gr = Asm("body_grille", "Radiator grille", G, parent=a, out=(-1, 0, 0), info={
        "Type": "Diamond steel mesh behind the bezel",
    })
    xg = X0 + 0.0110                 # behind the panel; its opening is larger than the bezel's, no body colour shows inside (018)
    hw_, hh_, zo_ = 0.264, MESH[1] + 0.013, Z_HL + Z_OPEN
    mesh_net("grille_mesh", xg, -hw_, hw_, zo_ - hh_, zo_ + hh_, mat="body_mesh", asm=gr)
    lib.prism("grille_frame", lib.rect2d(-hw_ - 0.002, hw_ + 0.002, zo_ - hh_ - 0.002, zo_ + hh_ + 0.002, 0.006, 4), "YZ", xg - 0.0002, xg + 0.0022,
              holes=[grille_opening(0.0095)],
              mat="body_mesh", asm=gr, bevel=0.0)

    for sy, sn, side_ in SIDES:
        hl = Asm(f"body_headlamp_{sn}", f"Headlamp, {side_}", G, parent=a, out=(-1, 0, 0), info={
            "Type": "7-inch round sealed beam",
        })
        c = Vector((X0 - 0.020, sy * Y_HL, Z_HL))
        ax = (-1, 0, 0)
        # shallow bucket: the radiator stands right behind it
        lib.lathe(f"headlamp_bucket_{sn}", [(0.0938, -0.002), (0.0938, -0.018), (0.086, -0.0265), (0.0, -0.0265), (0.0, -0.025),
                                            (0.085, -0.025), (0.0918, -0.017), (0.0918, -0.002)],
                  origin=c, axis=ax, seg=48, closed=True, mat="plastic_black", asm=hl, smooth=60)
        lib.lathe(f"headlamp_reflector_{sn}", [(0.0, -0.0235), (0.045, -0.019), (0.072, -0.010), (0.0895, 0.0005), (0.0895, 0.0020),
                                               (0.0875, 0.0020), (0.071, -0.0085), (0.044, -0.0175), (0.0, -0.022)],
                  origin=c, axis=ax, seg=48, closed=True, mat="reflector", asm=hl, smooth=60)
        lib.sphere(f"headlamp_bulb_{sn}", c + Vector((0.004, 0, 0)), 0.011, seg=16, rings=8, mat="lamp_clear", asm=hl)
        lib.lathe(f"headlamp_lens_{sn}", [(0.0890, 0.0025), (0.0890, 0.007), (0.074, 0.016), (0.042, 0.024), (0.0, 0.027), (0.0, 0.0235),
                                          (0.042, 0.0205), (0.072, 0.0128), (0.0850, 0.0045), (0.0850, 0.0025)],
                  origin=c, axis=ax, seg=96, closed=True, mat="lamp_clear", asm=hl, smooth=60)
        # the moulded pattern of a sealed beam: upright flutes in three bands
        prof = [(0.0, 0.027), (0.042, 0.024), (0.074, 0.016), (0.0890, 0.007)]
        def face(y, z):
            r = math.hypot(y, z)
            for (r0, h0), (r1, h1) in zip(prof, prof[1:]):
                if r <= r1:
                    return lerp(h0, h1, (r - r0) / (r1 - r0))
            return prof[-1][1]
        fl, pt = [], 0.0066
        for z0_, z1_ in ((-0.074, -0.0265), (-0.0255, 0.0255), (0.0265, 0.074)):
            for k in range(-11, 12):
                y = k * pt
                lim = math.sqrt(max(0.0, 0.0755 ** 2 - (abs(y) + pt / 2) ** 2))
                za, zb_ = max(z0_, -lim), min(z1_, lim)
                if zb_ - za < 0.006:
                    continue
                secs = []
                for i in range(9):
                    z = lerp(za, zb_, i / 8)
                    secs.append([(c.x - face(y + d * pt, z) - e, c.y + y + d * pt, c.z + z) for d, e in ((-0.47, 0.0001), (-0.3, 0.0009), (0.0, 0.0013), (0.3, 0.0009), (0.47, 0.0001), (0.0, -0.0004))])
                fl.append(lib.loft("f", secs, mat="lamp_clear", smooth=50))
        lib.join(f"headlamp_lens_flutes_{sn}", fl, asm=hl)
        lib.lathe(f"headlamp_rim_{sn}", [(0.0865, 0.0090), (0.0900, 0.0098), (0.0945, 0.0075), (0.0950, 0.0005), (0.0905, 0.0005),
                                         (0.0895, 0.0065), (0.0865, 0.0078)],
                  origin=c, axis=ax, seg=96, closed=True, mat="steel_brushed", asm=hl, smooth=60)

    bd = Asm("body_bib_badge", "Grille lettering", G, parent=a, out=(-1, 0, 0))
    # wide letters of even strokes, 268 x 29 overall, cream faces on black blocks that stand on the mesh (photo 018)
    T_ = [(-21, 29), (-21, 23.2), (-3.2, 23.2), (-3.2, 0), (3.2, 0), (3.2, 23.2), (21, 23.2), (21, 29)]
    Y_ = [(-3.2, 0), (3.2, 0), (3.2, 11.6), (22, 29), (13.4, 29), (0, 16.8), (-13.4, 29), (-22, 29), (-3.2, 11.6)]
    A_ = [(-22.5, 0), (-14.7, 0), (-11.3, 5.4), (11.3, 5.4), (14.7, 0), (22.5, 0), (4.6, 29), (-4.6, 29)]
    bar = [(-8.0, 10.6), (8.0, 10.6), (1.0, 22.6), (-1.0, 22.6)]
    ring_ = lambda d: [(x_, z_) for x_, z_ in lib.rect2d(-20 - d, 20 + d, -d, 29 + d, 8.5 + d, 6)]
    hole_ = lambda d: [(x_, z_) for x_, z_ in lib.rect2d(-13.6 + d, 13.6 - d, 5.8 + d, 23.2 - d, max(0.6, 3.4 - d), 5)]
    o = 1.1                                                                       # how far the black shows round the cream
    word = [(lambda d: grown(T_, d), None, 42), (ring_, hole_, 40), (lambda d: grown(Y_, d), None, 44), (ring_, hole_, 40), (lambda d: grown(T_, d), None, 42),
            (lambda d: grown(A_, d), lambda d: grown(bar, -d), 45)]
    at, cream, black = -134.0, [], []
    for out_, in_, wide in word:
        place = lambda pts: [(-(at + wide / 2 + x_) / 1000.0, Z_HL - 0.0025 + (z_ - 14.5) / 1000.0) for x_, z_ in pts]
        for bag, d, x0_, x1_, mt in ((cream, 0.0, X0 + 0.0012, X0 + 0.0030, "body_cream"), (black, o, X0 + 0.0020, xg - 0.0028, "body_mesh")):
            bag.append(lib.prism("t", place(out_(d)), "YZ", x0_, x1_, holes=[place(in_(d))] if in_ else [], mat=mt, bevel=0.0))
        at += wide + 3.0
    lib.join("grille_lettering", cream, asm=bd)
    # all on one flat black strip across the mesh: no mesh shows between the letters
    black.append(lib.box("t", xg - 0.0030, xg + 0.0004, -0.236, 0.236, Z_HL - 0.0025 - 0.0165, Z_HL - 0.0025 + 0.0165, mat="body_mesh", bevel=0.0008))
    lib.join("grille_lettering_blocks", black, asm=bd)


def grown(pts, d):
    """A closed outline moved outward by d (inward when negative), corners kept sharp."""
    if abs(d) < 1e-9:
        return list(pts)
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1]))
    s, out = (1 if area > 0 else -1), []
    for p, q, r in zip(pts[-1:] + pts[:-1], pts, pts[1:] + pts[:1]):
        u, w = (Vector(q) - Vector(p)).normalized(), (Vector(r) - Vector(q)).normalized()
        nu, nw = Vector((u.y, -u.x)) * s, Vector((w.y, -w.x)) * s
        m = (nu + nw).normalized()
        v = Vector(q) + m * min(d / max(0.35, m.dot(nu)), 2.5 * abs(d)) if d > 0 else Vector(q) + m * d / max(0.35, m.dot(nu))
        out.append((v.x, v.y))
    return out


# --------------------------------------------------------------------------
# tub: the welded shell
# --------------------------------------------------------------------------
ARCH = [(1.790, S.Z_SILL + 0.0005, 0), (1.863, S.Z_SILL + 0.0005, 0.070), (2.022, 0.862, 0.095), (2.524, 0.862, 0.170),
        (2.662, S.Z_SILL_REAR, 0.060), (2.790, S.Z_SILL_REAR, 0)]   # side photo of the 1978 car, 1.43 mm per pixel
GAP = 0.004                      # shut lines


def lens_grid(name, org, eu, ev, hu, hv, mat, pu=0.0042, pv=0.0042, w=0.0013, d=0.0006):
    """The moulded grid of a lamp lens: thin ribs both ways on the face through org (half sizes hu, hv; normal eu x ev)."""
    org, eu, ev = Vector(org), Vector(eu), Vector(ev)
    en = eu.cross(ev)
    bm = bmesh.new()

    def rib(u0, u1, v0, v1, t):
        vs = [bm.verts.new(org + eu * u + ev * v + en * n) for n in (-0.0004, t) for u, v in ((u0, v0), (u1, v0), (u1, v1), (u0, v1))]
        for f in ((3, 2, 1, 0), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)):
            bm.faces.new([vs[k] for k in f])
    nu, nv = int(hu / pu), int(hv / pv)
    for k in range(-nu, nu + 1):
        rib(k * pu - w / 2, k * pu + w / 2, -hv, hv, d)
    for k in range(-nv, nv + 1):
        rib(-hu, hu, k * pv - w / 2, k * pv + w / 2, d * 0.8)
    return lib.obj_from_bm(name, bm, mat=mat, smooth=None)


def rear_path(sy, xf, y_end=Y_POST, n=10):
    """Plan path of one body side from x = xf round the rear corner to the rear door post,
    listed so that its LEFT is inboard."""
    p = lib.fillet2d([(xf, -YB, 0), (XR, -YB, RC), (XR, -y_end, 0)], n=n)
    return p if sy < 0 else [(x, -y) for x, y in reversed(p)]


LAMP_HOLE = 0.044                # the bolt hole in the pointed end of the tail lamp's plate, outside the lamp: just past the end of the cross-member
X_WALL = 0.862                   # the upright panel under the windscreen (55702) that the cowl's crown (55701) runs into


def _cowl(x):
    """Exponent and top height of the cowl's section: the bonnet's crown up to X_WALL, square behind it."""
    if x < X_WALL + 0.0005:
        t = clamp((x - XH) / (X_WALL - XH))
        return 3.0 + 0.3 * t, S.Z_BONNET_REAR + lerp(0.182, 0.184, t)
    return 18.0, S.Z_COWL


def cowl_half(x):
    """Right half of the cowl's section at x."""
    p, zt = _cowl(x)
    h, ze = yb(x), S.Z_BONNET_REAR
    return [(h, ze)] + [(h * abs(math.cos(math.radians(a))) ** (2 / p), ze + (zt - ze) * math.sin(math.radians(a)) ** (2 / p))
                        for a in PSI]


def cowl_z(x, y):
    p, zt = _cowl(x)
    return S.Z_BONNET_REAR + (zt - S.Z_BONNET_REAR) * (1 - clamp(abs(y) / yb(x)) ** p) ** (1 / p)


def door_corner(x0, x1, z0, r, front, n=8):
    """Quarter circle of a door's lower corner as (x, z), from the upright edge to the bottom one."""
    if front:
        return [(x0 + r - r * math.cos(t), z0 + r - r * math.sin(t)) for t in (math.radians(90.0 * k / n) for k in range(n + 1))]
    return [(x1 - r + r * math.cos(t), z0 + r - r * math.sin(t)) for t in (math.radians(90.0 * k / n) for k in range(n + 1))]


VX = (0.752, 0.842)               # the cowl vent louvre, front and rear edge


def build_tub():
    a = Asm("body_tub", "Body tub", G, out=(0, 0, 1), info={
        "Construction": "Welded steel shell",
        "Comprises": "Floor, firewall and cowl, sills, rear body sides, wheel boxes",
    })
    # ---- cowl: one pressing with its two sides, from the bonnet back to the doors
    xs = [lerp(XH + 0.003, X_WALL, k / 8) for k in range(9)] + [X_WALL + 0.001, 0.880, 0.905, S.X_DOOR_FRONT]
    zo, ro = Z_D0 - GAP, R_DOOR + GAP
    arc = door_corner(S.X_DOOR_FRONT, 0, zo, ro, True, n=24)
    xs_ = 0.9400                                             # upright seam to the sill panel
    zs_ = zo + ro - math.sqrt(ro ** 2 - (S.X_DOOR_FRONT + ro - xs_) ** 2)
    xp = X_PAN + 0.0015
    low = [(xp, z_seam(xp) - 0.011), (XH + 0.002, z_seam(XH) - 0.011)] + [(x, S.Z_BONNET_REAR) for x in xs]
    low += [p for p in arc if p[0] < xs_ - 1e-4] + [(xs_, zs_), (xs_, S.Z_SILL), (0.726, S.Z_SILL), (xp, 0.766)]
    louv = [(0.520, 0.650, 0.931 + 0.0203 * k) for k in range(7)]
    cover = lib.fillet2d([(0.712, 0.975, 0.012), (0.716, 0.885, 0.020), (0.782, 0.812, 0.015), (0.842, 0.812, 0.015),
                          (0.842, 0.975, 0.015)], n=5)
    bm = bmesh.new()
    rows = []
    for x in xs:
        half = cowl_half(x)
        half[-1] = (0.0, half[-1][1])
        rows.append([(x, -y, z) for y, z in half] + [(x, y, z) for y, z in reversed(half[:-1])])
    grid(bm, rows)
    for sy in (-1, 1):
        edges = []
        for loop in [low] + [lib.rect2d(x0 + 0.004, x1 - 0.004, z - 0.004, z + 0.0045) for x0, x1, z in louv] + [inset(cover, -0.0015)]:
            vs = [bm.verts.new((x, sy * yb(x), z)) for x, z in loop]
            edges += [bm.edges.new((vs[i], vs[(i + 1) % len(vs)])) for i in range(len(vs))]
        bmesh.ops.triangle_fill(bm, use_beauty=True, use_dissolve=False, edges=edges)
    sk = open_sheet("tub_cowl", bm, (0, -1, 0.1), mat=BODY, smooth=45)
    vent = lib.rect2d(VX[0] + 0.014, VX[1] - 0.014, -0.150, 0.150, 0.010)
    lib.boolean_cut(sk, [cprism(vent, "XY", 1.2, 1.4)])
    sk.data.set_sharp_from_angle(angle=math.radians(45))
    a.add(sk)

    # ---- sill panels under the doors
    for sy, sn, _ in SIDES:
        ar2 = door_corner(0, S.X_DOOR_REAR, zo, ro, False, n=24)
        xe = S.X_DOOR_REAR - 0.0015
        ze = zo + ro - math.sqrt(ro ** 2 - (xe - (S.X_DOOR_REAR - ro)) ** 2)
        pts = [(xs_ + 0.0015, S.Z_SILL), (xe, S.Z_SILL), (xe, ze)] + [p for p in ar2 if p[0] < xe - 1e-4]
        pts += [p for p in reversed(arc) if p[0] > xs_ + 0.003] + [(xs_ + 0.0015, zs_ - 0.002)]
        side(lib.prism(f"tub_sill_panel_{sn}", pts, "XZ", sy * (YB - SK), sy * YB, mat=BODY, asm=a, bevel=0.001))

    # ---- rear body: one sheet from B-post to B-post round the back
    path = lib.fillet2d([(S.X_DOOR_REAR, -YB, 0), (XR, -YB, RC), (XR, YB, RC), (S.X_DOOR_REAR, YB, 0)], n=12)
    sk = wall("tub_skin", path, SK, S.Z_SILL, ZC, mat=BODY)
    ap = _fillet_path(ARCH)
    fx, fz = FILLER
    cutters = [
        cprism([(1.70, 0.40), (1.70, S.Z_SILL + 0.0005)] + ap + [(3.30, S.Z_SILL_REAR), (3.30, 0.40)], "XZ", -1, 1),
        cbox(2.9, 3.3, -Y_POST, Y_POST, Z_RD0 - GAP, 1.40),
        cprism([(2.862, 0.40), (2.862, S.Z_SILL_REAR - 0.002), (2.930, Z_REAR_EDGE), (3.3, Z_REAR_EDGE), (3.3, 0.40)], "XZ", -1, 1),   # over the rear cross-member
        cprism(lib.rect2d(fx - 0.0355, fx + 0.0355, fz - 0.0815, fz + 0.0815, 0.012), "XZ", 0.5, 1.0),
    ]
    for sy in (-1, 1):
        mx_, my_, mz_ = BODY_MOUNTS[4]
        cutters.append(cbox(mx_ - 0.040, 3.3, *sorted((sy * (my_ - 0.035), sy * (my_ + 0.035))), 0.40, mz_ + 0.0005))   # the rear body mounts show under the panel
        cutters.append(cbox(2.880, 2.916, sy * 0.70, sy * 0.95, 1.026, 1.040))                      # side marker
    lib.boolean_cut(sk, cutters)
    a.add(sk)

    # ---- floors: the cab's, open for the tunnel cover, and the load floor 85 mm higher behind a riser
    xb, yf, y6 = XR - SK, YB - SK, yb(XF) - SK
    zf, zr, xt = S.Z_FLOOR, S.Z_FLOOR_REAR, S.X_FLOOR_STEP
    yt = lambda x: yb(x) - SK
    xd1 = S.X_DOOR_REAR - 0.003
    yl = lambda x: yb(x) - 0.062                             # in the doorways the raised floor stops short of the door
    floor = [(XF, -y6), (XF, TUN_HOLE_L), (1.250, TUN_HOLE_L), (X_TUN_END, -0.190), *reversed(TUN_HOLE_R), (XF, TUN_HOLE_R[0][1]), (XF, y6), (xd1, yt(xd1)),
             (xd1, yl(xd1)), (xt, yl(xt)), (xt, Y_STEP), (X_STEP_L, Y_STEP_F), (X_STEP_L, -yl(X_STEP_L)), (xd1, -yl(xd1)), (xd1, -yt(xd1))]
    lib.prism("tub_floor", floor, "XY", zf - 0.005, zf, holes=[lib.rect2d(FUEL_HOLE[0] - 0.026, FUEL_HOLE[0] + 0.026, FUEL_HOLE[1] - 0.015, FUEL_HOLE[1] + 0.015,
                                                                0.01499, 8)], mat=BODY, asm=a, bevel=0.0)
    xl = XR - 0.046                                          # the load floor ends at the rear doors
    load = [(X_STEP_L, -yl(X_STEP_L)), (X_STEP_L, Y_STEP_F), (xt, Y_STEP), (xt, yl(xt)), (xd1, yl(xd1)), (xd1, yf), (1.866, yf), (1.866, 0.504), (xl, 0.504), (xl, -0.504),
            (1.866, -0.504), (1.866, -yf), (xd1, -yf), (xd1, -yl(xd1))]
    # platform for the fuel tank inside the tank box, 75 mm over the floor: the transfer case and the drum reach Z 0.628 under it
    xp0, xp1 = TANK_BOX_X
    zp, e = S.Z_TANK_PAN, 0.0016
    yi_ = lambda x: TANK_BOX_YI(x) + 0.0003
    yo_ = lambda x: TANK_BOX_YO(x) - 0.0003
    pl = [lib.prism("p", [(xp0, yi_(xp0)), (xp1, yi_(xp1)), (xp1, yo_(xp1)), (xp0, yo_(xp0))], "XY", zp - 0.005, zp,
                    holes=[lib.rect2d(FUEL_HOLE[0] - 0.026, FUEL_HOLE[0] + 0.026, FUEL_HOLE[1] - 0.015, FUEL_HOLE[1] + 0.015, 0.01499, 8)], mat=BODY, bevel=0.0),
          lib.box("p", xp0 + 0.0003, xp0 + 0.0003 + e, TUN_HOLE_R[0][1] + 0.0125, yo_(xp0) - e, zf, zp - 0.005, mat=BODY, bevel=0.0),   # front skirt, right of the tunnel opening
          lib.box("p", xp1 - 0.0016 - e, xp1 - 0.0016, yi_(xp1 - 0.0016 - e), yo_(xp1) - e, zf, zp - 0.005, mat=BODY, bevel=0.0)]                    # rear skirt
    sk_ = lib.prism("p", [(xp0 + 0.0003 + e, -e), (xp1 - 0.0016 - e, -e), (xp1 - 0.0016 - e, 0.0), (xp0 + 0.0003 + e, 0.0)], "XY", zf, zp - 0.005, mat=BODY, bevel=0.0)
    for v in sk_.data.vertices:                              # outer skirt along the box's outer wall
        v.co.y += yo_(v.co.x)
    pl.append(sk_)
    lib.join("tub_tank_platform", pl, asm=a)
    lf = lib.prism("tub_load_floor", load, "XY", zr - 0.005, zr, mat=BODY, asm=a, bevel=0.0)
    lib.boolean_cut(lf, [cbox(2.934, 2.970, -0.056, -0.018, 0.70, 0.76)])                          # room for the bolt of the rear door
    step = [(xd1, -yl(xd1)), (X_STEP_L, -yl(X_STEP_L)), (X_STEP_L, Y_STEP_F), (xt, Y_STEP), (xt, yl(xt)), (xd1, yl(xd1))]
    wall("tub_floor_riser", step, 0.004, zf - 0.005, zr - 0.004, mat=BODY, asm=a)
    ribs = []                                                # eight long pressed ribs with round ends and one bead across (photo 39)
    for k in range(8):
        y = (k - 3.5) * 0.117
        ribs.append(lib.prism("r", lib.rect2d(1.850, 2.895, y - 0.021, y + 0.021, 0.018, 6), "XY", zr - 0.001, zr + 0.0032, mat=BODY, bevel=0.0022))
    ribs.append(lib.prism("r", lib.rect2d(1.755, 1.785, -0.470, 0.470, 0.013, 6), "XY", zr - 0.001, zr + 0.0032, mat=BODY, bevel=0.0022))
    lib.join("tub_floor_ribs", ribs, asm=a)

    # body cross-members (hat sections, 1.6 mm) from the floors down to the five cushions of chassis.py; the cab floor's two are cut
    # at the tunnel opening, #3 hangs 131 mm under the front of the load floor, #4: the load floor lies on its cushion, #5: brackets
    def hat(nm, x, w, z0, z1, y0, y1):
        e, f = 0.0016, 0.018
        u = [(x - w / 2 - f, z1), (x - w / 2, z1), (x - w / 2 + 0.006, z0), (x + w / 2 - 0.006, z0), (x + w / 2, z1), (x + w / 2 + f, z1), (x + w / 2 + f, z1 - e),
             (x + w / 2 - e, z1 - e), (x + w / 2 - 0.006 - e, z0 + e), (x - w / 2 + 0.006 + e, z0 + e), (x - w / 2 + e, z1 - e), (x - w / 2 - f, z1 - e)]
        return lib.prism(nm, u, "XZ", y0, y1, mat=BODY, bevel=0.0)
    zu = zf - 0.005
    for i, (mx, my, mz) in enumerate(BODY_MOUNTS[:2]):
        yr = yb(mx) - SK - 0.004
        yt_ = 0.0
        for (xa, ya), (xb_, yb_) in zip(TUN_HOLE_R, TUN_HOLE_R[1:]):
            if xa <= mx <= xb_:
                yt_ = ya + (yb_ - ya) * (mx - xa) / (xb_ - xa)
        yt_ = yt_ or TUN_HOLE_R[0][1]
        lib.join(f"tub_cross_member_{i + 1}", [hat("m", mx, 0.056, mz, zu, -yr, TUN_HOLE_L - 0.012), hat("m", mx, 0.056, mz, zu, yt_ + 0.012, yr)], asm=a)
    mx, my, mz = BODY_MOUNTS[2]
    a.add(hat("tub_cross_member_3", mx, 0.060, mz, zr - 0.005, -0.522, 0.522))
    mx, my, mz = BODY_MOUNTS[4]
    br = []
    for sy in (-1, 1):
        y0, y1 = sorted((sy * (my - 0.033), sy * (my + 0.033)))
        br.append(lib.box("b", mx - 0.034, XR - SK, y0, y1, mz, mz + 0.0016, mat=BODY, bevel=0.0))
        for yy in (my - 0.033, my + 0.0314):
            br.append(lib.box("b", mx - 0.034, XR - SK, *sorted((sy * yy, sy * (yy + 0.0016))), mz, Z_RD0 - GAP, mat=BODY, bevel=0.0))
    lib.join("tub_rear_mount_brackets", br, asm=a)

    # ---- firewall with its real holes: one flat sheet up to just under the bonnet, a gutter from its top edge to the cowl
    half = [(y6, z_seam(XF) - 0.016)] + [(u * y6, hood_z(XF, u * (y6 + 0.004)) - 0.013) for u in half_us()[::2] + [0.0] if u < 0.999]
    fw = [(-y6, zf - 0.005), (TUN_HOLE_L, zf - 0.005), (TUN_HOLE_L + 0.010, 0.8310), (TUN_HOLE_R[0][1] - 0.012, 0.8310), (TUN_HOLE_R[0][1], zf - 0.005), (y6, zf - 0.005)] + half + mir(list(reversed(half[:-1])), -1)
    # repeated points make triangle_fill unstable (it filled the holes instead of the sheet)
    fw = [p for i, p in enumerate(fw) if max(abs(p[0] - fw[i - 1][0]), abs(p[1] - fw[i - 1][1])) > 1e-5]
    px, py, pz = S.P_STEER_COLUMN_FIREWALL
    holes = [lib.circle2d(py, pz, 0.035, 24)]
    holes += [lib.circle2d(p[1], p[2], 0.020, 20) for p in S.P_HEATER_FIREWALL]
    holes += [lib.circle2d(-0.46, 1.02, 0.030, 24), lib.circle2d(-0.60, 1.02, 0.020, 20)]   # brake booster, clutch master cylinder
    holes += [lib.circle2d(0.47, 0.85, 0.045, 32)]          # duct of the heater blower
    holes += [lib.circle2d(-0.287, 0.905, 0.006, 12)]       # accelerator rod (grommet: interior.py)
    holes += [lib.circle2d(-0.310, 1.120, 0.0100, 20)]      # speedometer cable (grommet: transmission.py, SPEEDO_HOLE)
    holes += [lib.circle2d(-0.160, 1.135, 0.0040, 16)]      # choke cable (grommets: ancillaries.py P_CHOKE_FIREWALL, interior.py)
    holes += [lib.circle2d(0.030, 1.098, 0.0040, 16)]       # heater tap cable (grommets: ancillaries.py anc_heater_valve, interior.py)
    lib.prism("tub_firewall", fw, "YZ", XF, XF + SK, holes=holes, mat=BODY, asm=a, bevel=0.0)
    line = mir(half[:-1], -1) + [half[-1]] + list(reversed(half[:-1]))
    xg = XH + 0.0035
    k = (yb(xg) - SK - 0.0005) / y6
    gut = [[(XF + SK, y, z) for y, z in line], [(xg, y, z - 0.004) for y, z in line],
           [(xg, y * k, min(cowl_z(xg, y * k) - SK - 0.0006, z + 0.012) if abs(y) < y6 - 1e-6 else z) for y, z in line]]
    sheet("tub_cowl_gutter", gut, out=(0, 0, 1), thick=0.002, mat=BODY, asm=a)
    lib.tube("tub_bonnet_seal", [(XF - 0.001, y * 0.985, z + 0.0035) for y, z in line[4:-4]], 0.0050, seg=10, mat="rubber", asm=a)
    lib.box("tub_cowl_lip", 0.896, 0.900, -0.670, 0.670, 1.262, 1.2875, mat=BODY, asm=a, bevel=0.001)

    # ---- rear sill plate, striker for the spare carrier
    rf = lib.box("tub_rear_flange", XR - 0.050, XR - 0.046, -Y_POST, Y_POST, Z_RD0 - GAP - 0.004, S.Z_FLOOR_REAR - 0.005, mat=BODY, asm=a, bevel=0.0)
    lib.boolean_cut(rf, [cbox(2.930, 2.970, -0.056, -0.018, 0.69, 0.76)])
    lib.box("tub_rear_threshold", XR - 0.050, XR - SK, -Y_POST, Y_POST, Z_RD0 - GAP - 0.004, Z_RD0 - GAP, mat=BODY, asm=a, bevel=0.0)
    lib.box("tub_rear_catch", XR - 0.034, XR - 0.010, -0.022, 0.022, Z_RD0 - GAP, Z_RD0 - GAP + 0.003, mat="zinc", asm=a, bevel=0.001)
    lib.prism("carrier_striker", [(XR + 0.001, 0.6700), (XR + 0.030, 0.6700), (XR + 0.030, 0.6870), (XR + 0.024, 0.6870), (XR + 0.024, 0.6750),
                                  (XR + 0.001, 0.6750)], "XZ", -0.052, -0.012, mat="zinc", asm=a, bevel=0.001)

    for sy, sn, side_ in SIDES:
        m = lambda pts: mir(pts, sy)
        yd = YB - DT                                         # inner face of the doors
        # the door shuts onto a box sill 71 mm over the cab floor, 60 mm wide (the tank's outer end passes 14 mm inside it): inner wall, top plate; behind the riser the plate starts outside the riser
        xs_ = X_STEP_L if sy < 0 else S.X_FLOOR_STEP
        yr_ = YB - 0.059                                       # 3 mm outside the riser (yb - 0.062)
        side(lib.join(f"tub_sill_{sn}", [
            lib.box("s", S.X_DOOR_FRONT - 0.004, xs_ - 0.004, sy * (YB - 0.060), sy * (YB - SK), zo - 0.004, zo - 0.0002, mat=BODY, bevel=0.0),
            lib.box("s", xs_ + 0.004, S.X_DOOR_REAR - 0.06, sy * yr_, sy * (YB - SK), zo - 0.004, zo - 0.0002, mat=BODY, bevel=0.0),
            lib.box("s", S.X_DOOR_FRONT - 0.004, xs_ - 0.004, sy * (YB - 0.0616), sy * (YB - 0.060), zf, zo - 0.004, mat=BODY, bevel=0.0),   # clear of the tank
            lib.box("s", XF + 0.18, S.X_DOOR_REAR, sy * (YB - 0.050), sy * (YB - SK), S.Z_SILL, S.Z_SILL + SK, mat=BODY, bevel=0.0)], asm=a))
        side(lib.box(f"tub_step_strip_{sn}", 0.790, 1.640, sy * (YB - 0.010), sy * (YB + 0.010), S.Z_SILL - 0.006, S.Z_SILL + 0.006,
                     mat="steel_brushed", asm=a, bevel=0.003))
        # A post: the hinge pillar inside the cowl side
        side(lib.join(f"tub_a_post_{sn}", [
            lib.prism("p", lib.rect2d(*sorted((sy * (YB - 0.080), sy * (YB - SK))), S.Z_FLOOR, 1.280, 0.0005), "YZ", S.X_DOOR_FRONT - 0.005, S.X_DOOR_FRONT - 0.001,
                      holes=[lib.rect2d(*sorted((sy * (YB - DT - 0.028), sy * (YB - DT - 0.003))), Z_CHECK - 0.008, Z_CHECK + 0.008, 0.001)], mat=BODY, bevel=0.0),   # door check
            lib.box("p", S.X_DOOR_FRONT - 0.070, S.X_DOOR_FRONT - 0.005, sy * (YB - 0.080), sy * (YB - 0.076), S.Z_FLOOR, 1.255, mat=BODY,
                    bevel=0.0)], asm=a))
        # B post: the door shuts on it
        bp = [lib.box("p", S.X_DOOR_REAR, S.X_DOOR_REAR + 0.006, sy * (yd - 0.050), sy * (YB - SK), S.Z_FLOOR_REAR, ZC - 0.004, mat=BODY, bevel=0.0),
              lib.box("p", S.X_DOOR_REAR + 0.006, S.X_DOOR_REAR + 0.050, sy * (yd - 0.050), sy * (yd - 0.046), S.Z_FLOOR_REAR, ZC - 0.004, mat=BODY,
                      bevel=0.0),
              lib.box("p", S.X_DOOR_REAR - 0.001, S.X_DOOR_REAR + 0.003, sy * (YB - 0.036), sy * (YB - 0.016), 1.052, 1.102, mat="zinc",
                      bevel=0.0)]
        lib.join(f"tub_b_post_{sn}", bp, asm=a)
        # rear wheel box: sloping front end, ribs pressed into its inner wall and across its top, back to the rear door post
        zb, zt, t = S.Z_FLOOR_REAR - 0.005, 0.900, 0.004
        xs0, xs1, xe = 1.862, 1.925, XR - 0.042
        wb = [lib.prism("w", [(xs0, zb), (xs1, zt), (xe, zt), (xe, zb)], "XZ", sy * 0.500, sy * 0.504, mat=BODY, bevel=0.0),
              lib.prism("w", [(xs0, zb), (xs1, zt), (xs1 + t, zt - t), (xs0 + t, zb)], "XZ", sy * 0.504, sy * yf, mat=BODY, bevel=0.0),
              lib.prism("w", m([(0.504, zb), (0.504, zt - t), (Y_POST + 0.028, zt - t), (Y_POST + 0.028, zb)]), "YZ", xe - t, xe, mat=BODY, bevel=0.0),
              lib.prism("w", [(x, sy * y) for x, y in lib.fillet2d([(xs1, 0.504, 0), (xe, 0.504, 0), (xe, Y_POST + 0.031, 0), (xb, Y_POST + 0.031, 0), (xb, yf, RC - SK),
                                                                    (xs1, yf, 0)], n=10)], "XY", zt - t, zt, mat=BODY, bevel=0.0)]
        for k in range(8):
            x = 1.990 + 0.122 * k
            wb.append(lib.prism("w", lib.rect2d(x - 0.016, x + 0.016, zr + 0.022, zt - 0.022, 0.014, 5), "XZ", sy * 0.4962, sy * 0.501, mat=BODY, bevel=0.002))
        for k in range(6):
            x = 2.020 + 0.158 * k
            wb.append(lib.prism("w", lib.rect2d(x - 0.016, x + 0.016, *sorted((sy * 0.520, sy * 0.780)), 0.014, 5), "XY", zt - 0.001, zt + 0.0035, mat=BODY, bevel=0.002))
        lib.join(f"tub_wheelbox_{sn}", wb, asm=a)
        strip_along(f"tub_arch_lip_{sn}", ap[1:], [(0.0, sy * (YB - 0.022)), (0.0, sy * (YB + 0.0025)), (0.007, sy * (YB + 0.0025)),
                                                    (0.010, sy * (YB - 0.001)), (0.004, sy * (YB - 0.0035)), (0.004, sy * (YB - 0.022))],
                    (S.X_REAR_AXLE, 0.45), mat=BODY, asm=a, smooth=50)
        # rear door post and the rail the hardtop stands on
        lib.box(f"tub_rear_post_{sn}", XR - 0.040, XR - SK, sy * Y_POST, sy * (Y_POST + 0.030), Z_RD0 - GAP, ZC - 0.004, mat=BODY, asm=a,
                bevel=0.002)
        tr_ = wall(f"tub_rail_{sn}", offset_poly(rear_path(sy, S.X_DOOR_REAR + 0.006), SK), 0.034, ZC - 0.004, ZC, mat=BODY, asm=a)
        lib.boolean_cut(tr_, [ccyl((PIN[0], sy * (YB - PIN[1]), ZC - 0.02), (PIN[0], sy * (YB - PIN[1]), ZC + 0.01), 0.0098, seg=24)])       # the hardtop's pin goes in here
        # louvres ahead of the door: seven hooded slots
        lv = []
        for x0, x1, z in louv:
            secs = []
            for j in range(13):
                x = lerp(x0, x1, j / 12)
                e = min(1.0, (min(x - x0, x1 - x) + 0.0015) / 0.010) ** 0.5
                y = lambda d: sy * (yb(x) + d)
                secs.append([(x, y(-0.001), z + 0.0100), (x, y(0.0040 * e), z + 0.0075), (x, y(0.0085 * e), z + 0.001), (x, y(0.0080 * e), z - 0.0050),
                             (x, y(0.0062 * e), z - 0.0050), (x, y(0.0052 * e), z + 0.001), (x, y(-0.001), z + 0.0062)])
            lv.append(lib.loft("l", secs, mat=BODY, smooth=50))
        lib.join(f"tub_louvres_{sn}", lv, asm=a)

        # ---- what unbolts from the tub
        ac = Asm(f"body_cowl_cover_{sn}", f"Cowl side access cover, {side_}", G, parent=a, out=(0, sy, 0))
        side(lib.prism(f"cowl_cover_{sn}", cover, "XZ", sy * (YB - 0.003), sy * (YB + 0.0002), mat=BODY, asm=ac, bevel=0.0008))
        side(lib.prism(f"cowl_cover_flange_{sn}", inset(cover, -0.010), "XZ", sy * (YB - 0.0055), sy * (YB - 0.0043), mat="rubber", asm=ac,
                       bevel=0.0))

        lc = Asm(f"body_lamps_R_{sn}", f"Tail lamp unit, {side_}", G, parent=a, out=(1, 0, 0), info={
            "Sections": "Amber indicator, red stop/tail, clear reverse",
            "Mounting": "On the rear cross-member, under the body",
        })
        xt = S.X_CHASSIS_REAR + 0.0005
        # 81550 (fig. 81-55): amber outside, red in the middle, clear inside under one grid; the black plate behind ends in a
        # blunt point with a hole (photos 20, 21 and 27); widths measured on photo 21
        yo, yi, zc, h = 0.740, 0.492, 0.610, 0.039               # height: level with the bumperette's tab on photos 570388 and 570400
        plate = lib.fillet2d([(yi - 0.009, zc - h - 0.022, 0.004), (yo + 0.016, zc - h - 0.031, 0.010), (yo + 0.058, zc - 0.014, 0.006), (yo + 0.058, zc + 0.012, 0.006),
                              (yo + 0.022, zc + h + 0.007, 0.008), (yi - 0.009, zc + h + 0.007, 0.004)], n=5)
        lib.prism(f"tail_bracket_{sn}", [(sy * u, v) for u, v in plate], "YZ", xt, xt + 0.004, holes=[lib.circle2d(sy * (yo + LAMP_HOLE), zc, 0.0042, 18)], mat="plastic_black",
                  asm=lc, bevel=0.001)
        ends = lambda d0, d1, r0, r1, g=0.0: [(sy * u, v) for u, v in lib.fillet2d([(d0 + g, zc - h + g, r0), (d1 - g, zc - h + g, r1), (d1 - g, zc + h - g, r1), (d0 + g, zc + h - g, r0)], n=6)]
        lib.prism(f"tail_body_{sn}", ends(yi, yo, 0.010, 0.010), "YZ", xt + 0.004, xt + 0.030, mat="plastic_black", asm=lc, bevel=0.002)
        lib.prism(f"tail_back_{sn}", ends(yi, yo, 0.008, 0.008, 0.004), "YZ", xt + 0.029, xt + 0.0315, mat="reflector", asm=lc, bevel=0.0)
        for nm, d0, d1, r0, r1, mat in (("reverse", yi, 0.5475, 0.010, 0.001, "lamp_clear"), ("stop", 0.5483, 0.6437, 0.001, 0.001, "lamp_red"),
                                        ("turn", 0.6445, yo, 0.001, 0.010, "lamp_amber")):
            lens = lib.prism("k", ends(d0, d1, r0, r1), "YZ", xt + 0.0315, xt + 0.054, mat=mat, bevel=0.0012 if nm == "stop" else 0.003, bevel_seg=3)
            lib.join(f"tail_lens_{nm}_{sn}", [lens, lens_grid("k", (xt + 0.054, sy * (d0 + d1) / 2, zc), (0, 1, 0), (0, 0, 1), (d1 - d0) / 2 - 0.004, h - 0.005, mat)], asm=lc)
        lib.join(f"tail_screws_{sn}", [lib.cyl("k", (xt + 0.0535, sy * u, zc + v), (xt + 0.0562, sy * u, zc + v), 0.0040, seg=18, edge=0.0006, mat="zinc")
                                       for u, v in ((yo - 0.0075, 0.0), (yi + 0.0075, 0.0), (0.622, h - 0.0075), (0.622, -h + 0.0075))], asm=lc)   # four 93219-94020: fig. 81-55 and photo 570388

        # steel guard ahead of the lamp: a flat ear on the lamp's plate, a slope round the end of the cross-member, a channel along its front
        # face and an upright flange on the side of the rail; three bolts. Shape after a photo of the part fitted and loose that an owner of a
        # 1979 BJ40 posted (IH8MUD, 23 Dec 2026); not found in figs. 81-11 and 52-53, so the sizes are fitted to the frame
        lcp = Asm(f"body_lamp_cap_{sn}", f"Tail lamp splash cap, {side_}", G, parent=lc, out=(-1, 0, -0.3), info={
            "Material": "Pressed steel", "Function": "Shields the lamp's wiring from spray off the wheel", "Fixing": "One bolt to the lamp plate, two to the side of the frame"})
        t, xe, yh = 0.0018, xt - 0.0002, yo + LAMP_HOLE
        yr = C.yo(2.920)
        # stations along the guard: plan position of its front face, lip depth, bottom, top
        st = [(xe - t, yo + 0.0565, t, zc - 0.013, zc + 0.013), (xe - t, yo + 0.052, t, zc - 0.018, zc + 0.018), (xe - t, yo + 0.036, t, zc - 0.025, zc + 0.025),
              (xe - 0.0060, 0.7715, 0.0030, zc - 0.028, zc + 0.024), (2.972, 0.7560, 0.0072, 0.5670, 0.6230), (2.940, 0.7350, 0.0145, 0.5545, 0.6135),
              (2.9145, 0.7185, 0.0205, 0.5480, 0.6088), (2.9068, 0.7110, 0.0240, 0.5475, 0.6085), (2.9050, 0.7020, 0.0268, 0.5475, 0.6085),
              (2.9050, 0.6200, 0.0268, 0.5475, 0.6085), (2.9050, yr + 0.0010, 0.0268, 0.5475, 0.6085)]
        secs = []
        for k, (x, y, d, z0, z1) in enumerate(st):
            a_, b_ = Vector(st[max(k - 1, 0)][:2]), Vector(st[min(k + 1, len(st) - 1)][:2])
            e_ = (b_ - a_).normalized()
            n_ = Vector((-e_.y, e_.x))                                    # toward the cross-member
            if k in (5, 6, 7):                                            # at the bend the lips run together in one inner corner
                n_ = Vector((2.9322 + 0.0010 * (k == 5), 0.7040 + 0.0010 * (6 - k))) - Vector((x, y))
                d = n_.length
                n_.normalize()
            r, bow = min(0.0075, 0.75 * d), 0.0025 * min(d / 0.02, 1.0)
            c45, zm_ = r * 0.293, (z0 + z1) / 2
            outer = [(d, z1), (r, z1), (c45, z1 - c45), (0.0, z1 - r), (-bow, zm_), (0.0, z0 + r), (c45, z0 + c45), (r, z0), (d, z0)]
            r2 = max(r - t, 0.0003)
            c45 = t + r2 * 0.293
            q = min(t, 0.45 * (z1 - z0))
            inner = [(d + 0.0002, z0 + q), (t + r2, z0 + q), (c45, z0 + q + r2 * 0.293), (t, z0 + q + r2), (t - bow, zm_), (t, z1 - q - r2), (c45, z1 - q - r2 * 0.293), (t + r2, z1 - q), (d + 0.0002, z1 - q)]
            if d < 2.5 * t:                                               # the ear: a flat plate
                outer = [(0.0, z1 - (z1 - z0) * j_ / 8) for j_ in range(9)]
                inner = [(t, z0 + (z1 - z0) * j_ / 8) for j_ in range(9)]
            secs.append([(x + n_.x * u, sy * (y + n_.y * u), v) for u, v in outer + inner])
        cp = lib.loft(f"lamp_cap_{sn}", secs, mat=C.BLK, smooth=40)
        lib.boolean_cut(cp, [lib.cyl("c", (xt - 0.02, sy * yh, zc), (xt + 0.01, sy * yh, zc), 0.0042, seg=18)])
        fl_ = lib.prism(f"lamp_cap_flange_{sn}", lib.fillet2d([(2.9050, 0.5480, 0.002), (2.9300, 0.5480, 0.004), (2.9335, 0.6080, 0.004), (2.9335, 0.6610, 0.010),
                                                               (2.9110, 0.6610, 0.008), (2.9050, 0.6085, 0.004)], n=5), "XZ", sy * (yr + 0.0004), sy * (yr + 0.0004 + t), mat=C.BLK, bevel=0.0005)
        lib.join(f"lamp_cap_{sn}", [cp, fl_], asm=lcp)
        yb_ = yr + 0.0004 + t
        lib.join(f"lamp_cap_bolts_{sn}", [lib.cyl("b", (xe - t, sy * yh, zc), (xe - t - 0.0016, sy * yh, zc), 0.0072, seg=20, mat="zinc"),
                                          lib.cyl("b", (xe - t - 0.0014, sy * yh, zc), (xe - t - 0.0060, sy * yh, zc), 0.0052, seg=6, mat="zinc", smooth=None)]
                 + [q for z in (0.6240, 0.6480) for q in (lib.cyl("b", (2.9215, sy * yb_, z), (2.9215, sy * (yb_ + 0.0016), z), 0.0080, seg=20, mat="zinc"),
                                                          lib.cyl("b", (2.9215, sy * (yb_ + 0.0014), z), (2.9215, sy * (yb_ + 0.0065), z), 0.0060, seg=6, mat="zinc", smooth=None))], asm=lcp)

        mk = Asm(f"body_marker_R_{sn}", f"Rear side marker, {side_}", G, parent=a, out=(0, sy, 0), info={"Lens": "Red"})
        lib.box(f"marker_R_body_{sn}", 2.882, 2.914, sy * (YB - 0.022), sy * YB, 1.028, 1.038, mat="plastic_black", asm=mk, bevel=0.002)
        # 81750 with its bright rim 81756, a screw at either end (fig. 81-75)
        xm, zm = 2.898, 1.033
        lo, hi = sorted((sy * (YB - 0.001), sy * (YB + 0.0045)))
        lib.prism(f"marker_R_base_{sn}", lib.rect2d(xm - 0.044, xm + 0.044, zm - 0.021, zm + 0.021, 0.009), "XZ", lo, hi, mat="chrome", asm=mk, bevel=0.0015)
        ml = lib.prism("k", lib.rect2d(xm - 0.027, xm + 0.027, zm - 0.015, zm + 0.015, 0.005), "XZ", *sorted((sy * (YB + 0.003), sy * (YB + 0.014))), mat="lamp_red_marker", bevel=0.003, bevel_seg=3)
        lib.join(f"marker_R_lens_{sn}", [ml, lens_grid("k", (xm, sy * (YB + 0.014), zm), (-sy, 0, 0), (0, 0, 1), 0.023, 0.011, "lamp_red_marker")], asm=mk)
        lib.join(f"marker_R_screws_{sn}", [lib.cyl("k", (xm + d, sy * (YB + 0.004), zm), (xm + d, sy * (YB + 0.0066), zm), 0.0038, seg=18, edge=0.0006, mat="zinc")
                                           for d in (-0.0355, 0.0355)], asm=mk)

    # 81910 (fig. 81-91): a black bullet-shaped housing on the curve of the corner, just above its lower edge, red reflector in a
    # thin bright rim (photos 18 - 21 and 27); seen from the side it stands 30 mm out behind the body
    rf = Asm("body_reflectors", "Rear reflectors", G, parent=a, out=(1, 0, 0))
    for sy, sn, side_ in SIDES:
        c = Vector((XR + 0.030, sy * 0.810, S.Z_SILL_REAR + 0.038))
        prof = [(0.0, -0.090), (0.011, -0.089), (0.020, -0.084), (0.0265, -0.074), (0.0295, -0.060), (0.0310, -0.030), (0.0315, -0.004), (0.0, -0.004)]
        hs = lib.lathe(f"reflector_housing_{sn}", prof, origin=c, axis=(1, 0, 0), seg=40, mat="plastic_black", smooth=40)
        rp = offset_poly(rear_path(sy, 2.80), -0.0006)
        lib.boolean_cut(hs, [lib.prism("cut", rp + [(rp[-1][0], 0.0), (rp[0][0], 0.0)] if abs(rp[-1][1]) < abs(rp[0][1]) else rp + [(2.80, 0.0), (rp[0][0], 0.0)], "XY", 0.50, 0.80,
                                       bevel=0.0)])
        rf.add(hs)
        lib.lathe(f"reflector_rim_{sn}", [(0.0318, -0.0045), (0.0326, -0.003), (0.0326, 0.001), (0.0312, 0.0026), (0.0284, 0.0022), (0.0278, -0.0010), (0.0278, -0.0045)], origin=c,
                  axis=(1, 0, 0), seg=40, closed=True, mat="chrome", asm=rf, smooth=40)
        lib.lathe(f"reflector_lens_{sn}", [(0.0, -0.0038), (0.0277, -0.0038), (0.0277, -0.0002), (0.0200, 0.0012), (0.0, 0.0018)], origin=c, axis=(1, 0, 0), seg=40,
                  mat="lamp_red", asm=rf, smooth=60)
        sc = Vector((XR - 0.026, sy * 0.800, c.z))
        lib.cyl(f"reflector_stud_{sn}", sc, sc + Vector((-0.026, -sy * 0.030, 0)), 0.0030, seg=12, mat="zinc", asm=rf)

    # plates on the right rear corner
    bd = Asm("body_badge_rear", "Rear badges", G, parent=a, out=(1, 0, 0))
    fr = lambda cy, cz, d: (lambda u, v, n: (XR + d + n, cy + u, cz + v))
    lib.prism("rear_plate_toyota_edge", lib.rect2d(0.561, 0.719, 0.812, 0.862, 0.004), "YZ", XR + 0.0002, XR + 0.0026, mat="chrome", asm=bd, bevel=0.0006)
    lib.prism("rear_plate_toyota", lib.rect2d(0.5635, 0.7165, 0.8145, 0.8595, 0.003), "YZ", XR + 0.0002, XR + 0.003, mat="paint_white", asm=bd,
              bevel=0.001)
    letters("rear_letters_toyota", "TOYOTA", 0.140, 0.0015, _font(*BOLD), fr(0.640, 0.837, 0.003), 1.05, height=0.030, mat="body_badge", asm=bd)
    # "4 WHEEL DRIVE": a disc with a tag on its right, white in a bright edge (photo 25)
    for nm, g, d, m in (("rear_plate_4wd_edge", 0.0, 0.0026, "chrome"), ("rear_plate_4wd", -0.0022, 0.0031, "paint_white")):
        lib.join(nm, [lib.prism("p", lib.circle2d(0.618, 0.745, 0.034 + g, 40), "YZ", XR + 0.0002, XR + d, mat=m, bevel=0.0005),
                      lib.prism("p", lib.rect2d(0.625, 0.688 + g, 0.719 - g, 0.763 + g, 0.003), "YZ", XR + 0.0002, XR + d - 0.0001, mat=m, bevel=0.0005)], asm=bd)
    letters("rear_figure_4", "4", 0.038, 0.0015, _font(*BOLD), fr(0.6165, 0.744, 0.0031), mat="body_red", asm=bd, height=0.046)
    letters("rear_letters_wheel", "WHEEL", 0.043, 0.0012, _font(*BOLD), fr(0.6625, 0.7525, 0.0030), mat="steel_dark", asm=bd, height=0.0135)
    letters("rear_letters_drive", "DRIVE", 0.043, 0.0012, _font(*BOLD), fr(0.6625, 0.7310, 0.0030), mat="steel_dark", asm=bd, height=0.0135)

    # fuel filler: a lid in the body side behind the right-hand door, a cup with the neck's hole behind it
    ff = Asm("body_fuel_lid", "Fuel filler lid", G, parent=a, out=(0, 1, 0), info={"Location": "Right-hand body side, behind the door"})
    lib.prism("fuel_lid", lib.rect2d(fx - 0.034, fx + 0.034, fz - 0.080, fz + 0.080, 0.011), "XZ", YB - 0.003, YB + 0.0015, mat=BODY, asm=ff,
              bevel=0.001)
    lib.cyl("fuel_lid_hinge", (fx - 0.036, YB + 0.002, fz - 0.045), (fx - 0.036, YB + 0.002, fz + 0.045), 0.0035, seg=12, mat=BODY, asm=ff)
    lib.box("fuel_lid_catch", fx + 0.020, fx + 0.030, YB + 0.0015, YB + 0.005, fz - 0.012, fz + 0.012, mat="chrome", asm=ff, bevel=0.0012)
    cup = lib.box("tub_filler_cup", fx - 0.040, fx + 0.040, YB - 0.062, YB - SK, fz - 0.086, fz + 0.086, mat=BODY, bevel=0.0)
    lib.boolean_cut(cup, [cbox(fx - 0.0365, fx + 0.0365, YB - 0.0585, YB + 0.02, fz - 0.0825, fz + 0.0825),
                          ccyl((fx, YB - 0.09, fz - 0.010), (fx, YB - 0.03, fz - 0.010), 0.030, seg=32)])
    a.add(cup)

    cv = Asm("body_cowl_vent", "Cowl vent louvre", G, parent=a, out=(-0.2, 0, 1), info={"Function": "Fresh air to the cab",
                                                                                         "Shape": "Slotted plate, screwed down at its corners"})
    # 55781 on a packing (55881): a flat plate with one row of slanted slots (figs. 55-52, 55-53); the slots' number is read off the diagram
    vx0, vx1 = VX
    plate = lambda g: lib.rect2d(vx0 + g, vx1 - g, -0.178 + g, 0.178 - g, 0.012)
    slots = []
    for k in range(17):
        y = (k - 8) * 0.0175
        slots.append([(vx0 + 0.022, y - 0.0080), (vx1 - 0.022, y + 0.0030), (vx1 - 0.022, y + 0.0080), (vx0 + 0.022, y - 0.0030)])
    over = lambda ob, yy=None: warp(ob, lambda x, y, z: (x, y, z + cowl_z(x, y)))
    over(slice_mesh(lib.prism("cowl_vent_seal", plate(0.002), "XY", 0.0002, 0.0020, holes=[plate(0.012)], mat="rubber", asm=cv, bevel=0.0), 1, (-0.09, 0.0, 0.09)))
    over(lib.prism("cowl_vent_louvre", plate(0.0), "XY", 0.0020, 0.0046, holes=slots, mat=BODY, asm=cv, bevel=0.0))
    over(lib.join("cowl_vent_screws", [lib.cyl("s", (x, y, 0.0044), (x, y, 0.0068), 0.0046, seg=14, edge=0.0008, mat="zinc")
                                       for x in (vx0 + 0.011, vx1 - 0.011) for y in (-0.160, 0.160)], asm=cv))


# --------------------------------------------------------------------------
# windscreen
# --------------------------------------------------------------------------
KF = ((X_SCR + SCR_T + (Z_DT - Z_SCR) * RAKE + 0.006) - X_D0) / (Z_DT - Z_SLAB)


def xdf(z):
    """Front edge of the door: upright below the window, leaning with the screen above it."""
    return X_D0 + max(z - Z_SLAB, 0.0) * KF


def build_windscreen():
    a = Asm("body_windscreen", "Windscreen frame", G, out=(-0.3, 0, 1), info={
        "Glass": "Flat",
        "Frame": "Hinged on the cowl, folds forward onto the bonnet",
        "Wipers": "Two, pivots at the bottom of the frame",
    })
    z0, z1 = Z_SCR + 0.002, S.Z_SCREEN_TOP
    xm = X_SCR + SCR_T / 2
    b = yb(xm) - 0.003 - (z0 - ZC) * TUMBLE
    t = yb(xm + (z1 - z0) * RAKE) - 0.003 - (z1 - ZC) * TUMBLE
    zf_ = z0 + 0.0112                                        # the frame stands on its rubber, not on the cowl
    outer = lib.fillet2d([(-b, zf_, 0.006), (b, zf_, 0.006), (t, z1, 0.030), (-t, z1, 0.030)], n=6)
    AQ = [(-(b - 0.060), z0 + 0.098), (b - 0.060, z0 + 0.098), (t - 0.060, z1 - 0.040), (-(t - 0.060), z1 - 0.040)]
    zp = z0 + 0.048                                          # wiper pivots
    piv = (-0.400, 0.130)
    fr = lib.prism("screen_frame", outer, "YZ", X_SCR, X_SCR + SCR_T, holes=[grow(AQ, 0.014, 0.050)], mat=BODY, bevel=0.005)
    scr = [s * S.MIRROR_SCREW for s in (-1, 1)] + [s * S.Y_VISOR + d * S.VISOR_SCREW for s in (-1, 1) for d in (-1, 1)]
    lib.boolean_cut(fr, [ccyl((X_SCR - 0.02, y, zp), (X_SCR + SCR_T + 0.02, y, zp), 0.0085, seg=16) for y in piv]
                    + [ccyl((X_SCR + SCR_T - 0.012, y, S.Z_HDR_SCREW), (X_SCR + SCR_T + 0.02, y, S.Z_HDR_SCREW), 0.0025, seg=12) for y in scr])
    a.add(rake(fr))
    for sy, sn, _ in SIDES:                                  # side pillars between the frame and the doors
        xs = lambda z: X_SCR + SCR_T + (z - Z_SCR) * RAKE
        xe = lambda z: max(xdf(z) - 0.005, xs(z) + 0.001)
        side(lib.prism(f"screen_pillar_{sn}", [(xs(z0), z0), (xe(z0), z0), (xe(Z_SLAB), Z_SLAB), (xe(z1), z1), (xs(z1) - 0.002, z1)], "XZ",
                       sy * (YB - 0.044), sy * (YB - 0.003), mat=BODY, asm=a, bevel=0.0015))

    # 56211 / 56214 (fig. 55-53): spacer and weatherstrip along the whole foot of the frame; its lip shows in front
    ws = Asm("body_windscreen_base_seal", "Windshield frame base seal", G, parent=a, out=(0, 0, -1), info={
        "Material": "Rubber weatherstrip on a spacer",
        "Location": "Between the windshield frame and the cowl, full width",
    })
    rake(lib.box("screen_base_strip", X_SCR + 0.0010, X_SCR + SCR_T - 0.0010, -b + 0.004, b - 0.004, Z_SCR + 0.0006, zf_ - 0.0002, mat="rubber", asm=ws, bevel=0.0015))
    rake(lib.box("screen_base_lip", X_SCR - 0.0045, X_SCR + 0.0010, -b + 0.100, b - 0.100, Z_SCR + 0.0006, z0 + 0.0036, mat="rubber", asm=ws, bevel=0.0015))
    # 63161 (fig. 61-53): weatherstrip between the top of the frame and the front edge of the roof
    xt_ = X_SCR + (z1 - Z_SCR) * RAKE
    wt = Asm("body_windscreen_top_seal", "Windshield to roof weatherstrip", G, parent=a, out=(0, 0, 1), info={"Material": "Rubber"})
    lib.box("screen_top_strip", xt_ + 0.002, xt_ + SCR_T, -t + 0.012, t - 0.012, z1 + 0.0001, z1 + 0.0019, mat="rubber", asm=wt, bevel=0.0)
    lib.box("screen_top_lip", xt_ - 0.0125, xt_ - 0.0010, -t + 0.030, t - 0.030, z1 - 0.0070, z1 + 0.0049, mat="rubber", asm=wt, bevel=0.0025)

    g = Asm("body_windscreen_glass", "Windscreen glass", G, parent=a, out=(-1, 0, 0.3), info={"Fitting": "Set in a rubber gasket"})
    rake(lib.prism("screen_seal", grow(AQ, 0.019, 0.050), "YZ", X_SCR - 0.005, X_SCR + 0.000, holes=[grow(AQ, 0.0, 0.050)], mat="rubber",
                   asm=g, bevel=0.002))
    rake(lib.prism("screen_seal_inner", grow(AQ, 0.0138, 0.050), "YZ", X_SCR, X_SCR + 0.018, holes=[grow(AQ, 0.0, 0.050)], mat="rubber",
                   asm=g, bevel=0.0))
    rake(lib.prism("screen_glass", grow(AQ, 0.0015, 0.050), "YZ", X_SCR + 0.0045, X_SCR + 0.0095, mat="glass", asm=g, bevel=0.0))

    w = Asm("body_wipers", "Wipers", G, parent=a, out=(-1, 0, 0.4), info={"Arms": "Bright metal"})
    for k, y in enumerate(piv):
        rake(lib.cyl(f"wiper_spindle_{k}", (X_SCR + 0.012, y, zp), (X_SCR - 0.022, y, zp), 0.0065, seg=14, mat="steel_brushed", asm=w))
        rake(lib.cyl(f"wiper_spindle_cap_{k}", (X_SCR - 0.0002, y, zp), (X_SCR - 0.020, y, zp), 0.0125, seg=20, edge=0.003, mat="steel_brushed",
                     asm=w))
        zb = z0 + 0.124
        rake(lib.tube(f"wiper_arm_{k}", [(X_SCR - 0.018, y, zp), (X_SCR - 0.020, y + 0.15, zp + 0.060), (X_SCR - 0.019, y + 0.300, zb)],
                      [0.0070, 0.0050, 0.0032], seg=10, mat="steel_brushed", asm=w))
        rake(lib.box(f"wiper_blade_{k}", X_SCR - 0.016, X_SCR + 0.0042, y + 0.130, y + 0.470, zb - 0.005, zb + 0.006, mat="rubber", asm=w,
                     bevel=0.002))
    mc = Asm("body_wiper_cover", "Wiper motor cover", G, parent=a, out=(-1, 0, 0.2), info={"Location": "Passenger side of the cowl"})
    rake(lib.prism("wiper_cover_seal", lib.rect2d(0.318, 0.562, z0 + 0.004, z0 + 0.092, 0.010), "YZ", X_SCR - 0.006, X_SCR - 0.0002,
                   holes=[lib.rect2d(0.3275, 0.5525, z0 + 0.0105, z0 + 0.0855, 0.012)], mat="rubber", asm=mc, bevel=0.0015))
    for k, (y, d) in enumerate(((0.318, -1), (0.562, 1))):   # the black moulding round it
        rake(lib.tube(f"wiper_cover_moulding_{k}", [(X_SCR - 0.006, y - d * 0.030, z0 + 0.097), (X_SCR - 0.007, y + d * 0.004, z0 + 0.096), (X_SCR - 0.007, y + d * 0.007, z0 + 0.006)],
                      0.0050, fillet=0.018, seg=10, mat="rubber", asm=mc))
    # a shell open at the back: the motor sits inside it
    R_, half_ = 0.018, 0.039
    out_, inn_ = [], []
    for ls, t_ in ((out_, 0.0), (inn_, 0.0015)):
        rr = R_ - t_
        st = [(X_SCR - 0.005, 0.0)] + [(X_SCR - 0.070 + t_ + rr * (1 - math.cos(a_)), rr * (1 - math.sin(a_))) for a_ in (math.pi / 2 * (6 - k_) / 6 for k_ in range(7))] + [(X_SCR - 0.070 + t_, half_)]
        for x_, d_ in st:
            ls.append([(x_, y_, z_) for y_, z_ in lib.rect2d(0.325 + t_ + d_, 0.555 - t_ - d_, z0 + 0.008 + t_ + d_, z0 + 0.088 - t_ - d_, max(rr - d_, 0.0004), 5)])
    rake(lib.loft("wiper_cover", out_ + inn_[::-1] + [out_[0]], cap=False, mat=BODY, asm=mc, smooth=40))

    h = Asm("body_windscreen_hinges", "Windscreen hinges", G, parent=a, out=(-1, 0, 0.2))
    xw = X_WALL + 0.001
    for sy, sn, _ in SIDES:                                  # 56306/56307: a leaf on the frame's lower corner, a long barrel, a leaf on the cowl
        m = lambda pts: mir(pts, sy)
        yo = b - 0.010                                       # outer edge
        zh = Z_SCR + 0.004
        up = lib.fillet2d([(yo - 0.092, z0 + 0.012, 0.003), (yo, z0 + 0.012, 0.003), (yo - 0.002, z0 + 0.108, 0.006), (yo - 0.040, z0 + 0.108, 0.010), (yo - 0.092, z0 + 0.050, 0.010)], n=4)
        rake(lib.prism(f"screen_hinge_leaf_{sn}", m(up), "YZ", X_SCR - 0.0042, X_SCR - 0.0002, mat=BODY, asm=h, bevel=0.001))
        lo = lib.fillet2d([(yo - 0.092, zh - 0.008, 0.003), (yo - 0.004, zh - 0.008, 0.003), (yo - 0.010, zh - 0.094, 0.008), (yo - 0.034, zh - 0.094, 0.008)], n=4)
        lib.prism(f"cowl_hinge_leaf_{sn}", m(lo), "YZ", xw - 0.0042, xw - 0.0002, mat=BODY, asm=h, bevel=0.001)
        xk = xw - 0.0105
        lib.cyl(f"screen_hinge_barrel_{sn}", (xk, sy * (yo - 0.094), zh), (xk, sy * (yo - 0.034), zh), 0.0105, seg=20, edge=0.0015, mat=BODY, asm=h)
        lib.cyl(f"cowl_hinge_barrel_{sn}", (xk, sy * (yo - 0.033), zh), (xk, sy * (yo + 0.004), zh), 0.0105, seg=20, edge=0.0015, mat=BODY, asm=h)
        scr = []
        for y, z in ((yo - 0.020, z0 + 0.092), (yo - 0.078, z0 + 0.034), (yo - 0.016, z0 + 0.036)):
            scr.append(rake(lib.cyl("s", (X_SCR - 0.0075, sy * y, z), (X_SCR - 0.0035, sy * y, z), 0.0072, seg=18, edge=0.0022, mat="zinc")))
        for y, z in ((yo - 0.072, zh - 0.026), (yo - 0.018, zh - 0.076)):
            scr.append(lib.cyl("s", (xw - 0.0075, sy * y, z), (xw - 0.0035, sy * y, z), 0.0072, seg=18, edge=0.0022, mat="zinc"))
        lib.join(f"screen_hinge_screws_{sn}", scr, asm=h)


# --------------------------------------------------------------------------
# doors
# --------------------------------------------------------------------------
def build_door(sy, sn, side_):
    a = Asm(f"body_door_{sn}", f"Door, {side_}", G, out=(0, sy, 0), info={
        "Glass": "Wind-up, one piece",
        "Hinges": "Two, external, on the cowl side",
        "Handle": "Recessed pull",
    })
    zw = Z_SLAB
    Y = lambda d: sy * (YB - d)                               # d metres in from the outer skin
    xh, zh = 1.652, 1.080                                    # outside handle
    xg0 = X_D0 + 0.030
    slab = lib.prism(f"door_shell_{sn}", lib.fillet2d([(X_D0, Z_D0, R_DOOR), (X_D1, Z_D0, R_DOOR), (X_D1, zw, 0), (X_D0, zw, 0)], n=12), "XZ",
                     Y(DT), Y(0), mat=BODY, bevel=0.004)
    lib.boolean_cut(slab, [
        cbox(xg0 - 0.004, X_D1 - 0.016, Y(0.018), Y(0.004), 1.270, zw + 0.02),                       # glass slot
        cprism(lib.rect2d(X_D0 + 0.058, X_D1 - 0.022, ZC, zw + 0.06, 0.008), "XZ", Y(0.0028), Y(-0.02)),   # the crease
        cprism(lib.rect2d(xh - 0.0735, xh + 0.0735, zh - 0.0265, zh + 0.0265, 0.006), "XZ", Y(0.026), Y(-0.02)),
        ccyl((1.745, Y(0.030), 1.205), (1.745, Y(-0.02), 1.205), 0.0105, seg=24)])
    a.add(slab)

    zt = Z_DT
    O = lib.fillet2d([(X_D0, zw, 0), (X_D1, zw, 0), (X_D1, zw + 0.026, 0.012), (X_D1 - JOG, zw + 0.056, 0.012), (X_D1 - JOG, zt, 0.020), (xdf(zt), zt, 0.020)], n=6)
    AQ = [(xdf(zw + 0.016) + 0.046, zw + 0.016), (X_D1 - 0.094, zw + 0.016), (X_D1 - 0.094, zt - 0.036), (xdf(zt - 0.036) + 0.040, zt - 0.036)]
    ap = grow(AQ, 0.0, 0.026)
    wq = offset_poly(AQ, -0.014, closed=True)
    fbx = wq[3][0] - (wq[3][1] - zw) * KF
    inner = lib.fillet2d([(fbx, zw, 0), (wq[1][0], zw, 0), (wq[2][0], wq[2][1], 0.036), (wq[3][0], wq[3][1], 0.036)], n=6)
    U = [O[0], inner[0]] + list(reversed(inner[2:])) + [inner[1]] + O[1:]
    a.add(lib.join(f"door_frame_{sn}", [
        lib.prism("f", O, "XZ", Y(0.005), Y(0.001), holes=[ap], mat=BODY, bevel=0.0015),
        lib.prism("f", U, "XZ", Y(0.018), Y(0.005), mat=BODY, bevel=0.0),
        lib.prism("f", O, "XZ", Y(0.034), Y(0.018), holes=[ap], mat=BODY, bevel=0.002)]))
    a.add(lib.prism(f"door_window_seal_{sn}", grow(AQ, 0.006, 0.026), "XZ", Y(0.0025), Y(-0.0012), holes=[grow(AQ, -0.004, 0.026)], mat="rubber",
                    bevel=0.001))

    gl = Asm(f"body_door_glass_{sn}", f"Door glass, {side_}", G, parent=a, out=(0, sy * 0.2, 1), info={"Type": "Wind-up, one piece"})
    gq = [(xg0, 1.275, 0), (X_D1 - 0.074, 1.275, 0), (X_D1 - 0.076, zt - 0.024, 0.030), (xdf(zt - 0.024) + 0.028, zt - 0.024, 0.030),
          (xg0 + 0.004, zw + 0.012, 0)]
    lib.prism(f"door_glass_{sn}", lib.fillet2d(gq, n=6), "XZ", Y(0.0135), Y(0.0085), mat="glass", asm=gl, bevel=0.0)

    hd = Asm(f"body_door_handle_{sn}", f"Door handle, {side_}", G, parent=a, out=(0, sy, 0), info={"Type": "Recessed pull, black with a bright frame"})
    R = lambda g, r: lib.rect2d(xh - 0.073 + g, xh + 0.073 - g, zh - 0.026 + g, zh + 0.026 - g, r)
    lib.prism(f"handle_cup_{sn}", R(0.0005, 0.005), "XZ", Y(0.025), Y(0.023), mat="plastic_black", asm=hd, bevel=0.0)
    lib.prism(f"handle_cup_wall_{sn}", R(0.0005, 0.005), "XZ", Y(0.023), Y(0.0), holes=[R(0.003, 0.004)], mat="plastic_black", asm=hd, bevel=0.0)
    lib.prism(f"handle_frame_{sn}", R(-0.006, 0.010), "XZ", Y(-0.0002), Y(-0.0035), holes=[R(0.002, 0.004)], mat="chrome", asm=hd, bevel=0.0012)
    lib.box(f"handle_paddle_{sn}", xh - 0.066, xh + 0.066, Y(0.010), Y(0.002), zh - 0.004, zh + 0.0235, mat="plastic_black", asm=hd, bevel=0.003)
    lib.cyl(f"handle_lock_{sn}", (1.745, Y(0.028), 1.205), (1.745, Y(-0.002), 1.205), 0.0100, seg=24, edge=0.0015, mat="chrome", asm=hd)
    lib.box(f"door_latch_{sn}", X_D1, X_D1 + 0.003, Y(0.038), Y(0.014), 1.055, 1.100, mat="zinc", asm=hd, bevel=0.0)

    mi = Asm(f"body_mirror_{sn}", f"Door mirror, {side_}", G, parent=a, out=(-0.2, sy, 0.3), info={"Type": "Rectangular head on an arm from the upper hinge"})
    p0 = Vector((1.062, Y(-0.004), 1.262))
    hc = Vector((1.030, Y(-0.130), 1.500))
    lib.box(f"mirror_foot_{sn}", p0.x - 0.018, p0.x + 0.018, Y(-0.001), Y(-0.018), p0.z - 0.030, p0.z + 0.034, mat="steel_brushed", asm=mi, bevel=0.005)
    lib.tube(f"mirror_arm_{sn}", [p0 + Vector((0, sy * 0.008, 0.010)), p0 + Vector((-0.004, sy * 0.060, 0.030)), p0 + Vector((-0.026, sy * 0.126, 0.066)),
                                  hc + Vector((0.004, 0, -0.050))], 0.0065, fillet=0.04, seg=12, mat="steel_brushed", asm=mi)
    lib.box(f"mirror_head_{sn}", hc.x - 0.026, hc.x + 0.012, hc.y - 0.054, hc.y + 0.054, hc.z - 0.084, hc.z + 0.084, mat="paint_grey", asm=mi,
            bevel=0.016, bevel_seg=5)
    lib.prism(f"mirror_glass_{sn}", lib.rect2d(hc.y - 0.047, hc.y + 0.047, hc.z - 0.077, hc.z + 0.077, 0.014), "YZ", hc.x + 0.0115, hc.x + 0.0135,
              mat="body_mirror", asm=mi, bevel=0.0)

    tr = Asm(f"body_door_trim_{sn}", f"Door trim panel, {side_}", G, parent=a, out=(0, -sy, 0), info={"Carries": "Window winder, pull handle, release lever"})
    Yi = lambda d: sy * (YB - DT - d)                         # d metres into the cab from the door's inner face
    # moulded board (fig. 67-51, 67601/67602; photos of the open doors): a raised outline with a notch round the release lever, ten short
    # upright ribs inside it, level lines below
    lib.prism(f"door_card_{sn}", lib.fillet2d([(0.972, 0.715, 0.050), (1.752, 0.715, 0.060), (1.752, 1.300, 0.012), (0.972, 1.300, 0.012)], n=6), "XZ", Yi(0.006), Yi(0.0),
              mat="body_vinyl", asm=tr, bevel=0.002)
    ol = [(1.035, 1.038), (1.673, 1.038), (1.673, 1.262), (1.352, 1.262), (1.352, 1.212), (1.153, 1.212), (1.153, 1.262), (1.035, 1.262)]
    rim = []
    for d, w in ((0.0, 0.0045), (0.011, 0.0030)):
        q = inset(ol, d)
        rim.append(lib.prism("r", lib.fillet2d(q, 0.022 - d * 0.8, 5), "XZ", Yi(0.0082), Yi(0.0055), holes=[lib.fillet2d(inset(q, w), 0.022 - d * 0.8 - w * 0.5, 5)], mat="body_vinyl",
                             bevel=0.0008))
    rim += [lib.prism("r", lib.rect2d(x - 0.0035, x + 0.0035, 1.092, 1.200, 0.0033, 3), "XZ", Yi(0.0080), Yi(0.0055), mat="body_vinyl", bevel=0.001)
            for x in [1.098 + 0.0550 * k for k in range(10)]]
    rim += [lib.box("r", 1.010, 1.715, Yi(0.0085), Yi(0.0055), z, z + w, mat="body_vinyl", bevel=0.0012) for z, w in ((1.000, 0.006), (0.982, 0.006), (0.952, 0.012), (0.925, 0.012))]
    lib.join(f"door_card_ribs_{sn}", rim, asm=tr)
    lib.cyl(f"winder_boss_{sn}", (1.134, Yi(0.006), 1.108), (1.134, Yi(0.024), 1.108), 0.0165, seg=24, edge=0.003, mat="plastic_black", asm=tr)
    lib.cyl(f"winder_screw_{sn}", (1.134, Yi(0.0235), 1.108), (1.134, Yi(0.0275), 1.108), 0.0060, seg=14, mat="chrome", asm=tr)
    lib.loft(f"winder_crank_{sn}", [[(x - w * 0.9, Yi(d), z - w * 0.35), (x + w * 0.9, Yi(d), z + w * 0.35), (x + w * 0.9, Yi(d + 0.007), z + w * 0.35), (x - w * 0.9, Yi(d + 0.007), z - w * 0.35)]
                                    for x, z, w, d in ((1.134, 1.108, 0.0135, 0.0165), (1.120, 1.145, 0.0105, 0.0200), (1.106, 1.182, 0.0095, 0.0240))], mat="plastic_black", asm=tr, bevel=0.0018)
    lib.cyl(f"winder_knob_{sn}", (1.106, Yi(0.028), 1.182), (1.106, Yi(0.050), 1.182), 0.0115, seg=20, edge=0.004, mat="plastic_black", asm=tr)
    lib.tube(f"door_pull_{sn}", [(1.448, Yi(0.004), 1.086), (1.446, Yi(0.030), 1.088), (1.400, Yi(0.040), 1.112), (1.352, Yi(0.040), 1.140), (1.338, Yi(0.030), 1.168), (1.338, Yi(0.004), 1.172)],
             [0.0085, 0.0085, 0.0075, 0.0075, 0.0085, 0.0085], seg=12, mat="plastic_black", asm=tr)
    lib.join(f"door_pull_feet_{sn}", [lib.cyl("f", (x, Yi(0.0055), z), (x, Yi(0.013), z), 0.0150, seg=20, edge=0.002, mat="plastic_black") for x, z in ((1.448, 1.086), (1.338, 1.172))], asm=tr)
    bzq = lambda g, r: lib.rect2d(1.180 + g, 1.326 - g, 1.224 + g, 1.288 - g, r)
    lib.prism(f"door_release_bezel_{sn}", bzq(0.0, 0.010), "XZ", Yi(0.016), Yi(0.0055), holes=[bzq(0.008, 0.005)], mat="plastic_black", asm=tr, bevel=0.002)
    lib.prism(f"door_release_cup_{sn}", bzq(0.007, 0.005), "XZ", Yi(0.0075), Yi(0.0055), mat="plastic_black", asm=tr, bevel=0.0)
    lib.prism(f"door_release_lever_{sn}", lib.rect2d(1.244, 1.314, 1.238, 1.274, 0.006), "XZ", Yi(0.0145), Yi(0.0095), mat="plastic_black", asm=tr, bevel=0.002)
    lib.box(f"door_lock_slide_{sn}", 1.194, 1.222, Yi(0.0135), Yi(0.0075), 1.247, 1.265, mat="body_red", asm=tr, bevel=0.002)

    # rubber round the door's edge, on its inner face (67861/67862)
    ws = Asm(f"body_door_seal_{sn}", f"Door weatherstrip, {side_}", G, parent=a, out=(0, -sy, 0))
    Yd = lambda d: sy * (YB - DT - d)
    lip = 0.0033                                              # the rubber reaches across the joint, so that no light comes through it
    so = lib.fillet2d([(X_D0 - lip, Z_D0 - lip, R_DOOR + lip), (X_D1 + lip, Z_D0 - lip, R_DOOR + lip), (X_D1 + lip, zw, 0), (X_D0 - lip, zw, 0)], n=10)
    si = lib.fillet2d([(X_D0 + 0.016, Z_D0 + 0.016, R_DOOR - 0.014), (X_D1 - 0.016, Z_D0 + 0.016, R_DOOR - 0.014), (X_D1 - 0.016, zw, 0), (X_D0 + 0.016, zw, 0)], n=10)
    cutu = lambda q: q[-1:] + q[:-1]                          # starts at the upper front corner, runs round the bottom
    lib.prism(f"door_seal_lower_{sn}", cutu(so) + list(reversed(cutu(si))), "XZ", Yd(0.006), Yd(0.0), mat="rubber", asm=ws, bevel=0.0015)
    fo = [(X_D0 - lip, zw), (xdf(zt + lip) - lip, zt + lip), (X_D1 - JOG + lip, zt + lip), (X_D1 - JOG + lip, zw + 0.058), (X_D1 + lip, zw + 0.028), (X_D1 + lip, zw)]
    fi = [(X_D0 + 0.016, zw), (xdf(zt - 0.016) + 0.016, zt - 0.016), (X_D1 - JOG - 0.016, zt - 0.016), (X_D1 - JOG - 0.016, zw + 0.050), (X_D1 - 0.016, zw + 0.020), (X_D1 - 0.016, zw)]
    lib.prism(f"door_seal_upper_{sn}", fo + list(reversed(fi)), "XZ", Y(0.040), Y(0.034), mat="rubber", asm=ws, bevel=0.0015)

    hg = Asm(f"body_door_hinges_{sn}", f"Door hinges, {side_}", G, parent=a, out=(-0.4, sy, 0), info={"Type": "External strap hinges"})
    xp = S.X_DOOR_FRONT
    for k, z in enumerate((0.870, 1.255)):
        lib.prism(f"hinge_strap_{sn}_{k}", lib.fillet2d([(xp + 0.008, z - 0.044, 0.004), (xp + 0.050, z - 0.044, 0.030), (xp + 0.128, z - 0.010, 0.012),
                                                         (xp + 0.128, z + 0.010, 0.012), (xp + 0.050, z + 0.044, 0.030), (xp + 0.008, z + 0.044, 0.004)],
                                                        n=4), "XZ", Y(-0.0002), Y(-0.006), mat=BODY, asm=hg, bevel=0.0018)
        lib.box(f"hinge_leaf_{sn}_{k}", xp - 0.030, xp - 0.005, Y(-0.0002), Y(-0.006), z - 0.044, z + 0.044, mat=BODY, asm=hg, bevel=0.0018)
        lib.cyl(f"hinge_pin_{sn}_{k}", (xp + 0.001, Y(-0.0085), z - 0.046), (xp + 0.001, Y(-0.0085), z + 0.046), 0.0082, seg=16, edge=0.001, mat=BODY,
                asm=hg)
        lib.join(f"hinge_bolts_{sn}_{k}", [
            lib.bolt_circle("b", (xp + 0.044, Y(-0.006), z), (0, sy, 0), 0.026, 2, 0.0062, 0.004, mat="zinc", phase=math.pi / 2),
            lib.bolt_circle("b", (xp + 0.100, Y(-0.006), z), (0, sy, 0), 0.0001, 1, 0.0062, 0.004, mat="zinc")], asm=hg).data.shade_flat()

    ck = Asm(f"body_door_check_{sn}", f"Door check strap, {side_}", G, parent=a, out=(-1, 0, 0))
    # 69141 (fig. 67-53 from 7509 on; photos 45 and 54): a lug on the door's front edge, a long loop pinned to it that runs through a slot in
    # the hinge pillar, between two bolts, into the spring drum behind
    zc, yl = Z_CHECK, DT + 0.0155
    lib.join(f"check_lug_{sn}", [lib.box("l", X_D0 - 0.0022, X_D0 - 0.0002, Y(DT + 0.0235), Y(0.013), zc - 0.018, zc + 0.018, mat=BODY, bevel=0.0)]
             + [lib.box("l", X_D0 - 0.0022, X_D0 + 0.0130, Y(DT + 0.0235), Y(DT + 0.0078), *sorted((zc + d * 0.0045, zc + d * 0.0070)), mat=BODY, bevel=0.0006) for d in (-1, 1)], asm=ck)
    lib.cyl(f"check_pin_{sn}", (X_D0 + 0.0050, Y(yl), zc - 0.0095), (X_D0 + 0.0050, Y(yl), zc + 0.0090), 0.0034, seg=14, edge=0.0008, mat="zinc", asm=ck)
    w_ = 0.0066
    lib.tube(f"check_strap_{sn}", [(xp - 0.034, Y(yl - w_), zc), (X_D0 + 0.0115, Y(yl - w_), zc), (X_D0 + 0.0115, Y(yl + w_), zc), (xp - 0.034, Y(yl + w_), zc)], 0.0030, fillet=0.0062, seg=12,
             mat="steel", asm=ck)
    lib.join(f"check_drum_{sn}", [lib.cyl("d", (xp - 0.036, Y(yl), zc - 0.020), (xp - 0.036, Y(yl), zc + 0.020), 0.0135, seg=28, edge=0.002, mat="zinc"),
                                  lib.box("d", xp - 0.030, xp - 0.0052, Y(yl + 0.010), Y(yl - 0.010), zc + 0.0165, zc + 0.0185, mat="zinc", bevel=0.0005),
                                  lib.box("d", xp - 0.030, xp - 0.0052, Y(yl + 0.010), Y(yl - 0.010), zc - 0.0185, zc - 0.0165, mat="zinc", bevel=0.0005)], asm=ck)
    lib.join(f"check_bolts_{sn}", [lib.cyl("b", (xp - 0.001, Y(yl + 0.002), zc + d), (xp + 0.0008, Y(yl + 0.002), zc + d), 0.0075, seg=20, mat="zinc") for d in (-0.021, 0.021)]
             + [lib.cyl("b", (xp + 0.0008, Y(yl + 0.002), zc + d), (xp + 0.0042, Y(yl + 0.002), zc + d), 0.0052, seg=6, mat="zinc", smooth=None) for d in (-0.021, 0.021)], asm=ck)
    for asm in (a, gl, hd, mi, tr, ws, hg, ck):
        for ob in asm.parts:
            side(ob)


# --------------------------------------------------------------------------
# hardtop sides
# --------------------------------------------------------------------------
SEAL_F = 0.020                       # width of the rubber round the large front pane
SW_F = [(1.868, 1.376), (2.514, 1.376), (2.514, 1.783), (1.868, 1.783)]      # side window: front pane ...
SW_R = [(2.560, 1.380), (2.725, 1.380), (2.725, 1.765), (2.560, 1.765)]      # ... and the small one behind a painted bar (side photo)
X_CW = 2.841                         # corner window: from here on the side ...
Y_CW = 0.652                         # ... round to here on the rear face
Z_W0, Z_W1 = 1.365, 1.785            # sill and head of the hardtop windows
SEAL = 0.016                         # width of the rubber the glasses sit in


def corner_cutter(sy, g):
    """Volume of the corner window grown by g: wraps from the body side round to the rear face."""
    c = cprism(lib.rect2d(X_CW - g, 3.5, Z_W0 - g, Z_W1 + g, 0.045 + g), "XZ", sy * 0.71, sy * 0.95)
    y0, y1 = sorted((sy * (Y_CW - g), sy * 0.95))
    return lib.boolean_cut(c, [cprism(lib.rect2d(y0, y1, Z_W0 - g, Z_W1 + g, 0.045 + g), "YZ", XR - 0.09, 3.5)], op="UNION")


ROOF_BOLTS = {}                      # filled by build_hardtop, used by build_roof


def build_hardtop(sy, sn, side_):
    a = Asm(f"body_hardtop_{sn}", f"Hardtop side, {side_}", G, out=(0, sy, 0.3), info={
        "Material": "Pressed steel",
        "Windows": "Side window with a pop-out vent, curved corner glass", "Centering": "A pin under the front pillar goes into the tub",
    })
    zg = S.Z_GUTTER
    path = rear_path(sy, S.X_DOOR_REAR - JOG)
    zp_ = zg - 0.0040                                        # the roof's packing (63162) lies on the side panels
    pn = wall(f"hardtop_panel_{sn}", path, SK, ZC + 0.004, zp_, mat=BODY)
    lib.boolean_cut(pn, [cprism(grow(SW_F, SEAL_F, 0.042), "XZ", sy * 0.6, sy * 0.95), cprism(grow(SW_R, SEAL, 0.030), "XZ", sy * 0.6, sy * 0.95), corner_cutter(sy, SEAL),
                         cprism([(1.70, 1.0), (S.X_DOOR_REAR, 1.0), (S.X_DOOR_REAR, Z_SLAB + 0.030), (S.X_DOOR_REAR - JOG, Z_SLAB + 0.060), (1.70, Z_SLAB + 0.060)], "XZ", -1, 1)])
    a.add(tilt(pn))
    Y = lambda d: sy * (YB - d)
    # the rail over the door is a part of its own, with a second, smaller one closing it from inside (owner of a 1979 BJ40, IH8MUD, 22 and
    # 23 Dec 2026). Shape: photos of the aftermarket "front door upper support panel" (face 0.07 of the length high, slots and studs at the
    # measured fractions) and of the rail and its cover on and off a 1969 FJ40 (IH8MUD thread 1221544): the roof bolts go through its top
    # flange. No number for either in figs. 61-51, 61-53 and 67-51
    rl = Asm(f"body_roof_rail_{sn}", f"Roof side rail above the door, {side_}", G, parent=a, out=(-0.5, 0.3 * sy, 0.6), info={
        "Material": "Pressed steel", "Location": "Between the windshield frame and the hardtop side", "Fixing": "Three bolts up into the roof, a screw at the pillar",
    })
    xr1, zt_, t = S.X_DOOR_REAR - 0.0005, 1.8458, 0.0016
    DF, DI, ZB = 0.0415, 0.0540, 1.7935                          # the face stands just behind the door's seal; inner edge, bottom
    L_ = xr1 - X_RAIL_F
    fx = lambda f: xr1 - f * L_                                   # fraction of the length from the rear end
    slab = lambda x0, x1, d0, d1, z0, z1, bv=0.0004: lib.box("r", x0, x1, *sorted((Y(d1), Y(d0))), z0, z1, mat=BODY, bevel=bv)
    fc = lib.prism("r", lib.fillet2d([(X_RAIL_F, zt_, 0.001), (X_RAIL_F, ZB + 0.024, 0.016), (X_RAIL_F + 0.030, ZB, 0.022), (xr1 - 0.010, ZB, 0.004), (xr1, ZB + 0.010, 0.004), (xr1, zt_, 0.001)], n=8),
                   "XZ", *sorted((Y(DF), Y(DF + t))), mat=BODY, bevel=0.0004,
                   holes=[lib.rect2d(fx(f) - 0.0075, fx(f) + 0.0075, 1.8155, 1.8235, 0.0039, 5) for f in (0.066, 0.313, 0.560, 0.806, 0.866)]
                   + [lib.rect2d(fx(0.956) - 0.0100, fx(0.956) + 0.0100, 1.8080, 1.8300, 0.0095, 8)])
    tf = lib.prism("r", [(X_RAIL_F, Y(0.0045)), (S.X_DOOR_REAR - JOG - 0.0006, Y(0.0045)), (xr1, Y(0.0045)), (xr1, Y(DI)), (X_RAIL_F + 0.040, Y(DI)), (X_RAIL_F + 0.040, Y(DF + t)), (X_RAIL_F, Y(DF + t))],
                   "XY", zt_ - t, zt_, mat=BODY, bevel=0.0004, holes=[lib.circle2d(fx(f), Y(0.0495), 0.0030, 12) for f in (0.155, 0.850)] + [lib.circle2d(x, Y(0.0200), 0.0036, 16) for x in DOOR_ROOF_BOLTS])       # the roof bolts' holes: cut here, a cut in the joined mesh left the cutters standing
    rail_ = [fc, tf, slab(X_RAIL_F, S.X_DOOR_REAR - JOG - 0.0006, 0.0020, 0.0046, Z_RAIL, zt_),             # hemmed outer edge: it holds the rubber strip
             slab(X_RAIL_F, S.X_DOOR_REAR - JOG - 0.0006, 0.0020, 0.0110, Z_RAIL, Z_RAIL + t),
             slab(X_RAIL_F + 0.040, xr1 - 0.006, DF + 0.0002, DI, ZB, ZB + t), slab(X_RAIL_F + 0.040, xr1 - 0.006, DI - t, DI, ZB, ZB + 0.0070)]
    lug = lib.prism("r", lib.fillet2d([(xr1 - 0.022, 1.797, 0.001), (S.X_DOOR_REAR + 0.024, 1.799, 0.005), (S.X_DOOR_REAR + 0.024, 1.816, 0.005), (xr1 - 0.022, 1.820, 0.001)], n=5), "XZ",
                    *sorted((Y(0.0450), Y(0.0450 + t))), mat=BODY, bevel=0.0004)
    rail_ += [lug, slab(xr1 - 0.022, xr1 - 0.004, DF + t - 0.0003, 0.0453, 1.798, 1.819)]
    rail_ = side(lib.join(f"hardtop_rail_{sn}", rail_, asm=rl))
    studs = [side(lib.join("s", [lib.cyl("s", (fx(f), Y(0.0490), zt_ - 0.0002), (fx(f), Y(0.0490), zt_ + 0.0014), 0.0068, seg=18, mat="zinc"),
                                 lib.cyl("s", (fx(f), Y(0.0490), zt_), (fx(f), Y(0.0490), zt_ + 0.0105), 0.0029, seg=12, mat="zinc")])) for f in (0.045, 0.505)]
    lib.join(f"roof_rail_studs_{sn}", studs, asm=rl)
    side(lib.join(f"roof_rail_screw_{sn}", [lib.cyl("s", (S.X_DOOR_REAR + 0.014, Y(0.0450 + t), 1.8075), (S.X_DOOR_REAR + 0.014, Y(0.0482 + t), 1.8075), 0.0052, seg=18, mat="zinc", edge=0.0008)], asm=rl))
    side(lib.box(f"roof_rail_strip_{sn}", X_RAIL_F + 0.012, S.X_DOOR_REAR - JOG - 0.006, *sorted((Y(0.0108), Y(0.0032))), 1.8323, Z_RAIL - 0.0001, mat="rubber", asm=rl, bevel=0.0008))
    # the smaller piece: a folded strip that closes the rail from inside, its bottom leg under the rail's
    rc = Asm(f"body_roof_rail_cover_{sn}", f"Inner cover of the rail above the door, {side_}", G, parent=rl, out=(0, -0.5 * sy, -0.8), info={
        "Material": "Pressed steel", "Location": "Closes the rail from inside the cab"})
    xa, xb, tc = X_RAIL_F + 0.047, xr1 - 0.026, 0.0012
    o_ = lib.fillet2d([(DF + 0.0030, ZB - 0.0003 - tc, 0), (DI + 0.0004 + tc, ZB - 0.0003 - tc, 0.0075), (DI + 0.0004 + tc, 1.8385, 0)], n=6)
    i_ = lib.fillet2d([(DF + 0.0030, ZB - 0.0003, 0), (DI + 0.0004, ZB - 0.0003, 0.0063), (DI + 0.0004, 1.8385, 0)], n=6)
    ring_ = [(d, z) for d, z in o_] + [(d, z) for d, z in reversed(i_)]
    side(lib.loft(f"roof_rail_cover_{sn}", [[(x, Y(d), z) for d, z in ring_] for x in (xa, xb)], mat=BODY, asm=rc, smooth=35))
    side(lib.join(f"roof_rail_cover_screws_{sn}", [lib.cyl("s", (x, Y(0.0478), ZB - 0.0003 - tc), (x, Y(0.0478), ZB - 0.0024 - tc), 0.0040, seg=16, mat="zinc", edge=0.0006)
                                                   for x in (xa + 0.040, (xa + xb) / 2, xb - 0.040)], asm=rc))
    tilt(lib.box(f"hardtop_pillar_{sn}", S.X_DOOR_REAR, S.X_DOOR_REAR + 0.045, Y(SK + 0.040), Y(SK), ZC + 0.004, zp_ - 0.0005, mat=BODY, asm=a,
                 bevel=0.003))
    tilt(lib.box(f"hardtop_rear_post_{sn}", XR - 0.040, XR - SK, sy * Y_POST, sy * (Y_POST + 0.030), ZC + 0.004, zp_ - 0.0005, mat=BODY, asm=a,
                 bevel=0.002))
    base = rear_path(sy, S.X_DOOR_REAR + 0.006)
    sill = wall(f"hardtop_sill_{sn}", offset_poly(base, SK), 0.030, ZC + 0.004, ZC + 0.008, mat=BODY, asm=a)
    topf = wall(f"hardtop_top_flange_{sn}", offset_poly(base, SK), 0.030, zp_ - 0.003, zp_, mat=BODY, asm=a)
    # 61539 (fig. 61-51): packing between the hardtop side and the tub; six screws 91665-40625 a side hold the panel down
    pk = Asm(f"body_hardtop_packing_{sn}", f"Hardtop side to tub packing, {side_}", G, parent=a, out=(0, 0.25 * sy, -1), info={"Material": "Rubber", "Location": "Between the hardtop side and the body tub"})
    pack = wall(f"hardtop_packing_{sn}", offset_poly(rear_path(sy, S.X_DOOR_REAR + 0.0490), -0.0006), 0.034, ZC + 0.0002, ZC + 0.0038, mat="rubber", asm=pk)
    ends = [0.060, 0.300, 0.540, 0.780, 1.020, -0.060]
    hb = plan_points(base, SK + 0.017, ends if sy < 0 else [-u for u in ends])
    for ob in (sill, pack):
        bolt_holes(ob, hb, ZC - 0.002, ZC + 0.012)
    # 65839 (fig. 61-51): the small rubber plate ahead of the packing; the pin under the front pillar goes through its hole into the tub
    # (shape: photo of the part, IH8MUD, 23 Dec 2026: hole 0.6 x 0.47 of its width, one side slanted, a small notch)
    lib.lathe(f"hardtop_pin_{sn}", [(0.0, 0.0), (0.0125, 0.0), (0.0125, 0.0024), (0.0082, 0.0028), (0.0082, 0.0440), (0.0050, 0.0540), (0.0, 0.0540)],
              origin=(PIN[0], sy * (YB - PIN[1]), ZC + 0.0044), axis=(0, 0, -1), seg=28, mat="steel", asm=a, smooth=40)
    sp = Asm(f"body_hardtop_spacer_{sn}", f"Hardtop pillar spacer, {side_}", G, parent=a, out=(0, 0.25 * sy, -1), info={"Material": "Rubber", "Location": "Around the centering pin under the front pillar"})
    xs0, xs1 = S.X_DOOR_REAR + 0.0008, S.X_DOOR_REAR + 0.0478
    lib.prism(f"hardtop_spacer_{sn}", [(x, Y(d)) for x, d in lib.fillet2d([(xs0, 0.0004, 0.003), (xs1, 0.0004, 0.002), (xs1, 0.0280, 0.004), (xs1 - 0.0110, 0.0430, 0.004), (xs0 + 0.0050, 0.0430, 0.002),
                                                                          (xs0 + 0.0050, 0.0390, 0.001), (xs0, 0.0390, 0.002)], n=5)], "XY", ZC + 0.0002, ZC + 0.0018, mat="rubber", asm=sp, bevel=0.0004,
              holes=[[(PIN[0] + 0.0140 * math.cos(u), Y(PIN[1]) + 0.0110 * math.sin(u)) for u in (2 * math.pi * k / 32 for k in range(32))]])
    sb = Asm(f"body_hardtop_bolts_{sn}", f"Hardtop side bolts, {side_}", G, parent=a, out=(0, -0.2 * sy, 1), info={"Quantity": "6 each side", "Size": "M6 x 25 mm"})
    m6(f"hardtop_bolts_{sn}", hb, ZC + 0.008, 1, 0.025, asm=sb)
    ROOF_BOLTS[sn] = rb = plan_points(base, SK + 0.017, [u if sy < 0 else -u for u in (0.050, 0.180, 0.320, 0.460, 0.600, 0.740, 0.880, 1.020, 1.140)])
    tb = [(x, _lean(y, zg)) for x, y in rb]
    tilt(topf)
    bolt_holes(topf, tb, zg - 0.02, zg + 0.01)
    db = [(x, sy * (yb(x) - 0.020 - (Z_RAIL - ZC) * TUMBLE)) for x in DOOR_ROOF_BOLTS]
    ROOF_BOLTS[sn] = (tb, db)

    w = Asm(f"body_side_window_{sn}", f"Side window and vent pane, {side_}", G, parent=a, out=(0, sy, 0), info={"Type": "Fixed front pane, pop-out vent behind it"})
    e = 0.0015
    for nm, q, sl, r, d in (("front", SW_F, SEAL_F, 0.042, 0.007), ("rear", SW_R, SEAL, 0.030, 0.003)):
        tilt(lib.prism(f"side_window_frame_{nm}_{sn}", grow(q, sl, r), "XZ", Y(-d), Y(0.024), holes=[grow(q, 0.0, r)], mat="rubber", asm=w, bevel=0.003))
        tilt(lib.prism(f"side_glass_{nm}_{sn}", grow(q, e, r), "XZ", Y(0.004), Y(0.009), mat="glass", asm=w, bevel=0.0))
    tilt(lib.box(f"side_window_strip_{sn}", SW_F[1][0] + 0.004, SW_F[1][0] + 0.011, Y(-0.0085), Y(-0.0065), SW_F[0][1] + 0.01, SW_F[2][1] - 0.01, mat="steel_brushed", asm=w, bevel=0.0008))
    # the vent pane swings out on two hinges at its front edge (62713A) and is held by a lock at the rear
    # one (62910): catalogue 6152 (MB6004E); hinges after photos 37 and 2 of the 1978 car, lock after the
    # side photo of the same car (z 1.54), shape by eye
    tilt(lib.box(f"side_window_lock_{sn}", 2.686, 2.760, Y(0.034), Y(0.0245), 1.530, 1.550, mat="copper", asm=w, bevel=0.003))
    tilt(lib.cyl(f"side_window_lock_knob_{sn}", (2.694, Y(0.0085), 1.540), (2.694, Y(0.040), 1.540), 0.0085, seg=18, edge=0.002, mat="steel_brushed", asm=w))
    for k, z in enumerate((1.470, 1.690)):
        tilt(lib.box(f"side_window_hinge_{sn}_{k}", 2.500, 2.566, Y(0.034), Y(0.0245), z - 0.009, z + 0.009, mat="copper", asm=w, bevel=0.003))
        tilt(lib.cyl(f"side_window_hinge_knob_{sn}_{k}", (2.580, Y(0.016), z), (2.580, Y(0.040), z), 0.0085, seg=18, edge=0.002, mat="steel_brushed", asm=w))

    cg = Asm(f"body_corner_glass_{sn}", f"Corner glass, {side_}", G, parent=a, out=(0.7, sy * 0.7, 0), info={"Type": "Curved glass in a rubber gasket"})
    seal = wall(f"corner_seal_{sn}", offset_poly(path, -0.004), SK + 0.010, ZC + 0.02, zg - 0.02, mat="rubber")
    lib.boolean_cut(seal, [corner_cutter(sy, SEAL)], op="INTERSECT")
    lib.boolean_cut(seal, [corner_cutter(sy, 0.0)])
    cg.add(tilt(seal))
    glass = wall(f"corner_glass_{sn}", path, 0.005, ZC + 0.02, zg - 0.02, mat="glass")
    lib.boolean_cut(glass, [corner_cutter(sy, 0.0015)], op="INTERSECT")
    cg.add(tilt(glass))


# --------------------------------------------------------------------------
# roof: a thin crowned cap, level at the gutter, its crown falling toward the windscreen
# --------------------------------------------------------------------------
RX0, RX1 = 0.962, XR + 0.014


def y_gutter(x):
    return yb(x) - (S.Z_GUTTER - ZC) * TUMBLE


def roof_outline(g, r_f=0.075, r_r=0.112):
    """Plan of the roof grown by g over the gutter line."""
    wf, wr = y_gutter(RX0) + g, y_gutter(XR) + g
    x0, x1 = RX0 - g + 0.014, RX1 + g - 0.014
    rf, rr = max(r_f + g - 0.014, 0.012), max(r_r + g - 0.014, 0.012)
    return lib.fillet2d([(x0, -wf, rf), (S.X_TAPER, -wr, 5.0), (x1, -wr, rr), (x1, wr, rr), (S.X_TAPER, wr, 5.0), (x0, wf, rf)], n=12)


def z_crown(x, y):
    zr = S.Z_ROOF - 0.0005
    d = 0.046 * (max(1.85 - x, 0) / 0.88) ** 2 + 0.018 * (max(x - 1.85, 0) / 1.15) ** 2
    return zr - d - 0.030 * (y / 0.80) ** 2


def build_roof():
    a = Asm("body_roof", "Roof cap", G, out=(0, 0, 1), info={
        "Material": "Glass-fibre reinforced plastic",
        "Colour": "White on every body colour",
    })
    zg = S.Z_GUTTER
    R, lip = 0.150, 0.013
    loops = [[(x, y, zg) for x, y in roof_outline(0.0)], [(x, y, zg) for x, y in roof_outline(0.013)],
             [(x, y, zg + 0.004) for x, y in roof_outline(0.0142)], [(x, y, zg + lip) for x, y in roof_outline(0.0130)]]
    last = None
    for d in (0.003, 0.008, 0.016, 0.028, 0.045, 0.067, 0.093, 0.120, R):
        e = (1 - (1 - d / R) ** 2.3) ** (1 / 2.3)
        last = roof_outline(0.013 - d)
        loops.append([(x, y, zg + lip + (z_crown(x, y) - zg - lip) * e) for x, y in last])
    for k in range(1, 9):
        t = k / 8
        row = []
        for x, y in last:
            xx, yy = lerp(x, clamp(x, RX0 + 0.60, RX1 - 0.60), t), y * (1 - t)
            row.append((xx, yy, z_crown(xx, yy)))
        loops.append(row)
    bm = bmesh.new()
    grid(bm, [lp + [lp[0]] for lp in loops[1:]])
    cap = open_sheet("roof_shell", bm, (0, -1, 0), thick=0.005, mat=ROOF, smooth=40)
    a.add(cap)
    lib.prism("roof_flange", roof_outline(0.012), "XY", zg + 0.0002, zg + 0.004, holes=[roof_outline(-0.040)], mat=ROOF, asm=a, bevel=0.0)
    # drip rail along both sides and round the rear
    gp = [(x, y) for x, y in lib.fillet2d([(1.005, -y_gutter(1.005), 0), (S.X_TAPER, -y_gutter(XR), 0.4), (XR, -y_gutter(XR), RC), (XR, y_gutter(XR), RC),
                                           (S.X_TAPER, y_gutter(XR), 0.4), (1.005, y_gutter(1.005), 0)], n=10)]
    strip_plan("roof_gutter", gp, [(-0.0008, zg - 0.007), (-0.009, zg - 0.007), (-0.009, zg - 0.0002), (-0.0008, zg - 0.0002)], mat=BODY, asm=a, smooth=50)
    yf = y_gutter(1.0) - 0.006
    lib.box("roof_front_header", 0.992, 1.062, -yf, yf, S.Z_SCREEN_TOP + 0.002, zg + 0.0002, mat=BODY, asm=a, bevel=0.001)
    rh = lib.box("roof_rear_header", XR - 0.040, XR, -Y_POST, Y_POST, 1.806, zg - 0.0042, mat=BODY, asm=a, bevel=0.003)
    # 63162 (fig. 61-53): packing round both sides and the rear, between the roof and the panels under it
    pk = Asm("body_roof_packing", "Roof packing", G, parent=a, out=(0, 0, -1), info={"Material": "Rubber", "Location": "Between the roof cap and the hardtop sides"})
    pp = [(x, y) for x, y in lib.fillet2d([(1.0640, -y_gutter(1.0640), 0), (S.X_TAPER, -y_gutter(XR), 0.4), (XR, -y_gutter(XR), RC), (XR, y_gutter(XR), RC),
                                           (S.X_TAPER, y_gutter(XR), 0.4), (1.0640, y_gutter(1.0640), 0)], n=10)]
    pck = strip_plan("roof_packing", pp, [(0.0004, zg - 0.0038), (0.0360, zg - 0.0038), (0.0360, zg - 0.0002), (0.0004, zg - 0.0002)], mat="rubber", asm=pk, smooth=50)
    # 91666-40625 (24) and 91666-40630 (6): thirty screws hold the cap; the numbers are the catalogue's, the spacing is by eye
    rb = Asm("body_roof_bolts", "Roof bolts", G, parent=a, out=(0, 0, -1.6), info={"Quantity": "30", "Size": "24 of M6 x 25 mm, 6 of M6 x 30 mm"})
    rear = [(XR - 0.022, y) for y in (-0.480, -0.288, -0.096, 0.096, 0.288, 0.480)]
    side_b = [q for sn in ("L", "R") for q in ROOF_BOLTS[sn][0]]
    door_b = [q for sn in ("L", "R") for q in ROOF_BOLTS[sn][1]]
    bolt_holes(pck, side_b + door_b + rear, zg - 0.01, zg + 0.01)
    bolt_holes(rh, rear, 1.79, zg + 0.01)
    m6("roof_bolts_sides", side_b, zg - 0.0070, -1, 0.0095, asm=rb)
    m6("roof_bolts_doors", door_b, 1.8458 - 0.0016, -1, 0.0083, asm=rb, h=0.0030)      # under the rail's top flange
    m6("roof_bolts_rear", rear, 1.806, -1, 0.0465, asm=rb, h=0.0030)

    hl_ = Asm("body_headlining", "Headlining", G, parent=a, out=(0, 0, -1))
    hp = lib.fillet2d([(1.070, -0.680, 0.06), (S.X_TAPER, -0.740, 0.3), (XR - 0.070, -0.740, 0.08), (XR - 0.070, 0.740, 0.08), (S.X_TAPER, 0.740, 0.3),
                       (1.070, 0.680, 0.06)], n=6)
    lib.prism("headlining", hp, "XY", 1.858, 1.863, mat="body_headlining", asm=hl_, bevel=0.002)
    # 81240 (fig. 81-24): a small lamp with a white lens and a switch lever below, on the left B-pillar (photos 41 and 56)
    dl = Asm("body_dome_lamp", "Interior lamp", G, parent=next(x for x in lib.ASSEMBLIES if x.key == "body_hardtop_L"), out=(0, 1, 0), info={"Location": "On the pillar behind the driver's door"})
    xd, zd, yd = S.X_DOOR_REAR + 0.0225, 1.700, -(YB - SK - 0.040)
    pl = lambda g: lib.rect2d(xd - 0.0215 + g, xd + 0.0215 - g, zd - 0.032 + g, zd + 0.032 - g, 0.008)
    tilt(lib.prism("dome_lamp_base", pl(0.0), "XZ", yd + 0.0004, yd + 0.0060, mat="plastic_black", asm=dl, bevel=0.001))
    tilt(lib.prism("dome_lamp_lens", pl(0.0006), "XZ", yd + 0.0060, yd + 0.0200, mat="body_lamp_white", asm=dl, bevel=0.006, bevel_seg=4))
    tilt(lib.prism("dome_lamp_switch", [(xd - 0.002, zd - 0.034), (xd + 0.003, zd - 0.034), (xd + 0.007, zd - 0.045), (xd + 0.003, zd - 0.046)], "XZ", yd + 0.004, yd + 0.008,
                   mat="plastic_grey", asm=dl, bevel=0.0008))


# --------------------------------------------------------------------------
# rear doors
# --------------------------------------------------------------------------
def build_rear_door(sy, sn, side_):
    a = Asm(f"body_rear_door_{sn}", f"Rear door, {side_}", G, out=(1, 0, 0), info={
        "Type": "Side-hinged, one of a pair",
        "Hinges": "Two, external, on the corner post",
    })
    m = lambda pts: mir(pts, sy) if sy > 0 else list(reversed(mir(pts, sy)))
    xi, xo = XR - 0.040, XR
    ya, yb_ = 0.002, Y_POST - 0.004
    z0, z1 = Z_RD0, 1.802
    outer = m(lib.rect2d(ya, yb_, z0, z1, 0.010, 4))
    WQ = m([(0.078, 1.368), (0.462, 1.368), (0.462, 1.742), (0.078, 1.742)])
    yh, zh = 0.052, 1.205
    sh = lib.prism(f"rear_door_shell_{sn}", outer, "YZ", xi, xo, holes=[grow(WQ, 0.004, 0.055)], mat=BODY, bevel=0.003)
    cut = [cprism(grow(WQ, SEAL, 0.055), "YZ", xo - 0.012, xo + 0.02),
           cprism(m([(0.0, 1.1135), (0.6, 1.1135), (0.6, 1.1165), (0.0, 1.1165)]), "YZ", xo - 0.0025, xo + 0.02)]        # the crease runs on
    PQ = m(lib.rect2d(0.052, 0.492, 0.765, 1.062, 0.065, 8))
    pocket = cprism(PQ, "YZ", xo - 0.008, xo + 0.02)
    cut.append(pocket)
    if sy > 0:
        cut.append(ccyl((xi - 0.02, sy * yh, zh), (xo + 0.02, sy * yh, zh), 0.009, seg=16))          # the handle's spindle goes through
    lib.boolean_cut(sh, cut)
    a.add(sh)
    a.add(lib.prism(f"rear_door_pressing_{sn}", inset(PQ, 0.040), "YZ", xo - 0.0085, xo - 0.0015, mat=BODY, bevel=0.005, bevel_seg=3))

    g = Asm(f"body_rear_door_glass_{sn}", f"Rear door glass, {side_}", G, parent=a, out=(1, 0, 0.2))
    lib.prism(f"rear_door_seal_{sn}", grow(WQ, SEAL - 0.0005, 0.055), "YZ", xo - 0.0118, xo + 0.005, holes=[grow(WQ, 0.0, 0.055)], mat="rubber", asm=g,
              bevel=0.002)
    lib.prism(f"rear_door_glass_{sn}", grow(WQ, 0.0015, 0.055), "YZ", xo - 0.0055, xo - 0.0005, mat="glass", asm=g, bevel=0.0)

    hg = Asm(f"body_rear_door_hinges_{sn}", f"Rear door hinges, {side_}", G, parent=a, out=(1, sy * 0.5, 0))
    ym = lambda y: sy * y
    for k, z in enumerate((0.985, 1.520)):
        # 68830/68840: a forked leaf on the door with three bolts, a block on the post with two (rear photo)
        strap = [(0.484, z - 0.004), (0.492, z - 0.012), (0.515, z - 0.018), (Y_POST - 0.022, z - 0.028), (Y_POST - 0.006, z - 0.028), (Y_POST - 0.006, z + 0.028), (Y_POST - 0.022, z + 0.028),
                 (0.515, z + 0.018), (0.492, z + 0.012), (0.484, z + 0.004)]
        lib.prism(f"rear_hinge_strap_{sn}_{k}", m(strap), "YZ", xo + 0.0002, xo + 0.005, mat=BODY, asm=hg, bevel=0.0015)
        lib.box(f"rear_hinge_leaf_{sn}_{k}", xo + 0.0002, xo + 0.006, *sorted((sy * (Y_POST + 0.006), sy * (Y_POST + 0.048))), z - 0.046, z + 0.046, mat=BODY, asm=hg, bevel=0.002)
        lib.box(f"rear_hinge_block_{sn}_{k}", xo + 0.006, xo + 0.020, *sorted((sy * (Y_POST + 0.008), sy * (Y_POST + 0.046))), z - 0.026, z + 0.026, mat=BODY, asm=hg, bevel=0.003)
        lib.cyl(f"rear_hinge_pin_{sn}_{k}", (xo + 0.0090, sy * Y_POST, z - 0.031), (xo + 0.0090, sy * Y_POST, z + 0.031), 0.0080, seg=16, edge=0.001, mat=BODY, asm=hg)
        lib.join(f"rear_hinge_bolts_{sn}_{k}", [lib.bolt_circle("b", (xo + d, sy * y, zz), (1, 0, 0), 0.0001, 1, 0.0058, 0.004, mat="zinc")
                                                for y, zz, d in ((0.500, z, 0.005), (Y_POST - 0.020, z - 0.014, 0.005), (Y_POST - 0.020, z + 0.014, 0.005),
                                                                 *((Y_POST + dy, z + dz, 0.006) for dy in (0.0155, 0.0385) for dz in (-0.036, 0.036)))], asm=hg).data.shade_flat()

    if sy > 0:                                                    # the doors meet on a rubber strip, set back in the joint
        lib.box("rear_door_meeting_strip", xi + 0.004, xo - 0.007, -ya + 0.0002, ya - 0.0002, z0 + 0.006, z1 - 0.006, mat="rubber", asm=a, bevel=0.0)
        hd = Asm("body_rear_door_handle", "Rear door handle", G, parent=a, out=(1, 0, 0), info={"Type": "Turning lever"})
        lib.cyl("rear_handle_escutcheon", (xo, yh, zh), (xo + 0.008, yh, zh), 0.020, seg=28, edge=0.002, mat="plastic_black", asm=hd)
        lib.cyl("rear_handle_stem", (xi - 0.004, yh, zh), (xo + 0.028, yh, zh), 0.0090, seg=18, mat="chrome", asm=hd)
        lib.prism("rear_handle_lever", lib.fillet2d([(yh - 0.016, zh - 0.014, 0.008), (yh + 0.030, zh - 0.011, 0.02), (yh + 0.112, zh - 0.006, 0.006),
                                                     (yh + 0.112, zh + 0.010, 0.006), (yh - 0.016, zh + 0.014, 0.008)], n=4), "YZ", xo + 0.020, xo + 0.032,
                  mat="chrome", asm=hd, bevel=0.004)
        lib.cyl("rear_handle_lock", (xo + 0.031, yh, zh), (xo + 0.034, yh, zh), 0.007, seg=16, mat="chrome", asm=hd)
        # inside (fig. 67-62, photo of the open doors): rim lock with its thumb lever, grab handle, stay; shapes by eye
        lt = Asm("body_rear_door_latch_R", "Rear door latch", G, parent=a, out=(-1, 0, 0))
        lib.prism("rear_latch_case", lib.rect2d(0.010, 0.072, zh - 0.062, zh + 0.052, 0.008), "YZ", xi - 0.024, xi, mat="zinc", asm=lt, bevel=0.003)
        lib.box("rear_latch_bolt", xi - 0.018, xi - 0.006, -0.010, 0.012, zh - 0.018, zh + 0.012, mat="steel", asm=lt, bevel=0.002)
        lib.tube("rear_latch_lever", [(xi - 0.026, yh, zh), (xi - 0.034, yh, zh - 0.016), (xi - 0.034, yh + 0.006, zh - 0.070), (xi - 0.040, yh + 0.010, zh - 0.112)], [0.0085, 0.0070, 0.0060, 0.0080],
                 seg=12, mat="steel", asm=lt)
        lib.cyl("rear_latch_boss", (xi - 0.031, yh, zh), (xi - 0.0235, yh, zh), 0.0130, seg=20, edge=0.0015, mat="steel", asm=lt)
        lib.join("rear_latch_screws", [lib.cyl("s", (xi - 0.0262, y, z), (xi - 0.0238, y, z), 0.0046, seg=12, mat="zinc") for y in (0.019, 0.063) for z in (zh - 0.052, zh + 0.042)], asm=lt)
        lib.tube("rear_grab_handle", [(xi - 0.001, 0.120, 1.322), (xi - 0.034, 0.128, 1.316), (xi - 0.040, 0.180, 1.300), (xi - 0.034, 0.232, 1.316), (xi - 0.001, 0.240, 1.322)],
                 0.0085, fillet=0.020, seg=12, mat="plastic_black", asm=lt)

        # licence plate carrier with its two lamps hangs on the pressing of the right-hand door
        pl = Asm("body_plate_lamp", "Licence plate carrier and lamps", G, parent=a, out=(1, 0, 0))
        yc = 0.272
        lib.prism("plate_carrier", lib.rect2d(yc - 0.155, yc + 0.155, 0.772, 0.932, 0.014), "YZ", xo + 0.006, xo + 0.009, mat="plastic_black", asm=pl, bevel=0.001)
        for k, y in enumerate((yc - 0.068, yc + 0.068)):
            lib.box(f"plate_lamp_stalk_{k}", xo - 0.0018, xo + 0.034, y - 0.026, y + 0.026, 0.926, 1.018, mat="plastic_black", asm=pl, bevel=0.007)
            lib.box(f"plate_lamp_cap_{k}", xo + 0.0005, xo + 0.046, y - 0.031, y + 0.031, 1.012, 1.050, mat="chrome", asm=pl, bevel=0.010, bevel_seg=4)
            lib.box(f"plate_lamp_lens_{k}", xo + 0.030, xo + 0.043, y - 0.024, y + 0.024, 0.994, 1.014, mat="lamp_clear", asm=pl, bevel=0.003)
        lib.join("plate_stays", [lib.box("s", xo - 0.0018, xo + 0.0065, y - 0.010, y + 0.010, 0.800, 0.830, mat="steel_dark", bevel=0.001)
                                 for y in (yc - 0.10, yc + 0.10)], asm=pl)
    else:
        lt = Asm("body_rear_door_latch_L", "Rear door shoot bolts", G, parent=a, out=(-1, 0, 0), info={"Type": "Top and bottom bolts on one lever"})
        # the lever sits in an oval cup on the door's inner face; its rods run inside the door and are not modelled
        yr = -0.110
        ov = lambda a_, b_: [(yr + a_ * math.cos(t), zh + b_ * math.sin(t)) for t in (2 * math.pi * k / 36 for k in range(36))]
        lib.prism("rear_bolt_escutcheon", ov(0.030, 0.056), "YZ", xi - 0.007, xi, holes=[ov(0.023, 0.049)], mat="steel_brushed", asm=lt, bevel=0.002)
        lib.prism("rear_bolt_cup", ov(0.0235, 0.0495), "YZ", xi - 0.0020, xi, mat="steel_brushed", asm=lt, bevel=0.0)
        cov = [(yr - 0.135, zh - 0.066), (yr + 0.018, zh - 0.066), (yr + 0.018, zh - 0.060), (yr - 0.034, zh - 0.060), (yr - 0.034, zh + 0.060), (yr + 0.018, zh + 0.060), (yr + 0.018, zh + 0.094),
               (yr - 0.135, zh + 0.094)]                      # fig. 67-61: a plate with a notch, three screws
        lib.prism("rear_door_cover", lib.fillet2d(cov, 0.010, 4), "YZ", xi - 0.0016, xi - 0.0002, mat=BODY, asm=lt, bevel=0.0005)
        _ = [lib.cyl(f"rear_door_cover_screw_{k_}", (xi - 0.0036, y_, z_), (xi - 0.0015, y_, z_), 0.0045, seg=14, edge=0.0008, mat="zinc", asm=lt)
             for k_, (y_, z_) in enumerate(((yr - 0.122, zh), (yr - 0.060, zh + 0.082), (yr - 0.060, zh - 0.054)))]
        lib.cyl("rear_bolt_boss", (xi - 0.018, yr, zh), (xi - 0.0015, yr, zh), 0.0085, seg=18, edge=0.001, mat="steel_brushed", asm=lt)
        lib.tube("rear_bolt_lever", [(xi - 0.014, yr, zh + 0.004), (xi - 0.015, yr, zh - 0.026), (xi - 0.019, yr, zh - 0.052)], [0.0075, 0.0062, 0.0070], seg=12, mat="steel_brushed", asm=lt)
        lib.box("rear_bolt_striker", xi - 0.004, xi, -0.034, -0.004, zh - 0.048, zh + 0.040, mat="zinc", asm=lt, bevel=0.001)
        lib.box("rear_bolt_striker_lip", xi - 0.020, xi - 0.003, -0.034, -0.0285, zh - 0.026, zh + 0.020, mat="zinc", asm=lt, bevel=0.001)
        for nm, z, d in (("top", z1, 1), ("bottom", z0, -1)):     # bolt castings at both ends of the door (69427)
            lib.box(f"rear_bolt_case_{nm}", xi - 0.016, xi, -0.052, -0.022, *sorted((z - d * 0.070, z - d * 0.006)), mat="zinc", asm=lt, bevel=0.003)
            lib.cyl(f"rear_bolt_{nm}", (xi - 0.008, -0.037, z - d * 0.008), (xi - 0.008, -0.037, z + d * 0.0005), 0.0055, seg=14, edge=0.001, mat="steel", asm=lt)


# --------------------------------------------------------------------------
# spare wheel carrier: bent tubes with a plate, hinged at the left corner, latch at the bottom
# --------------------------------------------------------------------------
def build_carrier():
    a = Asm("body_spare_carrier", "Spare wheel carrier", G, out=(1, -0.4, 0), info={
        "Type": "Swing-out, hinged at the left rear corner",
        "Frame": "Bent steel tube with a mounting plate",
        "Wheel Fixing": "Studs on the wheel's own bolt circle",
    })
    cx, cy, cz = S.SPARE_CENTER
    xt, rt = XR + 0.044, 0.0155
    zu, zl = 1.050, 0.745
    px, py = XR + 0.022, -0.742
    ye, zk = -0.032, 0.718
    lib.tube("carrier_tube_upper", [(px, py, zu), (xt, -0.680, zu), (xt, -0.270, zu), (xt, -0.130, 0.860), (xt, ye, zk)], rt, fillet=0.09, seg=18,
             mat=BODY, asm=a)
    lib.tube("carrier_tube_lower", [(px, py, zl), (xt, -0.680, zl), (xt, -0.085, zl - 0.004)], rt, fillet=0.06, seg=18, mat=BODY, asm=a)
    lib.tube("carrier_tube_post", [(xt, -0.655, zl), (xt, -0.655, zu)], 0.0125, seg=16, mat=BODY, asm=a)
    for nm, z in (("upper", zu), ("lower", zl)):
        lib.box(f"carrier_hinge_bracket_{nm}", XR - 0.001, px + 0.012, py - 0.034, py + 0.034, z - 0.040, z - 0.020, mat=BODY, asm=a, bevel=0.002)
        lib.ring(f"carrier_hinge_eye_{nm}", (px, py, z - 0.019), (px, py, z + 0.019), 0.0185, 0.0072, seg=20, mat=BODY, asm=a)
        lib.cyl(f"carrier_hinge_pin_{nm}", (px, py, z - 0.046), (px, py, z + 0.025), 0.007, seg=12, edge=0.001, mat="zinc", asm=a)
    xp = xt + 0.010
    lib.prism("carrier_plate", lib.rect2d(cy - 0.150, cy + 0.150, zl - 0.010, 1.215, 0.030), "YZ", xp, xp + 0.005,
              holes=[lib.rect2d(cy + s * 0.100 - 0.022, cy + s * 0.100 + 0.022, 0.800, 0.930, 0.015) for s in (-1, 1)], mat=BODY, asm=a, bevel=0.0015)
    face = cx + (S.Y_HUB_FACE - S.Y_WHEEL)                    # the wheel's mounting face
    L = face - (xp + 0.005)
    lib.lathe("carrier_hub", [(0.0, 0.0), (0.112, 0.0), (0.112, 0.006), (0.086, 0.026), (0.080, L - 0.014), (0.096, L - 0.006), (0.096, L), (0.048, L),
                              (0.048, L + 0.008), (0.0, L + 0.008)],
              origin=(xp + 0.005, cy, cz), axis=(1, 0, 0), seg=48, mat=BODY, asm=a, smooth=50)
    lib.bolt_circle("carrier_studs", (face, cy, cz), (1, 0, 0), S.STUD_PCD_R, 6, 0.0058, 0.027, hexagon=False, mat="zinc", asm=a)
    lib.join("carrier_latch", [
        lib.box("l", XR + 0.006, xt + 0.020, ye - 0.016, ye + 0.016, 0.689, 0.706, mat=BODY, bevel=0.002),
        lib.box("l", XR + 0.006, XR + 0.021, ye - 0.014, ye + 0.014, 0.6762, 0.690, mat="zinc", bevel=0.001)], asm=a)
    lib.tube("carrier_latch_lever", [(xt + 0.018, ye + 0.004, 0.700), (xt + 0.030, ye - 0.030, 0.745), (xt + 0.030, ye - 0.085, 0.800)], 0.0075, fillet=0.03,
             seg=12, mat=BODY, asm=a)


def build():
    build_bonnet()
    for s in SIDES:
        build_wing(*s)
    build_bib()
    build_tub()
    build_windscreen()
    for s in SIDES:
        build_door(*s)
    for s in SIDES:
        build_hardtop(*s)
    build_roof()
    for s in SIDES:
        build_rear_door(*s)
    build_carrier()
