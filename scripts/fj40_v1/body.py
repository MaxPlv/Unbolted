"""Body of the FJ40 hardtop (US market, 1976 model year: oval bezel, cowl vent, door vent windows,
two side-hinged rear doors, spare wheel on a swing-out carrier at the left rear corner).

The TUB is the welded shell: floor, firewall with the cowl, door sills, A and B posts, rear body
sides with the wheel boxes. Bolted to it: bib, front wings, bonnet, windscreen frame, doors,
hardtop sides, roof cap, rear doors, spare carrier.

What the neighbours meet here:
  engine bay   : free between the inner wing walls (|Y| < 0.56) from the bib's rear face (X -0.47)
                 to the firewall, below the bonnet's bracing (0.03 under the bonnet top). The cowl
                 top overhangs the firewall forward to X 0.49 as a shallow plenum under the vent
                 (nothing of it below Z 1.172 inside |Y| < 0.50)
  bonnet       : the flat of the top is Y_BONNET wide; with its rounded shoulders it is 0.566 wide
                 and its edges sit on the side panels at Y_INNER_WING
  radiator     : two uprights behind the bib, rear face X -0.459, |Y| 0.286..0.350, with holes for
                 the radiator's mounting bolts (RAD_BOLTS); ties across at Z < 0.662 and
                 Z 1.035..1.066, nothing behind X -0.463 between the uprights
  firewall     : X 0.600..0.604, holes for the steering column, heater hoses, brake and clutch
                 pushrods and the accelerator rod; arch for the gearbox |Y| < 0.22 up to Z 0.86
  floor        : Z 0.655..0.660, open for the tunnel cover |Y| < 0.22 from the firewall to X 1.36,
                 hole r 0.015 at P_FUEL_TANK_OUT
  fuel filler  : hole r 0.036 for the neck at (1.62, 0.78, 0.98) along chassis.FILLER_AXIS, with a
                 rubber grommet; the neck and its cap are chassis.py's. The right-hand door's
                 inner face is Y 0.735 (trim card to 0.725) up to X 1.556
  spare wheel  : stud plate face at X = SPARE_CENTER.x + 0.040, six studs on the wheel's PCD in
                 the wheel's own phase
  body mounts  : the rubber cushions are chassis.py's (top face Z 0.6545, floor underside 0.655)
"""
import math
import os
import bmesh
import bpy
from mathutils import Matrix, Vector

from carkit import lib, mats
from carkit.lib import Asm
from . import spec as S

mats.PALETTE.setdefault("body_mirror", dict(color=(0.9, 0.9, 0.9), metallic=1.0, roughness=0.01))
mats.PALETTE.setdefault("body_badge", dict(color=(0.012, 0.012, 0.013), roughness=0.25, coat=0.8))
mats.PALETTE.setdefault("body_mesh", dict(color=(0.10, 0.105, 0.11), roughness=0.45, coat=0.3,
                                          coat_rough=0.2))
mats.PALETTE.setdefault("body_lamp_base", dict(color=(0.33, 0.34, 0.35), roughness=0.40, coat=0.5,
                                               coat_rough=0.15))
mats.PALETTE.setdefault("body_vinyl", dict(color=(0.045, 0.047, 0.050), roughness=0.62,
                                           bump=(0.18, 500)))
mats.PALETTE.setdefault("body_headlining", dict(color=(0.60, 0.59, 0.54), roughness=0.80,
                                                bump=(0.15, 700)))

BADGE = True                     # False: no maker's lettering on the bezel
try:                             # the filler neck is chassis.py's: the hole follows the way it points
    from .chassis import FILLER_AXIS as _FILLER_AXIS
except Exception:                # chassis.py absent or older: the axis it used on 12 December
    _FILLER_AXIS = (0.10, 0.85, 0.40)
VENT_WINDOWS = True              # False: one-piece door glass (US doors lost the vent window later)

BODY = "paint_body"
ROOF = "paint_roof"
G = "body"
SK = 0.004                       # sheet thickness of the skins
SIDES = ((-1, "L", "left"), (1, "R", "right"))

X0 = S.X_NOSE
XF = S.X_FIREWALL
YB = S.Y_BODY
YF = S.Y_FENDER
YW = S.Y_INNER_WING
ZW = S.Z_WING_TOP

# bonnet section
BON_Y = 0.566                    # half width over the shoulders (sits on the side panels)
BON_R = 0.070                    # shoulder radius
BON_SKIRT = 0.080                # the edge hangs this far below the top
BON_RIB = 0.005                  # centre rib
NOSE_R = 0.035
NOSE_LIP = 0.012
X_BON_F = X0 - 0.004
X_BON_R = 0.484
# cowl
X_COWL_F = 0.490                 # front edge of the cowl top
X_RAMP = 0.615                   # the cowl top rises from the bonnet line to Z_COWL here
Z_COWL_F = 1.196
RAMP = (S.Z_COWL - Z_COWL_F) / (X_RAMP - X_COWL_F)
Z_PLENUM = 1.172
# windscreen
X_SCR = 0.620                    # front face of the frame at its base
Z_SCR = S.Z_COWL
RAKE = (S.X_SCREEN_TOP - X_SCR) / (S.Z_SCREEN_TOP - Z_SCR)
SCR_T = 0.035                    # frame thickness
# doors
X_D0, X_D1 = S.X_DOOR_FRONT + 0.004, S.X_DOOR_REAR - 0.004
Z_D0 = 0.690                     # bottom edge of the doors
Z_DT = 1.775                     # top of the door window frames
Y_DIN = 0.735                    # inner face of the doors
# upper body
TUMBLE = (S.Y_BODY - S.Y_ROOF_GUTTER) / (S.Z_GUTTER - S.Z_WAIST)
RC = 0.090                       # plan radius of the rear corners
XR = S.X_BODY_REAR
Y_POST = 0.470                   # half width of the rear door opening
Z_RD0 = 0.680                    # bottom edge of the rear doors
Z_RAIL = 1.778                   # underside of the roof rails over the doors
X_RAIL_F = 0.777                 # front ends of the roof rails
# rear lamps
Y_TAIL, Z_TAIL = 0.640, 1.040
Z_REFL = 0.900
# front lamps (on the front face of the wings)
Y_FLAMP, Z_FLAMP = 0.690, 0.850
# headlamps
Y_HL, Z_HL = 0.375, 0.900


# --------------------------------------------------------------------------
# small helpers
# --------------------------------------------------------------------------
def lerp(a, b, t):
    return a + (b - a) * t


def z_bonnet(x):
    return lerp(S.Z_BONNET_FRONT, S.Z_BONNET_REAR, (x - X0) / (XF - X0))


def z_cowl(x):
    return S.Z_COWL - max(X_RAMP - x, 0.0) * RAMP


def y_up(z):
    """Half width of the upper body (it leans in above the waist)."""
    return YB - max(z - S.Z_WAIST, 0.0) * TUMBLE


def warp(ob, fn):
    for v in ob.data.vertices:
        v.co = Vector(fn(v.co.x, v.co.y, v.co.z))
    return ob


def _lean(y, z):
    w = min(max((abs(y) - Y_POST) / (YB - RC - Y_POST), 0.0), 1.0)
    return y - math.copysign(max(z - S.Z_WAIST, 0.0) * TUMBLE * w, y)


def tilt(ob):
    """Lean a part built upright at the tub width inward like the upper body. The rear door
    posts stay where they are, the panel between them and the corner takes up the difference."""
    return warp(ob, lambda x, y, z: (x, _lean(y, z), z))


def rake(ob):
    """Lean a part built upright on the cowl back like the windscreen."""
    return warp(ob, lambda x, y, z: (x + (z - Z_SCR) * RAKE, y, z))


def ramp(ob):
    """Drop a part built at Z_COWL onto the sloping front of the cowl top."""
    return warp(ob, lambda x, y, z: (x, y, z - max(X_RAMP - x, 0.0) * RAMP))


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


def _font(*names):
    for n in names:
        for d in ("/System/Library/Fonts/Supplemental/", "/Library/Fonts/",
                  "/usr/share/fonts/truetype/liberation/"):
            if os.path.exists(d + n):
                return bpy.data.fonts.load(d + n, check_existing=True)
    return None


def _text_bm(body, size, depth, font=None, spacing=1.0):
    """Raised lettering as a bmesh lying in the XY plane, centred on the origin."""
    cu = bpy.data.curves.new("body_txt", "FONT")
    if font is not None:
        cu.font = font
    cu.space_character = spacing
    cu.body = body
    cu.size = size
    cu.extrude = depth / 2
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


# --------------------------------------------------------------------------
# bonnet
# --------------------------------------------------------------------------
def bonnet_half(x, e=0.0, n=8):
    """Half section (y, z) of the bonnet's outer surface at x, centre line -> lower edge,
    drawn in by e (for the rounded nose and for what nests under it)."""
    zt = z_bonnet(x)
    yc, zc, r = BON_Y - BON_R, zt - BON_R, BON_R - e
    pts = [(0.0, zt - e + BON_RIB), (0.014, zt - e + BON_RIB), (0.036, zt - e), (0.26, zt - e)]
    pts += [(yc + r * math.sin(a), zc + r * math.cos(a))
            for a in (math.radians(90.0 * k / n) for k in range(n + 1))]
    pts.append((yc + r, zt - BON_SKIRT))
    return pts


def full(half):
    return [(-y, z) for y, z in reversed(half[1:])] + list(half)


def build_bonnet():
    a = Asm("body_bonnet", "Bonnet", G, out=(-0.2, 0, 1), info={
        "Material": "Pressed steel",
        "Hinges": "Two, at the cowl",
        "Latches": "One on each side",
    })
    rows = [(x, 0.0) for x in (X_BON_R, 0.25, 0.0, -0.25, X_BON_F + NOSE_R)]
    rows += [(X_BON_F + NOSE_R * (1 - math.sin(t)), NOSE_R * (1 - math.cos(t)))
             for t in (math.radians(90.0 * k / 6) for k in range(1, 7))]
    rows.append((X_BON_F, NOSE_R + NOSE_LIP))
    sheet("bonnet_skin", [[(x, y, z) for y, z in full(bonnet_half(x, e))] for x, e in rows],
          out=(0, -1, 0), mat=BODY, asm=a)

    # bracing under the skin: a centre rail and three cross rails, all within 0.03 of the top
    def rail(xa, xb, ya, yb, d0=0.027, d1=0.0045):
        return lib.prism("r", [(xa, z_bonnet(xa) - d0), (xb, z_bonnet(xb) - d0),
                               (xb, z_bonnet(xb) - d1), (xa, z_bonnet(xa) - d1)], "XZ", ya, yb,
                         mat=BODY, bevel=0.004)

    ribs = [rail(-0.46, 0.45, -0.028, 0.028, d1=0.0005)]
    ribs += [rail(x - 0.024, x + 0.024, s * 0.030, s * 0.470) for x in (-0.40, 0.0, 0.40) for s in (-1, 1)]
    lib.join("bonnet_bracing", ribs, asm=a)
    # rests for the folded windscreen: steel arches with rubber caps
    for k, y in enumerate((-0.30, 0.30)):
        x, zt = 0.18, z_bonnet(0.18)
        lib.tube(f"screen_rest_{k}", [(x - 0.035, y, zt - 0.002), (x - 0.035, y, zt + 0.030),
                                      (x + 0.035, y, zt + 0.034), (x + 0.035, y, zt + 0.002)], 0.004,
                 fillet=0.012, seg=10, mat="zinc", asm=a)
        lib.cyl(f"screen_rest_pad_{k}", (x - 0.016, y, zt + 0.033), (x + 0.016, y, zt + 0.035), 0.0075,
                seg=14, mat="rubber", asm=a)
    # safety catch striker under the nose
    xs, zs = X0 + 0.022, z_bonnet(X0)
    lib.tube("bonnet_striker", [(xs, -0.018, zs - 0.008), (xs, -0.018, zs - 0.040),
                                (xs, 0.018, zs - 0.040), (xs, 0.018, zs - 0.008)], 0.0035, fillet=0.008,
             seg=8, mat="zinc", asm=a)

    h = Asm("body_bonnet_hinges", "Bonnet hinges", G, parent=a, out=(0.3, 0, 1))
    for k, y in enumerate((-0.36, 0.36)):
        xk = (X_BON_R + X_COWL_F) / 2
        zk = z_bonnet(xk) + 0.0082
        lib.prism(f"bonnet_hinge_leaf_{k}", [(X_BON_R - 0.075, z_bonnet(X_BON_R - 0.075) + 0.0002),
                                             (X_BON_R - 0.001, z_bonnet(X_BON_R) + 0.0002),
                                             (X_BON_R - 0.001, z_bonnet(X_BON_R) + 0.0034),
                                             (X_BON_R - 0.075, z_bonnet(X_BON_R - 0.075) + 0.0034)],
                  "XZ", y - 0.028, y + 0.028, mat=BODY, asm=h, bevel=0.001)
        lib.prism(f"cowl_hinge_leaf_{k}", [(X_COWL_F + 0.001, z_cowl(X_COWL_F) + 0.0002),
                                           (X_COWL_F + 0.050, z_cowl(X_COWL_F + 0.050) + 0.0002),
                                           (X_COWL_F + 0.050, z_cowl(X_COWL_F + 0.050) + 0.0034),
                                           (X_COWL_F + 0.001, z_cowl(X_COWL_F) + 0.0034)],
                  "XZ", y - 0.028, y + 0.028, mat=BODY, asm=h, bevel=0.001)
        lib.cyl(f"bonnet_hinge_pin_{k}", (xk, y - 0.032, zk), (xk, y + 0.032, zk), 0.0065, seg=14,
                mat="zinc", asm=h)
        lib.bolt_circle(f"bonnet_hinge_bolts_{k}", (X_BON_R - 0.045, y, z_bonnet(X_BON_R - 0.045) + 0.0034),
                        (0, 0, 1), 0.016, 2, 0.005, 0.004, mat="zinc", asm=h, phase=math.pi / 2)

    lt = Asm("body_bonnet_latches", "Bonnet side latches", G, parent=a, out=(0, 0, 1), info={
        "Type": "Over-centre hook, one each side",
    })
    for sy, sn, _ in SIDES:
        x = -0.30
        zb = z_bonnet(x)
        yo = sy * BON_Y
        lib.box(f"latch_catch_{sn}", x - 0.016, x + 0.016, yo, yo + sy * 0.009, zb - 0.070, zb - 0.046,
                mat="zinc", asm=lt, bevel=0.002)
        lib.box(f"latch_base_{sn}", x - 0.018, x + 0.018, sy * (YW + SK), sy * (YW + SK + 0.006),
                zb - 0.150, zb - 0.104, mat="zinc", asm=lt, bevel=0.002)
        lib.tube(f"latch_hook_{sn}", [(x - 0.010, yo + sy * 0.006, zb - 0.136), (x - 0.010, yo + sy * 0.013, zb - 0.062),
                                      (x + 0.010, yo + sy * 0.013, zb - 0.062), (x + 0.010, yo + sy * 0.006, zb - 0.136)],
                 0.003, fillet=0.006, seg=8, mat="steel", asm=lt)
        lib.box(f"latch_lever_{sn}", x - 0.012, x + 0.012, yo + sy * 0.004, yo + sy * 0.011, zb - 0.146,
                zb - 0.098, mat="rubber", asm=lt, bevel=0.003)

    p = Asm("body_bonnet_prop", "Bonnet prop rod", G, parent=a, out=(0, 0, -1))
    yp = 0.486
    za, zb_ = z_bonnet(-0.40) - 0.016, z_bonnet(0.30) - 0.016
    lib.tube("prop_rod", [(-0.40, yp, za), (0.30, yp, zb_), (0.30, yp - 0.014, zb_)], 0.004, fillet=0.008,
             seg=8, mat="zinc", asm=p)
    lib.box("prop_pivot", -0.412, -0.388, yp - 0.008, yp + 0.008, za - 0.006, za + 0.0115, mat=BODY,
            asm=p, bevel=0.001)
    lib.box("prop_clip", 0.292, 0.308, yp - 0.020, yp + 0.008, zb_ - 0.006, zb_ + 0.0115, mat="rubber",
            asm=p, bevel=0.002)


# --------------------------------------------------------------------------
# front wings
# --------------------------------------------------------------------------
WING_R = 0.045                   # radius of the wing's top edges and front corner
X_WING_R = XF                    # rear end of the wings
Z_WING_TAIL = 0.580              # lower edge of the wing behind the wheel
Z_APRON_F = 0.620                # lower edge of the wing and of the bib at the nose


def wing_arch():
    """Squared front wheel opening as (x, z) points, front -> rear."""
    pts = [(-0.445, 0, Z_APRON_F), (-0.360, 0, 0.820), (0.370, 0, 0.820), (0.500, 0, Z_WING_TAIL)]
    return [(p.x, p.z) for p in lib.fillet3d(pts, 0.05, 6)]


def build_wing(sy, sn, side):
    a = Asm(f"body_wing_{sn}", f"Front wing, {side}", G, out=(-0.3, sy, 0.2), info={
        "Shape": "Flat top, squared wheel opening",
        "Fixing": "Bolted to the bib and the cowl",
    })
    yi, yo = YW + SK, YF
    ar = wing_arch()
    lo = (X0, min(sy * yi, sy * yo), 0.50)
    hi = (X_WING_R, max(sy * yi, sy * yo), ZW)
    ob = bevel_box(f"wing_{sn}", lo, hi,
                   [(lambda p, q: on(z=ZW, y=sy * yo)(p, q) or on(z=ZW, x=X0)(p, q)
                     or on(x=X0, y=sy * yo)(p, q), WING_R, 7)], mat=BODY)
    cutter = cprism([(-0.70, 0.40), (-0.70, Z_APRON_F)] + ar + [(0.80, Z_WING_TAIL), (0.80, 0.40)], "XZ",
                    sy * 0.40, sy * 0.95)
    hole = ccyl((X0 - 0.05, sy * Y_FLAMP, Z_FLAMP), (X0 + 0.12, sy * Y_FLAMP, Z_FLAMP), 0.021, seg=24)
    lib.boolean_cut(ob, [cutter, hole])

    def keep(c, n):
        top = n.z > 0.05 and c.z > ZW - WING_R - 1e-3
        out = n.y * sy > 0.05 and abs(c.y) > yo - WING_R - 1e-3
        front = n.x < -0.05 and c.x < X0 + WING_R + 1e-3
        rear = n.x > 0.9 and c.x > X_WING_R - 1e-4 and abs(c.y) > YB - 0.004
        return top or out or front or rear

    # split the rear face so that only the part outboard of the cowl side is kept
    bm = bmesh.new()
    bm.from_mesh(ob.data)
    bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], plane_co=(0, sy * (YB - 0.004), 0),
                           plane_no=(0, 1, 0))
    bm.to_mesh(ob.data)
    bm.free()
    a.add(skin(ob, keep))

    # inner wing: the engine bay's side wall, and above the wing top the panel the bonnet sits on
    zt = lambda x: z_bonnet(x) - BON_SKIRT - 0.002
    lib.prism(f"wing_apron_{sn}", [(X0, 0.660), (X_WING_R - 0.002, 0.660), (X_WING_R - 0.002, ZW),
                                   (X_COWL_F - 0.002, ZW), (X_COWL_F - 0.002, zt(X_COWL_F)), (X0, zt(X0))],
              "XZ", sy * YW, sy * (YW + SK), mat=BODY, asm=a, bevel=0.0015)
    # turned-in flange round the wheel opening
    strip_along(f"wing_arch_flange_{sn}", ar,
                [(0.0, sy * (yo - SK)), (0.0, sy * (yo - 0.022)), (0.003, sy * (yo - 0.022)),
                 (0.003, sy * (yo - SK))], (0.0, S.Z_AXLE), mat=BODY, asm=a)

    # turn / parking lamp with the side marker in one housing, on the front face of the wing
    lc = Asm(f"body_lamps_F_{sn}", f"Front lamp unit, {side}", G, parent=a, out=(-1, 0, 0), info={
        "Upper Lens": "Clear, parking lamp",
        "Lower Lens": "Amber, direction indicator",
        "Side Lens": "Amber marker",
    })
    cy, cz = sy * Y_FLAMP, Z_FLAMP
    lib.box(f"lamp_F_gasket_{sn}", X0 - 0.003, X0, cy - 0.044, cy + 0.044, cz - 0.056, cz + 0.056,
            mat="rubber", asm=lc, bevel=0.008)
    lib.box(f"lamp_F_housing_{sn}", X0 - 0.046, X0 - 0.003, cy - 0.047, cy + 0.047, cz - 0.059, cz + 0.059,
            mat="body_lamp_base", asm=lc, bevel=0.010, bevel_seg=3)
    lib.box(f"lamp_F_lens_park_{sn}", X0 - 0.056, X0 - 0.044, cy - 0.040, cy + 0.040, cz + 0.002, cz + 0.052,
            mat="lamp_clear", asm=lc, bevel=0.006, bevel_seg=3)
    lib.box(f"lamp_F_lens_turn_{sn}", X0 - 0.056, X0 - 0.044, cy - 0.040, cy + 0.040, cz - 0.052, cz - 0.002,
            mat="lamp_amber", asm=lc, bevel=0.006, bevel_seg=3)
    lib.box(f"lamp_F_lens_side_{sn}", X0 - 0.039, X0 - 0.010, cy + sy * 0.045, cy + sy * 0.054, cz - 0.034,
            cz + 0.034, mat="lamp_amber", asm=lc, bevel=0.004)
    lib.cyl(f"lamp_F_stem_{sn}", (X0 - 0.003, cy, cz), (X0 + 0.030, cy, cz), 0.017, seg=20, mat="zinc",
            asm=lc)
    lib.ring(f"lamp_F_nut_{sn}", (X0 + SK + 0.001, cy, cz), (X0 + SK + 0.008, cy, cz), 0.027, 0.0172, seg=6,
             mat="zinc", asm=lc, smooth=None)


# --------------------------------------------------------------------------
# bib (radiator surround) with bezel, grille and headlamps
# --------------------------------------------------------------------------
BIB_Y = YW - 0.002
BIB_E = NOSE_R + NOSE_LIP + 0.002        # the bib's top nests this far inside the bonnet's section
X_BIB_R = -0.470


Z_BIB_B = 0.628                  # bottom edge: over the bolts of the bumper gussets (chassis.py)
RAD_X = -0.459                   # front face of the radiator's side flanges (ancillaries.py) ...
RAD_BOLTS = (0.317, (0.740, 0.834, 0.928))   # ... and its mounting bolts: |Y|, heights


def bib_outline():
    half = bonnet_half(X0, BIB_E)[:-1]
    zs = z_bonnet(X0) - BON_SKIRT - 0.003
    half = [p for p in half if p[1] > zs + 0.004]
    half += [(half[-1][0], zs), (BIB_Y, zs), (BIB_Y, Z_BIB_B)]
    return full(half)


def stadium(cy, cz, half, r, n=20):
    return ([(cy + half + r * math.cos(t), cz + r * math.sin(t))
             for t in (math.radians(-90 + 180.0 * k / n) for k in range(n + 1))] +
            [(cy - half + r * math.cos(t), cz + r * math.sin(t))
             for t in (math.radians(90 + 180.0 * k / n) for k in range(n + 1))])


def build_bib():
    a = Asm("body_bib", "Bib (radiator surround)", G, out=(-1, 0, 0), info={
        "Function": "Carries the radiator, grille and headlamps",
        "Headlamps": "Two 7-inch round sealed beams",
    })
    outline = bib_outline()
    g_open = lib.rect2d(-0.262, 0.262, 0.797, 0.970, 0.020)
    holes = [lib.circle2d(sy * Y_HL, Z_HL, 0.0955, 40) for sy in (-1, 1)] + [g_open]
    face = lib.prism("bib_face", outline, "YZ", X0, X0 + SK, holes=holes, mat=ROOF, bevel=0.0015)
    rim = lib.prism("bib_rim", outline, "YZ", X0 + SK, X_BIB_R, holes=[inset(outline, SK)],
                    mat=ROOF, bevel=0.0)
    lib.join("bib_panel", [face, rim], asm=a)
    # radiator support: two uprights the radiator's side flanges bolt to, tied across above and
    # below the core. Everything is ahead of X = RAD_X; the radiator itself is ancillaries.py's.
    zb = Z_BIB_B + SK
    zt = min(z for y, z in outline if 0.25 < abs(y) < 0.38 and z > 1.0) - SK
    by, bzs = RAD_BOLTS
    fr = []
    for s in (-1, 1):
        ya, yb = sorted((s * 0.286, s * 0.350))
        fr.append(lib.prism("f", lib.rect2d(ya, yb, zb, zt, 0.004), "YZ", X_BIB_R, RAD_X,
                            holes=[lib.circle2d(s * by, z, 0.0048, 12) for z in bzs], mat=ROOF, bevel=0.0015))
        fr += [lib.box("f", X_BIB_R - 0.022, X_BIB_R, ya, yb, z0, z1, mat=ROOF, bevel=0.0015)
               for z0, z1 in ((zb, zb + 0.012), (zt - 0.012, zt))]              # feet on the bib's flange
    fr += [lib.box("f", X_BIB_R, RAD_X - 0.004, -0.286, 0.286, z0, z1, mat=ROOF, bevel=0.0015)
           for z0, z1 in ((zb, 0.662), (1.035, 1.066))]
    lib.join("bib_radiator_frame", fr, asm=a)

    # bezel: oval-ended pressing round both headlamps and the grille
    bz = Asm("body_bezel", "Headlamp bezel", G, parent=a, out=(-1, 0, 0), info={
        "Shape": "Oval ends round the headlamps, grille between them",
    })
    xb = X0 - 0.022
    lib.prism("bezel", stadium(0.0, Z_HL, Y_HL, 0.128), "YZ", xb, X0,
              holes=[lib.circle2d(sy * Y_HL, Z_HL, 0.0965, 40) for sy in (-1, 1)] + [g_open],
              mat=ROOF, asm=bz, bevel=0.007, bevel_seg=4)

    gr = Asm("body_grille", "Radiator grille", G, parent=a, out=(-1, 0, 0), info={
        "Type": "Steel mesh behind the bezel",
    })
    xg = X0 - 0.0075
    wires = []
    for k in range(-21, 22):
        y = k * 0.0122
        wires.append(lib.box("w", xg, xg + 0.003, y - 0.0015, y + 0.0015, 0.800, 0.967, mat="body_mesh",
                             bevel=0.0))
    for k in range(14):
        z = 0.8065 + k * 0.0122
        wires.append(lib.box("w", xg + 0.003, xg + 0.006, -0.259, 0.259, z - 0.0015, z + 0.0015,
                             mat="body_mesh", bevel=0.0))
    lib.join("grille_mesh", wires, asm=gr)
    lib.prism("grille_frame", lib.rect2d(-0.2615, 0.2615, 0.7975, 0.9695, 0.020), "YZ", xg - 0.001, xg + 0.0072,
              holes=[lib.rect2d(-0.255, 0.255, 0.804, 0.963, 0.014)], mat="body_mesh", asm=gr, bevel=0.0)

    for sy, sn, side in SIDES:
        hl = Asm(f"body_headlamp_{sn}", f"Headlamp, {side}", G, parent=a, out=(-1, 0, 0), info={
            "Type": "7-inch round sealed beam",
        })
        c = Vector((xb, sy * Y_HL, Z_HL))
        ax = (-1, 0, 0)
        # bucket through the bezel and the bib
        lib.lathe(f"headlamp_bucket_{sn}", [(0.0935, -0.004), (0.0935, -0.034), (0.080, -0.056),
                                            (0.045, -0.069), (0.0, -0.069), (0.0, -0.066), (0.044, -0.066),
                                            (0.078, -0.054), (0.0905, -0.033), (0.0905, -0.004)],
                  origin=c, axis=ax, seg=40, closed=True, mat="plastic_black", asm=hl, smooth=60)
        lib.lathe(f"headlamp_reflector_{sn}", [(0.0, -0.063), (0.040, -0.057), (0.068, -0.040),
                                               (0.0865, -0.006), (0.0865, 0.0015), (0.0845, 0.0015),
                                               (0.0845, -0.005), (0.066, -0.038), (0.039, -0.055),
                                               (0.0, -0.061)],
                  origin=c, axis=ax, seg=40, closed=True, mat="reflector", asm=hl, smooth=60)
        lib.sphere(f"headlamp_bulb_{sn}", c + Vector((0.030, 0, 0)), 0.012, seg=16, rings=8,
                   mat="lamp_clear", asm=hl)
        lib.lathe(f"headlamp_lens_{sn}", [(0.0885, 0.002), (0.0885, 0.008), (0.074, 0.017), (0.042, 0.025),
                                          (0.0, 0.028), (0.0, 0.0235), (0.042, 0.0205), (0.072, 0.013),
                                          (0.0845, 0.004), (0.0845, 0.002)],
                  origin=c, axis=ax, seg=40, closed=True, mat="lamp_clear", asm=hl, smooth=60)
        lib.lathe(f"headlamp_rim_{sn}", [(0.0855, 0.014), (0.090, 0.0145), (0.099, 0.010), (0.103, 0.003),
                                         (0.103, 0.0002), (0.0945, 0.0002), (0.0945, 0.006), (0.0895, 0.0085),
                                         (0.0855, 0.0105)],
                  origin=c, axis=ax, seg=48, closed=True, mat="chrome", asm=hl, smooth=60)

    if BADGE:
        bd = Asm("body_bib_badge", "Bezel lettering", G, parent=a, out=(-1, 0, 0))
        bm = _text_bm("TOYOTA", 0.040, 0.003, _font("Arial Black.ttf", "Arial Bold.ttf", "LiberationSans-Bold.ttf"), 1.75)
        bm.transform(Matrix(((0, 0, -1, xb - 0.0012), (-1, 0, 0, 0.0), (0, 1, 0, 0.9985), (0, 0, 0, 1))))
        lib.obj_from_bm("bezel_lettering", bm, mat="body_badge", asm=bd, smooth=30)



# --------------------------------------------------------------------------
# tub: the welded shell
# --------------------------------------------------------------------------
def side_path(sy, xf, y_end=Y_POST, n=10):
    """Plan path of one body side from x = xf round the rear corner to the rear door post,
    listed so that its LEFT is inboard."""
    p = lib.fillet2d([(xf, -YB, 0), (XR, -YB, RC), (XR, -y_end, 0)], n=n)
    return p if sy < 0 else [(x, -y) for x, y in reversed(p)]


def rear_arch(n=28):
    a0 = math.degrees(math.asin((S.Z_SILL + 0.002 - S.Z_AXLE) / S.ARCH_R))
    return lib.arc2d(S.X_REAR_AXLE, S.Z_AXLE, S.ARCH_R, a0, 180 - a0, n)


def build_tub():
    a = Asm("body_tub", "Body tub", G, out=(0, 0, 1), info={
        "Construction": "Welded steel shell",
        "Comprises": "Floor, firewall and cowl, sills, rear body sides, wheel boxes",
    })
    zw = S.Z_WAIST
    # ---- outer skin: one sheet from the cowl round the rear and back
    path = lib.fillet2d([(XF, -YW, 0), (X_COWL_F, -YW, 0), (X_COWL_F, -YB, 0.03), (XR, -YB, RC),
                         (XR, YB, RC), (X_COWL_F, YB, 0.03), (X_COWL_F, YW, 0), (XF, YW, 0)], n=10)
    sk = wall("tub_skin", path, SK, S.Z_SILL, S.Z_COWL, mat=BODY)
    M = Vector((1.620, YB, 0.980))                          # fuel filler: mouth of the neck (chassis.py)
    d = Vector(_FILLER_AXIS).normalized()                   # ... and the way it points
    cutters = [
        cbox(0.30, XF - 0.002, -1, 1, 0.40, ZW + 0.004),                                # the wings stand here
        cbox(S.X_DOOR_FRONT, S.X_DOOR_REAR, -1, 1, Z_D0 - 0.004, 1.40),                 # door openings
        cbox(S.X_DOOR_FRONT + 0.01, 3.3, -1, 1, zw, 1.40),                              # waist line
        cprism([(0.30, z_cowl(0.30)), (X_RAMP, S.Z_COWL), (X_RAMP, 1.40), (0.30, 1.40)], "XZ", -1, 1),
        cbox(2.9, 3.3, -Y_POST, Y_POST, Z_RD0 - 0.004, 1.40),                           # rear door opening
        cbox(2.9, 3.3, -0.72, 0.72, 0.40, 0.622),                                       # over the rear cross-member
        ccyl((S.X_REAR_AXLE, -1, S.Z_AXLE), (S.X_REAR_AXLE, 1, S.Z_AXLE), S.ARCH_R, seg=96),
        ccyl(M - d * 0.08, M + d * 0.08, 0.036, seg=32),                                # filler neck
        ccyl((XR - 0.05, -0.6225, 0.796), (XR + 0.05, -0.6225, 0.796), 0.007, seg=16),  # plate lamp cable
    ]
    for sy in (-1, 1):
        cutters += [
            cbox(XR - 0.05, XR + 0.05, sy * Y_TAIL - 0.026, sy * Y_TAIL + 0.026, Z_TAIL - 0.070, Z_TAIL + 0.070),
            ccyl((XR - 0.05, sy * Y_TAIL, Z_REFL), (XR + 0.05, sy * Y_TAIL, Z_REFL), 0.006, seg=16),
            cbox(2.782, 2.818, sy * 0.70, sy * 0.90, 1.062, 1.078),                     # side marker
        ]
    lib.boolean_cut(sk, cutters)
    a.add(sk)

    # ---- floor, open for the tunnel cover and round the wheel boxes
    xa, xb, yf = XF, XR - SK, YB - SK
    floor = lib.fillet2d([(xa, -yf, 0), (xa, -0.22, 0), (1.36, -0.22, 0), (1.36, 0.22, 0), (xa, 0.22, 0),
                          (xa, yf, 0), (1.86, yf, 0), (1.86, 0.50, 0), (2.71, 0.50, 0), (2.71, yf, 0),
                          (xb, yf, RC - SK), (xb, -yf, RC - SK), (2.71, -yf, 0), (2.71, -0.50, 0),
                          (1.86, -0.50, 0), (1.86, -yf, 0)], n=8)
    lib.prism("tub_floor", floor, "XY", S.Z_FLOOR - 0.005, S.Z_FLOOR,
              holes=[lib.circle2d(S.P_FUEL_TANK_OUT[0], S.P_FUEL_TANK_OUT[1], 0.015, 16)], mat=BODY,
              asm=a, bevel=0.0)
    ribs = [lib.box("r", 1.75, 2.98, y - 0.012, y + 0.012, S.Z_FLOOR, S.Z_FLOOR + 0.0025, mat=BODY,
                    bevel=0.0) for y in (-0.40, -0.30, -0.20, -0.10, 0.0, 0.10, 0.20, 0.30, 0.40)]
    lib.join("tub_floor_ribs", ribs, asm=a)

    # ---- firewall with its real holes
    zt = z_cowl(XF) - SK
    fw = [(-yf, 0.655), (-0.22, 0.655), (-0.22, 0.86), (0.22, 0.86), (0.22, 0.655), (yf, 0.655), (yf, zt),
          (-yf, zt)]
    px, py, pz = S.P_STEER_COLUMN_FIREWALL
    holes = [lib.circle2d(py, pz, 0.035, 24)]
    holes += [lib.circle2d(p[1], p[2], 0.020, 20) for p in S.P_HEATER_FIREWALL]
    holes += [lib.circle2d(-0.46, 1.02, 0.030, 24), lib.circle2d(-0.24, 1.02, 0.020, 20)]
    holes += [lib.circle2d(-0.287, 0.905, 0.006, 12)]       # accelerator rod (grommet: interior.py)
    lib.prism("tub_firewall", fw, "YZ", XF, XF + SK, holes=holes, mat=BODY, asm=a, bevel=0.0)

    # ---- cowl: top with the vent opening, a shallow plenum under it ahead of the firewall
    yd = Y_DIN - 0.003                                      # beside the doors the top stops short of them
    top = lib.fillet2d([(X_COWL_F + SK, -yf, 0.026), (S.X_DOOR_FRONT, -yf, 0), (S.X_DOOR_FRONT, -yd, 0),
                        (S.X_COWL_REAR, -yd, 0), (S.X_COWL_REAR, yd, 0), (S.X_DOOR_FRONT, yd, 0),
                        (S.X_DOOR_FRONT, yf, 0), (X_COWL_F + SK, yf, 0.026)], n=6)
    vent = lib.rect2d(0.522, 0.584, -0.200, 0.200, 0.012)
    ramp(lib.prism("tub_cowl_top", top, "XY", S.Z_COWL - SK, S.Z_COWL, holes=[vent], mat=BODY, asm=a,
                   bevel=0.0))
    lip = [(-YW, 1.125), (-0.53, 1.150), (-0.50, 1.165), (-0.47, Z_PLENUM), (0.47, Z_PLENUM), (0.50, 1.165),
           (0.53, 1.150), (YW, 1.125), (YW, Z_COWL_F), (-YW, Z_COWL_F)]
    box = [lib.prism("c", lip, "YZ", X_COWL_F, X_COWL_F + SK, mat=BODY, bevel=0.0),
           lib.box("c", X_COWL_F + SK, XF, -0.47, 0.47, Z_PLENUM, Z_PLENUM + SK, mat=BODY, bevel=0.0)]
    box += [lib.box("c", X_COWL_F + SK, XF, s * (YW + SK), s * yf, ZW + 0.004, ZW + 0.008, mat=BODY, bevel=0.0)
            for s in (-1, 1)]
    lib.join("tub_cowl_box", box, asm=a)

    # ---- rear sill plate, striker for the spare carrier
    lib.box("tub_rear_threshold", XR - 0.060, XR, -Y_POST, Y_POST, S.Z_FLOOR, Z_RD0 - 0.004, mat="zinc",
            asm=a, bevel=0.002)
    lib.prism("carrier_striker", [(XR + 0.001, 0.628), (XR + 0.030, 0.628), (XR + 0.030, 0.662),
                                  (XR + 0.024, 0.662), (XR + 0.024, 0.634), (XR + 0.001, 0.634)], "XZ",
              -0.050, -0.010, mat="zinc", asm=a, bevel=0.001)

    for sy, sn, side in SIDES:
        m = lambda pts: mir(pts, sy)
        # sill: door step, its riser and the turned-under lower edge
        sill = [lib.box("s", S.X_DOOR_FRONT, S.X_DOOR_REAR, sy * 0.720, sy * yf, Z_D0 - 0.008, Z_D0 - 0.004,
                        mat=BODY, bevel=0.0),
                lib.box("s", S.X_DOOR_FRONT, S.X_DOOR_REAR, sy * 0.720, sy * 0.724, S.Z_FLOOR, Z_D0 - 0.008,
                        mat=BODY, bevel=0.0),
                lib.box("s", XF + SK, 1.86, sy * 0.742, sy * yf, S.Z_SILL, S.Z_SILL + SK, mat=BODY, bevel=0.0)]
        lib.join(f"tub_sill_{sn}", sill, asm=a)
        # A post: the hinge pillar inside the cowl side, slotted for the door check strap
        ap = [lib.prism("p", m([(0.700, S.Z_FLOOR), (yf, S.Z_FLOOR), (yf, zw - 0.012), (0.700, zw - 0.012)]),
                        "YZ", S.X_DOOR_FRONT - 0.008, S.X_DOOR_FRONT - 0.004,
                        holes=[m(lib.rect2d(0.746, 0.764, 0.938, 0.962))], mat=BODY, bevel=0.0),
              lib.box("p", XF + SK, S.X_DOOR_FRONT - 0.008, sy * 0.700, sy * 0.704, S.Z_FLOOR, zw - 0.012,
                      mat=BODY, bevel=0.0)]
        lib.join(f"tub_a_post_{sn}", ap, asm=a)
        # B post: the door shuts on it (relieved on the right for the filler neck)
        spans = ((S.Z_FLOOR, zw - 0.004),) if sy < 0 else ((S.Z_FLOOR, 0.900), (1.060, zw - 0.004))
        bp = [lib.box("p", S.X_DOOR_REAR, S.X_DOOR_REAR + 0.006, sy * Y_DIN, sy * yf, z0, z1, mat=BODY,
                      bevel=0.0) for z0, z1 in spans]
        bp.append(lib.box("p", S.X_DOOR_REAR + 0.001, S.X_DOOR_REAR + 0.005, sy * (YB - 0.030), sy * (YB - 0.016),
                          1.062, 1.108, mat="zinc", bevel=0.0))      # striker plate
        lib.join(f"tub_b_post_{sn}", bp, asm=a)
        # rear wheel box
        u = [(1.860, 0.655), (1.860, 0.900), (2.710, 0.900), (2.710, 0.655), (2.706, 0.655), (2.706, 0.896),
             (1.864, 0.896), (1.864, 0.655)]
        wb = [lib.prism("w", u, "XZ", sy * 0.504, sy * yf, mat=BODY, bevel=0.0),
              lib.box("w", 1.860, 2.710, sy * 0.500, sy * 0.504, 0.655, 0.900, mat=BODY, bevel=0.0)]
        lib.join(f"tub_wheelbox_{sn}", wb, asm=a)
        # pressed lip round the wheel arch
        strip_along(f"tub_arch_lip_{sn}", rear_arch(),
                    [(-0.001, sy * (YB - 0.016)), (-0.001, sy * (YB + 0.006)), (0.012, sy * (YB + 0.006)),
                     (0.022, sy * YB), (0.022, sy * (YB - 0.001)), (0.004, sy * (YB - 0.001)),
                     (0.004, sy * (YB - 0.016))],
                    (S.X_REAR_AXLE, S.Z_AXLE), mat=BODY, asm=a, smooth=50)
        # rear door post and the rail the hardtop stands on
        lib.box(f"tub_rear_post_{sn}", XR - 0.040, XR - SK, sy * Y_POST, sy * (Y_POST + 0.030), S.Z_FLOOR,
                zw - 0.004, mat=BODY, asm=a, bevel=0.002)
        wall(f"tub_rail_{sn}", offset_poly(side_path(sy, S.X_DOOR_REAR + 0.006), SK), 0.034, zw - 0.004, zw,
             mat=BODY, asm=a)

        # ---- what unbolts from the tub
        lc = Asm(f"body_lamps_R_{sn}", f"Tail lamp unit, {side}", G, parent=a, out=(1, 0, 0), info={
            "Sections": "Amber indicator, red stop/tail, clear reverse",
        })
        cy = sy * Y_TAIL
        w, h = 0.0375, 0.085
        lib.box(f"tail_gasket_{sn}", XR, XR + 0.003, cy - w, cy + w, Z_TAIL - h, Z_TAIL + h, mat="rubber",
                asm=lc, bevel=0.006)
        lib.box(f"tail_body_{sn}", XR - 0.034, XR + 0.003, cy - 0.024, cy + 0.024, Z_TAIL - 0.068,
                Z_TAIL + 0.068, mat="plastic_black", asm=lc, bevel=0.003)
        lib.prism(f"tail_bezel_{sn}", lib.rect2d(cy - w + 0.001, cy + w - 0.001, Z_TAIL - h + 0.001,
                                                 Z_TAIL + h - 0.001, 0.010), "YZ", XR + 0.003, XR + 0.018,
                  holes=[lib.rect2d(cy - w + 0.006, cy + w - 0.006, Z_TAIL - h + 0.006, Z_TAIL + h - 0.006, 0.006)],
                  mat="chrome", asm=lc, bevel=0.002)
        lib.box(f"tail_back_{sn}", XR + 0.003, XR + 0.008, cy - w + 0.006, cy + w - 0.006, Z_TAIL - h + 0.006,
                Z_TAIL + h - 0.006, mat="reflector", asm=lc, bevel=0.0)
        for nm, z0, z1, mat in (("turn", 0.024, 0.078, "lamp_amber"), ("stop", -0.036, 0.022, "lamp_red"),
                                ("reverse", -0.078, -0.038, "lamp_clear")):
            lib.box(f"tail_lens_{nm}_{sn}", XR + 0.008, XR + 0.030, cy - w + 0.0065, cy + w - 0.0065,
                    Z_TAIL + z0, Z_TAIL + z1, mat=mat, asm=lc, bevel=0.005, bevel_seg=3)

        mk = Asm(f"body_marker_R_{sn}", f"Rear side marker, {side}", G, parent=a, out=(0, sy, 0), info={
            "Lens": "Red",
        })
        lib.box(f"marker_R_body_{sn}", 2.784, 2.816, sy * (YB - 0.022), sy * YB, 1.064, 1.076,
                mat="plastic_black", asm=mk, bevel=0.002)
        lib.box(f"marker_R_base_{sn}", 2.762, 2.838, sy * YB, sy * (YB + 0.004), 1.050, 1.090, mat="chrome",
                asm=mk, bevel=0.003)
        lib.box(f"marker_R_lens_{sn}", 2.767, 2.833, sy * (YB + 0.004), sy * (YB + 0.014), 1.055, 1.085,
                mat="lamp_red", asm=mk, bevel=0.005, bevel_seg=3)

        mf = Asm(f"body_mudflap_{sn}", f"Mud flap, rear {side}", G, parent=a, out=(0, 0, -1))
        lib.box(f"mudflap_{sn}", 2.742, 2.748, sy * 0.590, sy * 0.774, 0.300, 0.652, mat="rubber", asm=mf,
                bevel=0.002)
        lib.box(f"mudflap_clamp_{sn}", 2.736, 2.754, sy * 0.590, sy * 0.774, 0.628, 0.655, mat="zinc", asm=mf,
                bevel=0.002)

    rf = Asm("body_reflectors", "Rear reflectors", G, parent=a, out=(1, 0, 0))
    for sy, sn, side in SIDES:
        c = Vector((XR, sy * Y_TAIL, Z_REFL))
        base = [lib.cyl("b", c, c + Vector((0.005, 0, 0)), 0.030, seg=28, mat="plastic_black"),
                lib.cyl("b", c - Vector((0.016, 0, 0)), c, 0.004, seg=10, mat="zinc")]
        lib.join(f"reflector_base_{sn}", base, asm=rf)
        lib.lathe(f"reflector_lens_{sn}", [(0.0, 0.005), (0.026, 0.005), (0.026, 0.009), (0.020, 0.012),
                                           (0.0, 0.013)], origin=c, axis=(1, 0, 0), seg=28, mat="lamp_red",
                  asm=rf, smooth=60)

    # number plate carrier and lamp, left of the rear doors
    pl = Asm("body_plate_lamp", "Number plate lamp and bracket", G, parent=a, out=(1, 0, 0))
    lib.join("plate_stays", [lib.box("s", XR, XR + 0.022, y - 0.010, y + 0.010, 0.700, 0.730, mat="steel_dark",
                                     bevel=0.001) for y in (-0.660, -0.520)], asm=pl)
    lib.box("plate_carrier", XR + 0.022, XR + 0.025, -0.775, -0.470, 0.625, 0.777, mat="steel_dark", asm=pl,
            bevel=0.001)
    lib.box("plate_lamp_housing", XR + 0.0005, XR + 0.052, -0.660, -0.585, 0.781, 0.812, mat="chrome", asm=pl,
            bevel=0.005)
    lib.box("plate_lamp_lens", XR + 0.028, XR + 0.048, -0.654, -0.591, 0.7775, 0.781, mat="lamp_clear", asm=pl,
            bevel=0.001)
    lib.join("plate_lamp_cable", [
        lib.cyl("c", (XR - 0.014, -0.6225, 0.796), (XR + 0.0005, -0.6225, 0.796), 0.0045, seg=10,
                mat="rubber_hose"),
        lib.ring("c", (XR - 0.0055, -0.6225, 0.796), (XR - SK, -0.6225, 0.796), 0.010, 0.0045, seg=14,
                 mat="rubber")], asm=pl)

    # fuel filler: rubber grommet in the body side round the neck (neck and cap: chassis.py)
    ff = Asm("body_filler_grommet", "Fuel filler grommet", G, parent=a, out=(0, 1, 0), info={
        "Location": "Right-hand body side, behind the door",
    })
    fu = d.cross(Vector((0, 1, 0))).normalized()
    fv = d.cross(fu)

    def oval(r, n=40):
        """Section of a cylinder of radius r round the neck by the plane of the body side."""
        pts = []
        for k in range(n):
            t = 2 * math.pi * k / n
            q = fu * (r * math.cos(t)) + fv * (r * math.sin(t))
            q -= d * (q.y / d.y)
            pts.append((M.x + q.x, M.z + q.z))
        area = sum(pts[i][0] * pts[(i + 1) % n][1] - pts[(i + 1) % n][0] * pts[i][1] for i in range(n))
        return pts if area > 0 else pts[::-1]

    # sleeve round the neck inside the hole (it stops under the cap), lip on the paint
    sleeve = lib.ring("g", M - d * 0.022, M, 0.036, 0.0250, seg=32, mat="rubber")
    lib.boolean_cut(sleeve, [cbox(1.4, 1.8, 0.5, YB + 0.0012, 0.8, 1.2)], op="INTERSECT")
    lip = lib.prism("g", oval(0.0445), "XZ", YB, YB + 0.0025, holes=[oval(0.0358)], mat="rubber", bevel=0.0008)
    lib.join("filler_grommet", [sleeve, lip], asm=ff)

    # cowl vent flap
    cv = Asm("body_cowl_vent", "Cowl vent flap", G, parent=a, out=(-0.2, 0, 1), info={
        "Function": "Fresh air to the cab",
    })
    ramp(lib.prism("cowl_vent_seal", lib.rect2d(0.514, 0.592, -0.208, 0.208, 0.018), "XY", S.Z_COWL,
                   S.Z_COWL + 0.002, holes=[lib.rect2d(0.524, 0.582, -0.198, 0.198, 0.010)], mat="rubber",
                   asm=cv, bevel=0.0))
    ramp(lib.prism("cowl_vent_flap", lib.rect2d(0.512, 0.594, -0.210, 0.210, 0.020), "XY", S.Z_COWL + 0.002,
                   S.Z_COWL + 0.0055, mat=BODY, asm=cv, bevel=0.0015))
    bars = [lib.box("m", 0.524, 0.582, y - 0.0012, y + 0.0012, S.Z_COWL - 0.0075, S.Z_COWL - 0.005,
                    mat="body_mesh", bevel=0.0) for y in [k * 0.012 for k in range(-16, 17)]]
    bars += [lib.box("m", x - 0.0012, x + 0.0012, -0.198, 0.198, S.Z_COWL - 0.0075, S.Z_COWL - 0.005,
                     mat="body_mesh", bevel=0.0) for x in (0.533, 0.545, 0.557, 0.569)]
    bars.append(lib.prism("m", lib.rect2d(0.5225, 0.5835, -0.1995, 0.1995, 0.011), "XY", S.Z_COWL - 0.0075,
                          S.Z_COWL - SK, holes=[lib.rect2d(0.527, 0.579, -0.195, 0.195, 0.008)],
                          mat="body_mesh", bevel=0.0))
    ramp(lib.join("cowl_vent_screen", bars, asm=cv))
    ramp(lib.join("cowl_vent_hinges", [lib.cyl("h", (0.596, y - 0.018, S.Z_COWL + 0.0045),
                                               (0.596, y + 0.018, S.Z_COWL + 0.0045), 0.0035, seg=10,
                                               mat="zinc") for y in (-0.13, 0.13)], asm=cv))


# --------------------------------------------------------------------------
# windscreen
# --------------------------------------------------------------------------
KF = ((X_SCR + SCR_T + (Z_DT - Z_SCR) * RAKE + 0.006) - X_D0) / (Z_DT - S.Z_WAIST)


def xdf(z):
    """Front edge of the door: upright below the waist, leaning with the screen above it."""
    return X_D0 + max(z - S.Z_WAIST, 0.0) * KF


def build_windscreen():
    a = Asm("body_windscreen", "Windscreen frame", G, out=(-0.3, 0, 1), info={
        "Glass": "Flat",
        "Frame": "Hinged on the cowl, folds forward onto the bonnet",
        "Wipers": "Two, pivots at the bottom of the frame",
    })
    z0, z1 = Z_SCR + 0.002, S.Z_SCREEN_TOP
    yb, yt = y_up(z0) - 0.004, y_up(z1) - 0.004
    outer = lib.fillet2d([(-yb, z0, 0.006), (yb, z0, 0.006), (yt, z1, 0.030), (-yt, z1, 0.030)], n=6)
    AQ = [(-(yb - 0.052), z0 + 0.088), (yb - 0.052, z0 + 0.088), (yt - 0.050, z1 - 0.052),
          (-(yt - 0.050), z1 - 0.052)]
    zp = z0 + 0.036                                          # wiper pivots
    piv = (-0.470, -0.030)
    fr = lib.prism("screen_frame", outer, "YZ", X_SCR, X_SCR + SCR_T, holes=[grow(AQ, 0.016, 0.050)],
                   mat=BODY, bevel=0.004)
    lib.boolean_cut(fr, [ccyl((X_SCR - 0.02, y, zp), (X_SCR + SCR_T + 0.02, y, zp), 0.0085, seg=16)
                         for y in piv])
    a.add(rake(fr))
    # side pillars: fill the wedge between the frame and the leaning front edge of the doors
    for sy, sn, _ in SIDES:
        xs = lambda z: X_SCR + SCR_T + (z - Z_SCR) * RAKE
        tilt(lib.prism(f"screen_pillar_{sn}", [(xs(z0), z0), (xdf(z0) - 0.006, z0), (xdf(z1) - 0.006, z1),
                                               (xs(z1) - 0.002, z1)], "XZ", sy * (YB - 0.044), sy * (YB - 0.004),
                       mat=BODY, asm=a, bevel=0.002))

    g = Asm("body_windscreen_glass", "Windscreen glass", G, parent=a, out=(-1, 0, 0.3), info={
        "Fitting": "Set in a rubber gasket",
    })
    rake(lib.prism("screen_seal", grow(AQ, 0.016, 0.050), "YZ", X_SCR - 0.004, X_SCR + 0.018,
                   holes=[grow(AQ, 0.0, 0.050)], mat="rubber", asm=g, bevel=0.002))
    rake(lib.prism("screen_glass", grow(AQ, 0.0015, 0.050), "YZ", X_SCR + 0.0045, X_SCR + 0.0095, mat="glass",
                   asm=g, bevel=0.0))

    w = Asm("body_wipers", "Wipers", G, parent=a, out=(-1, 0, 0.4), info={"Arms": "Bright metal"})
    zb = z0 + 0.118
    for k, y in enumerate(piv):
        rake(lib.cyl(f"wiper_spindle_{k}", (X_SCR + 0.012, y, zp), (X_SCR - 0.020, y, zp), 0.0065, seg=14,
                     mat="steel_brushed", asm=w))
        rake(lib.ring(f"wiper_spindle_nut_{k}", (X_SCR, y, zp), (X_SCR - 0.006, y, zp), 0.013, 0.0065, seg=6,
                      mat="steel_brushed", asm=w, smooth=None))
        rake(lib.tube(f"wiper_arm_{k}", [(X_SCR - 0.017, y, zp), (X_SCR - 0.017, y + 0.045, zp + 0.050),
                                         (X_SCR - 0.014, y + 0.270, zb)], [0.0045, 0.0035, 0.0025], seg=8,
                      mat="steel_brushed", asm=w))
        rake(lib.box(f"wiper_blade_{k}", X_SCR - 0.014, X_SCR + 0.0042, y + 0.120, y + 0.420, zb - 0.005,
                     zb + 0.005, mat="rubber", asm=w, bevel=0.002))

    h = Asm("body_windscreen_hinges", "Windscreen hinges", G, parent=a, out=(-1, 0, 0.2))
    for sy, sn, _ in SIDES:
        y = sy * 0.620
        rake(lib.box(f"screen_hinge_leaf_{sn}", X_SCR - 0.004, X_SCR, y - 0.030, y + 0.030, z0 + 0.016, z0 + 0.060,
                     mat=BODY, asm=h, bevel=0.001))
        ramp(lib.box(f"cowl_screen_leaf_{sn}", X_SCR - 0.055, X_SCR - 0.012, y - 0.030, y + 0.030, S.Z_COWL,
                     S.Z_COWL + 0.004, mat=BODY, asm=h, bevel=0.001))
        lib.cyl(f"screen_hinge_pin_{sn}", (X_SCR - 0.009, y - 0.034, Z_SCR + 0.010),
                (X_SCR - 0.009, y + 0.034, Z_SCR + 0.010), 0.0075, seg=14, mat="zinc", asm=h)


# --------------------------------------------------------------------------
# doors
# --------------------------------------------------------------------------
def build_door(sy, sn, side):
    a = Asm(f"body_door_{sn}", f"Door, {side}", G, out=(0, sy, 0), info={
        "Glass": "Wind-up" + (", with a vent window" if VENT_WINDOWS else ""),
        "Hinges": "Two, external, on the cowl side",
        "Handle": "Push-button",
    })
    yo, yi, zw = YB, Y_DIN, S.Z_WAIST
    Y = lambda d: sy * (yo - d)                               # d metres in from the outer skin
    xdiv = X_D0 + 0.235                                      # vent window post
    xh, zh = 1.425, 1.085                                    # outside handle
    xg0 = (xdiv + 0.009) if VENT_WINDOWS else X_D0 + 0.022   # front edge of the wind-up glass
    slab = lib.prism(f"door_shell_{sn}", lib.fillet2d([(X_D0, Z_D0), (X_D1, Z_D0), (X_D1, zw), (X_D0, zw)],
                                                      0.012, 4), "XZ", sy * yi, sy * yo, mat=BODY, bevel=0.003)
    lib.boolean_cut(slab, [
        cbox(xg0 - 0.004, X_D1 - 0.016, Y(0.018), Y(0.004), 1.140, zw + 0.02),           # glass slot
        lib.sphere("cut", (xh, sy * (yo + 0.008), zh), 1.0, seg=28, rings=14, scale=(0.062, 0.020, 0.032))])
    a.add(slab)

    # window frame: a channel the glass runs in
    zt = Z_DT
    O = lib.fillet2d([(X_D0, zw, 0), (X_D1, zw, 0), (X_D1, zt, 0.035), (xdf(zt), zt, 0.045)], n=6)
    AQ = [(xdf(zw + 0.010) + 0.031, zw + 0.010), (X_D1 - 0.030, zw + 0.010), (X_D1 - 0.030, zt - 0.030),
          (xdf(zt - 0.030) + 0.031, zt - 0.030)]
    ap = grow(AQ, 0.0, 0.022)
    wq = offset_poly(AQ, -0.014, closed=True)
    fbx = wq[3][0] - (wq[3][1] - zw) * KF
    inner = lib.fillet2d([(fbx, zw, 0), (wq[1][0], zw, 0), (wq[2][0], wq[2][1], 0.036),
                          (wq[3][0], wq[3][1], 0.036)], n=6)
    U = [O[0], inner[0]] + list(reversed(inner[2:])) + [inner[1]] + O[1:]
    fr = [lib.prism("f", O, "XZ", Y(0.004), Y(0.0), holes=[ap], mat=BODY, bevel=0.0015),
          lib.prism("f", U, "XZ", Y(0.018), Y(0.004), mat=BODY, bevel=0.0),
          lib.prism("f", O, "XZ", Y(0.030), Y(0.018), holes=[ap], mat=BODY, bevel=0.0015)]
    if VENT_WINDOWS:
        fr.append(lib.box("f", xdiv - 0.009, xdiv + 0.009, Y(0.030), Y(0.0), zw + 0.008, zt - 0.028, mat=BODY,
                          bevel=0.0015))
    a.add(tilt(lib.join(f"door_frame_{sn}", fr)))

    gl = Asm(f"body_door_glass_{sn}", f"Door glass, {side}", G, parent=a, out=(0, sy * 0.2, 1), info={
        "Type": "Wind-up",
    })
    if VENT_WINDOWS:
        gq = [(xg0, 1.145, 0), (X_D1 - 0.019, 1.145, 0), (X_D1 - 0.019, zt - 0.019, 0.030), (xg0, zt - 0.019, 0)]
    else:
        gq = [(xg0, 1.145, 0), (X_D1 - 0.019, 1.145, 0), (X_D1 - 0.019, zt - 0.019, 0.030),
              (xdf(zt - 0.019) + 0.020, zt - 0.019, 0.030), (xg0, zw + 0.010, 0)]
    tilt(lib.prism(f"door_glass_{sn}", lib.fillet2d(gq, n=6), "XZ", Y(0.0135), Y(0.0085), mat="glass", asm=gl,
                   bevel=0.0))

    if VENT_WINDOWS:
        vw = Asm(f"body_door_vent_{sn}", f"Vent window, {side}", G, parent=a, out=(-0.3, sy, 0.2), info={
            "Type": "Pivoting quarter light",
        })
        VQ = [(xdf(zw + 0.012) + 0.033, zw + 0.012), (xdiv - 0.011, zw + 0.012), (xdiv - 0.011, zt - 0.032),
              (xdf(zt - 0.032) + 0.033, zt - 0.032)]
        tilt(lib.prism(f"vent_frame_{sn}", grow(VQ, 0.0, 0.014), "XZ", Y(0.017), Y(0.005),
                       holes=[grow(VQ, -0.008, 0.014)], mat="chrome", asm=vw, bevel=0.0015))
        tilt(lib.prism(f"vent_glass_{sn}", grow(VQ, -0.0065, 0.014), "XZ", Y(0.0130), Y(0.0090), mat="glass",
                       asm=vw, bevel=0.0))
        tilt(lib.box(f"vent_catch_{sn}", xdiv - 0.040, xdiv - 0.013, Y(0.034), Y(0.017), zw + 0.150, zw + 0.172,
                     mat="chrome", asm=vw, bevel=0.004))

    hd = Asm(f"body_door_handle_{sn}", f"Door handle, {side}", G, parent=a, out=(0, sy, 0), info={
        "Type": "Fixed grip with push button",
    })
    yg = sy * (yo + 0.026)
    lib.tube(f"handle_grip_{sn}", [(xh - 0.070, sy * (yo + 0.003), zh), (xh - 0.064, yg, zh),
                                   (xh + 0.064, yg, zh), (xh + 0.070, sy * (yo + 0.003), zh)], 0.0065,
             fillet=0.014, seg=12, mat="chrome", asm=hd)
    lib.cyl(f"handle_pad_{sn}", (xh - 0.070, sy * yo, zh), (xh - 0.070, sy * (yo + 0.004), zh), 0.013, seg=20,
            mat="chrome", asm=hd)
    lib.box(f"handle_escutcheon_{sn}", xh + 0.057, xh + 0.091, sy * yo, sy * (yo + 0.004), zh - 0.036, zh + 0.015,
            mat="chrome", asm=hd, bevel=0.006)
    lib.cyl(f"handle_button_{sn}", (xh + 0.074, sy * (yo + 0.004), zh - 0.021),
            (xh + 0.074, sy * (yo + 0.012), zh - 0.021), 0.0085, seg=20, edge=0.0015, mat="chrome", asm=hd)
    lib.box(f"door_latch_{sn}", X_D1, X_D1 + 0.003, Y(0.038), Y(0.008), 1.050, 1.120, mat="zinc", asm=hd,
            bevel=0.0)

    mi = Asm(f"body_mirror_{sn}", f"Door mirror, {side}", G, parent=a, out=(-0.2, sy, 0.3), info={
        "Type": "Round head on an arm from the upper hinge",
    })
    p0 = Vector((X_D0 + 0.060, sy * (yo + 0.006), 1.100))
    hc = Vector((X_D0 - 0.010, sy * (yo + 0.150), 1.330))
    lib.box(f"mirror_foot_{sn}", p0.x - 0.014, p0.x + 0.014, sy * (yo + 0.005), sy * (yo + 0.011), p0.z - 0.014,
            p0.z + 0.014, mat="chrome", asm=mi, bevel=0.002)
    lib.tube(f"mirror_arm_{sn}", [p0 + Vector((0, sy * 0.004, 0)), p0 + Vector((-0.020, sy * 0.090, 0.060)),
                                  hc + Vector((0.012, 0, -0.085)), hc + Vector((0.012, 0, -0.058))], 0.006,
             fillet=0.03, seg=10, mat="chrome", asm=mi)
    lib.lathe(f"mirror_head_{sn}", [(0.0, -0.024), (0.040, -0.020), (0.062, -0.008), (0.066, 0.0),
                                    (0.062, 0.0), (0.060, -0.004), (0.0, -0.004)], origin=hc, axis=(1, 0, 0),
              seg=36, mat="chrome", asm=mi, smooth=60)
    lib.cyl(f"mirror_glass_{sn}", hc - Vector((0.004, 0, 0)), hc - Vector((0.0015, 0, 0)), 0.0598, seg=36,
            mat="body_mirror", asm=mi)

    tr = Asm(f"body_door_trim_{sn}", f"Door trim panel, {side}", G, parent=a, out=(0, -sy, 0), info={
        "Carries": "Window winder, pull handle, release lever",
    })
    Yi = lambda d: sy * (yi - d)                              # d metres into the cab from the door's inner face
    lib.prism(f"door_card_{sn}", lib.rect2d(X_D0 + 0.030, X_D1 - 0.030, Z_D0 + 0.030, zw - 0.090, 0.03, 4), "XZ",
              Yi(0.007), Yi(0.0), mat="body_vinyl", asm=tr, bevel=0.003)
    lib.cyl(f"winder_boss_{sn}", (1.100, Yi(0.007), 0.930), (1.100, Yi(0.022), 0.930), 0.016, seg=20,
            mat="chrome", asm=tr)
    lib.box(f"winder_crank_{sn}", 1.092, 1.165, Yi(0.027), Yi(0.022), 0.922, 0.938, mat="chrome", asm=tr,
            bevel=0.002)
    lib.cyl(f"winder_knob_{sn}", (1.155, Yi(0.027), 0.930), (1.155, Yi(0.044), 0.930), 0.009, seg=16,
            edge=0.002, mat="plastic_black", asm=tr)
    lib.tube(f"door_pull_{sn}", [(1.180, Yi(0.007), 1.060), (1.180, Yi(0.036), 1.066), (1.340, Yi(0.036), 1.066),
                                 (1.340, Yi(0.007), 1.060)], 0.008, fillet=0.016, seg=10, mat="plastic_black",
             asm=tr)
    lib.box(f"door_release_bezel_{sn}", 1.385, 1.475, Yi(0.011), Yi(0.007), 0.975, 1.025, mat="chrome", asm=tr,
            bevel=0.004)
    lib.box(f"door_release_lever_{sn}", 1.400, 1.462, Yi(0.022), Yi(0.011), 0.992, 1.008, mat="chrome", asm=tr,
            bevel=0.004)

    hg = Asm(f"body_door_hinges_{sn}", f"Door hinges, {side}", G, parent=a, out=(-0.4, sy, 0), info={
        "Type": "External strap hinges",
    })
    xp = S.X_DOOR_FRONT
    for k, z in enumerate((0.800, 1.100)):
        lib.prism(f"hinge_strap_{sn}_{k}", [(xp + 0.006, z - 0.030), (xp + 0.110, z - 0.017), (xp + 0.110, z + 0.017),
                                            (xp + 0.006, z + 0.030)], "XZ", sy * yo, sy * (yo + 0.005), mat=BODY,
                  asm=hg, bevel=0.0015)
        lib.box(f"hinge_leaf_{sn}_{k}", xp - 0.060, xp - 0.006, sy * yo, sy * (yo + 0.005), z - 0.030, z + 0.030,
                mat=BODY, asm=hg, bevel=0.0015)
        lib.cyl(f"hinge_pin_{sn}_{k}", (xp, sy * (yo + 0.0075), z - 0.034), (xp, sy * (yo + 0.0075), z + 0.034),
                0.0075, seg=14, mat="zinc", asm=hg)
        lib.join(f"hinge_bolts_{sn}_{k}", [
            lib.bolt_circle("b", (xp + 0.060, sy * (yo + 0.005), z), (0, sy, 0), 0.022, 2, 0.006, 0.004,
                            mat="zinc"),
            lib.bolt_circle("b", (xp - 0.034, sy * (yo + 0.005), z), (0, sy, 0), 0.016, 2, 0.006, 0.004,
                            mat="zinc", phase=math.pi / 2)], asm=hg).data.shade_flat()

    ck = Asm(f"body_door_check_{sn}", f"Door check strap, {side}", G, parent=a, out=(-1, 0, 0))
    lib.box(f"check_strap_{sn}", xp - 0.022, X_D0, sy * 0.751, sy * 0.759, 0.9445, 0.9555, mat="steel_dark",
            asm=ck, bevel=0.001)
    lib.box(f"check_stop_{sn}", xp - 0.030, xp - 0.022, sy * 0.743, sy * 0.767, 0.936, 0.964, mat="rubber",
            asm=ck, bevel=0.002)
    lib.box(f"check_bracket_{sn}", X_D0 - 0.003, X_D0, sy * 0.742, sy * 0.768, 0.932, 0.968, mat="zinc", asm=ck,
            bevel=0.0)


# --------------------------------------------------------------------------
# hardtop sides
# --------------------------------------------------------------------------
X_SW0, X_SW1 = 1.700, 2.700          # side window aperture
X_CW = 2.790                         # corner window: from here on the side ...
Y_CW = 0.530                         # ... round to here on the rear face
Z_W0, Z_W1 = 1.290, 1.700            # sill and head of the hardtop windows
SEAL = 0.016                         # width of the rubber the glasses sit in


def corner_cutter(sy, g):
    """Volume of the corner window grown by g: wraps from the body side round to the rear face."""
    c = cprism(lib.rect2d(X_CW - g, 3.5, Z_W0 - g, Z_W1 + g, 0.045 + g), "XZ", sy * 0.66, sy * 0.95)
    y0, y1 = sorted((sy * (Y_CW - g), sy * 0.95))
    return lib.boolean_cut(c, [cprism(lib.rect2d(y0, y1, Z_W0 - g, Z_W1 + g, 0.045 + g), "YZ", XR - 0.07, 3.5)],
                           op="UNION")


def build_hardtop(sy, sn, side):
    a = Asm(f"body_hardtop_{sn}", f"Hardtop side, {side}", G, out=(0, sy, 0.3), info={
        "Material": "Pressed steel",
        "Windows": "Sliding side window, curved corner glass",
    })
    zw, zg = S.Z_WAIST, S.Z_GUTTER
    path = side_path(sy, X_RAIL_F)
    SWQ = [(X_SW0, Z_W0), (X_SW1, Z_W0), (X_SW1, Z_W1), (X_SW0, Z_W1)]
    pn = wall(f"hardtop_panel_{sn}", path, SK, zw + 0.004, zg, mat=BODY)
    lib.boolean_cut(pn, [cbox(0.5, S.X_DOOR_REAR, sy * 0.5, sy * 0.95, 1.0, Z_RAIL),
                         cprism(grow(SWQ, SEAL, 0.045), "XZ", sy * 0.6, sy * 0.95),
                         corner_cutter(sy, SEAL)])
    a.add(tilt(pn))
    # B pillar, rear door post, the flange it stands on
    tilt(lib.box(f"hardtop_pillar_{sn}", S.X_DOOR_REAR, S.X_DOOR_REAR + 0.045, sy * (YB - SK - 0.040),
                 sy * (YB - SK), zw + 0.004, Z_RAIL, mat=BODY, asm=a, bevel=0.003))
    tilt(lib.box(f"hardtop_rear_post_{sn}", XR - 0.040, XR - SK, sy * Y_POST, sy * (Y_POST + 0.030), zw + 0.004,
                 zg - 0.004, mat=BODY, asm=a, bevel=0.002))
    wall(f"hardtop_sill_{sn}", offset_poly(side_path(sy, S.X_DOOR_REAR + 0.006), SK), 0.030, zw, zw + 0.004,
         mat=BODY, asm=a)

    w = Asm(f"body_side_window_{sn}", f"Sliding side window, {side}", G, parent=a, out=(0, sy, 0), info={
        "Type": "Two panes sliding in a channel frame",
    })
    Y = lambda d: sy * (YB - d)
    tilt(lib.prism(f"side_window_frame_{sn}", grow(SWQ, SEAL, 0.045), "XZ", Y(-0.004), Y(0.026),
                   holes=[grow(SWQ, 0.0, 0.045)], mat="rubber", asm=w, bevel=0.002))
    xm = (X_SW0 + X_SW1) / 2
    e = 0.0015
    tilt(lib.prism(f"side_glass_front_{sn}", lib.fillet2d([(X_SW0 - e, Z_W0 - e, 0.045), (xm + 0.020, Z_W0 - e, 0),
                                                           (xm + 0.020, Z_W1 + e, 0), (X_SW0 - e, Z_W1 + e, 0.045)],
                                                          n=6), "XZ", Y(0.006), Y(0.011), mat="glass", asm=w,
                   bevel=0.0))
    tilt(lib.prism(f"side_glass_rear_{sn}", lib.fillet2d([(xm - 0.020, Z_W0 - e, 0), (X_SW1 + e, Z_W0 - e, 0.045),
                                                          (X_SW1 + e, Z_W1 + e, 0.045), (xm - 0.020, Z_W1 + e, 0)],
                                                         n=6), "XZ", Y(0.015), Y(0.020), mat="glass", asm=w,
                   bevel=0.0))
    tilt(lib.box(f"side_window_catch_{sn}", xm - 0.016, xm + 0.004, Y(0.034), Y(0.020), 1.470, 1.520,
                 mat="plastic_black", asm=w, bevel=0.004))

    cg = Asm(f"body_corner_glass_{sn}", f"Corner glass, {side}", G, parent=a, out=(0.7, sy * 0.7, 0), info={
        "Type": "Curved glass in a rubber gasket",
    })
    seal = wall(f"corner_seal_{sn}", offset_poly(path, -0.004), SK + 0.010, zw + 0.02, zg - 0.02, mat="rubber")
    lib.boolean_cut(seal, [corner_cutter(sy, SEAL)], op="INTERSECT")
    lib.boolean_cut(seal, [corner_cutter(sy, 0.0)])
    cg.add(tilt(seal))
    glass = wall(f"corner_glass_{sn}", path, 0.005, zw + 0.02, zg - 0.02, mat="glass")
    lib.boolean_cut(glass, [corner_cutter(sy, 0.0015)], op="INTERSECT")
    cg.add(tilt(glass))


# --------------------------------------------------------------------------
# roof
# --------------------------------------------------------------------------
def build_roof():
    a = Asm("body_roof", "Roof cap", G, out=(0, 0, 1), info={
        "Material": "Glass-fibre reinforced plastic",
        "Colour": "White on every body colour",
    })
    zg, zr = S.Z_GUTTER, S.Z_ROOF
    yg = S.Y_ROOF_GUTTER
    x0, x1, yc = 0.700, XR + 0.012, yg + 0.012
    cap = bevel_box("roof_shell", (x0, -yc, zg), (x1, yc, zr),
                    [(lambda p, q: abs(p.x - x0) < 1e-5 and abs(q.x - x0) < 1e-5 and abs(p.y - q.y) < 1e-5, 0.090, 6),
                     (lambda p, q: abs(p.x - x1) < 1e-5 and abs(q.x - x1) < 1e-5 and abs(p.y - q.y) < 1e-5,
                      RC + 0.012, 8),
                     (on(z=zr), 0.100, 7)], mat=ROOF)
    slice_mesh(cap, 0, [x0 + 0.12 + k * 0.1 for k in range(23)])
    slice_mesh(cap, 1, [k * 0.1 for k in range(-6, 7)])
    skin(cap, lambda c, n: n.z > -0.5, thick=0.005, smooth=40)
    xm, hl = (x0 + x1) / 2, (x1 - x0) / 2

    def crown(x, y, z):
        t = min(max((z - zg) / (zr - zg), 0.0), 1.0)
        z -= t * (0.022 * (y / yc) ** 2 + 0.014 * ((x - xm) / hl) ** 2)
        if x < 0.90:                                          # the front edge juts forward like a peak
            x -= 0.030 * (1 - t) ** 2 * min((0.90 - x) / 0.10, 1.0)
        return x, y, z

    warp(cap, crown)
    soffit = lib.prism("s", lib.fillet2d([(x0 - 0.024, -(yc - 0.080), 0.03), (0.748, -(yc - 0.016), 0),
                                          (0.748, yc - 0.016, 0), (x0 - 0.024, yc - 0.080, 0.03)], n=5), "XY",
                       zg, zg + 0.005, mat=ROOF, bevel=0.0)
    lib.join("roof_cap", [cap, soffit], asm=a)
    # rain gutter along both sides and round the rear
    gp = lib.fillet2d([(X_RAIL_F, -yg, 0), (XR, -yg, RC), (XR, yg, RC), (X_RAIL_F, yg, 0)], n=10)
    strip_plan("roof_gutter", gp, [(-0.0008, zg - 0.008), (-0.020, zg - 0.008), (-0.020, zg + 0.008),
                                   (-0.016, zg + 0.008), (-0.016, zg - 0.004), (-0.0008, zg - 0.004)],
               mat=BODY, asm=a, smooth=50)
    # headers: over the windscreen and over the rear doors
    lib.box("roof_front_header", 0.744, 0.790, -(yg - SK), yg - SK, S.Z_SCREEN_TOP + 0.002, zg, mat=BODY, asm=a,
            bevel=0.003)
    lib.box("roof_screen_seal", 0.742, 0.776, -(yg - 0.03), yg - 0.03, S.Z_SCREEN_TOP, S.Z_SCREEN_TOP + 0.002,
            mat="rubber", asm=a, bevel=0.0)
    lib.box("roof_rear_header", XR - 0.040, XR, -Y_POST, Y_POST, Z_RAIL, zg, mat=BODY, asm=a, bevel=0.003)

    hl_ = Asm("body_headlining", "Headlining", G, parent=a, out=(0, 0, -1))
    xd = 1.750
    lib.prism("headlining", lib.rect2d(0.820, XR - 0.070, -0.690, 0.690, 0.08, 6), "XY", 1.894, 1.900,
              holes=[lib.circle2d(xd, 0.0, 0.030, 24)], mat="body_headlining", asm=hl_, bevel=0.002)
    dl = Asm("body_dome_lamp", "Interior lamp", G, parent=a, out=(0, 0, -1))
    lib.cyl("dome_lamp_body", (xd, 0, 1.888), (xd, 0, 1.918), 0.028, seg=24, mat="plastic_black", asm=dl)
    lib.ring("dome_lamp_base", (xd, 0, 1.888), (xd, 0, 1.894), 0.048, 0.028, seg=32, mat="chrome", asm=dl)
    lib.lathe("dome_lamp_lens", [(0.0, 0.020), (0.020, 0.018), (0.036, 0.010), (0.042, 0.0), (0.0, 0.0)],
              origin=(xd, 0, 1.888), axis=(0, 0, -1), seg=32, mat="plastic_white", asm=dl, smooth=60)


# --------------------------------------------------------------------------
# rear doors
# --------------------------------------------------------------------------
def build_rear_door(sy, sn, side):
    a = Asm(f"body_rear_door_{sn}", f"Rear door, {side}", G, out=(1, 0, 0), info={
        "Type": "Side-hinged, one of a pair",
        "Hinges": "Three, on the corner post",
    })
    m = lambda pts: mir(pts, sy) if sy > 0 else list(reversed(mir(pts, sy)))
    xi, xo = XR - 0.040, XR
    ya, yb = 0.004, Y_POST - 0.004
    z0, z1 = Z_RD0, Z_DT
    outer = m(lib.rect2d(ya, yb, z0, z1, 0.014, 4))
    WQ = m([(0.075, 1.300), (0.395, 1.300), (0.395, 1.700), (0.075, 1.700)])
    yh, zh = 0.060, 1.100
    stem = [lib.circle2d(yh, zh, 0.009, 16)] if sy > 0 else []          # the handle's spindle goes through
    sh = lib.join(f"rear_door_shell_{sn}", [
        lib.prism("d", outer, "YZ", xo - SK, xo, holes=[grow(WQ, SEAL, 0.045)] + stem, mat=BODY, bevel=0.0015),
        lib.prism("d", outer, "YZ", xi, xo - SK, holes=[grow(WQ, 0.034, 0.045)] + stem, mat=BODY, bevel=0.003)])
    a.add(sh)

    g = Asm(f"body_rear_door_glass_{sn}", f"Rear door glass, {side}", G, parent=a, out=(1, 0, 0.2))
    lib.prism(f"rear_door_seal_{sn}", grow(WQ, SEAL, 0.045), "YZ", xo - 0.010, xo + 0.004,
              holes=[grow(WQ, 0.0, 0.045)], mat="rubber", asm=g, bevel=0.002)
    lib.prism(f"rear_door_glass_{sn}", grow(WQ, 0.0015, 0.045), "YZ", xo - 0.0055, xo - 0.0005, mat="glass",
              asm=g, bevel=0.0)

    hg = Asm(f"body_rear_door_hinges_{sn}", f"Rear door hinges, {side}", G, parent=a, out=(1, sy * 0.5, 0))
    for k, z in enumerate((0.780, 1.100, 1.620)):
        lib.box(f"rear_hinge_strap_{sn}_{k}", xo, xo + 0.004, sy * 0.385, sy * (Y_POST - 0.005), z - 0.024, z + 0.024,
                mat=BODY, asm=hg, bevel=0.0015)
        lib.box(f"rear_hinge_leaf_{sn}_{k}", xo, xo + 0.004, sy * (Y_POST + 0.005), sy * (Y_POST + 0.034), z - 0.024,
                z + 0.024, mat=BODY, asm=hg, bevel=0.0015)
        lib.cyl(f"rear_hinge_pin_{sn}_{k}", (xo + 0.0075, sy * Y_POST, z - 0.028), (xo + 0.0075, sy * Y_POST, z + 0.028),
                0.0075, seg=14, mat="zinc", asm=hg)

    if sy > 0:
        # the right-hand door opens first: outside handle and the latch that holds both doors
        hd = Asm("body_rear_door_handle", "Rear door handle", G, parent=a, out=(1, 0, 0), info={
            "Type": "Turning T-handle",
        })
        lib.box("rear_handle_escutcheon", xo, xo + 0.004, yh - 0.022, yh + 0.022, zh - 0.032, zh + 0.032,
                mat="chrome", asm=hd, bevel=0.005)
        lib.cyl("rear_handle_stem", (xi - 0.004, yh, zh), (xo + 0.016, yh, zh), 0.007, seg=14, mat="chrome",
                asm=hd)
        lib.box("rear_handle_grip", xo + 0.014, xo + 0.024, yh - 0.012, yh + 0.012, zh - 0.050, zh + 0.050,
                mat="chrome", asm=hd, bevel=0.004)
        lt = Asm("body_rear_door_latch_R", "Rear door latch", G, parent=a, out=(-1, 0, 0))
        lib.box("rear_latch_case", xi - 0.018, xi, 0.010, 0.085, zh - 0.040, zh + 0.040, mat="zinc", asm=lt,
                bevel=0.002)
        lib.box("rear_latch_bolt", xi - 0.013, xi - 0.005, 0.0, 0.012, zh - 0.010, zh + 0.010, mat="steel",
                asm=lt, bevel=0.001)
    else:
        # the left-hand door is held by shoot bolts top and bottom, worked from inside
        lt = Asm("body_rear_door_latch_L", "Rear door shoot bolts", G, parent=a, out=(-1, 0, 0), info={
            "Type": "Top and bottom bolts on one lever",
        })
        xr_, yr = xi - 0.008, -0.045
        lib.box("rear_bolt_keeper", xi - 0.016, xi, -0.030, -0.004, zh - 0.022, zh + 0.022, mat="zinc", asm=lt,
                bevel=0.002)
        lib.box("rear_bolt_lever", xi - 0.016, xi, yr - 0.016, yr + 0.016, zh - 0.060, zh + 0.060, mat="zinc",
                asm=lt, bevel=0.003)
        lib.cyl("rear_bolt_rod_up", (xr_, yr, zh + 0.060), (xr_, yr, z1 - 0.012), 0.005, seg=10, mat="zinc", asm=lt)
        lib.cyl("rear_bolt_rod_down", (xr_, yr, zh - 0.060), (xr_, yr, z0 + 0.012), 0.005, seg=10, mat="zinc",
                asm=lt)
        for nm, z in (("top", z1 - 0.040), ("bottom", z0 + 0.040)):
            lib.ring(f"rear_bolt_guide_{nm}", (xr_, yr, z - 0.014), (xr_, yr, z + 0.014), 0.010, 0.0052, seg=12,
                     mat="zinc", asm=lt)


# --------------------------------------------------------------------------
# spare wheel carrier
# --------------------------------------------------------------------------
def build_carrier():
    a = Asm("body_spare_carrier", "Spare wheel carrier", G, out=(1, -0.4, 0), info={
        "Type": "Swing-out, hinged at the left rear corner",
        "Wheel Fixing": "Studs on the wheel's own bolt circle",
    })
    cx, cy, cz = S.SPARE_CENTER
    xt, rt = XR + 0.052, 0.016
    zu, zl = 1.160, 0.840
    px, py = XR + 0.028, -(YB - 0.012)
    ye = -0.030
    lib.tube("carrier_frame", [(px + 0.008, py + 0.010, zu), (xt, -0.690, zu), (xt, ye, zu), (xt, ye, zl),
                               (xt, -0.690, zl), (px + 0.008, py + 0.010, zl)], rt, fillet=0.05, seg=16,
             mat="paint_chassis", asm=a)
    c0 = Vector((XR - RC, -(YB - RC)))
    for nm, z in (("upper", zu), ("lower", zl)):
        arc = [(c0.x + (RC + 0.0006) * math.cos(t), c0.y + (RC + 0.0006) * math.sin(t))
               for t in (math.radians(-90 + 50.0 * k / 8) for k in range(9))]
        lib.prism(f"carrier_hinge_bracket_{nm}", [(2.900, -(YB + 0.0006))] + arc +
                  [(px + 0.014, py + 0.016), (px + 0.014, py - 0.016), (px - 0.016, py - 0.022),
                   (2.900, -(YB + 0.010))], "XY", z - 0.034, z - 0.013, mat="paint_chassis", asm=a, bevel=0.002)
        lib.ring(f"carrier_hinge_eye_{nm}", (px, py, z - 0.012), (px, py, z + 0.012), 0.0165, 0.0072, seg=20,
                 mat="paint_chassis", asm=a)
        lib.cyl(f"carrier_hinge_pin_{nm}", (px, py, z - 0.040), (px, py, z + 0.018), 0.007, seg=12, edge=0.001,
                mat="zinc", asm=a)
    for k, y in enumerate((cy - 0.130, cy + 0.130)):
        lib.box(f"carrier_strut_{k}", xt - 0.004, xt + 0.012, y - 0.020, y + 0.020, zl, zu, mat="paint_chassis",
                asm=a, bevel=0.002)
    xp = xt + 0.012
    lib.box("carrier_plate", xp, xp + 0.006, cy - 0.150, cy + 0.150, cz - 0.110, cz + 0.110, mat="paint_chassis",
            asm=a, bevel=0.003)
    face = cx + (S.Y_HUB_FACE - S.Y_WHEEL)                    # the wheel's mounting face
    L = face - (xp + 0.006)
    lib.lathe("carrier_hub", [(0.0, 0.0), (0.105, 0.0), (0.105, 0.008), (0.080, 0.030), (0.080, L - 0.014),
                              (0.096, L - 0.006), (0.096, L), (0.048, L), (0.048, L + 0.008), (0.0, L + 0.008)],
              origin=(xp + 0.006, cy, cz), axis=(1, 0, 0), seg=48, mat="paint_chassis", asm=a, smooth=50)
    lib.bolt_circle("carrier_studs", (face, cy, cz), (1, 0, 0), S.STUD_PCD_R, 6, 0.0058, 0.027, hexagon=False,
                    mat="zinc", asm=a)
    # latch on the free end: a leg down to the striker on the rear sill
    lib.cyl("carrier_latch_leg", (xt, ye, zl), (xt, ye, 0.680), 0.012, seg=14, mat="paint_chassis", asm=a)
    lib.join("carrier_latch", [
        lib.box("l", XR + 0.004, xt + 0.014, ye - 0.016, ye + 0.016, 0.672, 0.680, mat="zinc", bevel=0.001),
        lib.box("l", XR + 0.005, XR + 0.021, ye - 0.016, ye + 0.016, 0.638, 0.672, mat="zinc", bevel=0.001)],
        asm=a)
    lib.box("carrier_latch_handle", xt + 0.012, xt + 0.020, ye - 0.010, ye + 0.010, 0.700, 0.790, mat="rubber",
            asm=a, bevel=0.003)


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
