"""Bodyshell of the Defender 90 station wagon (IPC p.447, 461-501, 519; blueprint in refs/).

Aluminium panels on a steel bulkhead: bonnet, front wings, grille panel, bulkhead with
footwells, windscreen, front doors, sills, rear tub, upper body sides, roof, rear door.
"""
import math
import os
import bmesh
import bpy
from mathutils import Matrix, Vector

from . import lib, mats, spec as S
from .lib import Asm

mats.PALETTE.setdefault("glass_tint", dict(color=(0.02, 0.03, 0.03), roughness=0.02, coat=1.0))
mats.PALETTE.setdefault("mirror", dict(color=(0.9, 0.9, 0.9), metallic=1.0, roughness=0.01))
mats.PALETTE.setdefault("badge_green", dict(color=(0.006, 0.075, 0.030), roughness=0.22, coat=1.0))
mats.PALETTE.setdefault("badge_gold", dict(color=(0.82, 0.74, 0.42), metallic=0.2, roughness=0.30))

mats.PALETTE.setdefault("badge_silver", dict(color=(0.78, 0.78, 0.76), metallic=1.0, roughness=0.28))

BADGE = True                    # False: plain green oval without lettering (debadged render)

BODY = "paint_body"
G = "body"
SK = 0.004                      # sheet thickness used for skins
Z_SCUTTLE = 1.345               # top of the bulkhead = base of the windscreen frame
Z_UP0 = 1.225                   # where the upper body starts (top of the waist capping)
TUMBLE = (S.Y_UPPER_WAIST - S.Y_UPPER_GUTTER) / (S.Z_GUTTER - Z_UP0)
X_SCREEN0 = 0.665
RAKE = (S.X_WINDSCREEN_TOP + 0.005 - X_SCREEN0) / (S.Z_SCREEN_TOP + 0.02 - Z_SCUTTLE)
SIDES = ((-1, "L", "left", "left", "left"), (1, "R", "right", "right", "right"))


def lerp(a, b, t):
    return a + (b - a) * t


def z_bonnet(x):
    return lerp(S.Z_BONNET_FRONT, S.Z_BONNET_REAR, (x - S.X_NOSE) / (S.X_BULKHEAD - S.X_NOSE))


def z_wing(x):
    return lerp(S.Z_WING_TOP_FRONT, 1.240, (x - S.X_NOSE) / (S.X_BULKHEAD - S.X_NOSE))


def y_upper(z):
    """Half width of the upper body (tumblehome) at height z."""
    return S.Y_UPPER_WAIST - (z - Z_UP0) * TUMBLE


def warp(ob, fn):
    for v in ob.data.vertices:
        v.co = Vector(fn(v.co.x, v.co.y, v.co.z))
    return ob


def tilt(ob, sy):
    """Lean a part built vertical at the waist width inward like the upper body."""
    return warp(ob, lambda x, y, z: (x, y - sy * max(z - Z_UP0, 0.0) * TUMBLE, z))


def rake(ob):
    """Lean a part built vertical at X_SCREEN0 back like the windscreen."""
    return warp(ob, lambda x, y, z: (x + (z - Z_SCUTTLE) * RAKE, y, z))


def arch(cx, zf=0.60, zr=0.60):
    """Wheel-arch opening, the Defender's flat-topped shape, as (x, z) points front->rear."""
    pts = [(cx - 0.465, 0, zf), (cx - 0.405, 0, 0.765), (cx - 0.255, 0, 0.880),
           (cx + 0.255, 0, 0.880), (cx + 0.405, 0, 0.765), (cx + 0.465, 0, zr)]
    return [(p.x, p.z) for p in lib.fillet3d(pts, 0.11, 6)]


def strip_along(name, pts, ring_fn, **kw):
    """Loft a small cross-section along an (x, z) polyline.
    ring_fn(n_offset, y) pairs are placed with n = outward normal of the polyline."""
    cx = sum(p[0] for p in pts) / len(pts)
    secs = []
    for i, (x, z) in enumerate(pts):
        a = pts[max(i - 1, 0)]
        b = pts[min(i + 1, len(pts) - 1)]
        t = Vector((b[0] - a[0], b[1] - a[1])).normalized()
        n = Vector((-t.y, t.x))
        if n.dot(Vector((x - cx, z - 0.40))) < 0:
            n = -n
        secs.append([(x + n.x * off, y, z + n.y * off) for off, y in ring_fn])
    return lib.loft(name, secs, **kw)


def lamp(name, c, axis, r, lens_mat, asm, base_mat="plastic_black", dome=0.030):
    """Small round lamp: base ring + domed lens."""
    c = Vector(c)
    lib.lathe(name + "_base", [(r + 0.006, 0), (r + 0.006, 0.010), (r, 0.012), (r, 0)],
              origin=c, axis=axis, seg=28, closed=True, mat=base_mat, asm=asm)
    lib.lathe(name + "_lens", [(r, 0.004), (r, 0.012), (r * 0.86, 0.012 + dome * 0.55),
                               (r * 0.5, 0.012 + dome * 0.92), (0, 0.012 + dome), (0, 0.004)],
              origin=c, axis=axis, seg=28, mat=lens_mat, asm=asm, smooth=60)


# --------------------------------------------------------------------------
def build_bonnet():
    a = Asm("body_bonnet", "Bonnet", G, out=(-0.2, 0, 1), info={
        "Material": "Aluminium alloy",
        "Hinges": "Two, at windscreen end",
    })
    yb = S.Y_BONNET

    def sec(y_half, z_top, depth, r=0.012):
        return lib.fillet2d([(-y_half, z_top - depth), (y_half, z_top - depth),
                             (y_half, z_top), (-y_half, z_top)], r, 4)

    x0, x1 = S.X_NOSE - 0.012, S.X_BULKHEAD - 0.008
    st = [(x0 - 0.014, sec(yb - 0.012, z_bonnet(x0) - 0.012, 0.020, 0.008)),
          (x0, sec(yb, z_bonnet(x0), 0.036)),
          (x1, sec(yb, z_bonnet(x1), 0.030))]
    lib.loft_yz("bonnet_skin", st, mat=BODY, asm=a, bevel=0.004)
    # inner stiffening frame
    for y in (-0.38, 0.0, 0.38):
        lib.box(f"bonnet_rib_{y}", x0 + 0.05, x1 - 0.05, y - 0.03, y + 0.03,
                z_bonnet(0.07) - 0.052, z_bonnet(0.07) - 0.032, rot=("Y", -6.0), mat=BODY, asm=a)
    h = Asm("body_bonnet_hinges", "Bonnet hinges", G, parent=a, out=(0, 0, 1))
    for y in (-0.42, 0.42):
        lib.box(f"bonnet_hinge_leaf_{y}", x1 - 0.07, x1 + 0.004, y - 0.03, y + 0.03,
                z_bonnet(x1) + 0.0, z_bonnet(x1) + 0.004, mat=BODY, asm=h, bevel=0.001)
        lib.cyl(f"bonnet_hinge_pin_{y}", (x1 + 0.006, y - 0.034, z_bonnet(x1) + 0.006),
                (x1 + 0.006, y + 0.034, z_bonnet(x1) + 0.006), 0.007, seg=14, mat="zinc", asm=h)
    if BADGE:                                           # the model name across the bonnet's leading edge
        b = Asm("body_bonnet_badge", "Bonnet lettering", G, parent=a, out=(-1, 0, 0))
        xf, zc = x0 - 0.014, z_bonnet(x0) - 0.022
        lib.box("bonnet_badge_strip", xf - 0.0008, xf + 0.0005, -0.175, 0.175, zc - 0.0085, zc + 0.0085,
                mat="plastic_black", asm=b, bevel=0.0004)
        bm = _text_bm("DEFENDER", 0.0245, 0.0010, _font("Arial Bold.ttf", "LiberationSans-Bold.ttf"), 1.55)
        bm.transform(Matrix(((0, 0, -1, xf - 0.0008), (-1, 0, 0, 0.0), (0, 1, 0, zc), (0, 0, 0, 1))))
        lib.obj_from_bm("bonnet_badge_letters", bm, mat="badge_silver", asm=b, smooth=30)
    # bonnet catch striker under the nose
    lib.cyl("bonnet_striker", (x0 + 0.04, 0, z_bonnet(x0) - 0.036), (x0 + 0.04, 0, z_bonnet(x0) - 0.075),
            0.006, seg=10, mat="zinc", asm=a)


def build_wing(sy, sn, ru_n, ru_f, ru_m):
    a = Asm(f"body_wing_{sn}", f"Front wing, {ru_n}", G, out=(-0.3, sy, 0.2), info={
        "Material": "Aluminium alloy",
        "Fixing": "Bolts and rivets to bulkhead and radiator grille panel",
    })
    xn, xr = S.X_NOSE, S.X_BULKHEAD - 0.004
    yo = S.Y_BODY
    # outer side skin with the wheel arch
    ar = arch(0.0, zf=0.665, zr=0.600)
    top = [(xn, z_wing(xn) - 0.049), (xr, z_wing(xr) - 0.049)]
    outline = [top[0], top[1], (xr, 0.600)] + list(reversed(ar)) + [(xn, 0.665)]
    vent = lib.rect2d(0.20, 0.43, 1.035, 1.125, 0.018)
    lib.prism(f"wing_side_{sn}", outline, "XZ", sy * (yo - SK), sy * yo, holes=[vent], mat=BODY,
              asm=a, bevel=0.0015)

    # top panel with the rounded shoulder
    def top_sec(x):
        zt = z_wing(x)
        outer = [(0.606, zt), (0.800, zt - 0.004)] + \
            [(0.800 + 0.045 * math.sin(t), zt - 0.049 + 0.045 * math.cos(t))
             for t in (math.radians(d) for d in (15, 30, 45, 60, 75, 90))]
        inner = [(0.800 + 0.041 * math.sin(t), zt - 0.049 + 0.041 * math.cos(t))
                 for t in (math.radians(d) for d in (90, 75, 60, 45, 30, 15))] + \
            [(0.800, zt - 0.008), (0.606, zt - 0.004)]
        return [(sy * y, z) for y, z in outer + inner]

    lib.loft_yz(f"wing_top_{sn}", [(xn, top_sec(xn)), (xr, top_sec(xr))], mat=BODY, asm=a,
                bevel=0.0)
    # nose (headlamp) panel
    zt = z_wing(xn)
    HL = (0.600, 0.915)
    SL = (0.765, 1.000)
    IN = (0.765, 0.800)
    nose = lib.fillet2d([(0.438, 0.700, 0), (0.845, 0.700, 0.01), (0.845, zt - 0.004, 0.045),
                         (0.438, zt - 0.004, 0)], n=8)
    holes = [lib.circle2d(HL[0], HL[1], 0.094, 32), lib.circle2d(SL[0], SL[1], 0.036, 20),
             lib.circle2d(IN[0], IN[1], 0.036, 20)]
    m = lambda pts: [(sy * y, z) for y, z in pts]
    lib.prism(f"wing_nose_{sn}", m(nose), "YZ", xn, xn + SK, holes=[m(h) for h in holes],
              mat=BODY, asm=a, bevel=0.0015)
    # inner wing (engine-bay side wall) and the mud shield over the wheel
    inner = [(xn + 0.01, 0.700), (xn + 0.01, zt - 0.03), (xr, z_wing(xr) - 0.03), (xr, 0.95),
             (0.42, 0.95), (0.42, 0.700)]
    lib.prism(f"wing_inner_{sn}", inner, "XZ", sy * 0.556, sy * 0.560, mat=BODY, asm=a)
    strip_along(f"wing_mudshield_{sn}", ar,
                [(0.0, sy * 0.560), (0.0, sy * (yo - SK)), (0.004, sy * (yo - SK)), (0.004, sy * 0.560)],
                mat=BODY, asm=a)

    # --- sub-assemblies
    eb = Asm(f"body_wing_eyebrow_{sn}", f"Wheel arch eyebrow, front {ru_m}", G, parent=a,
             out=(0, sy, 0), info={"Material": "Black plastic"})
    strip_along(f"eyebrow_F_{sn}", ar,
                [(-0.004, sy * 0.846), (0.042, sy * 0.846), (0.042, sy * 0.858),
                 (0.020, sy * S.Y_FLARE), (-0.004, sy * S.Y_FLARE)], mat="plastic_black", asm=eb)

    vg = Asm(f"body_wing_vent_{sn}", f"Wing air intake grille, {ru_f}", G, parent=a,
             out=(0, sy, 0))
    lib.prism(f"vent_frame_{sn}", lib.rect2d(0.185, 0.445, 1.020, 1.140, 0.022), "XZ",
              sy * (yo + 0.001), sy * (yo + 0.007), holes=[lib.rect2d(0.205, 0.425, 1.040, 1.120, 0.012)],
              mat="plastic_black", asm=vg, bevel=0.001)
    for k in range(5):
        z = 1.048 + k * 0.016
        lib.box(f"vent_slat_{sn}_{k}", 0.205, 0.425, sy * (yo - 0.010), sy * (yo + 0.004), z, z + 0.006,
                rot=("X", sy * 25.0), mat="plastic_black", asm=vg, bevel=0.0)

    lc = Asm(f"body_lamps_F_{sn}", f"Front lamps, {ru_f}", G, parent=a, out=(-1, 0, 0), info={
        "Headlamp": "Round, 7 in",
        "Alongside": "Side lamp and direction indicator lamp",
    })
    c = Vector((xn, sy * HL[0], HL[1]))
    ax = (-1, 0, 0)
    lib.prism(f"headlamp_surround_{sn}", m(lib.rect2d(0.482, 0.718, 0.795, 1.035, 0.028)), "YZ",
              xn - 0.010, xn, holes=[m(lib.circle2d(HL[0], HL[1], 0.092, 32))],
              mat="plastic_black", asm=lc, bevel=0.003)
    lib.lathe(f"headlamp_bowl_{sn}", [(0.0, -0.085), (0.060, -0.068), (0.090, -0.018), (0.090, -0.002),
                                      (0.084, -0.002), (0.084, -0.014), (0.055, -0.060), (0.0, -0.076)],
              origin=c, axis=ax, seg=40, closed=True, mat="reflector", asm=lc, smooth=60)
    lib.sphere(f"headlamp_bulb_{sn}", c + Vector((0.045, 0, 0)), 0.014, seg=16, rings=8,
               mat="lamp_clear", asm=lc)
    lib.lathe(f"headlamp_lens_{sn}", [(0.086, -0.004), (0.086, 0.002), (0.070, 0.012), (0.040, 0.020),
                                      (0.0, 0.023), (0.0, 0.018), (0.040, 0.015), (0.068, 0.008),
                                      (0.082, -0.004)],
              origin=c, axis=ax, seg=40, closed=True, mat="lamp_clear", asm=lc, smooth=60)
    lib.ring(f"headlamp_rim_{sn}", c + Vector((-0.002, 0, 0)), c + Vector((-0.012, 0, 0)), 0.097, 0.085,
             seg=40, mat="chrome", asm=lc, bevel=0.002)
    lamp(f"sidelamp_{sn}", (xn, sy * SL[0], SL[1]), ax, 0.034, "lamp_clear", lc)
    lamp(f"indicator_F_{sn}", (xn, sy * IN[0], IN[1]), ax, 0.034, "lamp_amber", lc)
    lamp(f"repeater_{sn}", (0.10, sy * yo, 1.00), (0, sy, 0), 0.016, "lamp_amber", a, dome=0.012)

    mf = Asm(f"body_mudflap_F_{sn}", f"Mudflap, front {ru_m}", G, parent=a, out=(0, 0, -1))
    lib.box(f"mudflap_F_{sn}", 0.470, 0.478, sy * 0.60, sy * 0.86, 0.36, 0.62, mat="rubber", asm=mf,
            bevel=0.002)


def build_grille():
    a = Asm("body_grille_panel", "Radiator grille panel", G, out=(-1, 0, 0), info={
        "Function": "Carries grille and radiator, ties front wings together",
    })
    xn = S.X_NOSE
    zt = z_wing(xn) - 0.004
    frame = [(-0.434, 0.700), (0.434, 0.700), (0.434, zt), (-0.434, zt)]
    hole = lib.rect2d(-0.365, 0.365, 0.760, 1.045, 0.012)
    lib.prism("grille_panel_frame", frame, "YZ", xn, xn + SK, holes=[hole], mat=BODY, asm=a)
    lib.box("grille_panel_top", xn, xn + 0.095, -0.434, 0.434, zt - 0.004, zt, mat=BODY, asm=a)
    lib.box("front_apron", xn + 0.002, xn + 0.006, -0.434, 0.434, 0.662, 0.700, mat=BODY, asm=a)
    lib.box("bonnet_catch", xn + 0.02, xn + 0.07, -0.04, 0.04, zt, zt + 0.012, mat="zinc", asm=a)
    for y in (-0.30, 0.30):
        lib.cone(f"bonnet_buffer_{y}", (xn + 0.05, y, zt), (xn + 0.05, y, zt + 0.02), 0.012, 0.009,
                 seg=12, mat="rubber", asm=a)

    g = Asm("body_grille", "Radiator grille", G, parent=a, out=(-1, 0, 0), info={
        "Material": "Black plastic",
    })
    x0 = xn - 0.012
    lib.prism("grille_surround", lib.rect2d(-0.385, 0.385, 0.742, 1.063, 0.016), "YZ", x0, xn,
              holes=[lib.rect2d(-0.350, 0.350, 0.775, 1.030, 0.008)], mat="plastic_black", asm=g,
              bevel=0.003)
    bars = []
    nh = 11
    for k in range(nh):
        z = 0.775 + (k + 0.5) * (1.030 - 0.775) / nh
        bars.append(lib.box("gh", x0 + 0.002, xn - 0.001, -0.350, 0.350, z - 0.004, z + 0.004,
                            mat="plastic_black", bevel=0.0))
    nv = 17
    for k in range(1, nv):
        y = -0.350 + k * 0.700 / nv
        w = 0.008 if k % 4 == 0 else 0.0035
        bars.append(lib.box("gv", x0 + 0.004, xn - 0.002, y - w, y + w, 0.775, 1.030,
                            mat="plastic_black", bevel=0.0))
    lib.join("grille_mesh", bars, asm=g)
    build_badge(g, x0, -0.235, 0.835)


def _font(*names):
    for n in names:
        for d in ("/System/Library/Fonts/Supplemental/", "/Library/Fonts/", "/usr/share/fonts/truetype/liberation/"):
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


def build_badge(parent, x0, yc, zc, a=0.050, b=0.026):
    """The maker's oval on the grille: cream rim, dark green field, thin inner line and
    cream lettering - two staggered words in heavy slanted capitals with a flag-shaped mark
    after the first and before the second. Built from primitives and a system font, not
    traced from artwork. It is one assembly with its own materials, so a debadged render only needs
    BADGE = False.
    """
    asm = Asm("body_badge", "Grille badge", G, parent=parent, out=(-1, 0, 0), info={
        "Material": "Plastic, green with gold lettering",
    })
    if not BADGE:
        lib.prism("badge_oval", _ellipse(yc, zc, a, b), "YZ", x0 - 0.004, x0 + 0.001,
                  mat="badge_green", bevel=0.001, asm=asm)
        return
    # layers, front to back: lettering and inner line, green field, cream rim
    xr = x0 - 0.0036                                    # face of the cream rim
    xf = x0 - 0.0042                                    # face of the green field
    lib.prism("badge_rim", _ellipse(yc, zc, a, b), "YZ", xr, x0 + 0.001, mat="badge_gold",
              bevel=0.0008, asm=asm)
    lib.prism("badge_oval", _ellipse(yc, zc, a - 0.0024, b - 0.0024), "YZ", xf, xr + 0.0002,
              mat="badge_green", bevel=0.0, asm=asm)
    xt = xf - 0.0005                                    # face of the lettering
    parts = [lib.prism("bl", _ellipse(yc, zc, a - 0.0040, b - 0.0040), "YZ", xt, xf + 0.0003,
                       holes=[_ellipse(yc, zc, a - 0.0047, b - 0.0047)], mat="badge_gold", bevel=0.0)]

    def poly(pts):                                      # u to the viewer's right, v up
        parts.append(lib.prism("bs", [(yc - u, zc + v) for u, v in pts], "YZ", xt, xf + 0.0003,
                               mat="badge_gold", bevel=0.0))

    font = _font("Arial Black.ttf", "Arial Bold.ttf", "LiberationSans-Bold.ttf")
    size, slant = 0.0215, 0.20
    words = (("LAND", -0.0045, 0.0070), ("ROVER", 0.0030, -0.0076))
    for word, u, v in words:
        bm = _text_bm(word, size, 0.0010, font)
        for vert in bm.verts:
            vert.co.x += slant * vert.co.y              # upright face sheared into an italic
        bm.transform(Matrix(((0, 0, -1, xt + 0.0005), (-1, 0, 0, yc - u), (0, 1, 0, zc + v), (0, 0, 0, 1))))
        parts.append(lib.obj_from_bm("bt", bm, mat="badge_gold", smooth=30))
    # the two marks are what is left of the old "Z" stroke that joined the words: a short bar
    # after the first word with a shallow wedge folding back under it from its far end, and
    # the same turned half a turn before the second word. Clear of the letters, on the
    # centre line of each word.
    shape = ((0.0004, 0.0011), (0.0064, 0.0011), (0.0060, -0.0011), (0.0003, -0.0033),
             (0.0032, -0.0011), (0.0, -0.0011))
    for sgn, (u0, v0) in ((1, (0.0202, 0.0076)), (-1, (-0.0290, -0.0082))):
        poly([(u0 + sgn * du, v0 + sgn * dv) for du, dv in shape])
    lib.join("badge_lettering", parts, asm=asm)


def _ellipse(cy, cz, a, b, n=56):
    return [(cy + a * math.cos(2 * math.pi * k / n), cz + b * math.sin(2 * math.pi * k / n))
            for k in range(n)]


def build_bulkhead():
    a = Asm("body_bulkhead", "Bulkhead", G, out=(0, 0, 1), info={
        "Material": "Steel",
        "Function": "Carries doors, steering column, pedals, windscreen",
    })
    xb = S.X_BULKHEAD
    hole = lib.circle2d(S.P_STEER_COLUMN_BULKHEAD[1], S.P_STEER_COLUMN_BULKHEAD[2], 0.030, 20)
    lib.prism("bulkhead_panel", [(-0.800, 0.950), (0.800, 0.950), (0.800, S.Z_BONNET_REAR),
                                 (-0.800, S.Z_BONNET_REAR)], "YZ", xb, xb + 0.005, holes=[hole],
              mat=BODY, asm=a)
    # scuttle: the box section under the windscreen that carries the two vent flaps
    vents = [lib.rect2d(sy * 0.37 - 0.215, sy * 0.37 + 0.215, 1.280, 1.332, 0.010) for sy in (-1, 1)]
    lib.prism("scuttle_face", [(-0.800, S.Z_BONNET_REAR), (0.800, S.Z_BONNET_REAR),
                               (0.800, Z_SCUTTLE), (-0.800, Z_SCUTTLE)], "YZ", xb, xb + 0.005,
              holes=vents, mat=BODY, asm=a)
    lib.box("scuttle_top", xb, xb + 0.075, -0.800, 0.800, Z_SCUTTLE - 0.005, Z_SCUTTLE, mat=BODY, asm=a)
    lib.box("scuttle_back", xb + 0.070, xb + 0.075, -0.800, 0.800, 1.290, Z_SCUTTLE, mat=BODY, asm=a)
    for sy, sn, *_ in SIDES:
        # door (A) pillars
        lib.box(f"a_post_{sn}", xb, xb + 0.022, sy * 0.800, sy * S.Y_BODY, 0.600, Z_SCUTTLE, mat=BODY,
                asm=a, bevel=0.004)
        lib.box(f"a_post_inner_{sn}", xb, xb + 0.060, sy * 0.795, sy * 0.800, 0.690, Z_SCUTTLE,
                mat=BODY, asm=a)
        # footwell (toe box)
        path = [(0.640, 0.950), (0.424, 0.930), (0.424, 0.760), (0.470, 0.690)]
        shell = path + [(p[0] + 0.004, p[1] + (0.004 if i < 2 else 0.0)) for i, p in
                        reversed(list(enumerate(path)))]
        shell = path + [(0.474, 0.690), (0.428, 0.761), (0.428, 0.926), (0.640, 0.946)]
        lib.prism(f"footwell_{sn}", shell, "XZ", sy * 0.280, sy * 0.800, mat=BODY, asm=a)
        side = [(0.640, 0.950), (0.424, 0.930), (0.424, 0.760), (0.470, 0.690), (0.640, 0.690)]
        lib.prism(f"footwell_inner_{sn}", side, "XZ", sy * 0.280, sy * 0.284, mat=BODY, asm=a)
        lib.prism(f"footwell_outer_{sn}", side, "XZ", sy * 0.796, sy * 0.800, mat=BODY, asm=a)
        v = Asm(f"body_vent_flap_{sn}", f"Bulkhead vent flap, {SIDES[0 if sy < 0 else 1][4]}", G,
                parent=a, out=(-1, 0, 0.3), info={"Function": "Fresh air supply to vehicle interior"})
        lib.box(f"vent_flap_{sn}", xb - 0.006, xb - 0.001, sy * 0.37 - 0.222, sy * 0.37 + 0.222,
                1.273, 1.339, mat=BODY, asm=v, bevel=0.003)
        lib.prism(f"vent_seal_{sn}", lib.rect2d(sy * 0.37 - 0.218, sy * 0.37 + 0.218, 1.277, 1.335, 0.010),
                  "YZ", xb - 0.001, xb + 0.001,
                  holes=[lib.rect2d(sy * 0.37 - 0.208, sy * 0.37 + 0.208, 1.287, 1.325, 0.006)],
                  mat="rubber", asm=v, bevel=0.0)


def build_windscreen():
    a = Asm("body_windscreen", "Windscreen frame", G, out=(-0.3, 0, 1), info={
        "Glass": "Flat, laminated",
        "Fixing": "Hinged to bulkhead",
    })
    z0, z1 = Z_SCUTTLE + 0.002, S.Z_SCREEN_TOP + 0.02
    yb, yt = y_upper(z0) + 0.012, y_upper(z1) + 0.012
    outer = lib.fillet2d([(-yb, z0, 0.01), (yb, z0, 0.01), (yt, z1, 0.03), (-yt, z1, 0.03)], n=5)
    gb, gt = yb - 0.045, yt - 0.045
    hole = lib.fillet2d([(-gb, z0 + 0.050), (gb, z0 + 0.050), (gt, z1 - 0.050), (-gt, z1 - 0.050)],
                        0.035, 6)
    rake(lib.prism("screen_frame", outer, "YZ", X_SCREEN0, X_SCREEN0 + 0.030, holes=[hole],
                   mat=BODY, asm=a, bevel=0.004))
    g = Asm("body_windscreen_glass", "Windscreen glass", G, parent=a, out=(-1, 0, 0.3))
    big = lib.fillet2d([(-gb - 0.012, z0 + 0.038), (gb + 0.012, z0 + 0.038), (gt + 0.012, z1 - 0.038),
                        (-gt - 0.012, z1 - 0.038)], 0.045, 6)
    rake(lib.prism("screen_glass", big, "YZ", X_SCREEN0 + 0.010, X_SCREEN0 + 0.016, mat="glass",
                   asm=g, bevel=0.0))
    rake(lib.prism("screen_seal", big, "YZ", X_SCREEN0 - 0.003, X_SCREEN0 + 0.010,
                   holes=[lib.fillet2d([(-gb + 0.006, z0 + 0.056), (gb - 0.006, z0 + 0.056),
                                        (gt - 0.006, z1 - 0.056), (-gt + 0.006, z1 - 0.056)], 0.030, 6)],
                   mat="rubber", asm=g, bevel=0.002))
    w = Asm("body_wipers", "Wipers", G, parent=a, out=(-1, 0, 0.5))
    for k, y in enumerate((-0.52, 0.02)):
        base = Vector((S.X_BULKHEAD + 0.030, y, Z_SCUTTLE))
        lib.cyl(f"wiper_spindle_{k}", base, base + Vector((-0.006, 0, 0.022)), 0.009, seg=12,
                mat="plastic_black", asm=w)
        zb = Z_SCUTTLE + 0.075
        tip = Vector((X_SCREEN0 + (zb - Z_SCUTTLE) * RAKE - 0.012, y + 0.30, zb))
        lib.tube(f"wiper_arm_{k}", [base + Vector((-0.006, 0, 0.020)),
                                    base + Vector((-0.010, 0.06, 0.040)), tip], 0.0035, seg=8,
                 mat="plastic_black", asm=w)
        lib.box(f"wiper_blade_{k}", tip.x - 0.003, tip.x + 0.007, y + 0.10, y + 0.48,
                tip.z - 0.010, tip.z + 0.004, mat="rubber", asm=w, bevel=0.001)


def build_door(sy, sn, ru_n, ru_f, ru_m):
    a = Asm(f"body_door_{sn}", f"Front door, {ru_f}", G, out=(0, sy, 0), info={
        "Construction": "Steel frame, aluminium skin",
        "Hinges": "External, on bulkhead door pillar",
    })
    x0, x1 = S.X_DOOR_FRONT + 0.006, S.X_DOOR_REAR - 0.006
    zb, zw = 0.606, S.Z_WAIST
    yo = S.Y_BODY
    skin = lib.fillet2d([(x0, zb), (x1, zb), (x1, zw), (x0, zw)], 0.012, 4)
    lib.prism(f"door_skin_{sn}", skin, "XZ", sy * (yo - SK), sy * yo, mat=BODY, asm=a, bevel=0.0015)
    lib.box(f"door_frame_{sn}", x0 + 0.004, x1 - 0.004, sy * 0.800, sy * (yo - SK), zb + 0.004, zw - 0.002,
            mat=BODY, asm=a, bevel=0.004)
    lib.box(f"door_waist_rail_{sn}", x0, x1, sy * 0.792, sy * (yo + 0.004), zw - 0.004, zw + 0.012,
            mat=BODY, asm=a, bevel=0.004)

    # upper frame (leans in with the body, front edge follows the windscreen)
    t = Asm(f"body_door_top_{sn}", f"Door top (window frame), {ru_f}", G, parent=a, out=(0, sy, 0.6))
    zt0, zt1 = zw + 0.012, S.Z_SCREEN_TOP - 0.002
    xf0 = x0 + 0.004 + (zt0 - Z_SCUTTLE) * RAKE * 0 + 0.0
    xf1 = X_SCREEN0 + 0.036 + (zt1 - Z_SCUTTLE) * RAKE
    xfm = X_SCREEN0 + 0.036 + (Z_SCUTTLE + 0.03 - Z_SCUTTLE) * RAKE
    outer = lib.fillet2d([(x0, zt0, 0), (x1, zt0, 0), (x1, zt1, 0.02), (xf1, zt1, 0.03),
                          (xfm, Z_SCUTTLE + 0.03, 0.02), (x0, Z_SCUTTLE - 0.02, 0.01)], n=5)
    w = 0.034
    inner = lib.fillet2d([(x0 + w + 0.02, zt0 + w), (x1 - w, zt0 + w), (x1 - w, zt1 - w),
                          (xf1 + w * 1.25, zt1 - w), (xfm + w * 1.3, Z_SCUTTLE + 0.03),
                          (x0 + w + 0.02, Z_SCUTTLE - 0.03)], 0.03, 5)
    yd = S.Y_UPPER_WAIST
    tilt(lib.prism(f"door_top_frame_{sn}", outer, "XZ", sy * (yd - 0.012), sy * (yd + 0.012),
                   holes=[inner], mat=BODY, asm=t, bevel=0.003), sy)
    gl = Asm(f"body_door_glass_{sn}", f"Door glass, {ru_n}", G, parent=a, out=(0, sy * 0.3, 1))
    glass = lib.fillet2d([(x0 + w + 0.008, zt0 - 0.06), (x1 - w + 0.012, zt0 - 0.06),
                          (x1 - w + 0.012, zt1 - w + 0.012), (xf1 + w * 1.25 - 0.012, zt1 - w + 0.012),
                          (xfm + w * 1.3 - 0.012, Z_SCUTTLE + 0.03), (x0 + w + 0.008, Z_SCUTTLE - 0.03)],
                         0.03, 5)
    tilt(lib.prism(f"door_glass_{sn}", glass, "XZ", sy * (yd - 0.003), sy * (yd + 0.002),
                   mat="glass", asm=gl, bevel=0.0), sy)

    tr = Asm(f"body_door_trim_{sn}", f"Door trim casing, {ru_f}", G, parent=a, out=(0, -sy, 0))
    lib.prism(f"door_card_{sn}", lib.fillet2d([(x0 + 0.02, zb + 0.03), (x1 - 0.02, zb + 0.03),
                                               (x1 - 0.02, zw - 0.02), (x0 + 0.02, zw - 0.02)], 0.03, 4),
              "XZ", sy * 0.790, sy * 0.800, mat="plastic_grey", asm=tr, bevel=0.003)
    lib.tube(f"door_pull_{sn}", [(1.00, sy * 0.790, 1.02), (1.00, sy * 0.765, 1.03),
                                 (1.28, sy * 0.765, 1.03), (1.28, sy * 0.790, 1.02)], 0.011,
             fillet=0.02, seg=10, mat="plastic_black", asm=tr)
    lib.cyl(f"window_winder_{sn}", (1.12, sy * 0.790, 0.88), (1.12, sy * 0.770, 0.88), 0.022, seg=16,
            mat="plastic_black", asm=tr)
    lib.box(f"door_release_{sn}", 1.36, 1.46, sy * 0.775, sy * 0.790, 1.06, 1.10, mat="plastic_black",
            asm=tr, bevel=0.004)

    hd = Asm(f"body_door_handle_{sn}", f"Door handle, {ru_f}", G, parent=a, out=(0, sy, 0))
    lib.prism(f"handle_bezel_{sn}", lib.rect2d(1.395, 1.535, 1.070, 1.150, 0.018), "XZ",
              sy * (yo - 0.001), sy * (yo + 0.008), holes=[lib.rect2d(1.415, 1.515, 1.086, 1.134, 0.010)],
              mat="plastic_black", asm=hd, bevel=0.002)
    lib.box(f"handle_flap_{sn}", 1.418, 1.512, sy * (yo - 0.002), sy * (yo + 0.004), 1.090, 1.132,
            mat="plastic_black", asm=hd, bevel=0.003)
    lib.cyl(f"door_lock_{sn}", (1.500, sy * yo, 1.045), (1.500, sy * (yo + 0.006), 1.045), 0.010,
            seg=14, mat="chrome", asm=hd)
    lib.box(f"door_latch_{sn}", x1 - 0.035, x1 - 0.004, sy * 0.805, sy * 0.835, 1.03, 1.13,
            mat="zinc", asm=hd, bevel=0.002)

    hg = Asm(f"body_door_hinges_{sn}", f"Door hinges, {ru_f}", G, parent=a, out=(-0.5, sy, 0))
    for k, z in enumerate((0.760, 1.130)):
        xh = S.X_DOOR_FRONT - 0.006
        lib.prism(f"hinge_leaf_door_{sn}_{k}", [(xh + 0.004, z - 0.032), (xh + 0.075, z - 0.020),
                                                (xh + 0.075, z + 0.020), (xh + 0.004, z + 0.032)],
                  "XZ", sy * yo, sy * (yo + 0.006), mat=BODY, asm=hg, bevel=0.001)
        lib.box(f"hinge_leaf_post_{sn}_{k}", xh - 0.030, xh - 0.004, sy * yo, sy * (yo + 0.006),
                z - 0.032, z + 0.032, mat=BODY, asm=hg, bevel=0.001)
        lib.cyl(f"hinge_pin_{sn}_{k}", (xh, sy * (yo + 0.010), z - 0.036), (xh, sy * (yo + 0.010), z + 0.036),
                0.009, seg=14, mat="zinc", asm=hg)
        lib.bolt_circle(f"hinge_bolts_{sn}_{k}", (xh + 0.050, sy * (yo + 0.006), z), (0, sy, 0), 0.012, 2,
                        0.006, 0.004, mat="zinc", asm=hg, phase=math.pi / 2)

    mi = Asm(f"body_mirror_{sn}", f"Door mirror, {ru_n}", G, parent=a, out=(0, sy, 0.3))
    p0 = Vector((S.X_DOOR_FRONT - 0.006, sy * (yo + 0.012), 1.165))
    p1 = Vector((S.X_DOOR_FRONT - 0.050, sy * (yo + 0.130), 1.300))
    lib.tube(f"mirror_arm_{sn}", [p0, p0 + Vector((-0.02, sy * 0.05, 0.02)), p1,
                                  p1 + Vector((0, 0, 0.10))], 0.008, fillet=0.03, seg=10,
             mat="plastic_black", asm=mi)
    hc = p1 + Vector((0.0, sy * 0.045, 0.060))
    lib.box(f"mirror_head_{sn}", hc.x - 0.022, hc.x + 0.016, hc.y - 0.075, hc.y + 0.075, hc.z - 0.100,
            hc.z + 0.100, mat="plastic_black", asm=mi, bevel=0.012, bevel_seg=3)
    lib.box(f"mirror_glass_{sn}", hc.x + 0.016, hc.x + 0.018, hc.y - 0.066, hc.y + 0.066, hc.z - 0.091,
            hc.z + 0.091, mat="mirror", asm=mi, bevel=0.0)

    s = Asm(f"body_sill_{sn}", f"Sill panel, {ru_m}", G, out=(0, sy, -0.5), info={"Material": "Aluminium section"})
    lib.box(f"sill_{sn}", 0.470, 1.925, sy * 0.800, sy * (yo - 0.002), S.Z_SILL, 0.598, mat=BODY, asm=s,
            bevel=0.006)


def build_tub():
    a = Asm("body_tub", "Rear body tub", G, out=(0.3, 0, 1), info={
        "Material": "Aluminium alloy on steel reinforcements",
        "Comprises": "Side panels, floor, wheel boxes, rear posts",
    })
    x0, x1 = S.X_DOOR_REAR, S.X_BODY_REAR
    yo = S.Y_BODY
    zc = 1.200
    ar = arch(S.X_REAR_AXLE)
    for sy, sn, ru_n, ru_f, ru_m in SIDES:
        outline = [(x0, zc), (x1, zc), (x1, 0.615)] + list(reversed(ar)) + [(x0, 0.600)]
        holes = []
        if sy > 0:   # fuel filler recess on the right
            holes = [lib.circle2d(1.630, 1.000, 0.050, 24)]
        lib.prism(f"tub_side_{sn}", outline, "XZ", sy * (yo - SK), sy * yo, holes=holes, mat=BODY,
                  asm=a, bevel=0.0015)
        lib.box(f"tub_capping_{sn}", x0, x1, sy * 0.790, sy * (yo + 0.005), zc, Z_UP0, mat=BODY, asm=a,
                bevel=0.005)
        lib.box(f"tub_corner_cap_{sn}", x1 - 0.012, x1 + 0.004, sy * 0.800, sy * (yo + 0.005), 0.705, zc,
                mat=BODY, asm=a, bevel=0.005)
        # wheel box
        u = [(1.900, 0.720), (1.900, 1.000), (2.850, 1.000), (2.850, 0.720),
             (2.846, 0.720), (2.846, 0.996), (1.904, 0.996), (1.904, 0.720)]
        lib.prism(f"wheelbox_{sn}", u, "XZ", sy * 0.500, sy * (yo - SK), mat=BODY, asm=a)
        lib.box(f"wheelbox_inner_{sn}", 1.900, 2.850, sy * 0.500, sy * 0.504, 0.720, 1.000, mat=BODY, asm=a)
        # rear end (lamp) panel
        lib.prism(f"tub_rear_panel_{sn}", [(sy * 0.462, 0.705), (sy * yo, 0.705), (sy * yo, zc),
                                           (sy * 0.462, zc)], "YZ", x1 - SK, x1, mat=BODY, asm=a)
        lib.box(f"tub_rear_post_{sn}", x1 - 0.05, x1, sy * 0.455, sy * 0.470, 0.705, zc, mat=BODY, asm=a)

        eb = Asm(f"body_tub_eyebrow_{sn}", f"Wheel arch eyebrow, rear {ru_m}", G, parent=a,
                 out=(0, sy, 0), info={"Material": "Black plastic"})
        strip_along(f"eyebrow_R_{sn}", ar,
                    [(-0.004, sy * 0.846), (0.042, sy * 0.846), (0.042, sy * 0.858),
                     (0.020, sy * S.Y_FLARE), (-0.004, sy * S.Y_FLARE)], mat="plastic_black", asm=eb)
        lc = Asm(f"body_lamps_R_{sn}", f"Rear lamps, {ru_f}", G, parent=a, out=(1, 0, 0))
        ax = (1, 0, 0)
        lamp(f"indicator_R_{sn}", (x1, sy * 0.660, 1.105), ax, 0.036, "lamp_amber", lc)
        lamp(f"stoptail_{sn}", (x1, sy * 0.660, 1.005), ax, 0.036, "lamp_red", lc)
        lamp(f"foglamp_{sn}", (x1, sy * 0.660, 0.830), ax, 0.036, "lamp_red" if sy < 0 else "lamp_clear", lc)
        lib.cyl(f"reflector_R_{sn}", (x1, sy * 0.780, 0.930), (x1 + 0.006, sy * 0.780, 0.930), 0.026, seg=20,
                mat="lamp_red", asm=lc)
        mf = Asm(f"body_mudflap_R_{sn}", f"Mudflap, rear {ru_m}", G, parent=a, out=(0, 0, -1))
        lib.box(f"mudflap_R_{sn}", 2.830, 2.838, sy * 0.60, sy * 0.87, 0.34, 0.62, mat="rubber", asm=mf,
                bevel=0.002)
        lib.box(f"mudflap_R_bracket_{sn}", 2.826, 2.842, sy * 0.60, sy * 0.87, 0.60, 0.63, mat="zinc", asm=mf)
    lib.box("tub_floor", x0 + 0.004, x1 - 0.004, -(yo - SK), yo - SK, S.Z_TUB_FLOOR - 0.005, S.Z_TUB_FLOOR,
            mat=BODY, asm=a)
    ribs = [lib.box("r", x0 + 0.10, x1 - 0.06, y - 0.012, y + 0.012, S.Z_TUB_FLOOR, S.Z_TUB_FLOOR + 0.003,
                    mat=BODY, bevel=0.0) for y in (-0.40, -0.30, -0.20, -0.10, 0.0, 0.10, 0.20, 0.30, 0.40)]
    lib.join("tub_floor_ribs", ribs, asm=a)
    lib.box("tub_front_panel", x0, x0 + SK, -(yo - SK), yo - SK, 0.660, 0.960, mat=BODY, asm=a)
    lib.box("tub_rear_sill", x1 - 0.030, x1 + 0.002, -0.462, 0.462, 0.700, 0.732, mat="zinc", asm=a,
            bevel=0.004)
    fc = Asm("body_fuel_cap", "Fuel filler cap", G, parent=a, out=(0, 1, 0))
    lib.lathe("filler_cup", [(0.050, 0.0), (0.050, -0.030), (0.0, -0.030), (0.0, -0.026), (0.046, -0.026),
                             (0.046, 0.0)], origin=(1.630, yo, 1.000), axis=(0, 1, 0), seg=28, closed=True,
              mat="plastic_black", asm=fc)
    lib.cyl("filler_cap", (1.630, yo - 0.024, 1.000), (1.630, yo - 0.004, 1.000), 0.034, seg=24,
            edge=0.004, mat="plastic_black", asm=fc)


def build_upper_sides():
    x0, x1 = S.X_DOOR_REAR + 0.005, S.X_BODY_REAR - 0.004
    z0, z1 = Z_UP0, S.Z_GUTTER
    yw = S.Y_UPPER_WAIST
    for sy, sn, ru_n, ru_f, ru_m in SIDES:
        a = Asm(f"body_side_{sn}", f"Upper body side, {ru_f}", G, out=(0, sy, 0.3), info={
            "Material": "Aluminium alloy",
            "Window": "Sliding",
        })
        win = lib.rect2d(1.745, 2.870, 1.290, 1.722, 0.055, 6)
        tilt(lib.prism(f"side_panel_{sn}", [(x0, z0), (x1, z0), (x1, z1), (x0, z1)], "XZ",
                       sy * (yw - 0.018), sy * yw, holes=[win], mat=BODY, asm=a, bevel=0.002), sy)
        # rear end upper panel with the quarter light
        q = lib.rect2d(0.520, 0.690, 1.330, 1.715, 0.035, 5)
        m = lambda pts: [(sy * y, z) for y, z in pts]
        lib.prism(f"rear_upper_panel_{sn}", m([(0.462, z0), (yw, z0), (S.Y_UPPER_GUTTER, z1), (0.462, z1)]),
                  "YZ", x1 - 0.014, x1 + 0.004, holes=[m(q)], mat=BODY, asm=a, bevel=0.002)
        w = Asm(f"body_side_window_{sn}", f"Sliding side window, {ru_n}", G, parent=a, out=(0, sy, 0))
        tilt(lib.prism(f"side_window_seal_{sn}", lib.rect2d(1.730, 2.885, 1.275, 1.737, 0.065, 6), "XZ",
                       sy * (yw - 0.012), sy * (yw + 0.004),
                       holes=[lib.rect2d(1.762, 2.853, 1.307, 1.705, 0.042, 6)], mat="rubber", asm=w,
                       bevel=0.002), sy)
        tilt(lib.prism(f"side_glass_front_{sn}", lib.rect2d(1.750, 2.325, 1.295, 1.717, 0.05, 6), "XZ",
                       sy * (yw - 0.010), sy * (yw - 0.005), mat="glass", asm=w, bevel=0.0), sy)
        tilt(lib.prism(f"side_glass_rear_{sn}", lib.rect2d(2.290, 2.865, 1.295, 1.717, 0.05, 6), "XZ",
                       sy * (yw - 0.004), sy * (yw + 0.001), mat="glass", asm=w, bevel=0.0), sy)
        tilt(lib.box(f"side_window_divider_{sn}", 2.296, 2.320, sy * (yw - 0.012), sy * (yw + 0.004),
                     1.300, 1.712, mat="plastic_black", asm=w, bevel=0.002), sy)
        tilt(lib.box(f"side_window_catch_{sn}", 2.300, 2.316, sy * (yw - 0.030), sy * (yw - 0.012),
                     1.480, 1.530, mat="plastic_black", asm=w, bevel=0.003), sy)
        qg = Asm(f"body_quarter_glass_{sn}", f"Rear quarter glass, {ru_n}", G, parent=a, out=(1, 0, 0))
        lib.prism(f"quarter_glass_{sn}", m(lib.rect2d(0.508, 0.702, 1.318, 1.727, 0.040, 5)), "YZ",
                  x1 - 0.006, x1 - 0.001, mat="glass", asm=qg, bevel=0.0)
        lib.prism(f"quarter_seal_{sn}", m(lib.rect2d(0.500, 0.710, 1.310, 1.735, 0.045, 5)), "YZ",
                  x1 - 0.002, x1 + 0.008, holes=[m(lib.rect2d(0.528, 0.682, 1.338, 1.707, 0.030, 5))],
                  mat="rubber", asm=qg, bevel=0.002)


def roof_section(k):
    """Half profile (y, z) of the roof from the centre to the gutter; k squashes the crown
    (1 = full height, lower toward the front edge)."""
    zg = S.Z_GUTTER
    half = [(0.0, S.Z_ROOF), (0.200, S.Z_ROOF - 0.002), (0.400, S.Z_ROOF - 0.006), (0.540, S.Z_ROOF - 0.014),
            (0.620, S.Z_ROOF - 0.030), (0.675, S.Z_ROOF - 0.058), (0.712, S.Z_ROOF - 0.096),
            (0.735, S.Z_ROOF - 0.135), (0.748, zg + 0.004), (0.770, zg + 0.004), (0.770, zg + 0.016)]
    return [(y, zg + (z - zg) * (k if i < 8 else 1.0)) for i, (y, z) in enumerate(half)]


def roof_ring(k, inset=0.0, thick=0.006):
    h = roof_section(k)
    if inset:
        h = [(max(y - inset, 0.0), z - inset) for y, z in h[:8]] + [(h[7][0] - inset, S.Z_GUTTER - 0.004)] * 3
    outer = [(-y, z) for y, z in reversed(h[1:])] + h
    inner = [(y * (1 - thick / 0.75), z - thick) for y, z in reversed(outer)]
    return outer + inner


def build_roof():
    a = Asm("body_roof", "Roof", G, out=(0, 0, 1), info={
        "Material": "Aluminium alloy",
        "Feature": "Alpine lights in roof sides",
    })
    st = [(0.855, 0.30), (0.875, 0.52), (0.93, 0.74), (1.05, 0.88), (1.30, 0.96), (1.70, 1.0),
          (S.X_BODY_REAR + 0.012, 1.0)]
    lib.loft_yz("roof_skin", [(x, roof_ring(k)) for x, k in st], mat="paint_roof", asm=a, bevel=0.0,
                smooth=50, cap=False)
    # drip rail along the sides
    for sy, sn, *_ in SIDES:
        lib.box(f"roof_gutter_{sn}", 0.90, S.X_BODY_REAR + 0.012, sy * 0.742, sy * 0.774,
                S.Z_GUTTER - 0.006, S.Z_GUTTER + 0.004, mat="paint_roof", asm=a, bevel=0.003)
    lib.box("roof_rear_gutter", S.X_BODY_REAR - 0.004, S.X_BODY_REAR + 0.016, -0.742, 0.742,
            S.Z_GUTTER - 0.006, S.Z_GUTTER + 0.004, mat="paint_roof", asm=a, bevel=0.003)
    def roof_z(y, k):
        h = roof_section(k)
        for (y0, z0), (y1, z1) in zip(h[:-1], h[1:]):
            if y0 <= abs(y) <= y1:
                return z0 + (z1 - z0) * (abs(y) - y0) / (y1 - y0)
        return h[0][1]

    def end_panel(name, x, k, d):
        h = roof_section(k)[:9]
        top = [(-y, z) for y, z in reversed(h[1:])] + h
        pts = top + [(h[-1][0], S.Z_GUTTER - 0.006), (-h[-1][0], S.Z_GUTTER - 0.006)]
        lib.prism(name, pts, "YZ", x, x + d, mat="paint_roof", asm=a, bevel=0.0)

    end_panel("roof_rear_end", S.X_BODY_REAR - 0.006, 1.0, 0.021)
    end_panel("roof_front_end", st[0][0] - 0.003, st[0][1], 0.012)
    # pressed stiffening ribs along the roof
    for y in (-0.47, -0.16, 0.16, 0.47):
        secs = []
        for x, k in [(1.02, 0.86), (1.05, 0.88), (1.30, 0.96), (1.70, 1.0), (2.93, 1.0), (2.96, 1.0)]:
            hgt = 0.0 if x in (1.02, 2.96) else 0.006
            zl, zr = roof_z(y - 0.022, k), roof_z(y + 0.022, k)
            secs.append([(x, y - 0.022, zl - 0.003), (x, y - 0.012, roof_z(y - 0.012, k) + hgt),
                         (x, y + 0.012, roof_z(y + 0.012, k) + hgt), (x, y + 0.022, zr - 0.003)])
        lib.loft(f"roof_rib_{y}", secs, mat="paint_roof", asm=a, smooth=60)
    lib.box("roof_header", 0.870, 0.930, -0.725, 0.725, S.Z_GUTTER - 0.012, S.Z_GUTTER + 0.012,
            mat="paint_roof", asm=a, bevel=0.004)
    # alpine lights: dark glass let into the roof shoulders
    for sy, sn, ru_n, ru_f, ru_m in SIDES:
        al = Asm(f"body_alpine_light_{sn}", f"Alpine light, {ru_n}", G, parent=a, out=(0, sy, 1))
        h = roof_section(1.0)[4:8]

        def patch(xa, xb, grow, lift):
            secs = []
            n = 14
            for i in range(n + 1):
                x = lerp(xa, xb, i / n)
                # round the ends of the window
                e = min(i, n - i) / 2.0
                s = min(1.0, 0.45 + 0.55 * math.sin(min(e, 1.0) * math.pi / 2))
                mid = ((h[0][0] + h[-1][0]) / 2, (h[0][1] + h[-1][1]) / 2)
                ring = []
                for y, z in h:
                    yy = mid[0] + (y - mid[0]) * s * grow
                    zz = mid[1] + (z - mid[1]) * s * grow
                    nrm = Vector((0.55, 0.83)) if True else None
                    ring.append((x, sy * (yy + nrm.x * lift), zz + nrm.y * lift))
                for y, z in reversed(h):
                    yy = mid[0] + (y - mid[0]) * s * grow
                    zz = mid[1] + (z - mid[1]) * s * grow
                    ring.append((x, sy * (yy - 0.004), zz - 0.006))
                secs.append(ring)
            return secs

        lib.loft(f"alpine_seal_{sn}", patch(1.93, 2.75, 1.0, 0.0015), mat="rubber", asm=al, smooth=60)
        lib.loft(f"alpine_glass_{sn}", patch(1.955, 2.725, 0.80, 0.0035), mat="glass_tint", asm=al, smooth=60)
    hl = Asm("body_headlining", "Headlining", G, parent=a, out=(0, 0, -1))
    lib.loft_yz("headlining", [(x, roof_ring(k, inset=0.030, thick=0.004)) for x, k in st[2:-1] +
                               [(S.X_BODY_REAR - 0.03, 1.0)]], mat="plastic_grey", asm=hl, smooth=50)


def build_rear_door():
    a = Asm("body_rear_door", "Rear door", G, out=(1, 0, 0), info={
        "Opening": "Side-hinged, hinges on right",
        "On Door": "Spare wheel carrier",
    })
    x0, x1 = S.X_BODY_REAR - 0.004, S.X_BODY_REAR + 0.030
    yh = 0.452
    z0, z1 = 0.738, S.Z_GUTTER - 0.012
    outer = lib.fillet2d([(-yh, z0), (yh, z0), (yh, z1), (-yh, z1)], 0.03, 5)
    win = lib.rect2d(-0.365, 0.365, 1.345, 1.715, 0.05, 6)
    lib.prism("rear_door_panel", outer, "YZ", x0, x1, holes=[win], mat=BODY, asm=a, bevel=0.004)
    g = Asm("body_rear_door_glass", "Rear door glass", G, parent=a, out=(1, 0, 0.3))
    lib.prism("rear_door_glass", lib.rect2d(-0.380, 0.380, 1.330, 1.730, 0.06, 6), "YZ", x1 - 0.016,
              x1 - 0.011, mat="glass", asm=g, bevel=0.0)
    lib.prism("rear_door_seal", lib.rect2d(-0.388, 0.388, 1.322, 1.738, 0.065, 6), "YZ", x1 - 0.011,
              x1 + 0.005, holes=[lib.rect2d(-0.350, 0.350, 1.360, 1.700, 0.040, 6)], mat="rubber",
              asm=g, bevel=0.002)
    tr = Asm("body_rear_door_trim", "Rear door trim casing", G, parent=a, out=(-1, 0, 0))
    lib.prism("rear_door_card", lib.rect2d(-0.40, 0.40, 0.78, 1.30, 0.03, 4), "YZ", x0 - 0.010, x0,
              mat="plastic_grey", asm=tr, bevel=0.003)
    hd = Asm("body_rear_door_handle", "Rear door handle", G, parent=a, out=(1, 0, 0))
    lib.prism("rear_handle_bezel", lib.rect2d(-0.425, -0.300, 1.090, 1.170, 0.018), "YZ", x1 - 0.001,
              x1 + 0.008, holes=[lib.rect2d(-0.408, -0.317, 1.106, 1.154, 0.010)], mat="plastic_black",
              asm=hd, bevel=0.002)
    lib.box("rear_handle_flap", x1 - 0.002, x1 + 0.004, -0.405, -0.320, 1.110, 1.152, mat="plastic_black",
            asm=hd, bevel=0.003)
    lib.cyl("rear_lock", (x1, -0.330, 1.065), (x1 + 0.006, -0.330, 1.065), 0.010, seg=14, mat="chrome",
            asm=hd)
    hg = Asm("body_rear_door_hinges", "Rear door hinges", G, parent=a, out=(1, 0.5, 0))
    for k, z in enumerate((0.84, 1.20, 1.66)):
        lib.box(f"rear_hinge_leaf_{k}", x1, x1 + 0.006, yh - 0.085, yh + 0.012, z - 0.028, z + 0.028,
                mat=BODY, asm=hg, bevel=0.001)
        lib.box(f"rear_hinge_post_{k}", x1 - 0.004, x1 + 0.006, yh + 0.012, yh + 0.060, z - 0.028,
                z + 0.028, mat=BODY, asm=hg, bevel=0.001)
        lib.cyl(f"rear_hinge_pin_{k}", (x1 + 0.010, yh + 0.012, z - 0.032), (x1 + 0.010, yh + 0.012, z + 0.032),
                0.009, seg=14, mat="zinc", asm=hg)
    sc = Asm("body_spare_carrier", "Spare wheel carrier", G, parent=a, out=(1, 0, 0), info={
        "Wheel Fixing": "3 studs",
    })
    cx, cy, cz = S.SPARE_CENTER
    face = cx + 0.041
    lib.box("carrier_plate", x1, x1 + 0.006, cy - 0.16, cy + 0.16, cz - 0.16, cz + 0.16, mat=BODY, asm=sc,
            bevel=0.004)
    lib.cone("carrier_cone", (x1 + 0.006, cy, cz), (face - 0.006, cy, cz), 0.130, 0.085, seg=32, mat=BODY,
             asm=sc)
    lib.cyl("carrier_face", (face - 0.006, cy, cz), (face, cy, cz), 0.112, seg=32, mat=BODY, asm=sc)
    lib.bolt_circle("carrier_studs", (face, cy, cz), (1, 0, 0), S.STUD_PCD_R, 5, 0.007, 0.030,
                    hexagon=False, mat="zinc", asm=sc)


def build():
    build_bonnet()
    for s in SIDES:
        build_wing(*s)
    build_grille()
    build_bulkhead()
    build_windscreen()
    for s in SIDES:
        build_door(*s)
    build_tub()
    build_upper_sides()
    build_roof()
    build_rear_door()
