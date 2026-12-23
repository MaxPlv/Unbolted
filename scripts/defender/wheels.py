"""Road wheels: 7.50 R16 all-terrain tyre on the heavy-duty pressed-steel rim with a ring of twelve
round holes near the edge of the disc (ANR4583, 6.5 x 16; trade photo refs/catalogue_pages/wheels_p266.png
and photos of the real car: cream-white, five nuts, dark hub cap in the middle)."""
import math
import bpy
import bmesh
from mathutils import Vector, Matrix

from . import lib, mats, spec as S
from .lib import Asm

# (radius, axial offset; + = outboard) -- outer half of the carcass, bead -> crown
# the bead sits INSIDE the rim flange (flange inner face at 0.0855, lip radius 0.2255)
HALF = [(0.2082, 0.0835), (0.2215, 0.0842), (0.2275, 0.0880), (0.2300, 0.0960), (0.2340, 0.1040), (0.2420, 0.1110),
        (0.2620, 0.1185), (0.2880, 0.1232), (0.3120, 0.1245), (0.3340, 0.1228), (0.3520, 0.1185),
        (0.3640, 0.1128), (0.3735, 0.1060), (0.3806, 0.0975), (0.3852, 0.0870), (0.3875, 0.0720),
        (0.3887, 0.0450), (0.3893, 0.0)]          # with the 10.5 mm tread: radius 0.3998, the tyre stands on the floor
# inner skin of the carcass: the tyre is hollow
INNER = [(0.2082, 0.0660), (0.2200, 0.0690), (0.2400, 0.0930), (0.2700, 0.1080), (0.3100, 0.1130), (0.3450, 0.1080),
         (0.3625, 0.0960), (0.3705, 0.0760), (0.3740, 0.0400), (0.3750, 0.0)]
TYRE_PROF = ([(r, -h) for r, h in HALF] + [(r, h) for r, h in reversed(HALF[:-1])] +
             [(r, h) for r, h in INNER] + [(r, -h) for r, h in reversed(INNER[:-1])])
RIM_PROF = [
    (0.2235, 0.0980), (0.2255, 0.0940), (0.2255, 0.0890), (0.2210, 0.0855), (0.2075, 0.0830),
    (0.2045, 0.0620), (0.1985, 0.0560), (0.1880, 0.0440), (0.1870, -0.0180), (0.1980, -0.0460),
    (0.2045, -0.0550), (0.2075, -0.0830), (0.2210, -0.0855), (0.2255, -0.0890), (0.2255, -0.0940),
    (0.2235, -0.0980), (0.2190, -0.0970), (0.2205, -0.0920), (0.2175, -0.0890), (0.2035, -0.0865),
    (0.2005, -0.0580), (0.1940, -0.0490), (0.1828, -0.0200), (0.1838, 0.0460), (0.1945, 0.0590),
    (0.2005, 0.0650), (0.2035, 0.0865), (0.2175, 0.0890), (0.2205, 0.0920), (0.2190, 0.0970),
]
DISC_PROF = [  # centre disc; mounting (inner) face at +0.041, nuts seat at +0.046
    (0.1835, 0.0470), (0.1835, 0.0310), (0.1790, 0.0270), (0.1740, 0.0260), (0.1400, 0.0260),
    (0.1300, 0.0285), (0.1180, 0.0420), (0.1110, 0.0460), (0.0640, 0.0460), (0.0600, 0.0440),
    (0.0600, 0.0410), (0.1095, 0.0410), (0.1150, 0.0385), (0.1270, 0.0245), (0.1390, 0.0212),
    (0.1740, 0.0212), (0.1775, 0.0225), (0.1795, 0.0300), (0.1795, 0.0470),
]
TEXT_TOP = "TERRA GRIP  A/T"
TEXT_BOTTOM = "7.50 R16 LT   112/110 N   M+S   8 PLY RATING"


def carcass_r(h):
    """Carcass radius at axial offset h (outer skin, crown side of the widest point)."""
    h = abs(h)
    pts = [(hh, r) for r, hh in reversed(HALF) if r >= 0.312]
    for (h0, r0), (h1, r1) in zip(pts[:-1], pts[1:]):
        if h0 <= h <= h1:
            return r0 + (r1 - r0) * (h - h0) / (h1 - h0)
    return pts[-1][1]


def sidewall_h(r):
    """Axial offset of the sidewall skin at radius r."""
    for (r0, h0), (r1, h1) in zip(HALF[:-1], HALF[1:]):
        if r0 <= r <= r1:
            return h0 + (h1 - h0) * (r - r0) / (r1 - r0)
    return HALF[0][1]


def _node_mats():
    """Rubber and wheel paint with dust gathered in the recesses (ambient-occlusion driven)."""
    if "tyre_rubber" in bpy.data.materials:
        return

    def base(name):
        m = bpy.data.materials.new(name)
        try:
            m.use_nodes = True
        except Exception:
            pass
        nt = m.node_tree
        return m, nt, next(n for n in nt.nodes if n.type == "BSDF_PRINCIPLED")

    def dirt_mask(nt, distance, power, noise_scale):
        ao = nt.nodes.new("ShaderNodeAmbientOcclusion")
        ao.samples = 6
        ao.inputs["Distance"].default_value = distance
        inv = nt.nodes.new("ShaderNodeMath")
        inv.operation = "SUBTRACT"
        inv.inputs[0].default_value = 1.0
        pw = nt.nodes.new("ShaderNodeMath")
        pw.operation = "POWER"
        pw.inputs[1].default_value = power
        tc = nt.nodes.new("ShaderNodeTexCoord")
        nz = nt.nodes.new("ShaderNodeTexNoise")
        nz.inputs["Scale"].default_value = noise_scale
        nz.inputs["Detail"].default_value = 6.0
        nz.inputs["Roughness"].default_value = 0.65
        mul = nt.nodes.new("ShaderNodeMath")
        mul.operation = "MULTIPLY"
        add = nt.nodes.new("ShaderNodeMath")
        add.operation = "ADD"
        add.use_clamp = True
        sc = nt.nodes.new("ShaderNodeMath")
        sc.operation = "MULTIPLY"
        sc.inputs[1].default_value = 0.22
        L = nt.links.new
        L(ao.outputs["AO"], inv.inputs[1])
        L(inv.outputs[0], pw.inputs[0])
        L(tc.outputs["Object"], nz.inputs["Vector"])
        L(pw.outputs[0], mul.inputs[0])
        L(nz.outputs["Fac"], mul.inputs[1])
        L(nz.outputs["Fac"], sc.inputs[0])
        L(mul.outputs[0], add.inputs[0])
        L(sc.outputs[0], add.inputs[1])
        return add, tc

    # --- rubber
    m, nt, b = base("tyre_rubber")
    mask, tc = dirt_mask(nt, 0.02, 0.8, 55.0)
    mix = nt.nodes.new("ShaderNodeMixRGB")
    mix.inputs["Color1"].default_value = (0.0095, 0.0095, 0.0105, 1)
    mix.inputs["Color2"].default_value = (0.085, 0.074, 0.062, 1)
    rr = nt.nodes.new("ShaderNodeMapRange")
    rr.inputs["To Min"].default_value = 0.42
    rr.inputs["To Max"].default_value = 0.85
    fine = nt.nodes.new("ShaderNodeTexNoise")
    fine.inputs["Scale"].default_value = 900.0
    bp = nt.nodes.new("ShaderNodeBump")
    bp.inputs["Strength"].default_value = 0.12
    bp.inputs["Distance"].default_value = 0.001
    L = nt.links.new
    L(mask.outputs[0], mix.inputs["Fac"])
    L(mix.outputs["Color"], b.inputs["Base Color"])
    L(mask.outputs[0], rr.inputs["Value"])
    L(rr.outputs["Result"], b.inputs["Roughness"])
    L(tc.outputs["Object"], fine.inputs["Vector"])
    L(fine.outputs["Fac"], bp.inputs["Height"])
    L(bp.outputs["Normal"], b.inputs["Normal"])
    m.diffuse_color = (0.02, 0.02, 0.02, 1)
    mats._cache["tyre_rubber"] = m

    # --- painted steel wheel
    m, nt, b = base("wheel_paint")
    mask, tc = dirt_mask(nt, 0.035, 1.1, 30.0)
    mix = nt.nodes.new("ShaderNodeMixRGB")
    mix.inputs["Color1"].default_value = (0.69, 0.675, 0.590, 1)     # cream-white, as on the photos of the real car
    mix.inputs["Color2"].default_value = (0.075, 0.062, 0.050, 1)    # brake dust / road film
    rr = nt.nodes.new("ShaderNodeMapRange")
    rr.inputs["To Min"].default_value = 0.30
    rr.inputs["To Max"].default_value = 0.70
    L = nt.links.new
    L(mask.outputs[0], mix.inputs["Fac"])
    L(mix.outputs["Color"], b.inputs["Base Color"])
    L(mask.outputs[0], rr.inputs["Value"])
    L(rr.outputs["Result"], b.inputs["Roughness"])
    b.inputs["Coat Weight"].default_value = 0.35
    b.inputs["Coat Roughness"].default_value = 0.18
    m.diffuse_color = (0.69, 0.67, 0.59, 1)
    mats._cache["wheel_paint"] = m


def _tread(bm, M):
    """All-terrain block pattern: centre chevrons, intermediate blocks, wrap-over shoulder lugs."""
    N = 32
    R = 0.389
    P = 2 * math.pi * R / N
    depth = 0.0105

    def block(a0, h0, h1, s_c, width, skew, top_extra=0.0, w1=None, n=None):
        n = n or max(2, int(abs(h1 - h0) / 0.008))
        rings = []
        for i in range(n + 1):
            t = i / n
            h = h0 + (h1 - h0) * t
            w = width + ((w1 - width) * t if w1 is not None else 0.0)
            sc = s_c + skew * (h - (h0 + h1) / 2)
            rc = carcass_r(h)
            rb, rt = rc - 0.002, rc + depth + top_extra
            ring = []
            for s, r in ((sc - w / 2, rb), (sc + w / 2, rb), (sc + w / 2 * 0.90, rt), (sc - w / 2 * 0.90, rt)):
                a = a0 + s / R
                ring.append(bm.verts.new(M @ Vector((r * math.cos(a), r * math.sin(a), h))))
            rings.append(ring)
        for A, B in zip(rings[:-1], rings[1:]):
            for j in range(4):
                bm.faces.new((A[j], A[(j + 1) % 4], B[(j + 1) % 4], B[j]))
        bm.faces.new(rings[0])
        bm.faces.new(rings[-1])

    for k in range(N):
        a = 2 * math.pi * k / N
        ah = a + math.pi / N
        # centre chevron (two halves with a sipe between)
        block(a, -0.0290, -0.0012, 0.0, 0.052, 0.55)
        block(a, 0.0012, 0.0290, 0.0, 0.052, -0.55)
        # intermediate rows, half a pitch out of step
        block(ah, 0.0375, 0.0700, 0.0, 0.050, 0.30)
        block(ah, -0.0700, -0.0375, 0.0, 0.050, -0.30)
        # shoulder lugs: long ones reach down the sidewall
        long_ = (k % 2 == 0)
        e = 0.1215 if long_ else 0.1100
        block(a, 0.0785, e, 0.0, 0.046, 0.0, w1=0.034 if long_ else 0.040, n=7)
        e = 0.1215 if not long_ else 0.1100
        block(a, -0.0785, -e, 0.0, 0.046, 0.0, w1=0.034 if not long_ else 0.040, n=7)


_TEXT_CACHE = {}


def _text_mesh(body, size):
    """Flat 3D text as (verts, faces) in its own XY plane, centred in X."""
    key = (body, size)
    if key in _TEXT_CACHE:
        return _TEXT_CACHE[key]
    cu = bpy.data.curves.new("tyre_text", "FONT")
    cu.body = body
    cu.size = size
    cu.extrude = 0.5      # unit depth, scaled when wrapped
    cu.align_x = "CENTER"
    cu.resolution_u = 3
    ob = bpy.data.objects.new("tyre_text", cu)
    bpy.context.scene.collection.objects.link(ob)
    dg = bpy.context.evaluated_depsgraph_get()
    dg.update()
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    verts = [tuple(v.co) for v in me.vertices]
    faces = [tuple(p.vertices) for p in me.polygons]
    bpy.data.objects.remove(ob)
    bpy.data.curves.remove(cu)
    bpy.data.meshes.remove(me)
    _TEXT_CACHE[key] = (verts, faces)
    return verts, faces


def _lettering(bm, M, body, size, r_base, phi0, raise_=0.0019):
    verts, faces = _text_mesh(body, size)
    r_mid = r_base + size * 0.36
    new = []
    for x, y, z in verts:
        r = r_base + y
        phi = phi0 - x / r_mid
        h = sidewall_h(r) + (raise_ if z > 0 else -0.0015)
        new.append(bm.verts.new(M @ Vector((r * math.cos(phi), r * math.sin(phi), h))))
    for f in faces:
        try:
            bm.faces.new([new[i] for i in f])
        except ValueError:
            pass


def _tyre(key, c, axis, asm):
    M = lib._axis_matrix(c, axis)
    body = lib.lathe(key + "_carcass", TYRE_PROF, origin=c, axis=axis, seg=128, closed=True,
                     mat="tyre_rubber", smooth=60)
    bm = bmesh.new()
    _tread(bm, M)
    tread = lib.obj_from_bm(key + "_tread", bm, mat="tyre_rubber", smooth=35)
    # sidewall dressing: two fine concentric ribs, a rim-protector bead and raised lettering
    extras = []
    for sgn in (1, -1):
        for r0, r1, up in ((0.2440, 0.2475, 0.0014), (0.3440, 0.3470, 0.0012), (0.2800, 0.2812, 0.0008),
                           (0.3330, 0.3342, 0.0008)):
            prof = [(r0, sgn * (sidewall_h(r0) - 0.001)), (r0, sgn * (sidewall_h(r0) + up)),
                    (r1, sgn * (sidewall_h(r1) + up)), (r1, sgn * (sidewall_h(r1) - 0.001))]
            extras.append(lib.lathe("rib", prof, origin=c, axis=axis, seg=128, closed=True,
                                    mat="tyre_rubber", smooth=60))
    bm = bmesh.new()
    _lettering(bm, M, TEXT_TOP, 0.030, 0.2920, math.pi / 2)
    _lettering(bm, M, TEXT_BOTTOM, 0.0155, 0.3000, -math.pi / 2)
    extras.append(lib.obj_from_bm(key + "_letters", bm, mat="tyre_rubber", smooth=30))
    return lib.join(key + "_tyre", [body, tread] + extras, asm=asm)


def _rim(key, c, M, asm):
    axis = M.to_3x3() @ Vector((0, 0, 1))
    barrel = lib.lathe(key + "_barrel", RIM_PROF, origin=c, axis=axis, seg=96, closed=True,
                       mat="wheel_paint", smooth=50)
    disc = lib.lathe(key + "_disc", DISC_PROF, origin=c, axis=axis, seg=96, closed=True,
                     mat="wheel_paint", smooth=50)
    cutters = []
    for k in range(12):                           # ring of slightly oval holes near the edge of the disc
        a = 2 * math.pi * (k + 0.5) / 12
        rc = 0.1565
        pts = []
        for i in range(28):
            b = 2 * math.pi * i / 28
            u, v = rc + 0.0135 * math.cos(b), 0.0165 * math.sin(b)
            pts.append((u * math.cos(a) - v * math.sin(a), u * math.sin(a) + v * math.cos(a)))
        cut = lib.prism("cut", pts, "XY", 0.005, 0.060, bevel=0.0)
        cut.data.transform(M)
        cutters.append(cut)
    for k in range(5):
        # stud hole
        a = 2 * math.pi * k / 5
        p = Vector((S.STUD_PCD_R * math.cos(a), S.STUD_PCD_R * math.sin(a), 0))
        cutters.append(lib.cyl("cut", M @ (p + Vector((0, 0, 0.02))), M @ (p + Vector((0, 0, 0.08))),
                               0.0090, seg=16))
    lib.boolean_cut(disc, cutters, solver="MANIFOLD")   # the exact solver turns this thin dish inside out
    weld = lib.lathe(key + "_weld", [(0.1838, 0.0440), (0.1838, 0.0500), (0.1790, 0.0478)], origin=c,
                     axis=axis, seg=96, closed=True, mat="wheel_paint", smooth=60)
    rim = lib.join(key + "_rim", [barrel, disc, weld], asm=asm)
    m = rim.modifiers.new("Bevel", "BEVEL")
    m.width = 0.0012
    m.segments = 2
    m.limit_method = "ANGLE"
    m.angle_limit = math.radians(50)
    return rim


def wheel(key, label, centre, axis, parent=None, out=None, nuts_at=range(5), turn=0.0, valve=0.0):
    """One complete wheel. axis points OUTBOARD (the visible face of the rim).

    nuts_at : stud positions that carry a nut (the spare hangs on three)
    turn    : rotation of the stud pattern about the axis; valve : angle of the valve in the wheel's own frame"""
    _node_mats()
    a = Asm(key, label, "wheels", info={
        "Tyre": "7.50 R16, all-terrain",
        "Wheel Rim": "Pressed steel, 6.5 × 16",
        "Fixing": "5 nuts, PCD 165.1 mm",
    }, parent=parent, out=out or axis)
    c = Vector(centre)
    M = lib._axis_matrix(c, axis) @ Matrix.Rotation(turn, 4, "Z")
    ty = Asm(key + "_tyre", "Tyre", "wheels", parent=a, out=out or axis, info={
        "Size": "7.50 R16",
        "Overall Diameter": "Approx. 800 mm",
    })
    _tyre(key, c, axis, ty)
    _rim(key, c, M, a)
    # wheel nuts: hexagon with a chamfered crown and a conical seat
    nt = Asm(key + "_nuts", "Wheel nuts", "wheels", parent=a, out=out or axis, info={
        "Quantity": str(len(list(nuts_at))),
    })
    nuts = []
    for k in nuts_at:
        ang = 2 * math.pi * k / 5
        p = M @ Vector((S.STUD_PCD_R * math.cos(ang), S.STUD_PCD_R * math.sin(ang), 0.0455))
        ax = Vector(axis).normalized()
        nuts.append(lib.cone("n", p, p + ax * 0.006, 0.0105, 0.0150, seg=18, mat="zinc"))
        nuts.append(lib.lathe("n", [(0.0155, 0.006), (0.0155, 0.0195), (0.0125, 0.0225), (0.0085, 0.0225),
                                    (0.0085, 0.006)], origin=p, axis=ax, seg=6, closed=True,
                              mat="zinc", smooth=None))
    nn = lib.join(key + "_nuts", nuts, asm=nt)
    nn.data.shade_flat()
    # valve and a balance weight
    V = M @ Matrix.Rotation(valve, 4, "Z")
    lib.tube(key + "_valve", [V @ Vector((0.1915, 0, 0.040)), V @ Vector((0.186, 0, 0.060)),
                              V @ Vector((0.181, 0, 0.078))], [0.0048, 0.0042, 0.0034], seg=10,
             mat="rubber", asm=a)
    lib.cyl(key + "_valve_cap", V @ Vector((0.181, 0, 0.078)), V @ Vector((0.1785, 0, 0.088)), 0.0042,
            seg=10, mat="plastic_black", asm=a)
    aw = 2.3
    wm = M @ Matrix.Rotation(aw, 4, "Z")
    lib.box(key + "_weight", -0.006, 0.006, -0.022, 0.022, -0.004, 0.004, mat="zinc", asm=a,
            bevel=0.0015).data.transform(wm @ Matrix.Translation((0.2215, 0, 0.0985)))
    return a


def build():
    y, z = S.Y_WHEEL, S.Z_AXLE
    # valve at the bottom of the wheel (photo exterior_filler_wheel); local +Y points down on the right-hand side
    lo = math.radians(90)
    wheel("wheel_FL", "Road wheel, front left", (S.X_FRONT_AXLE, -y, z), (0, -1, 0), valve=-lo)
    wheel("wheel_FR", "Road wheel, front right", (S.X_FRONT_AXLE, y, z), (0, 1, 0), valve=lo)
    wheel("wheel_RL", "Road wheel, rear left", (S.X_REAR_AXLE, -y, z), (0, -1, 0), valve=-lo)
    wheel("wheel_RR", "Road wheel, rear right", (S.X_REAR_AXLE, y, z), (0, 1, 0), valve=lo)
    # the spare hangs on the three studs of the door carrier: one at the top, two below (trade photo body_p192)
    wheel("wheel_spare", "Spare wheel", S.SPARE_CENTER, (1, 0, 0), nuts_at=(0, 2, 3), turn=math.pi, valve=math.radians(54))
