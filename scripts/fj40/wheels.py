"""Road wheels of the FJ40: 7.10-15 cross-ply lug tyre on the 15 x 5.5 pressed-steel wheel with
the clip-on chrome hub cap (front caps have an open centre for the free-wheel hub, rear and spare
caps are closed), six studs on 139.7 mm PCD.

Proportions measured on photos 570407 (front) and 570408 (rear) of a 1978 US car, rim lip = r 0.210:
disc edge r 0.160 with FOUR windows between disc and rim, cap r 0.125, six windows in the cap at
r 0.093..0.115, 39 degrees wide; six cap clips after parts diagram 4103 (MC3462D).

Local frame of a wheel: axis = +Z pointing OUTBOARD, z = 0 in the tyre's centre plane.
The mounting face (inner face of the disc) is at z = OFFSET = Y_HUB_FACE - Y_WHEEL.
Clear space left for axles.py: centre bore r = HUB_BORE_R on every wheel; inside the rim the
barrel is r >= 0.187 except the drop well (r 0.172 for z 0.000..0.045); under a front cap the hub
may be r <= 0.058 out to any length, under a rear cap r <= 0.054 out to z = 0.098.
"""
import math
import bpy
import bmesh
from mathutils import Vector, Matrix

from carkit import lib, mats
from carkit.lib import Asm
from . import spec as S

# the photos show a darker, bluish grey than paint_wheel of spec.py
mats.PALETTE.setdefault("wheel_grey", dict(color=(0.150, 0.176, 0.176), roughness=0.42, coat=0.6,
                                           coat_rough=0.14, wave=0.0002, edge=0.0012))
WG = "wheel_grey"

OFFSET = S.Y_HUB_FACE - S.Y_WHEEL          # 0.040: disc well outboard of the centre plane
SEAT = OFFSET + 0.005                      # outer face of the mounting pad (nut seats)
N_STUD = 6
TREAD_DEPTH = 0.0095
R_WIDE = 0.285                             # radius of the widest point of the carcass

# (radius, axial offset; + = outboard) -- outer half of the carcass, bead -> crown.
# Cross-ply: tall upright sidewall, square shoulder, nearly flat crown.
HALF = [(0.1925, 0.0560), (0.1945, 0.0655), (0.2040, 0.0680), (0.2112, 0.0718), (0.2140, 0.0785),
        (0.2210, 0.0855), (0.2350, 0.0925), (0.2600, 0.0982), (R_WIDE, S.TYRE_W / 2),
        (0.3080, 0.0990), (0.3280, 0.0955), (0.3430, 0.0895), (0.3525, 0.0800), (0.3578, 0.0680),
        (0.3598, 0.0480), (0.3604, 0.0240), (S.TYRE_R - TREAD_DEPTH, 0.0)]
TYRE_PROF = [(r, -h) for r, h in HALF] + [(r, h) for r, h in reversed(HALF[:-1])]

RIM_PROF = [   # 15 x 5.5: tyre side from the outboard lip to the inboard lip, then the hub side back
    (0.2085, 0.0800), (0.2100, 0.0765), (0.2100, 0.0730), (0.2060, 0.0705), (0.1935, 0.0690),
    (S.RIM_R, 0.0520), (0.1860, 0.0470), (0.1760, 0.0400), (0.1750, -0.0100), (0.1850, -0.0330),
    (S.RIM_R, -0.0420), (0.1935, -0.0690), (0.2060, -0.0705), (0.2100, -0.0730), (0.2100, -0.0765),
    (0.2085, -0.0800),
    (0.2050, -0.0790), (0.2066, -0.0760), (0.2066, -0.0745), (0.2040, -0.0735), (0.1900, -0.0720),
    (0.1872, -0.0430), (0.1815, -0.0345), (0.1716, -0.0110), (0.1726, 0.0410), (0.1830, 0.0490),
    (0.1872, 0.0535), (0.1900, 0.0720), (0.2040, 0.0735), (0.2066, 0.0745), (0.2066, 0.0760),
    (0.2050, 0.0790),
]
DISC_PROF = [  # plain pressed disc: outer face from the rim to the bore, then the inner face back
    (0.1722, 0.0120), (0.1722, 0.0340), (0.1680, 0.0385), (0.1620, 0.0400), (0.1500, 0.0430),
    (0.1380, 0.0520), (0.1280, 0.0560), (0.1180, 0.0560), (0.1060, 0.0480), (0.0980, SEAT),
    (S.HUB_BORE_R, SEAT), (S.HUB_BORE_R, OFFSET), (0.0970, OFFSET), (0.1050, 0.0430),
    (0.1170, 0.0512), (0.1280, 0.0512), (0.1370, 0.0475), (0.1490, 0.0385), (0.1610, 0.0355),
    (0.1665, 0.0345), (0.1680, 0.0310), (0.1680, 0.0120),
]
CAP_T = 0.0011
CAP_SKIRT = [(0.1232, 0.0572), (0.1250, 0.0590), (0.1246, 0.0612), (0.1222, 0.0632), (0.1188, 0.0632), (0.1166, 0.0642),
             (0.1050, 0.0728), (0.0920, 0.0812), (0.0780, 0.0880), (0.0705, 0.0904)]      # rolled rim, then a cone
CAP_F = CAP_SKIRT + [(0.0680, 0.0925), (0.0650, 0.0934), (0.0615, 0.0928), (0.0592, 0.0905), (0.0584, 0.0870)]
CAP_R = CAP_SKIRT + [(0.0680, 0.0930), (0.0668, 0.0975), (0.0648, 0.1012), (0.0615, 0.1026), (0.0575, 0.1020), (0.0545, 0.1010),
                     (0.0530, 0.1016), (0.0300, 0.1058), (0.0040, 0.1104), (0.0, 0.1106)]


def _sheet(path, t):
    """Closed profile of a pressing: the outer skin and the same line pushed in by t."""
    inner = []
    for i, (r, h) in enumerate(path):
        a, b = path[max(i - 1, 0)], path[min(i + 1, len(path) - 1)]
        dr, dh = b[0] - a[0], b[1] - a[1]
        q = math.hypot(dr, dh)
        nr, nh = dh / q, -dr / q                                  # path runs rim -> centre: outside is up / out
        if i == len(path) - 1 and r == 0.0:
            nr, nh = 0.0, 1.0
        inner.append((max(r - nr * t, 0.0), h - nh * t))
    return path + inner[::-1]


CAP_FRONT, CAP_REAR = _sheet(CAP_F, CAP_T), _sheet(CAP_R, CAP_T)
CAP_WIN = (0.0930, 0.1150, 19.5)           # six windows in the cone of the cap: radii, half angle
DISC_WIN = (0.1585, 0.1712, 17.5)          # four windows between the disc and the rim
TEXT_TOP = "ROKKO  TRAIL LUG"
TEXT_BOTTOM = "7.10-15 LT   6 PLY RATING   NYLON   TUBE TYPE"


def carcass_r(h):
    """Carcass radius at axial offset h (outer skin, crown side of the widest point)."""
    h = abs(h)
    pts = [(hh, r) for r, hh in reversed(HALF) if r >= R_WIDE]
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


def _tyre_mat():
    """Rubber with dust gathered in the recesses (ambient-occlusion driven)."""
    m = bpy.data.materials.get("tyre_rubber")
    if m is not None:
        mats._cache["tyre_rubber"] = m
        return
    m = bpy.data.materials.new("tyre_rubber")
    try:
        m.use_nodes = True
    except Exception:
        pass
    nt = m.node_tree
    b = next(n for n in nt.nodes if n.type == "BSDF_PRINCIPLED")
    N, L = nt.nodes.new, nt.links.new
    ao = N("ShaderNodeAmbientOcclusion")
    ao.samples = 6
    ao.inputs["Distance"].default_value = 0.02
    inv = N("ShaderNodeMath")
    inv.operation = "SUBTRACT"
    inv.inputs[0].default_value = 1.0
    pw = N("ShaderNodeMath")
    pw.operation = "POWER"
    pw.inputs[1].default_value = 0.8
    tc = N("ShaderNodeTexCoord")
    nz = N("ShaderNodeTexNoise")
    nz.inputs["Scale"].default_value = 55.0
    nz.inputs["Detail"].default_value = 6.0
    nz.inputs["Roughness"].default_value = 0.65
    mul = N("ShaderNodeMath")
    mul.operation = "MULTIPLY"
    add = N("ShaderNodeMath")
    add.operation = "ADD"
    add.use_clamp = True
    sc = N("ShaderNodeMath")
    sc.operation = "MULTIPLY"
    sc.inputs[1].default_value = 0.22
    L(ao.outputs["AO"], inv.inputs[1])
    L(inv.outputs[0], pw.inputs[0])
    L(tc.outputs["Object"], nz.inputs["Vector"])
    L(pw.outputs[0], mul.inputs[0])
    L(nz.outputs["Fac"], mul.inputs[1])
    L(nz.outputs["Fac"], sc.inputs[0])
    L(mul.outputs[0], add.inputs[0])
    L(sc.outputs[0], add.inputs[1])
    mix = N("ShaderNodeMixRGB")
    mix.inputs["Color1"].default_value = (0.0095, 0.0095, 0.0105, 1)
    mix.inputs["Color2"].default_value = (0.085, 0.074, 0.062, 1)
    rr = N("ShaderNodeMapRange")
    rr.inputs["To Min"].default_value = 0.42
    rr.inputs["To Max"].default_value = 0.85
    fine = N("ShaderNodeTexNoise")
    fine.inputs["Scale"].default_value = 900.0
    bp = N("ShaderNodeBump")
    bp.inputs["Strength"].default_value = 0.12
    bp.inputs["Distance"].default_value = 0.001
    L(add.outputs[0], mix.inputs["Fac"])
    L(mix.outputs["Color"], b.inputs["Base Color"])
    L(add.outputs[0], rr.inputs["Value"])
    L(rr.outputs["Result"], b.inputs["Roughness"])
    L(tc.outputs["Object"], fine.inputs["Vector"])
    L(fine.outputs["Fac"], bp.inputs["Height"])
    L(bp.outputs["Normal"], b.inputs["Normal"])
    m.diffuse_color = (0.02, 0.02, 0.02, 1)
    mats._cache["tyre_rubber"] = m


def _tread(bm, M):
    """Period rib-lug pattern: three zigzag ribs round the crown, a row of square lugs on each
    shoulder (the two rows half a pitch out of step), every lug wrapping over the shoulder."""
    N = 36
    R = S.TYRE_R
    P = 2 * math.pi * R / N

    def depth_at(h):
        t = min(max((abs(h) - 0.074) / 0.020, 0.0), 1.0)       # the lug fades into the sidewall
        return TREAD_DEPTH * (1.0 - 0.72 * t * t * (3 - 2 * t))

    def section(s, h, ns, nh, w):
        """Four verts across a bar at tread-plane point (s along the circumference, h across):
        two on the carcass, two on the worn face. (ns, nh) = unit normal of the bar's path."""
        ring = []
        for k, top in ((-0.5, False), (0.5, False), (0.43, True), (-0.43, True)):
            sv, hv = s + ns * w * k, h + nh * w * k
            rc = carcass_r(hv)
            r = rc + depth_at(hv) if top else rc - 0.002
            a = -math.pi / 2 + sv / R
            ring.append(bm.verts.new(M @ Vector((r * math.cos(a), r * math.sin(a), hv))))
        return ring

    def skin(rings, closed):
        pairs = list(zip(rings[:-1], rings[1:])) + ([(rings[-1], rings[0])] if closed else [])
        for A, B in pairs:
            for j in (1, 2, 3):
                bm.faces.new((A[j], A[(j + 1) % 4], B[(j + 1) % 4], B[j]))
        if not closed:
            bm.faces.new(rings[0])
            bm.faces.new(rings[-1])

    # ribs: closed zigzag bands
    SUB = 6                                   # samples per pitch; the corners fall on samples
    amp = 0.0042
    for hc, w in ((0.0, 0.018), (0.0262, 0.0165), (-0.0262, 0.0165)):
        rings = []
        for i in range(N * SUB):
            ph = (i % SUB) / SUB
            z = amp * (1 - 4 * ph) if ph < 0.5 else amp * (4 * ph - 3)
            # normal of the path: averaged at the corners so the band keeps its width
            slope = 0.0 if i % (SUB // 2) == 0 else (-4 * amp / P if ph < 0.5 else 4 * amp / P)
            ln = math.hypot(1.0, slope)
            rings.append(section(i * P / SUB, hc + z, -slope / ln, 1.0 / ln, w))
        skin(rings, True)
    # shoulder lugs
    for k in range(N):
        for sgn in (1, -1):
            s0 = (k + (0.0 if sgn > 0 else 0.5)) * P
            rings = [section(s0, sgn * (0.0415 + 0.0520 * i / 9), 1.0, 0.0, 0.037 + 0.004 * i / 9)
                     for i in range(10)]
            skin(rings, False)


_TEXT_CACHE = {}


def _text_mesh(body, size):
    """Flat 3D text as (verts, faces) in its own XY plane, centred in X."""
    key = (body, size)
    if key in _TEXT_CACHE:
        return _TEXT_CACHE[key]
    cu = bpy.data.curves.new("wheel_text", "FONT")
    cu.body = body
    cu.size = size
    cu.extrude = 0.5      # unit depth, scaled when wrapped
    cu.align_x = "CENTER"
    cu.resolution_u = 3
    ob = bpy.data.objects.new("wheel_text", cu)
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


def _lettering(bm, M, body, size, r_base, phi0, raise_=0.0018):
    """Raised lettering wrapped round the sidewall."""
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


def _frame(c, axis):
    """Wheel frame: local Z = the axis (outboard), local Y as near to world up as a turn by whole
    stud pitches allows, so the lettering stands upright and, on the road wheels, local -Y is the
    point that touches the floor. Turning by whole pitches keeps the six studs where the plain
    lib._axis_matrix(c, axis) frame has them: at 0, 60, 120 ... degrees from its local X
    (road wheels: one stud straight to the rear; spare: one stud straight down)."""
    M = lib._axis_matrix(c, axis)
    u, v = M.to_3x3() @ Vector((1, 0, 0)), M.to_3x3() @ Vector((0, 1, 0))
    pitch = 2 * math.pi / N_STUD
    return M @ Matrix.Rotation(math.floor(math.atan2(-u.z, v.z) / pitch + 0.5 + 1e-6) * pitch, 4, "Z")


def _tyre(key, c, axis, M, asm):
    body = lib.lathe(key + "_carcass", TYRE_PROF, origin=c, axis=axis, seg=128, closed=True,
                     mat="tyre_rubber", smooth=60)
    bm = bmesh.new()
    _tread(bm, M)
    tread = lib.obj_from_bm(key + "_tread", bm, mat="tyre_rubber", smooth=35)
    # sidewall dressing: rim-protector bead, fine concentric ribs and raised lettering
    extras = []
    for sgn in (1, -1):
        for r0, r1, up in ((0.2190, 0.2228, 0.0016), (0.2480, 0.2492, 0.0008), (0.2960, 0.2972, 0.0008),
                           (0.3180, 0.3210, 0.0012)):
            prof = [(r0, sgn * (sidewall_h(r0) - 0.001)), (r0, sgn * (sidewall_h(r0) + up)),
                    (r1, sgn * (sidewall_h(r1) + up)), (r1, sgn * (sidewall_h(r1) - 0.001))]
            extras.append(lib.lathe("rib", prof, origin=c, axis=axis, seg=128, closed=True,
                                    mat="tyre_rubber", smooth=60))
    bm = bmesh.new()
    _lettering(bm, M, TEXT_TOP, 0.027, 0.2590, math.pi / 2)
    _lettering(bm, M, TEXT_BOTTOM, 0.0135, 0.2650, -math.pi / 2)
    extras.append(lib.obj_from_bm(key + "_letters", bm, mat="tyre_rubber", smooth=30))
    return lib.join(key + "_tyre", [body, tread] + extras, asm=asm)


def _rim(key, c, axis, M, asm):
    barrel = lib.lathe(key + "_barrel", RIM_PROF, origin=c, axis=axis, seg=96, closed=True,
                       mat=WG, smooth=50)
    disc = lib.lathe(key + "_disc", DISC_PROF, origin=c, axis=axis, seg=96, closed=True,
                     mat=WG, smooth=50)
    cutters = []
    for k in range(N_STUD):
        a = 2 * math.pi * k / N_STUD
        p = Vector((S.STUD_PCD_R * math.cos(a), S.STUD_PCD_R * math.sin(a), 0))
        cutters.append(lib.cyl("cut", M @ (p + Vector((0, 0, OFFSET - 0.02))),
                               M @ (p + Vector((0, 0, SEAT + 0.02))), 0.0078, seg=16))
    weld = lib.lathe(key + "_weld", [(0.1724, 0.0330), (0.1724, 0.0385), (0.1672, 0.0372)], origin=c,
                     axis=axis, seg=96, closed=True, mat=WG, smooth=60)
    win = []
    for tool in range(2):
        for k in range(4):                              # windows: the disc's edge is notched, light comes through
            a0, hw = k * math.pi / 2, math.radians(DISC_WIN[2])
            arc = [a0 - hw + 2 * hw * j / 12 for j in range(13)]
            pts = [(0.1735 * math.cos(t), 0.1735 * math.sin(t)) for t in arc]
            lo = [(DISC_WIN[0] + 0.011 * max(0.0, abs(t - a0) / hw - 0.75) / 0.25, t) for t in reversed(arc)]
            pts += [(q * math.cos(t), q * math.sin(t)) for q, t in lo]
            w = lib.prism("cut", pts, "XY", -0.01, 0.09, bevel=0.0)
            w.data.transform(M)
            win.append(w)
    lib.boolean_cut(disc, cutters + win[:4], solver="MANIFOLD")   # the exact solver turns this thin dish inside out
    lib.boolean_cut(weld, win[4:], solver="MANIFOLD")
    parts = [barrel, disc, weld]
    # six L-shaped spring clips riveted to the disc: the hub cap snaps over them
    for k in range(N_STUD):
        cm = M @ Matrix.Rotation(math.pi / 6 + k * math.pi / 3, 4, "Z")
        clip = lib.prism("clip", [(0.1118, 0.0505), (0.1118, 0.0578), (0.1160, 0.0606), (0.1192, 0.0600),
                                  (0.1184, 0.0588), (0.1162, 0.0592), (0.1136, 0.0570), (0.1136, 0.0505)],
                         "XZ", -0.008, 0.008, mat="steel", bevel=0.0)
        clip.data.transform(cm)
        parts.append(clip)
    rim = lib.join(key + "_rim", parts, asm=asm)
    m = rim.modifiers.new("Bevel", "BEVEL")
    m.width = 0.0012
    m.segments = 2
    m.limit_method = "ANGLE"
    m.angle_limit = math.radians(50)
    return rim


def _hub_cap(key, c, axis, M, asm, closed):
    """Chrome cap with six windows round its edge; the rear one closes over the hub with a shallow
    cone, the front one is open for the free-wheel hub."""
    cap = lib.lathe(key + "_hub_cap", CAP_REAR if closed else CAP_FRONT, origin=c, axis=axis,
                    seg=96, closed=True, mat="chrome", smooth=50)
    r0, r1, half = CAP_WIN
    cut = []
    for k in range(N_STUD):
        a0 = math.radians(30 + 360.0 * k / N_STUD)
        ang = [a0 + math.radians(half) * (j / 4 - 1) for j in range(9)]
        ring = [(r0 * math.cos(t), r0 * math.sin(t)) for t in ang] + [(r1 * math.cos(t), r1 * math.sin(t)) for t in reversed(ang)]
        w = lib.prism("cut", ring, "XY", 0.060, 0.092, bevel=0.0)
        w.data.transform(M)
        cut.append(w)
    lib.boolean_cut(cap, cut, solver="MANIFOLD")
    asm.add(cap)
    # the windows show black: a painted ring under the cap
    lib.lathe(key + "_cap_ring", [(0.0905, 0.0772), (0.1120, 0.0636), (0.1120, 0.0626), (0.0905, 0.0762)], origin=c, axis=axis,
              seg=64, closed=True, mat="plastic_black", asm=asm, smooth=60)
    return cap


def wheel(key, label, centre, axis, kind):
    """One complete wheel. axis points OUTBOARD (the visible face of the rim).
    kind: 'front' (open hub cap), 'rear' (closed hub cap) or 'spare' (closed cap, three nuts)."""
    _tyre_mat()
    info = {"Tyre": "7.10-15 cross-ply", "Wheel": "Pressed steel, 15 × 5.5 in"}
    if kind != "spare":
        info["Fixing"] = "6 nuts, PCD 139.7 mm"
    a = Asm(key, label, "wheels", info=info, out=axis)
    c = Vector(centre)
    ax = Vector(axis).normalized()
    M = _frame(c, axis)
    _rim(key, c, axis, M, a)

    hc = Asm(key + "_cap", "Hub cap", "wheels", parent=a, out=axis, info={
        "Type": "Clip-on, open centre for the free-wheel hub" if kind == "front" else "Clip-on, closed",
    })
    _hub_cap(key, c, axis, M, hc, closed=(kind != "front"))

    # wheel nuts: hexagon with a chamfered crown on a conical seat
    studs = range(N_STUD) if kind != "spare" else (0, 2, 4)
    nt = Asm(key + "_nuts", "Wheel nuts", "wheels", parent=a, out=axis, info={
        "Quantity": str(len(studs)),
    })
    nuts = []
    for k in studs:
        ang = 2 * math.pi * k / N_STUD
        p = M @ Vector((S.STUD_PCD_R * math.cos(ang), S.STUD_PCD_R * math.sin(ang), SEAT - 0.0005))
        nuts.append(lib.cone("n", p, p + ax * 0.005, 0.0085, 0.0118, seg=18, mat="zinc"))
        nuts.append(lib.lathe("n", [(0.0122, 0.005), (0.0122, 0.0170), (0.0100, 0.0195), (0.0062, 0.0195),
                                    (0.0062, 0.005)], origin=p, axis=ax, seg=6, closed=True,
                              mat="zinc", smooth=None))
    nn = lib.join(key + "_nuts", nuts, asm=nt)
    nn.data.shade_flat()

    ty = Asm(key + "_tyre", "Tyre", "wheels", parent=a, out=axis, info={
        "Size": "7.10-15",
        "Construction": "Cross-ply, tube type",
    })
    _tyre(key, c, axis, M, ty)

    # inner-tube valve through the rim, and a balance weight on the outboard flange
    lib.tube(key + "_valve", [M @ Vector((0.1800, 0, 0.0440)), M @ Vector((0.1750, 0, 0.0570)),
                              M @ Vector((0.1700, 0, 0.0690))], [0.0046, 0.0040, 0.0034], seg=10,
             mat="rubber", asm=a)
    lib.cyl(key + "_valve_cap", M @ Vector((0.1700, 0, 0.0690)), M @ Vector((0.1668, 0, 0.0768)), 0.0040,
            seg=10, mat="plastic_black", asm=a)
    wm = M @ Matrix.Rotation(2.3, 4, "Z")
    lib.box(key + "_weight", -0.0032, 0.0032, -0.020, 0.020, -0.003, 0.003, mat="zinc", asm=a,
            bevel=0.0012).data.transform(wm @ Matrix.Translation((0.2075, 0, 0.0805)))
    return a


def build():
    y, z = S.Y_WHEEL, S.Z_AXLE
    wheel("wheel_FL", "Road wheel, front left", (S.X_FRONT_AXLE, -y, z), (0, -1, 0), "front")
    wheel("wheel_FR", "Road wheel, front right", (S.X_FRONT_AXLE, y, z), (0, 1, 0), "front")
    wheel("wheel_RL", "Road wheel, rear left", (S.X_REAR_AXLE, -y, z), (0, -1, 0), "rear")
    wheel("wheel_RR", "Road wheel, rear right", (S.X_REAR_AXLE, y, z), (0, 1, 0), "rear")
    wheel("wheel_spare", "Spare wheel", S.SPARE_CENTER, (1, 0, 0), "spare")
