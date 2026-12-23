"""Empty covered car park around the car: sealed concrete floor, columns, beams,
rows of fluorescent tubes. Import and call build(scene) inside a .blend that already
holds the Defender (car stands at X -0.65..3.3, Y +-0.9)."""
import bpy
import math
from mathutils import Vector

CX, CY = 1.30, 0.0          # centre of the car
H = 4.40                    # ceiling height
COL_DX, COL_DY = 26.0, 21.0  # column grid: a wide clear bay, the camera orbits inside it
TUBE_DY = 3.9               # spacing of the light rows
X0, X1, Y0, Y1 = -24.0, 27.0, -21.5, 21.5


def _mat(name, color=(0.5, 0.5, 0.5), rough=0.5, metal=0.0, emission=None, strength=0.0):
    m = bpy.data.materials.new(name)
    try:
        m.use_nodes = True
    except Exception:
        pass
    b = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    b.inputs["Base Color"].default_value = (*color, 1)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    if emission:
        b.inputs["Emission Color"].default_value = (*emission, 1)
        b.inputs["Emission Strength"].default_value = strength
    return m


def _concrete(name, base=(0.17, 0.17, 0.168), dark=(0.085, 0.085, 0.084), r0=0.07, r1=0.34,
              scale=0.35, bump=0.06, mix=0.35, ramp=(0.32, 0.72), spec=None, top=None):
    """Sealed concrete: blotchy colour, roughness that breaks up the reflections."""
    m = _mat(name)
    nt = m.node_tree
    b = next(n for n in nt.nodes if n.type == "BSDF_PRINCIPLED")
    if spec is not None:
        b.inputs["Specular IOR Level"].default_value = spec
    tc = nt.nodes.new("ShaderNodeTexCoord")
    big = nt.nodes.new("ShaderNodeTexNoise")
    big.inputs["Scale"].default_value = scale
    big.inputs["Detail"].default_value = 8.0
    big.inputs["Roughness"].default_value = 0.62
    fine = nt.nodes.new("ShaderNodeTexNoise")
    fine.inputs["Scale"].default_value = scale * 60
    fine.inputs["Detail"].default_value = 6.0
    ramp_at = ramp
    ramp = nt.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = ramp_at[0]
    ramp.color_ramp.elements[0].color = (*dark, 1)
    ramp.color_ramp.elements[1].position = ramp_at[1]
    ramp.color_ramp.elements[1].color = (*base, 1)
    mix_fac = mix
    mix = nt.nodes.new("ShaderNodeMixRGB")
    mix.blend_type = "MULTIPLY"
    mix.inputs["Fac"].default_value = mix_fac
    rr = nt.nodes.new("ShaderNodeMapRange")
    rr.inputs["From Min"].default_value = 0.30
    rr.inputs["From Max"].default_value = 0.75
    rr.inputs["To Min"].default_value = r0
    rr.inputs["To Max"].default_value = r1
    bp = nt.nodes.new("ShaderNodeBump")
    bp.inputs["Strength"].default_value = bump
    bp.inputs["Distance"].default_value = 0.004
    L = nt.links.new
    L(tc.outputs["Object"], big.inputs["Vector"])
    L(tc.outputs["Object"], fine.inputs["Vector"])
    L(big.outputs["Fac"], ramp.inputs["Fac"])
    L(ramp.outputs["Color"], mix.inputs["Color1"])
    L(fine.outputs["Color"], mix.inputs["Color2"])
    last = mix.outputs["Color"]
    if top is not None:
        # lighter where it is looked at straight down: black parts must show in the shot from above
        lw = nt.nodes.new("ShaderNodeLayerWeight")
        lw.inputs["Blend"].default_value = 0.5            # Facing = 1 - cos(view angle)
        tr = nt.nodes.new("ShaderNodeMapRange")
        tr.interpolation_type = "SMOOTHSTEP"
        tr.inputs["From Min"].default_value = 0.25
        tr.inputs["From Max"].default_value = 0.10
        tm = nt.nodes.new("ShaderNodeMixRGB")
        tm.inputs["Color2"].default_value = (*top, 1)
        L(lw.outputs["Facing"], tr.inputs["Value"])
        L(tr.outputs["Result"], tm.inputs["Fac"])
        L(last, tm.inputs["Color1"])
        last = tm.outputs["Color"]
    L(last, b.inputs["Base Color"])
    L(big.outputs["Fac"], rr.inputs["Value"])
    L(rr.outputs["Result"], b.inputs["Roughness"])
    L(fine.outputs["Fac"], bp.inputs["Height"])
    L(bp.outputs["Normal"], b.inputs["Normal"])
    return m


def _box(col, name, x0, x1, y0, y1, z0, z1, mat):
    v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
         (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    f = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    me = bpy.data.meshes.new(name)
    me.from_pydata(v, [], f)
    me.materials.append(mat)
    ob = bpy.data.objects.new(name, me)
    col.objects.link(ob)
    return ob


def _text(col, name, body, loc, rot, size, mat, extrude=0.002):
    cu = bpy.data.curves.new(name, "FONT")
    cu.body = body
    cu.size = size
    cu.extrude = extrude
    cu.align_x = "CENTER"
    cu.align_y = "CENTER"
    ob = bpy.data.objects.new(name, cu)
    ob.location = loc
    ob.rotation_euler = rot
    cu.materials.append(mat)
    col.objects.link(ob)
    return ob


def glass_of(scene):
    return [o for o in scene.objects if o.type == "MESH" and any(
        m.material and m.material.name.startswith("glass") for m in o.material_slots)]


def no_glare(scene, light):
    """The light does not show in the glass (the lamp that lights a part on show was a white disc
    in the windscreen)."""
    ex = bpy.data.collections.new(light.name + "_skip")
    for o in glass_of(scene):
        ex.objects.link(o)
    for co in ex.collection_objects:
        co.light_linking.link_state = "EXCLUDE"
    light.light_linking.receiver_collection = ex


def build(scene, light_scale=1.0, floor=None, ceil=1.0, line=(0.78, 0.55), near_w=270.0, strips=None):
    """The hall. The defaults are the look every published video was made with; a car can ask for
    another in its episode.py (SCENE): floor = _concrete() settings for the floor, ceil = how
    light the ceiling and beams are against the default, line = (paint, roughness) of the bay
    lines, near_w = watts of each tube near the car, strips = dict(w, size, dy, z, dx) for two
    long soft panels beside the car that only its paint sees: the run of light along the sides
    that tells glossy metal from plastic."""
    col = bpy.data.collections.new("Garage")
    scene.collection.children.link(col)
    m_floor = _concrete("g_floor", **(floor or {}))
    m_wall = _concrete("g_wall", base=(0.21, 0.21, 0.205), dark=(0.14, 0.14, 0.137), r0=0.55, r1=0.8,
                       scale=0.8, bump=0.25)
    m_ceil = _concrete("g_ceiling", base=tuple(v * ceil for v in (0.20, 0.20, 0.197)),
                       dark=tuple(v * ceil for v in (0.14, 0.14, 0.137)), r0=0.7, r1=0.9,
                       scale=1.2, bump=0.3)
    m_line = _mat("g_line", tuple(v * line[0] / 0.78 for v in (0.78, 0.78, 0.74)), line[1])
    m_yellow = _mat("g_yellow", (0.80, 0.52, 0.03), 0.5)
    m_band = _mat("g_band", (0.045, 0.075, 0.095), 0.45)
    m_fix = _mat("g_fixture", (0.55, 0.56, 0.57), 0.4, 0.8)
    m_tube = _mat("g_tube", (1, 1, 1), 0.3, emission=(1.0, 0.97, 0.92), strength=26.0 * light_scale)
    m_pipe = _mat("g_pipe", (0.42, 0.05, 0.04), 0.4)
    m_duct = _mat("g_duct", (0.62, 0.63, 0.64), 0.35, 1.0)
    m_sign = _mat("g_sign", (0.02, 0.3, 0.1), 0.4, emission=(0.05, 1.0, 0.35), strength=6.0)

    _box(col, "floor", X0, X1, Y0, Y1, -0.3, 0.0, m_floor)
    _box(col, "ceiling", X0, X1, Y0, Y1, H, H + 0.3, m_ceil)
    for nm, a in (("wall_w", (X0 - 0.3, X0, Y0, Y1)), ("wall_e", (X1, X1 + 0.3, Y0, Y1)),
                  ("wall_s", (X0, X1, Y0 - 0.3, Y0)), ("wall_n", (X0, X1, Y1, Y1 + 0.3))):
        _box(col, nm, a[0], a[1], a[2], a[3], 0, H, m_wall)
    # painted dado band on the walls
    e = 0.004
    for nm, a in (("band_w", (X0, X0 + e, Y0, Y1)), ("band_e", (X1 - e, X1, Y0, Y1)),
                  ("band_s", (X0, X1, Y0, Y0 + e)), ("band_n", (X0, X1, Y1 - e, Y1))):
        _box(col, nm, a[0], a[1], a[2], a[3], 0.0, 1.15, m_band)
        _box(col, nm + "_y", a[0] - (e if "w" in nm else 0) * 0, a[1], a[2], a[3], 1.15, 1.27, m_yellow)

    # columns and beams
    xs = [CX + COL_DX * (k + 0.5) for k in range(-2, 2)]
    ys = [CY + COL_DY * (k + 0.5) for k in range(-1, 1)]
    for i, x in enumerate(xs):
        _box(col, f"beam_x{i}", x - 0.22, x + 0.22, Y0, Y1, H - 0.45, H, m_ceil)
        for j, y in enumerate(ys):
            _box(col, f"col_{i}_{j}", x - 0.27, x + 0.27, y - 0.27, y + 0.27, 0, H - 0.45, m_wall)
            _box(col, f"colband_{i}_{j}", x - 0.274, x + 0.274, y - 0.274, y + 0.274, 0, 1.15, m_band)
            _box(col, f"colstripe_{i}_{j}", x - 0.276, x + 0.276, y - 0.276, y + 0.276, 1.15, 1.27, m_yellow)
    for j, y in enumerate(ys):
        _box(col, f"beam_y{j}", X0, X1, y - 0.18, y + 0.18, H - 0.30, H, m_ceil)

    # bay markings: the car stands in one bay of a row, nose to the aisle
    bay_w = 2.75
    xa, xb = -1.35, 4.05
    for k in range(-7, 8):
        y = CY + (k + 0.5) * bay_w
        if Y0 + 1 < y < Y1 - 1:
            _box(col, f"bay_line_{k}", xa, xb, y - 0.06, y + 0.06, 0.0, 0.0015, m_line)
            _box(col, f"bay_line_b_{k}", xb + 0.12, xb + 0.12 + (xb - xa), y - 0.06, y + 0.06, 0.0, 0.0015, m_line)
    _box(col, "bay_back_line", xb, xb + 0.12, Y0 + 1, Y1 - 1, 0.0, 0.0015, m_line)
    _box(col, "aisle_line", xa - 6.2, xa - 6.08, Y0 + 1, Y1 - 1, 0.0, 0.0015, m_yellow)
    for k in range(-7, 8):          # the row across the aisle
        y = CY + (k + 0.5) * bay_w
        if Y0 + 1 < y < Y1 - 1:
            _box(col, f"bay_line_c_{k}", xa - 6.2 - 5.4, xa - 6.2, y - 0.06, y + 0.06, 0.0, 0.0015, m_line)

    # services under the ceiling
    for k, y in enumerate((CY - 5.6, CY + 5.6)):
        me = bpy.data.meshes.new("pipe")
        ob = _cyl(col, f"sprinkler_{k}", (X0, y, H - 0.62), (X1, y, H - 0.62), 0.045, m_pipe)
    _box(col, "duct", X0, X1, CY + 9.3, CY + 10.2, H - 0.95, H - 0.50, m_duct)

    # light fixtures: rows of tubes running along X
    rows = [CY + TUBE_DY * (k + 0.5) for k in range(-5, 5)]
    n = 0
    for y in rows:
        x = X0 + 2.0
        while x < X1 - 1.5:
            d = math.hypot(x + 0.75 - CX, y - CY)
            _box(col, f"fix_{n}", x - 0.04, x + 1.54, y - 0.09, y + 0.09, H - 0.52, H - 0.47, m_fix)
            _box(col, f"tube_{n}", x, x + 1.5, y - 0.055, y + 0.055, H - 0.545, H - 0.52, m_tube)
            ld = bpy.data.lights.new(f"L_{n}", "AREA")
            ld.shape = "RECTANGLE"
            ld.size, ld.size_y = 1.5, 0.12
            # the hall falls off into gloom away from the car
            ld.energy = (near_w if d < 4.5 else 70.0 if d < 9.5 else 14.0 if d < 16 else 6.0) * light_scale
            ld.color = (1.0, 0.95, 0.87) if d < 4.5 else (0.90, 0.97, 1.0)
            lo = bpy.data.objects.new(f"L_{n}", ld)
            lo.location = (x + 0.75, y, H - 0.56)
            lo.visible_camera = False
            col.objects.link(lo)
            n += 1
            x += 3.0
    if strips:
        for side in (-1, 1):
            ld = bpy.data.lights.new(f"strip_{side}", "AREA")
            ld.shape = "RECTANGLE"
            ld.size, ld.size_y = strips.get("size", (6.0, 0.5))
            ld.energy = strips.get("w", 300.0) * light_scale
            ld.color = (1.0, 0.97, 0.93)
            lo = bpy.data.objects.new(f"strip_{side}", ld)
            lo.location = (CX + strips.get("dx", 0.0), CY + side * strips.get("dy", 4.5), strips.get("z", 1.5))
            lo.rotation_euler = (math.radians(-90 * side), 0, 0)    # faces the car
            lo.visible_camera = False
            lo.visible_diffuse = False                        # a gleam in the paint only: they must not light the parts on show
            col.objects.link(lo)
            # the floor neither takes their light nor mirrors them: it showed two white smears
            ex = bpy.data.collections.get("strips_skip") or bpy.data.collections.new("strips_skip")
            for o in col.objects:
                if (o.name == "floor" or o.name.startswith("bay_")) and o.name not in ex.objects:
                    ex.objects.link(o)
            # nor does the glass: a pane flying past turned into a white board
            for o in glass_of(scene):
                if o.name not in ex.objects:
                    ex.objects.link(o)
            for co in ex.collection_objects:
                co.light_linking.link_state = "EXCLUDE"
            lo.light_linking.receiver_collection = ex
    # signs
    _text(col, "sign_exit", "EXIT  →", (X0 + 0.02, CY - 6.0, 2.35), (math.radians(90), 0, math.radians(90)),
          0.32, m_sign)
    _text(col, "level", "P2", (X1 - 0.02, CY + 2.0, 1.95), (math.radians(90), 0, math.radians(-90)), 1.1, m_yellow)
    _text(col, "bay_no", "17", (xb - 0.55, CY, 0.002), (0, 0, math.radians(90)), 0.42, m_line, 0.0005)

    w = bpy.data.worlds.new("GarageWorld")
    try:
        w.use_nodes = True
    except Exception:
        pass
    bg = next(nd for nd in w.node_tree.nodes if nd.type == "BACKGROUND")
    bg.inputs["Color"].default_value = (0.02, 0.022, 0.025, 1)
    bg.inputs["Strength"].default_value = 0.3
    scene.world = w
    return col


def axle_stand(col, name, h):
    """A workshop axle stand standing on the floor at the origin: pyramid base, and a post
    with a saddle whose top is at height h when fully up. Returns (base, post); the post is
    a child of the base and is lowered by moving it down in z."""
    import bmesh
    from mathutils import Matrix
    red = bpy.data.materials.get("g_stand") or _mat("g_stand", (0.36, 0.02, 0.015), 0.38)
    zinc = bpy.data.materials.get("g_stand_post") or _mat("g_stand_post", (0.62, 0.63, 0.64), 0.32, 1.0)
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, segments=4, radius1=0.165, radius2=0.048, depth=0.215,
                          matrix=Matrix.Translation((0, 0, 0.1075)) @ Matrix.Rotation(0.785398, 4, "Z"))
    bmesh.ops.create_cone(bm, cap_ends=True, segments=16, radius1=0.040, radius2=0.040, depth=0.05,
                          matrix=Matrix.Translation((0, 0, 0.235)))
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    me.materials.append(red)
    base = bpy.data.objects.new(name, me)
    col.objects.link(base)
    bm = bmesh.new()
    L = max(0.16, h - 0.07)
    bmesh.ops.create_cone(bm, cap_ends=True, segments=16, radius1=0.024, radius2=0.024, depth=L,
                          matrix=Matrix.Translation((0, 0, h - 0.02 - L / 2)))
    bmesh.ops.create_cube(bm, size=1.0, matrix=Matrix.Translation((0, 0, h - 0.011)) @ Matrix.Diagonal((0.11, 0.07, 0.022, 1)))
    for sx in (-1, 1):
        bmesh.ops.create_cube(bm, size=1.0, matrix=Matrix.Translation((sx * 0.062, 0, h - 0.004))
                              @ Matrix.Diagonal((0.014, 0.07, 0.036, 1)))
    me = bpy.data.meshes.new(name + "_post")
    bm.to_mesh(me)
    bm.free()
    me.materials.append(zinc)
    post = bpy.data.objects.new(name + "_post", me)
    post.parent = base
    col.objects.link(post)
    return base, post


def _cyl(col, name, p0, p1, r, mat, seg=16):
    import bmesh
    from mathutils import Matrix
    p0, p1 = Vector(p0), Vector(p1)
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, segments=seg, radius1=r, radius2=r, depth=(p1 - p0).length)
    q = Vector((0, 0, 1)).rotation_difference((p1 - p0).normalized())
    bm.transform(Matrix.Translation((p0 + p1) / 2) @ q.to_matrix().to_4x4())
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    me.shade_smooth()
    me.materials.append(mat)
    ob = bpy.data.objects.new(name, me)
    col.objects.link(ob)
    return ob


def setup_render(scene, res=(1920, 1080), samples=96, fps=30):
    scene.render.engine = "CYCLES"
    try:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = "METAL"
        try:
            prefs.metalrt = "ON"                # hardware ray tracing: a few per cent faster here
        except Exception:
            pass
        prefs.get_devices()
        for d in prefs.devices:
            d.use = d.type != "CPU"             # the GPU alone is faster here than GPU + CPU together
        scene.cycles.device = "GPU"
    except Exception as e:
        print("GPU not available:", e)
    c = scene.cycles
    c.samples = samples
    c.use_adaptive_sampling = True
    c.adaptive_threshold = 0.02
    c.use_denoising = True
    try:
        c.denoising_use_gpu = True
    except Exception:
        pass
    c.max_bounces = 8
    c.glossy_bounces = 4
    c.transmission_bounces = 8
    c.diffuse_bounces = 3
    c.caustics_reflective = False
    c.caustics_refractive = False
    c.sample_clamp_indirect = 8.0
    scene.render.resolution_x, scene.render.resolution_y = res
    scene.render.resolution_percentage = 100
    scene.render.fps = fps
    # persistent data would save under a second a frame and hold 17 GB of memory for it
    scene.render.use_persistent_data = False
    try:                                        # the GPU compositor leaks ~115 MB a frame in a render loop
        scene.render.compositor_device = "CPU"
    except Exception:
        pass
    scene.view_settings.view_transform = "AgX"
    try:
        scene.view_settings.look = "AgX - Medium High Contrast"
    except Exception:
        pass
    scene.view_settings.exposure = -0.35


def grade(scene, exposure=-0.10, look="AgX - High Contrast", bloom=0.30, dispersion=0.006, mblur=True,
          saturation=1.0):
    """The finishing look, done in scene-linear light before the display transform:
    brighter and punchier than the working preview, the tube lights bloom, the lens is very
    slightly imperfect (colour fringing towards the corners), and
    moving parts smear over a half-open shutter. Grain and vignette are added on the
    finished frame (overlay.py), where the denoiser cannot remove them."""
    scene.view_settings.exposure = exposure
    try:
        scene.view_settings.look = look
    except Exception as e:
        print("look not available:", e)
    scene.render.use_motion_blur = bool(mblur)
    scene.render.motion_blur_shutter = 0.5
    for owner in (scene.render, scene.cycles):          # shutter opens on the frame: cuts stay clean
        try:
            owner.motion_blur_position = "START"
        except Exception:
            pass
    t = bpy.data.node_groups.new("Finish", "CompositorNodeTree")
    t.interface.new_socket("Image", in_out="OUTPUT", socket_type="NodeSocketColor")
    rl = t.nodes.new("CompositorNodeRLayers")
    out = t.nodes.new("NodeGroupOutput")
    last = rl.outputs["Image"]
    if bloom > 0:
        g = t.nodes.new("CompositorNodeGlare")
        g.inputs["Type"].default_value = "Bloom"
        g.inputs["Quality"].default_value = "High"
        g.inputs["Threshold"].default_value = 2.5
        g.inputs["Smoothness"].default_value = 0.5
        g.inputs["Clamp"].default_value = True          # a one-frame glint on polished metal must not flash
        g.inputs["Maximum"].default_value = 8.0
        g.inputs["Strength"].default_value = bloom
        g.inputs["Saturation"].default_value = 0.9
        g.inputs["Size"].default_value = 0.55
        t.links.new(last, g.inputs["Image"])
        last = g.outputs["Image"]
    if dispersion > 0:
        d = t.nodes.new("CompositorNodeLensdist")
        d.inputs["Distortion"].default_value = 0.0      # no geometry change: captions are anchored in 3D
        d.inputs["Dispersion"].default_value = dispersion
        d.inputs["Fit"].default_value = False
        t.links.new(last, d.inputs["Image"])
        last = d.outputs["Image"]
    if abs(saturation - 1.0) > 1e-3:
        hs = t.nodes.new("CompositorNodeHueSat")
        hs.inputs["Saturation"].default_value = saturation
        t.links.new(last, hs.inputs["Image"])
        last = hs.outputs["Image"]
    t.links.new(last, out.inputs[0])
    scene.compositing_node_group = t
    scene.render.use_compositing = True


def add_camera(scene, loc, target, lens=40, fstop=None):
    cd = bpy.data.cameras.new("Cam")
    cd.lens = lens
    cd.sensor_width = 36
    cd.clip_start = 0.05
    cd.clip_end = 200
    cam = bpy.data.objects.new("Cam", cd)
    cam.location = loc
    d = Vector(target) - Vector(loc)
    cam.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
    if fstop:
        cd.dof.use_dof = True
        cd.dof.focus_distance = d.length
        cd.dof.aperture_fstop = fstop
    scene.collection.objects.link(cam)
    scene.camera = cam
    return cam
