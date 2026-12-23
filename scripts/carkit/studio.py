"""Neutral studio + auto-framed preview renders (for checking the model)."""
import bpy
import math
from mathutils import Vector

VIEWS = {
    # name: (azimuth deg, elevation deg)  azimuth 0 = looking at the car's left side,
    # +90 = from the front, -90 = from the rear, 180 = right side
    "3q":      (50, 18),
    "3q_high": (50, 38),
    "rear3q":  (-50, 18),
    "r3q":     (130, 18),    # front-right
    "rr3q":    (-130, 22),   # rear-right
    "side":    (0, 4),
    "front":   (90, 6),
    "rear":    (-90, 6),
    "top":     (0.01, 89),
    "under":   (40, -35),
}


def enable_gpu(scene):
    scene.render.engine = "CYCLES"
    try:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = "METAL"
        prefs.get_devices()
        for d in prefs.devices:
            d.use = True
        scene.cycles.device = "GPU"
    except Exception as e:  # CPU fallback
        print("GPU not available:", e)


def _bounds(objs):
    lo = Vector((1e9, 1e9, 1e9))
    hi = Vector((-1e9, -1e9, -1e9))
    for ob in objs:
        if ob.type != "MESH":
            continue
        mw = ob.matrix_world
        for c in ob.bound_box:
            p = mw @ Vector(c)
            for i in range(3):
                lo[i] = min(lo[i], p[i])
                hi[i] = max(hi[i], p[i])
    return lo, hi


def setup_studio(scene, floor=True):
    col = bpy.data.collections.new("Studio")
    scene.collection.children.link(col)
    w = bpy.data.worlds.new("StudioWorld")
    try:
        w.use_nodes = True
    except Exception:
        pass
    bg = next(n for n in w.node_tree.nodes if n.type == "BACKGROUND")
    bg.inputs["Color"].default_value = (0.30, 0.31, 0.33, 1)
    bg.inputs["Strength"].default_value = 0.35
    scene.world = w

    def area(name, loc, size, power, target=(1.2, 0, 0.9)):
        d = bpy.data.lights.new(name, "AREA")
        d.shape = "RECTANGLE"
        d.size, d.size_y = size
        d.energy = power
        o = bpy.data.objects.new(name, d)
        o.location = loc
        v = Vector(target) - Vector(loc)
        o.rotation_euler = v.to_track_quat("-Z", "Y").to_euler()
        col.objects.link(o)

    area("top", (1.2, 0, 6.0), (7, 4), 900)
    area("key", (-4.5, -5.0, 4.0), (4, 3), 650)
    area("fill", (5.5, -4.0, 2.5), (4, 3), 220)
    area("rim", (3.0, 6.0, 3.5), (5, 2), 500)
    area("front", (-6.0, 2.5, 1.5), (3, 2), 160)
    area("below", (1.2, -2.0, -4.0), (6, 4), 500)
    if floor:
        me = bpy.data.meshes.new("floor")
        s = 60
        me.from_pydata([(-s, -s, 0), (s, -s, 0), (s, s, 0), (-s, s, 0)], [], [(0, 1, 2, 3)])
        m = bpy.data.materials.new("studio_floor")
        try:
            m.use_nodes = True
        except Exception:
            pass
        b = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
        b.inputs["Base Color"].default_value = (0.20, 0.20, 0.21, 1)
        b.inputs["Roughness"].default_value = 0.55
        me.materials.append(m)
        o = bpy.data.objects.new("floor", me)
        col.objects.link(o)
    return col


def render_views(prefix, views=("3q",), res=(1600, 1000), samples=64, objs=None,
                 lens=70, floor=True, margin=1.08):
    """Render PNGs '<prefix>_<view>.png' framed on objs (default: all meshes)."""
    scene = bpy.context.scene
    enable_gpu(scene)
    scene.cycles.samples = samples
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.use_denoising = True
    scene.render.resolution_x, scene.render.resolution_y = res
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.view_settings.view_transform = "AgX"
    try:
        scene.view_settings.look = "AgX - Medium High Contrast"
    except Exception:
        pass
    if objs is None:
        objs = [o for o in scene.objects if o.type == "MESH" and not o.hide_render]
    lo, hi = _bounds(objs)
    setup_studio(scene, floor)
    c = (lo + hi) / 2
    rad = (hi - lo).length / 2
    cam_d = bpy.data.cameras.new("PreviewCam")
    cam_d.lens = lens
    cam_d.clip_end = 500
    cam = bpy.data.objects.new("PreviewCam", cam_d)
    scene.collection.objects.link(cam)
    scene.camera = cam
    aspect = res[0] / res[1]
    fov_h = 2 * math.atan(36 / 2 / lens)
    fov_v = 2 * math.atan(math.tan(fov_h / 2) / aspect)
    dist = rad / math.sin(min(fov_h, fov_v) / 2) * margin * 0.62
    out = []
    for v in views:
        az, el = VIEWS[v] if isinstance(v, str) else v
        fl = bpy.data.objects.get("floor")
        if fl is not None:
            fl.hide_render = el < 0      # looking from underneath: no floor in the way
        az, el = math.radians(az), math.radians(el)
        # azimuth 0 -> camera on the -Y side (car's left); +90 -> in front (-X)
        d = Vector((-math.sin(az) * math.cos(el), -math.cos(az) * math.cos(el), math.sin(el)))
        cam.location = c + d * dist
        cam.rotation_euler = (-d).to_track_quat("-Z", "Y").to_euler()
        name = v if isinstance(v, str) else f"az{int(v[0])}_el{int(v[1])}"
        scene.render.filepath = f"{prefix}_{name}.png"
        bpy.ops.render.render(write_still=True)
        out.append(scene.render.filepath)
    return out
