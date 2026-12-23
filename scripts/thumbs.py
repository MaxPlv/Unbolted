"""Source renders for the video thumbnail, from the car model in the car park.

    blender -b build/<car>.blend --factory-startup -P scripts/thumbs.py -- \
        --parts build/<car>_parts.json --out renders/thumbs/<name> \
        --modes intact,bare,exploded --shot hero [--res 2560x1440] [--samples 96] [--engine cycles|eevee]

Modes, all from the same camera so they can be blended into one picture:
  intact    the car as built
  bare      the body shell hidden (group "body", spare wheel, radiator): chassis, engine, interior
  <geo>+bodymask  matte: white where the assemblies hidden in "bare" are the nearest surface
  <geo>+carmask   matte: white wherever the car is
            (a matte replaces every material, so mask modes go last)
  exploded  top-level assemblies moved apart by hand-placed offsets (OFFSETS in <car>/publish.py):
            the car spreads along its length, roof and glass rise, wheels slide sideways on the floor

--side-strip Z  a long light strip, seen only in reflections, mirrored so that it runs along the
            left side at height Z (m): flat-lit side panels otherwise read as matte die-cast.
            In "exploded" the pipes, hoses and lines that join moved assemblies are left out
            (EXPLODED_HIDE): pulled apart they would hang open in the air.

Writes <out>_<shot>_<mode>.png and reports the lowest vertex (nothing may go under the floor)
and any pair of moved assemblies whose boxes overlap.
"""
import sys
import os
import json
import argparse
import math
import fnmatch
import importlib

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import bpy  # noqa: E402
from mathutils import Matrix, Vector  # noqa: E402
import garage  # noqa: E402

SHOTS = {
    # name: (camera location, look-at target, lens mm)
    "hero": ((-4.4, -4.9, 1.15), (1.15, -0.05, 0.95), 42),
    "iso":  ((-4.6, -6.9, 4.6), (1.3, -0.1, 0.9), 30),
}

# The exploded view is placed by hand for each car: scripts/<car>/publish.py holds OFFSETS
# ({key or pattern: (dx, dy, dz[, rx, ry, rz degrees about the assembly centre])}, metres; an exact
# key wins over a pattern such as "int_*"; assemblies not listed stay put), BAY and BAY_LIFT (the
# engine bay lifts out together so no hose is left hanging), BARE_HIDE_GROUPS / BARE_HIDE_KEYS (what
# "bare" hides) and EXPLODED_HIDE. main() loads them.
OFFSETS, BAY, BAY_LIFT = {}, [], (0, 0, 0)
BARE_HIDE_GROUPS, BARE_HIDE_KEYS, EXPLODED_HIDE = set(), set(), set()
BARE_KEEP_KEYS = set()          # of a hidden group, but left solid (the face of the car)


def args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--parts", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--car", default="", help="package with publish.py; default: the car stored in the model")
    ap.add_argument("--modes", default="intact,bare,exploded")
    ap.add_argument("--shot", default="hero")
    ap.add_argument("--cam", default="", help="x,y,z,tx,ty,tz,lens: overrides --shot")
    ap.add_argument("--res", default="2560x1440")
    ap.add_argument("--samples", type=int, default=96)
    ap.add_argument("--engine", default="cycles")
    ap.add_argument("--light", type=float, default=1.0)
    ap.add_argument("--exposure", type=float, default=0.0)
    ap.add_argument("--hall", default="default", help="'car': the hall and grade of the car's film (SCENE in episode.py)")
    ap.add_argument("--shift", default="0,0", help="camera lens shift x,y (fraction of the frame)")
    ap.add_argument("--tag", default="", help="name used in the file names instead of the shot")
    ap.add_argument("--spread", type=float, default=1.0, help="exploded: scale of all offsets")
    ap.add_argument("--bay-light", type=float, default=0.0,
                    help="bare: watts of a warm light over the engine bay (x-ray look)")
    ap.add_argument("--side-strip", type=float, default=0.0,
                    help="height (m) on the left side of a reflected light strip; 0 = none")
    ap.add_argument("--strip-power", type=float, default=6.0)
    ap.add_argument("--strip-height", type=float, default=0.3)
    return ap.parse_args(argv)


def units_of(reg):
    by = {x["key"]: x for x in reg}

    def top(x):
        while x["parent"]:
            x = by[x["parent"]]
        return x["key"]
    units = {}
    for x in reg:
        units.setdefault(top(x), []).extend(x["parts"])
    return by, units


def bbox(obs):
    lo, hi = Vector((1e9,) * 3), Vector((-1e9,) * 3)
    for ob in obs:
        if ob.type != "MESH":
            continue
        mw = ob.matrix_world
        for v in ob.data.vertices:
            p = mw @ v.co
            for i in range(3):
                lo[i] = min(lo[i], p[i])
                hi[i] = max(hi[i], p[i])
    return lo, hi


def offsets(by, units, spread=1.0):
    """{key: (translation, rotation in degrees about the assembly's own centre)}"""
    off = {}
    exact = {k: v for k, v in OFFSETS.items() if "*" not in k}
    wild = [(k, v) for k, v in OFFSETS.items() if "*" in k]
    for k in units:
        v = exact.get(k) or next((v for pat, v in wild if fnmatch.fnmatchcase(k, pat)), None)
        if v is not None:
            t = Vector(v[:3]) * spread
            if k.startswith("wheel_") and k != "wheel_spare":
                t.z = 0.0                               # wheels stay on the floor
            off[k] = (t, tuple(v[3:6]) if len(v) > 3 else (0, 0, 0))
    for k in BAY:
        if k in units:
            t, r = off.get(k, (Vector(), (0, 0, 0)))
            off[k] = (t + Vector(BAY_LIFT) * spread, r)
    return off


def side_strip(scene, cam, ys, zb, x0, x1, power, height=0.3):
    """a thin light bar that only reflections see, placed at the mirror image (across the side
    plane y = ys) of the points twice as far from the camera as the side at height zb"""
    C = Vector(cam)
    ends = []
    for x in (x0, x1):
        v = C + 2.0 * (Vector((x, ys, zb)) - C)
        ends.append(Vector((v.x, 2 * ys - v.y, v.z)))
    a, b = ends
    me = bpy.data.meshes.new("SideStrip")
    # tall enough that the uneven gloss of the paint ("wave") breaks its edge up but cannot lose it
    L, t = (b - a).length, 0.05
    vs = [(x, y, z) for x in (-L / 2, L / 2) for y in (-t / 2, t / 2) for z in (-height / 2, height / 2)]
    fs = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    me.from_pydata(vs, [], fs)
    ob = bpy.data.objects.new("SideStrip", me)
    ob.location = (a + b) / 2
    ob.rotation_euler = (b - a).to_track_quat("X", "Z").to_euler()
    m = bpy.data.materials.new("SideStrip")
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs["Color"].default_value = (1.0, 0.97, 0.92, 1)
    em.inputs["Strength"].default_value = power
    o = nt.nodes.new("ShaderNodeOutputMaterial")
    nt.links.new(em.outputs[0], o.inputs[0])
    me.materials.append(m)
    for attr in ("visible_camera", "visible_diffuse", "visible_shadow", "visible_volume_scatter"):
        setattr(ob, attr, False)
    scene.collection.objects.link(ob)
    bpy.context.view_layer.update()     # matrix_world is read (and restored) by the mode loop
    print(f"[thumbs] side strip {tuple(round(v, 2) for v in a)} .. {tuple(round(v, 2) for v in b)}")


def mask_materials(scene, white_names):
    """every surface flat white (the named objects) or black, no lights: a matte"""
    white = bpy.data.materials.new("MaskWhite")
    black = bpy.data.materials.new("MaskBlack")
    for m, c in ((white, (1, 1, 1, 1)), (black, (0, 0, 0, 1))):
        m.use_nodes = True
        nt = m.node_tree
        nt.nodes.clear()
        em = nt.nodes.new("ShaderNodeEmission")
        em.inputs["Color"].default_value = c
        o = nt.nodes.new("ShaderNodeOutputMaterial")
        nt.links.new(em.outputs[0], o.inputs[0])
    for ob in bpy.data.objects:
        if ob.type in ("MESH", "CURVE", "FONT"):
            ob.data.materials.clear()
            ob.data.materials.append(white if ob.name in white_names else black)
            for sl in ob.material_slots:
                sl.link = "DATA"
        if ob.type == "LIGHT":
            ob.hide_render = True
    bg = next(nd for nd in scene.world.node_tree.nodes if nd.type == "BACKGROUND")
    bg.inputs["Strength"].default_value = 0.0
    scene.view_settings.view_transform = "Standard"
    scene.view_settings.look = "None"
    scene.view_settings.exposure = 0.0
    scene.render.use_compositing = False
    scene.cycles.samples = 16
    scene.cycles.use_denoising = False
    scene.camera.data.dof.use_dof = False


def main():
    global OFFSETS, BAY, BAY_LIFT, BARE_HIDE_GROUPS, BARE_HIDE_KEYS, EXPLODED_HIDE, BARE_KEEP_KEYS
    a = args()
    reg = json.load(open(a.parts))
    by, units = units_of(reg)
    scene = bpy.context.scene
    car = a.car or scene.get("car") or "defender"
    pub = importlib.import_module(car + ".publish")
    OFFSETS, BAY, BAY_LIFT = pub.OFFSETS, pub.BAY, pub.BAY_LIFT
    BARE_HIDE_GROUPS, BARE_HIDE_KEYS, EXPLODED_HIDE = pub.BARE_HIDE_GROUPS, pub.BARE_HIDE_KEYS, pub.EXPLODED_HIDE
    BARE_KEEP_KEYS = getattr(pub, "BARE_KEEP_KEYS", set())
    print(f"[thumbs] car: {car}")

    # detach everything, keep world transforms; the model's own lights and camera go
    world = {ob.name: ob.matrix_world.copy() for ob in bpy.data.objects}
    for ob in list(bpy.data.objects):
        ob.animation_data_clear()
        ob.parent = None
        ob.matrix_world = world[ob.name]
    for ob in list(bpy.data.objects):
        if ob.type in ("CAMERA", "LIGHT") or ob.name == "floor":
            bpy.data.objects.remove(ob, do_unlink=True)
    listed = {n for ps in units.values() for n in ps}
    stray = [ob.name for ob in bpy.data.objects if ob.type == "MESH" and ob.name not in listed]
    if stray:
        print(f"[thumbs] {len(stray)} meshes outside the registry, they stay put: {stray[:12]}")

    look = {}
    if a.hall == "car":
        look = dict(getattr(importlib.import_module(car + ".episode"), "SCENE", None) or {})
    grade_kw = {k: look.pop(k) for k in ("saturation", "look") if k in look}
    for k in ("exposure", "top_w", "show_w"):
        look.pop(k, None)
    garage.build(scene, light_scale=a.light, **look)
    w, h = (int(v) for v in a.res.split("x"))
    garage.setup_render(scene, (w, h), a.samples)
    garage.grade(scene, exposure=a.exposure, mblur=False, **grade_kw)
    if a.engine == "eevee":
        for e in ("BLENDER_EEVEE", "BLENDER_EEVEE_NEXT"):
            try:
                scene.render.engine = e
                break
            except TypeError:
                pass
        scene.eevee.taa_render_samples = 32
        try:
            scene.eevee.shadow_pool_size = "1024"
        except Exception:
            pass
        scene.view_settings.exposure += 0.30
        bg = next(nd for nd in scene.world.node_tree.nodes if nd.type == "BACKGROUND")
        bg.inputs["Color"].default_value = (0.16, 0.17, 0.18, 1)
        bg.inputs["Strength"].default_value = 1.0
    scene.render.image_settings.file_format = "PNG"

    if a.cam:
        c = [float(v) for v in a.cam.split(",")]
        loc, tgt, lens = tuple(c[0:3]), tuple(c[3:6]), c[6]
    else:
        loc, tgt, lens = SHOTS[a.shot]
    cam = garage.add_camera(scene, loc, tgt, lens, fstop=8.0)
    cam.data.shift_x, cam.data.shift_y = (float(v) for v in a.shift.split(","))
    if loc[2] > garage.H - 0.4:
        # a raised camera is above the ceiling: the roof of the hall is not drawn (as in animate.py)
        for ob in bpy.data.collections["Garage"].objects:
            kind = ob.name.split("_")[0]
            if kind in ("ceiling", "beam", "fix", "tube", "sprinkler", "duct"):
                ob.visible_camera = False
            if kind in ("tube", "fix", "L"):
                ob.visible_glossy = False
    name = a.tag or (a.shot if not a.cam else "cam")
    if a.side_strip > 0:
        sides = [by[k] for k in units if by[k]["group"] == "body" and "door" not in k and by[k]["bb_min"][1] < 0]
        ys = min(e["bb_min"][1] for e in sides)
        side_strip(scene, loc, ys, a.side_strip, min(e["bb_min"][0] for e in sides),
                   max(e["bb_max"][0] for e in sides), a.strip_power, a.strip_height)

    obs_of = {k: [bpy.data.objects[n] for n in ns if n in bpy.data.objects] for k, ns in units.items()}
    out = a.out if os.path.isabs(a.out) else os.path.join(ROOT, a.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    base = {ob.name: ob.matrix_world.copy() for ob in bpy.data.objects if ob.type == "MESH"}

    car = {ob.name for obs in obs_of.values() for ob in obs}
    body = {ob.name for k, obs in obs_of.items()
            if (by[k]["group"] in BARE_HIDE_GROUPS and k not in BARE_KEEP_KEYS) or k in BARE_HIDE_KEYS
            for ob in obs}
    masked = False
    for mode in a.modes.split(","):
        geo, _, matte = mode.partition("+")         # e.g. "exploded+carmask"; a matte must come last
        if masked:
            raise SystemExit("[thumbs] a matte replaces every material: put mask modes last")
        for ob in bpy.data.objects:                     # reset
            if ob.name in base:
                ob.matrix_world = base[ob.name]
                ob.hide_render = False
        if geo == "bare":
            for ob in bpy.data.objects:
                if ob.name in body:
                    ob.hide_render = True
            if a.bay_light > 0 and "eng_engine" in obs_of:
                lo, hi = bbox(obs_of["eng_engine"])
                ld = bpy.data.lights.new("BayLight", "AREA")
                ld.size = 0.9
                ld.energy = a.bay_light
                ld.color = (1.0, 0.84, 0.62)
                lb = bpy.data.objects.new("BayLight", ld)
                lb.location = ((lo.x + hi.x) / 2 - 0.5, (lo.y + hi.y) / 2 - 0.6, hi.z + 0.9)
                lb.rotation_euler = (Vector(((lo.x + hi.x) / 2, (lo.y + hi.y) / 2, hi.z)) - lb.location) \
                    .to_track_quat("-Z", "Y").to_euler()
                scene.collection.objects.link(lb)
        elif geo == "exploded":
            for k in EXPLODED_HIDE:
                for ob in obs_of.get(k, []):
                    ob.hide_render = True
            off = offsets(by, units, a.spread)
            for k, (t, r) in off.items():
                lo, hi = bbox(obs_of[k])
                c = (lo + hi) / 2
                R = (Matrix.Rotation(math.radians(r[2]), 4, "Z") @ Matrix.Rotation(math.radians(r[1]), 4, "Y")
                     @ Matrix.Rotation(math.radians(r[0]), 4, "X"))
                M = Matrix.Translation(c + t) @ R @ Matrix.Translation(-c)
                for ob in obs_of[k]:
                    ob.matrix_world = M @ ob.matrix_world
            bpy.context.view_layer.update()
            # checks: the floor, and boxes of assemblies that moved apart from each other
            boxes = {k: bbox(o) for k, o in obs_of.items() if o and k not in EXPLODED_HIDE}
            low = min(b[0].z for b in boxes.values())
            print(f"[thumbs] lowest vertex z = {low:.4f}")
            moved = [k for k in boxes if k in off]
            for i, k1 in enumerate(moved):
                for k2 in list(boxes):
                    if k2 == k1 or (k2 in moved and moved.index(k2) < i):
                        continue
                    if k2 in off and (off[k1][0] - off[k2][0]).length < 1e-6 and off[k1][1] == off[k2][1]:
                        continue
                    l1, h1 = boxes[k1]
                    l2, h2 = boxes[k2]
                    ov = [min(h1[j], h2[j]) - max(l1[j], l2[j]) for j in range(3)]
                    if min(ov) > 0.02:
                        print(f"[thumbs] boxes overlap: {k1} / {k2} by {[round(v, 2) for v in ov]}")
        if matte:
            # bodymask: white where the assemblies hidden in "bare" are the nearest surface (x-ray matte);
            # carmask: white wherever the car is (to darken the hall around it)
            mask_materials(scene, body if matte == "bodymask" else car)
            masked = True
        else:
            # where each top-level assembly lands in the picture (0..1 from the top left), for callouts
            from bpy_extras.object_utils import world_to_camera_view
            bpy.context.view_layer.update()
            pts = {}
            for k, obs in obs_of.items():
                if not obs or any(ob.hide_render for ob in obs):
                    continue
                lo, hi = bbox(obs)
                c = world_to_camera_view(scene, scene.camera, (lo + hi) / 2)
                pts[k] = [round(c.x, 4), round(1 - c.y, 4), round(c.z, 3)]
            with open(f"{out}_{name}_{mode}_points.json", "w") as f:
                json.dump(pts, f, indent=0)
        scene.render.filepath = f"{out}_{name}_{mode.replace('+', '_')}.png"
        bpy.ops.render.render(write_still=True)
        print("[thumbs] wrote", scene.render.filepath)
        lb = bpy.data.objects.get("BayLight")
        if lb:
            bpy.data.objects.remove(lb, do_unlink=True)


main()
