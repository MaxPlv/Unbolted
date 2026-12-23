"""Catalogue page beside the same assemblies of the model, for checking a car part by part.
blender -b --factory-startup -P scripts/audit_pairs.py -- --car defender --out <dir> [--pages 489,521]   renders the assemblies
.venv/bin/python scripts/audit_pairs.py --car defender --out <dir> [--pages …]                           glues them to the scans
research/<car>_pages.txt says which assemblies belong to which page."""
import argparse, os, sys
argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
ap = argparse.ArgumentParser(); ap.add_argument("--car", required=True); ap.add_argument("--out", required=True); ap.add_argument("--pages", default=""); ap.add_argument("--scans", default="refs/ipc_pages/p{}.png")
a = ap.parse_args(argv)
pages = {}
for l in open(f"research/{a.car}_pages.txt"):
    if l.strip() and l[0] != "#": n, *k = l.split(); pages[int(n)] = k
if a.pages: pages = {n: pages[n] for n in map(int, a.pages.split(","))}
VIEWS = ((50, 28), (-130, 28)); W, H = 760, 560
name = lambda k, i: f"{a.out}/solo/{'+'.join(k)}_{i}.png"[:240]
os.makedirs(a.out + "/solo", exist_ok=True); os.makedirs(a.out + "/pairs", exist_ok=True)
try: import bpy
except ImportError: bpy = None
if bpy:
    import importlib, math
    sys.path.insert(0, "scripts")
    from mathutils import Vector
    from carkit import lib, mats, studio
    spec = importlib.import_module(a.car + ".spec"); lib.COLLECTION = a.car.capitalize(); mats.PALETTE.update(getattr(spec, "PALETTE", {}))
    lib.reset_scene(); sc = bpy.context.scene; sc["car"] = a.car
    for n in getattr(spec, "MODULES", ["chassis", "wheels", "axles", "engine", "transmission", "ancillaries", "interior", "body"]): importlib.import_module(f"{a.car}.{n}").build()
    lib.finish_all(); bpy.context.view_layer.update()
    A = {x.key: x for x in lib.ASSEMBLIES}
    def tree(k): return [A[k]] + [y for c in A[k].children() for y in tree(c.key)]
    every = [o for x in lib.ASSEMBLIES for o in x.parts]
    sc.render.engine = "BLENDER_EEVEE"; sc.render.resolution_x, sc.render.resolution_y = W, H; sc.render.image_settings.file_format = "PNG"; sc.view_settings.view_transform = "AgX"
    w = bpy.data.worlds.new("w"); sc.world = w; w.use_nodes = True; bg = w.node_tree.nodes["Background"]; bg.inputs[0].default_value = (.62, .64, .68, 1); bg.inputs[1].default_value = .9
    cam = bpy.data.objects.new("c", bpy.data.cameras.new("c")); sc.collection.objects.link(cam); sc.camera = cam; cam.data.lens = 70; cam.data.clip_start = .01
    sun = bpy.data.objects.new("s", bpy.data.lights.new("s", "SUN")); sun.data.energy = 3; sc.collection.objects.link(sun)
    done = set()
    for n, k in pages.items():
        if k == ["-"] or tuple(k) in done: continue
        done.add(tuple(k)); bad = [x for x in k if x not in A]
        if bad: print("NO NODE", n, bad); k = [x for x in k if x in A]
        keep = {o for x in k for t in tree(x) for o in t.parts}
        for o in every: o.hide_render = o not in keep
        P = [o.matrix_world @ Vector(c) for o in keep for c in o.bound_box]
        lo, hi = (Vector([f(p[i] for p in P) for i in range(3)]) for f in (min, max)); c = (lo + hi) / 2; r = (hi - lo).length / 2
        for i, (az, el) in enumerate(VIEWS):
            z, e = math.radians(az), math.radians(el); d = Vector((-math.sin(z) * math.cos(e), -math.cos(z) * math.cos(e), math.sin(e)))
            cam.location = c + d * r / math.sin(math.atan(18 / 70 * H / W)) * .86; cam.rotation_euler = (-d).to_track_quat("-Z", "Y").to_euler()
            sun.rotation_euler = (-(d + Vector((.3, -.5, .9)))).to_track_quat("-Z", "Y").to_euler()
            sc.render.filepath = os.path.abspath(name(pages[n], i)); bpy.ops.render.render(write_still=True)
else:
    from PIL import Image, ImageDraw
    for n, k in pages.items():
        s = Image.open(a.scans.format(n)).convert("RGB"); s = s.crop((30, 60, 1190, 850)).resize((1174, 800))
        im = Image.new("RGB", (1174 + 570, 800), "white"); im.paste(s, (0, 0)); dr = ImageDraw.Draw(im)
        for i in range(2):
            f = name(k, i)
            if os.path.exists(f): im.paste(Image.open(f).convert("RGB").resize((542, 400)), (1180, 400 * i))
        dr.text((1184, 4), f"p{n}  " + " ".join(k), fill="red"); im.save(f"{a.out}/pairs/p{n}.jpg", quality=88)
    print(len(pages), "pairs")
