"""Shading for the interactive page: how much light reaches every vertex, and which meshes nobody can see.

    renderq --draft blender -b --factory-startup -P scripts/web_shade.py -- web/fj40      (after web_export.py and web_pack.py)

Three values per vertex go to the end of car.bin: the part on its own, in its unit, and in the complete car (the page mixes them as the
car comes apart). They sit in bytes that the vertices carried empty, so the picture costs no memory and no extra drawing. car.json gets
"near" (which other units shade a part, and how much) and "in" (blocks closed in by their own unit)."""
import sys, os, json, gzip, time
import numpy as np
import bpy
D = sys.argv[sys.argv.index("--") + 1]
car = json.load(open(os.path.join(D, "car.json"))); raw = gzip.open(os.path.join(D, "car.bin")).read(); P = car["parts"]
raw = raw[:sum(b[2] * 9 + b[3] * 3 for b in car["blocks"])]                     # without an older shading
RAY, RAY_OWN, SPP, NEAR, LEVELS = 0.45, 0.30, 24, 0.32, 15
root = lambda i: i if P[i]["p"] < 0 else root(P[i]["p"])
t0 = time.time()

# ---- the page's own triangles
at = 0; V, T, part, owner = [], [], [], []; base = 0; skip = []
for bi, (pi, mi, nv, ni, ap, an, ai, big, lo, sc) in enumerate(car["blocks"]):
    b = np.frombuffer(raw, np.uint8, nv * 6, at).reshape(6, nv).astype(np.int64); at += nv * 9
    v = (np.cumsum(b[0::2] + 256 * b[1::2], axis=1) & 65535).T * sc + np.array(lo)
    t = np.frombuffer(raw, np.uint8, ni * 3, at).reshape(3, ni).astype(np.int64); at += ni * 3; t = t[0] + 256 * t[1] + 65536 * t[2]
    new = t == 0; top = np.concatenate([[0], np.cumsum(new)[:-1]]); t = (top - t).reshape(-1, 3)
    m = car["mats"][mi]; clear = bool(m.get("glass")) or m["t"] > 0.4; skip.append(clear)
    V.append(v); T.append(t + base); part.append(np.full(len(t), pi)); owner.append(np.full(len(t), bi)); base += nv
V, T, part, owner = np.concatenate(V), np.concatenate(T), np.concatenate(part), np.concatenate(owner); clear = np.array(skip)[owner]
vpart = np.empty(len(V), int); vpart[T.ravel()] = np.repeat(part, 3); O = np.array([p["o"] for p in P])
print("[shade] %d vertices, %d triangles" % (len(V), len(T)))

# ---- Cycles
sc = bpy.context.scene
for o in list(sc.collection.all_objects): bpy.data.objects.remove(o)
sc.render.engine = "CYCLES"; pr = bpy.context.preferences.addons["cycles"].preferences
try:
    pr.compute_device_type = "METAL"; pr.get_devices()
    for d in pr.devices: d.use = d.type == "METAL"
    sc.cycles.device = "GPU"
except TypeError: pass
sc.cycles.samples = SPP; sc.cycles.use_denoising = False
SIDE = int(np.ceil(np.sqrt(len(T)))); W = SIDE * 3                               # every triangle owns 3 x 3 pixels, three of them inside it
col, row = np.arange(len(T)) % SIDE, np.arange(len(T)) // SIDE
UV = np.stack([np.stack([(col * 3 + x) / W, (row * 3 + y) / W], 1) for x, y in ((0.2, 0.2), (2.3, 0.2), (0.2, 2.3))], 1)
SPOT = ((0, 0), (1, 0), (0, 1)); BAR = np.array([[1 - (x + y + 0.6) / 2.1, (x + 0.3) / 2.1, (y + 0.3) / 2.1] for x, y in SPOT])

def material(rays, image=None):                                                  # R, G, B: light left within these distances
    m = bpy.data.materials.new("ao"); m.use_nodes = True; t = m.node_tree; t.nodes.clear()
    N = t.nodes.new; out, em, rgb = N("ShaderNodeOutputMaterial"), N("ShaderNodeEmission"), N("ShaderNodeCombineColor")
    for k, r in enumerate(rays):
        ao = N("ShaderNodeAmbientOcclusion"); ao.samples = 16; ao.inputs["Distance"].default_value = r; t.links.new(ao.outputs["AO"], rgb.inputs[k])
    t.links.new(rgb.outputs[0], em.inputs["Color"]); t.links.new(em.outputs[0], out.inputs[0])
    if image: i = N("ShaderNodeTexImage"); i.image = image; t.nodes.active = i
    return m

def bake(co, keep, rays, floor=None):
    """Three samples on every triangle of `keep`, everything placed at co."""
    im = bpy.data.images.new("ao", W, W, float_buffer=True); im.colorspace_settings.name = "Non-Color"
    me = bpy.data.meshes.new("car"); t = T[keep]; me.vertices.add(len(co)); me.vertices.foreach_set("co", co.astype(np.float32).ravel())
    me.loops.add(len(t) * 3); me.loops.foreach_set("vertex_index", t.astype(np.int32).ravel()); me.polygons.add(len(t)); me.polygons.foreach_set("loop_start", np.arange(0, len(t) * 3, 3, dtype=np.int32))
    me.uv_layers.new(name="u").uv.foreach_set("vector", UV[keep].astype(np.float32).ravel()); me.materials.append(material(rays, im)); me.update()
    ob = bpy.data.objects.new("car", me); sc.collection.objects.link(ob); extra = []
    if floor is not None:
        fm = bpy.data.meshes.new("floor"); fm.from_pydata([(-9, -9, floor), (9, -9, floor), (9, 9, floor), (-9, 9, floor)], [], [(0, 1, 2, 3)]); fo = bpy.data.objects.new("floor", fm); sc.collection.objects.link(fo); extra.append(fo)
    bpy.context.view_layer.objects.active = ob; ob.select_set(True); bpy.ops.object.bake(type="EMIT", margin=0, use_clear=True)
    px = np.empty(W * W * 4, np.float32); im.pixels.foreach_get(px); px = px.reshape(W, W, 4)
    s = np.stack([px[row * 3 + y, col * 3 + x, :3] for x, y in SPOT], 1)
    for o in [ob] + extra: bpy.data.objects.remove(o)
    bpy.data.meshes.remove(me); bpy.data.images.remove(im)
    print("[shade] baked %s in all %.0f s, mean %s" % (rays, time.time() - t0, s[keep].mean((0, 1)).round(3)))
    return s                                                                     # triangles x samples x rays

def spread(size, gap):                                                           # one place per part or unit, far from each other
    n = int(np.ceil(np.sqrt(len(size)))); return np.array([((i % n) * gap, (i // n) * gap, 0) for i in range(len(size))], float)
co_car = V + O[vpart]; roots = np.array([root(i) for i in range(len(P))]); ur = sorted(set(roots)); apart = spread(ur, 5.0)[np.searchsorted(ur, roots)]
solid = ~clear
own = bake(V + spread(P, 4.0)[vpart], solid, (RAY_OWN,))[..., 0]
full = bake(co_car, solid, (RAY,), floor=0.0)[..., 0]
alone = bake(co_car + apart[vpart], solid, (50.0, RAY_OWN)); sky, unit_ = alone[..., 0], alone[..., 1]      # each unit alone; sky: can anything of the block be seen from outside?

# ---- from the samples to the vertices: the values that give the samples back when the triangle is drawn between them
c = V[T]; area = np.linalg.norm(np.cross(c[:, 1] - c[:, 0], c[:, 2] - c[:, 0]), axis=1) + 1e-10
def fit(s):
    w = np.repeat(area[solid][:, None], 3, 1); t = T[solid]; s = s[solid]; n = len(V)
    A = lambda x: np.einsum("sk,tk->ts", BAR, x[t])                              # vertices -> samples
    B = lambda y: np.bincount(t.ravel(), np.einsum("sk,ts->tk", BAR, y * w).ravel(), n)
    d = np.bincount(t.ravel(), np.einsum("sk,ts->tk", BAR, w).ravel(), n) + 1e-14; x0 = B(s) / d; lam = 0.15 * d
    x = x0.copy(); r = B(s - A(x)); z = r / d; p = z.copy(); rz = r @ z
    for _ in range(25):
        q = B(A(p)) + lam * p; al = rz / (p @ q); x += al * p; r -= al * q; z = r / d; r2 = r @ z; p = z + r2 / rz * p; rz = r2
    x[np.bincount(t.ravel(), minlength=n) == 0] = 1
    # one dark corner would spread over the whole of a long triangle: there the corner takes the shade of the triangle
    e = np.linalg.norm(co_car[t] - co_car[np.roll(t, 1, 1)], axis=2).max(1); m = s.mean(1) * np.clip((e - 0.03) / 0.09, 0, 1) - 0.04
    np.maximum.at(x, t.ravel(), np.repeat(m, 3))
    return np.clip(x, 0, 1)
open_ = lambda s: np.clip((s - 0.02) / 0.80, 0, 1)                               # what is nearly open counts as open: no veils on the big panels
own_v, unit_v, full_v = fit(open_(own)), fit(open_(unit_)), fit(open_(full)); unit_v = np.minimum(unit_v, own_v); full_v = np.minimum(full_v, unit_v)
print("[shade] fitted %.0f s; vertices: own %.2f, in the unit %.2f, in the car %.2f" % (time.time() - t0, own_v.mean(), unit_v.mean(), full_v.mean()))

# ---- blocks nobody can see while their unit is closed
most = np.zeros(len(car["blocks"])); np.maximum.at(most, owner[solid], sky[solid].max(1)); hid = [i for i in range(len(most)) if not skip[i] and most[i] < 0.004]
car["in"] = hid; nt = np.bincount(owner, minlength=len(most)); print("[shade] closed in: %d blocks of %d, %d triangles of %d" % (len(hid), len(most), nt[hid].sum(), len(T)))

# ---- which other units take a part's light: those with surface close to its own
mid = co_car[T[solid]].mean(1); pa = part[solid]; ar = area[solid]; big = np.nonzero(solid)[0]
g = np.floor(mid / 0.08).astype(np.int64); g -= g.min(0) - 5; dim = g.max(0) + 6; code = lambda q: (q[:, 0] * dim[1] + q[:, 1]) * dim[2] + q[:, 2]
mine = np.unique(np.stack([code(g), pa], 1), axis=0); k = np.unique(np.stack([code(g), roots[pa]], 1), axis=0)      # cells of the parts, cells of the units
share = np.zeros((len(P), len(P)), np.float32); R = int(round(NEAR / 0.08)); kc = k[:, 0]
occ = [mine[mine[:, 1] == i, 0] for i in range(len(P))]
off = np.array([(x, y, z) for x in range(-R, R + 1) for y in range(-R, R + 1) for z in range(-R, R + 1) if x * x + y * y + z * z <= R * R + 1]); offc = (off[:, 0] * dim[1] + off[:, 1]) * dim[2] + off[:, 2]
for i in range(len(P)):
    if not len(occ[i]): continue
    q = (occ[i][:, None] + offc[None]).ravel(); a_, b_ = np.searchsorted(kc, q, "left"), np.searchsorted(kc, q, "right"); n_ = b_ - a_
    idx = np.repeat(a_ - np.concatenate([[0], np.cumsum(n_)[:-1]]), n_) + np.arange(n_.sum()); share[i] = np.bincount(k[idx, 1], minlength=len(P))
near = []
for i in range(len(P)):
    share[i, roots[i]] = 0; j = np.argsort(-share[i])[:7]; j = j[share[i][j] > 0]; s_ = share[i][j].sum(); near.append([[int(x), round(float(share[i][x] / s_), 2)] for x in j])
for p, l in zip(P, near): p["near"] = l

# ---- to the end of the file: differences again, 16 steps are enough for shade
enc = []; at = 0
for bi, b in enumerate(car["blocks"]):
    for x in (own_v, unit_v, full_v):
        q = np.round(x[at:at + b[2]] * LEVELS).astype(np.int32); enc.append((np.diff(q, prepend=0) & 255).astype(np.uint8).tobytes())
    at += b[2]
gz = gzip.compress(raw + b"".join(enc), 9); open(os.path.join(D, "car.bin"), "wb").write(gz); old = car["gz"]; car["gz"] = len(gz); car["shade"] = 1
json.dump(car, open(os.path.join(D, "car.json"), "w"), separators=(",", ":"), ensure_ascii=False)
print("[shade] car.bin %.2f -> %.2f MB, %.0f s" % (old / 1e6, len(gz) / 1e6, time.time() - t0))
