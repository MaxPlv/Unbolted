"""Light model for the interactive page.

    blender -b build/fj40_web.blend --factory-startup -P scripts/web_export.py -- --out web/fj40

Writes car.bin (gzip: quantised vertices and triangles, one block per assembly and material) and car.json (assemblies with their names,
tree, exploded offsets and place on the floor, materials, blocks). The exploded views and the floor layout are animate.py's own."""
import sys, os, re, json, gzip, math, argparse, importlib
import numpy as np
import bpy
from mathutils.bvhtree import BVHTree
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import types
import director as D
# animate.py runs its main() when imported (and writes build/labels.json): take its functions without that last line
A = types.ModuleType("animate_functions")
A.__file__ = os.path.join(os.path.dirname(os.path.abspath(__file__)), "animate.py")
_src = open(A.__file__).read().rstrip()
assert _src.endswith("\nmain()"), "animate.py no longer ends with main()"
exec(compile(_src[:-len("main()")], A.__file__, "exec"), A.__dict__)

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--tris", type=float, default=700e3)
ap.add_argument("--fine", type=float, default=0.003)       # how far a light mesh may stand off the full one, as a share of its middle size
a = ap.parse_args(sys.argv[sys.argv.index("--") + 1:])
W = importlib.import_module(f"{D.CAR_NAME}.webpage")
D.LAY_FLAT = (*getattr(D, "LAY_FLAT", ()), *getattr(W, "LAY_FLAT", ()))       # parts to lay on their flat side, see animate.py
os.makedirs(a.out, exist_ok=True)

for name, (to, like) in getattr(W, "MOVE", {}).items():      # a piece that stays with another part on the page, painted like the object `like`
    ob = bpy.data.objects[name]; at = ob.matrix_world.copy(); ob.parent = bpy.data.objects["ASM_" + to]; ob.matrix_world = at
    if like: ob.material_slots[0].material = bpy.data.objects[like].material_slots[0].material
nodes = A.load_nodes()
acts = A.make_acts(nodes)
A.layout(acts)
D.EXPLODE_CLEAR = True
order = [r for act in acts for r in act["roots"]]
off = {}
for act in acts:
    for r in act["roots"]:
        if not r.children:
            continue
        o = A.explode_offsets(r)
        R = A.unit_radius(r)
        Rx = max((o[c.key] + c.loc0).length + A.unit_radius(c) for c in r.children)
        lim = 2.1 * R
        if Rx > lim:
            k = max(0.15, (lim - R) / max(1e-6, Rx - R))
            o = {q: v * k for q, v in o.items()}
        A.clear_explosion(r, o)
        if act.get("stack"):
            A.stack_explosion(r, o, act["stack"])
        off.update(o)

# ---- geometry
# every mesh as the renderer sees it (bevels and all); the scene is then emptied, so each simplification takes milliseconds
from mathutils import Matrix
dg = bpy.context.evaluated_depsgraph_get()
src = {}
for key_, n in nodes.items():
    src[key_] = []
    for m in n.meshes:
        me = bpy.data.meshes.new_from_object(m.evaluated_get(dg), depsgraph=dg)
        me.calc_loop_triangles()
        if len(me.loop_triangles):
            src[key_].append((m.name, me, m.matrix_world.copy(), sorted(m.dimensions), [q.material for q in m.material_slots] or [None]))
cnt = [len(x[1].loop_triangles) for l in src.values() for x in l]
def budget(t, k):                      # small parts stay whole, heavy ones give the most
    return t if t < 260 else 260 + (t - 260) * k
lo, hi = 0.02, 1.0
for _ in range(30):
    k = (lo + hi) / 2
    if sum(budget(t, k) for t in cnt) > a.tris: hi = k
    else: lo = k
print(f"[web] {sum(cnt)} triangles in the model, keep {k:.2f} of what is above 260 in a part")

def tris(me):                          # vertices, triangles, their loops, corner normals, materials
    me.calc_loop_triangles()
    T, V, L = len(me.loop_triangles), len(me.vertices), len(me.loops)
    co = np.empty(V * 3, np.float32); me.vertices.foreach_get("co", co)
    tv = np.empty(T * 3, np.int32); me.loop_triangles.foreach_get("vertices", tv)
    tl = np.empty(T * 3, np.int32); me.loop_triangles.foreach_get("loops", tl)
    mi = np.empty(T, np.int32); me.loop_triangles.foreach_get("material_index", mi)
    cn = np.empty(L * 3, np.float32); me.corner_normals.foreach_get("vector", cn)
    return co.reshape(-1, 3), tv.reshape(-1, 3), cn.reshape(-1, 3)[tl].reshape(-1, 3, 3), mi
unit = lambda v: v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-12)
def drift(A, ta, B, tb):               # how far two versions of a mesh stand apart: nearly all of it, and the worst point
    pick = lambda q, n=900: q[::max(1, len(q) // n)].tolist()
    e = [tb.find_nearest(v)[3] or 0 for v in pick(A[0])]
    c = B[0][B[1]]
    for q in (c.mean(1), (c[:, 0] + c[:, 1]) / 2, (c[:, 1] + c[:, 2]) / 2):
        e += [ta.find_nearest(v)[3] or 0 for v in pick(q)]
    return float(np.percentile(e, 98)), max(e)
def shade(A, ta, B, lift):
    """Normals for the light mesh B, read off the full mesh A: highlights stay where they were."""
    co, tv, own, _ = B; c = co[tv]; f = np.cross(c[:, 1] - c[:, 0], c[:, 2] - c[:, 0]); ar = np.linalg.norm(f, axis=1) + 1e-12; f = unit(f)
    q = c + 0.08 * (c.mean(1, keepdims=True) - c) + lift * f[:, None]
    hit = [ta.find_nearest(v) for v in q.reshape(-1, 3).tolist()]
    i = np.array([h[2] for h in hit]); at = np.array([h[0][:] for h in hit], np.float32)
    t = A[0][A[1]][i]; e0, e1, r = t[:, 1] - t[:, 0], t[:, 2] - t[:, 0], at - t[:, 0]
    d = lambda x, y: (x * y).sum(-1)
    a0, a1, a2, r0, r1 = d(e0, e0), d(e0, e1), d(e1, e1), d(r, e0), d(r, e1); z = np.maximum(a0 * a2 - a1 * a1, 1e-20)
    v, w = np.clip((a2 * r0 - a1 * r1) / z, 0, 1), np.clip((a0 * r1 - a1 * r0) / z, 0, 1)
    b = np.stack([np.clip(1 - v - w, 0, 1), v, w], -1)
    n = unit((A[2][i] * b[..., None]).sum(1)); fc = np.repeat(f, 3, 0); g = unit(np.cross(e0, e1))
    own = own.reshape(-1, 3)
    n = np.where((d(n, fc) > 0.2)[:, None] & (d(g, fc) > 0.35)[:, None], n, own)
    # corners that meet smoothly at a vertex share one normal, unless the full mesh has a crease there
    key = np.concatenate([tv.reshape(-1, 1), np.round(own * 200)], 1).astype(np.int32)
    _, grp = np.unique(key, axis=0, return_inverse=True); grp = grp.ravel()
    mean = np.zeros((grp.max() + 1, 3)); np.add.at(mean, grp, n * np.repeat(ar, 3)[:, None]); mean = unit(mean)[grp]      # flats outweigh the ribs on them
    ok = np.ones(grp.max() + 1, bool); np.logical_and.at(ok, grp, d(mean, n) > 0.93)
    return np.where(ok[grp][:, None], mean, n).reshape(-1, 3, 3).astype(np.float32)
BAR = np.array([[1/3, 1/3, 1/3], [.7, .15, .15], [.15, .7, .15], [.15, .15, .7], [.46, .46, .08], [.08, .46, .46], [.46, .08, .46]], np.float32)
def astray(A, ta, B, N, strict=1):
    """True if highlights moved (3% of the surface, or one big triangle, over 20 degrees off) or colours crossed their border."""
    c = B[0][B[1]]; ar = np.linalg.norm(np.cross(c[:, 1] - c[:, 0], c[:, 2] - c[:, 0]), axis=1)
    big = np.argsort(-ar)[:900]; q = np.einsum("wk,tkx->twx", BAR, c[big]); n = unit(np.einsum("wk,tkx->twx", BAR, N[big]))
    hit = [ta.find_nearest(v) for v in q.reshape(-1, 3).tolist()]; i = np.array([h[2] for h in hit]); ar = ar[big]; all_ = ar.sum()
    # the nearest triangle's own three corner normals: a point beside an edge may match any of them
    off = np.einsum("pkx,px->pk", A[2][i], n.reshape(-1, 3)).max(1).reshape(len(big), -1) < 0.94
    lost = (A[3][i].reshape(len(big), -1) != B[3][big][:, None]).mean(1)
    return (off.mean(1) * ar).sum() > 0.03 * strict * all_ or (off.mean(1) * ar).max() > 0.004 * strict * all_ or (lost * ar).sum() > 0.004 * all_
for o in list(bpy.context.scene.collection.all_objects): bpy.data.objects.remove(o)
saved = []
def light(name, me0, size, scale):
    """The mesh with as few triangles as its share allows, and more where fewer would change its shape:
    the black backing of the Land Cruiser badge once came out as torn spikes, round bores as hexagons."""
    A = tris(me0); t = len(A[1]); want = first = budget(t, k) / t; fine = bool(re.search(getattr(W, "FINE", "$^"), name))
    if fine: want = min(1, 3 * want)
    if want >= 0.97 or re.search(getattr(W, "WHOLE", "$^"), name): return A             # WHOLE: flat panels with points added for even shading
    ta = BVHTree.FromPolygons(A[0].tolist(), A[1].tolist())
    o = bpy.data.objects.new("light", me0); bpy.context.scene.collection.objects.link(o)
    o.modifiers.new("w", "TRIANGULATE"); d = o.modifiers.new("d", "DECIMATE"); d.use_collapse_triangulate = True
    tol = min(0.0008, max(0.0001, a.fine * size[1])) * (0.35 if fine else 1) / scale
    while True:
        d.ratio = want; g = bpy.context.evaluated_depsgraph_get()
        me = bpy.data.meshes.new_from_object(o.evaluated_get(g), depsgraph=g); me.set_sharp_from_angle(angle=math.radians(35))
        B = tris(me); bpy.data.meshes.remove(me)
        most, worst = drift(A, ta, B, BVHTree.FromPolygons(B[0].tolist(), B[1].tolist()))
        if most <= tol and worst <= 2.5 * tol:
            N = shade(A, ta, B, 0.0003 / scale)
            if not astray(A, ta, B, N, 0.25 if fine else 1): break
        want *= 1.4
        if want > 0.8: B = None; break
    bpy.data.objects.remove(o)
    if want > first: saved.append((int(t * (min(want, 1) - first)), name, t, round(first, 2), round(min(want, 1), 2)))
    return A if B is None else (B[0], B[1], N, B[3])

mats, mat_i = [], {}
def material(m):
    if m.name in mat_i: return mat_i[m.name]
    b = next((n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None) if m.node_tree else None
    g = lambda s, d: (b.inputs[s].default_value if b and s in b.inputs else d)
    c = g("Base Color", (0.5, 0.5, 0.5, 1))
    rec = dict(n=m.name, c=[round(v, 4) for v in list(c)[:3]], m=round(g("Metallic", 0.0), 3), r=round(g("Roughness", 0.5), 3), k=round(g("Coat Weight", 0.0), 3),
               a=round(g("Alpha", 1.0), 3), t=round(g("Transmission Weight", 0.0), 3), e=round(g("Emission Strength", 0.0), 3), linked=bool(b and b.inputs["Base Color"].is_linked))
    if "glass" in m.name or "lens" in m.name: rec["glass"] = 1
    mat_i[m.name] = len(mats); mats.append(rec)
    return mat_i[m.name]

buf, blocks, pos, ntri, nvert = [], [], 0, 0, 0
def put(arr):
    global pos
    b = arr.tobytes(); pad = -len(b) % 4
    buf.append(b + b"\0" * pad); at = pos; pos += len(b) + pad
    return at

keys = [n.key for r in order for n in r.subtree()]
kid = {k_: i for i, k_ in enumerate(keys)}
for key in keys:
    n = nodes[key]
    by = {}
    for name, me0, mw, size, slots in src[key]:
        co, tv, cn, mi = light(name, me0, size, max(abs(x) for x in mw.to_scale()))
        M = np.array(mw); co = co @ M[:3, :3].T + M[:3, 3] - np.array(n.c0)
        cn = unit(cn @ np.linalg.inv(M[:3, :3]))
        for s in np.unique(mi):
            mt = slots[min(s, len(slots) - 1)]
            if mt is None: continue
            l = mi == s
            by.setdefault(material(mt), []).append((co[tv[l].ravel()], cn[l].reshape(-1, 3)))
    for mt, parts in by.items():
        P = np.concatenate([p for p, _ in parts]); N = np.concatenate([q for _, q in parts])
        lo3 = P.min(0); ext = float(max((P.max(0) - lo3).max(), 1e-6))
        q = np.round((P - lo3) / ext * 65535).astype(np.uint16); nn = np.round(N * 127).astype(np.int8)
        rows = np.zeros(len(P), dtype=[("p", "<u2", 3), ("n", "i1", 3)]); rows["p"] = q; rows["n"] = nn
        u, inv = np.unique(rows.view("V9"), return_inverse=True)
        u = u.view(rows.dtype); idx = inv.reshape(-1, 3)
        idx = idx[(idx[:, 0] != idx[:, 1]) & (idx[:, 1] != idx[:, 2]) & (idx[:, 0] != idx[:, 2])]
        # vertices in the order of their first use: packs better and draws faster
        flat = idx.ravel(); _, first = np.unique(flat, return_index=True); seq = flat[np.sort(first)]
        re_ = np.empty(len(u), np.int64); re_[seq] = np.arange(len(seq)); u = u[seq]; idx = re_[idx]
        big = len(u) > 65535
        vp = np.zeros((len(u), 4), np.uint16); vp[:, :3] = u["p"]; vn = np.zeros((len(u), 4), np.int8); vn[:, :3] = u["n"]
        blocks.append([kid[key], mt, len(u), idx.size, put(vp), put(vn), put(idx.ravel().astype(np.uint32 if big else np.uint16)), int(big),
                       [round(float(v), 5) for v in lo3], round(ext / 65535, 12)])
        ntri += len(idx); nvert += len(u)

saved.sort(reverse=True)
print(f"[web] {len(saved)} meshes kept finer than their share, +{sum(x[0] for x in saved)} triangles; most:", saved[:25])
r4 = lambda v: [round(float(x), 4) for x in v]
off.update({k_: v for k_, v in getattr(W, "SPREAD", {}).items() if k_ in nodes})
steps = [[r.key for r in act["roots"]] for act in acts]
APART = getattr(W, "APART", ())                          # inner parts that are units of their own on the page: they come off at another time than what they belong to
if APART: steps.append(list(APART))
if hasattr(W, "PLAN"):                                    # the car's own full order for the page
    assert sorted(k_ for s_ in W.PLAN for k_ in s_) == sorted(k_ for s_ in steps for k_ in s_), set(k_ for s_ in W.PLAN for k_ in s_) ^ set(k_ for s_ in steps for k_ in s_)
    steps = W.PLAN
for what, at in getattr(W, "STEPS", []):
    l = what if isinstance(what, list) else [what]
    steps = [[k_ for k_ in s_ if k_ not in l] for s_ in steps]; i_ = next(i for i, s_ in enumerate(steps) if at in s_)
    if l is what: steps.insert(i_, l)
    else: steps[i_] += l
steps = [s_ for s_ in steps if s_]; step_of = {k_: i for i, s_ in enumerate(steps) for k_ in s_}
asm = []
for act in acts:
    for r in act["roots"]:
        act_i = step_of[r.key]
        for n in r.subtree():
            info = W.facts(n.key, n.info)
            q = n.QF
            asm.append(dict(k=n.key, l=W.label(n.key, n.label), h=W.words(n.key), g=n.group, p=kid[n.parent.key] if n.parent and n.key not in APART else -1, info=info, c=W.code(n.key), w=W.note(n.key), n=len(n.meshes), o=r4(n.c0),
                            x=r4(off.get(n.key, (0, 0, 0)) if n.key not in APART else (0, 0, 0)), d=r4(n.out) if n.out is not None else [0, 0, 1], f=r4(n.PF), q=[round(q.x, 5), round(q.y, 5), round(q.z, 5), round(q.w, 5)], s=step_of[n.key] if n.key in APART else act_i))
            if hasattr(W, "torque") and W.torque(n.key): asm[-1]["tq"] = W.torque(n.key)
            if n.key in getattr(W, "ORDER", {}): asm[-1]["j"] = W.ORDER[n.key]
            elif hasattr(W, "PLAN") and (not n.parent or n.key in APART): asm[-1]["j"] = steps[asm[-1]["s"]].index(n.key)
assert [x["k"] for x in asm] == keys
raw = b"".join(buf)
# the file holds differences from vertex to vertex, low and high bytes apart: gzip packs that far better (unpack() in the page undoes it)
enc = []
def planes(q): b_ = q.astype(np.uint32); return [((b_ >> s) & 255).astype(np.uint8).tobytes() for s in (0, 8, 16)]
for _, _, nv, ni, ap, an, ai, big, _, _ in blocks:
    p_ = np.frombuffer(raw, np.uint16, nv * 4, ap).reshape(-1, 4)[:, :3].astype(np.int32); n_ = np.frombuffer(raw, np.int8, nv * 4, an).reshape(-1, 4)[:, :3].astype(np.int32)
    for c in range(3): enc += planes(np.diff(p_[:, c], prepend=0) & 65535)[:2]
    for c in range(3): enc.append((np.diff(n_[:, c], prepend=0) & 255).astype(np.uint8).tobytes())
    i_ = np.frombuffer(raw, np.uint32 if big else np.uint16, ni, ai).astype(np.int64)
    top = np.maximum.accumulate(np.concatenate([[-1], i_[:-1]])) + 1          # the next unused vertex: 0 means "a new one"
    assert (top >= i_).all(); enc += planes(top - i_)
gz = gzip.compress(b"".join(enc), 9)
open(os.path.join(a.out, "car.bin"), "wb").write(gz)
json.dump(dict(parts=asm, stands=getattr(W, "STANDS", None), same=[[x.strip(), k] for k, v in W.SAME.items() for x in v.split(",")], mats=mats, blocks=blocks, bytes=len(raw), gz=len(gz)), open(os.path.join(a.out, "car.json"), "w"), ensure_ascii=False, separators=(",", ":"))
print(f"[web] {ntri} triangles, {nvert} vertices, {len(blocks)} blocks, {len(mats)} materials, {len(asm)} parts; raw {len(raw)/1e6:.1f} MB")
