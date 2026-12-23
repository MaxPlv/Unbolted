"""Light model for the interactive page.

    blender -b build/fj40_web.blend --factory-startup -P scripts/web_export.py -- --out web/fj40

Writes car.bin (gzip: quantised vertices and triangles, one block per assembly and material) and car.json (assemblies with their names,
tree, exploded offsets and place on the floor, materials, blocks). The exploded views and the floor layout are animate.py's own."""
import sys, os, json, gzip, math, argparse, importlib
import numpy as np
import bpy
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
ap.add_argument("--tris", type=float, default=850e3)
a = ap.parse_args(sys.argv[sys.argv.index("--") + 1:])
W = importlib.import_module(f"{D.CAR_NAME}.webpage")
os.makedirs(a.out, exist_ok=True)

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
total = sum(sum(len(p.vertices) - 2 for p in m.data.polygons) for n in nodes.values() for m in n.meshes)
def budget(t, k):                      # small parts stay whole, heavy ones give the most
    return t if t < 260 else 260 + (t - 260) * k
cnt = [sum(len(p.vertices) - 2 for p in m.data.polygons) for n in nodes.values() for m in n.meshes]
lo, hi = 0.02, 1.0
for _ in range(30):
    k = (lo + hi) / 2
    if sum(budget(t, k) for t in cnt) > a.tris: hi = k
    else: lo = k
print(f"[web] {total} triangles in the model, keep {k:.2f} of what is above 260 in a part")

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
    for m in n.meshes:
        t = sum(len(p.vertices) - 2 for p in m.data.polygons)
        if t == 0: continue
        md = m.modifiers.new("w", "TRIANGULATE")
        want = budget(t, k) / t
        if want < 0.97:
            d = m.modifiers.new("d", "DECIMATE"); d.ratio = want; d.use_collapse_triangulate = True
        dg = bpy.context.evaluated_depsgraph_get()
        me = bpy.data.meshes.new_from_object(m.evaluated_get(dg), depsgraph=dg)
        me.set_sharp_from_angle(angle=math.radians(38))
        me.calc_loop_triangles()
        L = len(me.loops)
        co = np.empty(len(me.vertices) * 3, np.float32); me.vertices.foreach_get("co", co); co = co.reshape(-1, 3)
        M = np.array(m.matrix_world); co = co @ M[:3, :3].T + M[:3, 3] - np.array(n.c0)
        cn = np.empty(L * 3, np.float32); me.corner_normals.foreach_get("vector", cn); cn = cn.reshape(-1, 3) @ np.linalg.inv(M[:3, :3])
        cn /= np.maximum(np.linalg.norm(cn, axis=1, keepdims=True), 1e-9)
        lv = np.empty(L, np.int32); me.loops.foreach_get("vertex_index", lv)
        T = len(me.loop_triangles); tl = np.empty(T * 3, np.int32); me.loop_triangles.foreach_get("loops", tl)
        mi = np.empty(T, np.int32); me.loop_triangles.foreach_get("material_index", mi)
        slots = [s.material for s in m.material_slots] or [None]
        for s in np.unique(mi):
            mt = slots[min(s, len(slots) - 1)]
            if mt is None: continue
            l = tl.reshape(-1, 3)[mi == s].ravel()
            by.setdefault(material(mt), []).append((co[lv[l]], cn[l]))
        bpy.data.meshes.remove(me)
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

r4 = lambda v: [round(float(x), 4) for x in v]
asm = []
for act_i, act in enumerate(acts):
    for r in act["roots"]:
        for n in r.subtree():
            info = {W.us(p): W.us(str(v)) for p, v in n.info.items()}
            info.update(W.INFO.get(n.key, {}))
            q = n.QF
            asm.append(dict(k=n.key, l=W.us(n.label), g=n.group, p=kid[n.parent.key] if n.parent else -1, info=info, c=W.code(n.key), w=W.note(n.key), n=len(n.meshes), o=r4(n.c0),
                            x=r4(off.get(n.key, (0, 0, 0))), d=r4(n.out) if n.out is not None else [0, 0, 1], f=r4(n.PF), q=[round(q.x, 5), round(q.y, 5), round(q.z, 5), round(q.w, 5)], s=act_i))
assert [x["k"] for x in asm] == keys
raw = b"".join(buf)
gz = gzip.compress(raw, 9)
open(os.path.join(a.out, "car.bin"), "wb").write(gz)
json.dump(dict(parts=asm, mats=mats, blocks=blocks, bytes=len(raw), gz=len(gz)), open(os.path.join(a.out, "car.json"), "w"), ensure_ascii=False, separators=(",", ":"))
print(f"[web] {ntri} triangles, {nvert} vertices, {len(blocks)} blocks, {len(mats)} materials, {len(asm)} parts; raw {len(raw)/1e6:.1f} MB")
