"""Parts of the assembled model that sit inside each other: static check, no animation.

    blender -b build/<car>.blend --factory-startup -P scripts/overlaps.py -- [--depth 4] [--only a,b] [--json out.json]

For every two meshes of different assemblies whose triangles cross, measures how deep the points of one lie
inside the other (mm). --depth: shallower contacts (a bolt in its hole, a seal on its frame) are not listed.
--only: list only pairs where one side's assembly key starts with one of these prefixes.
Exact triangles after modifiers. Thin open shells have no inside: for them only the crossing is reported (depth 0,
shown with --open)."""
import argparse
import json
import sys

import bpy
from mathutils.bvhtree import BVHTree

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
ap = argparse.ArgumentParser()
ap.add_argument("--depth", type=float, default=4.0)
ap.add_argument("--only", default="")
ap.add_argument("--open", action="store_true")
ap.add_argument("--json", default="")
a = ap.parse_args(argv)
only = tuple("ASM_" + x.removeprefix("ASM_") for x in a.only.split(",") if x)      # assembly empties are named ASM_<key>
dg = bpy.context.evaluated_depsgraph_get()
M = []
for o in bpy.data.objects:
    if o.type != "MESH" or o.hide_render:
        continue
    k = o.parent
    while k is not None and k.type != "EMPTY":
        k = k.parent
    ev = o.evaluated_get(dg)
    me = ev.to_mesh()
    me.calc_loop_triangles()
    mw = o.matrix_world
    v = [mw @ p.co for p in me.vertices]
    t = [tuple(q.vertices) for q in me.loop_triangles]
    ev.to_mesh_clear()
    if not t:
        continue
    lo = [min(p[i] for p in v) for i in range(3)]
    hi = [max(p[i] for p in v) for i in range(3)]
    M.append([k.name if k else "-", o.name, v, t, lo, hi, None])


def tree(m):
    if m[6] is None:
        m[6] = BVHTree.FromPolygons(m[2], m[3])
    return m[6]


def deepest(p, q):
    """Deepest point of p inside q (m), and where."""
    best, at = 0.0, None
    lo, hi = q[4], q[5]
    bv = tree(q)
    pts = [v for v in p[2] if all(lo[i] < v[i] < hi[i] for i in range(3))]
    for v in pts[:: max(1, len(pts) // 1500)]:
        c, n, _, d = bv.find_nearest(v)
        if c is None or d <= best or d < 1e-6 or (v - c).dot(n) >= 0:
            continue
        # inside only if rays in two directions cross the surface an odd number of times
        ok = 0
        for r in ((0.577, 0.211, 0.789), (-0.301, 0.905, -0.301)):
            cnt, s = 0, v.copy()
            from mathutils import Vector
            r = Vector(r).normalized()
            for _ in range(60):
                h = bv.ray_cast(s, r)
                if h[0] is None:
                    break
                cnt += 1
                s = h[0] + r * 1e-5
            ok += cnt % 2
        if ok == 2:
            best, at = d, v
    return best, at


if only and not any(m[0].startswith(only) for m in M):
    sys.exit(f"--only {a.only}: no assembly key starts with this")
M.sort(key=lambda m: m[4][0])
out = []
for i, p in enumerate(M):
    for q in M[i + 1:]:
        if q[4][0] > p[5][0]:
            break
        if p[0] == q[0] or any(p[4][k] > q[5][k] or q[4][k] > p[5][k] for k in (1, 2)):
            continue
        if only and not (p[0].startswith(only) or q[0].startswith(only)):
            continue
        n = len(tree(p).overlap(tree(q)))
        if not n:
            continue
        d, at = max((deepest(p, q), deepest(q, p)), key=lambda x: x[0])
        if d * 1000 >= a.depth or (a.open and d == 0):
            out.append((round(d * 1000, 1), p[0], p[1], q[0], q[1], n, [round(c, 3) for c in at] if at else None))
out.sort(key=lambda r: -r[0])
for r in out:
    print("OVER %6.1f mm  %s:%s  x  %s:%s  (%d)  at %s" % r)
print(f"OVER total {len(out)} pairs deeper than {a.depth} mm, {len(M)} meshes")
if a.json:
    json.dump(out, open(a.json, "w"), indent=0)
