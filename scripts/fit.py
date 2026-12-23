"""Does the assembled car go together? Static check of a built model.

    blender -b build/<car>.blend --factory-startup -P scripts/fit.py -- [--min 8] [--across units|tops|all]
            [--keys a,b] [--json out.json]

Lists pairs of parts that run through each other, with how deep (mm): vertices of one mesh
that lie inside the other, measured to its surface. --across says which pairs are looked at:
    units : parts of different modules (key prefixes: chassis, wheel, ax, eng, trn, anc, int, body) [default]
    tops  : parts of different top-level assemblies
    all   : every pair of parts
Also lists every part that reaches below the floor (z < -1 mm) and the top-level keys present.
Bolts in holes and flanges face to face touch without depth, so they stay under --min.
"""
import sys
import json
import argparse

import bpy
import numpy as np
from mathutils.bvhtree import BVHTree


def unit_of(key):
    k = key.split("_")[0]
    return {"bumper": "chassis", "fuel": "chassis"}.get(k, k)


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--min", type=float, default=8.0, help="mm; report pairs that are at least this deep in each other")
    ap.add_argument("--across", default="units")
    ap.add_argument("--keys", default="", help="only pairs that involve these top-level keys (comma list, prefixes ok)")
    ap.add_argument("--json", default="")
    ap.add_argument("--top", type=int, default=60)
    a = ap.parse_args(argv)
    dg = bpy.context.evaluated_depsgraph_get()
    parts = []
    for ob in bpy.data.objects:
        if ob.type != "MESH" or "asm" not in ob:
            continue
        em = ob.parent
        top = em
        while top.parent is not None:
            top = top.parent
        ev = ob.evaluated_get(dg)
        me = ev.to_mesh()
        mw = ob.matrix_world
        vs = [mw @ v.co for v in me.vertices]
        ps = [tuple(p.vertices) for p in me.polygons]
        ev.to_mesh_clear()
        if not ps:
            continue
        V = np.array([tuple(v) for v in vs])
        parts.append(dict(name=ob.name, asm=ob["asm"], top=top.name[4:], unit=unit_of(top.name[4:]),
                          vs=vs, bvh=BVHTree.FromPolygons(vs, ps), lo=V.min(0), hi=V.max(0)))
    tops = sorted({p["top"] for p in parts})
    print(f"[fit] {len(parts)} parts in {len(tops)} top-level assemblies")
    print("[fit] top-level keys:", ", ".join(tops))
    low = sorted(((p["lo"][2], p["name"], p["top"]) for p in parts if p["lo"][2] < -0.001))
    for z, n, t in low[:40]:
        print(f"[fit] BELOW FLOOR {z * 1000:7.1f} mm  {n}  ({t})")
    want = [k for k in a.keys.split(",") if k]
    field = {"units": "unit", "tops": "top", "all": "name"}[a.across]
    order = sorted(range(len(parts)), key=lambda i: parts[i]["lo"][0])
    found = []

    def depth(p, q):
        """Deepest vertex of p inside q (m)."""
        d = 0.0
        for v in p["vs"]:
            if not (q["lo"][0] <= v.x <= q["hi"][0] and q["lo"][1] <= v.y <= q["hi"][1]
                    and q["lo"][2] <= v.z <= q["hi"][2]):
                continue
            loc, nor, _, dist = q["bvh"].find_nearest(v)
            if loc is not None and dist > d and (v - loc).dot(nor) < 0:
                # inside only if a ray along the normal's opposite does not leave through a back face first
                hit = q["bvh"].ray_cast(v, -nor)
                if hit[0] is not None:
                    d = dist
        return d

    for ii, i in enumerate(order):
        p = parts[i]
        for j in order[ii + 1:]:
            q = parts[j]
            if q["lo"][0] > p["hi"][0]:
                break
            if p[field] == q[field]:
                continue
            if (p["lo"] > q["hi"]).any() or (q["lo"] > p["hi"]).any():
                continue
            if want and not any(p["top"].startswith(k) or q["top"].startswith(k) for k in want):
                continue
            if not p["bvh"].overlap(q["bvh"]):
                continue
            d = max(depth(p, q), depth(q, p))
            if d * 1000 >= a.min:
                found.append((d, p, q))
    found.sort(key=lambda x: -x[0])
    by = {}
    for d, p, q in found:
        k = tuple(sorted((p["top"], q["top"])))
        by.setdefault(k, []).append((d, p["name"], q["name"]))
    print(f"[fit] {len(found)} pairs of parts at least {a.min:.0f} mm into each other, "
          f"between {len(by)} pairs of assemblies")
    for k, lst in sorted(by.items(), key=lambda kv: -kv[1][0][0])[:a.top]:
        ex = ", ".join(f"{n1} x {n2} {d * 1000:.0f}" for d, n1, n2 in lst[:3])
        print(f"[fit] {k[0]} x {k[1]}: {len(lst)} pairs, worst {lst[0][0] * 1000:.0f} mm  ({ex})")
    if a.json:
        with open(a.json, "w") as f:
            json.dump(dict(tops=tops, below=[(n, t, float(z)) for z, n, t in low],
                           pairs=[(p["top"], q["top"], p["name"], q["name"], float(d)) for d, p, q in found]), f, indent=1)


main()
