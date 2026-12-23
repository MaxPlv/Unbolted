"""Find parts that pass through each other in an animated scene: exact triangles, every frame.

    blender -b build/shorts/engine.blend --factory-startup -P scripts/collide.py -- [--frames a:b]
            [--step 1] [--min 3] [--json out.json]

A pair of meshes counts only when they moved against each other (their relative placement is not
the one of the first frame) and their triangles intersect. Parts that touch or sit in each other
when assembled (bolts in holes, a glass in its frame) count only once they have moved more than
--apart from each other and still intersect: half out of its frame is wrong, just leaving it is not. Also lists meshes that go below the floor (z < -2 mm).
Prints each pair once, with the frames it lasts; runs of fewer than --min frames are dropped.
"""
import sys
import json
import argparse

import bpy
import numpy as np
from mathutils import Matrix
from mathutils.bvhtree import BVHTree


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", default="")
    ap.add_argument("--step", type=int, default=1)
    ap.add_argument("--min", type=int, default=2, help="drop runs shorter than this many frames")
    ap.add_argument("--json", default="")
    ap.add_argument("--floor", type=float, default=-0.002)
    ap.add_argument("--apart", type=float, default=0.06,
                    help="m; parts that touch when assembled count once they moved this far from each other")
    a = ap.parse_args(argv)
    sc = bpy.context.scene
    f0, f1 = (int(v) for v in a.frames.split(":")) if a.frames else (sc.frame_start, sc.frame_end)
    room = bpy.data.collections.get("Garage")
    room = set(room.all_objects) if room else set()
    obs = [o for o in sc.objects if o.type == "MESH" and o not in room and o.name != "floor"
           and len(o.data.polygons) and not o.hide_render]
    loc = {o.name: ([v.co.copy() for v in o.data.vertices], [tuple(p.vertices) for p in o.data.polygons])
           for o in obs}
    box = np.array([[tuple(c) for c in o.bound_box] for o in obs])          # N x 8 x 3, local
    print(f"[collide] {len(obs)} meshes, frames {f0}..{f1}")

    def world_boxes():
        mw = np.array([np.array(o.matrix_world) for o in obs])              # N x 4 x 4
        pts = np.einsum("nij,nkj->nki", mw[:, :3, :3], box) + mw[:, None, :3, 3]
        return mw, pts.min(1), pts.max(1)

    cache = {}

    def bvh(i, m, tag):
        k = (i, tag)
        if k not in cache:
            vs, ps = loc[obs[i].name]
            cache[k] = BVHTree.FromPolygons([m @ v for v in vs], ps)
        return cache[k]

    sc.frame_set(f0)
    mw0, _, _ = world_boxes()
    inv0 = np.linalg.inv(mw0)
    rest = {}                                                               # (i, j) -> touched at rest
    prev = mw0
    hits = {}
    under = {}
    for f in range(f0, f1 + 1, a.step):
        sc.frame_set(f)
        cache = {k: v for k, v in cache.items() if k[1] == "rest"}
        mw, lo, hi = world_boxes()
        moved = np.where(np.abs(mw - prev).max(axis=(1, 2)) > 1e-6)[0] if f > f0 else []
        prev = mw
        for i in moved:
            if lo[i, 2] < a.floor:
                under.setdefault(obs[i].name, []).append(f)
            ov = np.where((lo[i] <= hi).all(1) & (lo <= hi[i]).all(1))[0]
            for j in ov:
                if j == i or (j in moved and j < i):
                    continue
                # same relative placement as at the start: nothing new can touch
                rel = inv0[i] @ mw0[j]
                if np.abs(np.linalg.inv(mw[i]) @ mw[j] - rel).max() < 1e-5:
                    continue
                key = (min(i, j), max(i, j))
                if key not in rest:
                    rest[key] = bool(bvh(i, Matrix(mw0[i].tolist()), "rest").overlap(
                        bvh(j, Matrix(mw0[j].tolist()), "rest")))
                if rest[key]:
                    # parts that sit in each other when assembled may touch while close to that
                    # pose; once one has moved off by more than --apart they must be clear
                    d_rel = np.linalg.inv(mw[i]) @ mw[j] - rel
                    if np.abs(d_rel[:3, 3]).max() < a.apart:
                        continue
                if bvh(i, obs[i].matrix_world, f).overlap(bvh(j, obs[j].matrix_world, f)):
                    hits.setdefault(key, []).append(f)
    out = []
    for (i, j), fs in sorted(hits.items(), key=lambda kv: kv[1][0]):
        runs, s = [], fs[0]
        for p, q in zip(fs, fs[1:] + [None]):
            if q is None or q - p > a.step:
                runs.append((s, p))
                s = q
        runs = [r for r in runs if (r[1] - r[0]) // a.step + 1 >= a.min]
        if not runs:
            continue
        pi = obs[i].parent.name if obs[i].parent else "-"
        pj = obs[j].parent.name if obs[j].parent else "-"
        out.append(dict(a=obs[i].name, a_unit=pi, b=obs[j].name, b_unit=pj, frames=runs))
        print(f"[collide] {obs[i].name} ({pi})  x  {obs[j].name} ({pj}): "
              + ", ".join(f"{r[0]}-{r[1]}" for r in runs))
    for name, fs in under.items():
        print(f"[collide] under the floor: {name} frames {fs[0]}..{fs[-1]} ({len(fs)})")
    print(f"[collide] {len(out)} pairs pass through each other, {len(under)} meshes under the floor")
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(dict(pairs=out, under={k: v for k, v in under.items()}), fh, indent=1)


main()
