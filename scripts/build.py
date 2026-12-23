"""Build the model of a car from its package scripts/<car>/ (spec.py + one module per unit).

    blender -b -P scripts/build.py -- [--car defender] [--only chassis,wheels] [--out build/<car>.blend]
                                      [--preview renders/x] [--views 3q,side] [--res 1600x1000]
                                      [--samples 64] [--nofloor]
                                      [--solo keys] [--hide keys] [--focus keys] [--explode 0.5]

--car      : package name; the model remembers it, so animate.py needs no flag
--only     : comma list of modules (default: all that exist)
--preview  : render auto-framed studio stills '<prefix>_<view>.png' after building
"""
import sys
import os
import importlib
import argparse

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import bpy  # noqa: E402
from carkit import lib, mats, studio  # noqa: E402

MODULES = ["chassis", "wheels", "axles", "engine", "transmission", "ancillaries", "interior", "body"]


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--car", default="defender")
    ap.add_argument("--only", default="")
    ap.add_argument("--out", default="")
    ap.add_argument("--preview", default="")
    ap.add_argument("--views", default="3q")
    ap.add_argument("--res", default="1600x1000")
    ap.add_argument("--samples", type=int, default=64)
    ap.add_argument("--nofloor", action="store_true")
    ap.add_argument("--focus", default="", help="frame only these assembly keys (and children)")
    ap.add_argument("--hide", default="", help="hide these assembly keys (and children)")
    ap.add_argument("--solo", default="", help="render only these assembly keys (and children)")
    ap.add_argument("--explode", type=float, default=0.0,
                    help="push every assembly along its 'out' direction by this factor")
    a = ap.parse_args(argv)

    car = a.car
    spec = importlib.import_module(car + ".spec")
    lib.COLLECTION = getattr(spec, "COLLECTION", car.capitalize())
    mats.PALETTE.update(getattr(spec, "PALETTE", {}))      # the car's own paint
    lib.reset_scene()
    bpy.context.scene["car"] = car
    names = [n for n in a.only.split(",") if n] or getattr(spec, "MODULES", MODULES)
    for n in names:
        try:
            mod = importlib.import_module(car + "." + n)
        except ModuleNotFoundError as e:
            if e.name == car + "." + n:
                print(f"[build] module {n} not written yet, skipping")
                continue
            raise
        mod.build()
        print(f"[build] {n}: ok")
    lib.finish_all()
    print(f"[build] {len(lib.ASSEMBLIES)} assemblies, "
          f"{sum(len(x.parts) for x in lib.ASSEMBLIES)} parts")
    if a.out:
        out = os.path.join(ROOT, a.out) if not os.path.isabs(a.out) else a.out
        os.makedirs(os.path.dirname(out), exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=out)
        lib.export_registry(os.path.splitext(out)[0] + "_parts.json")
    def tree(keys):
        want = [x for x in lib.ASSEMBLIES if x.key in keys]
        res = []
        while want:
            x = want.pop()
            res.append(x)
            want += x.children()
        return res

    def meshes(asms):
        return [p for x in asms for p in x.parts]

    if a.explode:
        from mathutils import Vector
        for x in lib.ASSEMBLIES:
            ref = x.parent
            size = max((ref.hi - ref.lo)) if ref else 2.0
            if x.out:
                d = Vector(x.out).normalized()
            else:
                d = x.center - (ref.center if ref else Vector((1.2, 0, 0.9)))
                d = d.normalized() if d.length > 1e-4 else Vector((0, 0, 1))
            x.empty.location = x.empty.location + d * size * a.explode
    if a.hide:
        for ob in meshes(tree(a.hide.split(","))):
            ob.hide_render = True
    if a.solo:
        keep = set(meshes(tree(a.solo.split(","))))
        for x in lib.ASSEMBLIES:
            for ob in x.parts:
                if ob not in keep:
                    ob.hide_render = True
    bpy.context.view_layer.update()
    if a.preview:
        pre = os.path.join(ROOT, a.preview) if not os.path.isabs(a.preview) else a.preview
        os.makedirs(os.path.dirname(pre), exist_ok=True)
        w, h = (int(v) for v in a.res.split("x"))
        focus = meshes(tree(a.focus.split(","))) if a.focus else None
        if focus:
            focus = [o for o in focus if not o.hide_render]
        studio.render_views(pre, a.views.split(","), res=(w, h), samples=a.samples,
                            floor=not a.nofloor, objs=focus)


main()
