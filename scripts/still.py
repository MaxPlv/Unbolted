"""Beauty still of the built car in the car park.

    blender -b build/defender.blend --factory-startup? (no: pass the .blend first)
    blender -b build/defender.blend -P scripts/still.py -- --out renders/beauty --shots hero,side
                                                       [--res 1920x1080] [--samples 128]
"""
import sys
import os
import argparse

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import bpy  # noqa: E402
import garage  # noqa: E402

SHOTS = {
    # name: (camera location, look-at target, lens mm)
    "hero":   ((-4.9, -4.3, 1.25), (1.05, 0.0, 0.92), 50),
    "low":    ((-4.6, -2.6, 0.45), (0.9, 0.0, 0.95), 35),
    "side":   ((1.2, -7.4, 1.15), (1.25, 0.0, 0.98), 55),
    "rear":   ((6.6, -3.9, 1.6), (1.6, 0.0, 0.95), 50),
    "front":  ((-6.6, 0.0, 1.05), (1.0, 0.0, 0.98), 60),
    "top":    ((-2.2, -3.6, 4.6), (1.3, 0.0, 0.7), 35),
    "detail": ((-2.3, -1.75, 1.2), (-0.45, -0.45, 0.95), 70),
}


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="renders/beauty")
    ap.add_argument("--shots", default="hero")
    ap.add_argument("--res", default="1920x1080")
    ap.add_argument("--samples", type=int, default=128)
    ap.add_argument("--exposure", type=float, default=-0.35)
    ap.add_argument("--light", type=float, default=1.0)
    a = ap.parse_args(argv)
    scene = bpy.context.scene
    garage.build(scene, light_scale=a.light)
    w, h = (int(v) for v in a.res.split("x"))
    garage.setup_render(scene, (w, h), a.samples)
    scene.view_settings.exposure = a.exposure
    scene.render.image_settings.file_format = "PNG"
    out = a.out if os.path.isabs(a.out) else os.path.join(ROOT, a.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    for s in a.shots.split(","):
        loc, tgt, lens = SHOTS[s]
        if scene.camera:
            bpy.data.objects.remove(scene.camera)
        garage.add_camera(scene, loc, tgt, lens, fstop=5.6)
        scene.render.filepath = f"{out}_{s}.png"
        bpy.ops.render.render(write_still=True)
        print("[still] wrote", scene.render.filepath)


main()
