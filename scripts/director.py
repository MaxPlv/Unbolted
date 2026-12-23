"""The episode script of the car being worked on. Import this as before (`import director as D`):
it finds the car and hands out the names of scripts/<car>/episode.py, which itself builds on
director_base.py.

The car is, in this order: `--car <name>` on the command line, the CAR environment variable,
the name build.py stored in the model (.blend scene property "car"), else "defender".
"""
import os
import sys
import importlib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def _car():
    if "--car" in sys.argv[:-1]:
        return sys.argv[sys.argv.index("--car") + 1]
    if os.environ.get("CAR"):
        return os.environ["CAR"]
    try:
        import bpy
        return bpy.context.scene.get("car") or "defender"
    except Exception:
        return "defender"


CAR_NAME = _car()
_ep = importlib.import_module(CAR_NAME + ".episode")
globals().update({k: v for k, v in vars(_ep).items() if not k.startswith("_")})
