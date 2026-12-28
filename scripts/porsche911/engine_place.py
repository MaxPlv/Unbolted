"""Porsche 911 SC, engine and gearbox: from their own frame into the car.

The engine modules are written in one frame of their own (spec.Z_CRANK, X_BELL, CYL_X ...), in which the photographs of the underside were
measured. In the car this frame stands spec.POWER_SHIFT away and is turned nose down by spec.POWER_TILT, see the notes in spec.py.
Runs after the last powertrain module; everything that was created with engine_case.T_asm is moved once."""
from mathutils import Matrix

from carkit import lib

from .spec import POWER_PIVOT, POWER_SHIFT, POWER_TILT

DONE = set()


def build():
    P = Matrix.Translation((POWER_PIVOT[0], 0, POWER_PIVOT[1]))
    R = P @ Matrix.Rotation(-POWER_TILT, 4, "Y") @ P.inverted()      # front end down
    M = R @ Matrix.Translation(POWER_SHIFT)
    n = 0
    for a in lib.ASSEMBLIES:
        fixed = getattr(a, "in_car", False)                 # True: bolted to the body; "level": on the engine, but written in the car frame of a level engine
        if a.group != "powertrain" or a.key in DONE or fixed is True:
            continue
        DONE.add(a.key)
        for ob in a.parts:
            ob.data.transform(R if fixed else M)                            # lib writes world coordinates into the mesh
        n += 1
    print(f"[engine_place] {n} assemblies moved by {POWER_SHIFT} and tilted")
