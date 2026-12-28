"""Does the cart fall over when something pulls it forwards while both arms reach out with a mug? One stiff body on four wheels, with and
without the ballast. Masses and places are those of the design of the riser: assumed, not weighed. The simulation of the flat keeps the
cart level, so it cannot show this.

    .venv/bin/python flat/tip.py
"""
import json
import math
import os

import mujoco
import numpy as np

FRONT = 0.1625                                                          # the inside of the shelves' front wall, ahead of the cart's centre
MASSES = {"cart, wheels, motors, battery": (7.6, 0.158, 0.339), "riser": (1.7, 0.130, 0.770), "base, head, both arms out, mug": (3.55, -0.076, 0.969)}          # kg, metres back from FRONT, metres up
BALLAST = {"low": (3.0, 0.273, 0.182), "middle": (4.0, 0.273, 0.455)}
WHEELS, PULL_AT, PULL = (0.055, 0.270), 1.2, 10.0                       # where the wheels stand, height and newtons of the pull


def run(ballast, pull, seconds=3.2):
    s = mujoco.MjSpec()
    s.option.timestep, s.option.integrator, s.option.cone = 0.0005, mujoco.mjtIntegrator.mjINT_IMPLICITFAST, mujoco.mjtCone.mjCONE_ELLIPTIC
    s.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[5, 5, 0.1], friction=[0.5, 0.005, 0.0001])
    b = s.worldbody.add_body(name="cart")
    b.add_freejoint()
    for m, back, up in [*MASSES.values(), *(BALLAST.values() if ballast else ())]:
        b.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.06, 0.15, 0.05], pos=[FRONT - back, 0, up], mass=m, contype=0, conaffinity=0)
    for back in WHEELS:
        for y in (-0.18, 0.18):
            b.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.03, 0, 0], pos=[FRONT - back, y, 0.03], mass=0)
    for x, z, a, h in ((0, 0.45, 0.175, 0.32), (0.10, 0.90, 0.06, 0.09), (0.30, 1.0, 0.17, 0.06)):          # what it lands on
        b.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[a, 0.2, h], pos=[x, 0, z], mass=0)
    m = s.compile()
    d = mujoco.MjData(m)
    out, tilt = [], 0
    for i in range(int(seconds / 0.0005)):
        d.qfrc_applied[:] = 0
        if 0.5 <= d.time < 1.5:                                         # brakes on: the wheels do not roll
            mujoco.mj_applyFT(m, d, np.array([pull, 0, 0.0]), np.zeros(3), d.xpos[1] + d.xmat[1].reshape(3, 3) @ [FRONT, 0, PULL_AT], 1, d.qfrc_applied)
        mujoco.mj_step(m, d)
        lean = math.degrees(math.acos(np.clip(d.xmat[1].reshape(3, 3)[2, 2], -1, 1)))
        tilt = max(tilt, lean)
        if i % 40 == 0:
            out.append([round(float(v), 4) for v in (d.time, *d.qpos)])
    return out, tilt


if __name__ == "__main__":
    for k in (False, True):
        falls = next((p for p in np.arange(1, 40, 0.5) if run(k, p)[1] > 45), None)
        print("with ballast" if k else "without ballast", "falls from", falls, "N")
    data = {"pull": PULL, "without": run(False, PULL)[0], "with": run(True, PULL)[0]}
    print("tilt at", PULL, "N:", *(round(run(k, PULL)[1], 1) for k in (False, True)))
    json.dump(data, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "tapes", "tip.json"), "w"), separators=(",", ":"))
