"""One trial: a random but plausible robot, mug and starting point; run the task; let the referee decide."""
import math
import os
import warnings

import mujoco
import numpy as np

import scene
from basics import ISLAND, START, TABLE
from referee import Referee
from robot import Robot
from task import MARGINS, Failed, Fetch
from ways import Ways

warnings.filterwarnings("ignore", message="Attaching a spec")
_ways, _eyes = {}, {}


def ways(params, higher):
    """The route planner for a robot whose head is `higher` metres above stock, and the part of the flat it will drive through."""
    if _ways.get("higher") != higher:
        _ways["higher"], _ways["w"] = higher, Ways(scene.FLAT_JSON, {**params, "height": params["height"] + higher})
        w = _ways["w"]
        line = []
        for margin in MARGINS[:3]:                                      # the ways it may take; the guard in trial() catches any other
            for a, b, shape in ((START, (TABLE["edge_x"] - 0.62, TABLE["y"] - 0.11, 0.0), "driving"), ((TABLE["edge_x"] - 0.55, TABLE["y"] - 0.11, 0.0), (ISLAND["x"] + 0.11, ISLAND["edge_y"] - 0.62, math.pi / 2), "carrying")):
                line.append([a, *(w.route(a, b, shape, margin) or [])])
        _ways["near"] = [tuple(np.array(p[:2]) + (np.array(q[:2]) - p[:2]) * t) for l in line for p, q in zip(l, l[1:]) for t in np.linspace(0, 1, 9)]
    return _ways["w"], _ways["near"]


def trial(seed, spread=1.0, noise=1.0, change=None, params=None, record=None, limit=240, see=False):
    """spread: how much robot, mug and place vary; noise: size of the measurement errors (0 none, 1 as listed); change: fixed physics values;
    see: find the mug and the edges of table and island in pictures from the head camera (needs node and playwright) instead of being told
    where they are with an error; "mug": the mug only."""
    rng = np.random.default_rng(seed)
    params = params or scene.load_params()
    p = scene.vary(params, rng, spread)
    p.update(change or {})
    w, near = ways(params, p["arm_raise"])
    mug = scene.mug_spec(rng, spread)
    at = (round(TABLE["edge_x"] + 0.13, 4) + spread * rng.uniform(-0.035, 0.05), TABLE["y"] + spread * rng.uniform(-0.12, 0.12), TABLE["height"] + 0.0005)
    yaw = math.pi / 2 + spread * rng.uniform(-math.pi, math.pi)
    start = (START[0] + spread * rng.uniform(-0.1, 0.1), START[1] + spread * rng.uniform(-0.1, 0.1), START[2] + spread * rng.uniform(-0.15, 0.15))
    m, d = scene.build(p, mug, at, yaw, near=near, start=start)
    r = Robot(m, d, p, params["errors"], rng, noise, params["physics"]["arm_foot_z"]["value"])
    r.mug_size = mug
    if see:
        if "camera" not in _eyes:
            from eyes import Camera                                     # only here: a browser takes a while to start
            from net import Finder
            _eyes.update(camera=Camera(), finder=Finder())
        if see != "mug" and "edges" not in _eyes:
            from net import EdgeFinder
            _eyes["edges"] = EdgeFinder()
        from look_data import dress, light
        film = np.random.default_rng(seed + 1_000_000)                  # its own dice, so that robot, mug and place are the same with and without
        r.open_eyes(_eyes["camera"], _eyes["finder"], film, dict(mug=dress(film, mug["height"], mug["radius"], shaped=False), **light(film)), None if see == "mug" else _eyes["edges"])
    drawn = [{**k, "height": k["height"] + rng.normal(0, 1) * r.e["map_height"]} for k in (TABLE, ISLAND)]        # the program knows the furniture from the drawing
    judge, job, said, n, line = Referee(m, d, ISLAND["top"]), Fetch(r, w, *drawn), None, 0, np.array(near)
    r.after = judge.step
    try:
        for _ in job.run():
            r.tick()
            n += 1
            if n % 50 == 0 and np.hypot(*(line - d.qpos[r.b[:2]]).T).min() > 0.75:
                raise RuntimeError(f"seed {seed}: the robot left the part of the flat that was built")
            if record and n % 2 == 0:
                record(r, d, job)
            if r.time > limit:
                raise Failed("out of time")
    except Failed as e:
        said = f"{job.step}: {e}"
        for _ in range(50):                                             # let things come to rest before judging
            r.drive(0, 0)
            r.tick()
    out = judge.verdict()
    out.update(seed=seed, said=said, step=job.step, time=round(r.time, 1), log=job.log, tries=sum(1 for _, s in job.log if s.startswith("grasp")), mug_in={"at": np.round(at, 3).tolist(), "yaw": round(yaw, 2), **{k: round(v, 4) for k, v in mug.items()}})
    if said and out["ok"]:
        out["ok"], out["why"] = False, ["gave up"]
    return out
