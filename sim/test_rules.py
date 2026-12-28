"""The planner on the web page (src/rules.js) must say what the simulation says: same free places, same routes, same reach."""
import json
import math
import os
import subprocess
import tempfile

import numpy as np

import scene
from basics import ROOT
from robot import Robot                                                 # noqa: F401  (loads what task needs)
from task import Failed, Fetch
from ways import Ways

rng, params = np.random.default_rng(7), scene.load_params()


def home():
    """A random room with a dozen things standing in it."""
    w, d = rng.uniform(3, 7), rng.uniform(3, 6)
    b = [[0, w, -0.1, 0, 0, 2.6], [0, w, d, d + 0.1, 0, 2.6], [-0.1, 0, 0, d, 0, 2.6], [w, w + 0.1, 0, d, 0, 2.6]]
    for _ in range(12):
        x, y, z = rng.uniform(0, w), rng.uniform(0, d), rng.choice([0, 0, 0, 1.25, 1.4])
        b.append([x, x + rng.uniform(0.05, 1.0), y, y + rng.uniform(0.05, 1.0), z, z + rng.uniform(0.02, 1.0)])
    return w, d, [[round(float(v), 2) for v in k] for k in b]


def cost(way):
    """What the planner paid for a route given by its corners."""
    c = 0.0
    for a, b in zip(way, way[1:]):
        far = math.hypot(b[0] - a[0], b[1] - a[1])
        ahead = (b[0] - a[0]) * math.cos(a[2]) + (b[1] - a[1]) * math.sin(a[2]) > 0
        k = round((b[2] - a[2]) / (math.pi / 4)) % 8
        c += far * (1 if ahead else 1.3) + 0.3 * min(k, 8 - k)
    return c


def reach(up, table, island, inside):
    """How much reach Fetch.choose_slope finds to spare, -1 for none."""
    class R:
        foot = np.array([0.09, 0.11, 0.7815 + up])
    f = Fetch(R, None, {"height": table}, {"height": island})
    f.size = (0.09, 0.0405)
    try:
        f.choose_slope(inside)
        return f.spare
    except Failed:
        return -1


asked, own = [], []
for n in range(24):
    w, d, boxes = home()
    higher = float(rng.choice([0, 0.13]))
    with tempfile.NamedTemporaryFile("w", suffix=".json") as f:
        json.dump(boxes, f)
        f.flush()
        ways = Ways(f.name, {**params, "height": params["height"] + higher})
    pose = lambda: [float(rng.uniform(0, w)), float(rng.uniform(0, d)), float(rng.integers(8)) * math.pi / 4]
    shape = lambda: str(rng.choice(["driving", "carrying", "working"]))
    fits = [[*pose(), shape(), float(rng.choice([0, 0.02, 0.05]))] for _ in range(150)]
    clear = [p[:3] for p in (([*pose(), "driving", 0.02]) for _ in range(400)) if ways.fits(*p)[0]]
    routes = [[clear[i], clear[-1 - i], shape(), 0.02] for i in range(min(4, len(clear) // 2))]
    asked.append({"boxes": boxes, "higher": higher, "fits": fits, "routes": routes})
    own.append({"fits": [bool(ways.fits(*a)[0]) for a in fits], "routes": [ways.route(*a) for a in routes]})
arms = [[float(rng.uniform(0, 0.25)), float(rng.uniform(0.45, 1.0)), float(rng.uniform(0.6, 1.05)), float(rng.uniform(0.09, 0.18))] for _ in range(300)]
asked.append({"reach": arms})

told = subprocess.run(["node", os.path.join(ROOT, "tools", "check-rules.mjs")], input="\n".join(map(json.dumps, asked)), capture_output=True, text=True, check=True).stdout.splitlines()
free = found = none = 0
for q, a, line in zip(asked, own, told):
    b = json.loads(line)
    assert a["fits"] == b["fits"], "a place is free in one and taken in the other"
    free += sum(a["fits"])
    for way, c, r in zip(a["routes"], b["routes"], q["routes"]):
        assert (way is None) == (c is None), f"a way found by only one of them: {r}"
        found, none = found + (way is not None), none + (way is None)
        assert way is None or abs(cost(way) - c) < 1e-6, (cost(way), c)
here, there = [reach(*a) for a in arms], json.loads(told[-1])
bad = [(a, h, t) for a, h, t in zip(arms, here, there) if abs(max(h, -0.001) - max(t, -0.001)) > 1e-9]
assert not bad, bad[:3]
print(f"the same in {len(own)} rooms: {free} free and {len(own) * 150 - free} taken places, {found} routes, {none} without a way; reach: {sum(h > 0 for h in here)} of {len(arms)} possible")
