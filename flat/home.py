"""The flat: invented, and made of plain boxes, rods and balls.

    .venv/bin/python flat/home.py        writes home.json (what it looks like), light.png (its soft light), boxes.json and place.json (for the physics)

Metres; x to the right, y away from the viewer, z up. The side towards the viewer has only a low wall, as in an architect's model.
"""
import json
import math
import os
import subprocess
from multiprocessing import Pool

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
W, D, H = 8.6, 6.6, 2.6
TABLE = {"edge_x": 5.9, "y": 4.2, "height": 0.75, "top": [5.9, 6.8, 3.3, 5.1, 0.75]}
ISLAND = {"edge_y": 4.15, "x": 2.6, "height": 0.92, "top": [1.5, 3.5, 4.15, 4.95, 0.92]}
START = [3.7, 1.0, math.pi / 2]
WALL, NAVY, OAK, STONE, WHITE, BLACK, RUST, SAGE, SAND = "#efe9de", "#34506a", "#c79a63", "#ece9e4", "#f5f3ee", "#2a2c2e", "#b8593a", "#7f9a80", "#d8c9b0"
parts = []


def box(x0, x1, y0, y1, z0, z1, color, look="paint", solid=True):
    parts.append(dict(shape="box", at=[(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2], half=[(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2], color=color, look=look, solid=solid))


def rod(x, y, z0, z1, r, color, look="paint", solid=True):
    parts.append(dict(shape="rod", at=[x, y, (z0 + z1) / 2], half=[r, r, (z1 - z0) / 2], color=color, look=look, solid=solid))


def ball(x, y, z, a, b, c, color, look="paint", solid=False):
    parts.append(dict(shape="ball", at=[x, y, z], half=[a, b, c], color=color, look=look, solid=solid))


def room():
    box(-0.12, W + 0.12, -0.12, D + 0.12, -0.12, 0, "#c49a6c", "floor")
    box(-0.12, W + 0.12, D, D + 0.12, 0, H, WALL)
    box(-0.12, W + 0.12, -0.12, 0, 0, 0.26, WALL)
    box(-0.12, 0, 0, D, 0, H, WALL)
    for y0, y1, z0, z1 in ((0, 1.0, 0, H), (3.2, D, 0, H), (1.0, 3.2, 0, 0.85), (1.0, 3.2, 2.25, H)):          # a window
        box(W, W + 0.12, y0, y1, z0, z1, WALL)
    for y0, y1, z0, z1 in ((1.0, 1.05, 0.85, 2.25), (3.15, 3.2, 0.85, 2.25), (2.075, 2.125, 0.85, 2.25), (1.0, 3.2, 0.85, 0.9), (1.0, 3.2, 2.2, 2.25)):
        box(W + 0.03, W + 0.09, y0, y1, z0, z1, WHITE)
    box(W - 0.14, W + 0.02, 0.95, 3.25, 0.82, 0.85, OAK, "wood")
    box(0, 0.03, 0.75, 1.65, 0, 2.05, WHITE)                                    # a door
    box(0.03, 0.045, 0.83, 1.57, 0.15, 0.95, "#e6e2da"); box(0.03, 0.045, 0.83, 1.57, 1.1, 1.93, "#e6e2da")
    box(0.03, 0.07, 1.53, 1.56, 1.0, 1.03, BLACK, "metal"); box(0.06, 0.075, 1.42, 1.56, 1.0, 1.025, BLACK, "metal")
    for a in ((0.0, W, D - 0.012, D, 0, 0.08), (0.0, 0.012, 1.65, D, 0, 0.08), (0, 0.012, 0, 0.75, 0, 0.08), (W - 0.012, W, 0, D, 0, 0.08)):
        box(*a, WHITE)


def kitchen():
    box(0.4, 4.0, 6.06, D, 0, 0.1, BLACK)
    for i in range(6):
        x = 0.4 + 0.6 * i
        box(x + 0.004, x + 0.596, 6.02, D, 0.1, 0.88, NAVY)
        box(x + 0.2, x + 0.4, 5.995, 6.02, 0.79, 0.805, OAK, "wood")
    box(0.38, 4.0, 5.99, D, 0.88, 0.92, STONE, "stone")
    box(0.4, 4.0, D - 0.015, D, 0.92, 1.52, "#e9e4d8", "tiles")
    box(0.4, 4.0, D - 0.24, D, 1.52, 1.555, OAK, "wood")
    box(4.0, 4.7, 5.96, D, 0.02, 2.08, "#dcdfe0", "metal"); box(4.66, 4.68, 5.93, 5.96, 0.95, 1.6, BLACK, "metal"); box(4.0, 4.7, 5.955, 5.96, 0.78, 0.785, BLACK)
    box(2.75, 3.35, 6.08, 6.5, 0.92, 0.926, BLACK, "metal")                     # hob
    box(1.05, 1.6, 6.12, 6.46, 0.905, 0.922, "#b9bdbf", "metal")                # sink
    rod(1.32, 6.51, 0.92, 1.22, 0.012, BLACK, "metal"); box(1.31, 1.33, 6.33, 6.52, 1.205, 1.225, BLACK, "metal")
    rod(2.95, 6.38, 0.926, 1.06, 0.1, RUST, "metal"); rod(2.95, 6.38, 1.06, 1.07, 0.103, RUST, "metal"); ball(2.95, 6.38, 1.085, 0.016, 0.016, 0.016, BLACK)
    for i, (x, r, h, c) in enumerate(((0.62, 0.045, 0.17, SAND), (0.76, 0.045, 0.13, SAGE), (0.9, 0.045, 0.2, WHITE), (1.75, 0.08, 0.05, WHITE), (1.75, 0.075, 0.09, "#d9d3c6"), (2.05, 0.035, 0.09, RUST), (2.17, 0.035, 0.09, NAVY), (2.6, 0.06, 0.12, "#c9c2b4"), (3.7, 0.05, 0.16, RUST))):
        rod(x, D - 0.12, 1.555, 1.555 + h, r, c)
    leaves(2.6, D - 0.12, 1.7, 0.13, 9, 3)
    box(3.45, 3.85, 6.44, 6.47, 0.93, 1.23, OAK, "wood")
    # the island
    x0, x1, y0, y1, z = ISLAND["top"]
    box(x0 + 0.05, x1 - 0.05, y0 + 0.07, y1 - 0.06, 0, 0.08, BLACK)
    box(x0 + 0.03, x1 - 0.03, y0 + 0.035, y1 - 0.03, 0.08, z - 0.04, OAK, "wood")
    for i in range(32):
        a = x0 + 0.04 + i * (x1 - x0 - 0.08) / 32
        box(a, a + 0.038, y0 + 0.02, y0 + 0.036, 0.08, z - 0.04, OAK, "wood")
    box(x0, x1, y0, y1, z - 0.04, z, STONE, "stone")
    rod(1.78, 4.62, z, z + 0.07, 0.13, SAGE)
    for x, y, c in ((1.74, 4.6, "#c9402e"), (1.83, 4.65, "#d98a2b"), (1.78, 4.56, "#8aa33c"), (1.8, 4.69, "#c9402e")):
        ball(x, y, z + 0.085, 0.038, 0.038, 0.036, c)
    for x in (2.0, 3.0):
        rod(x, 4.62, 1.92, 2.75, 0.005, BLACK, solid=False); rod(x, 4.62, 1.75, 1.92, 0.12, BLACK, "metal", solid=False)
    for x in (2.1, 2.9):
        rod(x, 5.22, 0.6, 0.64, 0.17, OAK, "wood")
        for a in range(4):
            rod(x + 0.12 * math.cos(a * math.pi / 2 + 0.78), 5.22 + 0.12 * math.sin(a * math.pi / 2 + 0.78), 0, 0.6, 0.012, BLACK, "metal")


def leaves(x, y, z, size, n, seed, color=("#4f7a4c", "#5f8d57", "#3f6844")):
    g = np.random.default_rng(seed)
    for i in range(n):
        a, r, h = 2.4 * i, size * (0.35 + 0.5 * g.random()), size * g.uniform(-0.2, 1.1)
        ball(x + r * math.cos(a), y + r * math.sin(a), z + h, size * 0.42, size * 0.42, size * 0.3, color[i % 3], "leaf")


def chair(x, y, side):
    """A chair with its back towards `side`: (1, 0) right, (0, 1) away from the viewer."""
    s = 0.21
    box(x - s, x + s, y - s, y + s, 0.44, 0.47, OAK, "wood")
    for i in (-1, 1):
        for j in (-1, 1):
            rod(x + i * (s - 0.03), y + j * (s - 0.03), 0, 0.44, 0.014, BLACK, "metal")
    a, b = side
    for k in (-1, 1):
        rod(x + a * (s - 0.02) + b * k * (s - 0.03), y + b * (s - 0.02) + a * k * (s - 0.03), 0.47, 0.84, 0.011, BLACK, "metal")
    box(x + (a * (s - 0.035) if a else -s), x + (a * (s - 0.005) if a else s), y + (b * (s - 0.035) if b else -s), y + (b * (s - 0.005) if b else s), 0.66, 0.84, OAK, "wood")


def dining():
    x, y, z = TABLE["edge_x"], TABLE["y"], TABLE["height"]
    box(x, x + 0.9, y - 0.9, y + 0.9, z - 0.035, z, OAK, "wood")
    for a in (x + 0.07, x + 0.83):
        for b in (y - 0.82, y + 0.82):
            rod(a, b, 0, z - 0.035, 0.026, BLACK, "metal")
    chair(x + 1.12, y - 0.45, (1, 0)); chair(x + 1.12, y + 0.45, (1, 0)); chair(x + 0.45, y + 1.18, (0, 1))
    rod(x + 0.62, y + 0.55, z, z + 0.16, 0.05, WHITE); leaves(x + 0.62, y + 0.55, z + 0.24, 0.13, 10, 5)
    rod(x + 0.6, y - 0.55, z, z + 0.012, 0.13, WHITE); rod(x + 0.6, y - 0.55, z + 0.012, z + 0.06, 0.075, SAGE)


def lounge():
    box(4.95, 8.1, 0.35, 2.75, 0, 0.009, "#d9d0c0", "rug"); box(5.1, 7.95, 0.5, 2.6, 0.009, 0.011, "#c9bda8", "rug")
    x0, x1 = 5.5, 7.7                                                             # sofa, back to the viewer's low wall
    box(x0, x1, 0.3, 1.15, 0.1, 0.3, SAGE, "cloth"); box(x0, x1, 0.22, 0.42, 0.1, 0.78, SAGE, "cloth")
    for a in (x0 - 0.16, x1):
        box(a, a + 0.16, 0.22, 1.15, 0.1, 0.56, SAGE, "cloth")
    for i in range(2):
        a = x0 + 0.01 + i * 1.1
        box(a, a + 1.08, 0.42, 1.18, 0.3, 0.44, "#8aa58a", "cloth"); box(a + 0.02, a + 1.06, 0.42, 0.56, 0.44, 0.82, "#8aa58a", "cloth")
    box(x0 + 0.08, x0 + 0.48, 0.56, 0.68, 0.45, 0.8, RUST, "cloth"); box(x1 - 0.5, x1 - 0.1, 0.56, 0.68, 0.45, 0.8, SAND, "cloth")
    for a in (x0, x1 - 0.05):
        for b in (0.3, 1.05):
            box(a, a + 0.05, b, b + 0.05, 0, 0.1, BLACK)
    rod(6.6, 1.95, 0.36, 0.4, 0.42, OAK, "wood"); rod(6.6, 1.95, 0, 0.36, 0.035, BLACK, "metal"); rod(6.6, 1.95, 0.011, 0.03, 0.24, BLACK, "metal")
    box(6.45, 6.7, 1.85, 2.03, 0.4, 0.425, NAVY); box(6.47, 6.69, 1.86, 2.02, 0.425, 0.445, WHITE)
    rod(8.25, 0.5, 0, 0.025, 0.15, BLACK, "metal"); rod(8.25, 0.5, 0.025, 1.55, 0.012, BLACK, "metal"); rod(8.25, 0.5, 1.5, 1.78, 0.19, "#f6ead2", "lamp")
    rod(8.1, 6.05, 0, 0.42, 0.2, RUST); rod(8.1, 6.05, 0.42, 1.0, 0.022, "#7a5a3c"); leaves(8.1, 6.05, 1.05, 0.42, 22, 8)
    # shelves by the left wall
    y0, y1 = 2.5, 4.1
    for y in (y0, (y0 + y1) / 2 - 0.0125, y1 - 0.025):
        box(0.013, 0.33, y, y + 0.025, 0, 1.85, OAK, "wood")
    for z in (0.08, 0.5, 0.95, 1.4, 1.825):
        box(0.013, 0.33, y0 + 0.025, y1 - 0.025, z, z + 0.025, OAK, "wood")
    g, ink = np.random.default_rng(4), [NAVY, RUST, SAGE, SAND, WHITE, "#8c6b4f", "#c7a03f", BLACK]
    for z in (0.105, 0.525, 0.975, 1.425):
        for a, b in ((y0 + 0.04, y0 + 0.77), (y0 + 0.83, y1 - 0.04)):
            y, stop = a, a + (b - a) * g.uniform(0.35, 0.95)
            while y < stop:
                t = g.uniform(0.018, 0.045)
                box(0.05, g.uniform(0.22, 0.29), y, min(y + t, b), z, z + g.uniform(0.2, 0.3), ink[g.integers(len(ink))], solid=False)
                y += t + 0.001
    box(0.0, 0.025, 4.7, 5.5, 1.25, 1.95, BLACK); box(0.025, 0.028, 4.74, 5.46, 1.29, 1.91, SAND); box(0.028, 0.03, 4.85, 5.15, 1.4, 1.75, RUST); box(0.028, 0.031, 5.0, 5.35, 1.5, 1.85, NAVY)          # a picture
    box(6.1, 7.3, D - 0.025, D, 1.3, 2.05, OAK, "wood"); box(6.14, 7.26, D - 0.028, D - 0.025, 1.34, 2.01, WHITE); rod(6.6, D - 0.04, 0, 0, 0, WHITE, solid=False); parts.pop()
    box(6.4, 6.75, D - 0.031, D - 0.028, 1.5, 1.85, SAGE); box(6.6, 7.0, D - 0.033, D - 0.031, 1.45, 1.7, "#c7a03f")


# ---- soft light: how much of the sky each spot of each surface sees, with a little colour from what it faces
CELL, SIZE, RAYS = 0.035, 2048, 160
_w = {}


def rgb(c):
    v = np.array([int(c[i:i + 2], 16) for i in (1, 3, 5)]) / 255
    return v ** 2.2


def world():
    if not _w:
        s = mujoco.MjSpec()
        kind = dict(box=mujoco.mjtGeom.mjGEOM_BOX, rod=mujoco.mjtGeom.mjGEOM_CYLINDER, ball=mujoco.mjtGeom.mjGEOM_ELLIPSOID)
        for p in parts:
            size = p["half"] if p["shape"] != "rod" else [p["half"][0], p["half"][2], 0]
            s.worldbody.add_geom(type=kind[p["shape"]], pos=p["at"], size=size)
        m = s.compile()
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        _w.update(m=m, d=d, tone=np.array([rgb(p["color"]) for p in parts]))
        i = np.arange(RAYS) + 0.5
        r, a = np.sqrt(i / RAYS), i * math.pi * (3 - math.sqrt(5))
        _w["fan"] = np.stack([r * np.cos(a), r * np.sin(a), np.sqrt(1 - r * r)], 1)
    return _w


def lit(job):
    """Light at some points with one normal."""
    pts, n = job
    w = world()
    n = np.array(n, float)
    u = np.cross(n, [0, 0, 1] if abs(n[2]) < 0.9 else [1, 0, 0])
    u /= np.linalg.norm(u)
    v = np.cross(n, u)
    rng = np.random.default_rng(1)
    out = np.zeros((len(pts), 3))
    hit, far = np.zeros(RAYS, np.int32), np.zeros(RAYS)
    for k, p in enumerate(pts):
        t = rng.uniform(0, 2 * math.pi)
        c, s = math.cos(t), math.sin(t)
        f = w["fan"]
        ray = np.outer(f[:, 0] * c - f[:, 1] * s, u) + np.outer(f[:, 0] * s + f[:, 1] * c, v) + np.outer(f[:, 2], n)
        mujoco.mj_multiRay(w["m"], w["d"], np.asarray(p, float) + n * 0.002, ray.ravel(), None, 1, -1, hit, far, None, RAYS, 20.0)
        free = hit < 0
        up = np.clip(ray[:, 2], 0, 1)
        sky = (0.75 + 0.45 * up)[:, None] * np.array([0.97, 1.0, 1.05])
        near = w["tone"][np.maximum(hit, 0)] * (0.50 * np.clip(far / 0.5, 0.25, 1))[:, None]
        out[k] = np.where(free[:, None], sky, near).mean(0)
    return out


def bake():
    jobs, place, x, y, row = [], [], 0, 0, 0
    faces = []
    for i, p in enumerate(parts):
        c, h = np.array(p["at"]), np.array(p["half"])
        if p["shape"] == "box":
            for ax in range(3):
                for sg in (1, -1):
                    if ax == 2 and sg < 0 and p["at"][2] - h[2] < 0.02:
                        continue
                    faces.append((i, ax, sg))
        else:                                                           # one tone from each of a few sides would show seams: a single strip, bottom to top
            faces.append((i, 3, 1))
    size = []
    for i, ax, sg in faces:
        h = np.array(parts[i]["half"])
        a, b = [k for k in range(3) if k != ax][:2] if ax < 3 else (None, None)
        size.append((max(2, min(256, int(2 * h[a] / CELL) + 1)), max(2, min(256, int(2 * h[b] / CELL) + 1))) if ax < 3 else (2, 6))
    order = sorted(range(len(faces)), key=lambda k: -size[k][1])
    spots = {}
    for k in order:
        a, b = size[k]
        if x + a + 2 > SIZE:
            x, y, row = 0, y + row, 0
        spots[k] = (x + 1, y + 1)
        x, row = x + a + 2, max(row, b + 2)
    if y + row > SIZE:
        raise SystemExit("the light map is too small")
    for k, (i, ax, sg) in enumerate(faces):
        c, h, (n0, n1) = np.array(parts[i]["at"]), np.array(parts[i]["half"]), size[k]
        if ax < 3:
            a, b = [q for q in range(3) if q != ax]
            u, v = np.meshgrid((np.arange(n0) + 0.5) / n0 * 2 - 1, (np.arange(n1) + 0.5) / n1 * 2 - 1)
            pts = np.tile(c, (n0 * n1, 1))
            pts[:, a] += u.ravel() * h[a]
            pts[:, b] += v.ravel() * h[b]
            pts[:, ax] += sg * h[ax]
            n = np.zeros(3)
            n[ax] = sg
            jobs.append((pts, n))
        else:
            for q in range(6):                                          # the average of four sides, at six heights
                for t in range(4):
                    d = np.array([math.cos(t * math.pi / 2 + 0.4), math.sin(t * math.pi / 2 + 0.4), 0])
                    jobs.append(((c + d * h * 1.02 + [0, 0, ((q + 0.5) / 3 - 1) * h[2]])[None], d))
    with Pool(4) as pool:
        done = pool.map(lit, jobs, chunksize=8)
    img, k, places = np.zeros((SIZE, SIZE, 3)), 0, {}
    for f, (i, ax, sg) in enumerate(faces):
        n0, n1 = size[f]
        if ax < 3:
            a = done[k].reshape(n1, n0, 3)
            k += 1
            q = np.pad(a, ((1, 1), (1, 1), (0, 0)), mode="edge")        # a little smoothing
            a = (4 * q[1:-1, 1:-1] + q[:-2, 1:-1] + q[2:, 1:-1] + q[1:-1, :-2] + q[1:-1, 2:]) / 8
        else:
            a = np.array([[np.mean([done[k + 4 * r + t][0] for t in range(4)], 0)] * 2 for r in range(6)])
            k += 24
        X, Y = spots[f]
        img[Y - 1:Y + n1 + 1, X - 1:X + n0 + 1] = np.pad(a, ((1, 1), (1, 1), (0, 0)), mode="edge")
        places.setdefault(i, []).append([ax, sg, X, Y, n0, n1])
    for i, p in enumerate(parts):
        p["light"] = places[i]
    raw = (np.clip(img / 1.25, 0, 1) ** (1 / 2.2) * 255 + 0.5).astype(np.uint8).tobytes()
    subprocess.run(["convert", "-size", f"{SIZE}x{SIZE}", "-depth", "8", "rgb:-", os.path.join(HERE, "light.png")], input=raw, check=True)


def build():
    parts.clear()
    room(); kitchen(); dining(); lounge()
    return parts


build()
if __name__ == "__main__":
    boxes = [[round(c + s * h, 4) for c, h in zip(p["at"], p["half"]) for s in (-1, 1)] for p in parts if p["solid"] and p["look"] not in ("floor", "rug")]
    json.dump(boxes, open(os.path.join(HERE, "boxes.json"), "w"))
    json.dump({"table": TABLE, "island": ISLAND, "start": START, "boxes": "boxes.json"}, open(os.path.join(HERE, "place.json"), "w"), indent=1)
    bake()
    for p in parts:
        p["at"], p["half"] = [round(v, 4) for v in p["at"]], [round(v, 4) for v in p["half"]]
    json.dump({"size": SIZE, "parts": parts}, open(os.path.join(HERE, "home.json"), "w"), separators=(",", ":"))
    print(len(parts), "parts,", len(boxes), "solid")
