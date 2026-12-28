"""Makes pictures to learn from: the robot as it stands and moves in real trials, with other mugs, light and things on the table.

    .venv/bin/python sim/look_data.py --pictures 8000 --first 30000 --out sim/data/train
"""
import argparse
import colorsys
import math
import multiprocessing as mp
import os

import mujoco
import numpy as np

import eyes
from basics import TABLE

RAISE = 0.13
CUT = 176                                       # side of the piece kept round the mug, in pixels
STEPS = ("look", "line", "close in on table", "grasp")
KINDS = ("glass", "tankard", "bottle", "bottle", "can", "roll", "jar", "plate", "bowl", "box", "book", "ball")


def paint(rng):
    """A mug's colour: often white, grey or black, as real ones are."""
    if rng.random() < 0.4:
        v = rng.choice([rng.uniform(0.8, 1), rng.uniform(0.05, 0.8)])
        return np.clip(v + rng.normal(0, 0.03, 3), 0, 1).tolist()
    return list(colorsys.hsv_to_rgb(rng.random(), rng.uniform(0.2, 1), rng.uniform(0.2, 1)))


def light(rng):
    return dict(light=rng.uniform(0.4, 2.6), sky=rng.uniform(0.3, 1.0), warm=rng.random(), sun=rng.uniform(-2.5, 2.5, 2).tolist(), rough=rng.uniform(0.15, 0.8))


def dress(rng, height, radius, shaped=True):
    """How a mug looks, for flat/mugs.js. shaped=False keeps the straight wall of the mug in the physics."""
    color, inner = paint(rng), paint(rng)
    if rng.random() < 0.5:
        inner = color if rng.random() < 0.5 else np.clip(rng.uniform(0.8, 1) * np.array([1, 0.96, 0.88]) + rng.normal(0, 0.02, 3), 0, 1).tolist()
    top, low = rng.uniform(0.72, 0.9), rng.uniform(0.12, 0.35)
    straight = not shaped or rng.random() < 0.35
    return dict(height=height, radius=radius, base=1.0 if straight else rng.uniform(0.68, 0.98), flare=rng.uniform(1, 7), round=rng.uniform(0, 0.08 if straight else 0.3),
                reach=rng.uniform(0.022, 0.04) if shaped else 0.028, thick=rng.uniform(0.003, 0.006), wide=rng.uniform(1, 2.2), top=top, low=low, color=color, inner=inner,
                grip=color if rng.random() < 0.5 else paint(rng), ink=paint(rng), kind=str(rng.choice(["none", "none", "none", "dots", "flowers", "stripes", "bands", "picture"])), seed=int(rng.integers(1 << 30)), rough=rng.uniform(0.08, 0.7))


def cloth(rng, z):
    """Another surface over the table."""
    return dict(x=TABLE["edge_x"] + 0.10 + rng.uniform(0.3, 0.4), y=TABLE["y"] + rng.uniform(-0.05, 0.05), z=z + 0.001, turn=rng.normal(0, 0.1), width=0.8, depth=rng.uniform(0.6, 1.1), color=paint(rng), ink=paint(rng),
                kind=str(rng.choice(["plain", "wood", "check", "speck"])), stains=int(rng.choice([0, 1, 4])), seed=int(rng.integers(1 << 30)))


def clutter(rng, foot, z):
    out = []
    for _ in range(rng.choice([0, 1, 2, 3, 5])):
        a = foot[:2] + rng.uniform(-0.3, 0.35, 2)
        if np.hypot(*(a - foot[:2])) > 0.13 and a[0] > TABLE["edge_x"] + 0.12 and abs(a[1] - TABLE["y"]) < 0.3:
            out.append([str(rng.choice(KINDS)), float(a[0]), float(a[1]), z, rng.uniform(0, 6), rng.uniform(0.8, 1.15), *rng.random(3).tolist()])
    return out


def shard(job):
    """One trial's worth of poses, each with a few different mugs."""
    seed, want, folder = job
    rng, rows, kept = np.random.default_rng(seed + 7), [], [0]
    keep = {}
    from trial import trial

    def record(r, d, job_):
        keep["r"] = r
        if job_.step.startswith(STEPS):
            rows.append((d.qpos.copy(), r.time))

    trial(seed, change={"arm_raise": RAISE}, record=record)
    r = keep["r"]
    d, m, a = r.d, r.m, r.m.joint("mug").qposadr[0]
    cam = eyes.Camera()
    near, small, true, seen = [], [], [], []
    for n in range(want):
        q, time = rows[rng.integers(len(rows))]
        d.qpos[:] = q
        if rng.random() < 0.7:                                          # another place on the table
            yaw = rng.uniform(-math.pi, math.pi)
            d.qpos[a:a + 7] = [TABLE["edge_x"] + rng.uniform(0.06, 0.31), TABLE["y"] + rng.uniform(-0.18, 0.18), TABLE["height"], math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        size = (rng.uniform(0.075, 0.112), rng.uniform(0.035, 0.050))
        look = dress(rng, *size, shaped=rng.random() < 0.8) if rng.random() < 0.9 else None
        r.mug_size = {"height": size[0], "radius": size[1]}
        mujoco.mj_forward(m, d)
        foot, yaw = d.xpos[r.mug].copy(), 2 * math.atan2(d.qpos[a + 6], d.qpos[a + 3])
        base = d.qpos[r.b]
        eye = eyes.lens(base, RAISE)
        at = foot + [0, 0, 0.05] + rng.normal(0, 0.07, 3) * [1, 1, 0.2]
        pan, tilt = rng.normal(0, 0.012, 2)
        absent = rng.random() < 0.06
        frame = [time, *base, *np.concatenate([d.qpos[r.q[s]] for s in r.q]), *d.qpos[a:a + 7], 0.0]
        full = cam.shoot(frame=[float(v) for v in frame], at=at.tolist(), pan=pan, tilt=tilt, size=size, color=paint(rng), mug=look, cloth=cloth(rng, TABLE["height"]) if rng.random() < 0.5 else None, absent=absent, clutter=clutter(rng, foot, TABLE["height"]), **light(rng))
        p = eyes.project(eyes.marks(foot, *size, yaw, eye, look["reach"] if look else 0.028), eye, eyes.aim(eye, at, pan, tilt))
        rim = [foot + [size[1] * math.cos(t), size[1] * math.sin(t), size[0]] for t in np.arange(8) * math.pi / 4]
        share = 0.0 if absent else 1 - np.mean([r.hidden(k) for k in rim])
        mid = np.clip(np.round((p[0] + p[1]) / 2).astype(int), 0, [eyes.W - 1, eyes.H - 1])
        pad = np.pad(full, ((CUT // 2, CUT // 2), (CUT // 2, CUT // 2), (0, 0)), mode="edge")
        near.append(pad[mid[1]:mid[1] + CUT, mid[0]:mid[0] + CUT])
        small.append(full.reshape(eyes.H // 4, 4, eyes.W // 4, 4, 3).mean((1, 3)).astype(np.uint8))
        true.append([*(p - mid + CUT / 2).ravel(), *mid])
        seen.append(share)
    cam.close()
    np.savez(os.path.join(folder, f"{seed}.npz"), near=np.array(near), small=np.array(small), true=np.array(true, np.float32), seen=np.array(seen, np.float32))
    return want


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("--pictures", type=int, default=8000)
    a.add_argument("--first", type=int, default=30000)
    a.add_argument("--each", type=int, default=200, help="pictures per trial")
    a.add_argument("--jobs", type=int, default=3)
    a.add_argument("--out", required=True)
    o = a.parse_args()
    os.makedirs(o.out, exist_ok=True)
    jobs = [(o.first + i, o.each, o.out) for i in range(math.ceil(o.pictures / o.each)) if not os.path.exists(os.path.join(o.out, f"{o.first + i}.npz"))]
    with mp.get_context("spawn").Pool(o.jobs) as pool:
        for k, n in enumerate(pool.imap_unordered(shard, jobs)):
            print(f"{k + 1}/{len(jobs)}", flush=True)
