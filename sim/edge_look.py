"""Teaches the eyes to find the near edge of a table or worktop, from pictures made for the purpose, and writes robots/edge.npz.

    .venv/bin/python sim/edge_look.py make --pictures 6000 --first 34000 --out sim/data/edge
    .venv/bin/python sim/edge_look.py train --minutes 20
    .venv/bin/python sim/edge_look.py check             # on pictures in sim/data/edge_check, which it never saw
"""
import argparse
import glob
import math
import multiprocessing as mp
import os
import time

import mujoco
import numpy as np

import eyes
from basics import ISLAND, TABLE
from look_data import KINDS, RAISE, dress, light, paint

DATA = os.path.join(eyes.ROOT, "sim", "data")
STEPS = ("close in", "put down")


def outline(o):
    """Points along the edge of a top, 2 mm to 5 mm apart: o as for slab() in flat/mugs.js."""
    w, d = o["width"] / 2, o["depth"] / 2
    r = min(o["corner"], w, d)
    t = np.linspace(0, math.pi / 2, 200)
    p = np.concatenate([np.stack([x + r * np.cos(t + a * math.pi / 2), y + r * np.sin(t + a * math.pi / 2)], 1) for a, (x, y) in enumerate(((w - r, d - r), (r - w, d - r), (r - w, r - d), (w - r, r - d)))])
    p = np.concatenate([p, p[:1]])
    c, s = math.cos(o["turn"]), math.sin(o["turn"])
    p = np.concatenate([a + (b - a) * np.linspace(0, 1, max(2, int(np.linalg.norm(b - a) / 0.004)))[:-1, None] for a, b in zip(p, p[1:]) if np.linalg.norm(b - a) > 1e-9])
    return np.stack([o["x"] + c * p[:, 0] - s * p[:, 1], o["y"] + s * p[:, 0] + c * p[:, 1], np.full(len(p), o["z"])], 1)


def answer(line, eye, axes):
    """At each of eyes.COLS the picture row of the edge nearest to the viewer (nan where there is none), and the point of the world it is."""
    line = line[(line - eye) @ axes[:, 2] < -0.05]
    p, rows, at = eyes.project(line, eye, axes), np.full(len(eyes.COLS), np.nan), np.zeros((len(eyes.COLS), 3))
    a = np.concatenate([np.arange(len(p) - 1)])
    keep = np.linalg.norm(line[a + 1] - line[a], axis=1) < 0.02
    for k, x in enumerate(eyes.COLS):
        i = a[keep & ((p[a, 0] - x) * (p[a + 1, 0] - x) <= 0)]
        if len(i):
            u = (x - p[i, 0]) / (p[i + 1, 0] - p[i, 0] + 1e-12)
            y = p[i, 1] + u * (p[i + 1, 1] - p[i, 1])
            j = y.argmax()
            if 0 <= y[j] < eyes.H:
                rows[k], at[k] = y[j], line[i[j]]
    return rows, at


def shard(job):
    seed, want, folder = job
    rng, rows, keep = np.random.default_rng(seed + 7), [], {}
    from trial import trial

    def record(r, d, job_):
        keep["r"] = r
        if job_.step.startswith(STEPS):
            rows.append((d.qpos.copy(), r.time, job_.step))

    trial(seed, change={"arm_raise": RAISE}, record=record)
    if not rows:                                                        # this one never got as far as the table
        return
    r = keep["r"]
    d, m, a = r.d, r.m, r.m.joint("mug").qposadr[0]
    own = {m.body_rootid[r.chassis], m.body_rootid[r.mug]}
    cam, hit = eyes.Camera(), np.zeros(1, np.int32)
    small, true, extra = [], [], []
    for n in range(want):
        kind = rng.choice(["close in on table", "close in on table", "close in on island", "put down"])
        some = [k for k in rows if k[2] == kind] or rows
        q, now, name = some[rng.integers(len(some))]
        island = name != "close in on table"
        d.qpos[:] = q
        mujoco.mj_forward(m, d)
        x, y, t = b = d.qpos[r.b].copy()
        shift = np.array([rng.uniform(-0.1, 0.06), rng.uniform(-0.12, 0.12), rng.uniform(-0.12, 0.12) if rng.random() < 0.4 else rng.uniform(-0.65, 0.65)])           # somewhere near where it really stood, often askew
        held = island                                                  # a carried mug comes along
        c, s = math.cos(t), math.sin(t)
        new = np.array([x + c * shift[0] - s * shift[1], y + s * shift[0] + c * shift[1], t + shift[2]])
        d.qpos[r.b] = new
        if held:
            rel, (C, S) = d.qpos[a:a + 2] - b[:2], (math.cos(shift[2]), math.sin(shift[2]))
            d.qpos[a:a + 2] = new[:2] + [C * rel[0] - S * rel[1], S * rel[0] + C * rel[1]]
            w, z = d.qpos[a + 3:a + 7].copy(), [math.cos(shift[2] / 2), 0, 0, math.sin(shift[2] / 2)]
            mujoco.mju_mulQuat(d.qpos[a + 3:a + 7], np.array(z), w)
        x, y, t = new
        c, s = math.cos(t), math.sin(t)
        x0, x1, y0, y1, high = (ISLAND if island else TABLE)["top"]
        real = dict(x=(x0 + x1) / 2, y=(y0 + y1) / 2, z=high, turn=0.0, width=x1 - x0, depth=y1 - y0, corner=0.0)
        far = (y0 - y) / s if island else (x0 - x) / c
        other = None
        if rng.random() < 0.6 and far > 0.24:                           # another top, a little higher and nearer, so that it covers the real one
            deep, wide, turn = rng.uniform(1.3, 1.6), rng.uniform(2.0, 2.6), (0 if island else -math.pi / 2) + rng.normal(0, 0.05)          # in line with the furniture, as the robot may stand askew
            near, side = rng.uniform(0.185, far - 0.02), rng.uniform(-0.3, 0.3)
            other = dict(x=x + c * near - math.sin(turn) * deep / 2 + math.cos(turn) * side, y=y + s * near + math.cos(turn) * deep / 2 + math.sin(turn) * side, z=real["z"] + rng.uniform(0.012, 0.06), turn=turn, width=wide, depth=deep, corner=float(rng.choice([0.0, rng.uniform(0, 0.15), rng.uniform(0.3, 0.8)])),
                         thick=rng.uniform(0.015, 0.09), back=float(rng.choice([0.0, rng.uniform(0, 0.12)])), same=bool(rng.random() < 0.3), side=paint(rng), body=paint(rng), drawers=int(rng.choice([0, 2, 3, 4])), grip=paint(rng), split=rng.uniform(0.3, 0.7), floor=paint(rng) if rng.random() < 0.6 else None, rough=rng.uniform(0.1, 0.8),
                         top=dict(color=paint(rng), ink=paint(rng), kind=str(rng.choice(["plain", "wood", "check", "speck"])), stains=int(rng.choice([0, 0, 2, 5])), seed=int(rng.integers(1 << 30))))
            if not held:
                d.qpos[a + 2] = other["z"]
        top = other or real
        mujoco.mj_forward(m, d)
        eye = eyes.lens(new, RAISE)
        here = eyes.lens((0, 0, 0), RAISE)
        guess = (near if other else far) + rng.normal(0, 0.05)
        at = eyes.brink(here, guess, top["z"] + rng.normal(0, 0.004))
        at = np.array([x + c * at[0] - s * at[1], y + s * at[0] + c * at[1], at[2]])
        pan, tilt = rng.normal(0, 0.015, 2)
        axes = eyes.aim(eye, at, pan, tilt)
        line = outline(top)
        true_rows, spots = answer(line, eye, axes)
        for k in np.flatnonzero(~np.isnan(true_rows)):                 # what an arm or the mug hides cannot be found
            v = spots[k] - eye
            g = np.linalg.norm(v)
            h = mujoco.mj_ray(m, d, eye, v / g, None, 1, -1, hit, None)
            while 0 <= h < g - 0.01 and m.body_rootid[m.geom_bodyid[hit[0]]] not in own:       # the real furniture is not in the picture's way
                h2 = mujoco.mj_ray(m, d, eye + v / g * (h + 1e-3), v / g, None, 1, -1, hit, None)
                h = h + 1e-3 + h2 if h2 >= 0 else -1
            if 0 <= h < g - 0.01:
                true_rows[k] = np.nan
        things = []
        for _ in range(rng.choice([0, 0, 1, 2, 4])):
            u, v = (near if other else far) + rng.uniform(0.17, 0.6), rng.uniform(-0.5, 0.5)
            if not other and not (x0 + 0.1 < x + c * u - s * v < x1 - 0.1 and y0 + 0.1 < y + s * u + c * v < y1 - 0.1):
                continue
            things.append([str(rng.choice(KINDS)), x + c * u - s * v, y + s * u + c * v, top["z"], rng.uniform(0, 6), rng.uniform(0.8, 1.15), *rng.random(3).tolist()])
        size = (r.mug_size["height"], r.mug_size["radius"])
        frame = [now, *new, *np.concatenate([d.qpos[r.q[k]] for k in r.q]), *d.qpos[a:a + 7], 0.0]
        full = cam.shoot(frame=[float(v) for v in frame], at=[float(v) for v in at], pan=pan, tilt=tilt, size=size, color=paint(rng), mug=dress(rng, *size, shaped=False), slab=other, absent=bool(not held and rng.random() < 0.3), clutter=things, **light(rng))
        small.append(full.reshape(eyes.H // 4, 4, eyes.W // 4, 4, 3).mean((1, 3)).astype(np.uint8))
        true.append(true_rows)
        p = (line - [x, y, 0]) @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        p = p[(np.abs(p[:, 1]) < 0.18) & (p[:, 0] > 0)]
        q = (at - [x, y, 0]) @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        extra.append([p[:, 0].min() if len(p) else np.nan, top["z"], *q, pan, tilt, bool(other), island])
    cam.close()
    np.savez(os.path.join(folder, f"{seed}.npz"), small=np.array(small), rows=np.array(true, np.float32), extra=np.array(extra, np.float32))


def load(folder):
    zs = [np.load(f) for f in sorted(glob.glob(os.path.join(DATA, folder, "*.npz")))]
    return [np.concatenate([z[k] for z in zs]) for k in ("small", "rows", "extra")]


def train(minutes, size=32, rate=2e-3, more=False):
    import jax
    import jax.numpy as jnp
    import net
    from look_train import spoil
    rng = np.random.default_rng(0)
    x, rows, _ = load("edge")
    rows = (rows - 3.5) / 8                                             # in rows of the heat map
    print(x.shape, f"edge in {np.mean(~np.isnan(rows)):.0%} of columns", flush=True)
    p = net.EdgeFinder().p if more else net.make(jax.random.PRNGKey(0), 2)
    m, v = jax.tree.map(jnp.zeros_like, p), jax.tree.map(jnp.zeros_like, p)

    def loss(p, x, at, ok):
        heat, sure = net.edge(p, x)
        yy = jnp.arange(heat.shape[1])[None, :, None]
        g = jnp.exp(-(yy - at[:, None]) ** 2 / (2 * 0.7 ** 2))
        g = g / (g.sum(1, keepdims=True) + 1e-6)
        spot = (-(g * jax.nn.log_softmax(heat, 1)).sum(1) * ok).sum() / (ok.sum() + 1)
        mean = (jax.nn.softmax(heat, 1) * yy).sum(1)
        off = (jnp.abs(net.row(heat) - at) * ok).sum() / (ok.sum() + 1)
        return spot + 0.3 * (jnp.abs(mean - at) * ok).sum() / (ok.sum() + 1) + jnp.mean(jnp.maximum(sure, 0) - sure * ok + jnp.log1p(jnp.exp(-jnp.abs(sure)))), off

    @jax.jit
    def step(p, m, v, t, lr, *batch):
        (_, off), g = jax.value_and_grad(loss, has_aux=True)(p, *batch)
        norm = jnp.sqrt(sum(jnp.sum(a * a) for a in jax.tree.leaves(g)))
        g = jax.tree.map(lambda a: a * jnp.minimum(1, 5 / norm), g)
        m = jax.tree.map(lambda a, b: 0.9 * a + 0.1 * b, m, g)
        v = jax.tree.map(lambda a, b: 0.999 * a + 0.001 * b * b, v, g)
        return jax.tree.map(lambda a, b, c: a - lr * (b / (1 - 0.9 ** t)) / (jnp.sqrt(c / (1 - 0.999 ** t)) + 1e-8), p, m, v), m, v, off

    def keep(name):
        np.savez_compressed(name, **{f"{a}/{b}": np.asarray(w, np.float16) for a, q in p.items() for b, w in q.items()})

    start, t, run, told = time.time(), 0, 0.0, 0
    while (done := (time.time() - start) / 60 / minutes) < 1:
        i = np.sort(rng.integers(len(x), size=size))
        t += 1
        px, at = x[i].copy(), rows[i].copy()
        turn = rng.random(size) < 0.5
        px[turn], at[turn] = px[turn, :, ::-1], at[turn, ::-1]
        ok = ~np.isnan(at)
        p, m, v, off = step(p, m, v, t, rate * min(1, t / 100) * 0.5 * (1 + np.cos(np.pi * done)), spoil(rng, px, 0.6, 0.7, 0.4), np.nan_to_num(at).astype(np.float32), ok.astype(np.float32))
        run = 0.98 * run + 0.02 * float(off)
        if done * 12 > told:
            told += 1
            keep(os.path.join(DATA, "edge.half.npz"))                   # in case the machine stops
            print(f"{done:.0%} step {t} off by {8 * run / (1 - 0.98 ** t):.2f} px", flush=True)
    keep(net.EDGE)


def check(file=None, folder="edge_check"):
    """From picture to distance, on pictures from other trials, with a camera's faults but knowing where the neck points."""
    import net
    from look_train import spoil
    x, rows, extra = load(folder)
    find, here = net.EdgeFinder(file or net.EDGE), eyes.lens((0, 0, 0), RAISE)
    r, sure = [], []
    for k in range(0, len(x), 50):
        a, b = net._edge(find.p, spoil(np.random.default_rng(k), x[k:k + 50]))
        r.append(np.asarray(a) * 8 + 3.5), sure.append(np.asarray(b))
    r, sure, there = np.concatenate(r), np.concatenate(sure), ~np.isnan(rows)
    off = np.abs(r - rows)[there]
    print(f"{len(x)} pictures; row of the edge off by median {np.median(off):.2f} px, 95% within {np.percentile(off, 95):.1f}")
    print(f"says it sees the edge: {np.mean(sure[there] > 0.5):.1%} of columns where it shows, {np.mean(sure[~there] > 0.5):.1%} of the others")
    for name, pick in (("table", (extra[:, 7] == 0) & (extra[:, 8] == 0)), ("island", (extra[:, 7] == 0) & (extra[:, 8] == 1)), ("other tops", extra[:, 7] == 1)):
        got, ideal = [], []
        for k in np.flatnonzero(pick):
            e = extra[k]
            axes = eyes.aim(here, e[2:5], e[5], e[6])
            for out, f in ((got, eyes.border(r[k], sure[k], here, axes, e[1])), (ideal, eyes.border(np.nan_to_num(rows[k]), there[k], here, axes, e[1]))):
                out.append(np.nan if f is None else (f - e[0]) * 1000)
        for what, o in (("from the network", got), ("from the true rows", ideal)):
            o = np.array(o)
            g = o[~np.isnan(o)]
            print(f"  {name:10s} {what:18s} distance for {len(g)} of {len(o)}: off by median {np.median(np.abs(g)):.1f} mm, lean {np.median(g):+.1f}, 95% within {np.percentile(np.abs(g), 95):.0f}, worst {np.abs(g).max():.0f}")


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("what", choices=["make", "train", "check"])
    a.add_argument("--pictures", type=int, default=6000)
    a.add_argument("--first", type=int, default=34000)
    a.add_argument("--each", type=int, default=200)
    a.add_argument("--jobs", type=int, default=4)
    a.add_argument("--out", default=os.path.join(DATA, "edge"))
    a.add_argument("--minutes", type=float, default=20)
    a.add_argument("--more", action="store_true", help="go on from robots/edge.npz instead of from nothing")
    a.add_argument("--file")
    o = a.parse_args()
    if o.what == "train":
        train(o.minutes, more=o.more)
    elif o.what == "check":
        check(o.file, os.path.basename(o.out) if o.out != a.get_default("out") else "edge_check")
    else:
        os.makedirs(o.out, exist_ok=True)
        jobs = [(o.first + i, o.each, o.out) for i in range(math.ceil(o.pictures / o.each)) if not os.path.exists(os.path.join(o.out, f"{o.first + i}.npz"))]
        with mp.get_context("spawn").Pool(o.jobs) as pool:
            for k, _ in enumerate(pool.imap_unordered(shard, jobs)):
                print(f"{k + 1}/{len(jobs)}", flush=True)
