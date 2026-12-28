"""Teaches the eyes from the pictures of look_data.py and writes robots/eyes.npz.

    .venv/bin/python sim/look_train.py far --minutes 4      # the mug in the whole picture
    .venv/bin/python sim/look_train.py near --minutes 25    # five points from close up
    .venv/bin/python sim/look_train.py check                # both together, on pictures they never saw
"""
import argparse
import glob
import os
import time

import jax
import jax.numpy as jnp
import numpy as np

import eyes
import net

DATA = os.path.join(eyes.ROOT, "sim", "data")
SEEN = 0.5


def load(part, keys):
    files = sorted(glob.glob(os.path.join(DATA, part, "*.npz")))
    zs = [np.load(f) for f in files]
    return [np.concatenate([z[k] for z in zs]) for k in keys]


def spoil(rng, x, shade=0.5, dark_most=0.55, person=0.0):
    """What a real camera does to a picture: exposure, colour cast, contrast, noise and a little blur."""
    n = len(x)
    r = lambda lo, hi, *s: rng.uniform(lo, hi, (n, 1, 1, *s)).astype(np.float32)
    x = x.astype(np.float32) / 255
    soft = (x + np.roll(x, 1, 1) + np.roll(x, 1, 2) + np.roll(x, (1, 1), (1, 2))) / 4
    x = np.where(rng.random((n, 1, 1, 1)) < 0.5, x, (soft + np.roll(soft, (-1, -1), (1, 2))) / 2)
    x = np.clip(x * r(0.6, 1.25, 1) * r(0.85, 1.15, 3), 0, 1) ** r(0.7, 1.4, 1)
    h, w = x.shape[1:3]
    yy, xx = np.mgrid[:h, :w].astype(np.float32) / max(h, w)
    for k in np.flatnonzero(rng.random(n) < shade):                       # shadows with a soft edge: of whoever stands there, of a hand
        dark = np.ones((h, w), np.float32)
        for _ in range(rng.integers(1, 4)):
            a, b, c, soft = rng.uniform(0, 6.28), rng.uniform(0, 1), rng.uniform(0, h / w), rng.uniform(0.005, 0.08)
            u, v = np.cos(a) * (xx - b) + np.sin(a) * (yy - c), -np.sin(a) * (xx - b) + np.cos(a) * (yy - c)
            d = u if rng.random() < 0.5 else 0.5 * (np.hypot(u / rng.uniform(0.05, 0.3), v / rng.uniform(0.05, 0.3)) - 1) * 0.15
            dark *= 1 - rng.uniform(0.1, dark_most) / (1 + np.exp(np.clip(d / soft, -30, 30)))
        x[k] *= dark[..., None]
    for k in np.flatnonzero(rng.random(n) < person):                    # the shadow of whoever stands in front: head, shoulders and arms reaching in from below
        knots = np.sort(rng.uniform(-0.1, 1.1, rng.integers(3, 8)))
        top = np.interp(xx[0], knots, rng.uniform(0.0, 1.3, len(knots)) * h / w)
        d = (top[None] - yy) / rng.uniform(0.004, 0.04)
        x[k] *= (1 - rng.uniform(0.15, 0.7) / (1 + np.exp(np.clip(d, -30, 30))))[..., None] ** rng.uniform(0.8, 1.2, 3).astype(np.float32)
    return np.clip(x + rng.normal(0, 1, x.shape).astype(np.float32) * r(0, 0.05, 1), 0, 1)


def train(which, minutes, size, rate=2e-3, more=False):
    rng, near = np.random.default_rng(0), which == "near"
    x, true, seen = load("train", ["near" if near else "small", "true", "seen"])
    print(which, x.shape, flush=True)
    p = net.make(jax.random.PRNGKey(0), 5 if near else 1)
    if more:
        p = jax.tree.map(jnp.asarray, np.load(os.path.join(DATA, which + ".npy"), allow_pickle=True).item())
    m, v = jax.tree.map(jnp.zeros_like, p), jax.tree.map(jnp.zeros_like, p)

    def loss(p, x, at, share):
        heat, sure = net.run(p, x)
        n, h, w, k = heat.shape
        flat = jax.nn.log_softmax(heat.reshape(n, h * w, k), 1)
        yy, xx = jnp.mgrid[:h, :w]
        g = jnp.exp(-((xx[None, ..., None] * 2 + 0.5 - at[:, None, None, :, 0]) ** 2 + (yy[None, ..., None] * 2 + 0.5 - at[:, None, None, :, 1]) ** 2) / (2 * 2.5 ** 2)).reshape(n, h * w, k)
        g = g / (g.sum(1, keepdims=True) + 1e-6)
        ok = (share > 0.2).astype(jnp.float32)                          # nothing can be learned about where a hidden mug is
        inside = ((at > 0).all(-1) & (at < jnp.array([w * 2, h * 2])).all(-1)).astype(jnp.float32) * ok[:, None]
        spot = (-(g * flat).sum(1) * inside).sum() / (inside.sum() + 1)
        off = (jnp.abs(net.where(heat) - at).mean(-1) * inside).sum() / (inside.sum() + 1)
        yes = (share >= SEEN).astype(jnp.float32)
        return spot + 0.5 * off + jnp.mean(jnp.maximum(sure, 0) - sure * yes + jnp.log1p(jnp.exp(-jnp.abs(sure)))), off

    @jax.jit
    def step(p, m, v, t, lr, *batch):
        (_, off), g = jax.value_and_grad(loss, has_aux=True)(p, *batch)
        norm = jnp.sqrt(sum(jnp.sum(a * a) for a in jax.tree.leaves(g)))
        g = jax.tree.map(lambda a: a * jnp.minimum(1, 5 / norm), g)
        m = jax.tree.map(lambda a, b: 0.9 * a + 0.1 * b, m, g)
        v = jax.tree.map(lambda a, b: 0.999 * a + 0.001 * b * b, v, g)
        return jax.tree.map(lambda a, b, c: a - lr * (b / (1 - 0.9 ** t)) / (jnp.sqrt(c / (1 - 0.999 ** t)) + 1e-8), p, m, v), m, v, off

    start, t, run, told = time.time(), 0, 0.0, 0
    while (done := (time.time() - start) / 60 / minutes) < 1:
        i = np.sort(rng.integers(len(x), size=size))
        t += 1
        if near:
            free = x.shape[1] - net.SIDE
            c = rng.integers(0, free + 1, (size, 2))
            px = np.stack([x[k, b:b + net.SIDE, a:a + net.SIDE] for k, (a, b) in zip(i, c)])
            at = true[i, :10].reshape(size, 5, 2) - c[:, None]
            wide = net.SIDE
        else:
            px, at, wide = x[i], ((true[i, 10:12] - 1.5) / 4)[:, None], x.shape[2]
        turn = rng.random(size) < 0.5                                   # mirrored, a mug is still a mug; its rim's sides change places
        px, at = px.copy(), at.copy()
        px[turn] = px[turn, :, ::-1]
        at[turn, :, 0] = wide - 1 - at[turn, :, 0]
        if near:
            at[turn] = at[turn][:, [0, 1, 3, 2, 4]]
        lr = rate * min(1, t / 100) * 0.5 * (1 + np.cos(np.pi * done))
        p, m, v, off = step(p, m, v, t, lr, spoil(rng, px), at.astype(np.float32), seen[i])
        run = 0.98 * run + 0.02 * float(off)
        if done * 12 > told:
            told += 1
            np.save(os.path.join(DATA, which + ".half.npy"), jax.tree.map(np.asarray, p), allow_pickle=True)          # in case the machine stops
            print(f"{done:.0%} step {t} off by {run / (1 - 0.98 ** t):.2f} px", flush=True)
    np.save(os.path.join(DATA, which + ".npy"), jax.tree.map(np.asarray, p), allow_pickle=True)


def check():
    """The whole chain on pictures from other trials."""
    parts = [np.load(os.path.join(DATA, w + ".npy"), allow_pickle=True).item() for w in ("far", "near")]
    net.save(*parts)
    x, small, true, seen = load("check", ["near", "small", "true", "seen"])
    rng, off, sure, far, jump = np.random.default_rng(1), [], [], [], []
    for k in range(0, len(x), 50):
        s = slice(k, k + 50)
        at = np.asarray(net._run(parts[0], spoil(rng, small[s]))[0])[:, 0] * 4 + 1.5
        d = np.round(at - true[s, 10:12]).astype(int)
        far.append(np.hypot(*d.T))
        free = (x.shape[1] - net.SIDE) // 2
        c = free + np.clip(d, -free, free)
        jump.append((np.abs(d) > free).any(1))
        pts, ok = net._run(parts[1], spoil(rng, np.stack([a[v:v + net.SIDE, u:u + net.SIDE] for a, (u, v) in zip(x[s], c)])))
        off.append(np.linalg.norm(np.asarray(pts) - (true[s, :10].reshape(-1, 5, 2) - c[:, None]), axis=-1))
        sure.append(np.asarray(ok))
    off, sure, far, jump = map(np.concatenate, (off, sure, far, jump))
    good = seen >= SEEN
    print(f"{good.sum()} of {len(x)} pictures show the mug")
    print("whole picture: off by median %.1f px, 95%% within %.1f; %d outside the close-up" % (np.median(far[good]), np.percentile(far[good], 95), jump[good].sum()))
    for i, n in enumerate(("foot", "rim", "rim left", "rim right", "handle")):
        print(f"  {n:10s} median {np.median(off[good, i]):.2f} px   95% within {np.percentile(off[good, i], 95):.2f}   worst {off[good, i].max():.0f}")
    print(f"says it sees the mug: {np.mean(sure[good] > 0.5):.1%} of those it can see, {np.mean(sure[seen < 0.2] > 0.5):.1%} of those it cannot")


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("what", choices=["far", "near", "check"])
    a.add_argument("--minutes", type=float, default=5)
    a.add_argument("--more", action="store_true", help="go on from the last network instead of from nothing")
    o = a.parse_args()
    check() if o.what == "check" else train(o.what, o.minutes, 32, more=o.more)
