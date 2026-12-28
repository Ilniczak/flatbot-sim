"""The network behind the eyes: a small one that first finds the mug in the whole picture, then five points on it from close up."""
import os

import jax
import jax.numpy as jnp
import numpy as np

import eyes

EDGE = os.path.join(eyes.ROOT, "robots", "edge.npz")
FILE = os.path.join(eyes.ROOT, "robots", "eyes.npz")
SIDE = 128                                      # the close-up, in pixels


def conv(p, x, stride=1):
    return jax.lax.conv_general_dilated(x, p["w"], (stride, stride), "SAME", dimension_numbers=("NHWC", "HWIO", "NHWC")) + p["b"]


def layer(key, a, b, k=3):
    return {"w": jax.random.normal(key, (k, k, a, b)) * np.sqrt(2 / (k * k * a)), "b": jnp.zeros(b)}


def make(key, points, wide=(16, 32, 48, 64)):
    """Down four times, back up twice, with links across: heat maps at half the input's size, and one number for the whole picture."""
    k = iter(jax.random.split(key, 20))
    a, b, c, d = wide
    p = {"d0": layer(next(k), 3, a, 5), "d1": layer(next(k), a, b), "d1b": layer(next(k), b, b), "d2": layer(next(k), b, c), "d2b": layer(next(k), c, c), "d3": layer(next(k), c, d), "d3b": layer(next(k), d, d), "d3c": layer(next(k), d, d),
         "u2": layer(next(k), d + c, c), "u1": layer(next(k), c + b, b), "u0": layer(next(k), b + a, a), "out": layer(next(k), a, points, 1), "any": layer(next(k), d, 1, 1)}
    p["out"]["w"] *= 0.1
    return p


def up(x, like):
    return jnp.repeat(jnp.repeat(x, 2, 1), 2, 2)[:, :like.shape[1], :like.shape[2]]


def run(p, x):
    """Pictures (0 to 1) to heat maps at half size, and how surely the thing is in sight."""
    f = jax.nn.relu
    x0 = f(conv(p["d0"], (x - 0.5) * 3, 2))
    x1 = f(conv(p["d1b"], f(conv(p["d1"], x0, 2))))
    x2 = f(conv(p["d2b"], f(conv(p["d2"], x1, 2))))
    x3 = f(conv(p["d3b"], f(conv(p["d3"], x2, 2))))
    x3 = x3 + f(conv(p["d3c"], x3))
    y = f(conv(p["u2"], jnp.concatenate([up(x3, x2), x2], -1)))
    y = f(conv(p["u1"], jnp.concatenate([up(y, x1), x1], -1)))
    y = f(conv(p["u0"], jnp.concatenate([up(y, x0), x0], -1)))
    return conv(p["out"], y), conv(p["any"], x3).max((1, 2))[:, 0]


def where(heat):
    """The mean position under each heat map, in input pixels: (batch, points, 2) as column, row."""
    n, h, w, k = heat.shape
    q = jax.nn.softmax(heat.reshape(n, h * w, k), 1).reshape(n, h, w, k)
    return jnp.stack([(q.sum(1) * (jnp.arange(w) * 2 + 0.5)[:, None]).sum(1), (q.sum(2) * (jnp.arange(h) * 2 + 0.5)[:, None]).sum(1)], -1)


def save(far, near, file=FILE):
    np.savez_compressed(file, **{f"{n}/{a}/{b}": np.asarray(v, np.float16) for n, p in (("far", far), ("near", near)) for a, q in p.items() for b, v in q.items()})


def load(file=FILE):
    out = {"far": {}, "near": {}}
    with np.load(file) as z:
        for k in z.files:
            n, a, b = k.split("/")
            out[n].setdefault(a, {})[b] = jnp.asarray(z[k], jnp.float32)
    return out["far"], out["near"]


_run = jax.jit(lambda p, x: (lambda h, s: (where(h), jax.nn.sigmoid(s)))(*run(p, x)))


class Finder:
    def __init__(self, file=FILE):
        self.far, self.near = load(file)

    def __call__(self, picture):
        """Five points (see eyes.marks) in picture pixels and how surely at least half of the mug's rim is in sight."""
        x = np.asarray(picture, np.float32) / 255
        small = x.reshape(eyes.H // 4, 4, eyes.W // 4, 4, 3).mean((1, 3))
        at, _ = _run(self.far, small[None])
        mid = np.clip(np.round(np.asarray(at)[0, 0] * 4 + 1.5).astype(int), 0, [eyes.W - 1, eyes.H - 1])
        h = SIDE // 2
        pad = np.pad(x, ((h, h), (h, h), (0, 0)), mode="edge")
        for _ in range(2):                                              # look, centre on what was found, look again
            pts, sure = _run(self.near, pad[mid[1]:mid[1] + SIDE, mid[0]:mid[0] + SIDE][None])
            pts, last = np.asarray(pts)[0] - h + mid, mid
            mid = np.clip(np.round((pts[0] + pts[1]) / 2).astype(int), 0, [eyes.W - 1, eyes.H - 1])
            if abs(mid - last).max() < 6:
                break
        return pts, float(sure[0])


def edge(p, x):
    """For small pictures: in each column of the heat map, scores of the rows (batch, rows, columns) and how surely the edge is in sight there."""
    heat, _ = run(p, x)
    return heat[..., 0], heat[..., 1].max(1)


def row(heat):
    """The row of the edge in each column, in heat map rows: the mean near the highest score."""
    y = jnp.arange(heat.shape[1])[None, :, None]
    q = jax.nn.softmax(heat, 1) * (jnp.abs(y - heat.argmax(1)[:, None]) <= 3)
    return (q * y).sum(1) / q.sum(1)


_edge = jax.jit(lambda p, x: (lambda h, s: (row(h), jax.nn.sigmoid(s)))(*edge(p, x)))


class EdgeFinder:
    def __init__(self, file=EDGE):
        self.p = {}
        with np.load(file) as z:
            for k in z.files:
                a, b = k.split("/")
                self.p.setdefault(a, {})[b] = jnp.asarray(z[k], jnp.float32)

    def __call__(self, picture):
        """The row (in picture pixels) of the near edge of the table top at each of eyes.COLS, and how surely it is in sight there."""
        x = np.asarray(picture, np.float32) / 255
        r, sure = _edge(self.p, x.reshape(1, eyes.H // 4, 4, eyes.W // 4, 4, 3).mean((2, 4)))
        return np.asarray(r)[0] * 8 + 3.5, np.asarray(sure)[0]
