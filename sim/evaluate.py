"""Many trials, and an honest number: the share that worked, with its 95% interval.

    .venv/bin/python sim/evaluate.py --trials 100 [--raise-arms 0.10 0.125] [--noise 1] [--jobs 3] [--out results.json]
"""
import argparse
import collections
import json
import math
import multiprocessing as mp
import time

import scene
from trial import trial


def wilson(k, n, z=1.96):
    if not n:
        return 0.0, 1.0
    p = k / n
    a, b, c = p + z * z / (2 * n), z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)), 1 + z * z / n
    return max(0.0, (a - b) / c), min(1.0, (a + b) / c)


def one(job):
    seed, kw = job
    return trial(seed, **kw)


def run(work, jobs=3):
    """work: (seed, settings for trial) pairs."""
    if jobs == 1:
        return [one(w) for w in work]
    with mp.get_context("spawn").Pool(jobs) as pool:
        return pool.map(one, work, chunksize=1)


def report(rows, title=""):
    k, n = sum(r["ok"] for r in rows), len(rows)
    lo, hi = wilson(k, n)
    print(f"{title}{k}/{n} worked = {k / n:.0%}  (95% interval {lo:.0%} to {hi:.0%})")
    why = collections.Counter((", ".join(r["why"]), (r["said"] or "robot believed it was done").split("[")[0]) for r in rows if not r["ok"])
    for (w, s), c in why.most_common(8):
        print(f"   {c:3d} x {w}  |  {s}")
    return k, n


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("--trials", type=int, default=60)
    a.add_argument("--first", type=int, default=1000)
    a.add_argument("--jobs", type=int, default=3)
    a.add_argument("--noise", type=float, default=1.0)
    a.add_argument("--spread", type=float, default=1.0)
    a.add_argument("--raise-arms", type=float, nargs="+", help="one or more mounting heights above stock, metres; each gets the same seeds")
    a.add_argument("--set", nargs="*", default=[], metavar="NAME=VALUE", help="fix physics values of robots/xlerobot.json, e.g. finger_friction=0.2")
    a.add_argument("--out")
    a.add_argument("--eyes", nargs="?", const=True, choices=["mug"], default=False, help="find the mug and the edges of the furniture (or the mug only) in pictures from the head camera; arms at +0.13 only")
    o = a.parse_args()
    t = time.time()
    heights = sorted(set(o.raise_arms or [0.0]))
    fixed = {k: float(v) for k, v in (s.split("=") for s in o.set)}
    rows = run([(s, dict(see=o.eyes, noise=o.noise, spread=o.spread, change={**fixed, "arm_raise": h})) for s in range(o.first, o.first + o.trials) for h in heights], o.jobs)
    for r, h in zip(rows, heights * o.trials):
        r["raise"] = h
    for h in heights:
        report([r for r in rows if r["raise"] == h], f"arms +{h * 100:g} cm: ")
    print(f"{time.time() - t:.0f} s of computing for {sum(r['time'] for r in rows) / 60:.0f} min of robot time")
    print("The interval covers chance only, not whether the guessed values in robots/xlerobot.json are right. Quote a height on seeds that did not choose it.")
    if o.out:
        json.dump(rows, open(o.out, "w"))
