"""A stand-in for the real robot's hardware: servos, scanner and camera that answer byte by byte, with the simulated flat behind them.

The driver in real.py cannot tell the difference, so the whole task can be tried on it before there is a robot:
    .venv/bin/python sim/bench.py --trials 8 --first 0 [--eyes] [--jobs 4]
"""
import argparse
import copy
import math
import multiprocessing as mp
import sys
from collections import deque

import mujoco
import numpy as np

import eyes
import parts
import scene
from basics import FRONT, ISLAND, JOINTS, START, TABLE, TICK
from parts import ACCEL, CENTRE, GOAL, LIMIT, MODE, SPEED, STATE, TORQUE, Fault
from real import IDLE_AMPS, STALL, STALL_AMPS, Real, load
from referee import Referee
from robot import Robot
from task import Failed, Fetch
from trial import ways


class World:
    """Time, and the physics that goes on while it passes. `r` is the simulated robot, used for its body and its errors only."""

    def __init__(self, r, c, rng):
        self.r, self.c, self.rng, self.t, self.done = r, c, rng, 0.0, 0
        self.servo = {(m["bus"], m["id"]): k for k, m in c["motors"].items()}
        self.mem = {k: bytearray(128) for k in c["motors"]}
        self.neck, self.loose, self.aimed = np.zeros(2), np.zeros(2), np.zeros(2)
        self.crooked = rng.normal(0, 1, 2) * r.e["neck"]
        self.turned, self.wheel, self.spin = np.zeros(2), np.zeros(2), np.zeros(2)        # what the wheels have rolled, are told, and do
        self.film = deque(maxlen=20)
        self.phase = 0.0
        self.said = {"one": bytearray(), "two": bytearray(), "lidar": bytearray()}
        self.scanning = False
        self.garble = 0.0                       # share of replies that arrive damaged
        self.broken = set()                     # servos that no longer answer
        for k, m in self.mem.items():
            m[parts.MODEL:parts.MODEL + 2] = parts.STS3215.to_bytes(2, "little")
            m[LIMIT:LIMIT + 2] = (1000).to_bytes(2, "little")
            m[62], m[63] = 121, 30
        self.show()

    # the clock the driver goes by
    def monotonic(self):
        return self.t

    def sleep(self, s):
        self.t += s
        h = self.r.m.opt.timestep
        while self.done * h < self.t - 1e-9:
            self.step(h)
            self.done += 1
            if self.done % 16 == 0:
                self.film.append((self.done * h, self.r.d.qpos.copy(), self.neck + self.crooked + self.loose))
            if self.scanning and self.done % 5 == 0:
                self.rays(5 * h)

    def word(self, k, at, bit=15):
        return parts.signed(self.mem[k][at], self.mem[k][at + 1], bit)

    def angle(self, k, counts):
        m = self.c["motors"][k]
        return (counts - m["zero"]) * m["sign"] * TICK

    def step(self, h):
        r, c = self.r, self.c
        u = r.d.ctrl
        for s in ("left", "right"):
            for j, q, a, z in zip(JOINTS, r.q[s], r.u[s], r.zero[s]):
                k = f"{s}_{j}"
                here = r.d.qpos[q]
                gap = self.angle(k, self.word(k, GOAL)) - z - here if self.mem[k][TORQUE] == 1 else 0.0
                u[a] = here + math.copysign(max(abs(gap) - r.play, 0), gap)
        to = np.array([self.angle(k, self.word(k, GOAL)) if self.mem[k][TORQUE] == 1 else q for k, q in zip(("head_pan", "head_tilt"), self.neck)])
        self.neck += np.clip(to - self.neck, -3 * h, 3 * h)
        if np.abs(to - self.aimed).max() > 0.01:
            self.aimed, self.loose = to, self.rng.normal(0, 1, 2) * r.e["neck_play"]
        for i, k in enumerate(("wheel_left", "wheel_right")):
            on = self.mem[k][TORQUE] == 1 and self.mem[k][MODE] == 1
            goal = self.word(k, SPEED) * c["motors"][k]["sign"] * TICK if on else 0.0
            grow = (self.mem[k][ACCEL] or 254) * 100 * TICK * h                # 0 stands for no limit
            self.wheel[i] += np.clip(goal - self.wheel[i], -grow, grow)
        R, L = c["wheels"]["radius"], c["wheels"]["track"]
        t = r.d.qpos[r.b[2]]
        v, w = self.wheel.mean() * R, (self.wheel[1] - self.wheel[0]) * R / L
        u[r.v] = [math.cos(t) * v, math.sin(t) * v, w]
        was = r.d.qpos[r.b].copy()
        mujoco.mj_step(r.m, r.d)
        if r.after:
            r.after()
        dx, dy, by = r.d.qpos[r.b] - was
        far = math.cos(t) * dx + math.sin(t) * dy
        roll = np.array([far - by * L / 2, far + by * L / 2]) / R       # wheels without slip roll as far as the cart gets
        self.turned += roll
        self.spin += 0.05 * (roll / h - self.spin)

    def show(self):
        """Put into the servos' memory what they would measure now."""
        r, c = self.r, self.c
        def put(k, at, speed, load, amps):
            m = self.mem[k]
            m[STATE:STATE + 6] = parts.unsigned(at, 15) + parts.unsigned(speed, 15) + parts.unsigned(np.clip(load, -1, 1) * 1000, 10)
            m[69:71] = parts.unsigned(amps / 0.0065, 15)
        for s in ("left", "right"):
            for j, q, a, z in zip(JOINTS, r.q[s], r.u[s], r.zero[s]):
                k, m = f"{s}_{j}", c["motors"][f"{s}_{j}"]
                put(k, m["zero"] + m["sign"] * (r.d.qpos[q] + z) / TICK, 0, m["sign"] * r.d.actuator_force[a] / r.p["servo_torque"] / c["jaw_effort"], 0.2)
        for k, q in zip(("head_pan", "head_tilt"), self.neck):
            put(k, c["motors"][k]["zero"] + c["motors"][k]["sign"] * q / TICK, 0, 0, 0.1)
        t, f = r.d.qpos[r.b[2]], r.d.actuator_force[r.v]
        ahead, turn = math.cos(t) * f[0] + math.sin(t) * f[1], f[2] / c["wheels"]["track"]
        for i, k in enumerate(("wheel_left", "wheel_right")):
            torque = (ahead / 2 + (turn if i else -turn)) * c["wheels"]["radius"]
            sign = c["motors"][k]["sign"]
            put(k, (sign * self.turned[i] / TICK) % 4096, sign * self.spin[i] / TICK, 0, IDLE_AMPS + abs(torque) / STALL * (STALL_AMPS - IDLE_AMPS))

    def hear(self, bus, raw):
        """A packet from the driver: answer as the servos on this bus would."""
        who, n, what, data = raw[2], raw[3], raw[4], raw[5:-1]
        assert raw[:2] == b"\xff\xff" and n == len(data) + 2 and ~sum(raw[2:-1]) & 255 == raw[-1], "the driver sent a bad packet"
        self.sleep(0.0005)
        self.show()

        def say(i, out=b""):
            if (bus, i) in self.servo and self.servo[bus, i] not in self.broken:
                p = bytearray(b"\xff\xff" + bytes((i, len(out) + 2, 0)) + out)
                p.append(~sum(p[2:]) & 255)
                if self.rng.random() < self.garble:
                    p[self.rng.integers(len(p))] ^= 1 << self.rng.integers(8)
                self.said[bus] += p
        if what == parts.Bus.SYNC_READ:
            for i in data[2:]:
                if (bus, i) in self.servo:
                    say(i, bytes(self.mem[self.servo[bus, i]][data[0]:data[0] + data[1]]))
        elif what == parts.Bus.SYNC_WRITE:
            at, size = data[0], data[1]
            for j in range(2, len(data), size + 1):
                self.put(bus, data[j], at, data[j + 1:j + 1 + size])
        elif (bus, who) in self.servo:
            if what == parts.Bus.WRITE:
                self.put(bus, who, data[0], data[1:])
            say(who, bytes(self.mem[self.servo[bus, who]][data[0]:data[0] + data[1]]) if what == parts.Bus.READ else b"")

    def put(self, bus, i, at, data):
        k = self.servo.get((bus, i))
        if k and k not in self.broken:
            assert at not in (MODE, parts.DELAY, parts.P, parts.D, parts.I) or self.mem[k][parts.LOCK] == 0, f"address {at} is locked"
            if at == TORQUE and data[0] == CENTRE:                       # from now on, where it stands is the middle
                m = self.c["motors"][k]
                m["zero"] += 2048 - self.word(k, STATE)
                return
            self.mem[k][at:at + len(data)] = data

    def rays(self, span):
        """The scanner turns clockwise, ten times a second; the readings of the last `span` seconds."""
        r = self.r
        p = r.scan()
        a, far = np.arctan2(p[:, 1], p[:, 0] - FRONT), np.hypot(p[:, 0] - FRONT, p[:, 1])
        c = self.c["lidar"]
        there = (-(a - c["turn"])) % (2 * math.pi)
        end = self.phase + span * 10 * 2 * math.pi
        for x in np.arange(math.ceil(self.phase / 0.0175), math.ceil(end / 0.0175)) * 0.0175:
            x %= 2 * math.pi
            k = np.abs((there - x + math.pi) % (2 * math.pi) - math.pi)
            d = far[k.argmin()] if len(k) and k.min() < 0.0175 else 0.0
            q6, q2 = round(math.degrees(x) * 64), round(d * 4000)
            first = x < 0.0175
            self.said["lidar"] += bytes((15 << 2 | (1 if first else 2), (q6 & 127) << 1 | 1, q6 >> 7, q2 & 255, q2 >> 8))
        self.phase = end % (2 * math.pi)


class Port:
    def __init__(self, world, name):
        self.w, self.name = world, name

    @property
    def in_waiting(self):
        return len(self.w.said[self.name])

    def reset_input_buffer(self):
        self.w.said[self.name].clear()

    def read(self, n):
        b = self.w.said[self.name]
        if len(b) < n:
            self.w.sleep(0.004)                                         # nothing more is coming: it waits in vain
        out = bytes(b[:n])
        del b[:n]
        return out

    def write(self, raw):
        if self.name == "lidar":
            self.w.scanning = raw == parts.Lidar.SCAN
            if self.w.scanning:
                self.w.said["lidar"] += parts.Lidar.HEAD
        else:
            self.w.hear(self.name, bytes(raw))


class Film:
    """The camera: pictures arrive some time after they were taken."""

    def __init__(self, world, shooter=None, look=None, delay=0.09):
        self.w, self.shooter, self.style, self.delay = world, shooter, look or {}, delay

    def latest(self, after):
        w, r = self.w, self.w.r
        ready = [k for k in w.film if after < k[0] <= w.t - self.delay]
        if not ready:
            return None
        t, q, (pan, tilt) = ready[-1]
        if self.shooter is None:
            return t, (q, pan, tilt)
        base, a = q[r.b], r.m.joint("mug").qposadr[0]
        eye = eyes.lens(base, r.lens[2] - eyes.LENS[1])
        p = base[2] + pan
        at = eye + [math.cos(p) * math.cos(tilt), math.sin(p) * math.cos(tilt), math.sin(tilt)]
        frame = [t, *base, *np.concatenate([q[r.q[k]] for k in ("left", "right")]), *q[a:a + 7], 0.0]
        raw = self.shooter.shoot(frame=[float(v) for v in frame], at=[float(v) for v in at], pan=0.0, tilt=0.0, size=[r.mug_size["height"], r.mug_size["radius"]], **self.style)
        return t, np.clip(raw * r.gain + r.film.normal(0, 4, raw.shape), 0, 255)


def blind(r):
    """Stand-ins for the networks when no pictures are drawn: the right pixels, plus an error as large as the networks make."""
    mug = r.m.joint("mug").qposadr[0]

    def world(q, pan, tilt):
        eye = eyes.lens(q[r.b], r.lens[2] - eyes.LENS[1])
        p = q[r.b[2]] + pan
        return eye, eyes.aim(eye, eye + [math.cos(p) * math.cos(tilt), math.sin(p) * math.cos(tilt), math.sin(tilt)])

    def finder(raw):
        q, pan, tilt = raw
        eye, axes = world(q, pan, tilt)
        w, x, y, z = q[mug + 3:mug + 7]
        px = eyes.project(eyes.marks(q[mug:mug + 3], r.mug_size["height"], r.mug_size["radius"], math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)), eye), eye, axes)
        now = r.d.qpos.copy()
        r.d.qpos[:] = q
        mujoco.mj_kinematics(r.m, r.d)
        rim = [q[mug:mug + 3] + [r.mug_size["radius"] * math.cos(a), r.mug_size["radius"] * math.sin(a), r.mug_size["height"]] for a in np.arange(8) * math.pi / 4]
        seen = sum(not r.hidden(k) for k in rim) >= 4 and (np.abs(px[1] - [eyes.W / 2, eyes.H / 2]) < [eyes.W / 2, eyes.H / 2]).all()
        r.d.qpos[:] = now
        mujoco.mj_kinematics(r.m, r.d)
        return px + r.rng.normal(0, 1.2, px.shape), 1.0 if seen else 0.0

    def edges(raw):
        q, pan, tilt = raw
        eye, axes = world(q, pan, tilt)
        ahead = abs(math.sin(q[r.b[2]])) < 0.7
        rows, sure = np.zeros(len(eyes.COLS)), np.zeros(len(eyes.COLS))
        for i, x in enumerate(eyes.COLS):                               # where the line of the edge crosses this column
            a, b = eyes.ray((x, 0), eye, axes), eyes.ray((x, eyes.H), eye, axes)
            top = ISLAND if not ahead else TABLE
            axis, at = (0, TABLE["edge_x"]) if ahead else (1, ISLAND["edge_y"])
            lo, hi = 0.0, 1.0
            f = lambda k: (lambda v: v[2] < 0 and (eye + v * ((top["height"] - eye[2]) / v[2]))[axis] < at)(a + (b - a) * k)
            if not f(1.0) or f(0.0):
                continue
            for _ in range(20):
                mid = (lo + hi) / 2
                lo, hi = (lo, mid) if f(mid) else (mid, hi)
            rows[i], sure[i] = hi * eyes.H, 1.0
        return rows + r.rng.normal(0, 1.0, len(rows)), sure
    return finder, edges


def ready(seed, true=None):
    """A robot that has been set up: made-up but plausible zeros and directions of its motors, everything measured."""
    rng = np.random.default_rng([seed, 7])
    c = copy.deepcopy(load())
    for k, m in c["motors"].items():
        m["sign"] = int(rng.choice([-1, 1]))
        lo, hi = dict(lift=(-0.174, 3.32), elbow=(-0.174, 3.14), jaw=(-0.17, 1.75)).get(k.split("_")[1], (0, 0))
        m["zero"] = 0 if k.startswith("wheel") else int(2048 - m["sign"] * (lo + hi) / 2 / TICK + rng.integers(-60, 60))
    c["wheels"].update(track=0.45, idle_amps=IDLE_AMPS)
    c["ports"].update(one="fake", two="fake", lidar="fake")
    c["lidar"]["turn"] = float(rng.choice([0.0, math.pi / 2, math.pi]))
    return c


def machine(seed, spread=1.0, noise=1.0, see=False, arm_raise=0.13, at_table=False):
    """The driver on top of the stand-in hardware, in the same flat and with the same errors as trial.trial()."""
    rng = np.random.default_rng(seed)
    params = scene.load_params()
    p = scene.vary(params, rng, spread)
    p["arm_raise"] = arm_raise
    w, near = ways(params, arm_raise)
    mug = scene.mug_spec(rng, spread)
    at = (round(TABLE["edge_x"] + 0.13, 4) + spread * rng.uniform(-0.035, 0.05), TABLE["y"] + spread * rng.uniform(-0.12, 0.12), TABLE["height"] + 0.0005)
    yaw = math.pi / 2 + spread * rng.uniform(-math.pi, math.pi)
    start = (START[0] + spread * rng.uniform(-0.1, 0.1), START[1] + spread * rng.uniform(-0.1, 0.1), START[2] + spread * rng.uniform(-0.15, 0.15))
    if at_table:
        start = (TABLE["edge_x"] - FRONT - 0.03, at[1] - p["arm_foot_y"], 0.0)
    m, d = scene.build(p, mug, at, yaw, near=near, start=start)
    r = Robot(m, d, p, params["errors"], rng, noise, params["physics"]["arm_foot_z"]["value"])
    r.mug_size = mug
    true = ready(seed)
    world = World(r, true, np.random.default_rng([seed, 1]))
    if see:
        import trial
        from eyes import Camera
        from look_data import dress, light
        from net import EdgeFinder, Finder
        if "camera" not in trial._eyes:
            trial._eyes.update(camera=Camera(), finder=Finder())
        if "edges" not in trial._eyes:
            trial._eyes["edges"] = EdgeFinder()
        film = np.random.default_rng(seed + 1_000_000)
        r.open_eyes(trial._eyes["camera"], trial._eyes["finder"], film, {})
        slow = lambda f: lambda x: (world.sleep(0.03), f(x))[1]         # the networks take their time
        finder, edges = slow(trial._eyes["finder"]), slow(trial._eyes["edges"])
        camera = Film(world, trial._eyes["camera"], dict(mug=dress(film, mug["height"], mug["radius"], shaped=False), **light(film)))
    else:
        (finder, edges), camera = blind(r), Film(world)
    c = copy.deepcopy(true)                                             # what the driver believes is a little off
    g = np.random.default_rng([seed, 2]).normal(0, 1, 2) * noise
    c["wheels"]["radius"] *= 1 + 0.010 * g[0]
    c["wheels"]["track"] *= 1 + 0.015 * g[1]
    c["camera"]["lens"] = (r.lens + r.skew).tolist()
    c["foot"] = r.foot.tolist()
    c["furniture"] = {n: k["height"] + rng.normal(0, 1) * r.e["map_height"] for n, k in (("table", TABLE), ("island", ISLAND))}
    q = {k: params["physics"][k]["value"] for k in ("base_speed", "base_accel", "base_push")}
    buses = {b: parts.Bus(Port(world, b), b) for b in ("one", "two")}
    lidar = parts.Lidar(Port(world, "lidar"))
    real = Real(c, q, buses, lidar, camera, finder, edges, clock=world, start=np.array(start) + r.lost)
    return real, world, w


def trial(seed, see=False, noise=1.0, spread=1.0, limit=300, spoil=None):
    """The whole task through the driver. spoil(real, world, job) may break something on every tick."""
    real, world, w = machine(seed, spread, noise, see)
    r, said, job = world.r, None, None
    judge = Referee(r.m, r.d, ISLAND["top"])
    r.after = judge.step
    try:
        real.wake()
        for _ in range(75):
            real.tick()                                                 # the scanner needs a moment to get going
        drawn = [{**k, "height": real.c["furniture"][n]} for k, n in ((TABLE, "table"), (ISLAND, "island"))]
        job = Fetch(real, w, *drawn)
        for _ in job.run():
            real.tick()
            if spoil:
                spoil(real, world, job)
            if real.time > limit:
                raise Failed("out of time")
    except (Failed, Fault) as e:
        said = f"{job.step if job else 'waking'}: {type(e).__name__} {e}"
        real.halt()
        world.sleep(1.0)
    out = judge.verdict()
    true = r.d.qpos[r.b]
    out.update(seed=seed, said=said, time=round(real.time, 1), lost=np.round(real.where() - true, 3).tolist(), still=bool(np.abs(r.d.qvel[:3]).max() < 0.01), again=sum(b.lost for b in real.buses.values()))
    if said and out["ok"]:
        out["ok"], out["why"] = False, ["gave up"]
    return out


def _one(a):
    try:
        return trial(*a)
    except Exception:
        import traceback
        return dict(seed=a[0], ok=False, why=["broke down"], said=traceback.format_exc(), bumps={}, time=0, lost=None)


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("--trials", type=int, default=8)
    a.add_argument("--first", type=int, default=0)
    a.add_argument("--jobs", type=int, default=4)
    a.add_argument("--noise", type=float, default=1.0)
    a.add_argument("--eyes", action="store_true")
    o = a.parse_args()
    good = bumped = 0
    with mp.get_context("spawn").Pool(o.jobs) as pool:
        for k in pool.imap(_one, [(s, o.eyes, o.noise) for s in range(o.first, o.first + o.trials)]):
            good, bumped = good + k["ok"], bumped + bool(k["bumps"])
            print(k["seed"], "ok  " if k["ok"] else "FAIL", k["time"], "s, off by", k["lost"], *k["why"], k["said"] or "", k["bumps"] or "", flush=True)
    print(f"{good} of {o.trials} worked, {bumped} touched something")
    sys.exit(0)
