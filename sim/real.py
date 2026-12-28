"""The real robot, offering the program the same methods as the simulated one in robot.py.

What belongs to this one machine (ports, joint zeros, where the camera sits) comes from robots/real.json, filled in by setup_robot.py.
Every tick sends one set of commands and reads every servo once. Anything odd raises a Fault, and whoever runs the program stops the wheels.
"""
import json
import math
import os
import threading
from collections import deque

import numpy as np

import arm
import eyes
import parts
from basics import DT, FRONT, JOINTS, ROOT, TICK, turned
from parts import ACCEL, D, GOAL, I, LIMIT, MODE, P, SPEED, STATE, TORQUE, Fault

FILE = os.path.join(ROOT, "robots", "real.json")
STALL, STALL_AMPS, IDLE_AMPS = 2.94, 2.7, 0.18   # N m and A at 12 V, from the servo's data sheet
TOP_WHEEL = 3000 * TICK                         # rad/s, just under what the servo can do
JUMP = 0.15                                     # rad; no smooth movement asks for more than this in one tick
JAW_JUMP = 1.2                                   # the jaw may open at once
COLD, HOT, FLAT = 0, 65, 10.8                   # degrees, degrees, volts
RAYS = np.linspace(-2.1, 2.1, 121)


def load(file=FILE):
    return json.load(open(file))


def missing(c, right=None):
    """What still has to be measured or set before this robot may run."""
    sides = [s for s in ("left", "right") if s == "left" or (c["right_arm"] if right is None else right)]
    need = [f"{s}_{j}" for s in sides for j in JOINTS] + ["head_pan", "head_tilt", "wheel_left", "wheel_right"]
    out = [f"motors.{k}" for k in need if c["motors"][k]["sign"] is None or c["motors"][k]["zero"] is None and not k.startswith("wheel")]
    return out + [f"{a}.{b}" for a in ("ports", "camera", "furniture", "wheels") for b, v in c[a].items() if v is None]


class Real:
    counts = True                               # it knows where it is by counting wheel turns, so the count can be put right: see `stand`

    def __init__(self, c, physics, buses, lidar, camera, finder=None, edges=None, clock=None, start=None):
        """c: robots/real.json; physics: {name: value}; buses: {"one": Bus, "two": Bus}; clock: something with monotonic() and sleep()."""
        import time
        self.c, self.p, self.buses, self.lidar, self.camera, self.finder, self.edges = c, physics, buses, lidar, camera, finder, edges
        self.clock = clock or time
        self.sides = ["left", *(["right"] if c["right_arm"] else [])]
        self.foot = np.array(c["foot"], float)
        self.pictures, self.pace = 4, 10
        self.names = [f"{s}_{j}" for s in self.sides for j in JOINTS] + ["head_pan", "head_tilt", "wheel_left", "wheel_right"]
        self.m = c["motors"]
        self.who = {b: {self.m[k]["id"]: k for k in self.names if self.m[k]["bus"] == b} for b in buses}
        self.pose = np.array(start if start is not None else c["start"], float)
        self.body = np.zeros(3)
        self.neck = np.zeros(2)
        self.wheel, self.past = None, deque(maxlen=150)                 # last wheel counts; where robot and neck were lately
        self.weak, self.saw, self.brink, self.beat, self.off = 0, None, None, None, False
        self.guard = threading.Lock()
        self.born = self.next = self.clock.monotonic()
        self.time = 0.0
        self.s = {}
        self.read()
        self.want = {s: self.joints(s) for s in ("left", "right")}
        self.lean = {s: np.zeros(6) for s in self.sides}
        self.sent = {s: self.want[s].copy() for s in self.sides}

    # -- waking up and going to sleep ----------------------------------------------------------------------------------------
    def bus(self, k):
        return self.buses[self.m[k]["bus"]], self.m[k]["id"]

    def wake(self):
        """Set the servos up and switch them on, holding everything where it is."""
        for k in self.names:
            b, i = self.bus(k)
            if int.from_bytes(b.read(i, parts.MODEL, 2), "little") != parts.STS3215:
                raise Fault(f"{k} is not an STS3215")
            b.write(i, TORQUE, (0,))
            wheel = k.startswith("wheel")
            b.set_for_good(i, MODE, (int(wheel),))
            b.set_for_good(i, parts.DELAY, (0,))
            if wheel:
                b.write(i, SPEED, (0, 0))
                b.write(i, ACCEL, (35,))                                # 0.34 m/s2 at most: braking has to keep up, tipping takes four times as much
            else:
                for at, v in ((P, 16), (I, 0), (D, 32)):
                    b.set_for_good(i, at, (v,))
                b.write(i, ACCEL, (254,))
                b.write(i, SPEED, (0, 0))                               # no limit but the motor's own
                b.write(i, LIMIT, parts.unsigned(500 if k.endswith("jaw") else 1000, 15))
        self.read()
        for s in self.sides:
            self.want[s] = self.joints(s)
            self.sent[s] = self.want[s].copy()
        self.neck = self.head()
        self.send()
        for k in self.names:
            b, i = self.bus(k)
            b.write(i, TORQUE, (1,))
        if self.lidar:
            self.lidar.start()
        self.next = self.clock.monotonic()

    def halt(self):
        """Wheels stop, arms hold what they hold. Must work whatever state things are in."""
        self.off = True
        self.body[:] = 0
        for k in ("wheel_left", "wheel_right"):
            try:
                b, i = self.bus(k)
                b.write_all(SPEED, {i: (0, 0)})
                b.write(i, SPEED, (0, 0))
            except Exception:
                pass

    def limp(self):
        """Switch every motor off. The arms drop."""
        for k in self.names:
            try:
                b, i = self.bus(k)
                b.write(i, TORQUE, (0,))
            except Exception:
                pass

    def watch(self, late=0.4):
        """For the real clock only: a second pair of eyes that stops the wheels when the program hangs."""
        def look():
            import time
            while not self.off:
                time.sleep(0.05)
                if self.beat is not None and time.monotonic() - self.beat > late and self.body.any():
                    self.halt()
        threading.Thread(target=look, daemon=True).start()

    # -- once per tick ----------------------------------------------------------------------------------------------------------
    def counts_of(self, k, angle):
        return self.m[k]["zero"] + self.m[k]["sign"] * angle / TICK

    def angle_of(self, k):
        m = self.m[k]
        return ((self.s[k]["at"] - m["zero"]) * m["sign"]) * TICK

    def send(self):
        goals = {b: {} for b in self.buses}
        for s in self.sides:
            to = self.want[s] + self.lean[s]
            if not np.isfinite(to).all():
                raise Fault(f"bad joint command {to}")
            jump = np.abs(self.want[s] - self.sent[s])
            if jump[:5].max() > JUMP or jump[5] > JAW_JUMP:
                raise Fault(f"the {s} arm was told to jump by {np.round(jump, 2).tolist()}")
            self.sent[s] = self.want[s].copy()
            for j, q in zip(JOINTS, to):
                lo, hi = (-0.17, 1.75) if j == "jaw" else arm.LIMITS[j]
                k = f"{s}_{j}"
                goals[self.m[k]["bus"]][self.m[k]["id"]] = parts.unsigned(np.clip(self.counts_of(k, np.clip(q, lo, hi)), 0, 4095), 15)
        for k, q in zip(("head_pan", "head_tilt"), self.neck):
            goals[self.m[k]["bus"]][self.m[k]["id"]] = parts.unsigned(np.clip(self.counts_of(k, q), 0, 4095), 15)
        for b, g in goals.items():
            if g:
                self.buses[b].write_all(GOAL, g)
        v, w = self.body[0], self.body[2]
        r, half = self.c["wheels"]["radius"], self.c["wheels"]["track"] / 2
        turn = np.array([v - w * half, v + w * half]) / r
        turn *= min(1.0, TOP_WHEEL / max(1e-9, np.abs(turn).max()))     # too fast for one wheel: slow both, so that the curve stays the same
        self.asked = turn
        with self.guard:
            if self.off and self.body.any():
                raise Fault("stopped: the program was too slow")
            out = {}
            for k, x in zip(("wheel_left", "wheel_right"), turn):
                out.setdefault(self.m[k]["bus"], {})[self.m[k]["id"]] = parts.unsigned(self.m[k]["sign"] * x / TICK, 15)
            for b, g in out.items():
                self.buses[b].write_all(SPEED, g)

    def read(self):
        for b, who in self.who.items():
            if who:
                for i, raw in self.buses[b].read_all(list(who), STATE, 15).items():
                    self.s[who[i]] = parts.state(raw)
        now = self.clock.monotonic()
        bad = [f"{k} {s['heat']} degrees" for k, s in self.s.items() if s["heat"] > HOT]
        if bad:
            raise Fault("too hot: " + ", ".join(bad))
        self.weak = self.weak + 1 if min(s["volts"] for s in self.s.values()) < FLAT else 0
        if self.weak > 50:
            raise Fault("the battery is flat")
        self.count(now)
        self.past.append((now, *self.pose, *self.head()))
        if self.lidar:
            self.lidar.poll(now)
        self.time, self.beat = now - self.born, now

    def count(self, now):
        """Add up the turns of the wheels."""
        at = np.array([self.s[k]["at"] * self.m[k]["sign"] for k in ("wheel_left", "wheel_right")], float)
        if self.wheel is not None:
            if now - self.past[-1][0] > 0.5 and self.body.any():
                raise Fault("lost count of the wheels")
            step = ((at - self.wheel + 2048) % 4096 - 2048) * TICK * self.c["wheels"]["radius"]
            far, by = step.mean(), (step[1] - step[0]) / self.c["wheels"]["track"]
            t = self.pose[2] + by / 2
            self.pose += [far * math.cos(t), far * math.sin(t), by]
        self.wheel = at

    def tick(self):
        for s in self.sides:                                            # the servos sag under load; watching the encoders takes most of that out
            gap = self.want[s] - self.joints(s)
            self.lean[s][:5] = np.clip(self.lean[s][:5] + 2.5 * DT * np.clip(gap[:5], -0.15, 0.15), -0.3, 0.3)
        self.send()
        now = self.clock.monotonic()
        self.next += DT
        if self.next < now - DT:                                        # a picture took its time: do not try to catch up
            self.next = now
        if self.next > now:
            self.clock.sleep(self.next - now)
        self.read()

    def breathe(self):
        """Let a moment pass with everything held as it is."""
        self.clock.sleep(DT)
        self.read()

    # -- measurements -------------------------------------------------------------------------------------------------------------
    def joints(self, side):
        return np.array([self.angle_of(f"{side}_{j}") for j in JOINTS]) if side in self.sides else np.zeros(6)

    def load(self, side):
        """Motor effort as a share of its maximum. The servo reports how hard its motor is driven, which is less than the share of torque."""
        return np.array([self.s[f"{side}_{j}"]["load"] for j in JOINTS]) * self.c["jaw_effort"]

    def head(self):
        return np.array([self.angle_of("head_pan"), self.angle_of("head_tilt")])

    def where(self):
        return self.pose.copy()

    def stand(self, fix):
        """The scanner says the count is off by `fix`: count on from the right place. Returns what is left to put right."""
        self.pose = self.pose + fix
        self.pose[2] = turned(self.pose[2])
        c, s = math.cos(fix[2]), math.sin(fix[2])                       # and the way there turns along, about where the robot is now
        x, y = self.pose[:2]
        old = np.array([k[1:3] for k in self.past]) + fix[:2] - [x, y]
        new = old @ np.array([[c, s], [-s, c]]) + [x, y]
        self.past = deque([(k[0], *q, k[3] + fix[2], *k[4:]) for k, q in zip(self.past, new)], maxlen=self.past.maxlen)
        return np.zeros(3)

    def then(self, t):
        """(x, y, heading, pan, tilt) at some moment of the last seconds; several moments at once give several rows."""
        a = np.array(self.past)
        return np.stack([np.interp(t, a[:, 0], np.unwrap(a[:, k]) if k == 3 else a[:, k]) for k in range(1, 6)], -1)

    def push(self):
        """How hard the wheels work, as a share of what they can: by their current, and by whether they turn as told."""
        free = max(IDLE_AMPS, self.c["wheels"]["idle_amps"] or 0)
        amps = max(self.s[k]["amps"] for k in ("wheel_left", "wheel_right"))
        force = STALL * max(0.0, amps - free) / (STALL_AMPS - IDLE_AMPS) / self.c["wheels"]["radius"]
        got = np.array([self.s[k]["speed"] * self.m[k]["sign"] * TICK for k in ("wheel_left", "wheel_right")])
        stuck = ((np.abs(self.asked) > 0.7) & (got * np.sign(self.asked) < 0.35 * np.abs(self.asked))).any()
        return 1.0 if stuck else 2 * force / self.p["base_push"]

    def scan(self):
        """Points the scanner saw in its last full turn, in the robot's own frame as it stands now."""
        now = self.past[-1][0]
        k = np.array([s for s in self.lidar.seen if s[0] > now - 0.13]).reshape(-1, 3)
        c = self.c["lidar"]
        if len(k) == 0:
            if self.time > 5 and (not self.lidar.seen or self.lidar.seen[-1][0] < now - 1):
                raise Fault("the scanner is silent")
            return np.zeros((0, 2))
        a = turned(k[:, 1] * (1 if c["upside_down"] else -1) + c["turn"])
        ok = (k[:, 2] > 0.05) & (k[:, 2] < 4.0) & (np.abs(a) < 2.12)
        k, a = k[ok], a[ok]
        q = np.stack([c["x"] + k[:, 2] * np.cos(a), c["y"] + k[:, 2] * np.sin(a)], 1)
        near = np.abs(a[:, None] - RAYS).argmin(0) if len(a) else []    # as many rays as in the simulation, spread evenly
        near = np.unique([i for i, r in zip(near, RAYS) if abs(a[i] - r) < 0.02]).astype(int)
        q, was = q[near], self.then(k[near, 0]).reshape(-1, 5)
        C, S = np.cos(was[:, 2]), np.sin(was[:, 2])                     # the robot moved while the scanner turned
        x, y = was[:, 0] + C * q[:, 0] - S * q[:, 1] - self.pose[0], was[:, 1] + S * q[:, 0] + C * q[:, 1] - self.pose[1]
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        return np.stack([c * x + s * y, -s * x + c * y], 1)

    # -- seeing -------------------------------------------------------------------------------------------------------------------
    def lens(self, pan):
        """Where the camera is, in the robot's frame: it sits a little ahead of the neck's axis."""
        x, y, z = self.c["camera"]["lens"]
        far = self.c["camera"]["ahead_of_neck"]
        return np.array([x - far + far * math.cos(pan), y + far * math.sin(pan), z])

    def turn_head(self, at, wait=True):
        """Point the camera at a place in the robot's frame. False when it is not there yet."""
        c = self.c["camera"]
        pan = 0.0
        for _ in range(3):
            v = np.asarray(at, float) - self.lens(pan)
            pan = math.atan2(v[1], v[0])
        goal = np.array([pan - c["pan"], math.atan2(v[2], math.hypot(v[0], v[1])) - c["tilt"]])
        near = np.abs(goal - self.head()).max() < math.radians(3)
        if np.abs(goal - self.neck).max() > math.radians(0.5):
            self.neck = goal
            if wait or not near:
                self.send_head()
        if not wait:
            return near
        still = 0
        for _ in range(75):
            was = self.head()
            self.breathe()
            still = still + 1 if np.abs(self.head() - was).max() < 0.003 and np.abs(goal - self.head()).max() < 0.05 else 0
            if still > 4:
                return True
        raise Fault("the neck does not follow")

    def send_head(self):
        for k, q in zip(("head_pan", "head_tilt"), self.neck):
            b, i = self.bus(k)
            b.write_all(GOAL, {i: parts.unsigned(np.clip(self.counts_of(k, q), 0, 4095), 15)})

    def axes(self, pan, tilt):
        """The camera's axes, by where the neck really points."""
        c = self.c["camera"]
        p, t = pan + c["pan"], tilt + c["tilt"]
        f = [math.cos(p) * math.cos(t), math.sin(p) * math.cos(t), math.sin(t)]
        a, b = math.cos(c["roll"]), math.sin(c["roll"])
        return eyes.aim(np.zeros(3), f) @ np.array([[a, -b, 0], [b, a, 0], [0, 0, 1]])

    def frame(self, after):
        """The next picture taken later than `after`: (where the robot and its neck were, picture)."""
        for _ in range(60):
            got = self.camera.latest(after)
            if got:
                self.shot = got[0]
                return self.then(got[0]), got[1]
            self.breathe()
        raise Fault("the camera has stopped")

    def look(self, at=None, height=None):
        """The mug in the robot's frame, or None. The robot has to stand still; this waits for the neck and for a new picture."""
        self.turn_head(at)
        was, raw = self.frame(max(self.clock.monotonic() - 0.03, getattr(self, "shot", 0.0)))
        points, sure = self.finder(raw)
        self.saw = (self.time, raw, points, sure)
        if sure < 0.5:
            return None
        return eyes.measure(points, self.lens(was[3] + self.c["camera"]["pan"]), self.axes(was[3], was[4]), height)

    def ahead(self, height, guess):
        """How far in front of the cart the edge of the table is, or None."""
        slow = abs(self.body[0]) < 0.002
        if not self.turn_head(eyes.brink(self.lens(0.0), guess + 0.176, height), wait=slow and np.abs(self.neck - self.head()).max() > 0.05):
            return None
        was, raw = self.frame(self.clock.monotonic() - (0.03 if slow else 0.2))
        eye, axes = self.lens(was[3] + self.c["camera"]["pan"]), self.axes(was[3], was[4])
        rows, sure = self.edges(raw)
        self.brink = (self.time, raw, rows, sure)
        far = eyes.border(rows, sure, eye, axes, height)
        if far is None:
            return None
        far -= 0.176 + (self.pose[:2] - was[:2]) @ [math.cos(was[2]), math.sin(was[2])]           # it has driven on since the picture was taken
        return far if abs(far - guess) <= 0.2 else None

    # -- commands -------------------------------------------------------------------------------------------------------------------
    def drive(self, v, w):
        """Forward speed and turning speed, m/s and rad/s, reached gently. Two driven wheels: there is no sideways."""
        top, grow = self.p["base_speed"], self.p["base_accel"] * DT
        v, w = np.clip(v, -top, top), np.clip(w, -0.9, 0.9)
        self.body[0] += np.clip(v - self.body[0], -2 * grow, 2 * grow) if abs(v) < abs(self.body[0]) else np.clip(v - self.body[0], -grow, grow)
        self.body[2] += np.clip(w - self.body[2], -5 * grow, 5 * grow)

    def aim(self, side, q=None, jaw=None):
        if q is not None:
            if not np.isfinite(q).all():
                raise ValueError(f"bad joint command {q}")
            self.want[side][:5] = q
        if jaw is not None:
            self.want[side][5] = jaw
