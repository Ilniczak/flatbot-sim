"""The robot as its own program sees it: commands go out and measurements come back, both imperfect.

Nothing here hands the controller the true state of the world. `where`, `look`, `ahead` and `joints` carry the errors listed in
robots/xlerobot.json under "errors", and what an arm hides from the head camera is not seen. The neck is assumed to turn the camera
towards the mug or the edge; both are found at a known height, so an ordinary colour camera will do. The driver for the real machine, real.py, offers these same methods.
"""
import math

import mujoco
import numpy as np

import eyes
from basics import DT, FOLDED, FRONT, JOINTS, TICK, turned
from ways import SCAN_Z


class Robot:
    def __init__(self, m, d, physics, errors, rng, scale=1.0, foot_z=None):
        self.m, self.d, self.p, self.e, self.rng = m, d, physics, errors, rng
        self.e = {k: v["sd"] * scale for k, v in errors.items()}
        g = lambda s, n=None: rng.normal(0, 1, n) * s
        self.steps = round(DT / m.opt.timestep)
        self.play = math.radians(physics["servo_play"]) + TICK          # so close to its target a servo no longer pushes
        self.spot, self.off = None, np.zeros(3)
        self.time = 0.0
        self.q = {s: [m.joint(f"{s}_{j}").qposadr[0] for j in JOINTS] for s in ("left", "right")}
        self.u = {s: [m.actuator(f"{s}_{j}").id for j in JOINTS] for s in ("left", "right")}
        self.b = [m.joint(f"base_{k}").qposadr[0] for k in ("x", "y", "turn")]
        self.v = [m.actuator(f"base_{k}").id for k in ("x", "y", "turn")]
        self.zero = {s: g(self.e["calibration"], 6) for s in self.q}                    # each joint's zero is a little off, for good
        self.lost = np.array([*g(self.e["place"], 2), g(self.e["heading"])])              # so is the idea of where the robot is ...
        self.skew = np.array([*g(self.e["camera"], 2), g(self.e["camera"] * 0.6)])        # ... and where the camera sits
        self.odd = [g(self.e["size"]), g(self.e["size"] / 2), g(self.e["handle"])]        # the mug's height, radius and handle are misjudged too
        self.flat = m.body("flat").id if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "flat") >= 0 else -1
        self.slip = 1 + g(self.e["slip"], 3)
        self.lean = {s: np.zeros(6) for s in self.q}
        self.want = {s: np.array(FOLDED[s]) for s in self.q}
        self.body = np.zeros(3)
        self.late = [np.zeros(3)] * 2
        self.foot = np.array([physics["arm_foot_x"], physics["arm_foot_y"], (foot_z or physics["arm_foot_z"]) + physics["arm_raise"]])          # as designed; this robot's own may be a few millimetres off
        self.lens, self.chassis = np.array([0.127, 0.0, 1.171 + physics["arm_raise"]]), m.body("chassis").id
        self.eyes, self.edges, self.pictures, self.scene, self.point = None, None, 20, {}, None        # see `open_eyes`
        self.pace = 1                           # control ticks from one look at an edge to the next
        self.seed, self.moved = int(rng.bit_generator.state["state"]["state"] % 2 ** 32), {}
        self.dice = np.random.default_rng(self.seed)          # the scanner's own, so that everything else stays the same with and without it
        self.reach = self.dice.normal() * self.e["scan"]                                  # it reads a little long or short, for good
        self.counts = False                     # it is told where it is, see `where`
        self.after = None                       # called after every physics step, for the referee
        self.mug = m.body("mug").id if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "mug") >= 0 else None
        for s in self.q:
            d.qpos[self.q[s]] = FOLDED[s]
        mujoco.mj_forward(m, d)

    # -- measurements -------------------------------------------------------------------------------------------------
    def joints(self, side):
        q = self.d.qpos[self.q[side]] + self.zero[side]
        return np.round(q / TICK) * TICK

    def load(self, side):
        """Motor effort as a share of its maximum, as the servo reports it."""
        return np.round(self.d.actuator_force[self.u[side]] / self.p["servo_torque"], 2)

    def where(self):
        x, y, t = self.d.qpos[self.b]
        n = self.rng.normal(0, 1, 3) * [self.e["place_jitter"], self.e["place_jitter"], self.e["heading_jitter"]]
        return np.array([x, y, t]) + self.lost + n

    def hidden(self, point):
        """Does some part of the robot stand between the head camera and this point of the world?"""
        x, y, t = self.d.qpos[self.b]
        c, s = math.cos(t), math.sin(t)
        o = np.array([x + c * self.lens[0], y + s * self.lens[0], self.lens[2]])
        v, hit = point - o, np.zeros(1, np.int32)
        far = np.linalg.norm(v)
        g = mujoco.mj_ray(self.m, self.d, o, v / far, None, 1, self.chassis, hit, None)
        return 0 <= g < far - 0.01 and self.m.body_rootid[self.m.geom_bodyid[hit[0]]] == self.m.body_rootid[self.chassis]

    def open_eyes(self, camera, finder, rng, scene, edges=None):
        """From now on the mug, and with `edges` the edge of the furniture too, is found in pictures instead of being handed over with an error.
        scene: colours and light for the camera."""
        self.eyes, self.finder, self.film, self.scene, self.pictures = camera, finder, rng, scene, 4
        self.edges, self.pace = edges, 10 if edges else 1
        self.crooked = rng.normal(0, 1, 2) * self.e["neck"]
        self.gain = rng.uniform(0.75, 1.2) * rng.uniform(0.92, 1.08, 3)

    def picture(self, at):
        """Point the camera at `at` (robot's frame) and take a picture."""
        base, a = self.d.qpos[self.b], self.m.joint("mug").qposadr[0]
        now = np.array([*base, *at])
        if self.point is None or np.abs(now - self.point).max() > 0.01:
            self.point, self.loose = now, self.film.normal(0, 1, 2) * self.e["neck_play"]
        c, s = math.cos(base[2]), math.sin(base[2])
        there = [base[0] + c * at[0] - s * at[1], base[1] + s * at[0] + c * at[1], at[2]]
        frame = [self.time, *base, *np.concatenate([self.d.qpos[self.q[k]] for k in ("left", "right")]), *self.d.qpos[a:a + 7], 0.0]
        pan, tilt = self.crooked + self.loose
        raw = self.eyes.shoot(frame=[float(v) for v in frame], at=[float(v) for v in there], pan=float(pan), tilt=float(tilt), size=[self.mug_size["height"], self.mug_size["radius"]], **self.scene)
        return np.clip(raw * self.gain + self.film.normal(0, 4, raw.shape), 0, 255)

    def photo(self, at, height):
        """What look() returns, worked out from a picture alone."""
        raw = self.picture(at)
        points, sure = self.finder(raw)
        self.saw = (self.time, raw, points, sure)
        if sure < 0.5:
            return None
        eye = eyes.lens((0, 0, 0), self.lens[2] - eyes.LENS[1])         # where the drawing says the camera is; it may be a few millimetres off
        k = eyes.measure(points, eye, eyes.aim(eye, at), height)
        return k + [*self.skew, 0, 0, 0]

    def look(self, at=None, height=None):
        """The mug as the head camera sees it, in the robot's own frame, or None when it is out of view:
        centre of its foot (3), height, radius, and the bearing of its handle."""
        if self.mug is None:
            return None
        if self.eyes:
            return self.photo(at, height)
        x, y, t = self.d.qpos[self.b]
        p = self.d.xpos[self.mug] - [x, y, 0]
        c, s = math.cos(t), math.sin(t)
        r = np.array([c * p[0] + s * p[1], -s * p[0] + c * p[1], p[2]])
        far = math.hypot(r[0] - 0.127, r[1])
        if not 0.05 < far < 1.6 or abs(math.atan2(r[1], r[0] - 0.127)) > 0.7:
            return None
        rim = [self.d.xpos[self.mug] + self.d.xmat[self.mug].reshape(3, 3) @ [self.mug_size["radius"] * math.cos(a), self.mug_size["radius"] * math.sin(a), self.mug_size["height"]] for a in np.arange(8) * math.pi / 4]
        if sum(self.hidden(k) for k in rim) > 4:                       # at least half of the rim has to be in sight
            return None
        if self.spot is None or np.linalg.norm(self.d.xpos[self.mug] - self.spot[1]) > 0.01 or math.hypot(x - self.spot[0][0], y - self.spot[0][1]) > 0.05:
            self.spot, self.off = ((x, y), self.d.xpos[self.mug].copy()), self.rng.normal(0, 1, 3) * self.e["see_spot"] * [1, 1, 0.6]
        n = self.rng.normal(0, 1, 6) * (self.e["see"] + self.e["see_far"] * far * far)
        R = self.d.xmat[self.mug]
        return np.array([*(r + self.skew + self.off + n[:3]), self.mug_size["height"] + self.odd[0] + n[3], self.mug_size["radius"] + self.odd[1] + n[4], turned(math.atan2(R[3], R[0]) - t + self.odd[2] + 10 * n[5])])

    def ahead(self, height, guess):
        """How far in front of the cart the edge of a table is whose top is `height` above the floor, seen by the head camera. None when hidden.
        guess: where it should be by the map or the last look, so that the neck can turn there."""
        if self.edges:
            eye = eyes.lens((0, 0, 0), self.lens[2] - eyes.LENS[1])
            at = eyes.brink(eye, guess + 0.176, height)
            raw = self.picture(at)
            rows, sure = self.edges(raw)
            self.brink = (self.time, raw, rows, sure)
            far = eyes.border(rows, sure, eye, eyes.aim(eye, at), height)
            if far is None or abs(far - 0.176 - guess) > 0.2:              # nothing, or something else
                return None
            return far - 0.176 + self.skew[0]
        height -= 0.02
        x, y, t = self.d.qpos[self.b]
        c, s = math.cos(t), math.sin(t)
        best, seen, hit = 2.0, 0, np.zeros(1, np.int32)
        for side in (-0.18, 0.0, 0.18):
            o = np.array([x + c * 0.176 - s * side, y + s * 0.176 + c * side, height])
            g = mujoco.mj_ray(self.m, self.d, o, np.array([c, s, 0.0]), None, 1, self.m.body("chassis").id, hit, None)
            if g >= 0 and self.m.geom_bodyid[hit[0]] == self.flat:
                if self.hidden(o + g * np.array([c, s, 0.0])):
                    continue
                best, seen = min(best, g), seen + 1
            elif g < 0:
                seen += 1
        if not seen:
            return None
        return best + self.skew[0] + self.rng.normal(0, self.e["see"] + self.e["see_far"] * best)

    def scan(self):
        """Points a distance scanner on the front of the cart sees around it, in the robot's own frame."""
        x, y, t = self.d.qpos[self.b]
        c, s = math.cos(t), math.sin(t)
        o = np.array([x + c * FRONT, y + s * FRONT, SCAN_Z])
        a = np.linspace(-2.1, 2.1, 121)
        v = np.stack([np.cos(a + t), np.sin(a + t), 0 * a], 1)
        hit, far = np.zeros(len(a), np.int32), np.zeros(len(a))
        mujoco.mj_multiRay(self.m, self.d, o, v.ravel(), None, 1, self.m.body("chassis").id, hit, far, None, len(a), 4.0)
        ok = (hit >= 0) & (far > 0.02)
        ok[ok] = self.m.geom_bodyid[hit[ok]] == self.flat
        far = far + self.reach + self.dice.normal(0, 1, len(a)) * self.e["scan"]
        p = np.stack([FRONT + far * np.cos(a), far * np.sin(a)], 1)[ok]
        for k, (u, v) in enumerate(p):                                  # the drawing is not exact: seen from it, things stand a little aside
            tile = (round(x + c * u - s * v), round(y + s * u + c * v))
            if tile not in self.moved:
                self.moved[tile] = np.random.default_rng([self.seed, tile[0] + 100, tile[1] + 100]).normal(0, 1, 2) * self.e["drawing"]
            i, j = self.moved[tile]
            p[k] += [c * i + s * j, -s * i + c * j]
        return p

    def push(self):
        """How hard the wheels work, as a share of what they can."""
        return float(np.abs(self.d.actuator_force[self.v[:2]]).max() / self.p["base_push"])

    # -- commands -----------------------------------------------------------------------------------------------------
    def drive(self, v, w):
        """Forward speed and turning speed, m/s and rad/s. Two driven wheels: there is no sideways."""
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

    def tick(self):
        for s in self.q:                                              # the servos sag under load; watching the encoders takes most of that out
            gap = self.want[s] - self.joints(s)
            self.lean[s][:5] = np.clip(self.lean[s][:5] + 2.5 * DT * np.clip(gap[:5], -0.15, 0.15), -0.3, 0.3)
        self.late = [*self.late[1:], self.body.copy()]                # commands reach the wheels one step late
        v = self.late[0] * self.slip
        t = self.d.qpos[self.b[2]]
        self.d.ctrl[self.v] = [math.cos(t) * v[0] - math.sin(t) * v[1], math.sin(t) * v[0] + math.cos(t) * v[1], v[2]]
        q, u = [*self.q["left"], *self.q["right"]], [*self.u["left"], *self.u["right"]]
        goal = np.concatenate([self.want[s] - self.zero[s] + self.lean[s] for s in ("left", "right")])
        for _ in range(self.steps):
            gap = goal - self.d.qpos[q]
            self.d.ctrl[u] = self.d.qpos[q] + np.sign(gap) * np.maximum(np.abs(gap) - self.play, 0)
            mujoco.mj_step(self.m, self.d)
            if self.after:
                self.after()
        self.time += DT
