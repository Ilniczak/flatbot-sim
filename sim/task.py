"""Fetch the mug from the dining table and put it down on the kitchen island, as a fixed sequence of steps.

This is the program a real robot would run. It reads only the measurements in robot.py; whether it worked is judged elsewhere
(referee.py), from the true state it never sees. Every step is a generator that yields once per control tick.
"""
import math

import numpy as np

import arm
from basics import DT, FRONT, turned
from ways import TURNS

SLOPES = [math.radians(a) for a in (75, 65, 55, 45)]        # how steeply the hand may point down, steepest first
OPEN, LOOSE, SHUT = 0.90, 0.45, -0.10            # jaw angles: to go in, to let go inside the mug, and closed on nothing
DEEP, LEAD = 0.024, 0.024                       # how far the fingers reach below the rim, and how far outside the wall the fixed one goes in
NUDGE = (-0.003, -0.013, 0.007, -0.020)         # where along the arm to pinch, from straight beside the mug; the next one after a miss
OUTER, INNER, FELT = 0.018, 0.010, 0.02         # how far to move sideways when the fixed or the moving finger stood on the rim; the latter shows in the jaw's motor
THICK = 0.095                                   # a jaw stopped wider than this has the wall at a slant, and the mug would turn in it
SQUEEZE = 0.07                                  # how far past the mug's wall the jaw is told to go at first, and then
FIRM = (0.33, 0.43)                             # until its motor works this hard, as a share of its maximum: no two jaws are calibrated alike
GAP = 0.025                                     # how far from the edge of the furniture the cart stops: its camera may be a centimetre wrong
EASE = 0.03                                     # how much farther off it stays where the arm reaches far enough
PUSH, HELD = 0.5, 8                              # wheels working this hard for so many ticks have met something
FACE = 0.008                                    # the fixed finger's inner face sits this far off the hand's axis
CARRY = 0.215                                   # farthest the mug's centre may be from the arm's foot while driving
LOWER, PAST, STIRRED = 0.012, 0.015, 0.008      # after the jaws closed on nothing: how much deeper to go if the mug has not stirred, how much farther if it has
TRIES = 6
BLOCKED = 0.010                                 # this far from everything it was told in the last 0.2 s, the hand must have met something
MARGINS = (0.08, 0.05, 0.035, 0.02)       # room to leave on the way: as much as there is
SIDE = "left"
ASIDE = 0.03                                    # the cart stops with the mug this far to the outside of the arm, or the bent wrist meets the box of the neck beside it


class Failed(Exception):
    pass


class Stuck(Failed):
    """The wheels push against something."""


class Fetch:
    def __init__(self, robot, ways, table, island):
        self.r, self.ways, self.table, self.island = robot, ways, table, island
        self.step = "start"
        self.log = []
        self.tip = None                         # where the finger tips should be now, from the arm's foot
        self.roll, self.down, self.deep = 0.0, SLOPES[0], DEEP
        self.spot = self.edge = None            # where on the map the mug was last seen, and the edge of the furniture ahead
        self.placed = False
        self.fix = np.zeros(3)                  # told position and heading are off by this much, says the scanner
        self.aside = 0.0                        # how far to the left of where the camera says the mug has turned out to be: this error stays the same
        self.low = self.past = 0.0              # how far below, and how far beyond
        self.empty = None                       # where the mug stood when the jaws last closed on nothing
        self.hard, self.told = 0, (0.0, 0.0)    # for how long the wheels have been pushing, and the last command to them
        self.watch = False                      # whether to keep comparing while driving
        self.met = 0                            # how many times the hand has met the rim or gripped it badly

    def note(self, step):
        self.step = step
        self.log.append((round(self.r.time, 2), step))

    def run(self):
        r, t, i = self.r, self.table, self.island
        self.note("drive to table")
        yield from self.go((t["edge_x"] - 0.62, t["y"] - r.foot[1], 0.0))
        self.note("look for mug")
        mug = yield from self.see()
        at_table, at_island = self.choose_slope(mug[0] - t["edge_x"])
        self.note("line up with mug")
        yield from self.go((t["edge_x"] - 0.55, mug[1] - r.foot[1] - ASIDE, 0.0))
        yield from self.ready()
        self.note("close in on table")
        yield from self.close_in(self.spot[1] - r.foot[1] - ASIDE, 0.0, t["height"], GAP, self.spot[0] - at_table - r.foot[0])
        yield from self.pick()
        self.note("back away from table")
        yield from self.back(0.38)
        over = next((k for k in (0.045, 0.035) if all(arm.inverse(x, 0.0, self.height(i["height"] + k), self.down, self.roll, spare=0.02) for x in (self.carry, self.utmost))), 0.025)
        up = np.array([*self.tip[:2], self.height(i["height"] + over)])  # as far above the island as the arm can hold it
        if arm.inverse(*up, self.down, self.roll):                      # first up, then in: the straight way passes close to the arm's own foot
            yield from self.reach_to(up, 0.10)
        yield from self.reach_to([self.carry, 0.0, up[2]], 0.10)
        self.note("drive to island")
        yield from self.go((i["x"] + r.foot[1], i["edge_y"] - 0.62, math.pi / 2), "carrying")
        if not self.holding():
            raise Failed("lost the mug on the way")
        self.note("close in on island")
        yield from self.turn_to(math.pi / 2)
        yield from self.close_in(self.here()[0], math.pi / 2, i["height"], self.off)
        self.note("put down")
        yield from self.put_down(at_island)
        self.note("back away from island")
        yield from self.back(0.35)
        self.note("done")
        yield from self.wait(1.0)

    def choose_slope(self, inside):
        """The mug has to be put down exactly as it was picked up, so one slope of the hand must suit both places.
        Takes the steepest that leaves 3 cm to spare in reach, else the one with most to spare."""
        t, i, tall, wide = self.table["height"], self.island["height"], *self.size
        near_t = FRONT + GAP + inside - self.r.foot[0]                # the mug's centre from the arm's foot, with the cart right at the edge
        near_i = FRONT + GAP + wide + 0.02 - self.r.foot[0]
        best = None
        for down in SLOPES:
            self.down, self.deep = down, DEEP
            a, b, c = self.span(t, 0.06, True), self.span(i, 0.012, True), self.span(i, 0.025, False)
            if not (a and b and c):
                continue
            spare = min(a[1] - max(near_t, a[0]), b[1] - max(near_i, b[0]), min(CARRY, c[1]) - c[0])
            if best is None or spare > best[0]:
                best = (spare, down, self.deep, min(max(near_t, a[0] + 0.02, 0.20, min(near_t + EASE, a[1] - 0.04)), a[1] - 0.012), max(near_i, b[0] + 0.012), min(CARRY, c[0] + 0.02))
                room, self.utmost = b[1] - near_i, b[1] - 0.012
            if spare > 0.03:
                break
        if best is None or best[0] < 0:
            raise Failed("arm cannot reach both places at this mounting height")
        _, self.down, self.deep, at_table, at_island, self.carry = best
        self.off = GAP + float(np.clip(room - 0.05, 0.0, EASE))         # and the same at the island
        self.spare = best[0]
        return at_table, at_island

    def span(self, foot, lift, out):
        """Nearest and farthest the mug may stand from the arm's foot, on something `foot` high, for this slope of the hand."""
        ok = []
        for k in range(14, 90):
            x = k * 0.005
            spots = [(x, self.height(foot)), (x, self.height(foot + lift))]
            if out:                                                     # the fingers also have to slide on and off along the hand
                far = (self.deep + 0.015) / math.sin(self.down)
                for up in (-0.01, 0.0, 0.02):                           # a mug that shifted in the jaws is let go higher or lower than planned
                    spots += [(x, self.height(foot) + up), (x - far * math.cos(self.down), self.height(foot) + up + far * math.sin(self.down))]
            if all(arm.inverse(u, 0.0, z, self.down, 0.0, spare=0.02) for u, z in spots):
                ok.append(x)
        return (ok[0], ok[-1]) if ok else None

    def height(self, foot):
        """Height of the finger tips, from the arm's foot, when the mug held in them stands `foot` above the floor."""
        return foot + self.size[0] - self.deep - self.r.foot[2]

    def pick(self):
        """Grip the mug and lift it, trying again when it slips away."""
        for attempt in range(TRIES):
            self.note(f"grasp, try {attempt + 1}")
            ok = yield from self.grasp()
            if not ok:
                continue
            if not self.holding():
                self.empty = self.spot[:2].copy()                       # closed on nothing
            else:
                self.note("lift")
                yield from self.reach_to(self.tip + [0, 0, 0.06], 0.10)
                yield from self.wait(0.4)
                if self.holding():
                    yield from self.firm()
                    break
                yield from self.reach_to(self.tip - [0, 0, 0.055], 0.10)
            yield from self.let_go()
        else:
            raise Failed(f"no grip after {TRIES} tries")

    def here(self):
        """Where the robot is: as it was told, put right by what the scanner last showed."""
        return self.r.where() + self.fix

    def settle(self):
        """Compare the furniture around with the drawing, and learn how far off the told position is."""
        at = np.mean([self.r.where() for _ in range(5)], 0)
        now = self.ways.place(self.r.scan(), at + self.fix)
        off = None if now is None else now - at - self.fix
        if now is None or np.abs(off)[:2].max() > 0.35 or abs(off[2]) > 0.25:
            return
        step = off * (0.4 if self.placed else 1.0)
        self.fix, self.placed = self.fix + step, True
        if self.r.counts:                                               # it knows its place by counting wheel turns: let it count on from here
            self.fix = self.r.stand(self.fix)
        if self.spot is not None:                                       # what is on the map moves along
            self.spot[:2] += step[:2]

    def drive(self, v, w):
        self.r.drive(v, w)
        self.told = (v, w)
        self.hard = self.hard + 1 if self.r.push() > PUSH else 0
        if self.hard >= HELD:
            self.hard = 0
            raise Stuck("met something")

    def free(self):
        """Undo the last bit of the way."""
        v, w = self.told
        for _ in range(round(1.0 / DT)):
            self.r.drive(-0.06 * np.sign(v) if abs(v) > 0.005 else 0.0, -0.3 * np.sign(w) if abs(v) <= 0.005 else 0.0)
            yield
        yield from self.wait(0.4)

    # -- driving ------------------------------------------------------------------------------------------------------
    def wait(self, s):
        for _ in range(round(s / DT)):
            self.r.drive(0, 0)
            yield

    def turn_to(self, th, near=0.012):
        still = 0
        for _ in range(round(20 / DT)):
            e = turned(th - self.here()[2])
            self.drive(0, np.clip(2.2 * e, -0.7, 0.7))
            still = still + 1 if abs(e) < near else 0
            if still > 8:
                return
            yield
        raise Failed("could not turn")

    def straight(self, x, y, th, sign, top=None, near=0.008):
        """Drive to a point roughly ahead (sign 1) or behind (-1), steering back onto the line that ends there with heading th."""
        top = top or self.r.p["base_speed"]
        slow = self.r.p["base_accel"]
        for n in range(round(90 / DT)):
            if self.watch and n % 15 == 0:
                self.settle()
            px, py, pt = self.here()
            along = (x - px) * math.cos(th) + (y - py) * math.sin(th)
            off = -(x - px) * math.sin(th) + (y - py) * math.cos(th)
            left = along * sign
            if left < near:
                break
            lean = np.clip(1.6 * off, -0.35, 0.35) * sign
            self.drive(sign * min(top, math.sqrt(1.2 * slow * max(left, 0.0)) + 0.012), np.clip(2.0 * turned(th + lean - pt), -0.6, 0.6))
            yield
        else:
            raise Failed("could not get there")
        while abs(self.r.body[0]) > 0.001:
            self.r.drive(0, 0)
            yield

    def go(self, goal, shape="driving"):
        for left in (2, 1, 0):
            try:
                return (yield from self.follow(goal, shape))
            except Stuck:
                if not left:
                    raise
                yield from self.free()                                  # let go of it, look around again and find another way

    def follow(self, goal, shape):
        for _ in range(4):
            self.settle()
            yield from self.wait(0.1)
        way = None
        here = self.here()
        for margin in MARGINS:
            way = self.ways.route(self.clear(here, shape, margin), goal, shape, margin)
            if way:
                break
        if not way:
            raise Failed("no way through")
        self.way, self.watch = way, True
        for a, b in zip(way, way[1:]):
            if math.hypot(b[0] - a[0], b[1] - a[1]) < 1e-6:
                continue
            px, py, _ = self.here()
            ahead = (b[0] - a[0]) * math.cos(a[2]) + (b[1] - a[1]) * math.sin(a[2]) > 0
            yield from self.turn_to(a[2])
            self.settle()
            yield from self.straight(b[0], b[1], a[2], 1 if ahead else -1)
        yield from self.turn_to(goal[2])
        self.watch = False

    def clear(self, here, shape, margin):
        """The nearest pose that is free on the map: the robot stands somewhere real, so when the map says it stands in a cupboard, its position is off."""
        turn = 2 * math.pi / TURNS
        near = sorted(((i * 0.02, j * 0.02) for i in range(-5, 6) for j in range(-5, 6)), key=lambda k: math.hypot(*k))
        for i, j in near:
            if self.ways.fits(here[0] + i, here[1] + j, round(here[2] / turn) * turn, shape, margin)[0]:
                return np.array([here[0] + i, here[1] + j, here[2]])
        return here

    def close_in(self, across, th, height, gap, along=None):
        """The last stretch up to the furniture, slowly, watching its edge with the camera rather than trusting the map.
        When an arm hides the edge, the wheels tell how far the cart has come since it was last seen."""
        yield from self.turn_to(th)
        seen, c, s = [], math.cos(th), math.sin(th)
        last = 25 if self.r.pace == 1 else 3                            # looks to go by: pictures are few, and those from afar less exact
        mapped = self.table["edge_x"] if c > 0.5 else self.island["edge_y"]
        for n in range(round(40 / DT)):
            px, py, pt = self.here()
            gone = px * c + py * s
            now = self.r.ahead(height, (self.edge if seen else mapped - FRONT) - gone) if n % self.r.pace == 0 else None
            if now is not None:
                seen = [*seen[-24:], now + gone]                       # the edge, along the line the cart drives
            self.edge = np.median(seen[-last:]) if seen else None
            left = self.edge - gone - gap if seen else 1.0
            if along is not None:                                      # no need to go further than the arm needs
                left = min(left, along - (px * c + py * s))
            if left < 0.004 and len(seen) > 5:
                break
            off = (across + px * s - py * c) if abs(c) > 0.5 else (px - across) * s
            lean = np.clip(1.6 * off, -0.35, 0.35)
            command = (min(0.08, math.sqrt(1.2 * self.r.p["base_accel"] * max(left, 0.0)) + 0.01) if len(seen) > 5 else 0.0, np.clip(2.0 * turned(th + lean - pt), -0.4, 0.4))
            try:
                self.drive(*command)
            except Stuck:                                               # it is nearer than it looked: here will do
                yield from self.back(0.015)
                break
            yield
        else:
            raise Failed("never reached the edge")
        yield from self.wait(0.8)

    def back(self, far):
        x, y, t = self.here()
        yield from self.straight(x - far * math.cos(t), y - far * math.sin(t), t, -1, 0.15)

    # -- seeing -------------------------------------------------------------------------------------------------------
    def see(self, aside=False):
        """Average several looks. Returns the mug in the map's frame, and keeps it in the robot's own frame as self.mug."""
        got, at, n = [], [], self.r.pictures
        px, py, t = self.here()
        guess = self.spot[:2] if self.spot is not None else [self.table["edge_x"] + 0.13, self.table["y"]]
        dx, dy = guess[0] - px, guess[1] - py
        aim = np.array([math.cos(t) * dx + math.sin(t) * dy, -math.sin(t) * dx + math.cos(t) * dy, self.table["height"] + 0.05])          # where to point the camera
        for _ in range(2 * n):
            k = self.r.look(aim, self.table["height"])
            at.append(self.here())
            if k is not None:
                got.append(k)
            if len(got) >= n:
                break
            yield
        px, py, t = np.mean(at, 0)
        if len(got) < n:
            if aside and self.tip is not None:
                return (yield from self.peek())
            if self.spot is None:
                raise Failed("mug not in view")
            k = self.spot.copy()                                        # hidden behind the arm: trust the last sight of it
            dx, dy = k[0] - px, k[1] - py
            k[0], k[1], k[5] = math.cos(t) * dx + math.sin(t) * dy, -math.sin(t) * dx + math.cos(t) * dy, k[5] - t
        else:
            k = np.mean(got, 0)
            k[5] = math.atan2(np.mean([math.sin(g[5]) for g in got]), np.mean([math.cos(g[5]) for g in got]))
        self.mug, self.size = k, k[3:5]
        self.spot = np.array([px + math.cos(t) * k[0] - math.sin(t) * k[1], py + math.sin(t) * k[0] + math.cos(t) * k[1], *k[2:5], k[5] + t])
        return self.spot[:5]

    def peek(self):
        """Swing the raised arm out of the camera's way, look, and swing it back."""
        here = self.r.want[SIDE][:5].copy()
        away = here - [0.9, 0, 0, 0, 0]
        yield from self.swing(away)
        found = yield from self.see()
        yield from self.swing(here)
        return found

    def swing(self, goal, s=1.0):
        start, n = self.r.want[SIDE][:5].copy(), round(s / DT)
        for k in range(1, n + 1):
            u = k / n
            self.r.aim(SIDE, start + (goal - start) * u * u * (3 - 2 * u))
            yield
        yield from self.wait(0.3)

    # -- the arm ------------------------------------------------------------------------------------------------------
    def solve(self, tip):
        q = arm.inverse(*tip, self.down, self.roll)
        if q is None:
            raise Failed(f"arm cannot reach {np.round(tip, 3).tolist()}")
        return q

    def slid(self, tip, far):
        """The point `far` metres back along the hand from `tip`."""
        a = np.array(tip[:2]) / math.hypot(*tip[:2])
        return np.array([*(tip[:2] - a * far * math.cos(self.down)), tip[2] + far * math.sin(self.down)])

    def ready(self):
        """Unfold in front of the cart, finger tips clear above the mug."""
        z = self.height(self.table["height"]) + 0.06
        self.tip = next((np.array([x, 0.0, z]) for x in np.arange(0.20, 0.08, -0.01) if arm.inverse(x, 0.0, z, self.down)), None)
        if self.tip is None:
            raise Failed("no room to unfold")
        side = self.choose_side()
        self.roll = side * math.pi / 2
        goal, start = np.array(self.solve(self.tip)), self.r.want[SIDE][:5].copy()
        n = round(2.5 / DT)
        for k in range(1, n + 1):
            s = k / n
            s = s * s * (3 - 2 * s)
            self.r.aim(SIDE, start + (goal - start) * s, OPEN)
            yield
        yield from self.wait(0.8)

    def choose_side(self):
        """Pinch the wall on the mug's left (1) or right (-1), whichever is farther from the handle."""
        c = self.mug[:2] - self.r.foot[:2]
        return 1 if math.sin(self.mug[5] - math.atan2(c[1], c[0])) < 0 else -1

    def reach_to(self, tip, speed, until=None):
        tip = np.asarray(tip, float)
        start, gap = self.tip.copy(), np.linalg.norm(tip - self.tip)
        n = max(2, round(1.5 * gap / speed / DT))
        for i in range(1, n + 1):
            s = i / n
            s = s * s * (3 - 2 * s)
            self.tip = start + (tip - start) * s
            self.r.aim(SIDE, self.solve(self.tip))
            yield
            if until and until():
                return
        yield from self.wait(0.35)

    def move_jaw(self, angle, s=0.7):
        """Not faster than 0.8 rad/s: a jaw that snaps shut knocks the mug about."""
        start = self.r.want[SIDE][5]
        n = max(1, round(abs(angle - start) / 0.8 / DT))
        for k in range(1, n + 1):
            self.r.aim(SIDE, jaw=start + (angle - start) * k / n)
            yield
        yield from self.wait(s)

    def hand(self):
        """Where the finger tips are by the encoders, from the arm's foot."""
        return np.array(arm.forward(self.r.joints(SIDE))[0])

    def grasp(self):
        for moved in (False, False, True):
            yield from self.see(aside=True)
            self.learn()
            p, far = self.aim_at_wall()
            yield from self.twist()
            way = [p, self.slid(p, far), p + [0, 0, 0.06], p - [*(self.out * (LEAD - 0.003)), 0.0]]
            if moved or all(arm.inverse(*q, self.down, self.roll) for q in [*way, *self.over_to(way[1])]):
                break
            yield from self.stand_right(way)                            # the mug is out of reach: move the cart
        yield from self.move_jaw(OPEN, 0.3)
        yield from self.reach_to(self.slid(p, far), 0.12)
        told = [self.tip.copy()] * 10

        def blocked():
            told[:] = [*told[1:], self.tip.copy()]
            return np.linalg.norm(np.array(told) - self.hand(), axis=1).min() > BLOCKED

        rest = self.r.load(SIDE)[5]
        for _ in range(3):
            yield from self.reach_to(p, 0.045, blocked)
            if not blocked():
                break
            yield from self.wait(0.2)                                   # an arm that only lags catches up; one that stands on the rim does not
            if np.linalg.norm(self.tip - self.hand()) > 0.6 * BLOCKED:
                self.met += 1
                felt = abs(self.r.load(SIDE)[5] - rest) >= FELT
                self.aside = float(np.clip(self.aside + math.copysign(1.0, self.roll) * (-INNER if felt else OUTER), -0.036, 0.036))
                yield from self.reach_to(self.slid(p, far), 0.08)
                return False
        yield from self.reach_to(p - [*(self.out * (LEAD - 0.003)), 0.0], 0.04)        # bring the fixed finger up to the wall
        yield from self.move_jaw(SHUT, 1.0)
        if self.holding():                                              # keep a firm hold without stalling the servo at full effort
            if self.r.joints(SIDE)[5] > THICK:
                self.met += 1
                yield from self.let_go()
                return False
            self.r.aim(SIDE, jaw=self.r.joints(SIDE)[5] - SQUEEZE)
            yield from self.wait(0.3)
            yield from self.firm()
        return True

    def learn(self):
        """After the jaws closed on nothing, see what became of the mug. Fingers that passed above it left it alone; fingers that fell short
        of the wall pushed it ahead as they closed, and fingers beyond it pulled it nearer."""
        if self.empty is None:
            return
        t = self.here()[2]
        gone = self.spot[:2] - self.empty
        self.empty = None
        c = self.mug[:2] - self.r.foot[:2]
        ahead = (gone @ [math.cos(t), math.sin(t)] * c[0] + gone @ [-math.sin(t), math.cos(t)] * c[1]) / np.linalg.norm(c)
        if np.linalg.norm(gone) < STIRRED:
            self.low = min(self.low + LOWER, 2 * LOWER)
        elif abs(ahead) > 0.5 * STIRRED:
            self.past = float(np.clip(self.past + math.copysign(PAST, ahead), -2 * PAST, 2 * PAST))

    def firm(self):
        """Close or ease the jaw little by little until its motor reports the effort wanted."""
        for _ in range(20):
            now = abs(self.r.load(SIDE)[5])
            if FIRM[0] <= now <= FIRM[1]:
                return
            self.r.aim(SIDE, jaw=self.r.want[SIDE][5] + (-0.01 if now < FIRM[0] else 0.01))
            yield from self.wait(0.06)

    def over_to(self, start):
        """Points on the straight way of the hand from where it is to `start`."""
        return [] if self.tip is None else [self.tip + (start - self.tip) * k for k in (0.2, 0.4, 0.6, 0.8)]

    def stand_right(self, way):
        """Drive forward or back, no farther than needed for the arm to reach all of `way`."""
        px, py, t = self.here()
        room = (self.edge - px) / math.cos(t) - GAP                     # the table's edge runs along y; the cart may have turned a little since it saw it
        for far in sorted(np.arange(-0.15, 0.155, 0.005), key=abs):
            on = [q - [far, 0, 0] for q in way]
            if 0.0099 < abs(far) and far <= room and all(arm.inverse(*q, self.down, self.roll, spare=0.02) for q in on) and all(arm.inverse(*q, self.down, self.roll) for q in self.over_to(on[1])):
                break
        else:
            return
        up = self.tip + [0, 0, 0.05]
        if arm.inverse(*up, self.down, self.roll):
            yield from self.reach_to(up, 0.10)
        if far < 0:
            yield from self.back(-far)
        else:
            yield from self.straight(px + far * math.cos(t), py + far * math.sin(t), t, 1, 0.05, near=0.003)
        yield from self.wait(0.4)

    def twist(self):
        """The hand has to come from the mug's other side: rise first, then roll over, at a pace the arm can follow."""
        now, new = self.r.want[SIDE][4], self.roll
        if abs(new - now) < 0.2:
            return
        self.roll = now
        up = self.tip + [0, 0, 0.05]
        if arm.inverse(*up, self.down, now):
            yield from self.reach_to(up, 0.10)
        self.roll = new
        yield from self.swing(np.array(self.solve(self.tip)), 2.0)

    def aim_at_wall(self):
        """Where the finger tips go to pinch the mug's wall, and how far back along the hand they start."""
        m = self.mug
        c = m[:2] - self.r.foot[:2]
        side = self.choose_side()
        self.roll = side * math.pi / 2                                  # the jaws open level, across the arm
        a = c / np.linalg.norm(c)
        for _ in range(4):                                              # the arm points at the wall, not at the mug's centre
            self.out = side * np.array([-a[1], a[0]])
            rim = c + self.out * (m[4] - 0.002)
            a = rim / np.linalg.norm(rim)
        top = m[2] + m[3] - self.r.foot[2]
        mid = 0.5 * self.deep / math.tan(self.down) + NUDGE[self.met % len(NUDGE)] + self.past        # middle of the stretch of finger below the rim
        p = np.array([*(rim + a * mid + self.out * (LEAD - FACE + side * self.aside)), top - self.deep - self.low])
        return p, (self.deep + 0.015) / math.sin(self.down)

    def let_go(self):
        """Open, step the fixed finger off the wall, and slide the fingers out the way they went in."""
        a = self.tip[:2] / np.linalg.norm(self.tip[:2])
        out = np.array([-a[1], a[0]]) * math.copysign(1.0, self.roll)
        yield from self.move_jaw(LOOSE, 0.8)
        yield from self.reach_to(self.tip + [*(out * 0.008), 0.0], 0.04)
        yield from self.reach_to(self.slid(self.tip, (self.deep + 0.010) / math.sin(self.down)), 0.06)

    def holding(self):
        """The jaw has stopped short of shut and the motor is still pushing."""
        return self.r.joints(SIDE)[5] > SHUT + 0.055 and abs(self.r.load(SIDE)[5]) > 0.12

    def put_down(self, inside):
        r, i = self.r, self.island
        seen = []
        for n in range(15 if r.pace == 1 else 5 * r.pace):
            if n % r.pace:
                yield
                continue
            px, py, _ = self.here()
            now = r.ahead(i["height"], self.edge - py)
            seen.append(now if now is not None else self.edge - py)       # the island lies along y
            yield
        x = max(inside, np.median(seen) + FRONT - r.foot[0] + self.size[1] + 0.02)     # the whole foot of the mug lands on the island,
        x = max(x, min(x + 0.015, self.utmost))                         # and a little farther in where the arm reaches
        yield from self.reach_to([x, 0.0, self.tip[2]], 0.08)
        yield from self.reach_to([x, 0.0, max(self.height(i["height"] + 0.015), self.height(i["height"]) + 0.01)], 0.06)
        slack = []

        def landed():                                                   # moving this slowly the hand lags by 2 mm; more means the mug stands on something
            slack.append(self.hand()[2] - self.tip[2])
            return len(slack) > 15 and np.median(slack[-5:]) - np.median(slack[5:15]) > 0.007

        yield from self.reach_to([x, 0.0, self.height(i["height"] - 0.025)], 0.015, landed)
        if not landed():
            raise Failed("did not feel the island")
        self.tip = np.array([x, 0.0, self.hand()[2]])
        r.aim(SIDE, self.solve(self.tip))
        yield from self.wait(0.3)
        yield from self.let_go()
