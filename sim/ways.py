"""Where the base may stand and how it gets there, on the same boxes the physics collides with.

Coordinates are MuJoCo's: x = plan x, y = -plan y, metres; heading 0 looks along +x.
"""
import heapq
import json
import math

import numpy as np

CELL, STEP, TURNS = 0.02, 0.05, 8              # it drives along eight compass directions and turns on the spot in between

HOLD = (5.0, 5.0, 2.0)                          # how strongly to keep to the guess: along a bare wall the scan says nothing
SCAN_Z = 0.20                                   # height of the distance scanner above the floor


class Ways:
    def __init__(self, boxes_file, robot, margin=None):
        r = json.load(open(robot)) if isinstance(robot, str) else robot
        self.margin = r["margin"] if margin is None else margin
        self.driving, self.working, self.carrying = r["driving"], r["working"], r["carrying"]
        b = np.array(json.load(open(boxes_file)))
        b = b[(b[:, 4] < r["height"]) & (b[:, 5] > r["ground"])]
        self.x0, self.y0 = b[:, 0].min() - 0.3, b[:, 2].min() - 0.3
        nx, ny = int((b[:, 1].max() + 0.3 - self.x0) / CELL) + 1, int((b[:, 3].max() + 0.3 - self.y0) / CELL) + 1
        self.full = np.zeros((ny, nx), bool)
        self.solid = b[(b[:, 4] < SCAN_Z) & (b[:, 5] > SCAN_Z)]          # what the distance scanner sees
        self.shore = None
        i = np.floor((b[:, [0, 1]] - self.x0) / CELL + [1e-6, -1e-6]).astype(int)
        j = np.floor((b[:, [2, 3]] - self.y0) / CELL + [1e-6, -1e-6]).astype(int)
        for (i0, i1), (j0, j1) in zip(i, j):
            self.full[j0:j1 + 1, i0:i1 + 1] = True
        self.dots = {}
        gap = self.away(self.full)                                      # settles most questions without testing the whole outline
        self.gap = np.sqrt(np.minimum(gap, 0.49 ** 2 + 1e-4)) * np.where(gap >= 0.25, 9, 1)          # nothing within half a metre: wide open

    @staticmethod
    def away(full):
        """Squared distance of every cell to the nearest full one, up to half a metre."""
        far = int(0.5 / CELL)
        side = np.where(full, 0.0, 1e6)
        for k in range(1, far + 1):
            side[:, k:] = np.minimum(side[:, k:], np.where(full[:, :-k], (k * CELL) ** 2, 1e6))
            side[:, :-k] = np.minimum(side[:, :-k], np.where(full[:, k:], (k * CELL) ** 2, 1e6))
        gap = side.copy()
        for k in range(1, far + 1):
            gap[k:] = np.minimum(gap[k:], side[:-k] + (k * CELL) ** 2)
            gap[:-k] = np.minimum(gap[:-k], side[k:] + (k * CELL) ** 2)
        return gap

    def place(self, points, guess):
        """Where the robot stands, by laying what the scanner saw (points in its own frame) over the drawing, starting from `guess`.
        None when too little fits."""
        if self.shore is None:                                          # metres to the nearest surface, negative inside things
            full = np.zeros_like(self.full)
            u, v = self.x0 + (np.arange(full.shape[1]) + 0.5) * CELL, self.y0 + (np.arange(full.shape[0]) + 0.5) * CELL
            for x0, x1, y0, y1, *_ in self.solid:
                full[np.ix_((v > y0 - 0.005) & (v < y1 + 0.005), (u > x0 - 0.005) & (u < x1 + 0.005))] = True
            cap = lambda f: np.sqrt(np.minimum(self.away(f), 0.25)) - CELL / 2
            self.shore = np.where(full, -cap(~full), cap(full))
        q, k = np.array(guess, float), np.asarray(points)

        def read(x, y):
            a, b = (x - self.x0) / CELL - 0.5, (y - self.y0) / CELL - 0.5
            i, j = np.clip(a.astype(int), 0, self.full.shape[1] - 2), np.clip(b.astype(int), 0, self.full.shape[0] - 2)
            a, b, f = np.clip(a - i, 0, 1), np.clip(b - j, 0, 1), self.shore
            low, high = f[j, i] * (1 - a) + f[j, i + 1] * a, f[j + 1, i] * (1 - a) + f[j + 1, i + 1] * a
            return low * (1 - b) + high * b

        def miss(q):
            c, s = math.cos(q[2]), math.sin(q[2])
            return read(q[0] + c * k[:, 0] - s * k[:, 1], q[1] + s * k[:, 0] + c * k[:, 1])

        if len(k) < 20:
            return None
        for wide in (0.15, 0.15, 0.15, 0.08, 0.08, 0.05, 0.05, 0.05):    # points that fit nothing count less and less
            e = miss(q)
            J = np.stack([(miss(q + d) - miss(q - d)) / (2 * h) for d, h in ((np.array([0.01, 0, 0]), 0.01), (np.array([0, 0.01, 0]), 0.01), (np.array([0, 0, 0.01]), 0.01))], 1)
            w = 1 / (1 + (e / wide) ** 2) ** 2
            H = (J * w[:, None]).T @ J + np.diag(HOLD)        # where the scan says nothing, along a bare wall, stay with the guess
            q = q - np.linalg.solve(H, (J * w[:, None]).T @ e + np.diag(HOLD) @ (q - guess))
        near = np.abs(miss(q)) < 0.04
        return q if near.mean() > 0.5 else None

    def open(self, x, y, shape, margin):
        """True or False when the distance to the nearest thing settles it for every heading, None when the outline has to be tested."""
        i, j = int((x - self.x0) / CELL), int((y - self.y0) / CELL)
        if not (0 <= i < self.full.shape[1] and 0 <= j < self.full.shape[0]):
            return False
        back, front, side = getattr(self, shape)
        g = self.gap[j, i]
        if g > math.hypot(max(-back, front) + margin, side + margin) + 1.5 * CELL:
            return True
        return False if g < min(-back, front, side) + margin - 1.5 * CELL else None

    def fits(self, x, y, th, shape="driving", margin=None):
        """Is the footprint clear of furniture here? Works on arrays of poses."""
        margin = self.margin if margin is None else margin
        key = (shape, round(margin, 4))
        if key not in self.dots:
            back, front, side = getattr(self, shape)
            u = np.linspace(back - margin, front + margin, int((front - back + 2 * margin) / CELL * 1.3) + 2)
            v = np.linspace(-side - margin, side + margin, int((2 * side + 2 * margin) / CELL * 1.3) + 2)
            self.dots[key] = np.stack(np.meshgrid(u, v), -1).reshape(-1, 2)
        x, y, th = np.broadcast_arrays(np.atleast_1d(x).astype(float), y, th)
        u, v = self.dots[key].T
        c, s = np.cos(th)[..., None], np.sin(th)[..., None]
        i = np.floor((x[..., None] + u * c - v * s - self.x0) / CELL).astype(int)
        j = np.floor((y[..., None] + u * s + v * c - self.y0) / CELL).astype(int)
        inside = (i >= 0) & (j >= 0) & (i < self.full.shape[1]) & (j < self.full.shape[0])
        hit = np.where(inside, self.full[np.clip(j, 0, self.full.shape[0] - 1), np.clip(i, 0, self.full.shape[1] - 1)], True)
        return ~hit.any(-1)

    def route(self, start, goal, shape="driving", margin=None):
        """Way points (x, y, heading) from start to goal for a robot on two wheels, or None.

        Between two way points it either turns on the spot or drives straight along its heading, forwards or backwards.
        """
        turn = 2 * math.pi / TURNS
        ahead = [(round(math.cos(k * turn)), round(math.sin(k * turn))) for k in range(TURNS)]
        g = (round((start[0] - goal[0]) / STEP), round((start[1] - goal[1]) / STEP))        # the grid is laid out from the goal, so that end is exact
        at = lambda n: (goal[0] + n[0] * STEP, goal[1] + n[1] * STEP)
        first, last = (*g, round(start[2] / turn) % TURNS), (0, 0, round(goal[2] / turn) % TURNS)
        ok, mid = {}, {}
        margin = self.margin if margin is None else margin

        def free(n):
            if n not in ok:
                known = self.open(*at(n), shape, margin)
                ok[n] = bool(self.fits(*at(n), n[2] * turn, shape, margin)[0]) if known is None else known
            return ok[n]

        def swing(n, s):                                              # may it turn by one step here?
            k = (n[0], n[1], n[2] if s > 0 else (n[2] - 1) % TURNS)
            if k not in mid:
                known = self.open(*at(n), shape, margin)
                mid[k] = bool(self.fits(*at(n), np.linspace(k[2], k[2] + 1, 7) * turn, shape, margin).all()) if known is None else known
            return mid[k]

        gap = lambda a, b: min((a - b) % TURNS, (b - a) % TURNS)
        rest = lambda n: STEP * math.hypot(n[0], n[1]) + 0.3 * gap(n[2], last[2])
        cost, back, heap, done = {first: 0.0}, {first: None}, [(rest(first), first)], set()
        while heap:
            _, n = heapq.heappop(heap)
            if n in done:
                continue
            done.add(n)
            if n == last:
                break
            dx, dy = ahead[n[2]]
            near = [((n[0] + s * dx, n[1] + s * dy, n[2]), STEP * math.hypot(dx, dy) * (1 if s > 0 else 1.3)) for s in (1, -1)]
            near += [((n[0], n[1], (n[2] + s) % TURNS), 0.3) for s in (1, -1) if swing(n, s)]
            for q, c in near:
                k = cost[n] + c
                if k < cost.get(q, 1e9) and free(q):
                    cost[q], back[q] = k, n
                    heapq.heappush(heap, (k + rest(q), q))
        else:
            return None
        path, n = [], last
        while n:
            path.append(n)
            n = back[n]
        path = path[::-1]
        out = [path[0]]
        for a, b, c in zip(path, path[1:], path[2:]):                 # keep the corners
            if (b[0] - a[0], b[1] - a[1], (b[2] - a[2]) % TURNS) != (c[0] - b[0], c[1] - b[1], (c[2] - b[2]) % TURNS):
                out.append(b)
        out.append(path[-1])
        return [(*at(n), n[2] * turn) for n in out]
