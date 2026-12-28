"""Watches a trial from outside, with the true state, and decides whether it really worked."""
import math

import mujoco
import numpy as np

# Set before measuring, by judgement: what a person would still call putting a mug down.
FALL = 0.5                                      # m/s when it lands: a drop of 1.3 cm
PRESS = 60.0                                    # N, pushed down on the table
TILT = 30.0                                     # degrees while held


class Referee:
    def __init__(self, m, d, island_top):
        self.m, self.d, self.top = m, d, island_top
        self.mug = m.body("mug").id
        chassis = m.body("chassis").id
        body = m.geom_bodyid
        self.kind = np.zeros(m.ngeom, int)                                # 1 flat, 2 robot, 3 mug, 0 floor
        for g in range(m.ngeom):
            root = m.body_rootid[body[g]]
            self.kind[g] = 3 if body[g] == self.mug else 2 if root == m.body_rootid[chassis] else 1 if m.geom(g).name.startswith("flat") else 0
        self.start, self.radius = d.xpos[self.mug].copy(), 0.0
        for g in np.flatnonzero(body == self.mug):
            if m.geom(g).name.startswith("mug_wall"):
                self.radius = max(self.radius, float(np.hypot(*m.geom_pos[g][:2]) + m.geom_size[g][0]))
        self.bumps, self.hardest, self.press, self.side, self.fall, self.tilt = {}, 0.0, 0.0, 0.0, 0.0, 0.0
        self.force, self.speed, self.stood, self.recent = np.zeros(6), 0.0, True, np.zeros(10)
        self.free = m.joint("mug").dofadr[0]
        self.touched = False

    def step(self):
        """Call after every physics step: a knock can be over within a few milliseconds."""
        d, m = self.d, self.m
        self.touched = False
        held = down = 0.0
        if d.ncon:
            pairs = np.sort(self.kind[d.contact.geom], 1)
            robot = (pairs[:, 1] == 2) | ((pairs[:, 0] == 2) & (pairs[:, 1] != 3))
            self.touched = bool(((pairs[:, 0] == 2) & (pairs[:, 1] == 3)).any())
            stands = (pairs[:, 0] < 2) & (pairs[:, 1] == 3)
            busy = self.touched or not self.stood or self.speed > 0.01      # a mug that just stands there needs no watching
            for i in np.flatnonzero(robot | (stands & busy)):
                c = d.contact[i]
                if c.efc_address < 0:
                    continue
                mujoco.mj_contactForce(m, d, i, self.force)
                f = float(np.linalg.norm(self.force[:3]))
                if robot[i]:
                    if f > 0.5:                                         # robot against furniture, floor or itself
                        names = " / ".join(sorted((m.geom(c.geom1).name, m.geom(c.geom2).name)))
                        self.bumps[names] = max(self.bumps.get(names, 0.0), round(f, 1))
                        self.hardest = max(self.hardest, f)
                elif abs(c.frame[2]) < 0.5:
                    self.side = max(self.side, f)                       # the mug against the side of something
                else:
                    down += f
            now = bool(stands.any())
        else:
            now = False
        if now and not self.stood:
            self.fall = max(self.fall, self.speed)                      # how fast it came down on whatever it met
        self.stood, self.speed = now, float(np.linalg.norm(d.qvel[self.free:self.free + 3]))
        self.recent = np.roll(self.recent, 1)
        self.recent[0] = down
        self.press = max(self.press, float(self.recent.mean()))         # averaged over 20 ms
        if self.touched:
            self.tilt = max(self.tilt, self.lean())

    def lean(self):
        return math.degrees(math.acos(min(1.0, max(-1.0, float(self.d.xmat[self.mug][8])))))

    def verdict(self):
        p, v = self.d.xpos[self.mug], self.d.cvel[self.mug]
        x0, x1, y0, y1, z = self.top
        r = self.radius + 0.005                                          # the whole foot on the island
        why = []
        if not (x0 + r < p[0] < x1 - r and y0 + r < p[1] < y1 - r and abs(p[2] - z) < 0.006):
            why.append("mug still on the table" if np.linalg.norm(p - self.start) < 0.05 else "mug on the floor" if p[2] < 0.3 else "mug not on the island")
        elif self.lean() > 5:
            why.append("mug not upright")
        elif self.touched or np.abs(v).max() > 0.02:
            why.append("mug not left at rest")
        if self.hardest > 5:
            why.append("robot hit something")
        if self.fall > FALL or self.press > PRESS or self.side > 5 or self.tilt > TILT:
            why.append("mug handled roughly")
        return {"ok": not why, "why": why, "mug": np.round(p, 3).tolist(), "tilt_max": round(self.tilt, 1), "press_N": round(self.press, 1), "side_N": round(self.side, 1), "fall_ms": round(self.fall, 2), "bumps": dict(sorted(self.bumps.items(), key=lambda k: -k[1])[:4])}
