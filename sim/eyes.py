"""The head camera: pictures of the flat (drawn by flat/camera.html in a browser without a window) and the geometry of looking.

World coordinates are the physics' own: x, y level, z up. A picture is 640 x 360, row 0 on top.
"""
import base64
import json
import math
import os
import subprocess

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
W, H, FOV = 640, 360, 43.3
FOCAL = H / 2 / math.tan(math.radians(FOV / 2))
COLS = np.arange(80) * 8 + 3.5                   # the columns in which the edge of a table is looked for
LENS = (0.127, 1.171)                           # ahead of the cart's centre and above the floor, before the arms and head are raised


class Camera:
    """Hands over a picture for every shot; see shoot() in flat/camera.js for what a shot may contain."""

    def __init__(self):
        self.p = subprocess.Popen(["node", os.path.join(ROOT, "tools", "camera.mjs")], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        if self.p.stdout.readline().strip() != "ready":
            raise RuntimeError("the camera did not start")

    def shoot(self, **shot):
        self.p.stdin.write(json.dumps(shot) + "\n")
        line = self.p.stdout.readline()
        if not line:
            raise RuntimeError("the camera stopped")
        return np.frombuffer(base64.b64decode(line), np.uint8).reshape(H, W, 3)

    def close(self):
        self.p.stdin.close()
        self.p.wait(20)


def lens(base, higher):
    """Where the camera is for a cart at base = (x, y, heading)."""
    x, y, t = base
    return np.array([x + math.cos(t) * LENS[0], y + math.sin(t) * LENS[0], LENS[1] + higher])


def aim(eye, at, pan=0.0, tilt=0.0):
    """The camera's axes (right, up, backwards, as columns) when the neck points it at `at`, off by pan (left) and tilt (up)."""
    f = np.asarray(at, float) - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, [0, 0, 1.0])
    r /= np.linalg.norm(r)
    c, s, C, S = math.cos(pan), math.sin(pan), math.cos(tilt), math.sin(tilt)
    return np.stack([r, np.cross(r, f), -f], 1) @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ np.array([[1, 0, 0], [0, C, -S], [0, S, C]])


def project(points, eye, axes):
    """World points to picture (column, row)."""
    p = (np.atleast_2d(points) - eye) @ axes
    return np.stack([W / 2 - FOCAL * p[:, 0] / p[:, 2], H / 2 + FOCAL * p[:, 1] / p[:, 2]], 1)


def ray(pixel, eye, axes):
    """Direction in the world of what is seen at a pixel."""
    v = axes @ np.array([(pixel[0] - W / 2) / FOCAL, -(pixel[1] - H / 2) / FOCAL, -1.0])
    return v / np.linalg.norm(v)


def marks(foot, height, radius, yaw, eye, reach=0.028):
    """The five points of a standing mug the network learns to find: middle of the foot, middle of the rim, the rim's two sides
    as seen from the camera, and the outside of the handle."""
    foot = np.asarray(foot, float)
    away = foot[:2] - eye[:2]
    side = np.array([away[1], -away[0], 0]) / np.linalg.norm(away) * radius
    rim = foot + [0, 0, height]
    return np.array([foot, rim, rim - side, rim + side, foot + [math.cos(yaw) * (radius + reach), math.sin(yaw) * (radius + reach), height / 2]])


def measure(pixels, eye, axes, table):
    """The other way round: from the five points in a picture to foot (3), height, radius and heading of the handle.
    All it needs to know besides is how high the table is."""
    v = [ray(p, eye, axes) for p in pixels]
    level = lambda d, z: eye + d * (z - eye[2]) / d[2]
    foot = level(v[0], table)
    flat = np.hypot(*v[1][:2])                                          # the rim stands straight above the foot
    height = eye[2] + v[1][2] * np.hypot(*(foot - eye)[:2]) / flat - table
    height = float(np.clip(height, 0.06, 0.13))
    a, b = level(v[2], table + height), level(v[3], table + height)
    grip = level(v[4], table + height / 2) - foot
    return np.array([*foot, height, np.linalg.norm(a - b) / 2, math.atan2(grip[1], grip[0])])


DOWN = math.radians(65)                         # no steeper than this does the neck look; the edge then sits low in the picture


def brink(eye, far, height):
    """Where to point the camera (robot's frame) to see an edge `far` metres ahead of the cart's centre and `height` above the floor."""
    return np.array([max(far, eye[0] + (eye[2] - height) / math.tan(DOWN)), 0.0, height])


def border(rows, sure, eye, axes, height, reach=0.18):
    """From the row of the edge in each column of the picture (at x = COLS) to how far ahead of the cart's centre the nearest point
    of the edge is, over the cart's width. None when too little of it is in sight or the points do not make one line. A bent edge, as of a round table, is fine."""
    v = np.array([ray(p, eye, axes) for p in zip(COLS, rows)])
    ok = (np.asarray(sure) > 0.5) & (v[:, 2] < -0.05)
    if ok.sum() < 10:
        return None
    p = eye + v[ok] * ((height - eye[2]) / v[ok, 2])[:, None]
    x, y = p[:, 0], p[:, 1]
    use = np.abs(y) < 0.40
    for _ in range(4):                                                  # a gentle curve through the points, leaving out those far from it
        if use.sum() < 10 or np.ptp(y[use]) < 0.12:
            return None
        k = np.polyfit(y[use], x[use], 2 if np.ptp(y[use]) > 0.25 else 1)
        off = np.abs(x - np.polyval(k, y))
        use = (np.abs(y) < 0.40) & (off < max(0.008, 2.5 * np.median(off[use])))
    if use.sum() < 0.65 * (np.abs(y) < 0.40).sum():                     # two lines, not one: the rim of a shadow, say
        return None
    a, b = max(-reach, y[use].min()), min(reach, y[use].max())
    if b - a < 0.06:
        return None
    return float(np.polyval(k, np.linspace(a, b, 19)).min())
