"""Checks on the simulation itself. Runs in parallel parts: .venv/bin/python sim/test_sim.py"""
import math
import multiprocessing as mp
import os
import re
import sys
import traceback

import mujoco
import numpy as np

import arm
import eyes
from edge_look import answer, outline
import scene
from evaluate import wilson
from referee import Referee
from robot import Robot
from trial import ISLAND, trial

HERE = os.path.dirname(os.path.abspath(__file__))


def nominal(**change):
    p = scene.vary(scene.load_params(), None, 0)
    p.update(change)
    return p


def still(p, mug_at=None, noise=0.0):
    m, d = scene.build(p, scene.mug_spec() if mug_at else None, mug_at or (0, 0, 0), flat=mug_at is not None, near=[(ISLAND["x"], ISLAND["edge_y"] - 0.6)], start=(ISLAND["x"] + 0.1, ISLAND["edge_y"] - 0.93, math.pi / 2))
    return m, d, Robot(m, d, p, scene.load_params()["errors"], np.random.default_rng(0), noise)


def on_island(deep, up=0.001):
    """A point `deep` metres behind the near edge of the island and `up` above it."""
    return ISLAND["x"] + 0.1, ISLAND["edge_y"] + deep, ISLAND["height"] + up


def test_inverse_undoes_forward():
    n = 0
    for x in np.arange(0.12, 0.40, 0.03):
        for z in np.arange(-0.15, 0.2, 0.05):
            for down in (0.8, 1.1, 1.3):
                q = arm.inverse(x, 0.05, z, down)
                if q:
                    n += 1
                    at, tilt = arm.forward(q)
                    assert np.allclose(at, (x, 0.05, z), atol=1e-9) and abs(tilt + down) < 1e-9
    assert n > 40, n


def test_geometry_matches_the_physics():
    """The formula in arm.py and the compiled robot put the finger tips in the same place."""
    m, d, r = still(nominal())
    q = arm.inverse(0.25, 0.0, 0.0, 1.1)
    d.qpos[r.q["left"][:5]] = q
    mujoco.mj_forward(m, d)
    hand = d.body("Fixed_Jaw_2")
    tip = hand.xpos + hand.xmat.reshape(3, 3) @ [0, -arm.FINGER, 0]
    x, y, t = d.qpos[r.b]
    want = [x - math.sin(t) * r.foot[1] + math.cos(t) * (r.foot[0] + 0.25), y + math.cos(t) * r.foot[1] + math.sin(t) * (r.foot[0] + 0.25), r.foot[2]]
    assert np.linalg.norm(tip - want) < 0.004, (tip, want)


def test_masses():
    p = nominal()
    m, d, r = still(p, on_island(0.2))
    mug = m.body("mug").id
    assert abs(m.body_mass[mug] - scene.mug_spec()["mass"]) < 0.01
    robot = m.body_subtreemass[m.body("chassis").id]
    assert abs(robot - p["robot_mass"]) < 0.05, robot


def test_motors_stay_within_their_torque():
    p = nominal()
    m, d, r = still(p)
    r.aim("left", [0, 0.0, 0.0, 0.0, 0.0], 1.0)
    top = 0
    for _ in range(100):
        r.tick()
        top = max(top, np.abs(d.actuator_force[r.u["left"]]).max())
    assert 0.5 < top <= p["servo_torque"] * 1.001, top
    assert np.abs(d.qvel[[m.joint(f"left_{j}").dofadr[0] for j in ("pan", "lift", "elbow")]]).max() < p["servo_speed"] * 1.2


def test_referee_is_strict():
    """A mug standing on the island counts; one on the floor, one lying down and one just off the edge do not."""
    def rule(at, tip=0.0, to=None):
        m, d, r = still(nominal(), at)
        a = m.joint("mug").qposadr[0]
        if to:
            d.qpos[a:a + 3] = to
        d.qpos[a + 3:a + 7] = [math.cos(tip / 2), math.sin(tip / 2), 0, 0]
        judge = Referee(m, d, ISLAND["top"])
        r.after = judge.step
        for _ in range(60):
            r.tick()
        return judge.verdict()
    assert rule(on_island(0.27))["ok"]
    assert rule(on_island(0.27), to=(ISLAND["x"] + 0.1, ISLAND["edge_y"] - 1.6, 0.001))["why"][0] == "mug on the floor"
    assert not rule(on_island(0.27, 0.045), math.pi / 2)["ok"]
    assert not rule(on_island(-0.025))["ok"]
    assert "mug handled roughly" in rule(on_island(0.27, 0.25))["why"]


def test_the_program_sees_only_measurements():
    """task.py may use what a driver of the real robot can offer, and nothing of the simulator."""
    code = open(os.path.join(HERE, "task.py")).read()
    used = set(re.findall(r"(?:self\.r|\br)\.(\w+)", code))
    allowed = {"where", "look", "ahead", "joints", "load", "drive", "aim", "time", "foot", "p", "want", "body", "pictures", "pace", "scan", "push", "counts", "stand"}
    assert used <= allowed, used - allowed
    assert "mujoco" not in code and "mug_size" not in code


def test_same_seed_same_story():
    a, b = trial(3, change={"arm_raise": 0.125}), trial(3, change={"arm_raise": 0.125})
    assert a["mug"] == b["mug"] and a["log"] == b["log"]


def test_a_perfect_robot_succeeds():
    out = trial(0, spread=0, noise=0, change={"arm_raise": 0.125})
    assert out["ok"], out


def test_stock_arms_cannot_do_it():
    out = trial(0, change={"arm_raise": 0.0})
    assert not out["ok"] and "cannot reach" in out["said"]


def test_the_edge_of_a_table_can_be_measured():
    """From the edge in a picture back to its distance: straight and slanted, round, partly hidden, with some columns gone wrong."""
    eye = eyes.lens((0, 0, 0), 0.13)
    straight = dict(x=0.8, y=0.1, z=0.92, turn=0.1, width=0.8, depth=2.4, corner=0.0)
    for top in (straight, dict(x=0.85, y=0.05, z=0.75, turn=0.0, width=1.05, depth=1.05, corner=0.525)):
        line = outline(top)
        true = line[(abs(line[:, 1]) < 0.18) & (line[:, 0] > 0), 0].min()
        axes = eyes.aim(eye, eyes.brink(eye, true + 0.04, top["z"]), 0.01, -0.01)
        rows, _ = answer(line, eye, axes)
        sure = np.where(np.isnan(rows), 0.0, 1.0)
        sure[:25] = 0
        rows = np.nan_to_num(rows)
        rows[40:44] -= 60
        got = eyes.border(rows, sure, eye, axes, top["z"])
        assert abs(got - true) < 0.012, (got, true)
        assert eyes.border(rows, sure * 0, eye, axes, top["z"]) is None


def test_a_picture_can_be_measured():
    """From the five points of a mug in a picture back to where it stands, also when the camera is raised and turned."""
    eye = eyes.lens((5.3, 4.0, 0.3), 0.13)
    for foot, h, r, yaw in (((6.0, 4.2, 0.75), 0.09, 0.040, 1.0), ((6.1, 4.0, 0.75), 0.08, 0.043, -2.5)):
        axes = eyes.aim(eye, [6.05, 4.1, 0.8], 0.02, -0.01)
        got = eyes.measure(eyes.project(eyes.marks(foot, h, r, yaw, eye), eye, axes), eye, axes, 0.75)
        assert np.allclose(got, [*foot, h, r, yaw], atol=2e-3), got


def test_interval():
    lo, hi = wilson(45, 50)
    assert abs(lo - 0.786) < 0.002 and abs(hi - 0.957) < 0.002


def attempt(name):
    try:
        globals()[name]()
        return name, None
    except Exception:
        return name, traceback.format_exc()


if __name__ == "__main__":
    names = [n for n in dir() if n.startswith("test_")]
    with mp.get_context("spawn").Pool(min(4, os.cpu_count())) as pool:
        bad = [(n, e) for n, e in pool.imap(attempt, names, chunksize=1) if e]
    for n, e in bad:
        print(f"FAILED {n}\n{e}")
    print(f"{len(names) - len(bad)} of {len(names)} passed")
    sys.exit(bool(bad))
