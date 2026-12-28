"""Checks on the driver of the real robot, against stand-in hardware (bench.py). Runs in parallel parts: .venv/bin/python sim/test_real.py"""
import copy
import io
import math
import multiprocessing as mp
import os
import re
import subprocess
import sys
import time
import traceback
from contextlib import redirect_stdout

import numpy as np

import arm
import bench
import eyes
import parts
import setup_robot as setup
from basics import DT, FOLDED, FRONT, JOINTS, START, TABLE, TICK, turned
from parts import Bus, Fault, Lidar, signed, unsigned
from real import Real, load, missing
from robot import Robot
from ways import Ways

HERE = os.path.dirname(os.path.abspath(__file__))


def quiet(f, *a, **k):
    with redirect_stdout(io.StringIO()) as out:
        return f(*a, **k), out.getvalue()


def awake(seed=0, **k):
    real, world, w = bench.machine(seed, **k)
    real.wake()
    for _ in range(60):
        real.tick()
    return real, world, w


def test_bytes_of_the_servos():
    assert Bus.packet(1, Bus.PING) == bytes.fromhex("ffff010201fb")
    assert Bus.packet(1, Bus.READ, (56, 2)) == bytes.fromhex("ffff0104023802be")
    for v, bit in ((-1, 15), (1, 15), (-2048, 15), (300, 10), (-999, 10), (0, 15)):
        assert signed(*unsigned(v, bit), bit) == v
    s = parts.state(bytes([0, 8, 0x64, 0x80, 0xF4, 5, 121, 30, 0, 0, 0, 0, 0, 100, 0]))
    assert (s["at"], s["speed"], s["load"], s["volts"], s["heat"]) == (2048, -100, -0.5, 12.1, 30) and abs(s["amps"] - 0.65) < 1e-9


def test_bytes_of_the_scanner():
    class P:
        def __init__(self): self.b = b""
        in_waiting = property(lambda s: len(s.b))
        def write(self, b): pass
        def reset_input_buffer(self): self.b = b""
        def read(self, n): out, self.b = self.b[:n], self.b[n:]; return out
    p = P()
    lidar = Lidar(p)
    lidar.start()
    one = lambda deg, m, first=0: bytes((60 | (1 if first else 2), (round(deg * 64) & 127) << 1 | 1, round(deg * 64) >> 7, round(m * 4000) & 255, round(m * 4000) >> 8))
    lidar.poll(0.0)
    p.b = b"\x00\x07" + Lidar.HEAD + one(0, 1.5, 1) + one(90, 2.0)[:3]
    lidar.poll(0.02)
    p.b = one(90, 2.0)[3:] + b"\x00" + one(180, 0) + one(270, 3.25)    # a stray byte, and a reading that met nothing
    lidar.poll(0.04)
    got = [(round(math.degrees(a)), d) for _, a, d in lidar.seen]
    assert got == [(0, 1.5), (90, 2.0), (270, 3.25)], got
    lidar.poll(1.0)
    assert lidar.seen == []                                             # after a long pause nobody knows how old anything is


def test_the_driver_offers_what_the_program_uses():
    code = "".join(open(os.path.join(HERE, f)).read() for f in ("task.py",))
    used = set(re.findall(r"(?:self\.r|\br)\.(\w+)", code))
    real, *_ = bench.machine(0)
    assert not [k for k in used if not hasattr(real, k)]


def test_the_robot_needs_no_simulator():
    """The computer on the robot has no MuJoCo and no node; and serial and cv2 are asked for only when used."""
    code = "import sys; sys.path.insert(0, 'sim'); sys.modules['mujoco'] = None; import setup_robot; assert not {'serial', 'cv2', 'scene', 'robot'} & set(sys.modules)"
    subprocess.run([sys.executable, "-c", code], cwd=os.path.dirname(HERE), check=True)


def test_nothing_runs_before_it_is_measured():
    c = load()
    if c["motors"]["left_pan"]["zero"] is None:
        assert "motors.left_pan" in missing(c) and "camera.lens" in missing(c) and "furniture.table" in missing(c)
    done = bench.ready(0)
    done["camera"]["lens"], done["furniture"] = [0, 0, 1], {"table": 1, "island": 1}
    assert missing(done) == []
    done["motors"]["right_lift"]["zero"] = None
    assert missing(done) == ["motors.right_lift"] and missing({**done, "right_arm": False}) == []


def test_waking_moves_nothing():
    real, world, _ = bench.machine(3, noise=0)
    was = world.r.d.qpos.copy()
    real.wake()
    for _ in range(50):
        real.tick()
    now = world.r.d.qpos
    assert np.abs(now[world.r.q["left"]] - was[world.r.q["left"]])[:5].max() < 0.02
    assert np.abs(now[world.r.b] - was[world.r.b]).max() < 0.001


def test_arms_and_wheels_go_where_they_are_told():
    real, world, _ = awake(4, noise=0)
    r = world.r
    goal = np.array([-1.4, 1.7, 0.9, -0.5, 0.4, 0.5])
    setup.glide(real, "left", goal, 1.5)
    setup.rest(real, 3.0)
    assert np.abs(r.d.qpos[r.q["left"]] - goal)[:5].max() < 0.015, r.d.qpos[r.q["left"]] - goal
    begin = r.d.qpos[r.b].copy()
    for _ in range(100):
        real.drive(0.0, 0.4)
        real.tick()
    assert 0.5 < turned(r.d.qpos[r.b[2]] - begin[2]) < 0.8               # plus is to the left
    begin, t = r.d.qpos[r.b].copy(), r.d.qpos[r.b[2]]
    setup.rest(real, 0.5)
    for _ in range(60):
        real.drive(0.1, 0.0)
        real.tick()
    d = r.d.qpos[r.b] - begin
    assert d[0] * math.cos(t) + d[1] * math.sin(t) > 0.05
    assert np.abs(real.where()[:2] - r.d.qpos[r.b[:2]]).max() < 0.01


def test_too_big_a_jump_is_refused():
    real, *_ = awake()
    q = real.want["left"][:5].copy()
    real.aim("left", q + [0.5, 0, 0, 0, 0])
    try:
        real.tick()
    except Fault as e:
        assert "jump" in str(e)
        return
    raise AssertionError("it jumped")


def test_garbled_answers_do_no_harm():
    def noisy(real, world, job):
        world.garble = 0.002                                            # about one tick in five
    out = bench.trial(1, spoil=noisy)
    assert out["ok"] and out["again"] > 100, out


def breaks(what, word):
    """Something fails while the cart is driving: it has to say what, and stand still a moment later."""
    done = []

    def spoil(real, world, job):
        if job.step == "drive to table" and real.body[0] > 0.15 and not done:
            done.append(world.t)
            what(world)
    out = bench.trial(2, spoil=spoil)
    assert done and not out["ok"] and word in out["said"] and out["still"], out


def test_a_dead_servo_stops_it():
    breaks(lambda w: w.broken.add("left_elbow"), "no answer from servo 3")


def test_a_silent_scanner_stops_it():
    breaks(lambda w: setattr(w, "scanning", False), "scanner is silent")


def test_heat_stops_it():
    breaks(lambda w: w.mem["right_lift"].__setitem__(63, 80), "too hot: right_lift")


def test_a_flat_battery_stops_it():
    breaks(lambda w: [m.__setitem__(62, 101) for m in w.mem.values()], "battery")


def test_a_program_that_hangs_is_stopped_from_outside():
    real, *_ = awake()
    real.beat = time.monotonic()
    real.body[0] = 0.1
    real.watch(late=0.2)
    time.sleep(0.5)
    assert real.off and not real.body.any()
    real.drive(0.1, 0)
    try:
        real.send()
    except Fault:
        return
    raise AssertionError("it drove on")


def test_it_feels_a_wall():
    """Driving into furniture shows in the wheels; ordinary driving and turning does not."""
    real, world, _ = awake(5, noise=0, at_table=True)
    most = 0
    for k in range(60):
        real.drive(-0.15, 0.3 if k > 30 else 0)
        real.tick()
        most = max(most, real.push())
    assert most < 0.4, most
    real, world, _ = awake(5, noise=0, at_table=True)
    felt = 0
    for _ in range(100):
        real.drive(0.15, 0)
        real.tick()
        felt = felt + 1 if real.push() > 0.5 else 0
        if felt >= 8:
            return
    raise AssertionError("it felt nothing")


def test_the_scan_is_put_right_for_movement():
    """Points seen while turning fall where they would for a robot that stands still."""
    real, world, w = awake(6, noise=0)
    for _ in range(100):
        real.drive(0.0, 0.7)
        real.tick()
    true = world.r.d.qpos[world.r.b]
    at = w.place(real.scan(), real.where())
    assert np.abs(at - true)[:2].max() < 0.02 and abs(turned(at[2] - true[2])) < 0.015, at - true


def test_zeros_from_the_ends_of_travel():
    real, world, _ = bench.machine(7, noise=0)
    r, true, c = world.r, world.c, copy.deepcopy(load())
    for k in true["motors"].values():
        k["zero"] = float(k["zero"] + 700)                              # as delivered: anywhere

    def person(text, key):
        k, angle = key
        if k == "middle":
            for s in ("left", "right"):
                r.d.qpos[r.q[s]] = [0.1, 1.5, 1.4, 0.1, 0.8, 0.8]
            world.neck[:] = [0.7, -0.4]
        elif k.startswith("head"):
            world.neck[["head_pan", "head_tilt"].index(k)] = angle + 0.03
        else:
            s, j = k.split("_")
            r.d.qpos[r.q[s][JOINTS.index(j)]] = angle + 0.01 * (1 if angle > 0 else -1)
        return ""
    quiet(setup.zeros, c, person, real.buses)
    for k, m in c["motors"].items():
        if not k.startswith("wheel"):
            assert m["sign"] == true["motors"][k]["sign"], k
            assert abs(m["zero"] - true["motors"][k]["zero"]) * TICK < 0.035, (k, m, true["motors"][k])


def test_zeros_refined_by_touching():
    rng = np.random.default_rng(0)
    off, touched = np.array([0.02, -0.03, 0.025, 0.03]), []
    for x, y, z, down in ((0.2, 0, 0, 0.9), (0.2, 0.1, 0, 1.2), (0.28, -0.1, 0, 0.8), (0.28, 0.05, 0.05, 1.1), (0.24, 0, 0.1, 0.5), (0.32, 0, 0.02, 0.7), (0.24, -0.08, -0.05, 1.3), (0.3, 0.1, 0.1, 0.4)):
        q = np.array(arm.inverse(x, y, z, down))
        touched.append((q[:4] - off, np.array([x, y, z]) + rng.normal(0, 0.0015, 3)))
    k, left = setup.refine(touched)
    assert np.abs(k - off).max() < 0.012 and left < 0.004, (k, left)


def test_wheels_measured_by_driving():
    real, world, _ = bench.machine(8, noise=0, at_table=False)
    r, true, c = world.r, world.c["wheels"], real.c
    c["wheels"].update(radius=0.05, track=None, idle_amps=None)          # as the published driver has it
    sign = {k: c["motors"][k]["sign"] for k in ("wheel_left", "wheel_right")}
    was = {}

    def person(text, key):
        k, v = key
        if v == "go":
            c["motors"][k]["sign"] = 1
            was["roll"] = world.turned.copy()
        elif v == "sign":
            return "t" if (world.turned - was["roll"])[int(k == "wheel_right")] > 0 else "n"
        elif k in ("floor", "mark"):
            r.d.qpos[r.b] = START                   # carried to where there is room to turn
            was[k] = r.d.qpos[r.b].copy()
        elif k == "far":
            return str(100 * np.hypot(*(r.d.qpos[r.b] - was["floor"])[:2]))
        elif k == "turn":
            return str(math.degrees(r.d.qpos[r.b[2]] - was["mark"][2] - 4 * math.pi))
        return ""
    quiet(setup.wheels, c, person, real)
    assert {k: c["motors"][k]["sign"] for k in sign} == sign
    assert abs(c["wheels"]["radius"] / true["radius"] - 1) < 0.01 and abs(c["wheels"]["track"] / true["track"] - 1) < 0.01, c["wheels"]


def test_camera_from_a_chessboard():
    rng = np.random.default_rng(1)
    board = np.array([[FRONT + 0.25 + i * 0.03, 0.12 - j * 0.03, TABLE["height"]] for i in range(6) for j in range(9)])
    true = {"c": {"camera": dict(lens=[0.14, 0.01, 1.29], ahead_of_neck=0.03, pan=0.04, tilt=-0.06, roll=0.02)}}
    me = type("", (), true)()
    views = []
    for pan, tilt in ((0, -0.8), (0.15, -0.75), (-0.15, -0.85), (0.1, -0.95), (-0.1, -0.7)):
        px = eyes.project(board, Real.lens(me, pan + 0.04), Real.axes(me, pan, tilt))
        px = (px - [320, 180]) * 1.03 + [320, 180] + rng.normal(0, 0.15, px.shape)
        views.append((pan, tilt, setup.in_order(px.reshape(6, 9, 2)[::-1, ::-1].reshape(-1, 2), 9, 6)))
    got, left = setup.fit_camera(views, board, [0.127, 0.0, 1.301], 0.03)
    assert np.abs(np.subtract(got["lens"], true["c"]["camera"]["lens"])).max() < 0.005 and abs(got["zoom"] - 1.03) < 0.01 and left < 0.4, (got, left)
    assert max(abs(got[k] - true["c"]["camera"][k]) for k in ("pan", "tilt", "roll")) < 0.008, got


def test_grip_alone():
    real, world, _ = bench.machine(11, at_table=True)
    from basics import ISLAND
    judge = bench.Referee(world.r.m, world.r.d, ISLAND["top"])
    high = []
    world.r.after = lambda: (judge.step(), high.append(world.r.d.xpos[judge.mug][2]))
    was = world.r.d.xpos[judge.mug].copy()
    said, text = quiet(setup.grip, real.c, lambda t, k: "", real)
    world.sleep(0.5)
    now = world.r.d.xpos[judge.mug]
    assert said is None and max(high) > was[2] + 0.04 and abs(now[2] - was[2]) < 0.003 and np.hypot(*(now - was)[:2]) < 0.06, (said, text, now - was)


def test_the_whole_thing_as_a_person_starts_it():
    real, world, w = bench.machine(12)
    from basics import ISLAND
    judge = bench.Referee(world.r.m, world.r.d, ISLAND["top"])
    world.r.after = judge.step
    verdict = []
    said, text = quiet(setup.run, real.c, lambda t, k: (verdict.append(judge.verdict()) if k[0] == "end" else None, "")[1], real, w)
    assert said is None and verdict[0]["ok"] and "Udało się" in text, (said, text, verdict)


def test_it_does_not_start_in_the_wrong_place():
    real, world, w = bench.machine(13)
    real.pose[:2] += [0.6, 0.5]                                        # it was put down 80 cm from the mark
    was = world.r.d.qpos[world.r.b].copy()
    said, _ = quiet(setup.run, real.c, lambda t, k: "", real, w)
    assert said and "startu" in said and np.abs(world.r.d.qpos[world.r.b] - was).max() < 0.01, said


def test_the_settings_file_survives_saving():
    file = os.path.join(HERE, f".test-{os.getpid()}.json")
    try:
        setup.save(load(), file)
        assert load(file) == load() and open(file).read() == open(os.path.join(HERE, "..", "robots", "real.json")).read()
    finally:
        os.remove(file)


def attempt(name):
    try:
        globals()[name]()
        return name, None
    except Exception:
        return name, traceback.format_exc()


if __name__ == "__main__":
    names = [n for n in dir() if n.startswith("test_") and (len(sys.argv) < 2 or any(a in n for a in sys.argv[1:]))]
    with mp.get_context("spawn").Pool(min(4, os.cpu_count())) as pool:
        bad = [(n, e) for n, e in pool.imap(attempt, names, chunksize=1) if e]
    for n, e in bad:
        print(f"FAILED {n}\n{e}")
    print(f"{len(names) - len(bad)} of {len(names)} passed")
    sys.exit(bool(bad))
