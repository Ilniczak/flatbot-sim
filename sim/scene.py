"""Builds the simulated world: the flat, a corrected XLeRobot and a mug.

The published robot model is used for its shapes and joint positions only. Its masses (136 kg in all), motors (35 N m) and
frictionless joints are replaced by the values in robots/xlerobot.json, each with its source.
"""
import json
import math
import os

import mujoco
import numpy as np

import arm
from basics import BOXES

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
ROBOT_XML = os.path.join(ROOT, "robots", "xlerobot", "xlerobot.xml")
ROBOT_JSON = os.path.join(ROOT, "robots", "xlerobot.json")
FLAT_JSON = BOXES
# The published file calls the arm on the robot's left "R" and the other one "L"; here arms go by the side they are on.
SUFFIX = {"left": "R", "right": "L"}
JOINT = {"pan": "Rotation", "lift": "Pitch", "elbow": "Elbow", "wrist": "Wrist_Pitch", "roll": "Wrist_Roll", "jaw": "Jaw"}
BOX = mujoco.mjtGeom.mjGEOM_BOX
# Solid boxes round the drawn arm parts and their motors, lowest and highest corner in each part's own frame.
TURRET = [((-0.026, 0.0, -0.012), (0.026, 0.086, 0.051)), ((-0.020, 0.067, 0.018), (0.020, 0.113, 0.043))]
UPPER = [((-0.035, -0.012, -0.012), (0.035, 0.130, 0.016)), ((-0.020, 0.100, -0.007), (0.020, 0.125, 0.038))]
LOWER = [((-0.035, -0.015, -0.012), (0.026, 0.022, 0.119)), ((-0.020, -0.007, 0.100), (0.020, 0.018, 0.145))]
WRIST = [((-0.035, -0.063, -0.016), (0.028, 0.012, 0.016))]
HINGE = [((-0.010, -0.021, -0.024), (0.008, 0.009, 0.024))]
THINGS, FLAT = 1, 2                         # contact groups: the flat never needs testing against itself


def load_params(path=ROBOT_JSON):
    return json.load(open(path))


def vary(params, rng, amount=1.0):
    """One plausible robot: every value with a `range` is drawn from it. amount=0 gives the nominal robot."""
    out = {}
    for k, v in params["physics"].items():
        if isinstance(v, dict) and "value" in v:
            lo, hi = v.get("range", (v["value"], v["value"]))
            x = v["value"]
            out[k] = x + amount * (rng.uniform(lo, hi) - x) if amount else x
        else:
            out[k] = v
    return out


def mug_spec(rng=None, amount=1.0):
    """A stoneware mug with a handle, metres and kilograms."""
    nominal, spread = dict(height=0.090, radius=0.0405, wall=0.0045, mass=0.32), dict(height=0.008, radius=0.002, wall=0.0007, mass=0.06)
    if rng is None:
        return nominal
    return {k: v + amount * rng.uniform(-1, 1) * spread[k] for k, v in nominal.items()}


def _quat_z(a):
    return [math.cos(a / 2), 0, 0, math.sin(a / 2)]


def _look(pitch):
    """Camera facing forward (+x), tilted by `pitch` radians; MuJoCo cameras look along their own -z."""
    f, r = np.array([math.cos(pitch), 0, math.sin(pitch)]), np.array([0, -1.0, 0])
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.stack([r, np.cross(r, f), -f], 1).ravel())
    return q


def add_mug(spec, mug, pos, yaw, friction):
    H, R, W, n = mug["height"], mug["radius"], mug["wall"], 20
    body = spec.worldbody.add_body(name="mug", pos=pos, quat=_quat_z(yaw))
    body.add_freejoint(name="mug")
    LIFT = 0.0015                                  # the mug stands on its base plate only, as a real one stands on its foot
    common = dict(contype=THINGS, conaffinity=THINGS | FLAT, condim=4, friction=[friction, 0.005, 0.0001], solref=[0.004, 1], solimp=[0.95, 0.99, 0.0005, 0.5, 2], group=1, rgba=[0.95, 0.47, 0.2, 1])
    wide = (R - W / 2) * math.tan(math.pi / n)
    grip = ((R + 0.026, H / 2, 0.004, 0.0275), (R + 0.012, H / 2 + 0.0235, 0.013, 0.004), (R + 0.012, H / 2 - 0.0235, 0.013, 0.004))
    rho = mug["mass"] / (n * 8 * W / 2 * wide * (H - LIFT) / 2 + math.pi * (R - W / 2) ** 2 * 0.006 + sum(8 * a * 0.005 * b for _, _, a, b in grip))
    for i in range(n):
        a = 2 * math.pi * (i + 0.5) / n
        body.add_geom(name=f"mug_wall{i}", type=BOX, pos=[(R - W / 2) * math.cos(a), (R - W / 2) * math.sin(a), (H + LIFT) / 2], quat=_quat_z(a), size=[W / 2, wide, (H - LIFT) / 2], density=rho, **common)
    body.add_geom(name="mug_base", type=mujoco.mjtGeom.mjGEOM_CYLINDER, pos=[0, 0, 0.003], size=[R - W / 2, 0.003, 0], density=rho, **common)
    for i, (x, z, a, b) in enumerate(grip):
        body.add_geom(name=f"mug_handle{i}", type=BOX, pos=[x, 0, z], size=[a, 0.005, b], density=rho, **common)
    return body


def _finger(body, name, near, far, thick, wide, side, material):
    """A straight finger as three boxes from `near` to `far` (points on its inner face, in the body's x-y plane), thinner towards the tip."""
    (x0, y0), (x1, y1) = near, far
    a = math.atan2(y1 - y0, x1 - x0)
    n = (-math.sin(a) * side, math.cos(a) * side)                   # away from the thing being held
    L = math.hypot(x1 - x0, y1 - y0)
    for i in range(3):
        t, w, h = np.interp((i + 0.5) / 3, [0, 1], thick), np.interp((i + 0.5) / 3, [0, 1], wide), L / 6
        mx, my = x0 + (x1 - x0) * (i + 0.5) / 3 + n[0] * t / 2, y0 + (y1 - y0) * (i + 0.5) / 3 + n[1] * t / 2
        body.add_geom(name=f"{name}{i}", type=BOX, pos=[mx, my, 0], quat=_quat_z(a), size=[h, t / 2, w / 2], mass=0, group=3, **material)


def robot_spec(p):
    s = mujoco.MjSpec.from_file(ROBOT_XML)
    s.meshdir = os.path.join(os.path.dirname(ROBOT_XML), "assets")
    for g in s.geoms:                                               # shapes from the drawing are for looking at; the solid parts are added below
        g.contype = g.conaffinity = 0
        g.group = 2
    chassis = s.body("chassis")
    chassis.quat = [1, 0, 0, 0]
    chassis.pos = [0, 0, 0]
    for g in chassis.geoms:
        s.delete(g)
    for b in chassis.bodies:
        if b.name.startswith("Rotation_Pitch"):
            side = 1 if b.name.endswith("_R") else -1
            b.pos = [p["arm_foot_x"], side * p["arm_foot_y"], p["arm_foot_z"] + p["arm_raise"]]
    for a in list(s.actuators):
        s.delete(a)
    for t in list(s.tendons):
        s.delete(t)
    arms = [s.body(n) for n in ("Rotation_Pitch", "Rotation_Pitch_R")]
    in_arm = {b.name for a in arms for b in [a, *a.find_all("body")]}
    for b in list(chassis.bodies):                                  # the older omni-wheel base goes; version 0.4 is drawn below
        if b.name not in in_arm:
            s.delete(b)
    arm_mass = sum(b.mass for b in s.bodies if b.name in in_arm)
    scale = p["arm_mass"] * 2 / arm_mass
    for b in s.bodies:
        if b.name in in_arm:
            b.mass *= scale
            b.inertia = b.inertia * scale
    rest = p["robot_mass"] - 2 * p["arm_mass"]
    w, d, h, zc = p["cart_width"], p["cart_depth"], p["cart_height"], p["mass_height"]
    chassis.mass, chassis.ipos, chassis.explicitinertial = rest, [-0.02, 0, zc], True
    chassis.inertia = [rest * (w * w + 0.36) / 12, rest * (d * d + 0.36) / 12, rest * (w * w + d * d) / 12]
    solid = dict(mass=0, contype=THINGS, conaffinity=THINGS | FLAT, friction=[0.5, 0.005, 0.0001], group=1)
    green, dark = [0.12, 0.43, 0.33, 1], [0.16, 0.18, 0.17, 1]
    chassis.add_geom(name="cart_low", type=BOX, size=[d / 2, w / 2, 0.045], pos=[0, 0, 0.18], rgba=green, **solid)
    chassis.add_geom(name="cart_mid", type=BOX, size=[d / 2, w / 2, 0.045], pos=[0, 0, 0.45], rgba=green, **solid)
    chassis.add_geom(name="cart_top", type=BOX, size=[d / 2, w / 2, 0.045], pos=[0, 0, h - 0.045], rgba=green, **solid)
    chassis.add_geom(name="cart_axle", type=BOX, size=[0.07, w / 2 - 0.02, 0.03], pos=[0, 0, 0.075], rgba=dark, **solid)
    for i, (x, y) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        chassis.add_geom(name=f"cart_post{i}", type=BOX, size=[0.008, 0.008, h / 2 - 0.03], pos=[x * (d / 2 - 0.01), y * (w / 2 - 0.01), h / 2 + 0.01], rgba=dark, **solid)
    for i, y in enumerate((1, -1)):
        chassis.add_geom(name=f"cart_wheel{i}", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.0635, 0.015, 0], pos=[0, y * w / 2, 0.066], quat=[0.70711, 0.70711, 0, 0], rgba=dark, **solid)
    # The stock arm base, its neck and the printed riser under them, measured on the makers' model and on our design of the riser.
    # The base stands against the front wall of the top shelf, whose floor is 0.685 m up.
    front, up = d / 2 - 0.0125, 0.685 + p["arm_raise"]
    def block(name, back, fore, half, low, high, y=0, c=dark):       # back and fore count from the front of the arm base, forwards
        chassis.add_geom(name=name, type=BOX, size=[(fore - back) / 2, half, (high - low) / 2], pos=[front + (back + fore) / 2, y, (low + high) / 2], rgba=c, **solid)
    block("riser", -0.122, 0, 0.193, 0.685, up + 0.0826)
    block("neck_box", -0.122, 0.0285, 0.060, up + 0.07, up + 0.135)
    block("neck_foot", -0.105, -0.02, 0.050, up + 0.135, up + 0.150)
    block("neck", -0.105, -0.02, 0.024, up + 0.150, up + 0.300)
    block("neck_top", -0.105, -0.02, 0.032, up + 0.300, up + 0.378)
    if p["arm_raise"] > 0:
        for i, y in enumerate((1, -1)):
            block(f"front_jaw{i}", 0, 0.031, 0.024, 0.753, 0.803, y * 0.135)
            block(f"upright{i}", 0, 0.023, 0.030, 0.777, up + 0.07, y * 0.056)
            block(f"back_jaw{i}", -0.356, -0.122, 0.013, 0.753, 0.808, y * 0.098)
    chassis.add_geom(name="head", type=BOX, size=[0.10, 0.03, 0.02], pos=[0.02, 0, 1.18 + p["arm_raise"]], rgba=[0.9, 0.93, 0.9, 1], **solid)
    chassis.add_camera(name="head_cam", pos=[0.127, 0, 1.171 + p["arm_raise"]], fovy=43.3, quat=_look(-0.75))

    # The base: wheels push it wherever the controller asks, up to what they can grip. Slip shows up as an odometry error in robot.py.
    for j, n in ((s.joint("slide_joint_x"), "x"), (s.joint("slide_joint_y"), "y"), (s.joint("hinge_joint_z"), "turn")):
        j.name = f"base_{n}"
        j.damping = [0, 0, 0]
        j.frictionloss = 0
        push = p["base_push"] * (0.2 if n == "turn" else 1)
        a = s.add_actuator(name=f"base_{n}", target=j.name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        a.set_to_velocity(kv=p["base_grip"] * (0.05 if n == "turn" else 1))
        a.forcerange, a.forcelimited = [-push, push], True

    skin = dict(priority=1, contype=THINGS, conaffinity=THINGS | FLAT, condim=4, friction=[p["finger_friction"], 0.005, 0.0001], solref=[0.004, 1], solimp=[0.95, 0.99, 0.0005, 0.5, 2], rgba=[0.2, 0.2, 0.2, 1])
    for side, x in SUFFIX.items():
        tail = "_2" if x == "R" else ""
        for k, base in JOINT.items():
            j = s.joint(f"{base}_{x}")
            j.name = f"{side}_{k}"
            j.damping, j.frictionloss, j.armature = [p["joint_damping"], 0, 0], p["joint_friction"], p["joint_armature"]
            j.range = [-0.17, 1.75] if k == "jaw" else list(arm.LIMITS[k])
            top = p["servo_torque"] * (p["jaw_torque_share"] if k == "jaw" else 1)
            a = s.add_actuator(name=f"{side}_{k}", target=j.name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
            # A motor that gets weaker the faster it turns, as the real servo does; the plain position actuator would have no top speed.
            a.set_to_dcmotor(motorconst=[0, 0], resistance=0, nominal=[12, p["servo_torque"], p["servo_speed"]], saturation=[top, 0, 0], controller=[p["servo_stiffness"], 0, p["servo_damping"], 0, 0, 12], ctrlspec=1)
            a.ctrlrange, a.ctrllimited = [j.range[0] - 0.4, j.range[1] + 0.4], True
        hull = dict(contype=THINGS, conaffinity=THINGS | FLAT, group=3, mass=0, rgba=[0.3, 0.3, 0.3, 1])
        turret, upper, lower, wrist, hand, jaw = (s.body(n + tail) for n in ("Rotation_Pitch", "Upper_Arm", "Lower_Arm", "Wrist_Pitch_Roll", "Fixed_Jaw", "Moving_Jaw"))
        if x == "R":
            turret = s.body("Rotation_Pitch_R")
        for body, name, boxes in ((turret, "turret", TURRET), (upper, "upper", UPPER), (lower, "lower", LOWER), (wrist, "wrist", WRIST), (jaw, "hinge", HINGE)):
            for i, (lo, hi) in enumerate(boxes):
                body.add_geom(name=f"{side}_{name}{i}", type=BOX, pos=(np.add(lo, hi) / 2).tolist(), size=(np.subtract(hi, lo) / 2).tolist(), **hull)
        hand.add_geom(name=f"{side}_palm", type=BOX, pos=[0.003, -0.023, 0], size=[0.033, 0.017, 0.024], **hull)
        _finger(hand, f"{side}_fixed", (0.014, -0.040), (0.008, -0.106), (0.022, 0.004), (0.028, 0.008), 1, skin)
        _finger(jaw, f"{side}_moving", (-0.0085, -0.025), (-0.0115, -0.082), (0.014, 0.003), (0.022, 0.008), 1, skin)
        hand.add_site(name=f"{side}_grip", pos=[0.004, -0.095, 0], size=[0.004] * 3, group=4)
        hand.add_camera(name=f"{side}_wrist_cam", pos=[0.055, -0.02, 0], fovy=60, quat=[0.5, 0.5, 0.5, 0.5])
    return s


def flat_spec(near=None, far=1.2):
    """The flat, or only what lies within `far` metres of the given (x, y) points: thousands of boxes in other rooms cost time and change nothing."""
    b = np.array(json.load(open(FLAT_JSON)))
    if near is not None:
        q = np.asarray(near, float)[:, :2]
        mid, half = (b[:, [1, 3]] + b[:, [0, 2]]) / 2, (b[:, [1, 3]] - b[:, [0, 2]]) / 2
        gap = np.maximum(np.abs(q[:, None] - mid) - half, 0)
        b = b[np.hypot(gap[..., 0], gap[..., 1]).min(0) <= far]
    s = mujoco.MjSpec()
    s.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, pos=[8, 6, 0], size=[10, 8, 0.1], contype=THINGS, conaffinity=FLAT, friction=[0.8, 0.005, 0.0001], rgba=[0.72, 0.6, 0.46, 1])
    body = s.worldbody.add_body(name="flat")
    for i, (x0, x1, y0, y1, z0, z1) in enumerate(b):
        body.add_geom(name=f"flat{i}", type=BOX, pos=[(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2], size=[(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2], contype=THINGS, conaffinity=FLAT, friction=[0.05, 0.005, 0.0001], solref=[0.004, 1], group=1, rgba=[0.80, 0.78, 0.74, 1])          # the mug's own friction counts here
    return s


def build(p, mug=None, mug_at=(0, 0, 0), mug_yaw=0.0, flat=True, near=None, start=(0, 0, 0)):
    s = flat_spec(near) if flat else mujoco.MjSpec()
    s.compiler.degree = False
    if not flat:
        s.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[5, 5, 0.1], contype=THINGS, conaffinity=FLAT | THINGS)
    s.attach(robot_spec(p), prefix="", frame=s.worldbody.add_frame())          # one robot, so its names stay as they are
    if mug:
        add_mug(s, mug, mug_at, mug_yaw, p["mug_friction"])
    o = s.option
    o.timestep, o.integrator, o.cone, o.impratio = 0.002, mujoco.mjtIntegrator.mjINT_IMPLICITFAST, mujoco.mjtCone.mjCONE_ELLIPTIC, 10
    o.noslip_iterations = 10                    # without it a held mug creeps 12 mm in half a minute; with it under 1 mm
    s.visual.global_.offwidth, s.visual.global_.offheight = 1280, 960
    s.worldbody.add_light(pos=[13, 4, 4], dir=[0, 0, -1], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, diffuse=[0.55] * 3)
    m = s.compile()
    d = mujoco.MjData(m)
    for k, v in zip(("base_x", "base_y", "base_turn"), start):
        d.qpos[m.joint(k).qposadr[0]] = v
    return m, d
