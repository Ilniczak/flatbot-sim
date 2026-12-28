"""Where the joints must go to put the finger tips somewhere: closed form, for one SO-100/101 arm.

The arm turns about an upright axis (pan) and moves in the upright plane this gives. In that plane it has three joints
(shoulder, elbow, wrist), so a point and a tilt fix everything. The last joint rolls the gripper about its own axis.
"""
import json
import math
import os

with open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "robots", "xlerobot.json")) as _f:
    _arm = json.load(_f)["arm"]                                 # shared with tools/robot-fit.mjs
SHOULDER = _arm["shoulder"]     # forward from the pan axis, and height above the arm's foot
UPPER = _arm["upper"]           # shoulder -> elbow
LOWER = _arm["lower"]           # elbow -> wrist
HAND = _arm["hand"]             # wrist -> start of the gripper
FINGER = _arm["finger"]         # start of the gripper -> finger tip
LIMITS = _arm["limits"]
KEEP_OUT = _arm["keep_out"]     # the wrist joint stays farther out than this, or higher

L1, A0 = math.hypot(*UPPER), math.atan2(UPPER[1], UPPER[0])
L2, B0 = math.hypot(*LOWER), math.atan2(LOWER[1], LOWER[0])
JOINTS = ("pan", "lift", "elbow", "wrist", "roll")


def forward(q, grip=FINGER, side=0.0):
    """Point between the fingers (x forward, y left, z up, from the pan axis at the arm's foot) and the hand's elevation."""
    pan, lift, elbow, wrist = q[:4]
    a, b = A0 + lift, B0 + lift - elbow
    g = lift - elbow - wrist
    reach = HAND + grip
    r = SHOULDER[0] + L1 * math.cos(a) + L2 * math.cos(b) + reach * math.cos(g)
    z = SHOULDER[1] + L1 * math.sin(a) + L2 * math.sin(b) + reach * math.sin(g)
    return (r * math.cos(pan), -r * math.sin(pan), z), g


def inverse(x, y, z, down, roll=0.0, grip=FINGER, spare=0.0):
    """Joint angles that put the point `grip` metres along the gripper at x, y, z with the hand pointing `down` radians below level.

    Returns None when the point is out of reach or a joint would pass its limit less `spare`.
    """
    pan, r = -math.atan2(y, x), math.hypot(x, y)      # a positive pan turns the arm to the right
    g, reach = -down, HAND + grip
    u = r - SHOULDER[0] - reach * math.cos(g)
    v = z - SHOULDER[1] - reach * math.sin(g)
    if u + SHOULDER[0] < KEEP_OUT[0] and v + SHOULDER[1] < KEEP_OUT[1]:
        return None                                      # the wrist would touch the arm's own foot
    d2 = u * u + v * v
    c = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if not -1 < c < 1:
        return None
    bend = math.acos(c)                                  # elbow above the line from shoulder to wrist
    b = math.atan2(v, u) - math.atan2(L1 * math.sin(bend), L2 + L1 * math.cos(bend))
    a = b + bend
    lift = a - A0
    elbow = lift + B0 - b
    wrist = lift - elbow - g
    q = [pan, *((t + math.pi) % (2 * math.pi) - math.pi if not lo <= t <= hi else t for t, (lo, hi) in zip((lift, elbow, wrist), (LIMITS[k] for k in ("lift", "elbow", "wrist")))), roll]
    if any(not LIMITS[k][0] + spare <= t <= LIMITS[k][1] - spare for k, t in zip(JOINTS, q)):
        return None
    return q
