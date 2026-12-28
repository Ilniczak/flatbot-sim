"""What the program, the simulated robot and the real one have in common."""
import json
import math
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FRONT = 0.175                                   # the cart's front edge, ahead of its centre
DT = 0.02                                       # the controller runs at 50 Hz
JOINTS = ("pan", "lift", "elbow", "wrist", "roll", "jaw")
FOLDED = {"left": [-1.8, 1.9, 0.7, -0.78, 0.0, 0.0], "right": [1.8, 1.9, 0.7, -0.78, 0.0, 0.0]}      # both arms upright, inside the outline of the cart
TICK = 2 * math.pi / 4096                       # encoder resolution
PLACE = os.path.abspath(os.environ.get("FLATBOT_PLACE") or os.path.join(ROOT, "flat", "place.json"))      # where the furniture stands; the variable names another home
_p = json.load(open(PLACE))
TABLE, ISLAND, START = _p["table"], _p["island"], tuple(_p["start"])
BOXES = os.path.join(os.path.dirname(PLACE), _p["boxes"])               # everything solid in it


def turned(a):
    return (a + math.pi) % (2 * math.pi) - math.pi
