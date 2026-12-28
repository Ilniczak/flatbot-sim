"""Shows what the eyes make of real photographs (needs ImageMagick).

    .venv/bin/python sim/photo_test.py sim/photos

Every photo is turned upright, cut to what the robot's camera would see and given to the network. The points it found are
drawn into sim/photos/found/. If sim/photos/marks.json holds {"name.jpg": [[column, row] x 5]} set by hand on those
640 x 360 pictures, in the order of eyes.marks, the distances to them are printed as well; a null stands for a point that cannot be seen.
"""
import argparse
import glob
import json
import os
import subprocess

import numpy as np

import eyes
from net import Finder

NAMES = ("foot", "rim", "rim left", "rim right", "handle")
COLORS = ("red", "lime", "blue", "cyan", "magenta")


def read(file, lens):
    """The photo as the robot's camera would have taken it. lens: 35 mm equivalent, used when the photo does not say."""
    said = subprocess.run(["identify", "-format", "%w %h %[EXIF:FocalLengthIn35mmFilm]", file], capture_output=True, text=True, check=True).stdout.split()
    w, h = int(said[0]), int(said[1])
    lens = float(said[2]) if len(said) > 2 and float(said[2]) > 0 else lens
    scale = eyes.FOCAL / (lens / 43.27 * np.hypot(w, h))
    raw = subprocess.run(["convert", file, "-auto-orient", "-resize", f"{scale * 100:.4f}%", "-colorspace", "sRGB", "-type", "TrueColor", "-depth", "8", "ppm:-"], capture_output=True, check=True).stdout
    head = raw.split(b"\n", 3)
    w, h = map(int, head[1].split())
    x = np.frombuffer(head[3], np.uint8).reshape(h, w, 3)
    a, b = max(0, eyes.W - w), max(0, eyes.H - h)                       # a phone held upright sees less to the sides
    x = np.pad(x, ((b // 2, b - b // 2), (a // 2, a - a // 2), (0, 0)), mode="edge")
    j, i = (x.shape[0] - eyes.H) // 2, (x.shape[1] - eyes.W) // 2
    return x[j:j + eyes.H, i:i + eyes.W], lens


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("folder")
    a.add_argument("--lens", type=float, default=26, help="35 mm equivalent focal length when a photo does not say")
    o = a.parse_args()
    files = sorted(f for f in glob.glob(os.path.join(o.folder, "*")) if f.lower().endswith((".jpg", ".jpeg", ".png", ".webp", ".heic")))
    marks = os.path.join(o.folder, "marks.json")
    marks = json.load(open(marks)) if os.path.exists(marks) else {}
    out, finder, off, seen = os.path.join(o.folder, "found"), Finder(), [], 0
    os.makedirs(out, exist_ok=True)
    for f in files:
        x, lens = read(f, o.lens)
        points, sure = finder(x)
        seen += sure >= 0.5
        name = os.path.basename(f)
        draw = [v for (c, r), k in zip(points, COLORS) for v in ("-fill", k, "-stroke", "white", "-draw", f"circle {c:.1f},{r:.1f} {c + 4:.1f},{r:.1f}")]
        subprocess.run(["convert", "-size", f"{eyes.W}x{eyes.H}", "-depth", "8", "rgb:-", *draw, os.path.join(out, os.path.splitext(name)[0] + ".png")], input=x.tobytes(), check=True)
        line = f"{name}: sure {sure:.2f}, lens {lens:.0f} mm"
        if name in marks:
            d = [np.nan if m is None else float(np.hypot(*(p - m))) for p, m in zip(points, marks[name])]
            off.append(d)
            line += ", off by " + " ".join(f"{v:.0f}" for v in d) + " px"
        print(line)
    print(f"{seen} of {len(files)} recognised; pictures with the points are in {out}")
    if off:
        print("median: " + ", ".join(f"{n} {v:.1f} px" for n, v in zip(NAMES, np.nanmedian(off, 0))))
