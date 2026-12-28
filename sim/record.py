"""Records one trial for the page index.html: the robot's shapes once, then joint positions ten times a second.

    .venv/bin/python sim/record.py --seed 90020 --raise-arms 0.13 --eyes
"""
import argparse
import glob
import json
import math
import os
import subprocess

import mujoco
import numpy as np

import scene
import eyes
from trial import trial

OUT = os.path.join(scene.ROOT, "flat", "tapes", "carry.json")
EVERY = 3                                       # trial() hands over every second control step: 25 a second, of which a third is kept
KINDS = {int(mujoco.mjtGeom.mjGEOM_BOX): "box", int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder"}


def light(v, f, cell=0.003):
    """Merges points closer than `cell`: the drawings are far finer than a screen can show."""
    if len(v) < 100:
        return v, f
    _, at, back = np.unique(np.round(v / cell).astype(int), axis=0, return_index=True, return_inverse=True)
    f = back.ravel()[f]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    return v[at], np.unique(f, axis=0)


def shapes(m):
    """Every moving body with its parent, its joint and what it looks like."""
    r = lambda a, n=5: np.round(np.asarray(a, float), n).tolist()
    meshes, bodies, number = {}, [], {}
    for b in range(1, m.nbody):
        name = m.body(b).name
        if name == "flat":
            continue
        number[b] = len(bodies)
        out = {"name": name, "parent": number.get(int(m.body_parentid[b]), -1), "pos": r(m.body_pos[b]), "quat": r(m.body_quat[b]), "look": []}
        joints = [j for j in range(m.njnt) if m.jnt_bodyid[j] == b]
        if len(joints) == 1 and m.jnt_type[joints[0]] == mujoco.mjtJoint.mjJNT_HINGE:
            out["joint"] = {"name": m.joint(joints[0]).name, "axis": r(m.jnt_axis[joints[0]]), "at": r(m.jnt_pos[joints[0]])}
        for g in np.flatnonzero(m.geom_bodyid == b):
            if m.geom_group[g] > 2:
                continue                                                # solid parts that stand in for a drawing
            part = {"pos": r(m.geom_pos[g]), "quat": r(m.geom_quat[g]), "color": r(m.geom_rgba[g][:3], 3)}
            k = int(m.geom_dataid[g])
            if k >= 0:
                part["mesh"] = m.mesh(k).name
                if part["mesh"] not in meshes:
                    v, n, f, q = m.mesh_vertadr[k], m.mesh_vertnum[k], m.mesh_faceadr[k], m.mesh_facenum[k]
                    v, f = light(m.mesh_vert[v:v + n], m.mesh_face[f:f + q])
                    meshes[part["mesh"]] = {"v": np.round(v * 1e4).astype(int).ravel().tolist(), "f": f.ravel().tolist()}        # tenths of a millimetre
            else:
                part[KINDS[int(m.geom_type[g])]] = r(m.geom_size[g])
            out["look"].append(part)
        bodies.append(out)
    return meshes, bodies


def main():
    a = argparse.ArgumentParser()
    a.add_argument("--seed", type=int, default=1000)
    a.add_argument("--raise-arms", type=float)
    a.add_argument("--out", default=OUT, help="the recording; the pictures it looked at go beside it")
    a.add_argument("--eyes", action="store_true", help="work from pictures and keep one of each look (needs ImageMagick)")
    o = a.parse_args()
    keep, frames, count, saw, edges = {}, [], [0], [], []

    def record(r, d, job):
        if not keep:
            keep["meshes"], keep["bodies"] = shapes(r.m)
            keep["joints"] = [f"{s}_{j}" for s in r.q for j in ("pan", "lift", "elbow", "wrist", "roll", "jaw")]
            keep["lost"] = r.lost.copy()
        s = getattr(r, "saw", None)
        if s and s[3] >= 0.5 and (not saw or s[0] - saw[-1][0] > 1):
            saw.append(s)
        e = getattr(r, "brink", None)
        if e and np.mean(e[3] > 0.5) > 0.2 and (not edges or e[0] - edges[-1][0] > 1.5):
            edges.append((e[0], e[1], np.stack([eyes.COLS, e[2]], 1)[e[3] > 0.5][::2], None))
        keep["color"], keep["mug"] = (r.scene["mug"]["color"], r.scene["mug"]) if r.eyes else (None, None)
        count[0] += 1
        if count[0] % EVERY == 1:
            mug = d.qpos[r.m.joint("mug").qposadr[0]:][:7]
            frames.append([round(r.time, 2), *np.round(d.qpos[r.b], 3), *np.round(np.concatenate([d.qpos[r.q[s]] for s in r.q]), 3), *np.round(mug, 4), abs(float(r.load("left")[5]))])

    change = {} if o.raise_arms is None else {"arm_raise": o.raise_arms}
    out = trial(o.seed, change=change, record=record, see=o.eyes)
    print({k: out[k] for k in ("ok", "why", "said", "time", "tries", "bumps")})
    looks, folder = [], os.path.dirname(os.path.abspath(o.out))
    for f in glob.glob(os.path.join(folder, "saw*.jpg")):               # of the last recording
        os.remove(f)
    for i, (when, raw, points, mug) in enumerate(sorted(saw + edges, key=lambda k: k[0])):
        name = f"saw{i}.jpg"
        subprocess.run(["convert", "-size", "640x360", "-depth", "8", "rgb:-", "-quality", "82", os.path.join(folder, name)], input=raw.astype(np.uint8).tobytes(), check=True)
        looks.append({"at": round(when, 2), "file": name, "edge": mug is None, "points": np.round(points, 1).tolist()})
    if keep["color"]:
        for b in keep["bodies"]:
            for part in b["look"] if b["name"] == "mug" else []:
                part["color"] = [round(float(c), 3) for c in keep["color"]]
    data = {"looks": looks, "mug": keep["mug"], "seed": o.seed, "raise": o.raise_arms or 0, "ok": out["ok"], "log": out["log"], "lost_cm": round(100 * math.hypot(*keep["lost"][:2]), 1), "lost_deg": round(abs(math.degrees(keep["lost"][2])), 1),
            "meshes": keep["meshes"], "bodies": keep["bodies"], "joints": keep["joints"], "frames": [[float(v) for v in f] for f in frames]}
    with open(o.out, "w") as f:
        json.dump(data, f, separators=(",", ":"))
    print(f"{o.out}: {os.path.getsize(o.out) / 1e6:.2f} MB, {len(frames)} frames")


if __name__ == "__main__":
    main()
