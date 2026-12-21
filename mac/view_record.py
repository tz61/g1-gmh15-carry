#!/usr/bin/env python3
"""Turn a record into one HTML page with a time slider: python3 mac/view_record.py records/NAME   (writes NAME/view.html)

Needs only the Python standard library. The page works offline and contains the data at a reduced rate.
"""
import base64
import csv
import json
import math
import os
import sys

FINGERS = ("index", "middle", "ring", "pinky", "thumb")
TAXELS = (50, 50, 50, 50, 127)


def read(path, step):
    with open(path) as f:
        return [r for i, r in enumerate(csv.DictReader(f)) if i % step == 0]


def smooth(v, n):
    return [sum(v[max(0, i - n):i + n + 1]) / len(v[max(0, i - n):i + n + 1]) for i in range(len(v))]


def spans(times, on, gap=1.0, least=0.5):
    out = []
    for t, x in zip(times, on):
        if x:
            if out and t - out[-1][1] <= gap:
                out[-1][1] = t
            else:
                out.append([t, t])
    return [[round(a, 1), round(b, 1)] for a, b in out if b - a >= least]


def main(folder):
    with open(os.path.join(folder, "meta.json")) as f:
        meta = json.load(f)
    robot = read(os.path.join(folder, "robot.csv"), 5)
    while len(robot) > 1 and float(robot[0]["torso_qw"]) == 0:       # before the first message of a topic its columns are 0
        robot.pop(0)
    t0 = float(robot[0]["mono"])
    col = lambda k, scale=1.0, digits=3: [round(float(r[k]) * scale, digits) for r in robot]
    t = [round(float(r["mono"]) - t0, 2) for r in robot]
    speed = smooth([math.hypot(float(r["odom_vx"]), float(r["odom_vy"])) for r in robot], 3)
    joints = [k[:-len("_temp_winding")] for k in robot[0] if k.endswith("_temp_winding")]
    hottest = sorted(joints, key=lambda j: -max(float(r[j + "_temp_winding"]) for r in robot))[:4]
    sticks = [any(abs(float(r[k])) > 0.1 for k in ("stick_lx", "stick_ly", "stick_rx")) for r in robot]
    deg = 180 / math.pi
    charts = [
        {"title": "Walking speed", "unit": "m/s", "t": "robot", "zero": True, "series": [["body", [round(v, 3) for v in speed]]]},
        {"title": "Forward lean", "unit": "deg", "t": "robot", "series": [["torso", col("torso_pitch", deg, 2)], ["pelvis", col("pelvis_pitch", deg, 2)]]},
    ]
    hands, events = {}, []
    for side in ("left", "right"):
        path = os.path.join(folder, side + "_hand.csv")
        if not os.path.exists(path):
            continue
        rows = read(path, 2)
        th = [round(float(r["mono"]) - t0, 2) for r in rows]
        charts.append({"title": f"{side.capitalize()} hand, normal force per finger", "unit": "N", "t": side, "zero": True, "group": "force",
                       "series": [[f, [round(int(r[f"force_{f}_z"]) * 0.1, 1) for r in rows]] for f in FINGERS]})
        cells = bytearray()
        names = [f"tac_{f}_{i:03d}_z" for f, n in zip(FINGERS, TAXELS) for i in range(n)]
        for r in rows:
            cells += bytes(min(255, max(0, int(r[n]))) for n in names)
        hands[side] = {"t": th, "cells": base64.b64encode(bytes(cells)).decode(), "peak": max(cells),
                       "state": [r["state"] + (" " + r["pose"] if r["pose"] else "") for r in rows]}
        if not events:
            last = None
            for a, r in zip(th, rows):
                if r["state"] == "moving" and last not in (None, "moving"):
                    events.append([a, "open" if r["pose"] == "open" else "grip"])
                last = r["state"]
    charts.append({"title": "Hottest joint motors, winding temperature", "unit": "C", "t": "robot",
                   "series": [[j.replace("_", " "), col(j + "_temp_winding", 1, 0)] for j in hottest]})
    top = hottest[0]
    path_xy = [(float(r["odom_x"]), float(r["odom_y"])) for r in robot[::10]]
    tiles = [["Duration", f"{t[-1]:.0f} s"], ["Walked", f"{sum(math.dist(a, b) for a, b in zip(path_xy, path_xy[1:])):.1f} m"]]
    for c in charts:
        if c.get("group") == "force":
            name, v = max(c["series"], key=lambda s: max(s[1]))
            tiles.append([f"Peak force, {c['title'].split()[0].lower()} {name}", f"{max(v):.1f} N"])
    tiles.append([f"Hottest motor, {top.replace('_', ' ')}", f"{max(float(r[top + '_temp_winding']) for r in robot):.0f} C"])
    data = {"name": os.path.basename(os.path.abspath(folder)), "start": meta.get("start", ""), "t": {"robot": t, **{s: h["t"] for s, h in hands.items()}},
            "charts": charts, "hands": hands, "walking": spans(t, sticks), "events": events, "tiles": tiles, "fingers": list(FINGERS), "taxels": list(TAXELS)}
    with open(os.path.join(os.path.dirname(os.path.realpath(__file__)), "view_record.html")) as f:
        page = f.read()
    out = os.path.join(folder, "view.html")
    with open(out, "w") as f:
        f.write(page.replace("/*DATA*/null", json.dumps(data, separators=(",", ":"))))
    print(out)


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
