#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Write a coordinator config: region cells, cell->worker map, start owners.

Cells follow the habitats; the NAO pen is split in two so the NAOs run on
different workers while apart. Workers are assigned whole cells.
"""

import argparse
import json
import re

PROPS = ["NM_PLAY_BALL_RED", "NM_PLAY_BALL_YELLOW", "NM_PLAY_BALL_BLUE", "NM_PLAY_BLOCK_WHITE",
         "NM_PLAY_BLOCK_TALL", "NM_PLAY_CRATE", "NM_PLAY_SKITTLE", "NM_PLAY_ROLLER", "NM_PLAY_GATE",
         "NM_PLAY_NPC"]
ROBOTS = ["AARNN_NETWORK_SHARED_SNN", "AARNN_NETWORK_NAO_0", "AARNN_NETWORK_CELEGANS_01",
          "AARNN_SLOT_06", "AARNN_SLOT_09", "AARNN_SLOT_07"]
CELLS = [
    {"name": "room_w", "x": [-10, -0.65], "y": [-9, -2.5]},
    {"name": "room_e", "x": [-0.65, 10], "y": [-9, -2.5]},
    {"name": "orchard_n", "x": [-10, -2.5], "y": [-0.2, 9]},
    {"name": "orchard_s", "x": [-10, -2.5], "y": [-2.5, -0.2]},
    {"name": "stream", "x": [2.5, 10], "y": [-2.5, 9]},
    {"name": "centre", "x": [-2.5, 2.5], "y": [-2.5, 9]},
]
LAYOUTS = {
    1: {c["name"]: "w0" for c in CELLS},
    2: {"room_e": "w0", "room_w": "w0", "centre": "w0", "stream": "w0",
        "orchard_n": "w1", "orchard_s": "w1"},
    "2x": {"room_e": "w0", "centre": "w0", "stream": "w0",
           "room_w": "w1", "orchard_n": "w1", "orchard_s": "w1"},
    # Balanced by measured cost on sm01 (ms of wall per 8 ms step): one fly
    # about 20, one NAO about 4.4, worm, fish and props about 2 together.
    "2b": {"orchard_n": "w0", "centre": "w0", "stream": "w0", "room_e": "w0",
           "orchard_s": "w1", "room_w": "w1"},
    # Cross-host: the west half of the NAO pen on a second host.
    # Handoff bench: the worm, NAO 0, a fly and a ball each cross a boundary.
    "hb": {"room_e": "w0", "centre": "w0", "orchard_n": "w0", "stream": "w0",
           "room_w": "w1", "orchard_s": "w1"},
    "xh": {"room_e": "w0", "centre": "w0", "stream": "w0", "orchard_n": "w0", "orchard_s": "w0",
           "room_w": "w1"},
    3: {"room_e": "w0", "room_w": "w0", "centre": "w0", "stream": "w0",
        "orchard_n": "w1", "orchard_s": "w2"},
    # Layout 3 with the stream (fish) on a fourth worker, for moving one
    # worker to another host with the rest unchanged.
    "x4": {"room_e": "w0", "room_w": "w0", "centre": "w0", "orchard_n": "w1", "orchard_s": "w2",
           "stream": "w3"},
    4: {"room_e": "w0", "centre": "w0", "room_w": "w1", "stream": "w1",
        "orchard_n": "w2", "orchard_s": "w3"},
}


def positions(world):
    text = open(world).read()
    pos = {}
    for name in ROBOTS:
        m = re.search(r'translation\s+([-\d.e]+)\s+([-\d.e]+)\s+([-\d.e]+)[^{}]*?name\s+"%s"' % name, text, re.S)
        if not m:
            m = re.search(r'\{[^{}]*?translation\s+([-\d.e]+)\s+([-\d.e]+)\s+([-\d.e]+)[^{}]*?name\s+"%s"' % name, text, re.S)
        if m:
            pos[name] = [float(m.group(i)) for i in (1, 2, 3)]
    for d in PROPS:
        m = re.search(r"DEF %s Solid \{\s*translation\s+([-\d.e]+)\s+([-\d.e]+)\s+([-\d.e]+)" % d, text)
        if m:
            pos[d] = [float(m.group(i)) for i in (1, 2, 3)]
    return pos


def cell_of(p):
    for c in CELLS:
        if c["x"][0] <= p[0] < c["x"][1] and c["y"][0] <= p[1] < c["y"][1]:
            return c["name"]
    return "centre"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True)
    ap.add_argument("--layout", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--drive", action="append", default=[],
                    help="NAME:start_s:stop_s:vx:vy (test drives, wall seconds)")
    ap.add_argument("--seek", action="append", default=[],
                    help="NAME:start_s:stop_s:TARGET:speed (drive NAME towards TARGET, m/s of sim time)")
    ap.add_argument("--patrol", action="append", default=[],
                    help="NAME:start_s:stop_s:AXIS:lo:hi:speed (move to and fro along x or y)")
    args = ap.parse_args()
    layout = LAYOUTS[int(args.layout) if args.layout.isdigit() else args.layout]
    pos = positions(args.world)
    missing = [n for n in ROBOTS + PROPS if n not in pos]
    if missing:
        raise SystemExit(f"no start pose for {missing}")
    owner = {n: layout[cell_of(p)] for n, p in pos.items()}
    drives = {}
    for d in args.drive:
        name, a, b, vx, vy = d.split(":")
        drives.setdefault(name, []).append([float(a), float(b), float(vx), float(vy)])
    seeks = {}
    for d in args.seek:
        name, a, b, target, speed = d.split(":")
        seeks[name] = [float(a), float(b), target, float(speed)]
    patrols = {}
    for d in args.patrol:
        name, a, b, axis, lo, hi, speed = d.split(":")
        patrols[name] = [float(a), float(b), {"x": 0, "y": 1}[axis], float(lo), float(hi), float(speed)]
    cfg = {"cells": CELLS, "cell_worker": layout, "initial_owner": owner, "drives": drives,
           "seeks": seeks, "patrols": patrols,
           "start_pos": pos}
    json.dump(cfg, open(args.out, "w"), indent=1)
    by = {}
    for n, w in owner.items():
        by.setdefault(w, []).append(n)
    print(json.dumps(by, indent=1))


if __name__ == "__main__":
    main()
