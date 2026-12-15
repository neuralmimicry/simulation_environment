#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Write a coordinator config: region cells, cell->worker map, start owners.

Cells follow the habitats; the NAO pen is split in two so the NAOs run on
different workers while apart. Workers are assigned whole cells.

--layout names a built-in layout or a JSON file mapping each cell to a
worker (a deployment renders one for its own workers). --exclude leaves out
bodies the world does not have (a soak world drops the shared NAO). --extra
merges a JSON object into the config's top level: host policies, balancer
settings, pins and body costs, as a deployment renders them.

The config's "world" block names the world the coordinator runs: a hash of
the world file and of every PROTO it declares (local PROTO files by content,
and the PROTOs they declare in turn; remote ones by URL), the PROTOs it
declares and those a supervisor may import. The coordinator's state file
records it and is never restored into another world (coordinator.py, "State
identity").
"""

import argparse
import hashlib
import json
import os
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
    with open(world) as f:
        text = f.read()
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


EXTERNPROTO_RE = re.compile(r'^[ \t]*(IMPORTABLE[ \t]+)?EXTERNPROTO[ \t]+"([^"]+)"', re.M)


def proto_name(url):
    base = url.rstrip("/").rsplit("/", 1)[-1]
    return base[:-len(".proto")] if base.endswith(".proto") else base


def world_identity(world):
    """What a coordinator state saved in this world must match.

    id: sha256 over the world file's bytes and, in declaration order, every
    PROTO it declares: a remote one (https://, webots://) by its URL, a local
    one by its path and content, and the PROTOs a local one declares, in
    turn. A changed world file, a PROTO renamed, dropped or no longer
    importable, or a PROTO file edited, gives another id.
    """
    path = os.path.abspath(world)
    with open(path, "rb") as f:
        data = f.read()
    digest = hashlib.sha256(b"world\0" + data)
    seen = set()

    def walk(text, here):
        for m in EXTERNPROTO_RE.finditer(text):
            url = m.group(2)
            remote = re.match(r"^[a-z][a-z0-9+.-]*://", url) is not None
            local = None if remote else os.path.normpath(os.path.join(here, url))
            key = url if remote else local
            if key in seen:
                continue
            seen.add(key)
            digest.update(b"proto\0" + url.encode() + b"\0")
            if local is None:
                continue
            try:
                with open(local, "rb") as f:
                    body = f.read()
            except OSError:
                digest.update(b"missing\0")
                continue
            digest.update(hashlib.sha256(body).digest())
            walk(body.decode("utf-8", "replace"), os.path.dirname(local))

    text = data.decode("utf-8", "replace")
    walk(text, os.path.dirname(path))
    declared = [(bool(m.group(1)), proto_name(m.group(2))) for m in EXTERNPROTO_RE.finditer(text)]
    return {"id": digest.hexdigest(), "file": os.path.basename(path),
            "protos": sorted({n for _, n in declared}),
            "importable": sorted({n for imp, n in declared if imp})}


def load_layout(arg):
    """A built-in layout, or a JSON file mapping every cell to a worker id."""
    if arg in LAYOUTS or (arg.isdigit() and int(arg) in LAYOUTS):
        return LAYOUTS[int(arg) if arg.isdigit() else arg]
    try:
        with open(arg) as f:
            layout = json.load(f)
    except FileNotFoundError:
        raise SystemExit(f"no layout {arg!r}: not built in and no such file") from None
    cells = {c["name"] for c in CELLS}
    if not isinstance(layout, dict) or set(layout) != cells \
            or not all(isinstance(w, str) and re.fullmatch(r"w[0-9]+", w) for w in layout.values()):
        raise SystemExit(f"{arg} must map each of {sorted(cells)} to a worker id like w0")
    return layout


def cell_of(p):
    for c in CELLS:
        if c["x"][0] <= p[0] < c["x"][1] and c["y"][0] <= p[1] < c["y"][1]:
            return c["name"]
    return "centre"


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True)
    ap.add_argument("--layout", required=True,
                    help="a built-in layout name or a JSON file mapping every cell to a worker")
    ap.add_argument("--out", required=True)
    ap.add_argument("--exclude", action="append", default=[],
                    help="a body the world does not have (repeatable)")
    ap.add_argument("--extra", help="JSON object merged into the config (hosts, balancer, pins, ...)")
    ap.add_argument("--drive", action="append", default=[],
                    help="NAME:start_s:stop_s:vx:vy (test drives, wall seconds)")
    ap.add_argument("--seek", action="append", default=[],
                    help="NAME:start_s:stop_s:TARGET:speed (drive NAME towards TARGET, m/s of sim time)")
    ap.add_argument("--patrol", action="append", default=[],
                    help="NAME:start_s:stop_s:AXIS:lo:hi:speed (move to and fro along x or y)")
    args = ap.parse_args(argv)
    layout = load_layout(args.layout)
    excluded = set(args.exclude)
    pos = {n: p for n, p in positions(args.world).items() if n not in excluded}
    missing = [n for n in ROBOTS + PROPS if n not in pos and n not in excluded]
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
           "start_pos": pos, "world": world_identity(args.world)}
    if args.extra:
        with open(args.extra) as f:
            extra = json.load(f)
        if not isinstance(extra, dict):
            raise SystemExit(f"{args.extra} must hold a JSON object")
        clash = sorted(set(extra) & set(cfg))
        if clash:
            raise SystemExit(f"{args.extra} may not set {clash}")
        cfg.update(extra)
    with open(args.out, "w") as f:
        json.dump(cfg, f, indent=1)
    by = {}
    for n, w in owner.items():
        by.setdefault(w, []).append(n)
    print(json.dumps(by, indent=1))


if __name__ == "__main__":
    main()
