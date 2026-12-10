#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Derive a physics-worker world from the shared fleet world.

Every worker loads the same scene so static scenery keeps identical node IDs
in every worker (the merged W3D view depends on that). The generator only:
- marks robot PROTOs IMPORTABLE so a worker can adopt a robot by import;
- runs the distributed-physics agent on the world supervisor node;
- drops the fleet's unbound slots (as the ecology supervisor does live);
- optionally swaps robot controllers (synthetic load for pace trials) and
  the physics step (per-worker steps: flies 8 ms, NAOs 16 ms).
Ownership is applied at runtime by the agent, after IDs are assigned.
"""

import argparse
import re

ROBOT_PROTOS = ("Nao", "CelegansRobot", "DrosophilaBancRobot", "DrosophilaFafbRobot",
                "HexapodRobot", "ZebrafishRobot")


def split_top_level(text):
    """Split a .wbt body into top-level statements (header lines kept apart)."""
    out, depth, start, i, n = [], 0, 0, 0, len(text)
    in_str = False
    while i < n:
        ch = text[i]
        if in_str:
            if ch == "\\":
                i += 2
                continue
            if ch == '"':
                in_str = False
        elif ch == '"':
            in_str = True
        elif ch == "#":
            j = text.find("\n", i)
            i = n if j < 0 else j
            continue
        elif ch in "{[":
            depth += 1
        elif ch in "}]":
            depth -= 1
            if depth == 0:
                out.append(text[start:i + 1])
                start = i + 1
        elif ch == "\n" and depth == 0:
            chunk = text[start:i + 1]
            if chunk.strip() and not re.match(r"\s*[A-Za-z]", chunk.strip()[:1] or "#"):
                pass
            if not chunk.strip() or chunk.strip().startswith("#") or chunk.strip().startswith(("EXTERNPROTO", "IMPORTABLE")):
                out.append(chunk)
                start = i + 1
        i += 1
    if text[start:].strip():
        out.append(text[start:])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--drop", default="AARNN_NETWORK_CELEGANS_02,AARNN_NETWORK_HEXAPOD_01,AARNN_SLOT_08")
    ap.add_argument("--robot-controller", default="")
    ap.add_argument("--basic-step", type=int, default=0)
    ap.add_argument("--agent-controller", default="nm_dphys_worker")
    args = ap.parse_args()
    text = open(args.base).read()
    for proto in ROBOT_PROTOS:
        text = re.sub(rf'^EXTERNPROTO ("[^"\n]*/{proto}\.proto")', r"IMPORTABLE EXTERNPROTO \1", text, flags=re.M)
    if args.basic_step:
        text = re.sub(r"basicTimeStep\s+\d+", f"basicTimeStep {args.basic_step}", text, count=1)
    drop = {d for d in args.drop.split(",") if d}
    parts = split_top_level(text)
    out = []
    for chunk in parts:
        m = re.search(r'\bname\s+"([^"]+)"', chunk)
        name = m.group(1) if m else ""
        if name in drop:
            continue
        if name == "NM_SHARED_WORLD_SUPERVISOR":
            chunk = re.sub(r'controller\s+"[^"]*"', f'controller "{args.agent_controller}"', chunk, count=1)
        elif name.startswith("AARNN_") and args.robot_controller:
            chunk = re.sub(r'controller\s+"[^"]*"', f'controller "{args.robot_controller}"', chunk, count=1)
        out.append(chunk)
    open(args.out, "w").write("".join(out))


if __name__ == "__main__":
    main()
