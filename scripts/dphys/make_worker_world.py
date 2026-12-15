#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Derive a physics-worker world from the shared fleet world.

Every worker loads the same scene so static scenery keeps identical node IDs
in every worker (the merged W3D view depends on that). The generator only:
- marks robot PROTOs IMPORTABLE so a worker can adopt a robot by import;
- runs the distributed-physics agent on the world supervisor node;
- drops the fleet's unbound slots (as the ecology supervisor does live) and any slot whose body
  has a known physics defect (AARNN_SLOT_09 until the male fly no longer goes NaN);
- optionally swaps robot controllers (synthetic load for pace trials) and
  the physics step (per-worker steps: flies 8 ms, NAOs 16 ms).
Ownership is applied at runtime by the agent, after IDs are assigned.
"""

import argparse
import re

# Robot PROTOs a worker may import at run time. Both NAOs are NAO+ bodies
# (NaoPlus.proto, derived from the R2027a Nao); "Nao" stays for worlds that
# still place the plain Webots NAO. The connectome flies are the female and
# male DrosophilaMelanogaster bodies; the legacy fly PROTOs stay importable for
# worlds (and rollbacks) that still place them.
ROBOT_PROTOS = ("NaoPlus", "Nao", "CelegansRobot", "DrosophilaMelanogaster",
                "DrosophilaMelanogasterMale", "DrosophilaBancRobot", "DrosophilaFafbRobot",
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
    # Unbound slots, plus AARNN_SLOT_09: the male connectome fly's body goes NaN when it lies
    # passive (aarnn_rust ExecPlan, M7 results). A distributed world keeps held-back slots
    # (the coordinator places every slot), so a body with a physics defect is dropped here
    # until the defect is fixed.
    ap.add_argument("--drop",
                    default="AARNN_NETWORK_CELEGANS_02,AARNN_NETWORK_HEXAPOD_01,AARNN_SLOT_08,"
                            "AARNN_SLOT_09")
    ap.add_argument("--robot-controller", default="")
    ap.add_argument("--basic-step", type=int, default=0)
    ap.add_argument("--agent-controller", default="nm_dphys_worker")
    ap.add_argument("--ecology", action="store_true",
                    help="keep the world supervisor's own controller (the ecology) and run the "
                         "agent on a separate supervisor node appended after every robot")
    ap.add_argument("--keep-controller", action="append", default=[],
                    help="robot name whose original controller is kept (with --robot-controller)")
    args = ap.parse_args()
    text = open(args.base).read()
    for proto in ROBOT_PROTOS:
        text = re.sub(rf'^EXTERNPROTO ("[^"\n]*/{proto}\.proto")', r"IMPORTABLE EXTERNPROTO \1", text, flags=re.M)
    if args.basic_step:
        text = re.sub(r"basicTimeStep\s+\d+", f"basicTimeStep {args.basic_step}", text, count=1)
    drop = {d for d in args.drop.split(",") if d}
    parts = split_top_level(text)
    out = []
    deferred = []
    for chunk in parts:
        m = re.search(r'\bname\s+"([^"]+)"', chunk)
        name = m.group(1) if m else ""
        if name in drop:
            continue
        if name == "NM_SHARED_WORLD_SUPERVISOR" and not args.ecology:
            chunk = re.sub(r'controller\s+"[^"]*"', f'controller "{args.agent_controller}"', chunk, count=1)
        elif name.startswith("AARNN_") and args.robot_controller and name not in args.keep_controller:
            chunk = re.sub(r'controller\s+"[^"]*"', f'controller "{args.robot_controller}"', chunk, count=1)
        elif name in args.keep_controller:
            # Every worker loads the same world, so a kept controller would
            # start on each of them and talk to the AARNN engine until the
            # agent removed the robot. It starts with no controller instead,
            # and the agent starts the real one on the owning worker only.
            m2 = re.search(r'controller\s+"([^"]*)"', chunk)
            if m2 and m2.group(1) not in ("<none>", "<extern>"):
                deferred.append(f"{name}:{m2.group(1)}")
                chunk = chunk[:m2.start()] + 'controller "<none>"' + chunk[m2.end():]
        out.append(chunk)
    text = "".join(out)
    start_args = ""
    if deferred:
        start_args = "  controllerArgs [ " + " ".join(f'"--start={d}"' for d in deferred) + " ]\n"
        if not args.ecology:
            text = re.sub(r'(name\s+"NM_SHARED_WORLD_SUPERVISOR")', r'\1\n' + start_args.rstrip("\n"), text, count=1)
    if args.ecology:
        # Appended last, so every scenery and robot node keeps its ID.
        text = text.rstrip("\n") + (
            f'\nDEF NM_DPHYS_AGENT Robot {{\n  name "nm_dphys_agent"\n'
            f'  controller "{args.agent_controller}"\n{start_args}  supervisor TRUE\n}}\n')
    open(args.out, "w").write(text)


if __name__ == "__main__":
    main()
