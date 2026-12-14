#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Write a coordinator state file for a rollback-merge check in CI.

The checkpoints are built from the shared world itself, the way a worker
exports them:
- AARNN_NETWORK_NAO_0 moved 0.2 m along x (a robot that walked);
- AARNN_NETWORK_HEXAPOD_01 as a start-up seed: controller "<none>" and no
  DEF name, which merge_checkpoints.py must repair from the base node;
- NM_ROLLBACK_PROBE, a small prop the base world lacks, to be appended.

CI merges this state into the shared world and loads the result in Webots.

    rollback_fixture.py WORLD STATE_OUT
"""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import merge_checkpoints as mc  # noqa: E402

MOVED = "AARNN_NETWORK_NAO_0"
SEED = "AARNN_NETWORK_HEXAPOD_01"
PROBE = "NM_ROLLBACK_PROBE"
PROBE_NODE = """DEF NM_ROLLBACK_PROBE Solid {
  translation 0 0 3
  children [
    Shape {
      geometry DEF NM_ROLLBACK_PROBE_SPHERE Sphere {
        radius 0.05
      }
    }
  ]
  name "nm rollback probe"
  boundingObject USE NM_ROLLBACK_PROBE_SPHERE
  physics Physics {
    density -1
    mass 0.05
  }
}"""
_TRANSLATION = re.compile(r"translation\s+(\S+)\s+(\S+)\s+(\S+)")


def node_text(world_text: str, nodes: list[mc.Node], entity: str) -> str:
    node = next((n for n in nodes if n.entity() == entity), None)
    if node is None:
        raise ValueError(f"{entity} is not in the world")
    return world_text[node.start:node.end]


def moved(text: str, dx: float) -> str:
    """The node with its own (top-level) translation shifted by dx."""
    match = _TRANSLATION.search(text)
    if match is None or "{" in text[text.index("{") + 1:match.start()]:
        raise ValueError("no top-level translation before the first child node")
    x = float(match.group(1)) + dx
    return f"{text[:match.start()]}translation {x:g} {match.group(2)} {match.group(3)}{text[match.end():]}"


def seed(text: str) -> str:
    """The node as a start-up seed exports it: no DEF, controller "<none>"."""
    text = re.sub(r"^DEF\s+\S+\s+", "", text)
    text, n = re.subn(r'controller\s+"[^"]*"', 'controller "<none>"', text, count=1)
    if n != 1:
        raise ValueError("the seed body has no controller field")
    return text


def build_state(world_text: str) -> dict:
    nodes = mc.parse_world(world_text).nodes
    checkpoints = {
        MOVED: [5000.0, moved(node_text(world_text, nodes, MOVED), 0.2)],
        SEED: [64.0, seed(node_text(world_text, nodes, SEED))],
        PROBE: [5000.0, PROBE_NODE],
    }
    return {"version": 1, "checkpoints": checkpoints}


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print(__doc__.strip().splitlines()[-1].strip(), file=sys.stderr)
        return 1
    state = build_state(Path(argv[0]).read_text(encoding="utf-8"))
    Path(argv[1]).write_text(json.dumps(state, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
