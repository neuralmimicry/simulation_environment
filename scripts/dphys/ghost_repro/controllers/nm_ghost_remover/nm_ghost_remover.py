# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Minimal repro of the distributed-physics ghost-removal crash.

Stock Webots R2025a segfaulted on the step after the dphys worker agent removed
a runtime-imported ghost Solid (docs/distributed-physics.md, trials val4,
val5, hb5). The agent had set the ghost's translation in the same step, and the
ecology supervisor in the same Webots may still hold handles of removed bodies.
Upstream #7080 (first in R2027a) drops queued field sets of a removed node, and
#7023 purges the controller's pose cache on removal.

This supervisor runs the removal patterns the agent would use if it stopped
parking ghosts, each for NM_GHOST_REPRO_CYCLES cycles (default 60):

- ``park``: control. One ghost is parked 100 m down and brought back; never
  removed. This is what the agent does today and must always pass.
- ``remove_after_step``: import a ghost, step, remove it, step.
- ``set_then_remove``: import a ghost, step, set its translation and remove it
  in the same step (the agent's adopt path removed a ghost it had just moved).
- ``cross_supervisor``: import a ghost that the second supervisor
  (nm_ghost_setter) then moves every step; remove it while that supervisor
  keeps setting fields of its stale handle.
- ``replica_remove``: import a controller-less NAO replica (as a dphys
  prebuild), step, set its pose and velocity and remove it in the same step.

Every ghost is a static capsule with a bounding object, touching a dynamic
ball and inside a distance sensor's rays, as in a physics worker.

Progress goes to the JSON-lines file named by NM_GHOST_REPRO_REPORT (default
ghost_repro.jsonl in the working directory), one flushed line per cycle, so a
crash shows the variant and cycle it happened in. The last line is
{"done": true, ...}; then Webots quits with status 0.
"""

from __future__ import annotations

import json
import os
import sys
import time
from typing import Callable, TextIO

from controller import Node, Supervisor

sup = Supervisor()
basic = int(sup.getBasicTimeStep())
root_children = sup.getRoot().getField("children")
cycles = int(os.environ.get("NM_GHOST_REPRO_CYCLES", "60"))
only = {v for v in os.environ.get("NM_GHOST_REPRO_VARIANTS", "").split(",") if v}
report_path = os.environ.get("NM_GHOST_REPRO_REPORT", "ghost_repro.jsonl")
report: TextIO = open(report_path, "a", buffering=1)
ray = sup.getDevice("nm_repro_ray")
ray.enable(basic)

# The dphys worker agent's ghost avatar (nm_dphys_worker.set_ghost), named so
# the second supervisor can find it by DEF.
GHOST = ('DEF NMG_g{slot} Solid {{ name "NM_GHOST_g{slot}" translation {x} {y} {z} '
         'children [ Shape {{ appearance PBRAppearance {{ baseColor 0.9 0.5 0.1 roughness 1 '
         'metalness 0 }} geometry Capsule {{ radius 0.16 height 0.34 }} }} ] '
         'boundingObject Capsule {{ radius 0.16 height 0.34 }} }}')
# A prebuilt replica: a NAO with no controller, as the agent imports one.
REPLICA = ('DEF NMR_r{slot} Nao {{ translation {x} {y} 0.334 name "NM_REPLICA_r{slot}" '
           'controller "<none>" }}')
# Ghost spots: each capsule touches one ball (x 0.8, radius 0.1) from the
# side facing the distance sensor at the origin.
SPOTS = ((0.54, 0.0, 0.27), (0.54, 0.6, 0.27))


def emit(**fields: object) -> None:
    fields["t_sim"] = round(sup.getTime(), 3)
    fields["wall"] = round(time.time(), 3)
    report.write(json.dumps(fields, separators=(",", ":")) + "\n")


def step(n: int = 1) -> None:
    for _ in range(n):
        if sup.step(basic) == -1:
            emit(event="webots_quit")
            sys.exit(0)
        ray.getValue()  # the ray is cast against the ghosts every step


def import_last(text: str) -> Node:
    root_children.importMFNodeFromString(-1, text)
    return root_children.getMFNode(-1)


def ghost(slot: int, spot: int) -> Node:
    x, y, z = SPOTS[spot]
    return import_last(GHOST.format(slot=slot, x=x, y=y, z=z))


def variant_park(k: int) -> None:
    node = sup.getFromDef("NMG_g7")
    if node is None:
        ghost(7, 0)
        step()  # the agent reads a new node only after a step
        node = sup.getFromDef("NMG_g7")
    tf = node.getField("translation")
    step()
    tf.setSFVec3f([SPOTS[0][0], SPOTS[0][1], -100.0])
    step()
    tf.setSFVec3f(list(SPOTS[k % 2]))
    step()


def variant_remove_after_step(k: int) -> None:
    node = ghost(k % 7, k % 2)  # slot 7 is the parked control ghost
    step()
    node.remove()
    step()


def variant_set_then_remove(k: int) -> None:
    node = ghost(k % 7, k % 2)
    step()
    x, y, z = SPOTS[k % 2]
    tf = node.getField("translation")
    tf.setSFVec3f([x, y + 0.01, z])
    tf.setSFVec3f([x, y + 0.02, z])
    node.remove()
    step()


def variant_cross_supervisor(k: int) -> None:
    node = ghost(k % 7, k % 2)
    step(3)  # the setter finds the ghost by DEF and moves it every step
    node.remove()
    step(3)  # ... and keeps setting fields of the handle it holds


def variant_replica_remove(k: int) -> None:
    x, y = -1.0 - 0.8 * (k % 3), -1.0
    node = import_last(REPLICA.format(slot=k % 3, x=x, y=y))
    step(2)
    node.getField("translation").setSFVec3f([x, y + 0.05, 0.334])
    node.getField("rotation").setSFRotation([0.0, 0.0, 1.0, 0.1 * k])
    node.setVelocity([0.0, 0.1, 0.0, 0.0, 0.0, 0.0])
    node.resetPhysics()
    node.remove()
    step(3)


VARIANTS: list[tuple[str, Callable[[int], None]]] = [
    ("park", variant_park),
    ("remove_after_step", variant_remove_after_step),
    ("set_then_remove", variant_set_then_remove),
    ("cross_supervisor", variant_cross_supervisor),
    ("replica_remove", variant_replica_remove),
]


def webots_version() -> str:
    """Webots exports WEBOTS_VERSION to MATLAB controllers only: read the
    release from version.txt next to the controller library."""
    if os.environ.get("WEBOTS_VERSION"):
        return os.environ["WEBOTS_VERSION"]
    import controller

    home = os.path.realpath(controller.__file__)
    for _ in range(5):  # .../lib/controller/python/controller/__init__.py
        home = os.path.dirname(home)
    try:
        with open(os.path.join(home, "resources", "version.txt"), encoding="utf-8") as f:
            return f.readline().strip() or "?"
    except OSError:
        return "?"


def main() -> None:
    version = webots_version()
    emit(event="start", webots=version, cycles=cycles, basic_ms=basic,
         variants=[name for name, _ in VARIANTS if not only or name in only])
    step(5)
    done: dict[str, int] = {}
    for name, run in VARIANTS:
        if only and name not in only:
            continue
        emit(event="variant", variant=name)
        for k in range(cycles):
            run(k)
            emit(event="cycle", variant=name, cycle=k)
        step(10)  # a removal crash shows on the following steps
        done[name] = cycles
        emit(event="variant_done", variant=name, cycles=cycles)
    emit(done=True, webots=version, cycles=done)
    report.close()
    sup.simulationQuit(0)
    step()


main()
