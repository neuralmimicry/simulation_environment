# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Second supervisor of the ghost-removal repro (see nm_ghost_remover).

It looks up the ghosts NMG_g0..NMG_g6 by DEF every step (NMG_g7 is the
remover's parked control ghost, which it leaves alone) and keeps the
translation field of every ghost it has found, then sets each of those fields
every step. A ghost the remover has deleted keeps receiving field sets
through its stale handle, as a second supervisor in a physics worker (the
ecology) may still hold handles of bodies the agent removed. On R2027a a
field request for a node deleted meanwhile returns None (upstream #7080);
those are counted. At the end it appends a summary line to the report.
"""

from __future__ import annotations

import json
import math
import os
from collections import OrderedDict

from controller import Field, Supervisor

sup = Supervisor()
basic = int(sup.getBasicTimeStep())
SLOTS = 7
KEEP = 16  # stale handles kept, oldest dropped first
# node id -> (translation field, position when found)
seen: OrderedDict[int, tuple[Field, list[float]]] = OrderedDict()
step_index = 0
sets = 0
handles = 0
none_fields = 0  # nodes found by DEF whose field was gone (deleted meanwhile)
while sup.step(basic) != -1:
    step_index += 1
    for slot in range(SLOTS):
        node = sup.getFromDef(f"NMG_g{slot}")
        if node is None or node.getId() in seen:
            continue
        field = node.getField("translation")
        if field is None:
            none_fields += 1
            continue
        seen[node.getId()] = (field, list(field.getSFVec3f()))
        handles += 1
        while len(seen) > KEEP:
            seen.popitem(last=False)
    wobble = 0.002 * math.sin(step_index * 0.3)
    for field, (x, y, z) in seen.values():
        field.setSFVec3f([x, y + wobble, z])
        sets += 1
with open(os.environ.get("NM_GHOST_REPRO_REPORT", "ghost_repro.jsonl"), "a", encoding="utf-8") as f:
    f.write(json.dumps({"event": "setter", "steps": step_index, "handles": handles, "sets": sets,
                        "none_fields": none_fields}) + "\n")
