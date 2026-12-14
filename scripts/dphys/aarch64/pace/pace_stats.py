#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""World pace mean +- sd over the coordinator's 5 s reports, after a warm-up, with all workers present."""
import json, statistics, sys
skip = int(sys.argv[1])
for path in sys.argv[2:]:
    ev = [json.loads(l) for l in open(path) if l.strip()]
    reps = [e for e in ev if e["ev"] == "report" and e.get("world_pace")]
    n = max((len(e["workers"]) for e in reps), default=0)
    full = [e for e in reps if len(e["workers"]) == n]
    st = full[skip:]
    p = [e["world_pace"] for e in st]
    per = {}
    for e in st:
        for w, v in e["workers"].items():
            per.setdefault(w, (v.get("host"), []))[1].append(v["pace"])
    print(f"{path}: workers {n} reports {len(reps)} full {len(full)} -> pace {statistics.mean(p):.3f} +- {statistics.stdev(p):.3f} (n={len(p)})"
          if len(p) > 1 else f"{path}: too few reports ({len(p)})")
    for w, (h, ps) in sorted(per.items()):
        print(f"   {w} host={h} pace {statistics.mean(ps):.3f}")
