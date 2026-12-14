#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Summarise a trial's coordinator events: steady pace, handoffs, contacts."""
import json
import sys


def main(path, skip=3):
    ev = [json.loads(line) for line in open(path)]
    reps = [e for e in ev if e["ev"] == "report" and e.get("world_pace")]
    nworkers = max((len(e["workers"]) for e in reps), default=0)
    steady = [e for e in reps if len(e["workers"]) == nworkers][skip:]
    out = {"reports": len(steady), "workers": nworkers}
    if steady:
        out["world_pace"] = round(sum(e["world_pace"] for e in steady) / len(steady), 3)
        per = {}
        for e in steady:
            for w, v in e["workers"].items():
                per.setdefault(w, {"pace": [], "host": v["host"], "owns": v["owns"]})["pace"].append(v["pace"])
        out["per_worker"] = {w: {"pace": round(sum(d["pace"]) / len(d["pace"]), 3), "host": d["host"],
                                 "robots": [o for o in d["owns"] if o.startswith("AARNN_")]}
                             for w, d in sorted(per.items())}
    out["handoffs"] = [{k: e.get(k) for k in ("name", "src", "dst", "T_ms", "wall_ms", "export_ms", "import_ms",
                                              "pos_export", "pos_adopt")}
                       for e in ev if e["ev"] == "migrate_done"]
    out["groups"] = sorted({tuple(e["members"]) for e in ev if e["ev"] == "group"})
    contacts = [e for e in ev if e["ev"] == "contact"]
    if contacts:
        out["contacts"] = {"reports": len(contacts), "first": contacts[0], "last": contacts[-1]}
    out["failures"] = [e for e in ev if e["ev"] in ("worker_dead", "recover", "migrate_abort", "export_error")]
    print(json.dumps(out, indent=1))


main(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 3)
