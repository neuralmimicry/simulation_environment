#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Summarise a distributed-physics soak and check its pass criteria.

Reads the coordinator's events file (appended across restarts), optionally
the merged-view checks (check_merged_view.py JSON reports) and the soak
driver's log of deliberate perturbations, and prints one JSON document:
metrics plus a verdict per criterion (docs/dphys-deployment.md, Soak plan).

    soak_summary.py --events events.jsonl [--views DIR] [--perturbations FILE]
                    [--min-hours 22] [--min-handoffs 50]

Measured:
- pace: world sim seconds per wall second (report events, every 5 s);
  per-hour means; reports right after a perturbation are excluded from the
  pace criterion and kept in the totals;
- handoffs: completed and aborted, by architecture pair (arm64 -> amd64 and
  back) and kind, with wall times;
- coordinator restarts: planned (an exit_hold event first) and unplanned;
  after a planned restart every worker must come back with the same Webots
  PID (resumed, not restarted), and the world pause is measured from the
  hold to the first report with a moving clock;
- fences, duplicate bodies, unhosted bodies, adoption timeouts, Webots
  restarts (a worker hello with a new Webots PID);
- ghosts: merged-view checks with a ghost node or a robot shown twice;
- overruns: for each deliberate stall in the perturbation log, the clock
  deficit 10 s and 60 s later (does the world catch up with wall time?).

Perturbation log: JSON lines {"t": epoch_s, "kind": "coordinator_restart" |
"coordinator_kill" | "drain" | "undrain" | "worker_restart" | "stall",
"worker": "w3", "s": 2.0}. Exit status 0 when every criterion passes, 1
otherwise, 2 on bad input.
"""

from __future__ import annotations

import argparse
import json
import statistics
from pathlib import Path

PLANNED_KINDS = {"coordinator_restart", "coordinator_kill", "drain", "undrain", "worker_restart", "stall"}


def load_jsonl(path: str) -> list[dict]:
    out = []
    with open(path, encoding="utf-8") as f:
        for n, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError as e:
                raise ValueError(f"{path}:{n}: {e}") from None
    return out


def pct(values: list[float], q: float) -> float | None:
    if not values:
        return None
    s = sorted(values)
    return s[min(len(s) - 1, max(0, int(round(q * (len(s) - 1)))))]


def body_kind(name: str) -> str:
    for key, kind in (("CELEGANS", "worm"), ("NAO", "nao"), ("SHARED_SNN", "nao"), ("HEXAPOD", "hexapod"),
                      ("DROSOPHILA", "fly"), ("ZEBRAFISH", "fish")):
        if key in name:
            return kind
    return "robot" if name.startswith("AARNN_") else "prop"


def summarise(events: list[dict], views: list[dict], perturbations: list[dict], *,
              settle_s: float = 60.0) -> dict:
    events = sorted((e for e in events if "t" in e), key=lambda e: e["t"])
    if not events:
        raise ValueError("no events")
    t0, t1 = events[0]["t"], events[-1]["t"]
    marks = sorted(p["t"] for p in perturbations if p.get("kind") in PLANNED_KINDS)

    def near_mark(t: float) -> bool:
        return any(0.0 <= t - m <= settle_s for m in marks)

    arch: dict[str, str] = {}
    pids: dict[str, int] = {}
    reports = []
    handoffs, aborts, fences, dups, unhosted, adopt_timeouts = [], [], [], [], [], []
    webots_restarts = []
    starts, holds = [], []
    for e in events:
        ev = e.get("ev")
        if ev == "listening":
            starts.append(e["t"])
        elif ev == "exit_hold":
            holds.append(e["t"])
        elif ev == "hello":
            w = e.get("worker")
            if e.get("arch"):
                arch[w] = e["arch"]
            pid = e.get("webots_pid")
            if pid and w in pids and pids[w] != pid:
                webots_restarts.append({"t": e["t"], "worker": w, "old": pids[w], "new": pid})
            if pid:
                pids[w] = pid
        elif ev == "report":
            reports.append(e)
        elif ev == "migrate_done":
            handoffs.append({**e, "src_arch": arch.get(e.get("src"), "?"), "dst_arch": arch.get(e.get("dst"), "?")})
        elif ev == "migrate_abort":
            aborts.append(e)
        elif ev == "fence":
            fences.append(e)
        elif ev == "duplicate_body":
            dups.append(e)
        elif ev == "unhosted":
            unhosted.append(e)
        elif ev == "adopt_timeout":
            adopt_timeouts.append(e)

    paced = [r for r in reports if r.get("world_pace") is not None]
    paces = [r["world_pace"] for r in paced]
    steady = [r["world_pace"] for r in paced if not near_mark(r["t"])]
    hours: dict[int, list[float]] = {}
    for r in paced:
        hours.setdefault(int((r["t"] - t0) // 3600), []).append(r["world_pace"])
    hourly = {h: round(statistics.fmean(v), 4) for h, v in sorted(hours.items())}

    pairs: dict[str, int] = {}
    kinds: dict[str, int] = {}
    for h in handoffs:
        key = f"{h['src_arch']}->{h['dst_arch']}"
        pairs[key] = pairs.get(key, 0) + 1
        k = body_kind(h.get("name", ""))
        kinds[k] = kinds.get(k, 0) + 1
    walls = [h["wall_ms"] for h in handoffs if isinstance(h.get("wall_ms"), (int, float))]

    # Coordinator restarts: every start after the first. Planned when an
    # exit_hold came after the previous start; the pause runs from the hold
    # to the first report whose clock moved.
    restarts = []
    for i, s in enumerate(starts[1:], 1):
        prev = starts[i - 1]
        hold = next((h for h in holds if prev <= h <= s), None)
        after = [r for r in paced if r["t"] > s and r["world_pace"] > 0]
        resumed_pids = [x for x in webots_restarts if s <= x["t"] <= s + 300]
        restarts.append({
            "t": s, "planned": hold is not None,
            "pause_s": round(after[0]["t"] - (hold if hold is not None else s), 1) if after else None,
            "webots_restarted": sorted({x["worker"] for x in resumed_pids}),
        })

    ghost_views = [v for v in views if v.get("ghosts_in_model", 0) > 0
                   or any(n > 1 for n in (v.get("model_robots") or {}).values())]
    unknown_ids = sum(v.get("unknown_update_ids", 0) for v in views)

    overruns = []
    by_t = [(r["t"], r["world_t_ms"]) for r in reports if r.get("world_t_ms") is not None]
    for p in perturbations:
        if p.get("kind") != "stall":
            continue
        before = [x for x in by_t if x[0] <= p["t"]]
        if not before:
            continue
        tb, simb = before[-1]
        point = {"t": p["t"], "worker": p.get("worker"), "stall_s": p.get("s")}
        for lag in (10.0, 60.0):
            later = [x for x in by_t if x[0] >= p["t"] + lag]
            if later:
                ta, sima = later[0]
                point[f"deficit_s_after_{int(lag)}s"] = round((ta - tb) - (sima - simb) / 1000.0, 3)
        overruns.append(point)

    return {
        "duration_h": round((t1 - t0) / 3600.0, 2),
        "workers": dict(sorted(arch.items())),
        "pace": {
            "reports": len(paces),
            "median": pct(paces, 0.5), "p05": pct(paces, 0.05),
            "steady_reports": len(steady),
            "steady_share_ge_0_9": round(sum(p >= 0.9 for p in steady) / len(steady), 4) if steady else None,
            "hourly_mean": hourly,
        },
        "handoffs": {
            "done": len(handoffs), "aborted": len(aborts), "by_arch": dict(sorted(pairs.items())),
            "by_kind": dict(sorted(kinds.items())),
            "wall_ms_median": pct(walls, 0.5), "wall_ms_p95": pct(walls, 0.95),
        },
        "coordinator_restarts": restarts,
        "fences": [{k: f.get(k) for k in ("t", "worker", "reason", "method", "confirmed")} for f in fences],
        "webots_restarts": webots_restarts,
        "duplicate_bodies": len(dups),
        "unhosted_events": len(unhosted),
        "adopt_timeouts": len(adopt_timeouts),
        "views": {"checks": len(views), "with_ghosts": len(ghost_views), "unknown_update_ids": unknown_ids},
        "overruns": overruns,
    }


def verdicts(s: dict, *, min_hours: float, min_handoffs: int, min_planned_restarts: int,
             expected_kills: int, max_pause_s: float) -> dict:
    planned = [r for r in s["coordinator_restarts"] if r["planned"]]
    unplanned = [r for r in s["coordinator_restarts"] if not r["planned"]]
    pace = s["pace"]
    hourly = list(pace["hourly_mean"].values())[:-1]  # the last hour is partial
    by_arch = s["handoffs"]["by_arch"]
    done = s["handoffs"]["done"]
    return {
        "duration": s["duration_h"] >= min_hours,
        "pace_median": (pace["median"] or 0) >= 0.98,
        "pace_steady": (pace["steady_share_ge_0_9"] or 0) >= 0.95,
        "pace_every_hour": bool(hourly) and min(hourly) >= 0.9,
        "handoffs_arm64_to_amd64": by_arch.get("arm64->amd64", 0) >= min_handoffs,
        "handoffs_amd64_to_arm64": by_arch.get("amd64->arm64", 0) >= min_handoffs,
        "handoffs_worm": s["handoffs"]["by_kind"].get("worm", 0) >= 3,
        "handoff_aborts": s["handoffs"]["aborted"] <= max(1, done // 50),
        "handoff_p95": (s["handoffs"]["wall_ms_p95"] or 0) <= 2000,
        "no_duplicates": s["duplicate_bodies"] == 0,
        "no_ghosts": s["views"]["checks"] > 0 and s["views"]["with_ghosts"] == 0,
        "planned_restarts_done": len(planned) >= min_planned_restarts,
        "planned_restarts_keep_webots": all(not r["webots_restarted"] for r in planned),
        "planned_restart_pause": all(r["pause_s"] is not None and r["pause_s"] <= max_pause_s for r in planned),
        "unplanned_restarts_are_the_kills": len(unplanned) == expected_kills,
        "no_adopt_timeouts": s["adopt_timeouts"] == 0,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    ap.add_argument("--events", required=True, help="the coordinator's events.jsonl")
    ap.add_argument("--views", help="directory of check_merged_view.py JSON reports")
    ap.add_argument("--perturbations", help="the soak driver's JSON-lines log")
    ap.add_argument("--min-hours", type=float, default=22.0)
    ap.add_argument("--min-handoffs", type=int, default=50, help="per direction between architectures")
    ap.add_argument("--min-planned-restarts", type=int, default=10)
    ap.add_argument("--expected-kills", type=int, default=1, help="deliberate coordinator kills")
    ap.add_argument("--max-pause-s", type=float, default=30.0)
    args = ap.parse_args(argv)
    try:
        events = load_jsonl(args.events)
        perturbations = load_jsonl(args.perturbations) if args.perturbations else []
        views = []
        if args.views:
            for p in sorted(Path(args.views).glob("*.json")):
                views.append(json.loads(p.read_text(encoding="utf-8")))
        s = summarise(events, views, perturbations)
    except (OSError, ValueError) as e:
        print(json.dumps({"error": str(e)}))
        return 2
    s["criteria"] = verdicts(s, min_hours=args.min_hours, min_handoffs=args.min_handoffs,
                             min_planned_restarts=args.min_planned_restarts,
                             expected_kills=args.expected_kills, max_pause_s=args.max_pause_s)
    s["pass"] = all(s["criteria"].values())
    print(json.dumps(s, indent=1))
    return 0 if s["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
