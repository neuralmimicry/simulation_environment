#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Summarise a distributed-physics soak and check its pass criteria.

Reads the coordinator's events file (appended across restarts), optionally
the merged-view checks (check_merged_view.py JSON reports) and the soak
driver's log of deliberate perturbations, and prints one JSON document:
metrics plus a verdict per criterion (docs/dphys-deployment.md, Soak plan).

    soak_summary.py --events events.jsonl [--views DIR] [--perturbations FILE]
                    [--since T] [--until T] [--min-hours 22] [--min-handoffs 50]

Window: both logs are appended across runs, so only events and
perturbations from --since to --until count (epoch seconds or ISO 8601,
UTC when no zone is given). --since defaults to the last "start" record in
the perturbation log (soak_driver.sh writes one when it starts), else the
first event. Unparseable lines (a line torn by SIGKILL) are skipped and
counted.

Measured:
- pace: world sim seconds per wall second (report events, every 5 s);
  per-hour means; reports right after a perturbation are excluded from the
  pace criterion and kept in the totals; a full hour without a single report
  fails the hourly criterion;
- handoffs: completed and aborted, by architecture pair (arm64 -> amd64 and
  back) and kind, with wall times; a handoff completed by an "already"
  reply (the destination held the body already) moved nothing and is
  counted apart;
- coordinator restarts: planned (an exit_hold event first) and unplanned;
  after a planned restart every worker must come back with the same Webots
  PID (resumed, not restarted), the hold must list no handoff in flight, and
  the world pause is measured from the hold to the first report with a
  moving clock; after an unplanned one (the deliberate kill) every body must
  be hosted again (in one report's owners) within --rehost-s;
- fences, Webots restarts (a worker hello with a new Webots PID) and lost
  bodies: allowed only within --after-s (or the record's own window_s) of
  the deliberate kill or of a logged worker restart of that worker;
  duplicate bodies, unhosted bodies, recoveries that waited
  (recovery_deferred, deferral_end: how many, how they ended, the longest
  wait, and those still waiting at the end of the window), adoption
  timeouts;
- failed imports: an import Webots refused (import_failed, not stale) is
  never expected (a checkpoint of a PROTO the world does not declare
  importable); state files archived as stale at a start are counted;
- ghosts: merged-view checks with a ghost node or a robot shown twice; a
  view file that is empty, not JSON, or holds no model (the check never saw
  the merged scene) is a failed check, not a crash;
- duplicates: duplicate_body events, grouped into episodes per worker and
  body (a gap over 30 s starts a new one), with their durations;
- overruns: for each deliberate stall in the perturbation log, the clock
  deficit 10 s and 60 s later (does the world catch up with wall time?);
  a missing stall record (the driver skipped it) fails stalls_recorded;
- driver errors: every driver_error record of the perturbation log (a
  failed systemctl, podman, curl or kill, or a skipped stall) fails
  driver_clean: the perturbation it stood for never happened.

Perturbation log: JSON lines {"t": epoch_s, "kind": "coordinator_restart" |
"coordinator_kill" | "drain" | "undrain" | "worker_restart" | "stall",
"worker": "w3", "s": 2.0, "window_s": 3600}; "start" marks the driver's
start; "window_s" overrides --after-s for that record. Exit status 0
when every criterion passes, 1 otherwise, 2 on bad input.
"""

from __future__ import annotations

import argparse
import datetime
import json
import math
import statistics
from pathlib import Path

PLANNED_KINDS = {"coordinator_restart", "coordinator_kill", "drain", "undrain", "worker_restart", "stall"}


def load_jsonl(path: str) -> tuple[list[dict], int]:
    """The JSON objects of a JSON-lines file, and how many lines were skipped
    as unparseable (a line torn when its writer was killed)."""
    out, skipped = [], 0
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                skipped += 1
                continue
            if isinstance(row, dict):
                out.append(row)
            else:
                skipped += 1
    return out, skipped


def parse_time(text: str) -> float:
    """Epoch seconds, or an ISO 8601 time (UTC unless it names a zone)."""
    try:
        return float(text)
    except ValueError:
        pass
    try:
        dt = datetime.datetime.fromisoformat(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"not epoch seconds or ISO 8601: {text!r}") from None
    if dt.tzinfo is None:
        dt = dt.replace(tzinfo=datetime.timezone.utc)
    return dt.timestamp()


def pct(values: list[float], q: float) -> float | None:
    if not values:
        return None
    s = sorted(values)
    return s[min(len(s) - 1, max(0, int(round(q * (len(s) - 1)))))]


# The fleet's slots by species, as in coordinator.KINDS: the 14 December soak
# counted its 32 fly handoffs as "robot".
SLOT_KINDS = {"AARNN_SLOT_06": "fly", "AARNN_SLOT_09": "fly", "AARNN_SLOT_07": "fish"}


def body_kind(name: str) -> str:
    for slot, kind in SLOT_KINDS.items():
        if name.startswith(slot):
            return kind
    for key, kind in (("CELEGANS", "worm"), ("NAO", "nao"), ("SHARED_SNN", "nao"), ("HEXAPOD", "hexapod"),
                      ("DROSOPHILA", "fly"), ("ZEBRAFISH", "fish")):
        if key in name:
            return kind
    return "robot" if name.startswith("AARNN_") else "prop"


def load_views(directory: str) -> list[dict]:
    """The merged-view reports of a directory. A file that is empty, not a
    JSON object, or has no model (the check never received the merged
    scene) becomes {"invalid": reason, "file": name}: a failed check. In
    the 14 December soak every hourly file was empty (the command failed
    before the checker ran) and the summary stopped on the first one."""
    out = []
    for p in sorted(Path(directory).glob("*.json")):
        try:
            text = p.read_text(encoding="utf-8", errors="replace")
        except OSError as e:
            out.append({"invalid": f"unreadable: {e}", "file": p.name})
            continue
        if not text.strip():
            out.append({"invalid": "empty", "file": p.name})
            continue
        try:
            doc = json.loads(text)
        except json.JSONDecodeError as e:
            out.append({"invalid": f"not JSON: {e.msg}", "file": p.name})
            continue
        if not isinstance(doc, dict):
            out.append({"invalid": "not a JSON object", "file": p.name})
        elif "model_robots" not in doc:
            out.append({**doc, "invalid": "no model", "file": p.name})
        else:
            out.append({**doc, "file": p.name})
    return out


def duplicate_episodes(dups: list[dict], gap_s: float = 30.0) -> list[dict]:
    """duplicate_body events grouped per (worker, body): a gap of more than
    gap_s starts a new episode."""
    open_: dict[tuple[str, str], dict] = {}
    done: list[dict] = []
    for e in dups:
        owners = e.get("owners") or {}
        for name in e.get("names") or []:
            key = (str(e.get("worker")), str(name))
            ep = open_.get(key)
            if ep is not None and e["t"] - ep["end"] > gap_s:
                done.append(ep)
                ep = None
            if ep is None:
                ep = open_[key] = {"worker": key[0], "name": key[1], "owner": owners.get(name),
                                   "start": e["t"], "end": e["t"], "events": 0}
            ep["end"] = e["t"]
            ep["events"] += 1
    done.extend(open_.values())
    for ep in done:
        ep["duration_s"] = round(ep["end"] - ep["start"], 1)
    return sorted(done, key=lambda x: x["start"])


def summarise(events: list[dict], views: list[dict], perturbations: list[dict], *,
              settle_s: float = 60.0, since: float | None = None, until: float | None = None,
              after_s: float = 600.0) -> dict:
    """Metrics of the soak between since and until (see the module doc)."""
    every = sorted((e for e in events if isinstance(e.get("t"), (int, float))), key=lambda e: e["t"])
    if since is None:
        starts_logged = [p["t"] for p in perturbations if p.get("kind") == "start"
                         and isinstance(p.get("t"), (int, float)) and (until is None or p["t"] <= until)]
        since = max(starts_logged) if starts_logged else None
    lo = -math.inf if since is None else since
    hi = math.inf if until is None else until
    events = [e for e in every if lo <= e["t"] <= hi]
    perturbations = [p for p in perturbations if isinstance(p.get("t"), (int, float)) and lo <= p["t"] <= hi]
    if not events:
        raise ValueError("no events in the window")
    t0, t1 = (events[0]["t"] if since is None else since), events[-1]["t"]
    marks = sorted(p["t"] for p in perturbations if p.get("kind") in PLANNED_KINDS)
    def window(p: dict) -> float:
        w = p.get("window_s")
        return float(w) if isinstance(w, (int, float)) and w > 0 else after_s

    kills = sorted((p["t"], window(p)) for p in perturbations if p.get("kind") == "coordinator_kill")
    worker_restarts = [(p["t"], p.get("worker") or None, window(p)) for p in perturbations
                       if p.get("kind") == "worker_restart"]

    def near_mark(t: float) -> bool:
        return any(0.0 <= t - m <= settle_s for m in marks)

    def expected(t: float, worker: str | None) -> bool:
        """Within the window (after_s, or the record's window_s) of the
        deliberate kill, or of a logged restart of this worker (of any
        worker, if the record names none)."""
        return (any(0.0 <= t - k <= span for k, span in kills)
                or any(0.0 <= t - r <= span and (w is None or w == worker)
                       for r, w, span in worker_restarts))

    # Coordinator starts and holds over the whole file, so a restart's hold
    # is found even when the previous start lies before the window.
    all_starts = [e["t"] for e in every if e.get("ev") == "listening"]
    all_holds = [e for e in every if e.get("ev") == "exit_hold"]

    arch: dict[str, str] = {}
    pids: dict[str, int] = {}
    bodies: set[str] = set()
    reports = []
    handoffs, aborts, fences, dups, unhosted, adopt_timeouts, lost = [], [], [], [], [], [], []
    failed_imports, stale_states = [], []
    deferrals, deferral_ends, settled = [], [], []
    already = 0
    webots_restarts = []
    starts = []
    for e in every:  # identities from before the window too
        if e["t"] > hi:
            break
        if e.get("ev") == "hello" and e["t"] < lo:
            if e.get("arch"):
                arch[e.get("worker")] = e["arch"]
            if e.get("webots_pid"):
                pids[e.get("worker")] = e["webots_pid"]
        elif e.get("ev") == "listening" and e["t"] < lo:
            bodies = set(e.get("initial_owner") or {}) or bodies
    for e in events:
        ev = e.get("ev")
        if ev in SETTLES or (ev == "resume_claim" and e.get("claimed")):
            settled.append(e)
        if ev == "listening":
            bodies = set(e.get("initial_owner") or {}) or bodies
            if e is not events[0]:
                starts.append(e["t"])
        elif ev == "hello":
            w = e.get("worker")
            if e.get("arch"):
                arch[w] = e["arch"]
            pid = e.get("webots_pid")
            if pid and w in pids and pids[w] != pid:
                webots_restarts.append({"t": e["t"], "worker": w, "old": pids[w], "new": pid,
                                        "expected": expected(e["t"], w)})
            if pid:
                pids[w] = pid
        elif ev == "report":
            reports.append(e)
        elif ev == "migrate_done" and e.get("handoff") == "already":
            already += 1
        elif ev == "migrate_done":
            handoffs.append({**e, "src_arch": arch.get(e.get("src"), "?"), "dst_arch": arch.get(e.get("dst"), "?")})
        elif ev == "migrate_abort":
            aborts.append(e)
        elif ev == "fence":
            fences.append({**e, "expected": expected(e["t"], e.get("worker"))})
        elif ev == "duplicate_body":
            dups.append(e)
        elif ev == "unhosted":
            unhosted.append(e)
        elif ev == "recovery_deferred":
            deferrals.append(e)
        elif ev == "deferral_end":
            deferral_ends.append(e)
        elif ev == "adopt_timeout":
            adopt_timeouts.append(e)
        elif ev == "import_failed" and not e.get("stale"):
            failed_imports.append(e)
        elif ev in ("state_stale", "state_version_mismatch"):
            stale_states.append(e)
        elif ev == "body_lost":
            lost.append({**e, "expected": expected(e["t"], None)})

    paced = [r for r in reports if r.get("world_pace") is not None]
    paces = [r["world_pace"] for r in paced]
    steady = [r["world_pace"] for r in paced if not near_mark(r["t"])]
    # Every full hour of the window, including those without a report.
    hours: dict[int, list[float]] = {h: [] for h in range(int((t1 - t0) // 3600))}
    for r in paced:
        h = int((r["t"] - t0) // 3600)
        if h in hours:
            hours[h].append(r["world_pace"])
    hourly = {h: (round(statistics.fmean(v), 4) if v else None) for h, v in sorted(hours.items())}

    pairs: dict[str, int] = {}
    kinds: dict[str, int] = {}
    for h in handoffs:
        key = f"{h['src_arch']}->{h['dst_arch']}"
        pairs[key] = pairs.get(key, 0) + 1
        k = body_kind(h.get("name", ""))
        kinds[k] = kinds.get(k, 0) + 1
    walls = [h["wall_ms"] for h in handoffs if isinstance(h.get("wall_ms"), (int, float))]

    def hosted(r: dict) -> bool:
        owned = set()
        for w in (r.get("workers") or {}).values():
            owned.update(w.get("owns") or [])
        return bool(bodies) and bodies <= owned

    # Coordinator restarts: every start in the window after its first event.
    # Planned when an exit_hold came after the previous start; the pause runs
    # from the hold to the first report whose clock moved.
    restarts = []
    for s in starts:
        prev = max((x for x in all_starts if x < s), default=-math.inf)
        hold = next((h for h in all_holds if prev <= h["t"] <= s), None)
        after = [r for r in paced if r["t"] > s and r["world_pace"] > 0]
        resumed_pids = [x for x in webots_restarts if s <= x["t"] <= s + 300]
        point = {
            "t": s, "planned": hold is not None,
            "pause_s": round(after[0]["t"] - (hold["t"] if hold is not None else s), 1) if after else None,
            "webots_restarted": sorted({x["worker"] for x in resumed_pids}),
            "inflight": list(hold.get("inflight") or []) if hold is not None else [],
        }
        if hold is None:
            back = next((r for r in reports if r["t"] > s and hosted(r)), None)
            point["rehosted_s"] = round(back["t"] - s, 1) if back is not None else None
        restarts.append(point)

    invalid_views = [v for v in views if v.get("invalid")]
    ghost_views = [v for v in views if v.get("ghosts_in_model", 0) > 0
                   or any(n > 1 for n in (v.get("model_robots") or {}).values())]
    unknown_ids = sum(v.get("unknown_update_ids", 0) for v in views)
    driver_errors = [{k: p.get(k) for k in ("t", "rc", "what")} for p in perturbations
                     if p.get("kind") == "driver_error"]
    stalls = [p for p in perturbations if p.get("kind") == "stall"]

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
        "window": {"since": since, "until": until, "first_event": events[0]["t"], "last_event": t1},
        "duration_h": round((t1 - t0) / 3600.0, 2),
        "workers": dict(sorted(arch.items())),
        "bodies": len(bodies),
        "pace": {
            "reports": len(paces),
            "median": pct(paces, 0.5), "p05": pct(paces, 0.05),
            "steady_reports": len(steady),
            "steady_share_ge_0_9": round(sum(p >= 0.9 for p in steady) / len(steady), 4) if steady else None,
            "hourly_mean": hourly,
        },
        "handoffs": {
            "done": len(handoffs), "aborted": len(aborts), "already_there": already,
            "by_arch": dict(sorted(pairs.items())),
            "by_kind": dict(sorted(kinds.items())),
            "wall_ms_median": pct(walls, 0.5), "wall_ms_p95": pct(walls, 0.95),
            "abort_reasons": sorted({str(a.get("why")) for a in aborts}),
        },
        "coordinator_restarts": restarts,
        "fences": [{k: f.get(k) for k in ("t", "worker", "reason", "method", "confirmed", "expected")}
                   for f in fences],
        "webots_restarts": webots_restarts,
        "bodies_lost": [{k: x.get(k) for k in ("t", "name", "why", "expected")} for x in lost],
        "failed_imports": [{k: x.get(k) for k in ("t", "name", "worker", "source", "err")}
                           for x in failed_imports],
        "stale_states": [{k: x.get(k) for k in ("t", "ev", "archived", "saved_world", "world")}
                         for x in stale_states],
        "duplicate_bodies": len(dups),
        "duplicate_episodes": duplicate_episodes(dups),
        "unhosted_events": len(unhosted),
        "recoveries_deferred": deferral_summary(deferrals, deferral_ends, settled),
        "adopt_timeouts": len(adopt_timeouts),
        "views": {"checks": len(views), "with_ghosts": len(ghost_views), "unknown_update_ids": unknown_ids,
                  "invalid": len(invalid_views),
                  "invalid_files": [{"file": v.get("file"), "why": v.get("invalid")} for v in invalid_views]},
        "stalls": len(stalls),
        "overruns": overruns,
        "driver_errors": driver_errors,
    }


# Events after which a deferred body is no longer waiting, for logs without
# deferral_end (coordinators before it, or one that crashed): an import sent
# or landed, the body found, its checkpoint dropped, or it given up.
SETTLES = frozenset({"adopted", "body_found", "migrate_done", "checkpoint_dropped", "default_restore",
                     "import_retry", "recover", "adopt_unhosted", "restore", "body_unrecoverable"})


def deferral_summary(deferrals: list[dict], ends: list[dict], settled: list[dict] | None = None) -> dict:
    """Recoveries that waited (recovery_deferred) and how they ended
    (deferral_end): an import sent, dropped, given up, found meanwhile. A
    body deferred with nothing after it that ends the wait (deferral_end, or
    one of SETTLES for that body, or a resumed worker claiming it) is still
    waiting at the window's end."""
    outcomes: dict[str, int] = {}
    for e in ends:
        o = str(e.get("outcome"))
        outcomes[o] = outcomes.get(o, 0) + 1
    last: dict[str, float] = {}
    for e in deferrals:
        if e.get("why") != "stopping":  # kept for the next coordinator, not retried
            last[e.get("name")] = max(last.get(e.get("name"), 0.0), e["t"])
    for e in list(ends) + list(settled or []):
        names = e.get("claimed") if e.get("ev") == "resume_claim" else [e.get("name")]
        for name in names or []:
            if name in last and e["t"] >= last[name]:
                del last[name]
    waits = [float(e.get("waited_s") or 0.0) for e in ends]
    return {"events": len(deferrals), "ended": len(ends), "outcomes": dict(sorted(outcomes.items())),
            "max_wait_s": max(waits) if waits else None, "still_waiting": sorted(last)}


def verdicts(s: dict, *, min_hours: float, min_handoffs: int, min_planned_restarts: int,
             expected_kills: int, max_pause_s: float, rehost_s: float = 600.0,
             expected_stalls: int = 0) -> dict:
    planned = [r for r in s["coordinator_restarts"] if r["planned"]]
    unplanned = [r for r in s["coordinator_restarts"] if not r["planned"]]
    pace = s["pace"]
    hourly = list(pace["hourly_mean"].values())
    by_arch = s["handoffs"]["by_arch"]
    done = s["handoffs"]["done"]
    return {
        "duration": s["duration_h"] >= min_hours,
        "pace_median": (pace["median"] or 0) >= 0.98,
        "pace_steady": (pace["steady_share_ge_0_9"] or 0) >= 0.95,
        "pace_every_hour": bool(hourly) and all(h is not None and h >= 0.9 for h in hourly),
        "handoffs_arm64_to_amd64": by_arch.get("arm64->amd64", 0) >= min_handoffs,
        "handoffs_amd64_to_arm64": by_arch.get("amd64->arm64", 0) >= min_handoffs,
        "handoffs_worm": s["handoffs"]["by_kind"].get("worm", 0) >= 3,
        "handoff_aborts": s["handoffs"]["aborted"] <= max(1, done // 50),
        "handoff_p95": (s["handoffs"]["wall_ms_p95"] or 0) <= 2000,
        "no_duplicates": s["duplicate_bodies"] == 0,
        "no_ghosts": (s["views"]["checks"] > 0 and s["views"]["with_ghosts"] == 0
                      and not s["views"].get("invalid")),
        "planned_restarts_done": len(planned) >= min_planned_restarts,
        "planned_restarts_keep_webots": all(not r["webots_restarted"] for r in planned),
        "planned_restarts_nothing_in_flight": all(not r["inflight"] for r in planned),
        "planned_restart_pause": all(r["pause_s"] is not None and r["pause_s"] <= max_pause_s for r in planned),
        "unplanned_restarts_are_the_kills": len(unplanned) == expected_kills,
        # No unplanned restart when a kill was due is a fail, not a pass:
        # the 14 December soak's kill never ran (driver_error).
        "bodies_hosted_after_kill": ((bool(unplanned) or expected_kills == 0)
                                     and all(r.get("rehosted_s") is not None and r["rehosted_s"] <= rehost_s
                                             for r in unplanned)),
        "fences_only_after_kill": all(f["expected"] for f in s["fences"]),
        "webots_restarts_only_when_planned": all(x["expected"] for x in s["webots_restarts"]),
        "no_lost_bodies": all(x["expected"] for x in s["bodies_lost"]),
        "no_failed_imports": not s.get("failed_imports"),
        "no_adopt_timeouts": s["adopt_timeouts"] == 0,
        "stalls_recorded": s.get("stalls", 0) >= expected_stalls,
        "driver_clean": not s.get("driver_errors"),
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    ap.add_argument("--events", required=True, help="the coordinator's events.jsonl")
    ap.add_argument("--views", help="directory of check_merged_view.py JSON reports")
    ap.add_argument("--perturbations", help="the soak driver's JSON-lines log")
    ap.add_argument("--since", type=parse_time, help="window start (default: the driver's last start)")
    ap.add_argument("--until", type=parse_time, help="window end (default: the last event)")
    ap.add_argument("--min-hours", type=float, default=22.0)
    ap.add_argument("--min-handoffs", type=int, default=50, help="per direction between architectures")
    ap.add_argument("--min-planned-restarts", type=int, default=10)
    ap.add_argument("--expected-kills", type=int, default=1, help="deliberate coordinator kills")
    ap.add_argument("--expected-stalls", type=int, default=2,
                    help="deliberate Webots stalls the driver must have logged (h 6:40 and h 18:40)")
    ap.add_argument("--max-pause-s", type=float, default=30.0)
    ap.add_argument("--rehost-s", type=float, default=600.0,
                    help="every body hosted again within this after an unplanned restart")
    ap.add_argument("--after-s", type=float, default=600.0,
                    help="fences, Webots restarts and lost bodies are expected this long after the "
                         "deliberate kill or a logged worker restart (a record's window_s overrides it)")
    args = ap.parse_args(argv)
    try:
        events, skipped_events = load_jsonl(args.events)
        perturbations, skipped_perturbations = (load_jsonl(args.perturbations) if args.perturbations
                                                else ([], 0))
        views = load_views(args.views) if args.views else []
        s = summarise(events, views, perturbations, since=args.since, until=args.until,
                      after_s=args.after_s)
    except (OSError, ValueError) as e:
        print(json.dumps({"error": str(e)}))
        return 2
    s["skipped_lines"] = {"events": skipped_events, "perturbations": skipped_perturbations}
    s["criteria"] = verdicts(s, min_hours=args.min_hours, min_handoffs=args.min_handoffs,
                             min_planned_restarts=args.min_planned_restarts,
                             expected_kills=args.expected_kills, max_pause_s=args.max_pause_s,
                             rehost_s=args.rehost_s, expected_stalls=args.expected_stalls)
    s["pass"] = all(s["criteria"].values())
    print(json.dumps(s, indent=1))
    return 0 if s["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
