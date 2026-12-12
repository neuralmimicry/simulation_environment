# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Unit tests for soak_summary.py on a synthetic coordinator event stream."""

from __future__ import annotations

import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import soak_summary as ss  # noqa: E402

T0 = 1_800_000_000.0


def soak(hours: float = 23.0, restarts: int = 10, handoffs_each_way: int = 60, kill: bool = True,
         restart_webots: bool = False, pace: float = 1.0) -> tuple[list[dict], list[dict]]:
    """A synthetic soak: three workers (two arm64, one amd64), reports every
    5 s, planned coordinator restarts with a hold, handoffs both ways."""
    ev = [{"ev": "listening", "t": T0}]
    pids = {"w0": 100, "w1": 200, "w2": 300}
    archs = {"w0": "arm64", "w1": "arm64", "w2": "amd64"}

    def hellos(t: float, new_pid: bool = False) -> None:
        for w in pids:
            if new_pid:
                pids[w] += 1
            ev.append({"ev": "hello", "t": t, "worker": w, "arch": archs[w], "webots_pid": pids[w]})

    hellos(T0 + 1)
    end = T0 + hours * 3600
    sim = 0.0
    t = T0 + 5
    while t < end:
        sim += 5000 * pace
        ev.append({"ev": "report", "t": t, "world_t_ms": sim, "world_pace": pace})
        t += 5
    perturb = []
    step = (end - T0) / (restarts + 2)
    for i in range(restarts):
        th = T0 + step * (i + 1)
        ev.append({"ev": "exit_hold", "t": th, "hold_s": 30})
        ev.append({"ev": "listening", "t": th + 3})
        hellos(th + 4, new_pid=restart_webots)
        perturb.append({"t": th, "kind": "coordinator_restart"})
    if kill:
        tk = T0 + step * (restarts + 1)
        ev.append({"ev": "listening", "t": tk + 3})
        ev.append({"ev": "fence", "t": tk + 5, "worker": "w2", "reason": "lease", "method": "kill", "confirmed": True})
        hellos(tk + 40, new_pid=True)
        perturb.append({"t": tk, "kind": "coordinator_kill"})
    for i in range(handoffs_each_way):
        th = T0 + 600 + i * 60
        ev.append({"ev": "migrate_done", "t": th, "name": "AARNN_NETWORK_NAO_0", "src": "w0", "dst": "w2",
                   "wall_ms": 150.0})
        ev.append({"ev": "migrate_done", "t": th + 30, "name": "NM_PLAY_BALL_RED", "src": "w2", "dst": "w1",
                   "wall_ms": 90.0})
    for i in range(3):
        ev.append({"ev": "migrate_done", "t": T0 + 7200 + i * 600, "name": "AARNN_NETWORK_CELEGANS_01",
                   "src": "w1", "dst": "w2", "wall_ms": 900.0})
    perturb.append({"t": T0 + 3 * 3600, "kind": "stall", "worker": "w1", "s": 2.0})
    return ev, perturb


GOOD_VIEW = {"model_robots": {"AARNN_NETWORK_NAO_0": 1}, "ghosts_in_model": 0, "unknown_update_ids": 0}


class SoakSummaryTest(unittest.TestCase):
    def run_cli(self, events, perturb, views=(GOOD_VIEW,), extra=()):
        with tempfile.TemporaryDirectory() as d:
            ep, pp, vd = Path(d) / "events.jsonl", Path(d) / "perturb.jsonl", Path(d) / "views"
            vd.mkdir()
            ep.write_text("".join(json.dumps(e) + "\n" for e in events))
            pp.write_text("".join(json.dumps(p) + "\n" for p in perturb))
            for i, v in enumerate(views):
                (vd / f"{i:03d}.json").write_text(json.dumps(v))
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                rc = ss.main(["--events", str(ep), "--perturbations", str(pp), "--views", str(vd), *extra])
            return rc, json.loads(out.getvalue())

    def test_a_good_soak_passes(self) -> None:
        rc, s = self.run_cli(*soak())
        self.assertEqual(rc, 0, s["criteria"])
        self.assertTrue(s["pass"])
        self.assertEqual(s["handoffs"]["by_arch"], {"amd64->arm64": 60, "arm64->amd64": 63})
        self.assertEqual(s["handoffs"]["by_kind"], {"nao": 60, "prop": 60, "worm": 3})
        planned = [r for r in s["coordinator_restarts"] if r["planned"]]
        self.assertEqual(len(planned), 10)
        self.assertTrue(all(r["pause_s"] is not None and r["pause_s"] <= 10 for r in planned))
        self.assertEqual(len([r for r in s["coordinator_restarts"] if not r["planned"]]), 1)
        self.assertEqual(s["pace"]["median"], 1.0)
        self.assertEqual(s["overruns"][0]["deficit_s_after_10s"], 0.0)

    def test_a_planned_restart_that_restarts_webots_fails(self) -> None:
        rc, s = self.run_cli(*soak(restart_webots=True))
        self.assertEqual(rc, 1)
        self.assertFalse(s["criteria"]["planned_restarts_keep_webots"])

    def test_one_way_handoffs_slow_pace_and_ghosts_fail(self) -> None:
        events, perturb = soak(pace=0.85)
        events = [e for e in events if not (e.get("ev") == "migrate_done" and e["src"] == "w2")]
        ghost = {"model_robots": {"AARNN_NETWORK_NAO_0": 2}, "ghosts_in_model": 0}
        rc, s = self.run_cli(events, perturb, views=(GOOD_VIEW, ghost))
        self.assertEqual(rc, 1)
        c = s["criteria"]
        self.assertFalse(c["handoffs_amd64_to_arm64"])
        self.assertTrue(c["handoffs_arm64_to_amd64"])
        self.assertFalse(c["pace_median"])
        self.assertFalse(c["pace_every_hour"])
        self.assertFalse(c["no_ghosts"])

    def test_short_soak_without_checks_fails_and_bad_input_is_reported(self) -> None:
        rc, s = self.run_cli(*soak(hours=3.0, restarts=2, handoffs_each_way=5), views=())
        self.assertEqual(rc, 1)
        self.assertFalse(s["criteria"]["duration"])
        self.assertFalse(s["criteria"]["no_ghosts"])  # no merged-view check at all
        self.assertFalse(s["criteria"]["planned_restarts_done"])
        with tempfile.TemporaryDirectory() as d:
            bad = Path(d) / "events.jsonl"
            bad.write_text("{not json\n")
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(ss.main(["--events", str(bad)]), 2)

    def test_a_stall_that_never_catches_up_shows_a_deficit(self) -> None:
        events, perturb = soak()
        stall = perturb[-1]["t"]
        # The clock loses 2 s at the stall and keeps the deficit (no catch-up).
        for e in events:
            if e.get("ev") == "report" and e["t"] > stall:
                e["world_t_ms"] -= 2000.0
        rc, s = self.run_cli(events, perturb)
        o = s["overruns"][0]
        self.assertAlmostEqual(o["deficit_s_after_10s"], 2.0, places=3)
        self.assertAlmostEqual(o["deficit_s_after_60s"], 2.0, places=3)


if __name__ == "__main__":
    unittest.main()
