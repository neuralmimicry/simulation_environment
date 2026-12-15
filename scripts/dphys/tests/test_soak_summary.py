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
BODIES = {"AARNN_NETWORK_NAO_0": "w0", "NM_PLAY_BALL_RED": "w2"}
OWNS = {"w0": {"owns": ["AARNN_NETWORK_NAO_0"]}, "w1": {"owns": []}, "w2": {"owns": ["NM_PLAY_BALL_RED"]}}


def soak(hours: float = 23.0, restarts: int = 10, handoffs_each_way: int = 60, kill: bool = True,
         restart_webots: bool = False, pace: float = 1.0, rehost: bool = True) -> tuple[list[dict], list[dict]]:
    """A synthetic soak: three workers (two arm64, one amd64), reports every
    5 s, planned coordinator restarts with a hold, handoffs both ways."""
    ev = [{"ev": "listening", "t": T0, "initial_owner": BODIES}]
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
    step = (end - T0) / (restarts + 2)
    tk = T0 + step * (restarts + 1)
    while t < end:
        sim += 5000 * pace
        # After the kill the bodies are back (restored) within a minute.
        back = not kill or rehost and not tk < t < tk + 60 or not rehost and t < tk
        ev.append({"ev": "report", "t": t, "world_t_ms": sim, "world_pace": pace,
                   "workers": OWNS if back else {"w1": {"owns": []}}})
        t += 5
    perturb = []
    for i in range(restarts):
        th = T0 + step * (i + 1)
        ev.append({"ev": "exit_hold", "t": th, "hold_s": 30, "inflight": []})
        ev.append({"ev": "listening", "t": th + 3, "initial_owner": BODIES})
        hellos(th + 4, new_pid=restart_webots)
        perturb.append({"t": th, "kind": "coordinator_restart"})
    if kill:
        ev.append({"ev": "listening", "t": tk + 3, "initial_owner": BODIES})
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
    perturb.append({"t": T0 + 15 * 3600, "kind": "stall", "worker": "w1", "s": 2.0})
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
                (vd / f"{i:03d}.json").write_text(v if isinstance(v, str) else json.dumps(v))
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

    def run_raw(self, events_text: str, perturb: list[dict], extra=()):
        with tempfile.TemporaryDirectory() as d:
            ep, pp, vd = Path(d) / "events.jsonl", Path(d) / "perturb.jsonl", Path(d) / "views"
            vd.mkdir()
            ep.write_text(events_text)
            pp.write_text("".join(json.dumps(p) + "\n" for p in perturb))
            (vd / "000.json").write_text(json.dumps(GOOD_VIEW))
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                rc = ss.main(["--events", str(ep), "--perturbations", str(pp), "--views", str(vd), *extra])
            return rc, json.loads(out.getvalue())

    def test_a_line_torn_by_sigkill_is_skipped_and_counted(self) -> None:
        events, perturb = soak()
        text = "".join(json.dumps(e) + "\n" for e in sorted(events, key=lambda e: e["t"]))
        rc, s = self.run_raw(text + '{"ev":"report","t":18', perturb)
        self.assertEqual(rc, 0, s.get("criteria"))
        self.assertEqual(s["skipped_lines"]["events"], 1)

    def test_old_runs_before_the_drivers_start_do_not_count(self) -> None:
        events, perturb = soak()
        old = []
        for i in range(30):  # a broken earlier run in the same append-only files
            old.append({"ev": "duplicate_body", "t": T0 - 90_000 + i, "worker": "w0", "names": ["X"]})
            old.append({"ev": "migrate_done", "t": T0 - 80_000 + i, "name": "AARNN_NETWORK_NAO_0",
                        "src": "w0", "dst": "w2", "wall_ms": 99_000.0})
        old_perturb = [{"t": T0 - 100_000, "kind": "start"}, {"t": T0 - 50_000, "kind": "coordinator_kill"}]
        rc, s = self.run_cli(old + events, old_perturb + [{"t": T0, "kind": "start"}] + perturb)
        self.assertEqual(rc, 0, s["criteria"])
        self.assertEqual(s["duplicate_bodies"], 0)
        self.assertEqual(s["window"]["since"], T0)
        # The same files, the old run picked explicitly, fail.
        rc, s = self.run_cli(old + events, old_perturb + perturb,
                             extra=("--since", str(T0 - 100_000), "--until", "2027-01-15T08:00:00"))
        self.assertEqual(rc, 1)
        self.assertFalse(s["criteria"]["no_duplicates"])

    def test_an_hour_without_reports_fails(self) -> None:
        events, perturb = soak()
        gap = (T0 + 5 * 3600, T0 + 6 * 3600 + 60)
        events = [e for e in events if not (e.get("ev") == "report" and gap[0] <= e["t"] <= gap[1])]
        rc, s = self.run_cli(events, perturb)
        self.assertEqual(rc, 1)
        self.assertIsNone(s["pace"]["hourly_mean"]["5"])
        self.assertFalse(s["criteria"]["pace_every_hour"])

    def test_fences_and_webots_restarts_outside_planned_ones_fail(self) -> None:
        events, perturb = soak()
        t = T0 + 20 * 3600  # after the last planned restart, an hour before the kill
        events += [{"ev": "fence", "t": t, "worker": "w1", "reason": "silent", "method": "kill",
                    "confirmed": True},
                   {"ev": "hello", "t": t + 30, "worker": "w1", "arch": "arm64", "webots_pid": 9999}]
        rc, s = self.run_cli(events, perturb)
        self.assertEqual(rc, 1)
        self.assertFalse(s["criteria"]["fences_only_after_kill"])
        self.assertFalse(s["criteria"]["webots_restarts_only_when_planned"])
        # The planned worker restart at h 12, logged: expected.
        rc, s = self.run_cli(events, perturb + [{"t": t - 5, "kind": "worker_restart", "worker": "w1"}])
        self.assertEqual(rc, 0, s["criteria"])

    def test_a_restart_note_can_carry_its_own_window(self) -> None:
        # The h 12 play restarts w5, then w6: w6's fence and new Webots PID
        # land 20 min after its note, past the default 10 min.
        events, perturb = soak()
        t = T0 + 20 * 3600
        events += [{"ev": "fence", "t": t + 1200, "worker": "w1", "reason": "silent", "method": "kill",
                    "confirmed": True},
                   {"ev": "hello", "t": t + 1230, "worker": "w1", "arch": "arm64", "webots_pid": 9999}]
        note = {"t": t, "kind": "worker_restart", "worker": "w1"}
        rc, s = self.run_cli(events, perturb + [note])
        self.assertEqual(rc, 1)
        self.assertFalse(s["criteria"]["fences_only_after_kill"])
        rc, s = self.run_cli(events, perturb + [dict(note, window_s=3600)])
        self.assertEqual(rc, 0, s["criteria"])
        # The window still names the worker: another worker's fence fails.
        events[-2] = dict(events[-2], worker="w2")
        rc, s = self.run_cli(events, perturb + [dict(note, window_s=3600)])
        self.assertEqual(rc, 1)
        self.assertFalse(s["criteria"]["fences_only_after_kill"])

    def test_a_handoff_completed_by_an_already_reply_is_not_evidence(self) -> None:
        events, perturb = soak()
        rc, s = self.run_cli(events, perturb)
        done, by_arch = s["handoffs"]["done"], s["handoffs"]["by_arch"]
        extra = [{"ev": "migrate_done", "t": T0 + 7200 + i, "name": "AARNN_NETWORK_NAO_0", "src": "w0",
                  "dst": "w2", "wall_ms": 300.0, "handoff": "already"} for i in range(5)]
        rc, s = self.run_cli(events + extra, perturb)
        self.assertEqual(rc, 0, s["criteria"])
        self.assertEqual((s["handoffs"]["done"], s["handoffs"]["by_arch"]), (done, by_arch))
        self.assertEqual(s["handoffs"]["already_there"], 5)

    def test_bodies_not_hosted_after_the_kill_fail(self) -> None:
        rc, s = self.run_cli(*soak(rehost=False))
        self.assertEqual(rc, 1)
        self.assertFalse(s["criteria"]["bodies_hosted_after_kill"])
        unplanned = [r for r in s["coordinator_restarts"] if not r["planned"]]
        self.assertIsNone(unplanned[0]["rehosted_s"])

    def test_handoff_in_flight_at_a_planned_restart_fails(self) -> None:
        events, perturb = soak()
        hold = next(e for e in events if e.get("ev") == "exit_hold")
        hold["inflight"] = ["AARNN_NETWORK_NAO_0"]
        rc, s = self.run_cli(events, perturb)
        self.assertEqual(rc, 1)
        self.assertFalse(s["criteria"]["planned_restarts_nothing_in_flight"])

    def test_deferred_recoveries_are_counted_next_to_unhosted(self) -> None:
        # Round-5 review: recovery_deferred and its end (deferral_end).
        events, perturb = soak()
        events += [
            {"ev": "recovery_deferred", "t": T0 + 100, "name": "NM_PLAY_BALL_RED", "source": "checkpoint",
             "why": "no eligible worker", "waiting": []},
            {"ev": "deferral_end", "t": T0 + 160, "name": "NM_PLAY_BALL_RED", "source": "checkpoint",
             "outcome": "import_sent", "waited_s": 60.0},
            {"ev": "recovery_deferred", "t": T0 + 200, "name": "AARNN_SLOT_09", "source": "default",
             "why": "workers still starting", "waiting": ["w1"]},
            {"ev": "unhosted", "t": T0 + 210, "name": "AARNN_SLOT_09"},
        ]
        rc, s = self.run_cli(events, perturb)
        self.assertEqual(s["unhosted_events"], 1)
        self.assertEqual(s["recoveries_deferred"], {"events": 2, "ended": 1, "outcomes": {"import_sent": 1},
                                                    "max_wait_s": 60.0,
                                                    "still_waiting": ["AARNN_SLOT_09"]})

    def test_a_deferral_without_deferral_end_ends_with_the_body_settled(self) -> None:
        # Round-6 review (F6): logs from coordinators before deferral_end, or
        # from one that crashed, have recovery_deferred and no end.
        def deferred(t: float, name: str) -> dict:
            return {"ev": "recovery_deferred", "t": t, "name": name, "why": "workers still starting"}

        settles = [
            {"ev": "import_retry", "t": T0 + 110, "name": "A", "dst": "w1"},
            {"ev": "body_found", "t": T0 + 120, "name": "B", "worker": "w2"},
            {"ev": "checkpoint_dropped", "t": T0 + 130, "name": "C"},
            {"ev": "default_restore", "t": T0 + 140, "name": "D", "dst": "w0"},
            {"ev": "migrate_done", "t": T0 + 150, "name": "E", "src": "w0", "dst": "w1"},
            {"ev": "resume_claim", "t": T0 + 160, "worker": "w1", "claimed": ["F"], "refused": []},
            {"ev": "body_found", "t": T0 + 50, "name": "G", "worker": "w2"},  # before its deferral
        ]
        old = [deferred(T0 + 100, n) for n in "ABCDEFG"]
        self.assertEqual(ss.deferral_summary(old, [], settles)["still_waiting"], ["G"])
        events, perturb = soak()
        rc, s = self.run_cli(events + old + settles, perturb)
        self.assertEqual(s["recoveries_deferred"]["still_waiting"], ["G"])
        self.assertEqual(s["recoveries_deferred"]["ended"], 0)

    def test_a_lost_body_fails(self) -> None:
        events, perturb = soak()
        events.append({"ev": "body_lost", "t": T0 + 3600, "name": "NM_PLAY_BALL_RED", "why": "x"})
        rc, s = self.run_cli(events, perturb)
        self.assertEqual(rc, 1)
        self.assertFalse(s["criteria"]["no_lost_bodies"])

    def test_a_failed_import_fails_and_stale_states_are_listed(self) -> None:
        events, perturb = soak()
        events.append({"ev": "state_stale", "t": T0 + 2, "archived": "/x/state.json.stale-1",
                       "saved_world": "a" * 64, "world": "b" * 64})
        # A refusal of an import cancelled meanwhile is no loss.
        events.append({"ev": "import_failed", "t": T0 + 60, "name": "NM_PLAY_BALL_RED", "worker": "w1",
                       "source": "checkpoint", "err": "import failed", "stale": True})
        rc, s = self.run_cli(events, perturb)
        self.assertEqual(rc, 0, s["criteria"])
        self.assertEqual(s["failed_imports"], [])
        self.assertEqual([x["ev"] for x in s["stale_states"]], ["state_stale"])
        events.append({"ev": "import_failed", "t": T0 + 3600, "name": "NM_PLAY_BALL_RED", "worker": "w1",
                       "source": "checkpoint", "err": "import failed", "stale": False})
        rc, s = self.run_cli(events, perturb)
        self.assertEqual(rc, 1)
        self.assertFalse(s["criteria"]["no_failed_imports"])
        self.assertEqual(s["failed_imports"][0]["name"], "NM_PLAY_BALL_RED")

    def test_a_stall_that_never_catches_up_shows_a_deficit(self) -> None:
        events, perturb = soak()
        stall = perturb[-1]["t"]
        # The clock loses 2 s at the stall and keeps the deficit (no catch-up).
        for e in events:
            if e.get("ev") == "report" and e["t"] > stall:
                e["world_t_ms"] -= 2000.0
        rc, s = self.run_cli(events, perturb)
        o = next(x for x in s["overruns"] if x["t"] == stall)
        self.assertAlmostEqual(o["deficit_s_after_10s"], 2.0, places=3)
        self.assertAlmostEqual(o["deficit_s_after_60s"], 2.0, places=3)

    # ----- 14 December soak: what the summary missed or could not read
    def test_empty_or_modelless_views_fail_without_a_crash(self) -> None:
        nomodel = {"unknown_update_ids": 0, "updates": 0, "events": []}
        rc, s = self.run_cli(*soak(), views=(GOOD_VIEW, "", "{torn", nomodel))
        self.assertEqual(rc, 1)
        self.assertFalse(s["criteria"]["no_ghosts"])
        self.assertEqual((s["views"]["checks"], s["views"]["invalid"]), (4, 3))
        self.assertEqual([v["why"] for v in s["views"]["invalid_files"]][0], "empty")
        self.assertEqual([v["why"] for v in s["views"]["invalid_files"]][2], "no model")

    def test_driver_errors_fail(self) -> None:
        events, perturb = soak()
        err = {"t": T0 + 12 * 3600, "kind": "driver_error", "rc": 1,
               "what": "sudo -u nm-dphys env XDG_RUNTIME_DIR=/run/user/995 podman kill --signal KILL x"}
        rc, s = self.run_cli(events, perturb + [err])
        self.assertEqual(rc, 1)
        self.assertFalse(s["criteria"]["driver_clean"])
        self.assertEqual(s["driver_errors"][0]["rc"], 1)

    def test_a_kill_that_never_happened_fails(self) -> None:
        # The driver logged the kill, podman failed: no unplanned restart.
        events, perturb = soak(kill=False)
        rc, s = self.run_cli(events, perturb + [{"t": T0 + 12 * 3600, "kind": "coordinator_kill"}])
        self.assertEqual(rc, 1)
        self.assertFalse(s["criteria"]["unplanned_restarts_are_the_kills"])
        self.assertFalse(s["criteria"]["bodies_hosted_after_kill"])
        rc, s = self.run_cli(events, perturb, extra=("--expected-kills", "0"))
        self.assertEqual(rc, 0, s["criteria"])

    def test_missing_stalls_fail(self) -> None:
        events, perturb = soak()
        rc, s = self.run_cli(events, [p for p in perturb if p["kind"] != "stall"])
        self.assertEqual(rc, 1)
        self.assertEqual(s["stalls"], 0)
        self.assertFalse(s["criteria"]["stalls_recorded"])

    def test_fleet_slots_are_counted_by_species(self) -> None:
        self.assertEqual([ss.body_kind(n) for n in ("AARNN_SLOT_06", "AARNN_SLOT_09", "AARNN_SLOT_07")],
                         ["fly", "fly", "fish"])
        self.assertEqual(ss.body_kind("AARNN_SLOT_03"), "robot")

    def test_duplicates_are_grouped_into_episodes(self) -> None:
        events, perturb = soak()
        for dt in (0, 5, 10, 100):
            events.append({"ev": "duplicate_body", "t": T0 + 3600 + dt, "worker": "w2",
                           "names": ["AARNN_SLOT_09"], "owners": {"AARNN_SLOT_09": "w1"}})
        rc, s = self.run_cli(events, perturb)
        self.assertFalse(s["criteria"]["no_duplicates"])
        eps = s["duplicate_episodes"]
        self.assertEqual([(e["events"], e["duration_s"], e["owner"]) for e in eps], [(3, 10.0, "w1"), (1, 0.0, "w1")])


if __name__ == "__main__":
    unittest.main()
