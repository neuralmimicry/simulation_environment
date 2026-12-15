# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Unit tests for the worker agent's host and engine facts (dphys_runtime)."""

from __future__ import annotations

import math
import socket
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "webots_world/controllers/nm_dphys_worker"))

import dphys_runtime as rt  # noqa: E402


class Release(unittest.TestCase):
    def test_parse(self) -> None:
        self.assertEqual(rt.parse_release("R2027a"), (2027, "a"))
        self.assertEqual(rt.parse_release("R2027a revision 1"), (2027, "a"))
        self.assertEqual(rt.parse_release("R2025a"), (2025, "a"))
        self.assertIsNone(rt.parse_release(""))
        self.assertIsNone(rt.parse_release(None))
        self.assertIsNone(rt.parse_release("nightly"))

    def test_removal_safe_from_r2027a(self) -> None:
        self.assertFalse(rt.removal_safe("R2025a"))
        self.assertFalse(rt.removal_safe("R2026b"))
        self.assertTrue(rt.removal_safe("R2027a"))
        self.assertTrue(rt.removal_safe("R2028b"))
        self.assertFalse(rt.removal_safe(None))

    def test_ghost_removal_modes(self) -> None:
        self.assertTrue(rt.resolve_ghost_removal("auto", "R2027a"))
        self.assertFalse(rt.resolve_ghost_removal("auto", "R2025a"))
        self.assertFalse(rt.resolve_ghost_removal(None, ""))  # unknown release: park
        self.assertTrue(rt.resolve_ghost_removal(None, "R2027a"))
        self.assertFalse(rt.resolve_ghost_removal("park", "R2027a"))
        self.assertTrue(rt.resolve_ghost_removal("REMOVE", "R2025a"))
        with self.assertRaises(ValueError):
            rt.resolve_ghost_removal("delete", "R2027a")


    def test_webots_version_sources(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            home = Path(d) / "webots"
            (home / "resources").mkdir(parents=True)
            (home / "resources/version.txt").write_text("R2027a\n")
            lib = home / "lib/controller/python/controller"
            lib.mkdir(parents=True)
            init = lib / "__init__.py"
            init.write_text("")
            # Python controllers get no WEBOTS_VERSION: version.txt decides.
            self.assertEqual(rt.webots_version({"WEBOTS_HOME": str(home)}), "R2027a")
            self.assertEqual(rt.webots_version({}, controller_file=str(init)), "R2027a")
            self.assertEqual(rt.webots_version({"WEBOTS_VERSION": "R2025a", "WEBOTS_HOME": str(home)}),
                             "R2025a")
            self.assertEqual(rt.webots_version({"WEBOTS_HOME": str(Path(d) / "none")}), "")
            self.assertEqual(rt.webots_version({}), "")


class Host(unittest.TestCase):
    def test_arch(self) -> None:
        self.assertEqual(rt.normalise_arch("x86_64"), "amd64")
        self.assertEqual(rt.normalise_arch("aarch64"), "arm64")
        self.assertEqual(rt.normalise_arch("riscv64"), "riscv64")

    def test_cgroup_cpu(self) -> None:
        self.assertIsNone(rt.cgroup_cpu_limit("max 100000"))
        self.assertEqual(rt.cgroup_cpu_limit("200000 100000"), 2.0)
        self.assertIsNone(rt.cgroup_cpu_limit("garbage"))
        self.assertIsNone(rt.cgroup_cpu_limit(None))

    def test_cpus_and_memory_from_cgroup(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            Path(d, "cpu.max").write_text("50000 100000\n")
            Path(d, "memory.max").write_text(str(3 * 1024 * 1024 * 1024) + "\n")
            Path(d, "meminfo").write_text("MemTotal:       65536000 kB\n")
            self.assertEqual(rt.available_cpus(d), 0.5)
            self.assertEqual(rt.available_memory_mb(d, str(Path(d, "meminfo"))), 3072)
            Path(d, "memory.max").write_text("max\n")
            self.assertEqual(rt.available_memory_mb(d, str(Path(d, "meminfo"))), 64000)

    def test_ewma(self) -> None:
        e = rt.Ewma(alpha=0.5)
        self.assertEqual(e.update(10.0), 10.0)
        self.assertEqual(e.update(20.0), 15.0)


if __name__ == "__main__":
    unittest.main()


class LeaseHoldTest(unittest.TestCase):
    def test_hold_lasts_until_a_lease_on_a_new_connection(self) -> None:
        hold = rt.LeaseHold()
        self.assertFalse(hold.active(0.0))
        self.assertTrue(hold.start(30, generation=1, now=100.0))
        self.assertTrue(hold.active(129.0))
        self.assertFalse(hold.active(130.5))  # ran out: the lease rules apply again
        self.assertFalse(hold.on_lease(1))  # a lease on the old connection changes nothing
        self.assertTrue(hold.active(110.0))
        self.assertTrue(hold.on_lease(2))  # the restarted coordinator answered
        self.assertFalse(hold.active(110.0))

    def test_hold_is_bounded_and_ignores_nonsense(self) -> None:
        hold = rt.LeaseHold()
        self.assertFalse(hold.start(0, 1, 0.0))
        self.assertFalse(hold.start(-5, 1, 0.0))
        hold.start(1e9, 1, 0.0)
        self.assertFalse(hold.active(rt.MAX_HOLD_S + 1))


class SalvageTest(unittest.TestCase):
    """A planned coordinator exit resets the worker links (reports unread).
    The hold sent just before must still be readable after the reset."""

    def pair(self) -> tuple[socket.socket, socket.socket]:
        srv = socket.socket()
        self.addCleanup(srv.close)
        srv.bind(("127.0.0.1", 0))
        srv.listen(1)
        worker = socket.create_connection(srv.getsockname())
        coord, _ = srv.accept()
        self.addCleanup(worker.close)
        self.addCleanup(coord.close)
        return worker, coord

    def test_hold_survives_the_reset_that_a_send_reports(self) -> None:
        worker, coord = self.pair()
        worker.sendall(b'{"type":"state"}\n' * 20)  # never read: close() resets
        time.sleep(0.05)
        coord.sendall(b'{"type":"gate","t_ms":1}\n{"type":"hold","s":30}\n{"type":"ga')
        coord.close()
        time.sleep(0.05)
        with self.assertRaises(OSError):  # the failure the worker sees first
            for _ in range(5):
                worker.sendall(b'{"type":"state"}\n')
                time.sleep(0.01)
        msgs, rest = rt.salvage(worker, b"")
        self.assertEqual(msgs, [{"type": "gate", "t_ms": 1}, {"type": "hold", "s": 30}])
        self.assertEqual(rest, b'{"type":"ga')

    def test_keeps_a_partial_line_and_skips_garbage(self) -> None:
        worker, coord = self.pair()
        coord.sendall(b'not json\n{"type":"hold","s":30}\n')
        coord.close()
        time.sleep(0.05)
        msgs, rest = rt.salvage(worker, b'{"type":"own",')
        self.assertEqual(msgs, [{"type": "hold", "s": 30}])
        self.assertEqual(rest, b"")

    def test_closed_socket_salvages_nothing(self) -> None:
        worker, _ = self.pair()
        worker.close()
        self.assertEqual(rt.salvage(worker, b"x"), ([], b"x"))


class Guards(unittest.TestCase):
    def test_mode_name(self) -> None:
        self.assertEqual([rt.mode_name(m) for m in (0, 1, 2, 7, None)],
                         ["pause", "realtime", "fast", "unknown", "unknown"])

    def test_finite_vec(self) -> None:
        self.assertEqual(rt.finite_vec((1, 2, 3)), [1.0, 2.0, 3.0])
        self.assertEqual(rt.finite_vec([1, 2, 3, 4], size=4), [1.0, 2.0, 3.0, 4.0])
        for bad in ([float("nan"), 0, 0], [0, float("inf"), 0], [0, 0], None, ["a", 0, 0]):
            self.assertIsNone(rt.finite_vec(bad), bad)

    def test_rate_limit_counts_what_it_held_back(self) -> None:
        q = rt.RateLimit(interval_s=10.0)
        self.assertEqual(q.allow("a", 0.0), 0)
        self.assertIsNone(q.allow("a", 1.0))
        self.assertIsNone(q.allow("a", 9.0))
        self.assertEqual(q.allow("b", 9.0), 0)  # keys are independent
        self.assertEqual(q.allow("a", 10.0), 2)
        self.assertIsNone(q.allow("a", 11.0))
        self.assertEqual(q.allow("a", 25.0), 1)


class RealTimeGuardTest(unittest.TestCase):
    def test_first_step_waits_one_step_then_follows_the_wall_clock(self) -> None:
        g = rt.RealTimeGuard(max_debt_ms=500.0)
        self.assertAlmostEqual(g.wait_s(1000.0, 32.0, 50.0), 0.032)
        self.assertAlmostEqual(g.wait_s(1000.0, 32.0, 50.032), 0.0)
        self.assertAlmostEqual(g.wait_s(1032.0, 32.0, 50.040), 0.024)

    def test_behind_it_runs_free_but_makes_up_at_most_max_debt(self) -> None:
        g = rt.RealTimeGuard(max_debt_ms=500.0)
        g.wait_s(0.0, 32.0, 0.0)
        # 2 s stalled at sim 32: the line moves back to 500 ms ahead.
        self.assertEqual(g.wait_s(32.0, 32.0, 2.0), 0.0)
        self.assertAlmostEqual(g.line(2.0), 532.0)
        sim, now = 32.0, 2.0
        while g.wait_s(sim, 32.0, now) == 0.0:  # free running, no wall time passes
            sim += 32.0
        self.assertLessEqual(sim, 532.0)
        self.assertGreater(sim, 532.0 - 32.0)

    def test_reset_re_anchors(self) -> None:
        g = rt.RealTimeGuard()
        g.wait_s(0.0, 32.0, 0.0)
        g.reset()
        self.assertIsNone(g.line(100.0))
        self.assertAlmostEqual(g.wait_s(5000.0, 32.0, 100.0), 0.032)  # no burst after a gap

    def test_never_ahead_of_the_wall_clock(self) -> None:
        import random
        rnd = random.Random(3)
        g = rt.RealTimeGuard(max_debt_ms=500.0)
        sim, now = 0.0, 0.0
        g.wait_s(sim, 32.0, now)
        start_sim, start_wall = g.anchor_sim_ms, g.anchor_wall
        for _ in range(5000):
            now += rnd.choice([0.0, 0.001, 0.004, 0.02, 0.3])  # step costs, stalls
            wait = g.wait_s(sim, 32.0, now)
            now += wait
            sim += 32.0
            self.assertLessEqual(sim, start_sim + (now - start_wall) * 1000.0 + 1e-6)


class GateTest(unittest.TestCase):
    """The worker's clock gate (dphys_runtime.Gate), as its main loop uses it."""

    def test_a_new_link_knows_nothing_of_its_coordinator(self) -> None:
        g = rt.Gate()
        self.assertFalse(g.blocks(1e9))
        self.assertFalse(g.coordinator_paces(True))
        self.assertFalse(g.reports_errors())
        g.on_lease({"type": "lease", "proto": 2})
        g.on_gate({"type": "gate", "t_ms": 64.0, "cap_ms": 40.0})
        self.assertTrue(g.reports_errors())
        self.assertTrue(g.coordinator_paces(True))
        g.new_link()
        self.assertFalse(g.reports_errors())
        self.assertFalse(g.coordinator_paces(True))

    def test_an_older_coordinator_gets_no_error_replies(self) -> None:
        g = rt.Gate()
        g.on_lease({"type": "lease", "fence": True, "dead_s": 6.0})  # no "proto"
        self.assertFalse(g.reports_errors())
        g.on_lease({"type": "lease", "proto": "junk"})
        self.assertFalse(g.reports_errors())

    def test_gate_and_cap(self) -> None:
        g = rt.Gate()
        g.on_gate({"type": "gate", "t_ms": 64.0, "cap_ms": 40.0})
        self.assertTrue(g.blocks(64.0))
        self.assertFalse(g.blocks(63.9))
        self.assertTrue(g.coordinator_paces(True))
        self.assertFalse(g.coordinator_paces(False))  # link lost: it paces itself
        g.on_gate({"type": "gate", "t_ms": 96.0})  # not paced any more
        self.assertFalse(g.coordinator_paces(True))
        self.assertEqual(g.cap_ms, math.inf)

    def test_a_scene_change_may_break_the_window_gate_never_the_wall_cap(self) -> None:
        g = rt.Gate()
        # Window gate binding (cap ahead): the one step past it is allowed.
        g.on_gate({"type": "gate", "t_ms": 64.0, "cap_ms": 100.0})
        self.assertTrue(g.blocks(64.0))
        self.assertTrue(g.scene_step_ok(64.0))
        # Wall cap binding: waiting for the clock stops nothing, so no break.
        g.on_gate({"type": "gate", "t_ms": 60.0, "cap_ms": 60.0})
        self.assertTrue(g.blocks(60.0))
        self.assertFalse(g.scene_step_ok(60.0))
        # A real-time world (no cap): the break is allowed, as before.
        g.on_gate({"type": "gate", "t_ms": 64.0})
        self.assertTrue(g.scene_step_ok(64.0))

    def test_release_after_a_silence(self) -> None:
        g = rt.Gate()
        g.on_gate({"type": "gate", "t_ms": 64.0, "cap_ms": 40.0})
        g.release()
        self.assertFalse(g.blocks(1e9))
        self.assertFalse(g.coordinator_paces(True))  # a released gate is no cap: pace_alone


class FakeClock:
    def __init__(self, t: float = 100.0) -> None:
        self.t = t
        self.waits: list[float] = []

    def __call__(self) -> float:
        return self.t

    def wait(self, s: float) -> None:
        self.waits.append(s)
        self.t += s


class SelfPaceTest(unittest.TestCase):
    """pace_alone: a fast worker with no coordinator cap never runs ahead."""

    def test_waits_for_the_wall_clock_in_short_polls(self) -> None:
        clk, g = FakeClock(), rt.RealTimeGuard(500.0)
        waited = rt.self_pace(g, 0.0, 32.0, clk, lambda: False, clk.wait)
        self.assertAlmostEqual(waited, 0.032)
        self.assertTrue(all(w <= 0.05 for w in clk.waits))
        # Behind the line (a slow step): no wait.
        clk.t += 0.1
        self.assertEqual(rt.self_pace(g, 32.0, 32.0, clk, lambda: False, clk.wait), 0.0)

    def test_a_coordinator_cap_takes_over(self) -> None:
        clk, g = FakeClock(), rt.RealTimeGuard(500.0)
        rt.self_pace(g, 0.0, 32.0, clk, lambda: False, clk.wait)
        self.assertIsNotNone(g.anchor_sim_ms)
        self.assertEqual(rt.self_pace(g, 32.0, 32.0, clk, lambda: True, clk.wait), 0.0)
        self.assertIsNone(g.anchor_sim_ms)  # reset: re-anchored when the cap goes

    def test_a_cap_arriving_mid_wait_ends_the_wait(self) -> None:
        clk, g = FakeClock(), rt.RealTimeGuard(500.0)
        g.wait_s(0.0, 32.0, clk())  # anchored at sim 0 now
        polls = iter([False, True])
        waited = rt.self_pace(g, 1000.0, 32.0, clk, lambda: next(polls), clk.wait)
        self.assertAlmostEqual(waited, 0.05)  # one poll, then the cap
        self.assertIsNone(g.anchor_sim_ms)

    def test_never_ahead(self) -> None:
        import random
        rnd = random.Random(5)
        clk, g = FakeClock(), rt.RealTimeGuard(500.0)
        sim, start_wall = 0.0, None
        for _ in range(3000):
            rt.self_pace(g, sim, 32.0, clk, lambda: False, clk.wait)
            if start_wall is None:
                start_wall = clk.t - 0.032
            clk.t += rnd.choice([0.0, 0.002, 0.01, 0.4])  # step costs, stalls
            sim += 32.0
            self.assertLessEqual(sim, (clk.t - start_wall) * 1000.0 + 32.0 + 1e-6)


class FakeNode:
    def __init__(self, nid: int) -> None:
        self.nid = nid

    def getId(self) -> int:  # noqa: N802 (the Webots API)
        return self.nid


class FakeChildren:
    """A Webots MF node field: ids increase in creation order; an import
    may be refused (nothing added), and another supervisor may remove a
    node at the same time."""

    def __init__(self, n: int) -> None:
        self.next_id = 1
        self.nodes = [self.make() for _ in range(n)]
        self.refuse = False
        self.remove_during_import: int | None = None

    def make(self) -> FakeNode:
        node = FakeNode(self.next_id)
        self.next_id += 1
        return node

    def getCount(self) -> int:  # noqa: N802
        return len(self.nodes)

    def getMFNode(self, i: int) -> FakeNode | None:  # noqa: N802
        return self.nodes[i] if self.nodes else None

    def importMFNodeFromString(self, i: int, wbt: str) -> None:  # noqa: N802
        if self.remove_during_import is not None:
            del self.nodes[self.remove_during_import]
        if not self.refuse:
            self.nodes.append(self.make())


class ImportLastTest(unittest.TestCase):
    def test_an_import_answers_the_new_node(self) -> None:
        f = FakeChildren(3)
        node = rt.import_last(f, "Robot {}")
        self.assertIs(node, f.nodes[-1])
        self.assertEqual(node.getId(), 4)

    def test_a_refused_import_answers_none_not_the_last_node(self) -> None:
        f = FakeChildren(3)
        f.refuse = True
        self.assertIsNone(rt.import_last(f, "Unknown {}"))

    def test_a_concurrent_removal_does_not_fool_it(self) -> None:
        # The import worked while another node went: the count is unchanged.
        f = FakeChildren(3)
        f.remove_during_import = 0
        node = rt.import_last(f, "Robot {}")
        self.assertIsNotNone(node)
        self.assertEqual(node.getId(), 4)
        # Refused while the last node went: the new last node is older.
        f = FakeChildren(3)
        f.refuse, f.remove_during_import = True, -1
        self.assertIsNone(rt.import_last(f, "Unknown {}"))

    def test_an_empty_root(self) -> None:
        f = FakeChildren(0)
        self.assertEqual(rt.import_last(f, "Robot {}").getId(), 1)
        f = FakeChildren(0)
        f.refuse = True
        self.assertIsNone(rt.import_last(f, "Unknown {}"))


class GateLink:
    """The agent's coordinator link, as wait_at_gate sees it, on a fake
    clock. ``inbox`` holds (time, message) the coordinator sends; a poll
    waits until the next one is due or its timeout runs out."""

    def __init__(self, clk: FakeClock, inbox: list[tuple[float, dict]] | None = None,
                 connected: bool = True) -> None:
        self.clk = clk
        self.inbox = sorted(inbox or [], key=lambda x: x[0])
        self.up = connected
        self.last_rx = clk.t
        self.last_tx = clk.t  # the state report sent just before the wait
        self.sent: list[tuple[float, dict]] = []
        self.reconnect_at: float | None = None

    def connected(self) -> bool:
        return self.up

    def ensure(self) -> None:
        if not self.up and self.reconnect_at is not None and self.clk.t >= self.reconnect_at:
            self.up = True
            self.send({"type": "hello"})

    def send(self, msg: dict) -> None:
        if self.up:
            self.sent.append((self.clk.t, msg))
            self.last_tx = self.clk.t

    def poll(self, timeout: float) -> list[dict]:
        if not self.up:
            return []
        due = [m for t, m in self.inbox if t <= self.clk.t + timeout]
        if due:
            self.clk.t = max(self.clk.t, min(t for t, _m in self.inbox[:len(due)]))
            self.inbox = self.inbox[len(due):]
            self.last_rx = self.clk.t
            return due
        self.clk.t += timeout
        return []

    def heartbeats(self) -> list[float]:
        return [t for t, m in self.sent if m["type"] == "gate_wait"]


def leases(start: float, end: float, dead_s: float = 3.0) -> list[tuple[float, dict]]:
    """The coordinator's leases, every 0.5 s."""
    n = int((end - start) / 0.5) + 1
    return [(start + 0.5 * i, {"type": "lease", "fence": True, "dead_s": dead_s, "busy_dead_s": 30.0,
                               "margin_s": 0.5, "proto": 2}) for i in range(1, n)]


class GateWaitTest(unittest.TestCase):
    """wait_at_gate: the worker's wait at its clock gate, and the gate_wait
    heartbeat that keeps a waiting worker from looking silent (15 December:
    one worker stalled inside Webots' step held the world clock, and the
    coordinator could take the workers waiting at their gates for silent)."""

    def run_wait(self, link: GateLink, gate: rt.Gate, sim_ms: float, lease: dict,
                 holding=lambda: False, scene_change=lambda: False, handle=None) -> str:
        def on_msg(msg: dict) -> None:
            if msg["type"] == "gate":
                gate.on_gate(msg)
            elif msg["type"] == "lease":
                lease.update({k: msg[k] for k in ("fence", "dead_s") if k in msg})
                gate.on_lease(msg)
            if handle is not None:
                handle(msg)

        return rt.wait_at_gate(gate, sim_ms, link, lease, holding, scene_change, on_msg,
                               clock=link.clk, sleep=link.clk.wait, log=lambda _m: None)

    @staticmethod
    def blocked(gate_ms: float = 64.0, cap_ms: float | None = None) -> rt.Gate:
        g = rt.Gate()
        msg = {"type": "gate", "t_ms": gate_ms}
        if cap_ms is not None:
            msg["cap_ms"] = cap_ms
        g.on_gate(msg)
        return g

    def test_a_waiting_worker_is_never_silent_for_long(self) -> None:
        # Held at its gate for 5 s (another worker stalled), then let go.
        clk = FakeClock()
        t0 = clk.t
        link = GateLink(clk, leases(t0, t0 + 5.0) + [(t0 + 5.0, {"type": "gate", "t_ms": 128.0})])
        why = self.run_wait(link, self.blocked(), 64.0, {"fence": True, "dead_s": 3.0})
        self.assertEqual(why, "open")
        self.assertAlmostEqual(clk.t, t0 + 5.0)
        self.assertTrue(all(m["type"] == "gate_wait" for _t, m in link.sent))
        times = [t0] + link.heartbeats() + [clk.t]
        gaps = [b - a for a, b in zip(times, times[1:])]
        # Never more than one heartbeat period plus one poll without a word,
        # far inside the coordinator's 3 s (and the 0.5 s lease margin).
        self.assertLessEqual(max(gaps), rt.GATE_HEARTBEAT_S + rt.GATE_POLL_S + 1e-9)
        self.assertGreaterEqual(len(link.heartbeats()), 16)
        # Not chattier than the period either.
        self.assertGreaterEqual(min(gaps[:-1]), rt.GATE_HEARTBEAT_S - 1e-9)

    def test_the_period_follows_the_lease(self) -> None:
        self.assertEqual(rt.gate_heartbeat_s(None), rt.GATE_HEARTBEAT_S)  # before the first lease
        self.assertEqual(rt.gate_heartbeat_s(3.0), 0.25)  # the default dead_s
        self.assertEqual(rt.gate_heartbeat_s(8.0), 0.25)  # a shared host's longer limit
        self.assertAlmostEqual(rt.gate_heartbeat_s(0.6), 0.15)  # the shortest a host may have
        for junk in ("junk", 0, -1.0, math.nan, math.inf, [3]):
            self.assertEqual(rt.gate_heartbeat_s(junk), rt.GATE_HEARTBEAT_S)
        clk = FakeClock()
        link = GateLink(clk, [(clk.t + 2.0, {"type": "gate", "t_ms": 128.0})])
        self.run_wait(link, self.blocked(), 64.0, {"fence": True, "dead_s": 0.6})
        times = [100.0] + link.heartbeats()
        self.assertLessEqual(max(b - a for a, b in zip(times, times[1:])), 0.15 + rt.GATE_POLL_S + 1e-9)

    def test_only_silence_is_filled(self) -> None:
        # A worker that answers the coordinator (checkpoint replies every
        # 0.2 s here) is not silent: no heartbeat on top.
        clk = FakeClock()
        t0 = clk.t
        inbox = [(t0 + 0.2 * i, {"type": "checkpoint"}) for i in range(1, 15)]
        link = GateLink(clk, inbox + [(t0 + 3.0, {"type": "gate", "t_ms": 128.0})])

        def reply(msg: dict) -> None:
            if msg["type"] == "checkpoint":
                link.send({"type": "checkpoint", "states": {}})

        self.run_wait(link, self.blocked(), 64.0, {"fence": True, "dead_s": 3.0}, handle=reply)
        self.assertEqual(link.heartbeats(), [])
        self.assertEqual(len(link.sent), 14)

    def test_a_worker_blocked_inside_webots_goes_silent(self) -> None:
        # Webots froze while the worker waited: the checkpoint request at
        # t0 + 1 s blocks in exportString for 4 s. Nothing is sent meanwhile
        # (the main thread is in the call), so the coordinator sees the
        # silence and declares the worker dead, as before.
        clk = FakeClock()
        t0 = clk.t
        link = GateLink(clk, [(t0 + 1.0, {"type": "checkpoint"}),
                              (t0 + 6.0, {"type": "gate", "t_ms": 128.0})])

        def frozen(msg: dict) -> None:
            if msg["type"] == "checkpoint":
                clk.t += 4.0  # exportString waits for webots-bin
                link.send({"type": "checkpoint", "states": {"X": "Robot {}"}})

        self.run_wait(link, self.blocked(), 64.0, {"fence": True, "dead_s": 3.0}, handle=frozen)
        before = [t for t in link.heartbeats() if t <= t0 + 1.0]
        self.assertTrue(before)
        self.assertGreaterEqual(link.sent[len(before)][0] - before[-1], 4.0)

    def test_an_older_coordinator_hears_it_too(self) -> None:
        # Every coordinator counts any message as a sign of life and ignores
        # types it does not know: the heartbeat goes whatever it announced.
        clk = FakeClock()
        old_lease = {"type": "lease", "fence": True, "dead_s": 3.0}  # no "proto"
        link = GateLink(clk, [(clk.t + 0.5, old_lease), (clk.t + 2.0, {"type": "gate", "t_ms": 128.0})])
        gate = self.blocked()
        self.run_wait(link, gate, 64.0, {"fence": True, "dead_s": 3.0})
        self.assertFalse(gate.reports_errors())
        self.assertGreaterEqual(len(link.heartbeats()), 6)

    def test_nothing_is_sent_without_a_link_and_a_reconnect_resumes_it(self) -> None:
        # A planned coordinator restart: the worker holds at its gate with no
        # link, then reconnects; the hello counts as its last word.
        clk = FakeClock()
        t0 = clk.t
        link = GateLink(clk, connected=False)
        link.reconnect_at = t0 + 1.0
        link.inbox = [(t0 + 2.0, {"type": "gate", "t_ms": 128.0})]
        why = self.run_wait(link, self.blocked(), 64.0, {"fence": True, "dead_s": 3.0},
                            holding=lambda: clk.t < t0 + 30.0)
        self.assertEqual(why, "open")
        hello_t, hello = link.sent[0]
        self.assertEqual(hello, {"type": "hello"})
        self.assertAlmostEqual(hello_t, t0 + 1.0, delta=rt.GATE_POLL_S + 1e-9)
        self.assertGreaterEqual(link.heartbeats()[0] - hello_t, rt.GATE_HEARTBEAT_S - 1e-9)
        # Without a hold a lost link ends the wait at once: the worker runs free.
        link = GateLink(clk, connected=False)
        self.assertEqual(self.run_wait(link, self.blocked(), 64.0, {"fence": True, "dead_s": 3.0}), "open")
        self.assertEqual(link.sent, [])

    def test_scene_changes_and_a_silent_coordinator_as_before(self) -> None:
        clk = FakeClock()
        # A pending scene change takes its one step past the window gate...
        link = GateLink(clk)
        why = self.run_wait(link, self.blocked(64.0, cap_ms=100.0), 64.0, {"fence": True, "dead_s": 3.0},
                            scene_change=lambda: True)
        self.assertEqual(why, "scene")
        # ...never past the wall cap.
        link = GateLink(clk, [(clk.t + 1.0, {"type": "gate", "t_ms": 128.0, "cap_ms": 128.0})])
        why = self.run_wait(link, self.blocked(64.0, cap_ms=64.0), 64.0, {"fence": True, "dead_s": 3.0},
                            scene_change=lambda: True)
        self.assertEqual(why, "scene")  # once the cap moved
        self.assertTrue(link.heartbeats())
        # Fencing off: a coordinator silent for 2 s releases the gate.
        link = GateLink(clk)
        gate = self.blocked()
        self.assertEqual(self.run_wait(link, gate, 64.0, {"fence": False, "dead_s": 3.0}), "released")
        self.assertFalse(gate.blocks(1e9))
        # Fencing on: it keeps waiting, heartbeating; its lease watchdog, not
        # this loop, stops a worker whose coordinator went silent.
        link = GateLink(clk, [(clk.t + 5.0, {"type": "gate", "t_ms": 128.0})])
        self.assertEqual(self.run_wait(link, self.blocked(), 64.0, {"fence": True, "dead_s": 3.0}), "open")


class HeartbeatSourceTest(unittest.TestCase):
    """The heartbeat must come only from the gate loop on the agent's main
    thread: a thread keeps running while Webots is frozen, and a heartbeat
    from one would keep a frozen worker looking alive."""

    WORKER = ROOT / "webots_world/controllers/nm_dphys_worker/nm_dphys_worker.py"
    RUNTIME = ROOT / "webots_world/controllers/nm_dphys_worker/dphys_runtime.py"

    def test_only_the_main_loop_waits_at_the_gate(self) -> None:
        import ast

        tree = ast.parse(self.WORKER.read_text())
        # Sent by dphys_runtime.wait_at_gate alone: no message literal here.
        self.assertEqual([n for n in ast.walk(tree) if isinstance(n, ast.Constant) and n.value == "gate_wait"],
                         [])
        calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)
                 and isinstance(n.func, ast.Attribute) and n.func.attr == "wait_at_gate"]
        self.assertEqual(len(calls), 1)
        in_defs = {id(n) for d in ast.walk(tree) if isinstance(d, (ast.FunctionDef, ast.AsyncFunctionDef))
                   for n in ast.walk(d)}
        self.assertNotIn(id(calls[0]), in_defs)  # module level: the main loop, not a function
        main_loops = [n for n in tree.body if isinstance(n, ast.While)]
        self.assertTrue(any(id(calls[0]) in {id(x) for x in ast.walk(loop)} for loop in main_loops))
        # Thread targets send nothing to the coordinator.
        targets = {kw.value.id for n in ast.walk(tree) if isinstance(n, ast.Call)
                   and isinstance(n.func, ast.Attribute) and n.func.attr == "Thread"
                   for kw in n.keywords if kw.arg == "target" and isinstance(kw.value, ast.Name)}
        self.assertIn("lease_watchdog", targets)
        defs = {d.name: d for d in tree.body if isinstance(d, ast.FunctionDef)}
        for name in targets:
            sends = [n for n in ast.walk(defs[name]) if isinstance(n, ast.Call)
                     and isinstance(n.func, ast.Attribute) and n.func.attr in ("send", "wait_at_gate")]
            self.assertEqual(sends, [], name)

    def test_only_wait_at_gate_sends_it(self) -> None:
        import ast

        tree = ast.parse(self.RUNTIME.read_text())
        owners = [d.name for d in ast.walk(tree) if isinstance(d, ast.FunctionDef)
                  for n in ast.walk(d) if isinstance(n, ast.Constant) and n.value == "gate_wait"]
        self.assertEqual(owners, ["wait_at_gate"])
