# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Unit tests for the worker agent's host and engine facts (dphys_runtime)."""

from __future__ import annotations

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
