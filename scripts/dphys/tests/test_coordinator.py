# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Unit tests for the coordinator's balanced placement, restart safety and
status endpoint (scripts/dphys/coordinator.py). No Webots needed: workers
are fake stream writers."""

from __future__ import annotations

import asyncio
import contextlib
import dataclasses
import io
import json
import math
import os
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import coordinator as co  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "webots_world/controllers/nm_dphys_worker"))
import dphys_runtime as rt  # noqa: E402

NAO_A = "AARNN_NETWORK_SHARED_SNN"
NAO_B = "AARNN_NETWORK_NAO_0"
FLY_N = "AARNN_SLOT_09"
FLY_S = "AARNN_SLOT_06"
BALL = "NM_PLAY_BALL_RED"

CFG = {
    "cells": [
        {"name": "west", "x": [-10, 0], "y": [-10, 10]},
        {"name": "east", "x": [0, 10], "y": [-10, 10]},
    ],
    "cell_worker": {"west": "w0", "east": "w1"},
    "initial_owner": {NAO_A: "w0", NAO_B: "w0", FLY_N: "w0", FLY_S: "w0", BALL: "w0"},
    "hosts": {"sm01": {"enabled": False}},
}


class FakeWriter:
    def __init__(self) -> None:
        self.sent: list[dict] = []

    def write(self, data: bytes) -> None:
        for line in data.decode().splitlines():
            if line.strip():
                self.sent.append(json.loads(line))

    def types(self) -> list[str]:
        return [m["type"] for m in self.sent]

    async def drain(self) -> None:
        return None


def make(*argv: str, cfg: dict | None = None) -> co.Coordinator:
    args = co.build_parser().parse_args(["--config", "unused", "--no-fence", *argv])
    with contextlib.redirect_stdout(io.StringIO()):
        return co.Coordinator(json.loads(json.dumps(cfg or CFG)), args)


def add_worker(c: co.Coordinator, wid: str, host: str, arch: str, rate: float,
               cores: float = 8.0, proto: int = co.PROTOCOL) -> FakeWriter:
    writer = FakeWriter()
    w = co.Worker(wid, writer)  # type: ignore[arg-type]
    c.register(w, {"host": host, "arch": arch, "cores": cores, "mem_mb": 16000, "step_rate": rate,
                   "basic_ms": 8, "agent_ms": 32, "webots": "R2027a", "ghost_removal": True,
                   "proto": proto})
    w.reported = True
    c.workers[wid] = w
    return writer


def place(c: co.Coordinator, positions: dict[str, list[float]]) -> None:
    for name, p in positions.items():
        c.pos[name] = p


def run_session(c: co.Coordinator, lines: list[dict]) -> FakeWriter:
    """One worker connection: feed its lines, then close it."""
    writer = FakeWriter()

    async def go() -> None:
        reader = asyncio.StreamReader()
        for msg in lines:
            reader.feed_data((json.dumps(msg) + "\n").encode())
        reader.feed_eof()
        await c.handle(reader, writer)  # type: ignore[arg-type]

    asyncio.run(go())
    return writer


class LiveLink:
    """A worker connection that stays open: feed lines, let the handler run."""

    def __init__(self, c: co.Coordinator) -> None:
        self.reader = asyncio.StreamReader()
        self.writer = FakeWriter()
        self.task = asyncio.ensure_future(c.handle(self.reader, self.writer))  # type: ignore[arg-type]

    async def send(self, *msgs: dict) -> None:
        for msg in msgs:
            self.reader.feed_data((json.dumps(msg) + "\n").encode())
        for _ in range(10):
            await asyncio.sleep(0)

    async def close(self) -> None:
        self.reader.feed_eof()
        await self.task

    def gates(self) -> list[float]:
        return [m["t_ms"] for m in self.writer.sent if m["type"] == "gate"]


def record_events(c: co.Coordinator) -> list[dict]:
    seen: list[dict] = []
    orig = c.event

    def event(**kw: object) -> None:
        seen.append(dict(kw))
        orig(**kw)

    c.event = event  # type: ignore[method-assign]
    return seen


HOUR_MS = 3_600_000.0
# A body state as a swap release captures it (root pose, joints, velocities).
SWAP_STATE = {"t": [-5.0, 5.0, 0.1], "r": [0.0, 0.0, 1.0, 0.0], "j": [[1.0]], "v": [[0.0] * 6]}


def last_gate(writer: FakeWriter) -> float:
    return [m["t_ms"] for m in writer.sent if m["type"] == "gate"][-1]


SPREAD = {NAO_A: [5.0, -5.0, 0.3], NAO_B: [-5.0, -5.0, 0.3], FLY_N: [-5.0, 5.0, 0.1],
          FLY_S: [5.0, 5.0, 0.1], BALL: [5.2, -5.0, 0.1]}


class QuietTest(unittest.TestCase):
    def setUp(self) -> None:
        self._out = contextlib.redirect_stdout(io.StringIO())
        self._out.__enter__()

    def tearDown(self) -> None:
        self._out.__exit__(None, None, None)


class UnitBuildingTest(QuietTest):
    def test_close_bodies_form_one_island_with_summed_cost(self) -> None:
        c = make()
        place(c, SPREAD)
        units = {u.key: u for u in c.build_units()}
        key = co.unit_key([NAO_A, BALL])
        self.assertIn(key, units)  # the ball 0.2 m from the NAO shares its island
        self.assertAlmostEqual(units[key].cost_ms, 4.45, places=3)
        self.assertEqual(units[key].max_step_ms, 16)
        self.assertEqual(units[co.unit_key([FLY_N])].max_step_ms, 8)
        self.assertEqual(len(units), 4)

    def test_config_costs_override_defaults(self) -> None:
        cfg = dict(CFG, entity_costs_ms={FLY_N: 30.0}, kind_costs_ms={"nao": 6.0})
        c = make(cfg=cfg)
        self.assertEqual(c.entity_cost(FLY_N), 30.0)
        self.assertEqual(c.entity_cost(NAO_A), 6.0)
        self.assertEqual(c.entity_cost(FLY_S), 6.5)  # the bio fly default (15 Dec soak)
        legacy = make(cfg=dict(CFG, kind_costs_ms={"fly": 20.0}))  # a world with the legacy flies
        self.assertEqual(legacy.entity_cost(FLY_S), 20.0)
        # 15 December profile: worm and the empty-worker floor (reference ms per physics step).
        self.assertEqual(c.entity_cost("AARNN_NETWORK_CELEGANS_01"), 5.8)
        self.assertEqual(c.balancer.cfg.base_ms, 1.3)


class BalancedPlacementTest(QuietTest):
    def test_round_moves_an_island_to_the_idle_arm64_worker(self) -> None:
        c = make()
        place(c, SPREAD)
        add_worker(c, "w0", "sm00", "amd64", 2.5)
        add_worker(c, "w1", "qc04", "arm64", 1.8)
        c.balance_round(time.monotonic())
        self.assertTrue(c.unit_targets)
        moved = {n for n, (wid, _t, _r) in c.unit_targets.items() if wid == "w1"}
        self.assertTrue(moved & {FLY_N, FLY_S})  # a fly is the move that lowers the max most
        desired = c.desired_owners()
        for name in moved:
            self.assertEqual(desired[name], "w1")
        plan = c.last_plan
        assert plan is not None
        self.assertEqual(plan.bottleneck, "w0")

    def test_island_members_share_one_target(self) -> None:
        c = make()
        place(c, SPREAD)
        add_worker(c, "w0", "sm00", "amd64", 2.5)
        add_worker(c, "w1", "qc04", "arm64", 2.5)
        c.owner[BALL] = "w1"  # the ball drifted onto another worker
        desired = c.desired_owners()
        self.assertEqual(desired[NAO_A], desired[BALL])
        self.assertEqual(desired[NAO_A], "w0")  # the NAO is the heavier part

    def test_disabled_host_and_drained_worker_are_emptied(self) -> None:
        c = make()
        place(c, SPREAD)
        add_worker(c, "w0", "sm01", "amd64", 2.2)  # Gail's host: off by default
        add_worker(c, "w1", "qc04", "arm64", 1.8)
        add_worker(c, "w2", "qc03", "arm64", 1.8)
        c.balance_round(time.monotonic())
        targets = {wid for wid, _t, _r in c.unit_targets.values()}
        self.assertNotIn("w0", targets)
        self.assertEqual(len(c.unit_targets), len(CFG["initial_owner"]))
        c2 = make()
        place(c2, SPREAD)
        add_worker(c2, "w0", "sm00", "amd64", 2.2)
        add_worker(c2, "w1", "qc04", "arm64", 1.8)
        self.assertTrue(c2.set_drain("w0", True))
        c2.balance_round(time.monotonic())
        self.assertEqual({wid for wid, _t, _r in c2.unit_targets.values()}, {"w1"})

    def test_planned_move_waits_for_its_replica(self) -> None:
        c = make("--prebuild-wait-s", "10")
        place(c, SPREAD)
        add_worker(c, "w0", "sm00", "amd64", 2.5)
        add_worker(c, "w1", "qc04", "arm64", 2.5)
        now = time.monotonic()
        c.unit_targets[FLY_N] = ("w1", now, "balance")
        self.assertFalse(c.migration_ready(FLY_N, "w1", now + 1.0))
        c.replicas["w1"] = {FLY_N}
        self.assertTrue(c.migration_ready(FLY_N, "w1", now + 1.0))
        c.replicas["w1"] = set()
        self.assertTrue(c.migration_ready(FLY_N, "w1", now + 11.0))
        self.assertTrue(c.migration_ready(FLY_S, "w1", now))  # unplanned (contact merge)

    def test_recovery_spreads_a_dead_workers_bodies(self) -> None:
        c = make()
        place(c, SPREAD)
        add_worker(c, "w0", "sm00", "amd64", 2.5)
        w1 = add_worker(c, "w1", "qc04", "arm64", 2.5)
        w2 = add_worker(c, "w2", "qc03", "arm64", 2.5)
        for name in CFG["initial_owner"]:
            c.checkpoints[name] = (1000.0, f"Robot {{ name \"{name}\" }}")
        c.workers["w0"].alive = False
        c.workers["w0"].fenced = True
        c.reap()
        dests = {c.owner[n] for n in CFG["initial_owner"]}
        self.assertEqual(dests, {"w1", "w2"})  # both survivors take a share
        adopted = [m["name"] for m in w1.sent + w2.sent if m["type"] == "adopt"]
        self.assertEqual(sorted(adopted), sorted(CFG["initial_owner"]))
        self.assertEqual(set(c.pending_adopt), set(CFG["initial_owner"]))
        self.assertEqual(c.recoveries_total, len(CFG["initial_owner"]))

    def test_replica_ttl_auto_follows_node_removal_safety(self) -> None:
        c = make()
        add_worker(c, "w0", "sm00", "amd64", 2.5)
        add_worker(c, "w1", "qc04", "arm64", 2.5)
        c.workers["w1"].ghost_removal = False  # an R2025a worker
        self.assertEqual(c.replica_ttl("w0"), 120.0)
        self.assertEqual(c.replica_ttl("w1"), 0.0)
        self.assertEqual(make("--replica-ttl-s", "30").replica_ttl("w0"), 30.0)

    def test_observed_step_time_corrects_speed(self) -> None:
        c = make("--observe-settle-s", "0")
        add_worker(c, "w0", "sm00", "amd64", 2.2)
        w = c.workers["w0"]
        w.comp = frozenset({NAO_A})
        w.comp_since = time.monotonic() - 60
        w.step_ms = 4 * 9.0  # 9 ms per 8 ms physics step: half the speed calibration said
        c.observe_load(w, time.monotonic())
        self.assertLess(c.balancer.correction["w0"], 1.0)

    def test_idle_worker_correction_relaxes(self) -> None:
        # A worker that holds nothing is never measured; its old penalty
        # must wear off so the balancer tries the host again.
        c = make("--observe-settle-s", "0")
        add_worker(c, "w5", "sm01", "amd64", 2.26)
        w = c.workers["w5"]
        w.comp = frozenset()
        w.step_ms = 30.0
        c.balancer.correction["w5"] = 0.5
        t = time.monotonic()
        c.observe_load(w, t)  # first sight: starts the clock only
        self.assertEqual(c.balancer.correction["w5"], 0.5)
        c.observe_load(w, t + 1800.0)
        self.assertAlmostEqual(c.balancer.correction["w5"], 0.75, places=6)
        c.observe_load(w, t + 1801.0)  # under 2 s later: unchanged
        self.assertAlmostEqual(c.balancer.correction["w5"], 0.75, places=6)

    def test_paced_worker_is_not_marked_slow(self) -> None:
        c = make("--observe-settle-s", "0")
        add_worker(c, "w5", "sm01", "amd64", 2.26)
        w = c.workers["w5"]
        w.comp = frozenset({NAO_A})
        w.comp_since = time.monotonic() - 60
        w.step_ms = 31.5  # realtime mode: 7.9 ms per 8 ms step, whatever it holds
        c.observe_load(w, time.monotonic())
        self.assertGreaterEqual(c.balancer.correction.get("w5", 1.0), 1.0)


class RestartSafetyTest(QuietTest):
    def test_state_round_trip(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = f"{d}/coordinator-state.json"
            c = make("--state-file", path)
            c.owner[FLY_N] = "w1"
            c.checkpoints[FLY_N] = (5000.0, "Robot { }")
            c.pos[FLY_N] = [-5.0, 5.0, 0.1]
            c.balancer.region_owner["west"] = "w1"
            c.balancer.correction["w1"] = 0.8
            c.save_state_now()
            r = make("--state-file", path)
            self.assertEqual(r.owner[FLY_N], "w1")
            self.assertEqual(r.checkpoints[FLY_N], (5000.0, "Robot { }"))
            self.assertEqual(r.pos[FLY_N], [-5.0, 5.0, 0.1])
            self.assertEqual(r.balancer.region_owner["west"], "w1")
            self.assertEqual(r.balancer.correction["w1"], 0.8)
            self.assertEqual(r.restore, {FLY_N})

    def test_periodic_saves_skip_unchanged_state_and_throttle_fsync(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = f"{d}/coordinator-state.json"
            c = make("--state-file", path, "--state-fsync-s", "30")
            writes: list[bool] = []
            real = co.Coordinator.write_atomic

            def spy(p: str, data: bytes, durable: bool = True) -> None:
                writes.append(durable)
                real(p, data, durable)

            c.write_atomic = spy  # type: ignore[method-assign]

            async def save() -> None:
                c.save_state_soon()
                if c.save_task is not None:
                    await c.save_task
                await asyncio.sleep(0)

            async def go() -> None:
                await save()
                await save()  # nothing changed
                c.checkpoints[FLY_N] = (1.0, "Robot { }")
                await save()  # changed, but fsynced 30 s ago at most
                c.last_fsync -= 31.0
                c.checkpoints[FLY_N] = (2.0, "Robot { }")
                await save()

            asyncio.run(go())
            self.assertEqual(writes, [True, False, True])
            c.save_state_now()  # exit: always fsynced
            self.assertEqual(writes[-1], True)
            self.assertEqual(make("--state-file", path).checkpoints[FLY_N], (2.0, "Robot { }"))

    def test_unreadable_state_starts_from_config(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = f"{d}/coordinator-state.json"
            Path(path).write_text("{ torn")
            c = make("--state-file", path)
            self.assertEqual(c.owner, CFG["initial_owner"])
            self.assertFalse(c.restore)

    def test_unknown_bodies_in_state_are_ignored(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = f"{d}/coordinator-state.json"
            Path(path).write_text(json.dumps({"version": co.STATE_VERSION, "owner": {"GONE": "w9"},
                                              "checkpoints": {"GONE": [1.0, "x"]}}))
            c = make("--state-file", path)
            self.assertNotIn("GONE", c.owner)
            self.assertFalse(c.checkpoints)

    def run_session(self, c: co.Coordinator, lines: list[dict]) -> FakeWriter:
        return run_session(c, lines)

    def test_fresh_worker_restores_saved_bodies_from_checkpoints(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = f"{d}/coordinator-state.json"
            c = make("--state-file", path)
            for name in CFG["initial_owner"]:
                c.checkpoints[name] = (7000.0, f"Robot {{ name \"{name}\" }}")
            c.save_state_now()
            r = make("--state-file", path)
            hello = {"type": "hello", "worker": "w0", "host": "sm00", "arch": "amd64", "cores": 8,
                     "step_rate": 2.4, "own_applied": False}
            state = {"type": "state", "t_ms": 32.0, "ents": {}, "own_applied": True, "step_ms": 3.0}
            writer = self.run_session(r, [hello, state])
            own = next(m for m in writer.sent if m["type"] == "own")
            self.assertEqual(own["names"], [])  # every body comes back from its checkpoint
            adopted = sorted(m["name"] for m in writer.sent if m["type"] == "adopt")
            self.assertEqual(adopted, sorted(CFG["initial_owner"]))
            self.assertTrue(all(m["tag"] == "restore" for m in writer.sent if m["type"] == "adopt"))
            self.assertFalse(r.restore)
            self.assertNotIn("checkpoint", writer.types())  # nothing to seed

    def test_fresh_worker_seeds_missing_checkpoints(self) -> None:
        c = make()
        hello = {"type": "hello", "worker": "w0", "host": "sm00", "own_applied": False}
        writer = self.run_session(c, [hello])
        self.assertEqual(writer.types()[:2], ["checkpoint", "own"])
        self.assertEqual(sorted(writer.sent[0]["names"]), sorted(CFG["initial_owner"]))

    def test_seed_never_overwrites_the_owners_checkpoint(self) -> None:
        c = make()
        c.checkpoints[NAO_A] = (9000.0, "owner copy")
        seed = {"type": "checkpoint", "t_ms": 0.0, "states": {NAO_A: "world file copy",
                                                             FLY_N: "world file fly"}}
        hello = {"type": "hello", "worker": "w1", "host": "qc04", "own_applied": False}
        self.run_session(c, [hello, seed])
        self.assertEqual(c.checkpoints[NAO_A], (9000.0, "owner copy"))
        self.assertEqual(c.checkpoints[FLY_N], (0.0, "world file fly"))

    def test_restarted_worker_restores_from_checkpoints(self) -> None:
        c = make()
        for name in CFG["initial_owner"]:
            c.checkpoints[name] = (3000.0, f"Robot {{ name \"{name}\" }}")
        hello = {"type": "hello", "worker": "w0", "host": "sm00", "own_applied": False}
        self.run_session(c, [hello])  # first instance, then its link drops (fenced: --no-fence)
        state = {"type": "state", "t_ms": 32.0, "ents": {}, "own_applied": True}
        writer = self.run_session(c, [hello, state])  # its unit restarted it
        self.assertEqual(next(m for m in writer.sent if m["type"] == "own")["names"], [])
        self.assertEqual(sorted(m["name"] for m in writer.sent if m["type"] == "adopt"),
                         sorted(CFG["initial_owner"]))

    def test_resumed_hello_of_a_dead_worker_is_refused(self) -> None:
        c = make()
        c.args.fence = True
        hello = {"type": "hello", "worker": "w1", "host": "qc04", "own_applied": False}
        self.run_session(c, [hello])
        c.workers["w1"].fenced = True
        writer = self.run_session(c, [dict(hello, own_applied=True)])
        self.assertEqual(writer.types(), ["fenced"])

    def test_resuming_worker_keeps_its_bodies(self) -> None:
        c = make()
        hello = {"type": "hello", "worker": "w1", "host": "qc04", "own_applied": True}
        state = {"type": "state", "t_ms": 64000.0, "own_applied": True,
                 "ents": {FLY_N: {"p": [-5, 5, 0.1], "v": [0, 0, 0]}}}
        writer = self.run_session(c, [hello, state])
        self.assertNotIn("own", writer.types())
        self.assertEqual(c.owner[FLY_N], "w1")

    def test_unhosted_bodies_are_adopted_after_grace(self) -> None:
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        writer = add_worker(c, "w1", "qc04", "arm64", 2.0)
        c.checkpoints[FLY_N] = (1.0, "Robot { }")
        c.adopt_unhosted(time.monotonic() + 1)
        self.assertEqual(c.owner[FLY_N], "w1")
        self.assertIn("adopt", writer.types())
        # Bodies without any checkpoint wait (and are logged once).
        self.assertEqual(c.owner[NAO_A], "w0")
        self.assertIn(NAO_A, c.unhosted_logged)


class LeaseHoldTest(QuietTest):
    def test_exit_waits_for_handoffs_then_holds_every_worker(self) -> None:
        c = make("--exit-drain-s", "2", "--exit-hold-ack-s", "0")
        w0 = add_worker(c, "w0", "sm00", "amd64", 2.5)
        w1 = add_worker(c, "w1", "qc04", "arm64", 2.0)
        c.migrating[FLY_N] = {"src": "w0", "dst": "w1"}

        async def go() -> tuple[list[str], float]:
            asyncio.get_running_loop().call_later(0.2, c.migrating.clear)
            t0 = time.monotonic()
            inflight = await c.prepare_exit()
            return inflight, time.monotonic() - t0

        inflight, waited = asyncio.run(go())
        self.assertEqual(inflight, [])
        self.assertGreaterEqual(waited, 0.15)
        self.assertTrue(c.stopping)
        for writer in (w0, w1):
            self.assertEqual(writer.sent[-1], {"type": "hold", "s": 30.0})

    def test_exit_drain_runs_out_and_reports_bodies_in_flight(self) -> None:
        c = make("--exit-drain-s", "0.1", "--exit-hold-ack-s", "0")
        w0 = add_worker(c, "w0", "sm00", "amd64", 2.5)
        c.migrating[FLY_N] = {"src": "w0", "dst": "w1"}
        self.assertEqual(asyncio.run(c.prepare_exit()), [FLY_N])
        self.assertEqual(w0.types(), ["hold"])

    def test_exit_waits_for_every_worker_to_acknowledge_the_hold(self) -> None:
        c = make("--exit-drain-s", "0", "--exit-hold-ack-s", "5")
        add_worker(c, "w0", "sm00", "amd64", 2.5)
        add_worker(c, "w1", "qc04", "arm64", 2.0)
        seen = record_events(c)

        async def go() -> float:
            loop = asyncio.get_running_loop()
            for delay, wid in ((0.1, "w0"), (0.2, "w1")):
                loop.call_later(delay, setattr, c.workers[wid], "hold_acked", True)
            t0 = time.monotonic()
            await c.prepare_exit()
            return time.monotonic() - t0

        waited = asyncio.run(go())
        self.assertGreaterEqual(waited, 0.15)
        self.assertLess(waited, 2.0)  # did not sit out the 5 s
        hold = next(e for e in seen if e["ev"] == "exit_hold")
        self.assertEqual(hold["acked"], ["w0", "w1"])

    def test_exit_gives_up_on_a_worker_that_never_acknowledges(self) -> None:
        c = make("--exit-drain-s", "0", "--exit-hold-ack-s", "0.3")
        add_worker(c, "w0", "sm00", "amd64", 2.5)
        add_worker(c, "w1", "qc04", "arm64", 2.0)  # an agent without hold_ack
        seen = record_events(c)

        async def go() -> float:
            asyncio.get_running_loop().call_later(0.05, setattr, c.workers["w0"], "hold_acked", True)
            t0 = time.monotonic()
            await c.prepare_exit()
            return time.monotonic() - t0

        self.assertGreaterEqual(asyncio.run(go()), 0.25)
        hold = next(e for e in seen if e["ev"] == "exit_hold")
        self.assertEqual((hold["workers"], hold["acked"]), (["w0", "w1"], ["w0"]))

    def test_hold_ack_message_marks_the_worker(self) -> None:
        c = make()

        async def go() -> co.Worker:
            link = LiveLink(c)
            await link.send({"type": "hello", "worker": "w1", "host": "qc04", "basic_ms": 8,
                             "agent_ms": 32, "own_applied": False, "t_ms": 0.0})
            w = c.workers["w1"]
            self.assertFalse(w.hold_acked)
            await link.send({"type": "hold_ack", "s": 30})
            await link.close()
            return w

        self.assertTrue(asyncio.run(go()).hold_acked)

    def test_no_hold_when_disabled(self) -> None:
        c = make("--exit-hold-s", "0", "--exit-drain-s", "0")
        w0 = add_worker(c, "w0", "sm00", "amd64", 2.5)
        asyncio.run(c.prepare_exit())
        self.assertEqual(w0.types(), [])

    def test_grace_must_outlast_the_hold(self) -> None:
        args = co.build_parser().parse_args(["--config", "x", "--exit-hold-s", "100"])
        with self.assertRaises(SystemExit):
            co.validate_args(args)
        co.validate_args(co.build_parser().parse_args(["--config", "x"]))

    def test_stopping_freezes_adoption(self) -> None:
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        writer = add_worker(c, "w1", "qc04", "arm64", 2.0)
        c.checkpoints[FLY_N] = (1.0, "Robot { }")
        c.stopping = True
        c.adopt_unhosted(time.monotonic() + 1)
        self.assertEqual(writer.types(), [])

    def run_session(self, c: co.Coordinator, lines: list[dict]) -> FakeWriter:
        return run_session(c, lines)

    def test_restarted_coordinator_resumes_held_workers(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = f"{d}/coordinator-state.json"
            old = make("--state-file", path)
            old.owner[FLY_N] = "w1"
            old.checkpoints[FLY_N] = (5000.0, "Robot { }")
            old.save_state_now()
            new = make("--state-file", path)
            hello = {"type": "hello", "worker": "w1", "host": "qc04", "own_applied": True,
                     "t_ms": 5000.0}
            state = {"type": "state", "t_ms": 5032.0, "own_applied": True,
                     "ents": {FLY_N: {"p": [-5, 5, 0.1], "v": [0, 0, 0]}}}
            writer = self.run_session(new, [hello, state])
            self.assertNotIn("own", writer.types())  # it keeps what it holds
            self.assertNotIn("adopt", writer.types())  # nothing is re-imported
            self.assertEqual(new.owner[FLY_N], "w1")
            self.assertNotIn(FLY_N, new.restore)
            # Its first gate comes from the clock in its hello.
            gates = [m["t_ms"] for m in writer.sent if m["type"] == "gate"]
            self.assertEqual(gates[0], 5064.0)

    def test_two_resumed_copies_first_claim_wins(self) -> None:
        c = make()
        add_worker(c, "w0", "sm00", "amd64", 2.5)
        c.workers["w0"].last_ents = {FLY_N}
        c.owner[FLY_N] = "w0"
        hello = {"type": "hello", "worker": "w1", "host": "qc04", "own_applied": True, "t_ms": 64.0}
        state = {"type": "state", "t_ms": 96.0, "own_applied": True,
                 "ents": {FLY_N: {"p": [-5, 5, 0.1], "v": [0, 0, 0]},
                          BALL: {"p": [5, -5, 0.1], "v": [0, 0, 0]}}}
        writer = self.run_session(c, [hello, state])
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertEqual(c.owner[BALL], "w1")
        own = [m for m in writer.sent if m["type"] == "own"]
        self.assertEqual(own, [{"type": "own", "names": [BALL]}])  # it drops its FLY_N copy


class ClockOffsetTest(QuietTest):
    """A restarted (fresh) Webots starts its clock at 0 while the world is
    hours on; in real-time mode it never catches up. It gets a clock offset
    instead of dragging the world's window base back."""

    def world_at_one_hour(self) -> tuple[co.Coordinator, FakeWriter]:
        c = make()
        place(c, SPREAD)
        w0 = add_worker(c, "w0", "qc03", "arm64", 1.8)
        c.workers["w0"].t_ms = HOUR_MS
        c.push_gates()
        return c, w0

    def hello(self, wid: str, t_ms: float, pid: int, own_applied: bool = False) -> dict:
        return {"type": "hello", "worker": wid, "host": "qc04", "arch": "arm64", "basic_ms": 8,
                "agent_ms": 32, "webots_pid": pid, "own_applied": own_applied, "t_ms": t_ms}

    def test_fresh_worker_joining_far_behind_does_not_stall_the_world(self) -> None:
        c, w0 = self.world_at_one_hour()
        self.assertEqual(last_gate(w0), HOUR_MS + 64)

        async def go() -> None:
            link = LiveLink(c)
            await link.send(self.hello("w1", 0.0, 4242))
            w1 = c.workers["w1"]
            self.assertEqual(w1.offset_ms, HOUR_MS)
            self.assertTrue(w1.aligning)
            self.assertEqual(last_gate(w0), HOUR_MS + 64)  # w0's gate did not drop
            # The world goes on while w1 starts; it stays out of the window.
            c.workers["w0"].t_ms = HOUR_MS + 500
            c.push_gates()
            self.assertEqual(last_gate(w0), HOUR_MS + 564)
            # Its first report, 300 ms into its own clock: offset again by
            # the 200 ms it fell behind while starting, then in the window.
            await link.send({"type": "state", "t_ms": 300.0, "own_applied": True, "ents": {}})
            self.assertFalse(w1.aligning)
            self.assertEqual(w1.offset_ms, HOUR_MS + 200)
            self.assertEqual(w1.t_ms, HOUR_MS + 500)
            self.assertEqual(last_gate(w0), HOUR_MS + 564)
            self.assertEqual(link.gates()[-1], 364.0)  # its gate, in its own clock
            # Both advance together from here.
            c.workers["w0"].t_ms = HOUR_MS + 532
            await link.send({"type": "state", "t_ms": 340.0, "own_applied": True, "ents": {}})
            self.assertEqual(last_gate(w0), HOUR_MS + 596)
            await link.close()

        asyncio.run(go())

    def test_small_lag_keeps_offset_zero(self) -> None:
        c = make()
        add_worker(c, "w0", "qc03", "arm64", 1.8)
        c.workers["w0"].t_ms = 5000.0
        c.push_gates()

        async def go() -> None:
            link = LiveLink(c)
            await link.send(self.hello("w1", 0.0, 4242))
            self.assertEqual(c.workers["w1"].offset_ms, 0.0)  # within --align-ms: the world waits
            await link.close()

        asyncio.run(go())

    def test_aligned_worker_takes_a_handoff_with_matching_timestamps(self) -> None:
        c, w0 = self.world_at_one_hour()
        c.owner[FLY_N] = "w0"
        seen = record_events(c)

        async def go() -> None:
            link = LiveLink(c)
            await link.send(self.hello("w1", 0.0, 4242),
                            {"type": "state", "t_ms": 0.0, "own_applied": True, "ents": {}})
            w1 = c.workers["w1"]
            self.assertEqual(w1.offset_ms, HOUR_MS)
            c.workers["w0"].t_ms = HOUR_MS + 32
            c.start_migration(FLY_N, "w0", "w1", "test")
            self.assertEqual(w0.sent[-1]["type"], "release")
            c.on_exported(c.workers["w0"], {"type": "exported", "name": FLY_N, "wbt": "Robot { }",
                                            "t_ms": HOUR_MS + 32, "pos": [-5, 5, 0.1]})
            self.assertEqual(c.checkpoints[FLY_N], (HOUR_MS + 32, "Robot { }"))
            self.assertEqual(link.writer.sent[-1]["type"], "adopt")
            await link.send({"type": "adopted", "name": FLY_N, "t_ms": 32.0, "pos": [-5, 5, 0.1]},
                            {"type": "checkpoint", "t_ms": 64.0, "states": {FLY_N: "Robot { moved }"}})
            self.assertEqual(c.owner[FLY_N], "w1")
            done = next(e for e in seen if e["ev"] == "migrate_done")
            self.assertEqual(done["t_export_ms"], HOUR_MS + 32)
            self.assertEqual(done["t_adopt_ms"], HOUR_MS + 32)
            self.assertEqual(c.checkpoints[FLY_N], (HOUR_MS + 64, "Robot { moved }"))
            await link.close()

        asyncio.run(go())

    def test_coordinator_restart_keeps_a_resumed_workers_offset(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = f"{d}/coordinator-state.json"
            old = make("--state-file", path)
            add_worker(old, "w0", "qc03", "arm64", 1.8)
            add_worker(old, "w1", "qc04", "arm64", 1.8)
            old.workers["w0"].t_ms = HOUR_MS + 5000
            old.workers["w0"].webots_pid = 1111
            w1 = old.workers["w1"]
            w1.webots_pid, w1.offset_ms, w1.t_ms = 4242, HOUR_MS, HOUR_MS + 5000
            old.owner[FLY_N] = "w1"
            old.checkpoints[FLY_N] = (HOUR_MS + 4000, "Robot { }")
            old.push_gates()
            old.save_state_now()

            new = make("--state-file", path)
            self.assertEqual(new.world_floor_ms, HOUR_MS + 5000)

            async def go() -> None:
                link = LiveLink(new)
                # Same Webots (pid), its clock went on: the offset is kept.
                await link.send(self.hello("w1", 5010.0, 4242, own_applied=True))
                self.assertEqual(new.workers["w1"].offset_ms, HOUR_MS)
                self.assertEqual(new.workers["w1"].t_ms, HOUR_MS + 5010)
                self.assertEqual(link.gates()[-1], 5074.0)  # its own clock
                await link.send({"type": "state", "t_ms": 5042.0, "own_applied": True,
                                 "ents": {FLY_N: {"p": [-5, 5, 0.1], "v": [0, 0, 0]}}})
                self.assertEqual(new.owner[FLY_N], "w1")
                self.assertNotIn("adopt", link.writer.types())
                # A fresh w0 (new pid, clock at 0) joins the saved world clock.
                fresh = LiveLink(new)
                await fresh.send(self.hello("w0", 0.0, 2222))
                self.assertGreaterEqual(new.workers["w0"].offset_ms, HOUR_MS + 5000)
                self.assertEqual(link.gates()[-1], 5106.0)  # w1 is not held back
                await fresh.close()
                await link.close()

            asyncio.run(go())

    def test_restart_while_aligning_re_aligns_at_the_first_report(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = f"{d}/coordinator-state.json"
            old = make("--state-file", path)
            add_worker(old, "w0", "qc03", "arm64", 1.8)
            old.workers["w0"].t_ms, old.workers["w0"].webots_pid = 2 * HOUR_MS, 1111
            old.push_gates()

            async def first() -> None:
                link = LiveLink(old)
                await link.send(self.hello("w5", 0.0, 4242))  # loading: no report yet
                old.workers["w0"].t_ms = 2 * HOUR_MS + 20_000
                old.push_gates()
                old.save_state_now()
                await link.close()

            asyncio.run(first())
            new = make("--state-file", path)

            async def second() -> None:
                l0, l5 = LiveLink(new), LiveLink(new)
                await l0.send(self.hello("w0", 2 * HOUR_MS + 20_010, 1111))
                await l5.send(self.hello("w5", 40.0, 4242))
                self.assertTrue(new.workers["w5"].aligning)
                self.assertEqual(last_gate(l0.writer), 2 * HOUR_MS + 20_074)  # not dragged back 20 s
                await l5.send({"type": "state", "t_ms": 72.0, "own_applied": True, "ents": {}})
                self.assertGreaterEqual(new.workers["w5"].t_ms, 2 * HOUR_MS + 20_000)
                await l0.close()
                await l5.close()

            asyncio.run(second())

    def test_restarted_webots_with_the_same_id_is_not_given_the_old_offset(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = f"{d}/coordinator-state.json"
            old = make("--state-file", path)
            add_worker(old, "w1", "qc04", "arm64", 1.8)
            w1 = old.workers["w1"]
            w1.webots_pid, w1.offset_ms, w1.t_ms = 4242, 1000.0, HOUR_MS
            old.push_gates()
            old.save_state_now()
            new = make("--state-file", path)

            async def go() -> None:
                link = LiveLink(new)
                await link.send(self.hello("w1", 0.0, 4242))  # pid reused, but the clock went back
                self.assertEqual(new.workers["w1"].offset_ms, HOUR_MS)
                await link.close()

            asyncio.run(go())


class MigrationAbortTest(QuietTest):
    """A handoff that cannot finish must not block every later one, and its
    body must end up with exactly one worker."""

    def two_workers(self, *argv: str) -> tuple[co.Coordinator, FakeWriter, FakeWriter]:
        c = make(*argv)
        place(c, SPREAD)
        w0 = add_worker(c, "w0", "qc03", "arm64", 1.8)
        w1 = add_worker(c, "w1", "qc04", "arm64", 1.8)
        c.workers["w0"].last_ents = {FLY_N}
        c.checkpoints[FLY_N] = (900.0, "Robot { old }")
        return c, w0, w1

    def test_export_error_aborts_and_the_body_stays_with_its_source(self) -> None:
        c, w0, _w1 = self.two_workers()
        seen = record_events(c)
        c.start_migration(FLY_N, "w0", "w1", "test")
        c.on_exported(c.workers["w0"], {"type": "exported", "name": FLY_N, "error": "busy"})
        self.assertEqual(c.migrating, {})
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertEqual([e["why"] for e in seen if e["ev"] == "migrate_abort"], ["export error: busy"])
        c.start_migration(NAO_B, "w0", "w1", "test")  # the next handoff can start
        self.assertIn(NAO_B, c.migrating)

    def test_not_owned_export_makes_the_body_unhosted_and_it_is_adopted(self) -> None:
        c, _w0, w1 = self.two_workers("--startup-grace-s", "0")
        c.workers["w0"].last_ents = set()  # the source really does not hold it
        c.start_migration(FLY_N, "w0", "w1", "test")
        c.on_exported(c.workers["w0"], {"type": "exported", "name": FLY_N, "error": "not owned"})
        self.assertEqual(c.migrating, {})
        self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
        c.adopt_unhosted(time.monotonic() + 1)
        self.assertIn(c.owner[FLY_N], {"w0", "w1"})
        self.assertIn(FLY_N, c.pending_adopt)

    def test_unanswered_release_times_out(self) -> None:
        c, _w0, _w1 = self.two_workers("--migrate-timeout-s", "5")
        c.start_migration(FLY_N, "w0", "w1", "test")
        c.migrating[FLY_N]["wall0"] -= 6.0
        c.progress_migrations()
        self.assertEqual(c.migrating, {})
        self.assertEqual(c.owner[FLY_N], "w0")

    def test_exported_body_is_not_timed_out_while_its_destination_lives(self) -> None:
        c, _w0, _w1 = self.two_workers("--migrate-timeout-s", "5")
        c.start_migration(FLY_N, "w0", "w1", "test")
        c.on_exported(c.workers["w0"], {"type": "exported", "name": FLY_N, "wbt": "Robot { new }",
                                        "t_ms": 1000.0})
        c.migrating[FLY_N]["wall0"] -= 60.0
        c.workers["w0"].alive = False  # the source no longer matters either
        c.progress_migrations()
        self.assertIn(FLY_N, c.migrating)

    def test_destination_dying_during_import_recovers_from_the_export(self) -> None:
        c, _w0, _w1 = self.two_workers()
        w2 = add_worker(c, "w2", "qc05", "arm64", 1.8)
        c.start_migration(FLY_N, "w0", "w1", "test")
        c.on_exported(c.workers["w0"], {"type": "exported", "name": FLY_N, "wbt": "Robot { new }",
                                        "t_ms": 1000.0})
        c.workers["w1"].alive = False
        c.progress_migrations()
        self.assertEqual(c.owner[FLY_N], "w1")  # the body went down with the destination
        c.workers["w1"].fenced = True
        c.reap()
        self.assertIn(c.owner[FLY_N], {"w0", "w2"})
        adopts = [m for m in _w0.sent + w2.sent if m["type"] == "adopt"]
        self.assertEqual(adopts[-1]["wbt"], "Robot { new }")

    def test_an_unhosted_body_does_not_block_other_handoffs(self) -> None:
        c, _w0, _w1 = self.two_workers()
        now = time.monotonic()
        c.owner[FLY_N] = co.UNHOSTED
        c.unit_targets[FLY_N] = ("w1", now, "balance")
        c.unit_targets[FLY_S] = ("w1", now, "balance")
        c.replicas["w1"] = {FLY_N, FLY_S}
        self.assertEqual(c.start_next_handoff(now), FLY_S)

    def test_late_export_puts_the_body_back_on_its_source(self) -> None:
        c, w0, _w1 = self.two_workers("--migrate-timeout-s", "5")
        c.start_migration(FLY_N, "w0", "w1", "test")
        c.migrating[FLY_N]["wall0"] -= 6.0
        c.progress_migrations()
        c.on_exported(c.workers["w0"], {"type": "exported", "name": FLY_N, "wbt": "Robot { late }",
                                        "t_ms": 2000.0})
        self.assertEqual(w0.sent[-1]["type"], "adopt")
        self.assertEqual(w0.sent[-1]["wbt"], "Robot { late }")
        self.assertEqual(c.owner[FLY_N], "w0")

    def test_swap_without_replica_or_checkpoint_returns_to_the_source(self) -> None:
        c, w0, _w1 = self.two_workers()
        c.checkpoints.clear()
        c.replicas["w1"] = {FLY_N}
        c.start_migration(FLY_N, "w0", "w1", "test")
        c.on_exported(c.workers["w0"], {"type": "exported", "name": FLY_N, "state": SWAP_STATE,
                                        "t_ms": 1000.0})
        c.on_adopted(c.workers["w1"], {"type": "adopted", "name": FLY_N, "error": "no replica"})
        self.assertEqual(c.migrating, {})
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertEqual(w0.sent[-1], {"type": "swap_in", "name": FLY_N, "state": SWAP_STATE,
                                       "tag": "abort_restore"})


class ResumeUnclaimedTest(QuietTest):
    """A resumed worker that no longer holds a body the saved owner map
    gives it: the body must be re-created, not silently lost."""

    def test_unclaimed_body_is_unhosted_then_adopted(self) -> None:
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        writer = add_worker(c, "w0", "qc03", "arm64", 1.8)
        c.workers["w0"].resuming = True
        c.checkpoints = {n: (1.0, f"Robot {{ {n} }}") for n in c.owner}
        c.claim_resumed(c.workers["w0"], {NAO_A, NAO_B, FLY_S, BALL})
        self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
        c.adopt_unhosted(time.monotonic() + 1)
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertEqual([m["name"] for m in writer.sent if m["type"] == "adopt"], [FLY_N])

    def test_a_later_resumed_worker_holding_it_claims_it_first(self) -> None:
        c = make()  # default grace: no adoption yet
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 1.8)
        c.workers["w0"].resuming = True
        c.claim_resumed(c.workers["w0"], {NAO_A, NAO_B, FLY_S, BALL})
        self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
        c.adopt_unhosted(time.monotonic())
        self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
        add_worker(c, "w1", "qc04", "arm64", 1.8)
        c.workers["w1"].resuming = True
        c.claim_resumed(c.workers["w1"], {FLY_N})  # a handoff cut short by the restart
        self.assertEqual(c.owner[FLY_N], "w1")


class DuplicateGuardTest(QuietTest):
    """An unhosted body (owner "-") that a live worker reports is its own,
    and no path imports a second copy of it."""

    def resumed(self, *argv: str) -> co.Coordinator:
        c = make(*argv)
        place(c, SPREAD)
        c.checkpoints = {n: (900.0, "Robot { }") for n in c.owner}
        return c

    @staticmethod
    def hello(wid: str, pid: int) -> dict:
        return {"type": "hello", "worker": wid, "host": "qc04", "basic_ms": 8, "agent_ms": 32,
                "webots_pid": pid, "own_applied": True, "t_ms": 1000.0}

    @staticmethod
    def state(t: float, names: list[str]) -> dict:
        return {"type": "state", "t_ms": t, "own_applied": True,
                "ents": {n: {"p": SPREAD[n], "v": [0, 0, 0]} for n in names}}

    def test_handoff_cut_short_by_a_restart_lands_late_without_a_copy(self) -> None:
        # Probe A: the drain ran out with FLY_N on its way from w0 to w1. After
        # the restart w0 no longer holds it (unhosted); w1's import lands after
        # w1's first report.
        c = self.resumed("--startup-grace-s", "0")
        seen = record_events(c)
        others = [n for n in c.owner if n != FLY_N]

        async def go() -> None:
            l0, l1 = LiveLink(c), LiveLink(c)
            await l0.send(self.hello("w0", 101), self.state(1032.0, others))
            self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
            await l1.send(self.hello("w1", 102), self.state(1032.0, []))
            await l1.send(self.state(1064.0, [FLY_N]))
            self.assertEqual(c.owner[FLY_N], "w1")
            c.adopt_unhosted(time.monotonic() + 1)
            self.assertEqual(c.pending_adopt, {})
            await l0.close()
            await l1.close()

        asyncio.run(go())
        names = [e["ev"] for e in seen]
        self.assertIn("body_found", names)
        self.assertNotIn("duplicate_body", names)
        self.assertNotIn("adopt_unhosted", names)

    def test_late_import_before_the_sources_claim_wins(self) -> None:
        c = self.resumed()
        c.owner[FLY_N] = "w0"

        async def go() -> None:
            l0, l1 = LiveLink(c), LiveLink(c)
            await l0.send(self.hello("w0", 101))  # w0 back, not reported yet
            await l1.send(self.hello("w1", 102), self.state(1032.0, [FLY_N]))
            self.assertEqual(c.owner[FLY_N], "w1")
            await l0.send(self.state(1032.0, [n for n in c.owner if n != FLY_N]))
            self.assertEqual(c.owner[FLY_N], "w1")
            await l0.close()
            await l1.close()

        asyncio.run(go())

    def test_cancelled_import_elsewhere_is_removed_when_it_lands(self) -> None:
        c = self.resumed("--startup-grace-s", "0")
        w2 = add_worker(c, "w2", "qc05", "arm64", 1.8)
        c.owner[FLY_N] = co.UNHOSTED
        c.adopt_from_checkpoint(FLY_N, "w2", "adopt_unhosted")  # sent before w1's report

        async def go() -> None:
            l1 = LiveLink(c)
            await l1.send(self.hello("w1", 102), self.state(1032.0, [FLY_N]))
            self.assertEqual(c.owner[FLY_N], "w1")
            self.assertNotIn(FLY_N, c.pending_adopt)
            await l1.close()

        asyncio.run(go())
        c.workers["w1"].alive = True  # the link closing above is not the point here
        c.on_adopted(c.workers["w2"], {"type": "adopted", "name": FLY_N, "t_ms": 1100.0})
        self.assertEqual(c.owner[FLY_N], "w1")
        self.assertEqual(w2.sent[-1], {"type": "release", "name": FLY_N, "tag": "drop"})

    def test_stale_release_answers_never_import_a_body_twice(self) -> None:
        # Probe E: a release times out, the body is handed off again from the
        # same source, the first release's late export arrives and then the
        # second release's "not owned".
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 1.8)
        add_worker(c, "w1", "qc04", "arm64", 1.8)
        w2 = add_worker(c, "w2", "qc05", "arm64", 1.8)
        c.checkpoints = {n: (900.0, "Robot { }") for n in c.owner}
        src = c.workers["w0"]
        src.last_ents = set(c.owner)
        seen = record_events(c)
        c.start_migration(FLY_N, "w0", "w1", "t1")
        c.abort_migration(FLY_N, "timeout")
        c.start_migration(FLY_N, "w0", "w2", "t2")
        c.on_exported(src, {"type": "exported", "name": FLY_N, "wbt": "Robot { }", "t_ms": 1100.0})
        src.last_ents = set(c.owner) - {FLY_N}
        c.on_exported(src, {"type": "exported", "name": FLY_N, "error": "not owned"})
        self.assertEqual(c.migrating[FLY_N]["dst"], "w2")  # the handoff goes on
        c.adopt_unhosted(time.monotonic() + 1)
        c.on_adopted(c.workers["w2"], {"type": "adopted", "name": FLY_N, "t_ms": 1150.0})
        self.assertEqual(c.owner[FLY_N], "w2")
        self.assertEqual([m["type"] for m in w2.sent if m["type"] == "adopt"], ["adopt"])
        names = [e["ev"] for e in seen]
        self.assertNotIn("body_lost", names)
        self.assertNotIn("adopt_unhosted", names)

    def test_first_live_copy_wins_over_a_pending_import(self) -> None:
        c = make()
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 1.8)
        add_worker(c, "w1", "qc04", "arm64", 1.8)
        w0, w1 = c.workers["w0"], c.workers["w1"]
        c.checkpoints[FLY_N] = (900.0, "Robot { }")
        c.owner[FLY_N] = co.UNHOSTED
        c.adopt_from_checkpoint(FLY_N, "w1", "adopt_unhosted")
        # w0's copy lands first, though nobody asked it now: it keeps the
        # body, and w1's import, not landed yet, is cancelled.
        c.on_adopted(w0, {"type": "adopted", "name": FLY_N, "t_ms": 1.0})
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertNotIn(FLY_N, c.pending_adopt)
        self.assertNotIn({"type": "release", "name": FLY_N, "tag": "drop"}, w0.writer.sent)
        # w1's import lands anyway: the second copy is dropped, and its
        # answer imports nothing back while w0 holds the body.
        c.on_adopted(w1, {"type": "adopted", "name": FLY_N, "t_ms": 2.0})
        self.assertEqual(w1.writer.sent[-1], {"type": "release", "name": FLY_N, "tag": "drop"})
        self.assertEqual(c.owner[FLY_N], "w0")
        c.on_exported(w1, {"type": "exported", "name": FLY_N, "wbt": "Robot { }", "t_ms": 3.0, "tag": "drop"})
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertNotIn(FLY_N, c.pending_adopt)
        self.assertEqual(c.dropping, {})
        # A worker asked to import a body it already holds answers
        # "already": that pops its own pending adoption.
        c.adopt_from_checkpoint(FLY_N, "w0", "restore")
        c.on_adopted(w0, {"type": "adopted", "name": FLY_N, "mode": "already", "t_ms": 4.0})
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertNotIn(FLY_N, c.pending_adopt)

    def test_a_dropped_copy_that_was_the_last_one_is_imported_back(self) -> None:
        c = make()
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 1.8)
        add_worker(c, "w1", "qc04", "arm64", 1.8)
        w0, w1 = c.workers["w0"], c.workers["w1"]
        c.owner[FLY_N] = "w0"
        w0.last_ents = {FLY_N}
        c.on_adopted(w1, {"type": "adopted", "name": FLY_N, "t_ms": 1.0})  # a stale import
        self.assertEqual(w1.writer.sent[-1], {"type": "release", "name": FLY_N, "tag": "drop"})
        # w0 dies before the drop is answered; w1's copy, being dropped, is
        # no holder, so the body is unhosted, not given to w1.
        w0.alive = False
        c.lost_body(FLY_N, "test")
        self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
        c.on_exported(w1, {"type": "exported", "name": FLY_N, "wbt": "Robot { x }", "t_ms": 2.0, "tag": "drop"})
        self.assertEqual(c.owner[FLY_N], "w1")
        self.assertEqual(c.pending_adopt[FLY_N][0], "w1")
        self.assertEqual(w1.writer.sent[-1], {"type": "adopt", "name": FLY_N, "wbt": "Robot { x }",
                                              "tag": "drop_restore"})


class SimWorker(LiveLink):
    """A worker model in the controller's order, on the real handler: a
    release is answered at once (export and remove); each step imports one
    queued body, replies "adopted" ("already" if it holds it), then
    reports its state."""

    def __init__(self, c: co.Coordinator, wid: str, owned: set[str], resuming: bool = False,
                 proto: int = co.PROTOCOL) -> None:
        super().__init__(c)
        self.wid, self.owned, self.ops, self.t, self.read = wid, set(owned), [], 1000.0, 0
        hello = {"type": "hello", "worker": wid, "host": f"h{wid}", "basic_ms": 8, "agent_ms": 32,
                 "webots_pid": 1000 + int(wid[1:]), "arch": "arm64", "own_applied": resuming,
                 "t_ms": self.t}
        if proto >= 2:
            hello["proto"] = proto  # a protocol 1 worker names none
        self.feed(hello)

    def feed(self, msg: dict) -> None:
        self.reader.feed_data((json.dumps(msg) + "\n").encode())

    def state(self) -> None:
        self.t += 32.0
        self.feed({"type": "state", "t_ms": self.t, "pace": 1.0, "own_applied": True,
                   "ents": {n: {"p": SPREAD.get(n, [0, 0, 0]), "v": [0, 0, 0]} for n in self.owned}})

    def step(self) -> None:
        new, self.read = self.writer.sent[self.read:], len(self.writer.sent)
        for m in new:
            if m["type"] == "adopt":
                self.ops.append(m)
            elif m["type"] == "release" and m.get("mode") != "swap":
                if m["name"] in self.owned:
                    self.owned.discard(m["name"])
                    self.feed({"type": "exported", "name": m["name"], "wbt": "Robot { }", "t_ms": self.t,
                               "tag": m.get("tag")})
                else:
                    self.feed({"type": "exported", "name": m["name"], "error": "not owned",
                               "tag": m.get("tag")})
        if self.ops:
            m = self.ops.pop(0)
            mode = "already" if m["name"] in self.owned else "import"
            self.owned.add(m["name"])
            self.feed({"type": "adopted", "name": m["name"], "t_ms": self.t, "mode": mode,
                       "tag": m.get("tag")})
        self.state()


async def settle() -> None:
    for _ in range(10):
        await asyncio.sleep(0)


class CopyCountTest(QuietTest):
    """Through the real handler: once a body has a copy it never has none,
    and a second copy lasts one step at most (the race between a drop and
    the dropped worker's next report). Workers of the current protocol
    here; CopyCountProtocol1Test runs the same with protocol 1 workers (a
    rollout that deployed the coordinator first)."""

    PROTO = co.PROTOCOL

    async def rounds(self, ws: list[SimWorker], n: int) -> list[list[str]]:
        trace = []
        for _ in range(n):
            for w in ws:
                w.step()
            await settle()
            trace.append(sorted(w.wid for w in ws if FLY_N in w.owned))
        return trace

    def check(self, c: co.Coordinator, trace: list[list[str]], seen: list[dict]) -> None:
        first = next(i for i, t in enumerate(trace) if t)
        self.assertTrue(all(trace[first:]), trace)
        self.assertLessEqual(sum(len(t) > 1 for t in trace), 1, trace)
        self.assertEqual(len(trace[-1]), 1, trace)
        self.assertEqual(c.owner[FLY_N], trace[-1][0])
        self.assertNotIn(FLY_N, c.pending_adopt)
        self.assertEqual(c.dropping, {})
        names = [e["ev"] for e in seen]
        self.assertNotIn("duplicate_body", names)
        self.assertNotIn("drop_restore", names)

    def world(self) -> tuple[co.Coordinator, list[dict]]:
        c = make()
        place(c, SPREAD)
        c.checkpoints = {n: (900.0, "Robot { }") for n in c.owner}
        c.restore = set()
        return c, record_events(c)

    def test_a_late_import_lands_with_the_recovery_import(self) -> None:
        # Probe A3: after a restart nobody holds FLY_N, so it is imported on
        # w0 (w1 is drained); the import queued on w1 before the restart
        # lands in the same step.
        for w1_first in (True, False):
            with self.subTest(w1_first=w1_first):
                c, seen = self.world()

                async def go() -> list[list[str]]:
                    w0 = SimWorker(c, "w0", set(c.owner) - {FLY_N}, resuming=True, proto=self.PROTO)
                    w1 = SimWorker(c, "w1", set(), resuming=True, proto=self.PROTO)
                    await settle()
                    w0.state()
                    w1.state()
                    await settle()
                    c.workers["w1"].drained = True
                    c.t0 -= 10_000
                    c.adopt_unhosted(time.monotonic())
                    self.assertEqual(c.pending_adopt[FLY_N][0], "w0")
                    self.assertEqual(c.workers["w0"].proto, self.PROTO)
                    w1.ops.append({"type": "adopt", "name": FLY_N, "tag": "old"})
                    return await self.rounds([w1, w0] if w1_first else [w0, w1], 6)

                self.check(c, asyncio.run(go()), seen)

    def test_an_unrequested_import_while_another_is_pending(self) -> None:
        for stale_first in (True, False):
            with self.subTest(stale_first=stale_first):
                c, seen = self.world()

                async def go() -> list[list[str]]:
                    w0 = SimWorker(c, "w0", set(c.owner) - {FLY_N}, proto=self.PROTO)
                    w1, w2 = (SimWorker(c, "w1", set(), proto=self.PROTO),
                              SimWorker(c, "w2", set(), proto=self.PROTO))
                    await settle()
                    for w in (w0, w1, w2):
                        w.step()
                    await settle()
                    c.owner[FLY_N] = "w2"
                    c.pending_adopt[FLY_N] = ("w2", time.monotonic())
                    w2.ops.append({"type": "adopt", "name": FLY_N, "tag": "recover"})
                    w1.ops.append({"type": "adopt", "name": FLY_N, "tag": "stale"})
                    return await self.rounds([w0, w1, w2] if stale_first else [w0, w2, w1], 6)

                self.check(c, asyncio.run(go()), seen)


def webots_dummy() -> subprocess.Popen:
    """A process that looks like a worker's Webots (its command line names
    it), in its own session and process group, as the launcher gives each
    worker. It is Python sleeping with a "webots-dummy" argument rather than
    `sleep` under a spoofed argv[0]: a multi-call `sleep` earlier on PATH can
    exit at once on an unknown name, and the coordinator then refuses it as
    "not a Webots process" (seen on the hosted CI runner). Returns once
    /proc shows the command line."""
    proc = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(120)", "webots-dummy"],
                            start_new_session=True, stdin=subprocess.DEVNULL,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        try:
            with open(f"/proc/{proc.pid}/cmdline", "rb") as f:
                if b"webots-dummy" in f.read():
                    return proc
        except OSError:
            pass
        time.sleep(0.01)
    proc.kill()
    proc.wait()
    raise AssertionError("the webots dummy did not start")



class CopyCountProtocol1Test(CopyCountTest):
    """CopyCountTest with protocol 1 workers (round-5 review): recovery falls
    back to them when no protocol 2 worker is eligible."""

    PROTO = 1

class PlannedExitEndToEndTest(unittest.TestCase):
    """The real coordinator process, a socket client acting as a worker on
    the same host, and SIGTERM: the planned exit must leave the worker's
    Webots running (finding: asyncio.run's teardown fenced it)."""

    def test_sigterm_holds_and_never_kills_a_local_worker(self) -> None:
        here = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as d:
            cfg = {"cells": CFG["cells"], "cell_worker": {"west": "w0", "east": "w0"},
                   "initial_owner": {FLY_N: "w0"}}
            Path(d, "cfg.json").write_text(json.dumps(cfg))
            with socket.socket() as s:
                s.bind(("127.0.0.1", 0))
                port = s.getsockname()[1]
            dummy = webots_dummy()
            coord = subprocess.Popen(
                [sys.executable, str(here / "coordinator.py"), "--config", f"{d}/cfg.json",
                 "--listen", f"127.0.0.1:{port}", "--status-listen", "", "--state-file",
                 f"{d}/state.json", "--events", f"{d}/events.jsonl", "--exit-drain-s", "0.3",
                 "--exit-hold-s", "30", "--startup-grace-s", "100", "--checkpoint-s", "0.2"],
                cwd=str(here), stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL)
            sock = None
            try:
                for _ in range(100):
                    try:
                        sock = socket.create_connection(("127.0.0.1", port), timeout=1)
                        break
                    except OSError:
                        time.sleep(0.05)
                assert sock is not None, "coordinator did not listen"
                got: list[dict] = []

                def read() -> None:
                    buf = b""
                    while True:
                        try:
                            chunk = sock.recv(1 << 16)
                        except OSError:
                            return
                        if not chunk:
                            return
                        buf += chunk
                        while b"\n" in buf:
                            line, buf = buf.split(b"\n", 1)
                            msg = json.loads(line)
                            got.append(msg)
                            if msg.get("type") == "hold":  # as the agent answers
                                sock.sendall(b'{"type":"hold_ack","s":30}\n')

                threading.Thread(target=read, daemon=True).start()

                def send(msg: dict) -> None:
                    sock.sendall((json.dumps(msg) + "\n").encode())

                send({"type": "hello", "worker": "w0", "host": "localhost", "basic_ms": 8,
                      "agent_ms": 32, "webots_pid": dummy.pid, "pgid": os.getpgid(dummy.pid),
                      "own_applied": False, "t_ms": 0.0})
                t = 0.0
                for i in range(20):
                    t += 32.0
                    send({"type": "state", "t_ms": t, "pace": 1.0, "own_applied": True,
                          "ents": {FLY_N: {"p": [-5.0, 5.0, 0.1], "v": [0, 0, 0]}}})
                    if i == 5:
                        send({"type": "checkpoint", "t_ms": t, "states": {FLY_N: "Robot { }"}})
                    time.sleep(0.03)
                coord.send_signal(signal.SIGTERM)
                self.assertEqual(coord.wait(timeout=20), 0)
                time.sleep(0.3)
                self.assertIsNone(dummy.poll(), "the planned exit killed the held worker's Webots")
                self.assertIn("hold", [m.get("type") for m in got])
                events = [json.loads(x) for x in Path(d, "events.jsonl").read_text().splitlines()]
                names = [e["ev"] for e in events]
                after = names[names.index("exit_hold"):]
                self.assertEqual(events[names.index("exit_hold")]["acked"], ["w0"])
                self.assertIn("state_saved", after)
                self.assertFalse({"fence", "worker_disconnected", "worker_dead"} & set(after))
                state = json.loads(Path(d, "state.json").read_text())
                self.assertEqual(state["owner"], {FLY_N: "w0"})
                self.assertIn(FLY_N, state["checkpoints"])
            finally:
                if sock is not None:
                    sock.close()
                for proc in (coord, dummy):
                    if proc.poll() is None:
                        proc.kill()
                    proc.wait()


class FenceTargetTest(QuietTest):
    """A local worker's Webots is killed only if the hello's pid names a
    Webots process of the coordinator's own user."""

    def fence_local(self, c: co.Coordinator, proc: subprocess.Popen) -> tuple[bool, str]:
        add_worker(c, "w0", "localhost", "amd64", 2.0)
        w = c.workers["w0"]
        w.webots_pid, w.pgid = proc.pid, os.getpgid(proc.pid)
        return asyncio.run(c.kill_worker(w))

    def test_refuses_a_process_that_is_not_webots(self) -> None:
        c = make()
        proc = subprocess.Popen(["sleep", "60"], start_new_session=True, stdout=subprocess.DEVNULL)
        try:
            ok, how = self.fence_local(c, proc)
            self.assertFalse(ok)
            self.assertIn("refused", how)
            self.assertIsNone(proc.poll())
        finally:
            proc.kill()
            proc.wait()

    def test_kills_a_webots_process(self) -> None:
        c = make()
        proc = webots_dummy()
        try:
            self.assertEqual(self.fence_local(c, proc), (True, "kill"))
            proc.wait(timeout=5)
        finally:
            if proc.poll() is None:
                proc.kill()
            proc.wait()

    def test_ssh_fence_ends_options_before_the_host(self) -> None:
        c = make()
        add_worker(c, "w0", "-oProxyCommand=evil", "amd64", 2.0)
        w = c.workers["w0"]
        w.webots_pid = 1234
        seen: list[tuple] = []

        async def fake_exec(*argv, **_kw):
            seen.append(argv)
            raise OSError("no ssh here")

        orig = asyncio.create_subprocess_exec
        asyncio.create_subprocess_exec = fake_exec  # type: ignore[assignment]
        try:
            self.assertEqual(asyncio.run(c.kill_worker(w)), (False, "ssh failed"))
        finally:
            asyncio.create_subprocess_exec = orig  # type: ignore[assignment]
        argv = seen[0]
        self.assertEqual(argv[argv.index("--") + 1], "-oProxyCommand=evil")


class LinkHygieneTest(QuietTest):
    def test_closed_observer_is_removed(self) -> None:
        c = make()
        run_session(c, [{"type": "observe"}])
        self.assertEqual(c.observers, [])

    def test_observer_whose_send_fails_is_dropped(self) -> None:
        class Broken(FakeWriter):
            def write(self, data: bytes) -> None:
                raise ConnectionResetError("gone")

        c = make()
        c.observers.append(Broken())
        c.broadcast_world()
        self.assertEqual(c.observers, [])

    def test_bad_line_closes_only_that_link(self) -> None:
        c = make()
        writer = FakeWriter()

        async def go() -> None:
            reader = asyncio.StreamReader()
            reader.feed_data(b"{not json\n")
            reader.feed_eof()
            await c.handle(reader, writer)  # type: ignore[arg-type]

        asyncio.run(go())
        self.assertEqual(c.links, 0)

    def test_connection_cap(self) -> None:
        c = make("--max-links", "0")

        class Closable(FakeWriter):
            closed = False

            def close(self) -> None:
                self.closed = True

            def get_extra_info(self, _key: str) -> None:
                return None

        writer = Closable()

        async def go() -> None:
            reader = asyncio.StreamReader()
            reader.feed_eof()
            await c.handle(reader, writer)  # type: ignore[arg-type]

        asyncio.run(go())
        self.assertTrue(writer.closed)


class ObserverReadyTest(QuietTest):
    """The merger opens a worker's W3D stream only once the coordinator names
    it ready: a W3D client during world load crashes webots-bin."""

    def test_observe_reply_names_only_reporting_workers(self) -> None:
        c = make()
        add_worker(c, "w0", "qc03", "aarch64", 1.0)
        add_worker(c, "w1", "sm01", "x86_64", 1.0)
        c.workers["w1"].reported = False  # registered, still loading the world
        reply = run_session(c, [{"type": "observe"}])
        self.assertEqual(reply.sent[0]["type"], "owners")
        self.assertEqual(reply.sent[0]["ready"], ["w0"])
        self.assertIn("owners", reply.sent[0])

    def test_broadcast_follows_reports_and_deaths(self) -> None:
        c = make()
        add_worker(c, "w0", "qc03", "aarch64", 1.0)
        add_worker(c, "w1", "sm01", "x86_64", 1.0)
        ob = FakeWriter()
        c.observers.append(ob)
        c.workers["w0"].alive = False  # its Webots went
        c.broadcast_world()
        self.assertEqual(ob.sent[-1]["type"], "owners")
        self.assertEqual(ob.sent[-1]["ready"], ["w1"])


class StatusTest(QuietTest):
    def test_status_and_metrics(self) -> None:
        c = make()
        place(c, SPREAD)
        add_worker(c, "w0", "sm00", "amd64", 2.5)
        add_worker(c, "w1", "qc04", "arm64", 1.8)
        c.balance_round(time.monotonic())
        doc = json.loads(json.dumps(c.status_doc()))
        self.assertEqual(set(doc["workers"]), {"w0", "w1"})
        self.assertEqual(doc["workers"]["w1"]["arch"], "arm64")
        self.assertIn("islands", doc["placement"])
        self.assertIsNotNone(doc["placement"]["max_load"])
        text = c.metrics_text()
        self.assertIn('dphys_worker_up{worker="w1",host="qc04",arch="arm64"} 1', text)
        self.assertIn("# TYPE dphys_moves_total counter", text)

    def test_http_endpoint(self) -> None:
        c = make()
        add_worker(c, "w0", "sm00", "amd64", 2.5)

        async def request(port: int, raw: bytes) -> tuple[int, bytes]:
            reader, writer = await asyncio.open_connection("127.0.0.1", port)
            writer.write(raw)
            await writer.drain()
            data = await asyncio.wait_for(reader.read(), 5.0)
            writer.close()
            head, _, body = data.partition(b"\r\n\r\n")
            return int(head.split()[1]), body

        async def go() -> list[tuple[int, bytes]]:
            server = await asyncio.start_server(c.handle_http, "127.0.0.1", 0, limit=1 << 14)
            port = server.sockets[0].getsockname()[1]
            out = [await request(port, b"GET /healthz HTTP/1.1\r\nHost: x\r\n\r\n"),
                   await request(port, b"GET /status HTTP/1.1\r\n\r\n"),
                   await request(port, b"POST /drain?worker=w0 HTTP/1.1\r\n\r\n"),
                   await request(port, b"POST /drain?worker=nope HTTP/1.1\r\n\r\n"),
                   await request(port, b"GET /nothing HTTP/1.1\r\n\r\n")]
            server.close()
            await server.wait_closed()
            return out

        res = asyncio.run(go())
        self.assertEqual(res[0], (200, b"ok\n"))
        self.assertEqual(res[1][0], 200)
        self.assertIn("w0", json.loads(res[1][1])["workers"])
        self.assertEqual(res[2][0], 200)
        self.assertTrue(c.workers["w0"].drained)
        self.assertEqual(res[3][0], 404)
        self.assertEqual(res[4][0], 404)


class SoakRaceTest(QuietTest):
    """14 December soak: a worker whose Webots restarted with a coordinator
    restart said hello owning a fly to restore; a handoff of that fly from
    it started 19 ms later, before its first report, and swapped the world
    file's copy to another worker while the restore imported a second one.
    The duplicate was only logged, for 44 min and then 1 h 45 min."""

    FLY = FLY_N

    @staticmethod
    def hello(wid: str, pid: int, resuming: bool) -> dict:
        return {"type": "hello", "worker": wid, "host": "qc03", "basic_ms": 8, "agent_ms": 32,
                "webots_pid": pid, "own_applied": resuming, "t_ms": 1000.0}

    @staticmethod
    def state(t: float, names: list[str]) -> dict:
        return {"type": "state", "t_ms": t, "own_applied": True,
                "ents": {n: {"p": SPREAD[n], "v": [0, 0, 0]} for n in names}}

    def world(self, *argv: str) -> co.Coordinator:
        c = make(*argv)
        place(c, SPREAD)
        c.checkpoints = {n: (900.0, "Robot { }") for n in c.owner}
        c.restore = {self.FLY}
        # The plan wants the fly on w1 now.
        c.desired_owners = lambda: {self.FLY: "w1"}  # type: ignore[method-assign]
        c.migration_ready = lambda *a: True  # type: ignore[method-assign]
        return c

    def test_no_handoff_from_a_fresh_worker_before_its_restore(self) -> None:
        c = self.world()
        seen = record_events(c)

        async def go() -> None:
            l1 = LiveLink(c)
            await l1.send(self.hello("w1", 102, True), self.state(1032.0, []))
            l0 = LiveLink(c)
            await l0.send(self.hello("w0", 201, False))
            self.assertEqual(c.workers["w0"].restore_names, [self.FLY])
            self.assertIsNone(c.start_next_handoff(time.monotonic()))  # not reported yet
            await l0.send(self.state(1032.0, list(c.owner)))
            self.assertEqual(c.pending_adopt[self.FLY][0], "w0")  # the restore
            self.assertIsNone(c.start_next_handoff(time.monotonic()))  # restore in flight
            await l0.send({"type": "adopted", "name": self.FLY, "t_ms": 1064.0, "mode": "import",
                           "tag": "restore"})
            self.assertNotIn(self.FLY, c.pending_adopt)
            self.assertEqual(c.start_next_handoff(time.monotonic()), self.FLY)  # now it may go
            await l0.close()
            await l1.close()

        asyncio.run(go())
        names = [e["ev"] for e in seen]
        self.assertLess(names.index("restore"), names.index("migrate_start"))

    def test_restore_skips_a_body_already_on_its_way(self) -> None:
        c = self.world()

        async def go() -> None:
            l1 = LiveLink(c)
            await l1.send(self.hello("w1", 102, True), self.state(1032.0, []))
            l0 = LiveLink(c)
            await l0.send(self.hello("w0", 201, False))
            c.workers["w0"].reported = True  # as if the guard had let it through
            c.start_migration(self.FLY, "w0", "w1", "test")
            await l0.send(self.state(1032.0, list(c.owner)))
            self.assertNotIn({"type": "adopt", "name": self.FLY, "wbt": "Robot { }", "tag": "restore"},
                             l0.writer.sent)
            self.assertNotIn(self.FLY, c.pending_adopt)
            await l0.close()
            await l1.close()

        asyncio.run(go())

    def test_a_landed_handoff_cancels_a_pending_import_elsewhere(self) -> None:
        c = make()
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 1.8)
        add_worker(c, "w1", "qc04", "arm64", 1.8)
        w0, w1 = c.workers["w0"], c.workers["w1"]
        c.checkpoints[self.FLY] = (900.0, "Robot { }")
        c.owner[self.FLY] = "w0"
        w0.last_ents = {self.FLY}
        seen = record_events(c)
        c.start_migration(self.FLY, "w0", "w1", "test")
        c.pending_adopt[self.FLY] = ("w0", time.monotonic())  # the racing restore
        c.on_adopted(w1, {"type": "adopted", "name": self.FLY, "t_ms": 1.0, "mode": "swap"})
        self.assertEqual(c.owner[self.FLY], "w1")
        self.assertNotIn(self.FLY, c.pending_adopt)
        self.assertIn("adopt_cancelled", [e["ev"] for e in seen])
        # The restore lands anyway: it is the second copy, so it is dropped
        # and the owner stays w1 (before: w0 took it, and both ran).
        w0.last_ents = set()
        c.on_adopted(w0, {"type": "adopted", "name": self.FLY, "t_ms": 2.0, "mode": "import"})
        self.assertEqual(c.owner[self.FLY], "w1")
        self.assertEqual(w0.writer.sent[-1], {"type": "release", "name": self.FLY, "tag": "drop"})


class DuplicateResolutionTest(QuietTest):
    """A body a live worker reports while another live worker owns it is
    resolved after --dup-grace-s, and logged every 5 s, not every report."""

    def pair(self, *argv: str) -> tuple[co.Coordinator, co.Worker, co.Worker, list[dict]]:
        c = make(*argv)
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 1.8)
        add_worker(c, "w1", "qc04", "arm64", 1.8)
        c.owner[FLY_N] = "w0"
        return c, c.workers["w0"], c.workers["w1"], record_events(c)

    def test_the_owner_holds_it_so_the_other_copy_is_dropped(self) -> None:
        c, w0, w1, seen = self.pair("--dup-grace-s", "0")
        w0.last_ents = {FLY_N}
        c.track_duplicates(w1, [FLY_N], 1000.0)
        self.assertEqual(w1.writer.sent[-1], {"type": "release", "name": FLY_N, "tag": "drop"})
        self.assertEqual(c.owner[FLY_N], "w0")
        drop = next(e for e in seen if e["ev"] == "duplicate_adopt")
        self.assertEqual((drop["worker"], drop["why"]), ("w1", "duplicate_body"))
        self.assertEqual(c.dup_since, {})

    def test_the_owner_lacks_it_so_the_only_copy_becomes_the_owners(self) -> None:
        c, w0, w1, seen = self.pair("--dup-grace-s", "0")
        w0.last_ents = set()
        c.track_duplicates(w1, [FLY_N], 1000.0)
        self.assertEqual(c.owner[FLY_N], "w1")
        found = next(e for e in seen if e["ev"] == "body_found")
        self.assertEqual((found["was"], found["why"]), ("w0", "duplicate_body"))
        self.assertNotIn({"type": "release", "name": FLY_N, "tag": "drop"}, w1.writer.sent)

    def test_an_owner_still_loading_is_waited_for(self) -> None:
        c, w0, w1, _seen = self.pair("--dup-grace-s", "0")
        w0.reported = False
        c.track_duplicates(w1, [FLY_N], 1000.0)
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertEqual(w1.writer.sent, [])
        self.assertIn(("w1", FLY_N), c.dup_since)

    def test_grace_and_throttled_logging(self) -> None:
        c, w0, w1, seen = self.pair()  # --dup-grace-s 2
        w0.last_ents = {FLY_N}
        for t in (1000.0, 1032.0, 1064.0):
            c.track_duplicates(w1, [FLY_N], t)
        self.assertEqual([e["ev"] for e in seen], ["duplicate_body"])
        self.assertEqual(w1.writer.sent, [])
        c.dup_since[("w1", FLY_N)] -= 3.0  # past the grace
        c.track_duplicates(w1, [FLY_N], 1096.0)
        self.assertEqual(w1.writer.sent[-1], {"type": "release", "name": FLY_N, "tag": "drop"})
        # Gone from the report: forgotten.
        c.track_duplicates(w1, [], 1128.0)
        self.assertEqual((c.dup_since, c.dup_logged), ({}, {}))

    def test_through_the_handler(self) -> None:
        c = make()
        place(c, SPREAD)
        c.checkpoints = {n: (900.0, "Robot { }") for n in c.owner}
        seen = record_events(c)
        others = [n for n in c.owner if n != FLY_N]

        async def go() -> None:
            l0, l1 = LiveLink(c), LiveLink(c)
            await l0.send(DuplicateGuardTest.hello("w0", 101), DuplicateGuardTest.state(1032.0, list(c.owner)))
            await l1.send(DuplicateGuardTest.hello("w1", 102))
            for i in range(5):
                await l1.send(DuplicateGuardTest.state(1032.0 + 32 * i, [FLY_N]))
            self.assertEqual(c.owner[FLY_N], "w0")
            c.dup_since[("w1", FLY_N)] -= 3.0
            await l1.send(DuplicateGuardTest.state(1300.0, [FLY_N]))
            self.assertEqual(l1.writer.sent[-1], {"type": "release", "name": FLY_N, "tag": "drop"})
            self.assertTrue(others)
            await l0.close()
            await l1.close()

        asyncio.run(go())
        self.assertEqual([e["ev"] for e in seen].count("duplicate_body"), 1)


class SoakFollowUpTest(QuietTest):
    """Replica cost, a fresh Webots' correction, per-host dead_s and the
    status fields the soak driver needs."""

    def test_parked_replicas_count_in_the_workers_load(self) -> None:
        c = make()
        place(c, SPREAD)
        add_worker(c, "w1", "qc04", "arm64", 1.8)
        c.replicas["w1"] = {FLY_N, FLY_S}
        c.owner[FLY_S] = "w1"  # a replica of a body it owns is not counted
        self.assertAlmostEqual(c.worker_states()["w1"].extra_ms, c.entity_cost(FLY_N), places=3)
        # Pre-built for a move planned onto w1: it will be the live body,
        # counted once as the island's cost.
        c.unit_targets[FLY_N] = ("w1", time.monotonic(), "balance")
        self.assertEqual(c.worker_states()["w1"].extra_ms, 0.0)
        c0 = make("--replica-cost", "0")
        add_worker(c0, "w1", "qc04", "arm64", 1.8)
        c0.replicas["w1"] = {FLY_N}
        self.assertEqual(c0.worker_states()["w1"].extra_ms, 0.0)

    def test_a_fresh_webots_forgets_the_old_correction(self) -> None:
        c = make()
        seen = record_events(c)
        c.saved_clocks = {"w1": {"webots_pid": 100, "host": "qc03", "offset_ms": 0.0, "local_t_ms": 0.0}}
        c.balancer.correction.update({"w1": 0.5, "w2": 0.5, "w3": 0.5})

        async def go() -> None:
            links = [LiveLink(c) for _ in range(3)]
            await links[0].send(SoakRaceTest.hello("w1", 101, False))  # new PID, fresh
            await links[1].send(SoakRaceTest.hello("w2", 102, True))  # resuming: same process
            c.saved_clocks["w3"] = {"webots_pid": 103, "host": "qc03"}
            await links[2].send(SoakRaceTest.hello("w3", 103, False))  # same PID: same process
            for link in links:
                await link.close()

        asyncio.run(go())
        self.assertNotIn("w1", c.balancer.correction)
        self.assertEqual((c.balancer.correction["w2"], c.balancer.correction["w3"]), (0.5, 0.5))
        reset = [e for e in seen if e["ev"] == "correction_reset"]
        self.assertEqual([(e["worker"], e["was_pid"]) for e in reset], [("w1", 100)])

    def test_per_host_dead_s(self) -> None:
        cfg = json.loads(json.dumps(CFG))
        cfg["hosts"] = {"sm01": {"enabled": True, "dead_s": 8}}
        c = make(cfg=cfg)
        add_worker(c, "w0", "qc03", "arm64", 1.8)
        w5 = add_worker(c, "w5", "sm01", "amd64", 2.25)
        c.send_leases()
        lease = [m for m in w5.sent if m["type"] == "lease"][-1]
        self.assertEqual((lease["dead_s"], lease["busy_dead_s"]), (8.0, 30.0))
        self.assertEqual([m for m in c.workers["w0"].writer.sent if m["type"] == "lease"][-1]["dead_s"], 3.0)
        now = time.monotonic()
        for w in c.workers.values():
            w.seen = now - 5.0  # silent 5 s: dead on qc03, not yet on sm01
        c.reap()
        self.assertFalse(c.workers["w0"].alive)
        self.assertTrue(c.workers["w5"].alive)
        c.workers["w5"].seen = now - 9.0
        c.reap()
        self.assertFalse(c.workers["w5"].alive)

    def test_status_gives_the_webots_pid(self) -> None:
        c = make()
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 1.8)
        c.workers["w0"].webots_pid, c.workers["w0"].pgid = 4321, 4300
        c.replicas["w0"] = {FLY_N}
        c.owner[FLY_N] = "w1"
        doc = json.loads(json.dumps(c.status_doc()))["workers"]["w0"]
        self.assertEqual((doc["webots_pid"], doc["pgid"], doc["dead_s"]), (4321, 4300, 3.0))
        self.assertAlmostEqual(doc["replica_ms"], c.entity_cost(FLY_N), places=3)



# ----- state identity, failed imports, non-finite poses, wall pacing

WORLD_A = {"id": "a" * 64, "file": "dphys_world.wbt", "protos": ["DrosophilaBancRobot", "NaoPlus"],
           "importable": ["DrosophilaBancRobot", "NaoPlus"]}
WORLD_B = {"id": "b" * 64, "file": "dphys_world.wbt", "protos": ["DrosophilaMelanogaster", "NaoPlus"],
           "importable": ["DrosophilaMelanogaster", "NaoPlus"]}
BANC_FLY = 'DrosophilaBancRobot { name "AARNN_SLOT_09" }'


def cfg_in(world: dict | None) -> dict:
    cfg = json.loads(json.dumps(CFG))
    if world is not None:
        cfg["world"] = world
    return cfg


def make_logged(*argv: str, cfg: dict | None = None) -> tuple[co.Coordinator, list[dict]]:
    """make(), with the events the constructor printed (a state load)."""
    args = co.build_parser().parse_args(["--config", "unused", "--no-fence", *argv])
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        c = co.Coordinator(json.loads(json.dumps(cfg or CFG)), args)
    return c, [json.loads(line) for line in out.getvalue().splitlines() if line.startswith("{")]


class StateIdentityTest(QuietTest):
    def save(self, d: str, world: dict | None) -> str:
        path = f"{d}/coordinator-state.json"
        c = make("--state-file", path, cfg=cfg_in(world))
        c.owner[FLY_N] = "w1"
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.pos[FLY_N] = [-5.0, 5.0, 0.1]
        c.balancer.region_owner["west"] = "w1"
        c.balancer.correction["w1"] = 0.8
        c.world_floor_ms = 123456.0
        c.save_state_now()
        return path

    def test_state_names_its_world(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            doc = json.loads(Path(self.save(d, WORLD_A)).read_text())
            self.assertEqual(doc["version"], co.STATE_VERSION)
            self.assertEqual(doc["world"], WORLD_A)

    def test_same_world_restores_exactly(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = self.save(d, WORLD_A)
            r, events = make_logged("--state-file", path, cfg=cfg_in(WORLD_A))
            self.assertEqual(r.owner[FLY_N], "w1")
            self.assertEqual(r.checkpoints[FLY_N], (5000.0, BANC_FLY))
            self.assertEqual(r.pos[FLY_N], [-5.0, 5.0, 0.1])
            self.assertEqual(r.balancer.region_owner["west"], "w1")
            self.assertEqual(r.balancer.correction["w1"], 0.8)
            self.assertEqual(r.world_floor_ms, 123456.0)
            self.assertEqual(r.restore, {FLY_N})
            self.assertEqual([e["ev"] for e in events if e["ev"].startswith("state_")], ["state_loaded"])
            self.assertEqual(os.listdir(d), ["coordinator-state.json"])  # nothing archived

    def test_other_world_is_archived_and_the_coordinator_starts_fresh(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = self.save(d, WORLD_A)
            saved = Path(path).read_bytes()
            r, events = make_logged("--state-file", path, cfg=cfg_in(WORLD_B))
            self.assertEqual(r.owner, CFG["initial_owner"])
            self.assertFalse(r.checkpoints)
            self.assertFalse(r.restore)
            # The world clock is kept: it describes the running workers.
            self.assertEqual(r.world_floor_ms, 123456.0)
            self.assertNotIn("w1", r.balancer.correction)
            self.assertNotEqual(r.balancer.region_owner.get("west"), "w1")
            self.assertNotIn(FLY_N, r.pos)
            stale = next(e for e in events if e["ev"] == "state_stale")
            self.assertEqual((stale["saved_world"], stale["world"]), (WORLD_A["id"], WORLD_B["id"]))
            self.assertEqual(stale["importable_gone"], ["DrosophilaBancRobot"])
            self.assertEqual(stale["importable_new"], ["DrosophilaMelanogaster"])
            self.assertEqual(stale["bodies"], [FLY_N])
            self.assertNotIn("state_loaded", [e["ev"] for e in events])
            # The stale file is kept beside the state path, and the next save
            # writes a fresh state for the new world.
            self.assertFalse(Path(path).exists())
            archived = Path(stale["archived"])
            self.assertEqual(archived.parent, Path(d))
            self.assertTrue(archived.name.startswith("coordinator-state.json.stale-"))
            self.assertEqual(archived.read_bytes(), saved)
            r.save_state_now()
            self.assertEqual(json.loads(Path(path).read_text())["world"]["id"], WORLD_B["id"])
            again, events = make_logged("--state-file", path, cfg=cfg_in(WORLD_B))
            self.assertIn("state_loaded", [e["ev"] for e in events])
            self.assertEqual(sorted(os.listdir(d)), sorted(["coordinator-state.json", archived.name]))

    def test_a_state_with_no_identity_is_stale_in_a_named_world(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = self.save(d, None)  # a config without "world" (an older deployment)
            r, events = make_logged("--state-file", path, cfg=cfg_in(WORLD_B))
            self.assertFalse(r.checkpoints)
            self.assertIn("state_stale", [e["ev"] for e in events])

    def test_a_version_1_state_is_archived(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = f"{d}/coordinator-state.json"
            Path(path).write_text(json.dumps({"version": 1, "owner": {FLY_N: "w1"},
                                              "checkpoints": {FLY_N: [5000.0, BANC_FLY]}}))
            r, events = make_logged("--state-file", path, cfg=cfg_in(WORLD_B))
            self.assertFalse(r.checkpoints)
            self.assertEqual(r.owner[FLY_N], "w0")
            mismatch = next(e for e in events if e["ev"] == "state_version_mismatch")
            self.assertEqual(mismatch["version"], 1)
            self.assertTrue(Path(mismatch["archived"]).exists())
            self.assertFalse(Path(path).exists())

    def test_an_unreadable_state_is_archived(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = f"{d}/coordinator-state.json"
            Path(path).write_text("{ torn")
            _r, events = make_logged("--state-file", path, cfg=cfg_in(WORLD_A))
            bad = next(e for e in events if e["ev"] == "state_unreadable")
            self.assertEqual(Path(bad["archived"]).read_text(), "{ torn")

    def test_non_finite_saved_positions_are_dropped(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = f"{d}/coordinator-state.json"
            Path(path).write_text(json.dumps({"version": co.STATE_VERSION, "world": WORLD_A,
                                              "pos": {FLY_N: [float("nan"), 0, 0], FLY_S: [1, 2, 3]}}))
            r = make("--state-file", path, cfg=cfg_in(WORLD_A))
            self.assertNotIn(FLY_N, r.pos)
            self.assertEqual(r.pos[FLY_S], [1.0, 2.0, 3.0])


def import_refused(name: str, source: str = "checkpoint", tag: str = "restore") -> dict:
    return {"type": "adopted", "name": name, "mode": "import", "source": source,
            "error": "import failed", "tag": tag}


def adopts(writer: FakeWriter) -> list[dict]:
    return [m for m in writer.sent if m["type"] == "adopt"]


class FailedImportTest(QuietTest):
    def setUp(self) -> None:
        super().setUp()
        self.c = make("--startup-grace-s", "0")
        place(self.c, SPREAD)
        self.w0 = add_worker(self.c, "w0", "sm00", "amd64", 2.2)
        self.w1 = add_worker(self.c, "w1", "qc04", "arm64", 2.2)
        self.seen = record_events(self.c)

    def evs(self, ev: str) -> list[dict]:
        return [e for e in self.seen if e["ev"] == ev]

    def test_refused_restore_is_retried_elsewhere_then_placed_from_the_world_file(self) -> None:
        c = self.c
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.adopt_from_checkpoint(FLY_N, "w1", "restore")
        c.on_adopted(c.workers["w1"], import_refused(FLY_N))
        # One worker's refusal does not condemn the checkpoint: another
        # worker that has not refused it tries it.
        self.assertEqual(c.checkpoints[FLY_N], (5000.0, BANC_FLY))
        self.assertFalse(self.evs("import_failed")[0]["stale"])
        retry = self.evs("import_retry")
        self.assertEqual([(e["dst"], e["refused_by"]) for e in retry], [("w0", ["w1"])])
        self.assertEqual(adopts(self.w0)[-1]["wbt"], BANC_FLY)
        self.assertEqual((c.owner[FLY_N], c.pending_adopt[FLY_N][0]), ("w0", "w0"))
        self.assertFalse(self.evs("checkpoint_dropped"))
        # Refused there too: every worker has refused it, so it is dropped
        # and the world file's own copy is imported instead.
        c.on_adopted(c.workers["w0"], import_refused(FLY_N, tag="import_retry"))
        self.assertNotIn(FLY_N, c.checkpoints)
        dropped = self.evs("checkpoint_dropped")
        self.assertEqual([(e["checkpoint_t_ms"], e["refused_by"]) for e in dropped], [(5000.0, ["w0", "w1"])])
        # The world default goes where the balancer places the body (neither
        # worker has refused the default).
        dst = self.evs("default_restore")[0]["dst"]
        writer = {"w0": self.w0, "w1": self.w1}[dst]
        last = adopts(writer)[-1]
        self.assertEqual((last["source"], last["tag"]), ("default", "default_restore"))
        self.assertNotIn("wbt", last)
        self.assertEqual(c.pending_adopt[FLY_N][0], dst)
        self.assertNotIn(FLY_N, c.workers[dst].last_ents)  # not a held copy yet
        self.assertEqual(len(self.evs("default_restore")), 1)
        self.assertEqual(len(self.evs("import_retry")), 1)
        # The default lands: now it is hosted, and its importer's refusal of
        # the checkpoint is forgotten (the other's stands).
        c.on_adopted(c.workers[dst], {"type": "adopted", "name": FLY_N, "t_ms": 64.0,
                                      "pos": [-5.0, 5.0, 0.1], "tag": "default_restore"})
        self.assertEqual(c.owner[FLY_N], dst)
        self.assertIn(FLY_N, c.workers[dst].last_ents)
        self.assertNotIn(FLY_N, c.pending_adopt)
        other = "w1" if dst == "w0" else "w0"
        self.assertEqual(c.refusers(FLY_N), {other})

    def refuse_everywhere(self) -> None:
        """w1 refuses the restore, then w0 the retry: the default is next."""
        c = self.c
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.adopt_from_checkpoint(FLY_N, "w1", "restore")
        c.on_adopted(c.workers["w1"], import_refused(FLY_N))
        c.on_adopted(c.workers["w0"], import_refused(FLY_N, tag="import_retry"))

    def refuse_defaults(self, error: str = "import failed") -> None:
        """Every worker offered the world default refuses it."""
        c = self.c
        for _ in range(3):
            pend = c.pending_adopt.get(FLY_N)
            if pend is None:
                return
            msg = dict(import_refused(FLY_N, source="default", tag="default_restore"), error=error)
            c.on_adopted(c.workers[pend[0]], msg)

    def test_a_body_whose_default_fails_too_is_unhosted_never_owned(self) -> None:
        c = self.c
        self.refuse_everywhere()
        self.refuse_defaults()
        self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
        self.assertNotIn(FLY_N, c.pending_adopt)
        self.assertEqual(len(self.evs("body_unrecoverable")), 1)
        self.assertEqual(self.evs("body_unrecoverable")[0]["refused_by"], ["w0", "w1"])
        # The restore, the retry and the default on each worker, nothing more.
        self.assertEqual(len(self.evs("default_restore")), 2)
        self.assertEqual(len(adopts(self.w1)) + len(adopts(self.w0)), 4)
        # Nothing to import it from: it stays unhosted (logged once), and is
        # never imported in a loop.
        c.adopt_unhosted(time.monotonic() + 1)
        c.adopt_unhosted(time.monotonic() + 2)
        self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
        self.assertEqual(len(adopts(self.w0)) + len(adopts(self.w1)), 4)
        self.assertEqual([e["name"] for e in self.evs("unhosted")], [FLY_N])

    def test_a_worker_with_no_world_default_answers_with_an_error(self) -> None:
        c = self.c
        self.refuse_everywhere()
        self.refuse_defaults(error="no world default")
        self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
        self.assertEqual(self.evs("body_unrecoverable")[0]["err"], "no world default")

    def test_a_refused_import_with_a_live_copy_elsewhere_keeps_that_copy(self) -> None:
        c = self.c
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.adopt_from_checkpoint(FLY_N, "w1", "adopt_unhosted")
        c.workers["w0"].last_ents = {FLY_N}  # w0 still holds it
        c.on_adopted(c.workers["w1"], import_refused(FLY_N, tag="adopt_unhosted"))
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertEqual(len(adopts(self.w1)), 1)  # no default import beside a live copy
        self.assertEqual(self.evs("body_found")[0]["why"], "import failed")

    def test_a_refused_handoff_import_ends_the_handoff_and_recovers_the_body(self) -> None:
        c = self.c
        now = time.monotonic()
        c.owner[FLY_N] = "w0"
        c.migrating[FLY_N] = {"src": "w0", "dst": "w1", "T": 9000.0, "phase": "import",
                              "wall0": now, "reason": "balance"}
        c.workers["w0"].hold_ms = c.workers["w1"].hold_ms = 9000.0
        c.checkpoints[FLY_N] = (8990.0, BANC_FLY)  # the export
        c.workers["w0"].last_ents = {FLY_N}  # its report from before the export
        c.on_adopted(c.workers["w1"], import_refused(FLY_N, tag=9000.0))
        self.assertNotIn(FLY_N, c.migrating)
        self.assertIsNone(c.workers["w0"].hold_ms)
        self.assertIsNone(c.workers["w1"].hold_ms)
        # The source exported it, so its stale report is no copy; it imported
        # that body before, so the export is retried there first.
        self.assertFalse(self.evs("body_found"))
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertEqual(adopts(self.w0)[-1]["wbt"], BANC_FLY)
        self.assertEqual(self.evs("import_retry")[0]["refused_by"], ["w1"])

    def test_a_stale_refusal_changes_nothing(self) -> None:
        c = self.c
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.workers["w0"].last_ents = {FLY_N}
        c.on_adopted(c.workers["w1"], import_refused(FLY_N, tag="cancelled"))
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertEqual(c.checkpoints[FLY_N], (5000.0, BANC_FLY))
        self.assertTrue(self.evs("import_failed")[0]["stale"])
        self.assertFalse(adopts(self.w1))

    def test_a_refused_prebuild_is_not_retried_with_the_same_checkpoint(self) -> None:
        c = make("--handoff", "swap")
        place(c, SPREAD)
        add_worker(c, "w0", "sm00", "amd64", 2.2)
        w1 = add_worker(c, "w1", "qc04", "arm64", 2.2)
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.unit_targets[FLY_N] = ("w1", time.monotonic(), "balance")

        def prebuilds() -> int:
            return sum(1 for m in w1.sent if m["type"] == "prebuild" and m["name"] == FLY_N)

        async def go() -> None:
            link = LiveLink(c)
            await link.send({"type": "hello", "worker": "w1", "host": "qc04", "own_applied": True})
            c.workers["w1"].writer = w1  # watch what the scheduler sends there
            now = time.monotonic()
            c.schedule_prebuilds(now)
            self.assertEqual(prebuilds(), 1)
            await link.send({"type": "prebuilt", "name": FLY_N, "error": "import failed"})
            self.assertNotIn("w1", c.prebuild_inflight)
            c.schedule_prebuilds(now + 1)
            self.assertEqual(prebuilds(), 1)  # same checkpoint: no retry
            # The planned move there is cancelled, and w1 is remembered as
            # refusing this body: no prebuild, even when asked again.
            self.assertNotIn(FLY_N, c.unit_targets)
            self.assertEqual(c.refusers(FLY_N), {"w1"})
            c.unit_targets[FLY_N] = ("w1", now, "balance")
            c.checkpoints[FLY_N] = (6000.0, BANC_FLY)
            c.schedule_prebuilds(now + 2)
            self.assertEqual(prebuilds(), 1)  # newer, but within the retry back-off
            c.schedule_prebuilds(now + co.PREBUILD_RETRY_S + 1)
            self.assertEqual(prebuilds(), 1)  # same node type, still remembered
            # A checkpoint of another node type may import there: retried
            # once the back-off is over.
            c.checkpoints[FLY_N] = (7000.0, 'DrosophilaMelanogaster { name "AARNN_SLOT_09" }')
            c.schedule_prebuilds(now + co.PREBUILD_RETRY_S + 2)
            self.assertEqual(prebuilds(), 2)
            await link.close()

        asyncio.run(go())

    def test_a_lost_report_recreates_the_body(self) -> None:
        c = self.c
        c.owner[FLY_N] = "w1"
        c.workers["w1"].last_ents = {FLY_N}
        c.checkpoints[FLY_N] = (5000.0, "Robot { }")
        c.on_lost(c.workers["w1"], {"type": "lost", "name": FLY_N, "why": "invalid handle"})
        self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
        self.assertEqual(self.evs("body_lost")[0]["holder"], None)
        c.adopt_unhosted(time.monotonic() + 1)
        self.assertIn(c.owner[FLY_N], ("w0", "w1"))
        self.assertIn(FLY_N, c.pending_adopt)

    def test_a_lost_report_for_someone_elses_body_is_only_logged(self) -> None:
        c = self.c
        c.owner[FLY_N] = "w0"
        c.on_lost(c.workers["w1"], {"type": "lost", "name": FLY_N, "why": "invalid handle"})
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertEqual(self.evs("lost_report")[0]["owner"], "w0")

    def test_an_owner_that_stops_reporting_a_body_loses_it(self) -> None:
        c = make("--missing-grace-s", "5")
        seen = record_events(c)
        place(c, SPREAD)

        async def go() -> None:
            link = LiveLink(c)
            await link.send({"type": "hello", "worker": "w1", "host": "qc04", "own_applied": True})
            ents = {n: {"p": SPREAD[n], "v": [0, 0, 0]} for n in CFG["initial_owner"]}
            await link.send({"type": "state", "t_ms": 32.0, "own_applied": True, "ents": ents})
            self.assertTrue(all(o == "w1" for o in c.owner.values()))  # claimed on resume
            del ents[FLY_N]
            await link.send({"type": "state", "t_ms": 64.0, "own_applied": True, "ents": ents})
            self.assertEqual(c.owner[FLY_N], "w1")  # within the grace
            c.missing_since[("w1", FLY_N)] -= 6.0
            await link.send({"type": "state", "t_ms": 96.0, "own_applied": True, "ents": ents})
            self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
            await link.close()

        asyncio.run(go())
        self.assertEqual([e["name"] for e in seen if e["ev"] == "owner_missing"], [FLY_N])

    def test_a_body_in_flight_is_never_missing(self) -> None:
        c = make("--missing-grace-s", "0")
        add_worker(c, "w1", "qc04", "arm64", 2.2)
        w = c.workers["w1"]
        c.owner[FLY_N] = "w1"
        c.pending_adopt[FLY_N] = ("w1", time.monotonic())
        c.owner[FLY_S] = "w1"
        c.migrating[FLY_S] = {"src": "w0", "dst": "w1"}
        c.track_missing(w, set())
        c.track_missing(w, set())
        self.assertEqual((c.owner[FLY_N], c.owner[FLY_S]), ("w1", "w1"))


class NonFiniteTest(QuietTest):
    def test_non_finite_poses_are_never_stored_nor_sent_as_ghosts(self) -> None:
        c = make()
        place(c, SPREAD)

        async def go() -> None:
            link = LiveLink(c)
            await link.send({"type": "hello", "worker": "w1", "host": "qc04", "own_applied": True})
            await link.send({"type": "state", "t_ms": 32.0, "own_applied": True, "ents": {
                FLY_N: {"p": [-4.0, 5.0, 0.1], "v": [0.1, 0, 0], "yaw": 0.5},
                FLY_S: {"p": [float("nan"), 5.0, 0.1], "v": [float("inf"), 0, 0], "yaw": float("nan")},
                NAO_A: {"p": None, "v": None},
            }, "faults": {"pose_nonfinite": 2}})
            await link.close()

        asyncio.run(go())
        self.assertEqual(c.pos[FLY_N], [-4.0, 5.0, 0.1])
        self.assertEqual(c.pos[FLY_S], SPREAD[FLY_S])  # the last finite pose is kept
        self.assertEqual(c.pos[NAO_A], SPREAD[NAO_A])
        self.assertNotIn(FLY_S, c.vel)
        self.assertNotIn(FLY_S, c.yaw)
        self.assertEqual(c.workers["w1"].faults, {"pose_nonfinite": 2})
        self.assertTrue(all(all(math.isfinite(v) for v in p) for p in c.pos.values()))
        self.assertEqual(json.loads(json.dumps(c.status_doc()))["workers"]["w1"]["faults"],
                         {"pose_nonfinite": 2})

    def test_finite_vec(self) -> None:
        self.assertEqual(co.finite_vec([1, 2, 3, 4]), [1.0, 2.0, 3.0])
        self.assertIsNone(co.finite_vec([1, float("nan"), 3]))
        self.assertIsNone(co.finite_vec([1, 2]))
        self.assertIsNone(co.finite_vec(None))
        self.assertIsNone(co.finite_vec(["x", 1, 2]))


def fast_worker(c: co.Coordinator, wid: str, mode: str = "fast") -> FakeWriter:
    writer = add_worker(c, wid, f"h{wid}", "arm64", 2.2)
    c.workers[wid].mode = mode
    return writer


def gates_of(writer: FakeWriter) -> list[dict]:
    return [m for m in writer.sent if m["type"] == "gate"]


class WallPacerTest(unittest.TestCase):
    def test_anchors_at_the_base_then_follows_the_wall_clock(self) -> None:
        p = co.WallPacer(500.0)
        self.assertIsNone(p.line(100.0))
        self.assertEqual(p.advance(7000.0, 100.0), (7000.0, "anchor"))
        self.assertAlmostEqual(p.line(100.25), 7250.0)
        self.assertEqual(p.advance(7200.0, 100.25)[1], None)

    def test_slides_back_when_the_world_falls_too_far_behind(self) -> None:
        p = co.WallPacer(500.0)
        p.advance(0.0, 0.0)
        line, change = p.advance(100.0, 2.0)  # a 2 s stall: the world is at 100 ms
        self.assertEqual((line, change), (600.0, "slide_start"))
        self.assertAlmostEqual(p.slid_ms, 1400.0)
        self.assertEqual(p.slides, 1)
        self.assertAlmostEqual(p.line(2.1), 700.0)
        # Still stalled: the same episode, slid again.
        self.assertEqual(p.advance(100.0, 2.5), (600.0, None))
        self.assertEqual(p.slides, 1)
        self.assertAlmostEqual(p.slid_ms, 1900.0)
        # Debt at half the bound: not over yet.
        self.assertEqual(p.advance(450.0, 2.6)[1], None)
        # Under half the bound: the episode ends.
        line, change = p.advance(460.0, 2.6)
        self.assertEqual((round(line, 6), change), (700.0, "slide_end"))
        slid, dur = p.end_episode(2.6)
        self.assertAlmostEqual(slid, 1900.0)
        self.assertAlmostEqual(dur, 0.6)
        self.assertEqual(p.advance(500.0, 2.62)[1], None)
        self.assertEqual(p.slides, 1)

    def test_restart_re_anchors_with_no_burst(self) -> None:
        p = co.WallPacer(500.0)
        p.advance(1000.0, 10.0)
        p.reset()
        self.assertIsNone(p.line(3600.0))
        self.assertEqual(p.advance(1500.0, 3600.0), (1500.0, "anchor"))  # not 1000 + an hour

    def test_never_ahead_of_the_wall_clock(self) -> None:
        import random
        rnd = random.Random(7)
        for _trial in range(20):
            p = co.WallPacer(rnd.choice([0.0, 64.0, 500.0, 2000.0]))
            now, base = 50.0, rnd.uniform(0, 1e6)
            p.advance(base, now)
            base0, now0 = base, now
            for _ in range(500):
                now += rnd.uniform(0.0, 0.5)
                line = p.line(now)
                # The world never gets ahead of its line.
                base = min(line, base + rnd.uniform(0.0, 600.0))
                line, _ = p.advance(base, now)
                self.assertLessEqual(line, base0 + (now - now0) * 1000.0 + 1e-6)
                self.assertLessEqual(line - base, p.max_debt_ms + 1e-6)
                self.assertGreaterEqual(line, base - 1e-6)


class WallPacingTest(QuietTest):
    def test_realtime_workers_are_not_paced(self) -> None:
        c = make()
        w0 = add_worker(c, "w0", "sm00", "amd64", 2.2)  # an old hello names no mode
        w1 = fast_worker(c, "w1", "realtime")
        c.push_gates(tick=True, now=100.0)
        self.assertFalse(c.pace_on)
        for wr in (w0, w1):
            self.assertEqual(gates_of(wr), [{"type": "gate", "t_ms": 64.0}])
        self.assertIsNone(c.status_doc()["pacing"]["line_ms"])

    def test_a_fast_worker_is_always_capped(self) -> None:
        c = make()
        seen = record_events(c)
        w0 = add_worker(c, "w0", "sm00", "amd64", 2.2)
        w1 = fast_worker(c, "w1")
        for w in c.workers.values():
            w.t_ms = 1000.0
        c.push_gates(tick=True, now=100.0)
        self.assertTrue(c.pace_on)
        self.assertEqual(seen[-1]["ev"], "pace_anchor")
        def last(wr: FakeWriter) -> tuple[float, float | None]:
            g = gates_of(wr)[-1]
            return round(g["t_ms"], 6), g.get("cap_ms")

        # Anchored at the base: the first step waits for the wall clock.
        for wr in (w0, w1):
            self.assertEqual(last(wr), (968.0, 968.0))
        c.push_gates(tick=True, now=100.05)
        self.assertEqual(last(w1), (1018.0, 1018.0))
        c.push_gates(tick=True, now=100.2)  # the window gate binds now
        self.assertEqual(last(w1), (1064.0, 1168.0))
        c.push_gates(tick=True, now=101.0)  # nobody stepped for a second: the line waits at base + max lag
        self.assertEqual(last(w1), (1064.0, 1468.0))
        c.workers["w1"].mode = "realtime"
        c.push_gates(tick=True, now=101.04)
        self.assertFalse(c.pace_on)
        self.assertEqual(seen[-1]["ev"], "pace_off")
        self.assertEqual(gates_of(w1)[-1], {"type": "gate", "t_ms": 1064.0})

    def test_pace_wall_paces_realtime_workers_too(self) -> None:
        c = make("--pace", "wall")
        w0 = add_worker(c, "w0", "sm00", "amd64", 2.2)
        c.push_gates(tick=True, now=5.0)
        self.assertIn("cap_ms", gates_of(w0)[-1])

    def test_caps_are_in_each_workers_own_clock(self) -> None:
        c = make()
        fast_worker(c, "w0")
        w1 = fast_worker(c, "w1")
        c.workers["w1"].offset_ms = 10000.0  # a restarted Webots, joined behind
        c.workers["w1"].t_ms = 0.0 + 10000.0
        c.workers["w0"].t_ms = 10000.0
        c.push_gates(tick=True, now=1.0)
        c.push_gates(tick=True, now=1.1)
        g = gates_of(w1)[-1]
        # World: window gate 10064, cap 10000 + 100 - 32; sent in its clock.
        self.assertEqual((round(g["t_ms"], 6), g["cap_ms"]), (64.0, 68.0))

    def test_waiting_at_the_wall_cap_is_no_world_hold(self) -> None:
        c = make()
        for wid in ("w0", "w1"):
            fast_worker(c, wid)
            c.workers[wid].t_ms = 1000.0
        c.push_gates(tick=True, now=time.monotonic())
        for w in c.workers.values():
            self.assertGreaterEqual(w.t_ms, w.gate_sent)  # every worker waits for the clock
        c.track_world_hold()
        c.track_world_hold()
        self.assertFalse(c.hold_prev_blocked)
        for w in c.workers.values():
            w.t_ms = w.window_gate  # at the window gate: that is a hold
        c.track_world_hold()
        self.assertTrue(c.hold_prev_blocked)

    def test_a_restarted_coordinator_re_anchors_without_a_burst(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = f"{d}/coordinator-state.json"
            c = make("--state-file", path)
            fast_worker(c, "w0")
            c.workers["w0"].t_ms = 50000.0
            c.push_gates(tick=True, now=10.0)
            c.push_gates(tick=True, now=60.0)
            c.save_state_now()
            # The coordinator was down for an hour; the worker held its clock.
            r = make("--state-file", path)
            seen = record_events(r)
            w0 = fast_worker(r, "w0")
            r.workers["w0"].t_ms = 50000.0
            r.push_gates(tick=True, now=3660.0)
            self.assertEqual(gates_of(w0)[-1]["cap_ms"], 50000.0 - 32.0)
            self.assertEqual([e["ev"] for e in seen], ["pace_anchor"])
            r.push_gates(tick=True, now=3660.5)
            self.assertEqual(gates_of(w0)[-1]["cap_ms"], 50500.0 - 32.0)

    def test_pacer_re_anchors_after_every_worker_left(self) -> None:
        c = make()
        fast_worker(c, "w0")
        c.workers["w0"].t_ms = 1000.0
        c.push_gates(tick=True, now=1.0)
        c.workers["w0"].alive = False
        c.push_gates(tick=True, now=2.0)
        self.assertFalse(c.pace_on)
        w1 = fast_worker(c, "w1")
        c.workers["w1"].t_ms = 1000.0
        c.push_gates(tick=True, now=500.0)
        self.assertEqual(gates_of(w1)[-1]["cap_ms"], 968.0)

    def simulate(self, stall: tuple[float, float] | None, seconds: float = 12.0,
                 cost_ms: dict[str, float] | None = None, offsets: dict[str, float] | None = None,
                 busy: tuple[str, float, float] | None = None, join: tuple[str, float] | None = None,
                 per_message: bool = True, args: tuple[str, ...] = ()) -> dict:
        """Fast workers stepping 32 ms of sim time per cost_ms of wall time
        whenever their own clock is below their gate, on a simulated wall
        clock. The coordinator pushes gates every 20 ms (its control loop,
        tick) and, with per_message, on every state and busy message, as it
        does. Checks, at every step's end, that no worker is ahead of real
        time.

        offsets: a worker's clock offset (its Webots restarted: its own clock
        is world - offset). busy: (worker, from s, to s) inside a blocking
        scene change, stepping nothing. join: (worker, at s) a fresh Webots
        (own clock 0) that joins the running world, aligned at its hello and
        re-offset at its first report. stall: w2 frozen from..to s, still
        counted in the window."""
        c = make(*args)
        seen = record_events(c)
        cost_ms = dict(cost_ms or {"w0": 4.0, "w1": 9.0, "w2": 20.0})
        offsets = offsets or {}
        writers = {wid: fast_worker(c, wid) for wid in cost_ms if join is None or wid != join[0]}
        local = {wid: 0.0 for wid in cost_ms}
        for wid, w in c.workers.items():
            w.offset_ms = offsets.get(wid, 0.0)
            local[wid] = -w.offset_ms  # world clock 0 at the start
            w.t_ms = 0.0
        now0 = now = 1000.0
        busy_until = {wid: None for wid in cost_ms}
        gate = {wid: float("inf") for wid in cost_ms}
        ahead = []
        next_push = now
        pace_samples = []
        busy_on = False

        def refresh() -> None:
            for wid, wr in writers.items():
                gs = gates_of(wr)
                if gs:
                    gate[wid] = gs[-1]["t_ms"]

        while now < now0 + seconds:
            el = now - now0
            if join is not None and join[0] not in writers and el >= join[1]:
                wid = join[0]
                writers[wid] = fast_worker(c, wid)
                w = c.workers[wid]
                c.set_clock(w, None, 0.0)  # its hello: own clock 0
                local[wid] = 0.0
                c.push_gates(now=now)
                refresh()
            if busy is not None:
                want = busy[1] <= el < busy[2]
                if want != busy_on:
                    busy_on = want
                    w = c.workers[busy[0]]
                    w.busy = want
                    if not want:
                        w.catching_up = True
                    c.push_gates(now=now)
                    refresh()
            if now >= next_push:
                c.push_gates(now=now, tick=True)
                next_push += 0.02
                refresh()
                line = c.pacer.line(now)
                if line is not None:
                    pace_samples.append((now, min(w.t_ms for w in c.live()), line))
            for wid in writers:
                w = c.workers[wid]
                if busy_until[wid] is not None and now >= busy_until[wid]:
                    busy_until[wid] = None
                    local[wid] += 32.0
                    w.t_ms = local[wid] + w.offset_ms  # its state report
                    if w.aligning:
                        c.end_alignment(w)
                    # Real time since the pacer's first anchor (the world
                    # started at sim 0 at wall now0).
                    if w.t_ms > el * 1000.0 + 1e-6:
                        ahead.append((wid, w.t_ms, now))
                    if per_message:
                        c.push_gates(now=now)
                        refresh()
                stalled = ((stall is not None and wid == "w2" and stall[0] <= el < stall[1])
                           or (busy is not None and wid == busy[0] and busy_on))
                if busy_until[wid] is None and not stalled and local[wid] < gate[wid]:
                    busy_until[wid] = now + cost_ms[wid] / 1000.0
            now += 0.001
        gates = {wid: len(gates_of(wr)) for wid, wr in writers.items()}
        return {"c": c, "ahead": ahead, "t": {wid: w.t_ms for wid, w in c.workers.items()},
                "samples": pace_samples, "elapsed_ms": seconds * 1000.0, "events": seen,
                "gates": gates}

    def count(self, r: dict, ev: str) -> int:
        return sum(1 for e in r["events"] if e["ev"] == ev)

    def test_paced_fast_workers_run_at_real_time_and_never_ahead(self) -> None:
        r = self.simulate(None)
        self.assertEqual(r["ahead"], [])
        # Every worker keeps up with real time to within the window and one step.
        for wid, t in r["t"].items():
            self.assertGreater(t, r["elapsed_ms"] - 64.0 - 32.0 - 40.0, wid)
        self.assertEqual(r["c"].pacer.slides, 0)

    def test_a_stall_is_made_up_but_never_more_than_max_lag(self) -> None:
        r = self.simulate((3.0, 5.0))  # w2 frozen for 2 s
        c = r["c"]
        self.assertEqual(r["ahead"], [])
        # The 2 s stall: the line waited for the world, giving up 1.5 s, and
        # the world made up the last 0.5 s at full speed.
        self.assertEqual(c.pacer.slides > 0, True)
        self.assertAlmostEqual(c.pacer.slid_ms, 1500.0, delta=80.0)
        world = min(r["t"].values())
        behind = r["elapsed_ms"] - world
        self.assertAlmostEqual(behind, 1500.0, delta=150.0)
        # After the stall the slowest worker is back with the line.
        late = [(line - lo) for now, lo, line in r["samples"] if now - 1000.0 > 6.0]
        self.assertLess(max(late), 64.0 + 32.0 + 40.0)
        # During the catch-up the debt never exceeded the bound.
        self.assertLessEqual(max(line - lo for _now, lo, line in r["samples"]),
                             c.args.max_lag_ms + 64.0 + 32.0 + 40.0)



class RestartClockTest(QuietTest):
    """A planned coordinator restart onto a state file it archives (an older
    version, or another world) while the workers keep running: their clock
    offsets and the world clock come back all the same (review of #25: a
    worker whose clock was ahead got offset 0 and waited an hour)."""

    def resume(self, version: int, saved_world: dict | None) -> dict:
        with tempfile.TemporaryDirectory() as d:
            path = f"{d}/coordinator-state.json"
            # w0's Webots restarted an hour into the run (offset 1 h); w1's
            # never did.
            Path(path).write_text(json.dumps({
                "version": version, "world": saved_world, "owner": {FLY_N: "w1"},
                "checkpoints": {FLY_N: [5000.0, BANC_FLY]}, "pos": {}, "world_t_ms": 2 * HOUR_MS,
                "clocks": {"w0": {"webots_pid": 100, "host": "qc04", "offset_ms": HOUR_MS,
                                  "local_t_ms": HOUR_MS, "aligning": False},
                           "w1": {"webots_pid": 200, "host": "qc03", "offset_ms": 0.0,
                                  "local_t_ms": 2 * HOUR_MS, "aligning": False}}}))
            c, events = make_logged("--state-file", path, cfg=cfg_in(WORLD_A))
            out: dict = {"events": [e["ev"] for e in events if e["ev"].startswith("state_")],
                         "checkpoints": dict(c.checkpoints), "floor": c.world_floor_ms}

            async def go() -> None:
                l0, l1 = LiveLink(c), LiveLink(c)
                await l0.send({"type": "hello", "worker": "w0", "host": "qc04", "webots_pid": 100,
                               "own_applied": True, "t_ms": HOUR_MS + 50.0, "basic_ms": 8,
                               "agent_ms": 32, "mode": "realtime"})
                await l1.send({"type": "hello", "worker": "w1", "host": "qc03", "webots_pid": 200,
                               "own_applied": True, "t_ms": 2 * HOUR_MS + 40.0, "basic_ms": 8,
                               "agent_ms": 32, "mode": "realtime"})
                c.push_gates()
                out["offsets"] = {wid: w.offset_ms for wid, w in c.workers.items()}
                out["w1_gate"] = l1.gates()[-1]
                out["w0_gate"] = l0.gates()[-1]
                await l0.close()
                await l1.close()

            asyncio.run(go())
            return out

    def check(self, out: dict) -> None:
        self.assertEqual(out["offsets"], {"w0": HOUR_MS, "w1": 0.0})
        self.assertEqual(out["floor"], 2 * HOUR_MS)
        # Neither waits: each gate is ahead of its own clock.
        self.assertGreater(out["w1_gate"], 2 * HOUR_MS + 40.0)
        self.assertGreater(out["w0_gate"], HOUR_MS + 50.0)
        self.assertLess(out["w1_gate"], 2 * HOUR_MS + 40.0 + 64.0 + 1.0)

    def test_same_world(self) -> None:
        out = self.resume(co.STATE_VERSION, WORLD_A)
        self.check(out)
        self.assertEqual(out["events"], ["state_loaded"])
        self.assertIn(FLY_N, out["checkpoints"])

    def test_version_1_file(self) -> None:
        out = self.resume(1, None)
        self.check(out)
        self.assertEqual(out["events"], ["state_version_mismatch"])
        self.assertFalse(out["checkpoints"])  # the bodies' part is discarded

    def test_other_world(self) -> None:
        out = self.resume(co.STATE_VERSION, WORLD_B)
        self.check(out)
        self.assertEqual(out["events"], ["state_stale"])
        self.assertFalse(out["checkpoints"])


class PacingReviewTest(QuietTest):
    """The fast-mode pacing cases the review of #25 asked for, on the
    simulated wall clock of WallPacingTest.simulate."""

    simulate = WallPacingTest.simulate
    count = WallPacingTest.count

    def keeps_up(self, r: dict, wids: list[str] | None = None, slack_ms: float = 64.0 + 32.0 + 40.0) -> None:
        self.assertEqual(r["ahead"], [])
        for wid in wids or list(r["t"]):
            self.assertGreater(r["t"][wid], r["elapsed_ms"] - slack_ms, wid)

    def test_workers_with_different_clock_offsets(self) -> None:
        r = self.simulate(None, offsets={"w1": 10_000.0, "w2": HOUR_MS})
        self.keeps_up(r)
        self.assertEqual(self.count(r, "pace_slide"), 0)
        self.assertEqual(self.count(r, "pace_anchor"), 1)
        # Every gate a worker got was in its own clock.
        for wid, off in (("w1", 10_000.0), ("w2", HOUR_MS)):
            g = gates_of(r["c"].workers[wid].writer)[-1]  # type: ignore[arg-type]
            self.assertLess(abs(g["cap_ms"] + off - (r["elapsed_ms"] - 32.0)), 64.0, wid)

    def test_a_busy_worker_is_left_out_then_catches_up_never_ahead(self) -> None:
        r = self.simulate(None, busy=("w1", 3.0, 3.3))  # 300 ms: under --max-lag-ms
        self.keeps_up(r)
        # The others kept stepping while it was busy: no slide, no hold.
        self.assertEqual(self.count(r, "pace_slide"), 0)
        self.assertEqual(self.count(r, "caught_up"), 1)
        self.assertEqual(self.count(r, "lag_cap"), 0)

    def test_a_long_busy_spell_rejoins_at_the_lag_cap(self) -> None:
        # 2 s busy: it rejoins the window at the lag cap, the world waits for
        # it, and of the 2 s only --pace-debt-ms (500) is made up.
        r = self.simulate(None, busy=("w1", 3.0, 5.0), seconds=10.0)
        self.assertEqual(r["ahead"], [])
        self.assertEqual(self.count(r, "lag_cap"), 1)
        self.assertEqual([e["stage"] for e in r["events"] if e["ev"] == "pace_slide"], ["start", "end"])
        behind = r["elapsed_ms"] - min(r["t"].values())
        self.assertAlmostEqual(behind, 1500.0, delta=150.0)

    def test_a_joining_worker_aligns_with_one_step_against_its_first_gate(self) -> None:
        r = self.simulate(None, cost_ms={"w0": 4.0, "w1": 9.0, "w3": 5.0}, join=("w3", 3.0),
                          args=("--align-ms", "1000"))
        self.keeps_up(r)
        c = r["c"]
        w3 = c.workers["w3"]
        self.assertFalse(w3.aligning)
        gates = gates_of(w3.writer)  # type: ignore[arg-type]
        # Before its first report it may take exactly one step (own clock 0
        # to 32): it never steps against a gate its re-offset makes stale.
        self.assertLessEqual(gates[0]["t_ms"], 32.0)
        self.assertGreaterEqual(w3.offset_ms, 2900.0)
        self.assertIn(self.count(r, "clock_align"), (1, 2))  # at the hello (and at the first report)
        self.assertEqual(self.count(r, "pace_slide"), 0)

    def test_an_overloaded_world_logs_one_slide_episode(self) -> None:
        # Reviewer's probe: w1 needs 34 ms of wall time per 32 ms step, so
        # the world runs at about 0.94 and slides on nearly every push. That
        # was 712 pace_slide events in 30 s; now it is one episode.
        r = self.simulate(None, cost_ms={"w0": 4.0, "w1": 34.0}, seconds=30.0)
        self.assertEqual(r["ahead"], [])
        pace = min(r["t"].values()) / r["elapsed_ms"]
        self.assertAlmostEqual(pace, 32.0 / 34.0, delta=0.03)
        self.assertEqual(r["c"].pacer.slides, 1)
        self.assertLessEqual(self.count(r, "pace_slide"), 2)

    def test_a_stall_is_one_episode_with_a_start_and_an_end(self) -> None:
        r = self.simulate((3.0, 5.0))
        stages = [e["stage"] for e in r["events"] if e["ev"] == "pace_slide"]
        self.assertEqual(stages, ["start", "end"])
        end = [e for e in r["events"] if e["ev"] == "pace_slide"][-1]
        self.assertAlmostEqual(end["slid_ms"], 1500.0, delta=80.0)

    def gate_rate(self, n: int, seconds: float = 6.0) -> float:
        r = self.simulate(None, cost_ms={f"w{i}": 5.0 for i in range(n)}, seconds=seconds)
        self.assertEqual(r["ahead"], [])
        return sum(r["gates"].values()) / seconds / n

    def test_gate_traffic_is_linear_in_the_worker_count(self) -> None:
        # Reviewer's probe: 81 gates per worker per second at 6 paced workers
        # (every message re-sent every worker's cap). The cap now moves on
        # the 20 ms tick only.
        six, twelve = self.gate_rate(6), self.gate_rate(12)
        self.assertLess(six, 60.0)
        self.assertLess(twelve, 60.0)
        self.assertLess(twelve / six, 1.15)


class PacingModeTest(QuietTest):
    def test_only_fast_workers_turn_pacing_on(self) -> None:
        for mode, paced in (("fast", True), ("realtime", False), ("pause", False), ("step", False),
                            ("unknown", False)):
            c = make()
            w0 = fast_worker(c, "w0", mode)
            c.push_gates(now=10.0, tick=True)
            self.assertEqual((mode, c.pace_on), (mode, paced))
            self.assertEqual("cap_ms" in gates_of(w0)[-1], paced, mode)

    def test_a_paused_world_with_one_fast_worker_is_paced(self) -> None:
        c = make()
        fast_worker(c, "w0", "pause")
        fast_worker(c, "w1", "fast")
        c.push_gates(now=10.0, tick=True)
        self.assertTrue(c.pace_on)

    def test_the_balancer_knows_which_workers_run_in_real_time(self) -> None:
        c = make()
        for wid, mode in (("w0", "fast"), ("w1", "realtime"), ("w2", "pause")):
            fast_worker(c, wid, mode)
        states = c.worker_states()
        self.assertEqual({wid: st.realtime for wid, st in states.items()},
                         {"w0": False, "w1": True, "w2": True})

    def test_pace_debt_must_be_positive(self) -> None:
        for bad in ("0", "-5"):
            args = co.build_parser().parse_args(["--config", "x", "--pace-debt-ms", bad])
            with self.assertRaises(SystemExit):
                co.validate_args(args)
        co.validate_args(co.build_parser().parse_args(["--config", "x", "--pace-debt-ms", "250"]))

    def test_message_pushes_keep_the_cap_last_sent(self) -> None:
        c = make()
        w0 = fast_worker(c, "w0")
        c.workers["w0"].t_ms = 0.0
        c.push_gates(now=10.0, tick=True)
        c.push_gates(now=10.2, tick=True)
        cap = gates_of(w0)[-1]["cap_ms"]
        sent = len(gates_of(w0))
        for k in range(5):  # state messages between ticks: no new cap, no new gate
            c.push_gates(now=10.2 + 0.003 * k)
        self.assertEqual(len(gates_of(w0)), sent)
        c.push_gates(now=10.22, tick=True)
        self.assertGreater(gates_of(w0)[-1]["cap_ms"], cap)


class RefusalLadderTest(QuietTest):
    def setUp(self) -> None:
        super().setUp()
        self.c = make("--startup-grace-s", "0")
        place(self.c, SPREAD)
        self.w0 = add_worker(self.c, "w0", "sm00", "amd64", 2.2)
        self.w1 = add_worker(self.c, "w1", "qc04", "arm64", 2.2)
        self.seen = record_events(self.c)

    def evs(self, ev: str) -> list[dict]:
        return [e for e in self.seen if e["ev"] == ev]

    def swap_to_w1(self) -> None:
        c = self.c
        c.owner[FLY_N] = "w0"
        c.workers["w0"].last_ents = {FLY_N}
        c.checkpoints[FLY_N] = (900.0, BANC_FLY)
        c.replicas["w1"] = {FLY_N}
        c.start_migration(FLY_N, "w0", "w1", "test")
        c.on_exported(c.workers["w0"], {"type": "exported", "name": FLY_N, "state": SWAP_STATE,
                                        "t_ms": 1000.0})

    def test_a_refused_swap_fallback_goes_back_to_the_source(self) -> None:
        c = self.c
        self.swap_to_w1()
        c.on_adopted(c.workers["w1"], {"type": "adopted", "name": FLY_N, "error": "no replica"})
        self.assertEqual(adopts(self.w1)[-1]["tag"], "fallback")
        c.on_adopted(c.workers["w1"], import_refused(FLY_N, tag="fallback"))
        # Back to the source's parked replica, as it was: no world default,
        # no retry, the checkpoint kept.
        swaps = [m for m in self.w0.sent if m["type"] == "swap_in"]
        self.assertEqual(swaps, [{"type": "swap_in", "name": FLY_N, "state": SWAP_STATE,
                                  "tag": "abort_restore"}])
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertEqual(c.migrating, {})
        self.assertIn(FLY_N, c.checkpoints)
        self.assertFalse(self.evs("default_restore") + self.evs("import_retry"))
        self.assertEqual(self.evs("migrate_abort")[-1]["why"], "fallback import refused")

    def test_a_refusal_while_stopping_keeps_the_checkpoint(self) -> None:
        c = self.c
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.adopt_from_checkpoint(FLY_N, "w1", "restore")
        c.stopping = True
        c.on_adopted(c.workers["w1"], import_refused(FLY_N))
        self.assertEqual(c.checkpoints[FLY_N], (5000.0, BANC_FLY))
        self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
        self.assertEqual(self.evs("recovery_deferred")[0]["why"], "stopping")
        self.assertEqual(len(adopts(self.w0)) + len(adopts(self.w1)), 1)
        # Saved with the checkpoint, for the next coordinator.
        self.assertIn(FLY_N, c.state_doc()["checkpoints"])

    def test_a_refusal_from_a_dead_worker_is_retried_elsewhere(self) -> None:
        c = self.c
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.adopt_from_checkpoint(FLY_N, "w1", "restore")
        c.workers["w1"].alive = False
        c.on_adopted(c.workers["w1"], import_refused(FLY_N))
        self.assertEqual(adopts(self.w0)[-1]["wbt"], BANC_FLY)
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertEqual(self.evs("import_retry")[0]["refused_by"], ["w1"])

    def test_a_dead_worker_refusing_the_default_hands_it_to_a_live_one(self) -> None:
        c = self.c
        c.owner[FLY_N] = "w1"
        c.pending_adopt[FLY_N] = ("w1", time.monotonic())
        c.workers["w1"].alive = False
        c.on_adopted(c.workers["w1"], import_refused(FLY_N, source="default", tag="default_restore"))
        # The world default failed there: a live worker that may host the
        # body and has not refused the default places it instead.
        self.assertEqual(adopts(self.w0)[-1], {"type": "adopt", "name": FLY_N, "source": "default",
                                               "tag": "default_restore"})
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertEqual(self.evs("default_restore")[0]["why"], "world default refused by w1")
        self.assertFalse(self.evs("body_unrecoverable"))

    def test_no_checkpoint_and_a_dead_refuser_place_the_default_on_a_live_worker(self) -> None:
        c = self.c
        c.owner[FLY_N] = "w1"
        c.pending_adopt[FLY_N] = ("w1", time.monotonic())
        c.workers["w1"].alive = False
        c.on_adopted(c.workers["w1"], import_refused(FLY_N))
        self.assertEqual(adopts(self.w0)[-1], {"type": "adopt", "name": FLY_N, "source": "default",
                                               "tag": "default_restore"})
        self.assertEqual(c.owner[FLY_N], "w0")

    def test_older_workers_get_no_default_and_no_retry(self) -> None:
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        old0 = add_worker(c, "w0", "sm00", "amd64", 2.2, proto=1)
        w1 = add_worker(c, "w1", "qc04", "arm64", 2.2)
        seen = record_events(c)
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.adopt_from_checkpoint(FLY_N, "w1", "restore")
        c.on_adopted(c.workers["w1"], import_refused(FLY_N))
        # w0 cannot say it refused, so it is not tried: dropped, and the
        # default goes to w1, which speaks protocol 2.
        self.assertFalse(adopts(old0))
        self.assertEqual(adopts(w1)[-1]["source"], "default")
        self.assertEqual([e["refused_by"] for e in seen if e["ev"] == "checkpoint_dropped"], [["w1"]])

    def test_a_lone_older_worker_leaves_the_body_unhosted(self) -> None:
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        add_worker(c, "w0", "sm00", "amd64", 2.2, proto=1)
        old = c.workers["w0"]
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.adopt_from_checkpoint(FLY_N, "w0", "restore")
        c.on_adopted(old, import_refused(FLY_N))
        self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
        self.assertNotIn({"type": "adopt", "name": FLY_N, "source": "default", "tag": "default_restore"},
                         old.writer.sent)  # type: ignore[attr-defined]


class ProtocolTest(QuietTest):
    def test_hello_names_the_protocol_and_leases_announce_it(self) -> None:
        c = make()

        async def go() -> None:
            new, old = LiveLink(c), LiveLink(c)
            await new.send({"type": "hello", "worker": "w0", "host": "a", "own_applied": True, "proto": 2})
            await old.send({"type": "hello", "worker": "w1", "host": "b", "own_applied": True})
            self.assertEqual((c.workers["w0"].proto, c.workers["w1"].proto), (2, 1))
            workers = c.status_doc()["workers"]
            self.assertEqual((workers["w0"]["proto"], workers["w1"]["proto"]), (2, 1))
            for link in (new, old):
                leases = [m for m in link.writer.sent if m["type"] == "lease"]
                self.assertEqual(leases[-1]["proto"], co.PROTOCOL)
            await new.close()
            await old.close()

        asyncio.run(go())


class NonFiniteCheckpointTest(QuietTest):
    NAN_FLY = 'DrosophilaBancRobot { translation nan 0 0.1 name "AARNN_SLOT_09" }'
    INF_FLY = 'DrosophilaBancRobot { translation 0 -inf 0.1 name "AARNN_SLOT_09" }'

    def test_finite_text_names_may_be_nan_or_inf(self) -> None:
        self.assertTrue(co.finite_text('DEF nan Solid { translation 1 2 3 }'))
        self.assertTrue(co.finite_text('Group { children [ USE inf ] }'))
        self.assertTrue(co.finite_text('inf { translation 0 0 1 }'))  # a PROTO called inf
        self.assertTrue(co.finite_text('Robot { translation 1 2 3 # nan here is a comment\n}'))
        self.assertTrue(co.finite_text('Robot { name "nan" controllerArgs [ "inf" ] }'))
        self.assertFalse(co.finite_text('DEF nan Solid { translation 1 nan 3 }'))
        self.assertFalse(co.finite_text('Robot { velocity [ 0, -inf, 0 ] }'))
        self.assertEqual(co.node_type('DEF NM_PLAY_BALL_RED Solid { }'), "Solid")
        self.assertEqual(co.node_type(BANC_FLY), "DrosophilaBancRobot")
        self.assertIsNone(co.node_type(None))

    def test_finite_text(self) -> None:
        self.assertTrue(co.finite_text(BANC_FLY))
        self.assertTrue(co.finite_text('Robot { name "nan inf" controller "infinity" }'))
        self.assertTrue(co.finite_text('Robot { translation 1e-5 2 inflate 3 }'))
        self.assertFalse(co.finite_text(self.NAN_FLY))
        self.assertFalse(co.finite_text(self.INF_FLY))
        self.assertFalse(co.finite_text('Robot { rotation 0 0 1 NaN }'))

    def test_finite_state(self) -> None:
        self.assertTrue(co.finite_state(SWAP_STATE))
        self.assertFalse(co.finite_state(dict(SWAP_STATE, t=[float("nan"), 0, 0])))
        self.assertFalse(co.finite_state(dict(SWAP_STATE, r=[0, 0, 1])))
        self.assertFalse(co.finite_state(None))

    def test_a_non_finite_periodic_checkpoint_keeps_the_last_good_one(self) -> None:
        c = make()
        seen = record_events(c)

        async def go() -> None:
            link = LiveLink(c)
            await link.send({"type": "hello", "worker": "w1", "host": "qc04", "own_applied": True})
            c.owner[FLY_N] = "w1"
            await link.send({"type": "checkpoint", "t_ms": 1000.0, "states": {FLY_N: BANC_FLY}})
            for t in (2000.0, 3000.0):
                await link.send({"type": "checkpoint", "t_ms": t, "states": {FLY_N: self.NAN_FLY}})
            self.assertEqual(c.checkpoints[FLY_N], (1000.0, BANC_FLY))
            await link.send({"type": "checkpoint", "t_ms": 4000.0, "states": {FLY_N: BANC_FLY}})
            self.assertEqual(c.checkpoints[FLY_N], (4000.0, BANC_FLY))
            await link.close()

        asyncio.run(go())
        bad = [e for e in seen if e["ev"] == "checkpoint_nonfinite"]
        self.assertEqual(len(bad), 1)  # once per episode
        self.assertEqual(bad[0]["kept_t_ms"], 1000.0)

    def test_a_non_finite_export_is_not_imported(self) -> None:
        c = make()
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 1.8)
        w1 = add_worker(c, "w1", "qc04", "arm64", 1.8)
        c.owner[FLY_N] = "w0"
        c.checkpoints[FLY_N] = (900.0, BANC_FLY)
        c.start_migration(FLY_N, "w0", "w1", "test")
        c.on_exported(c.workers["w0"], {"type": "exported", "name": FLY_N, "wbt": self.NAN_FLY,
                                        "t_ms": 1000.0})
        self.assertEqual(adopts(w1)[-1]["wbt"], BANC_FLY)
        self.assertEqual(c.checkpoints[FLY_N], (900.0, BANC_FLY))

    def test_a_non_finite_swap_state_imports_the_checkpoint_instead(self) -> None:
        c = make()
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 1.8)
        w1 = add_worker(c, "w1", "qc04", "arm64", 1.8)
        seen = record_events(c)
        c.owner[FLY_N] = "w0"
        c.checkpoints[FLY_N] = (900.0, BANC_FLY)
        c.replicas["w1"] = {FLY_N}
        c.start_migration(FLY_N, "w0", "w1", "test")
        bad = dict(SWAP_STATE, t=[float("nan"), 5.0, 0.1])
        c.on_exported(c.workers["w0"], {"type": "exported", "name": FLY_N, "state": bad, "t_ms": 1000.0})
        self.assertFalse([m for m in w1.sent if m["type"] == "swap_in"])
        last = adopts(w1)[-1]
        self.assertEqual(last["wbt"], BANC_FLY)
        self.assertEqual(c.migrating[FLY_N]["phase"], "import")
        self.assertIsNone(c.migrating[FLY_N]["state"])
        self.assertEqual([e["why"] for e in seen if e["ev"] == "state_nonfinite"], ["swap export"])
        # It lands: the handoff completes as an import.
        c.on_adopted(c.workers["w1"], {"type": "adopted", "name": FLY_N, "t_ms": 1032.0,
                                       "pos": [-5.0, 5.0, 0.1], "tag": last["tag"]})
        self.assertEqual(c.owner[FLY_N], "w1")
        self.assertNotIn(FLY_N, c.migrating)



class RetryPolicyTest(QuietTest):
    """Reviewer's probe (retry_target.py): retries and world defaults follow
    host policy. w0 on sm00 refuses; w1 on sm01 (disabled: Gail's cores),
    w2 drained, w3 with a 16 ms physics step (a fly needs 8 ms)."""

    FLY = 'DrosophilaMelanogaster { name "AARNN_SLOT_09" }'

    def setUp(self) -> None:
        super().setUp()
        c = self.c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        self.writers = {wid: add_worker(c, wid, host, "amd64", 2.2)
                        for wid, host in (("w0", "sm00"), ("w1", "sm01"), ("w2", "qc04"), ("w3", "qc03"))}
        c.workers["w2"].drained = True
        c.workers["w3"].basic_ms = 16
        for n in list(c.owner):
            if n != FLY_N:
                c.owner[n] = "w0"  # sm01 is the least loaded
        self.seen = record_events(c)

    def evs(self, *names: str) -> list[dict]:
        return [e for e in self.seen if e["ev"] in names]

    def bad_targets(self) -> list[str]:
        return [wid for wid in ("w1", "w2", "w3") if adopts(self.writers[wid])]

    def test_no_retry_or_default_breaks_host_policy(self) -> None:
        c = self.c
        c.checkpoints[FLY_N] = (5000.0, self.FLY)
        c.adopt_from_checkpoint(FLY_N, "w0", "recover")
        c.on_adopted(c.workers["w0"], import_refused(FLY_N, tag="recover"))
        # Nobody else may take a fly: the checkpoint is dropped, and the
        # world default goes to w0, which has not refused the default.
        self.assertFalse(self.evs("import_retry"))
        self.assertEqual([e["refused_by"] for e in self.evs("checkpoint_dropped")], [["w0"]])
        self.assertEqual([e["dst"] for e in self.evs("default_restore")], ["w0"])
        # w0 refuses the default too: unhosted, never placed against policy.
        c.on_adopted(c.workers["w0"], import_refused(FLY_N, source="default", tag="default_restore"))
        self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
        self.assertEqual(len(self.evs("body_unrecoverable")), 1)
        self.assertEqual(self.bad_targets(), [])

    def test_an_eligible_worker_gets_the_retry(self) -> None:
        c = self.c
        w4 = add_worker(c, "w4", "qc05", "amd64", 2.2)
        c.checkpoints[FLY_N] = (5000.0, self.FLY)
        c.adopt_from_checkpoint(FLY_N, "w0", "recover")
        c.on_adopted(c.workers["w0"], import_refused(FLY_N, tag="recover"))
        self.assertEqual([e["dst"] for e in self.evs("import_retry")], ["w4"])
        self.assertEqual(adopts(w4)[-1]["wbt"], self.FLY)
        self.assertEqual(self.bad_targets(), [])

    def test_the_handoff_source_is_first_choice_only_when_it_qualifies(self) -> None:
        c = self.c
        add_worker(c, "w4", "qc05", "amd64", 2.2)
        add_worker(c, "w5", "qc06", "amd64", 2.2)
        for src, expect in (("w5", "w5"), ("w1", "w4")):  # w1: a disabled host
            c.owner[FLY_N] = src
            c.checkpoints[FLY_N] = (5000.0, self.FLY)
            c.refused.clear()
            c.migrating[FLY_N] = {"src": src, "dst": "w0", "T": None, "phase": "import",
                                  "wall0": time.monotonic(), "reason": "balance"}
            c.on_adopted(c.workers["w0"], import_refused(FLY_N, tag=None))
            self.assertEqual(self.evs("import_retry")[-1]["dst"], expect, src)
            self.assertNotIn("last_resort", self.evs("import_retry")[-1])
        # Round-4 review: when no worker qualifies, the source takes the
        # body back as a last resort, drained or with a coarse step: the
        # checkpoint is its live state. Round 6: never on a disabled host.
        for wid in ("w4", "w5"):
            c.workers[wid].drained = True
        for src, last_resort in (("w1", False), ("w2", True), ("w3", True)):
            c.owner[FLY_N] = src
            c.checkpoints[FLY_N] = (5000.0 + int(src[1:]), self.FLY)
            c.refused.clear()
            c.migrating[FLY_N] = {"src": src, "dst": "w0", "T": None, "phase": "import",
                                  "wall0": time.monotonic(), "reason": "balance"}
            dropped = len(self.evs("checkpoint_dropped"))
            c.on_adopted(c.workers["w0"], import_refused(FLY_N, tag=None))
            if last_resort:
                last = self.evs("import_retry")[-1]
                self.assertEqual((last["dst"], last.get("last_resort")), (src, "the handoff's source"))
                self.assertEqual(adopts(self.writers[src])[-1]["wbt"], self.FLY)
                self.assertIn(FLY_N, c.checkpoints)
            else:
                self.assertEqual(adopts(self.writers[src]), [], src)
                self.assertEqual(len(self.evs("checkpoint_dropped")), dropped + 1, src)


class RefusalMemoryTest(QuietTest):
    """One worker refuses a body (a mixed-engine fleet): the planner, the
    handoff loop and the prebuilds leave that worker alone for the body."""

    def setUp(self) -> None:
        super().setUp()
        c = self.c = make("--handoff", "async", "--startup-grace-s", "0")
        place(c, SPREAD)
        self.ws = add_worker(c, "w0", "qc03", "arm64", 2.2)
        self.wd = add_worker(c, "w1", "qc04", "arm64", 2.2)
        c.owner[FLY_N] = "w0"
        c.workers["w0"].last_ents = {FLY_N}
        c.workers["w0"].webots_pid = 100
        c.workers["w1"].webots_pid = 200
        c.checkpoints[FLY_N] = (900.0, BANC_FLY)
        self.seen = record_events(c)

    def evs(self, name: str) -> list[dict]:
        return [e for e in self.seen if e["ev"] == name]

    def exports_to_w1(self) -> int:
        return sum(1 for e in self.evs("migrate_start") if e["name"] == FLY_N and e["dst"] == "w1")

    def refused_handoff(self) -> None:
        """A planned move to w1: exported, refused there, back on w0."""
        c = self.c
        c.start_migration(FLY_N, "w0", "w1", "balance")
        c.on_exported(c.workers["w0"], {"type": "exported", "name": FLY_N, "wbt": BANC_FLY, "t_ms": 1000.0})
        tag = c.migrating[FLY_N]["T"]
        c.on_adopted(c.workers["w1"], import_refused(FLY_N, tag=tag))
        self.assertEqual(self.evs("import_retry")[-1]["dst"], "w0")
        c.on_adopted(c.workers["w0"], {"type": "adopted", "name": FLY_N, "t_ms": 1032.0,
                                       "pos": SPREAD[FLY_N], "tag": "import_retry"})
        self.assertEqual(c.owner[FLY_N], "w0")

    def propose_w1(self, rounds: int) -> None:
        """A balancer that keeps proposing the move to w1."""
        c = self.c
        now = time.monotonic()
        for k in range(rounds):
            c.unit_targets[FLY_N] = ("w1", now, "balance")
            c.start_next_handoff(now + 2.0 * k)

    def test_no_more_exports_to_the_refuser_within_the_memory(self) -> None:
        self.refused_handoff()
        self.assertEqual(self.exports_to_w1(), 1)
        self.assertEqual(self.c.refusers(FLY_N), {"w1"})  # the source's success cleared nothing else
        self.propose_w1(30)
        self.assertEqual(self.exports_to_w1(), 1)
        self.assertEqual(self.c.migrating, {})
        self.assertEqual(len(self.evs("handoff_skipped")), 1)  # once per refusal episode

    def test_the_planner_avoids_the_refuser(self) -> None:
        c = self.c
        self.refused_handoff()
        unit = next(u for u in c.build_units() if FLY_N in u.members)
        self.assertEqual(unit.avoid, ("w1",))
        states = c.worker_states()
        self.assertFalse(c.balancer.step_ok(unit, states["w1"]))
        self.assertTrue(c.balancer.step_ok(unit, states["w0"]))
        self.assertEqual(c.status_doc()["refusals"][0]["worker"], "w1")
        # Its owner drained: without the avoid list the planner would move
        # the island to w1, the only other worker (round-4 review: the old
        # assertion held with the avoid list stripped).
        c.workers["w0"].drained = True
        units = c.build_units()
        bare = [dataclasses.replace(u, avoid=()) for u in units]
        self.assertEqual(c.balancer.placement(c.worker_states(), bare).assignment.get(unit.key), "w1")
        plan = c.balancer.placement(c.worker_states(), units)
        self.assertIsNone(plan.assignment.get(unit.key))
        self.assertIn(unit.key, plan.unplaced)

    def test_the_memory_ends_with_time_a_restart_or_a_new_node_type(self) -> None:
        c = self.c
        self.refused_handoff()
        key = ("w1", FLY_N, "checkpoint")
        c.refused[key].at -= c.args.refusal_memory_s + 1
        self.assertEqual(c.refusers(FLY_N), set())
        self.propose_w1(1)
        self.assertEqual(self.exports_to_w1(), 2)  # tried again after the memory
        c.abort_migration(FLY_N, "test", owner="w0")
        c.remember_refusal(c.workers["w1"], FLY_N, "checkpoint")
        self.assertEqual(c.refusers(FLY_N), {"w1"})
        c.workers["w1"].webots_pid = 201  # its Webots restarted
        self.assertEqual(c.refusers(FLY_N), set())
        c.remember_refusal(c.workers["w1"], FLY_N, "checkpoint")
        c.checkpoints[FLY_N] = (950.0, 'DrosophilaMelanogaster { name "AARNN_SLOT_09" }')
        self.assertEqual(c.refusers(FLY_N), set())  # it refused another node type

    def test_a_refused_prebuild_cancels_the_move_and_blocks_the_handoff(self) -> None:
        c = make("--handoff", "swap", "--prebuild-wait-s", "0")
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 2.2)
        c.owner[FLY_N] = "w0"
        c.workers["w0"].last_ents = {FLY_N}
        c.checkpoints[FLY_N] = (900.0, BANC_FLY)
        seen = record_events(c)

        async def go() -> None:
            link = LiveLink(c)
            await link.send({"type": "hello", "worker": "w1", "host": "qc04", "own_applied": True,
                             "proto": 2})
            c.workers["w1"].reported = True
            now = time.monotonic()
            c.unit_targets[FLY_N] = ("w1", now, "balance")
            await link.send({"type": "prebuilt", "name": FLY_N, "error": "import failed"})
            self.assertNotIn(FLY_N, c.unit_targets)
            self.assertEqual([e["why"] for e in seen if e["ev"] == "move_cancelled"], ["prebuild refused"])
            for k in range(10):  # still proposed: never handed over
                c.unit_targets[FLY_N] = ("w1", now, "balance")
                c.start_next_handoff(now + 5.0 * k)
            await link.close()

        asyncio.run(go())
        self.assertFalse([e for e in seen if e["ev"] == "migrate_start"])



class RestartRefusalTest(QuietTest):
    """A refusal while other workers are still starting (a fleet coming back
    after a restart) does not condemn the checkpoint."""

    def setUp(self) -> None:
        super().setUp()
        c = self.c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        self.w0 = add_worker(c, "w0", "qc03", "arm64", 2.2)
        self.w1 = add_worker(c, "w1", "qc04", "arm64", 2.2)
        c.workers["w1"].reported = False  # still loading its world
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.adopt_from_checkpoint(FLY_N, "w0", "restore")
        self.seen = record_events(c)
        c.on_adopted(c.workers["w0"], import_refused(FLY_N))

    def evs(self, name: str) -> list[dict]:
        return [e for e in self.seen if e["ev"] == name]

    def test_kept_and_imported_where_the_balancer_places_it_once_reported(self) -> None:
        c = self.c
        self.assertEqual(c.checkpoints[FLY_N], (5000.0, BANC_FLY))
        self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
        self.assertEqual([e["waiting"] for e in self.evs("recovery_deferred")], [["w1"]])
        self.assertFalse(self.evs("checkpoint_dropped") + self.evs("default_restore"))
        c.retry_deferred()
        c.adopt_unhosted(time.monotonic())
        self.assertFalse(adopts(self.w1))  # not reported yet
        self.assertEqual(len(adopts(self.w0)), 1)  # and never back to the refuser
        c.workers["w1"].reported = True
        c.retry_deferred()  # the control loop's next tick
        self.assertEqual(adopts(self.w1)[-1]["wbt"], BANC_FLY)
        self.assertEqual(self.evs("import_retry")[-1]["refused_by"], ["w0"])
        self.assertEqual(len(adopts(self.w0)), 1)
        self.assertFalse(c.deferred)
        # w1 refuses too: now the checkpoint is dropped, and the default placed.
        c.on_adopted(c.workers["w1"], import_refused(FLY_N, tag="import_retry"))
        self.assertEqual([e["refused_by"] for e in self.evs("checkpoint_dropped")], [["w0", "w1"]])
        self.assertEqual(len(self.evs("default_restore")), 1)

    def test_a_starting_worker_that_dies_ends_the_wait(self) -> None:
        c = self.c
        c.workers["w1"].alive = False
        c.retry_deferred()
        self.assertFalse(c.deferred)
        self.assertEqual([e["refused_by"] for e in self.evs("checkpoint_dropped")], [["w0"]])
        self.assertEqual([e["dst"] for e in self.evs("default_restore")], ["w0"])



class UnconnectedWorkerRefusalTest(QuietTest):
    """Within the start-up grace, a worker the config names that has not
    connected yet counts as starting (the 15 December trial: one Webots was
    0.4 s behind the other)."""

    def setUp(self) -> None:
        super().setUp()
        c = self.c = make()  # the default start-up grace
        place(c, SPREAD)
        self.assertIn("w1", c.expected_workers())
        self.w0 = add_worker(c, "w0", "qc03", "arm64", 2.2)
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.adopt_from_checkpoint(FLY_N, "w0", "restore")
        self.seen = record_events(c)
        c.on_adopted(c.workers["w0"], import_refused(FLY_N))

    def evs(self, name: str) -> list[dict]:
        return [e for e in self.seen if e["ev"] == name]

    def test_it_waits_for_the_named_worker(self) -> None:
        c = self.c
        self.assertEqual([e["waiting"] for e in self.evs("recovery_deferred")], [["w1"]])
        self.assertIn(FLY_N, c.checkpoints)
        w1 = add_worker(c, "w1", "qc04", "arm64", 2.2)
        c.retry_deferred()
        self.assertEqual(adopts(w1)[-1]["wbt"], BANC_FLY)

    def test_after_the_grace_it_stops_waiting(self) -> None:
        c = self.c
        c.t0 -= c.args.startup_grace_s + 1
        c.retry_deferred()
        self.assertEqual([e["refused_by"] for e in self.evs("checkpoint_dropped")], [["w0"]])
        self.assertEqual([e["dst"] for e in self.evs("default_restore")], ["w0"])

    def test_a_named_worker_on_a_disabled_host_is_not_waited_for(self) -> None:
        c = make()
        place(c, SPREAD)
        c.saved_clocks = {"w1": {"host": "sm01"}}  # Gail's host
        add_worker(c, "w0", "qc03", "arm64", 2.2)
        self.assertEqual(c.still_starting(FLY_N, {"w0"}), [])


# Round-4 review of PR #25 (7114776..12966b8): the reviewer's probes in the
# scratchpad (test_probes.py, test_probe_*.py) as tests. Each fails on
# 12966b8.

ISLAND = {FLY_N: [-5.0, 5.0, 0.1], NAO_A: [-5.5, 5.0, 0.3], NAO_B: [-4.5, 5.0, 0.3]}


def reply_to_last_adopt(c: co.Coordinator, writers: dict[str, FakeWriter]) -> str | None:
    """The pending import's worker refuses it, with the source it was sent
    (a checkpoint or the world default). Returns that worker, or None."""
    pend = c.pending_adopt.get(FLY_N)
    if pend is None:
        return None
    sent = [m for m in adopts(writers[pend[0]]) if m["name"] == FLY_N][-1]
    source = sent.get("source") or "checkpoint"
    c.on_adopted(c.workers[pend[0]], import_refused(FLY_N, source=source, tag=sent["tag"]))
    return pend[0]


class IslandRefusalTest(QuietTest):
    """Probe A (avoid across members): a worker that refused one body of an
    island while it holds another is avoided for the whole island."""

    def test_the_island_joins_up_away_from_the_refuser(self) -> None:
        c = make("--handoff", "async", "--startup-grace-s", "0")
        place(c, dict(SPREAD, **ISLAND))
        add_worker(c, "w0", "qc03", "arm64", 2.2)
        add_worker(c, "w1", "qc04", "arm64", 2.2)
        for n in c.owner:
            c.owner[n] = "w0"
        c.owner[NAO_A] = c.owner[NAO_B] = "w1"
        c.workers["w0"].last_ents = {n for n, o in c.owner.items() if o == "w0"}
        c.workers["w1"].last_ents = {NAO_A, NAO_B}
        c.checkpoints[FLY_N] = (900.0, BANC_FLY)
        seen = record_events(c)
        c.remember_refusal(c.workers["w1"], FLY_N, "checkpoint")  # a prebuild as the fly came near
        unit = next(u for u in c.build_units() if FLY_N in u.members)
        self.assertEqual(set(unit.members), set(ISLAND))
        self.assertEqual(unit.owner, "w1")  # it holds most of the island
        self.assertIn("w1", unit.avoid)
        c.balance_round(time.monotonic())
        self.assertEqual({c.unit_targets[m][0] for m in (NAO_A, NAO_B)}, {"w0"})
        moved = c.start_next_handoff(time.monotonic())
        self.assertIn(moved, (NAO_A, NAO_B))
        self.assertEqual(c.migrating[moved]["dst"], "w0")
        self.assertFalse([e for e in seen if e["ev"] == "handoff_skipped"])

    def test_a_lost_body_is_never_recovered_onto_a_refuser_holding_its_island(self) -> None:
        # Probe test_probe_group_recovery.py: the island's plan kept its
        # owner, a refuser, and recovery sent the body there on every tick.
        c = make("--startup-grace-s", "0")
        place(c, dict(SPREAD, **{FLY_N: ISLAND[FLY_N], NAO_A: ISLAND[NAO_A]}))
        writers = {wid: add_worker(c, wid, host, "arm64", 2.2)
                   for wid, host in (("w0", "qc03"), ("w1", "qc04"), ("w2", "qc05"))}
        c.workers["w2"].reported = False  # still starting
        for n in c.owner:
            c.owner[n] = "w0"
        c.owner[NAO_A] = "w1"
        c.workers["w1"].last_ents = {NAO_A}
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.remember_refusal(c.workers["w1"], FLY_N, "checkpoint")
        c.remember_refusal(c.workers["w0"], FLY_N, "checkpoint")
        c.owner[FLY_N] = co.UNHOSTED
        self.assertEqual(c.recovery_targets([FLY_N]), {})
        for _ in range(5):  # control-loop ticks
            c.adopt_unhosted(time.monotonic())
            reply_to_last_adopt(c, writers)
            c.retry_deferred()
        self.assertEqual((adopts(writers["w0"]), adopts(writers["w1"])), ([], []))
        self.assertEqual(c.deferred[FLY_N].source, "checkpoint")
        c.workers["w2"].reported = True
        c.retry_deferred()
        self.assertEqual(adopts(writers["w2"])[-1]["wbt"], BANC_FLY)
        self.assertNotIn(FLY_N, c.deferred)


class DeferredProtocolTest(QuietTest):
    """Probe B: a deferred body never reaches a protocol 1 worker, which
    would not say if it refused it too."""

    def test_a_deferred_body_waits_for_a_protocol_2_worker(self) -> None:
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 2.2)
        wp = add_worker(c, "wp", "qc05", "arm64", 2.2, proto=1)
        w2 = add_worker(c, "w2", "qc04", "arm64", 2.2)
        c.workers["w2"].reported = False  # restarted Webots, still loading
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.adopt_from_checkpoint(FLY_N, "w0", "restore")
        c.on_adopted(c.workers["w0"], import_refused(FLY_N))
        self.assertIn(FLY_N, c.deferred)
        for k in range(3):  # adopt_unhosted runs before retry_deferred
            c.adopt_unhosted(time.monotonic() + k)
            c.retry_deferred()
        self.assertEqual(adopts(wp), [])
        self.assertIn(FLY_N, c.deferred)
        c.workers["w2"].reported = True
        c.retry_deferred()
        self.assertEqual(adopts(w2)[-1]["wbt"], BANC_FLY)

    def test_recovery_targets_are_protocol_2_workers(self) -> None:
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        add_worker(c, "w1", "qc04", "arm64", 2.2)
        add_worker(c, "wp", "qc05", "arm64", 2.2, proto=1)  # idle, so the planner's first choice
        for n in c.owner:
            c.owner[n] = "w1"
        c.owner[FLY_N] = co.UNHOSTED
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        self.assertEqual(c.recovery_targets([FLY_N]), {FLY_N: "w1"})


class DefaultDeferralTest(QuietTest):
    """Probe C: a refused world default waits like a refused checkpoint."""

    def test_it_waits_for_a_starting_worker(self) -> None:
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 2.2)
        w1 = add_worker(c, "w1", "qc04", "arm64", 2.2)
        c.workers["w1"].reported = False
        c.checkpoints.pop(FLY_N, None)
        c.default_restore(FLY_N, c.workers["w0"], why="test")
        seen = record_events(c)
        c.on_adopted(c.workers["w0"], import_refused(FLY_N, source="default", tag="default_restore"))
        self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
        self.assertEqual([(e["source"], e["waiting"]) for e in seen if e["ev"] == "recovery_deferred"],
                         [("default", ["w1"])])
        self.assertFalse([e for e in seen if e["ev"] in ("body_unrecoverable", "unhosted")])
        c.workers["w1"].reported = True
        c.adopt_unhosted(time.monotonic())
        c.retry_deferred()
        self.assertEqual([m.get("source") for m in adopts(w1)], ["default"])
        self.assertEqual(c.owner[FLY_N], "w1")
        self.assertNotIn(FLY_N, c.deferred)

    def test_it_waits_while_no_worker_is_eligible(self) -> None:
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 2.2)
        w1 = add_worker(c, "w1", "qc04", "arm64", 2.2)
        c.checkpoints.pop(FLY_N, None)
        c.default_restore(FLY_N, c.workers["w0"], why="test")
        c.workers["w0"].drained = c.workers["w1"].drained = True  # the operator drains both
        seen = record_events(c)
        c.on_adopted(c.workers["w0"], import_refused(FLY_N, source="default", tag="default_restore"))
        self.assertEqual([e["why"] for e in seen if e["ev"] == "recovery_deferred"], ["no eligible worker"])
        c.retry_deferred()
        self.assertEqual(adopts(w1), [])
        c.workers["w1"].drained = False
        c.retry_deferred()
        self.assertEqual([m.get("source") for m in adopts(w1)], ["default"])


class DrainedSourceTest(QuietTest):
    """Probe D (and test_old_drain.py): a body moved off a worker whose
    destination refuses it goes back to that worker with its state, even if
    the worker is drained or its physics step is too coarse for it, rather
    than losing the checkpoint. Decided in round 6 (design call 7): a drain
    is a soft request and is waived for the last resort; a disabled host
    never is (Round6Test)."""

    def handoff_refused(self, **source: object) -> tuple[co.Coordinator, FakeWriter, list[dict], str]:
        c = make("--handoff", "async", "--startup-grace-s", "0")
        place(c, SPREAD)
        w0 = add_worker(c, "w0", "qc03", "arm64", 2.2)
        add_worker(c, "w1", "qc04", "arm64", 2.2)
        for k, v in source.items():
            setattr(c.workers["w0"], k, v)
        c.owner[FLY_N] = "w0"
        c.workers["w0"].last_ents = {FLY_N}
        seen = record_events(c)
        c.start_migration(FLY_N, "w0", "w1", "balance")
        live = 'DrosophilaBancRobot { translation -4 6 0.1 name "AARNN_SLOT_09" }'
        c.on_exported(c.workers["w0"], {"type": "exported", "name": FLY_N, "wbt": live, "t_ms": 1000.0})
        c.workers["w0"].last_ents = set()  # its next report: the body has left
        c.on_adopted(c.workers["w1"], import_refused(FLY_N, tag=c.migrating[FLY_N]["T"]))
        return c, w0, seen, live

    def test_a_coarse_step_source_takes_the_body_back(self) -> None:
        c, w0, seen, live = self.handoff_refused(basic_ms=16)  # the fly needs 8 ms
        evs = [(e["ev"], e.get("dst")) for e in seen
               if e["ev"] in ("import_retry", "checkpoint_dropped", "default_restore")]
        self.assertEqual(evs, [("import_retry", "w0")])
        self.assertEqual(c.checkpoints[FLY_N][1], live)
        self.assertEqual(adopts(w0)[-1]["wbt"], live)

    def test_a_drained_source_takes_the_body_back(self) -> None:
        c, w0, seen, live = self.handoff_refused(drained=True)
        evs = [(e["ev"], e.get("dst"), e.get("last_resort")) for e in seen
               if e["ev"] in ("import_retry", "checkpoint_dropped", "default_restore")]
        self.assertEqual(evs, [("import_retry", "w0", "the handoff's source")])
        self.assertEqual(c.checkpoints[FLY_N][1], live)
        self.assertEqual(adopts(w0)[-1]["wbt"], live)
        # It lands: the recovery is over, w1's refusal is still remembered.
        c.on_adopted(c.workers["w0"], {"type": "adopted", "name": FLY_N, "mode": "import", "t_ms": 1100.0,
                                       "tag": adopts(w0)[-1]["tag"]})
        c.workers["w0"].last_ents = {FLY_N}
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertEqual(c.recovery_src, {})
        self.assertEqual(c.refusers(FLY_N), {"w1"})
        # The drain wants it off w0, but never straight back to the refuser.
        before = len(seen)
        now = time.monotonic()
        for k in range(5):
            c.balance_round(now + k)
            c.start_next_handoff(now + k)
        self.assertNotEqual(c.unit_targets.get(FLY_N, (None,))[0], "w1")
        self.assertNotIn(FLY_N, c.migrating)
        self.assertFalse([e for e in seen[before:] if e["ev"] == "migrate_start" and e["name"] == FLY_N])
        # The refusal memory is what holds it: once it has passed, the drain
        # tries w1 again (its Webots may import the body by then).
        for r in c.refused.values():
            r.at -= c.args.refusal_memory_s + 1
        for k in range(5, 10):
            c.balance_round(now + k)
            if c.start_next_handoff(now + k) == FLY_N:
                break
        self.assertEqual(c.migrating[FLY_N]["dst"], "w1")


class ShortMemoryLadderTest(QuietTest):
    """Probe test_probe_memory0.py: a refusal memory shorter than an import
    round trip made the ladder retry for ever; the ladder now keeps its own
    refusers, and the memory has a floor."""

    def test_the_ladder_ends_however_short_the_memory(self) -> None:
        for memory in ("0", "0.05", "900"):
            with self.subTest(memory=memory):
                c = make("--startup-grace-s", "0", "--refusal-memory-s", memory)
                place(c, SPREAD)
                writers = {wid: add_worker(c, wid, host, "arm64", 2.2)
                           for wid, host in (("w0", "qc03"), ("w1", "qc04"))}
                c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
                c.adopt_from_checkpoint(FLY_N, "w0", "recover")
                seen = record_events(c)
                for _ in range(20):
                    for r in c.refused.values():
                        r.at -= 1.0  # the import's round trip outlasts a short memory
                    if reply_to_last_adopt(c, writers) is None:
                        break
                self.assertIsNone(c.pending_adopt.get(FLY_N))
                self.assertEqual([e["dst"] for e in seen if e["ev"] == "import_retry"], ["w1"])
                self.assertEqual(len([e for e in seen if e["ev"] == "checkpoint_dropped"]), 1)
                self.assertEqual(sorted(e["dst"] for e in seen if e["ev"] == "default_restore"),
                                 ["w0", "w1"])
                self.assertEqual(len([e for e in seen if e["ev"] == "body_unrecoverable"]), 1)
                self.assertEqual(c.owner[FLY_N], co.UNHOSTED)

    def test_the_memory_has_a_floor(self) -> None:
        for bad in ("0", "30", "59.9"):
            args = co.build_parser().parse_args(["--config", "x", "--refusal-memory-s", bad])
            with self.assertRaises(SystemExit):
                co.validate_args(args)
        co.validate_args(co.build_parser().parse_args(["--config", "x", "--refusal-memory-s", "60"]))


class UnplacedLogTest(QuietTest):
    """Probe test_probe_unplaced.py: balance_unplaced was logged every
    round (every 2 s) for an unrecoverable body."""

    def test_logged_once_per_change(self) -> None:
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        writers = {wid: add_worker(c, wid, host, "arm64", 2.2)
                   for wid, host in (("w0", "qc03"), ("w1", "qc04"))}
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.adopt_from_checkpoint(FLY_N, "w0", "recover")
        while reply_to_last_adopt(c, writers) is not None:
            pass
        self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
        seen = record_events(c)
        now = time.monotonic()
        for k in range(10):
            c.balance_round(now + 2.0 * k)
        self.assertEqual(len([e for e in seen if e["ev"] == "balance_unplaced"]), 1)
        c.forget_refusals("w0", FLY_N)  # placeable again: logged once, empty (round 5)
        c.balance_round(now + 30.0)
        c.balance_round(now + 31.0)
        c.remember_refusal(c.workers["w0"], FLY_N, "checkpoint")
        c.balance_round(now + 32.0)
        logged = [e for e in seen if e["ev"] == "balance_unplaced"]
        self.assertEqual([bool(e["unplaced"]) for e in logged], [True, False, True])


class ReapFallbackTest(QuietTest):
    """Probe test_probe_reap.py (pre-existing): the recovery fallback took
    the least loaded live worker, whatever its refusals, drain, host policy
    or protocol."""

    def world(self, *argv: str) -> tuple[co.Coordinator, dict[str, FakeWriter], list[dict]]:
        c = make("--startup-grace-s", "0", *argv)
        place(c, SPREAD)
        writers = {wid: add_worker(c, wid, host, "arm64", 2.2)
                   for wid, host in (("w0", "qc03"), ("w1", "sm01"), ("w2", "qc04"))}  # w1: disabled
        for n in c.owner:
            c.owner[n] = "w0"
        c.owner[FLY_N] = "w2"
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.remember_refusal(c.workers["w0"], FLY_N, "checkpoint")
        c.workers["w2"].alive = False
        c.workers["w2"].fenced = True
        return c, writers, record_events(c)

    def test_no_recovery_against_policy_or_refusals(self) -> None:
        for placement in ("balanced", "static"):
            with self.subTest(placement=placement):
                c, writers, seen = self.world("--placement", placement)
                c.reap()
                self.assertFalse([e for e in seen if e["ev"] == "recover"])
                self.assertEqual(adopts(writers["w1"]), [])
                self.assertEqual(adopts(writers["w0"]), [])
                # It waits for the dead worker's Webots to restart (round 5).
                self.assertEqual([e["waiting"] for e in seen if e["ev"] == "recovery_deferred"], [["w2"]])
                # It never does: the one eligible worker refused the
                # checkpoint, so its world default goes there instead.
                c.deferred[FLY_N].since -= c.deferral_limit_s() + 1
                c.retry_deferred()
                self.assertEqual([e["refused_by"] for e in seen if e["ev"] == "checkpoint_dropped"], [["w0"]])
                self.assertEqual([m.get("source") for m in adopts(writers["w0"])], ["default"])
                self.assertEqual(adopts(writers["w1"]), [])

    def test_it_recovers_onto_an_eligible_worker(self) -> None:
        c, writers, seen = self.world("--placement", "static")
        w3 = add_worker(c, "w3", "qc05", "arm64", 2.2)
        c.reap()
        self.assertEqual([e["dst"] for e in seen if e["ev"] == "recover"], ["w3"])
        self.assertEqual(adopts(w3)[-1]["wbt"], BANC_FLY)

    def test_it_waits_when_no_worker_is_eligible(self) -> None:
        c, writers, seen = self.world()
        c.workers["w0"].drained = True
        c.workers["w2"].seen -= c.deferral_limit_s() + 1  # dead long ago: not restarting
        c.reap()
        self.assertEqual(c.owner[FLY_N], co.UNHOSTED)
        self.assertIn(FLY_N, c.checkpoints)
        self.assertEqual([e["why"] for e in seen if e["ev"] == "recovery_deferred"], ["no eligible worker"])
        w3 = add_worker(c, "w3", "qc05", "arm64", 2.2)
        c.retry_deferred()
        self.assertEqual(adopts(w3)[-1]["wbt"], BANC_FLY)


class Round4NitTest(QuietTest):
    def setUp(self) -> None:
        super().setUp()
        c = self.c = make("--handoff", "async", "--startup-grace-s", "0")
        place(c, SPREAD)
        self.w0 = add_worker(c, "w0", "qc03", "arm64", 2.2)
        self.w1 = add_worker(c, "w1", "qc04", "arm64", 2.2)
        c.owner[FLY_N] = "w0"
        c.workers["w0"].last_ents = {FLY_N}
        c.checkpoints[FLY_N] = (900.0, BANC_FLY)
        self.seen = record_events(c)

    def evs(self, name: str) -> list[dict]:
        return [e for e in self.seen if e["ev"] == name]

    def test_a_non_finite_swap_never_sends_a_refused_default(self) -> None:
        c = make()  # swap handoffs
        place(c, SPREAD)
        w0 = add_worker(c, "w0", "qc03", "arm64", 1.8)
        w1 = add_worker(c, "w1", "qc04", "arm64", 1.8)
        seen = record_events(c)
        c.owner[FLY_N] = "w0"
        c.checkpoints.pop(FLY_N, None)
        c.replicas["w1"] = {FLY_N}
        c.remember_refusal(c.workers["w1"], FLY_N, "default")
        c.start_migration(FLY_N, "w0", "w1", "test")
        bad = dict(SWAP_STATE, t=[float("nan"), 5.0, 0.1])
        c.on_exported(c.workers["w0"], {"type": "exported", "name": FLY_N, "state": bad, "t_ms": 1000.0})
        self.assertEqual(adopts(w1), [])
        self.assertNotIn(FLY_N, c.migrating)
        self.assertEqual([e["dst"] for e in seen if e["ev"] == "default_restore"], ["w0"])
        self.assertEqual([m.get("source") for m in adopts(w0)], ["default"])

    def test_a_successful_prebuild_ends_the_refusal(self) -> None:
        c = make("--handoff", "swap")
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 2.2)
        c.checkpoints[FLY_N] = (900.0, BANC_FLY)

        async def go() -> None:
            link = LiveLink(c)
            await link.send({"type": "hello", "worker": "w1", "host": "qc04", "own_applied": True,
                             "proto": 2})
            c.remember_refusal(c.workers["w1"], FLY_N, "checkpoint")
            self.assertEqual(c.refusers(FLY_N), {"w1"})
            await link.send({"type": "prebuilt", "name": FLY_N, "import_ms": 5.0, "busy_ms": 9.0})
            self.assertEqual(c.refusers(FLY_N), set())
            await link.close()

        asyncio.run(go())

    def test_a_skipped_handoff_is_logged_again_after_a_node_type_flip(self) -> None:
        c = self.c
        c.remember_refusal(c.workers["w1"], FLY_N, "checkpoint")
        now = time.monotonic()
        c.unit_targets[FLY_N] = ("w1", now, "balance")
        c.start_next_handoff(now)
        self.assertEqual(len(self.evs("handoff_skipped")), 1)
        c.checkpoints[FLY_N] = (950.0, 'DrosophilaMelanogaster { name "AARNN_SLOT_09" }')
        self.assertEqual(c.refusers(FLY_N), set())  # another node type: the planner looks
        c.checkpoints[FLY_N] = (990.0, BANC_FLY)  # and back
        c.unit_targets[FLY_N] = ("w1", now, "balance")
        c.start_next_handoff(now + 2.0)
        self.assertEqual(len(self.evs("handoff_skipped")), 2)
        self.assertEqual(c.migrating, {})

    def test_nothing_to_import_is_not_a_refusal(self) -> None:
        c = self.c
        c.owner[FLY_N] = co.UNHOSTED
        c.workers["w0"].last_ents = set()
        c.adopt_from_checkpoint(FLY_N, "w0", "recover")
        c.on_adopted(c.workers["w0"], {"type": "adopted", "name": FLY_N, "mode": "import",
                                       "source": "checkpoint", "error": "nothing to import",
                                       "tag": "recover"})
        self.assertEqual(c.refused, {})
        self.assertEqual([e["dst"] for e in self.evs("import_retry")], ["w1"])  # the ladder moves on
        c.on_adopted(c.workers["w1"], {"type": "adopted", "name": FLY_N, "mode": "import",
                                       "source": "checkpoint", "error": "nothing to import",
                                       "tag": "import_retry"})
        self.assertEqual(c.refused, {})
        self.assertEqual(len(self.evs("checkpoint_dropped")), 1)

    def test_a_deferral_ends_after_its_limit(self) -> None:
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        w0 = add_worker(c, "w0", "qc03", "arm64", 2.2)
        add_worker(c, "w1", "qc04", "arm64", 2.2)
        c.workers["w1"].reported = False  # connected, but it never reports
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.adopt_from_checkpoint(FLY_N, "w0", "restore")
        seen = record_events(c)
        c.on_adopted(c.workers["w0"], import_refused(FLY_N))
        self.assertIn(FLY_N, c.deferred)
        c.retry_deferred()
        self.assertIn(FLY_N, c.deferred)
        c.deferred[FLY_N].since -= c.deferral_limit_s() + 1
        c.retry_deferred()
        self.assertNotIn(FLY_N, c.deferred)
        self.assertEqual([e["refused_by"] for e in seen if e["ev"] == "checkpoint_dropped"], [["w0"]])
        self.assertEqual([m.get("source") for m in adopts(w0)][-1], "default")


# Round-5 review of PR #25 (12966b8..87d8b35): the reviewer's probes
# (r5/tests/test_r5_probes.py) as tests. Each fails on 87d8b35.

class Round5RecoveryTest(QuietTest):
    def test_the_source_stays_the_last_resort_for_the_whole_recovery(self) -> None:
        # R1: w0 (a coarse physics step since round 6, which kept host policy
        # for the last resort) holds the fly; w1 and w2 lack its PROTO.
        c = make("--handoff", "async", "--startup-grace-s", "0")
        place(c, SPREAD)
        w0 = add_worker(c, "w0", "qc03", "arm64", 2.2)
        add_worker(c, "w1", "qc04", "arm64", 2.2)
        add_worker(c, "w2", "qc05", "arm64", 2.2)
        c.owner[FLY_N] = "w0"
        c.workers["w0"].last_ents = {FLY_N}
        c.workers["w0"].basic_ms = 16  # the fly needs 8 ms
        seen = record_events(c)
        c.start_migration(FLY_N, "w0", "w1", "balance")
        live = 'DrosophilaBancRobot { translation -4 6 0.1 name "AARNN_SLOT_09" }'
        c.on_exported(c.workers["w0"], {"type": "exported", "name": FLY_N, "wbt": live, "t_ms": 1000.0})
        # w0's last report predates its export: it still lists the fly.
        c.on_adopted(c.workers["w1"], import_refused(FLY_N, tag=c.migrating[FLY_N]["T"]))
        c.workers["w0"].last_ents = set()  # its next report: the body has left
        c.on_adopted(c.workers["w2"], import_refused(FLY_N, tag="import_retry"))
        self.assertEqual([(e["dst"], e.get("last_resort")) for e in seen if e["ev"] == "import_retry"],
                         [("w2", None), ("w0", "the handoff's source")])
        self.assertFalse([e for e in seen if e["ev"] in ("checkpoint_dropped", "default_restore")])
        self.assertEqual(adopts(w0)[-1]["wbt"], live)
        c.on_adopted(c.workers["w0"], {"type": "adopted", "name": FLY_N, "t_ms": 1100.0,
                                       "pos": SPREAD[FLY_N], "tag": "import_retry"})
        self.assertEqual(c.owner[FLY_N], "w0")
        self.assertNotIn(FLY_N, c.recovery_src)

    def test_the_default_ladder_ends_when_the_body_is_found(self) -> None:
        # R2: reconcile (no adopted reply) makes w1 the owner.
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        w0 = add_worker(c, "w0", "qc03", "arm64", 2.2)
        add_worker(c, "w1", "qc04", "arm64", 2.2)
        c.workers["w1"].reported = False
        c.checkpoints.pop(FLY_N, None)
        c.default_restore(FLY_N, c.workers["w0"], why="test")
        c.on_adopted(c.workers["w0"], import_refused(FLY_N, source="default", tag="default_restore"))
        self.assertIn(FLY_N, c.deferred)
        c.workers["w1"].reported = True
        c.reconcile(c.workers["w1"], {FLY_N})
        self.assertEqual(c.owner[FLY_N], "w1")
        self.assertEqual(c.ladder, {})
        c.retry_deferred()
        self.assertNotIn(FLY_N, c.deferred)
        c.checkpoints[FLY_N] = (9000.0, BANC_FLY)
        for r in c.refused.values():
            r.at -= c.args.refusal_memory_s + 1
        self.assertEqual(c.refusers(FLY_N, "default"), set())
        c.checkpoints.pop(FLY_N)
        c.owner[FLY_N] = "w0"
        seen = record_events(c)
        c.restore_on(FLY_N, c.workers["w0"], "drop_restore")
        self.assertEqual([e.get("dst") for e in seen if e["ev"] == "default_restore"], ["w0"])
        self.assertEqual(adopts(w0)[-1].get("source"), "default")

    def test_status_shows_ladder_exclusions_coherently(self) -> None:
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 2.2)
        add_worker(c, "w1", "qc04", "arm64", 2.2)
        c.workers["w1"].reported = False  # starting: the recovery waits
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.adopt_from_checkpoint(FLY_N, "w0", "restore")
        c.on_adopted(c.workers["w0"], import_refused(FLY_N))
        row = {"worker": "w0", "name": FLY_N, "source": "checkpoint"}
        rows = c.status_doc()["refusals"]
        self.assertLess(rows[0].pop("age_s"), 5.0)
        self.assertEqual(rows, [dict(row, node_type="DrosophilaBancRobot", remembered=True, ladder=True)])
        c.refused[("w0", FLY_N, "checkpoint")].at -= c.args.refusal_memory_s + 1
        # The memory has run out; the ladder still holds w0, once.
        self.assertEqual(c.status_doc()["refusals"],
                         [dict(row, node_type=None, age_s=None, remembered=False, ladder=True)])
        deferred = c.status_doc()["deferred"][FLY_N]
        self.assertEqual((deferred["source"], deferred["why"], deferred["reason"], deferred["waiting"]),
                         ("checkpoint", "import failed", "workers still starting", ["w1"]))
        self.assertIn("since", deferred)

    def test_a_protocol_1_fleet_recovers_a_dead_workers_bodies(self) -> None:
        # R3: the coordinator deployed first; every worker still protocol 1.
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        w0 = add_worker(c, "w0", "qc03", "arm64", 2.2, proto=1)
        add_worker(c, "w1", "qc04", "arm64", 2.2, proto=1)
        for n in c.owner:
            c.owner[n] = "w1"
            c.checkpoints[n] = (1000.0, f'Robot {{ name "{n}" }}')
        c.workers["w1"].alive = False
        c.workers["w1"].fenced = True
        seen = record_events(c)
        c.reap()
        recovered = [e for e in seen if e["ev"] == "recover"]
        self.assertEqual(sorted(e["name"] for e in recovered), sorted(c.owner))
        self.assertEqual({(e["dst"], e.get("protocol")) for e in recovered}, {("w0", 1)})
        self.assertEqual(len(adopts(w0)), len(c.owner))
        self.assertEqual(c.deferred, {})
        # One import fails silently (protocol 1): it times out, and the body
        # is lost again. No second try on w0 within the refusal memory.
        c.pending_adopt.pop(FLY_N)
        c.owner[FLY_N] = co.UNHOSTED
        for k in range(5):
            c.adopt_unhosted(time.monotonic() + k)
            c.retry_deferred()
        self.assertEqual(len(adopts(w0)), len(c.owner))
        self.assertEqual(c.deferred[FLY_N].reason, "no eligible worker")
        self.assertEqual(c.status_doc()["deferred"][FLY_N]["reason"], "no eligible worker")
        c.p1_tried[("w0", FLY_N)] -= c.args.refusal_memory_s + 1
        c.retry_deferred()
        self.assertEqual(adopts(w0)[-1]["name"], FLY_N)
        self.assertEqual([e["outcome"] for e in seen if e["ev"] == "deferral_end"], ["import_sent"])

    def test_a_checkpoint_waits_for_the_only_capable_worker_to_restart(self) -> None:
        # R4: only w2 has the PROTO; w0 and w1 refused it earlier.
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 2.2)
        add_worker(c, "w1", "qc04", "arm64", 2.2)
        add_worker(c, "w2", "qc05", "arm64", 2.2)
        for n in c.owner:
            c.owner[n] = "w0"
        c.owner[FLY_N] = "w2"
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.remember_refusal(c.workers["w0"], FLY_N, "checkpoint")
        c.remember_refusal(c.workers["w1"], FLY_N, "checkpoint")
        c.workers["w2"].alive = False
        c.workers["w2"].fenced = True
        seen = record_events(c)
        c.reap()
        self.assertIn(FLY_N, c.checkpoints)
        self.assertEqual([e["waiting"] for e in seen if e["ev"] == "recovery_deferred"], [["w2"]])
        w2 = add_worker(c, "w2", "qc05", "arm64", 2.2)  # its Webots restarted and reported
        c.retry_deferred()
        self.assertEqual(adopts(w2)[-1]["wbt"], BANC_FLY)
        self.assertFalse([e for e in seen if e["ev"] == "checkpoint_dropped"])


class Round5NitTest(QuietTest):
    def test_a_starting_worker_holds_a_deferral_for_its_hosts_dead_limit(self) -> None:
        cfg = json.loads(json.dumps(CFG))
        cfg["hosts"]["qc05"] = {"dead_s": 300}  # a shared host, slow to report
        c = make("--startup-grace-s", "0", cfg=cfg)
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 2.2)
        add_worker(c, "w1", "qc05", "arm64", 2.2)
        c.workers["w1"].reported = False
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.adopt_from_checkpoint(FLY_N, "w0", "restore")
        c.on_adopted(c.workers["w0"], import_refused(FLY_N))
        self.assertEqual(c.deferral_limit_s(c.workers["w1"]), 300.0)
        c.deferred[FLY_N].since -= 100.0  # past --busy-dead-s (30 s), within the host's 300 s
        c.retry_deferred()
        self.assertIn(FLY_N, c.deferred)
        c.deferred[FLY_N].since -= 201.0
        c.retry_deferred()
        self.assertNotIn(FLY_N, c.deferred)
        self.assertNotIn(FLY_N, c.checkpoints)

    def test_a_refusal_while_stopping_logs_source_and_waiting(self) -> None:
        c = make("--startup-grace-s", "0")
        place(c, SPREAD)
        add_worker(c, "w0", "qc03", "arm64", 2.2)
        c.checkpoints[FLY_N] = (5000.0, BANC_FLY)
        c.adopt_from_checkpoint(FLY_N, "w0", "restore")
        seen = record_events(c)
        c.stopping = True
        c.on_adopted(c.workers["w0"], import_refused(FLY_N))
        ev = [e for e in seen if e["ev"] == "recovery_deferred"][-1]
        self.assertEqual((ev["why"], ev["source"], ev["waiting"]), ("stopping", "checkpoint", []))

    def test_a_non_finite_swap_state_never_goes_to_a_protocol_1_worker(self) -> None:
        c = make()  # swap handoffs
        place(c, SPREAD)
        w0 = add_worker(c, "w0", "qc03", "arm64", 1.8)
        w1 = add_worker(c, "w1", "qc04", "arm64", 1.8, proto=1)
        c.owner[FLY_N] = "w0"
        c.checkpoints.pop(FLY_N, None)
        c.replicas["w1"] = {FLY_N}
        c.start_migration(FLY_N, "w0", "w1", "test")
        bad = dict(SWAP_STATE, t=[float("nan"), 5.0, 0.1])
        c.on_exported(c.workers["w0"], {"type": "exported", "name": FLY_N, "state": bad, "t_ms": 1000.0})
        self.assertFalse([m for m in w1.sent if m["type"] in ("swap_in", "adopt")])
        self.assertNotIn(FLY_N, c.migrating)
        self.assertEqual([m.get("source") for m in adopts(w0)], ["default"])


class Round6Test(QuietTest):
    """Round-6 review (B1, r6/tests/test_r6_probes.py StaleRecoverySrc): a
    recovery left open by a lost adopted reply kept its handoff source, and
    a later recovery sent the body to that source on a disabled host."""

    def world(self, src_host: str = "qc03") -> tuple[co.Coordinator, FakeWriter, list[dict]]:
        c = make("--handoff", "async", "--startup-grace-s", "0")
        place(c, SPREAD)
        w0 = add_worker(c, "w0", src_host, "arm64", 2.2)  # the handoff's source
        add_worker(c, "w1", "qc04", "arm64", 2.2)  # the destination, refuses
        add_worker(c, "w2", "qc05", "arm64", 2.2)
        c.owner[FLY_N] = "w0"
        c.workers["w0"].last_ents = {FLY_N}
        seen = record_events(c)
        c.start_migration(FLY_N, "w0", "w1", "orphan")
        c.on_exported(c.workers["w0"], {"type": "exported", "name": FLY_N, "wbt": BANC_FLY, "t_ms": 1000.0})
        c.workers["w0"].last_ents = set()
        c.on_adopted(c.workers["w1"], import_refused(FLY_N, tag=c.migrating[FLY_N]["T"]))
        self.assertEqual(c.pending_adopt[FLY_N][0], "w2")
        self.assertEqual(c.recovery_src, {FLY_N: "w0"})
        return c, w0, seen

    def test_a_lost_adopted_reply_still_ends_the_recovery(self) -> None:
        for path in ("report", "timeout"):
            with self.subTest(path=path):
                c, w0, seen = self.world(src_host="sm01")  # Gail's host: disabled
                c.pending_adopt[FLY_N] = ("w2", time.monotonic() - c.args.adopt_timeout_s - 1)
                if path == "timeout":
                    c.workers["w2"].last_ents = {FLY_N}  # it reported the body before the timeout
                    c.expire_adopts(time.monotonic())
                else:
                    c.expire_adopts(time.monotonic())
                    c.workers["w2"].last_ents = {FLY_N}
                    c.reconcile(c.workers["w2"], {FLY_N})  # its owner reports holding it
                self.assertEqual(c.owner[FLY_N], "w2")
                self.assertEqual((c.recovery_src, c.ladder), ({}, {}))
                # Much later w1 and w2 die: the old source never gets the body.
                c.checkpoints[FLY_N] = (60000.0, BANC_FLY)
                for wid in ("w1", "w2"):
                    c.workers[wid].alive = False
                    c.workers[wid].fenced = True
                    c.workers[wid].seen -= c.deferral_limit_s() + 1
                c.reap()
                self.assertEqual(adopts(w0), [])

    def test_the_last_resort_never_breaks_host_policy(self) -> None:
        # The planner moves the fly off Gail's host; w1 and then w2 refuse it.
        c, w0, seen = self.world(src_host="sm01")
        c.on_adopted(c.workers["w2"], import_refused(FLY_N, tag="import_retry"))
        self.assertEqual(adopts(w0), [])
        self.assertFalse([e for e in seen if e.get("last_resort")])
        self.assertEqual([e["refused_by"] for e in seen if e["ev"] == "checkpoint_dropped"], [["w1", "w2"]])


if __name__ == "__main__":
    unittest.main()


class SimClock:
    """A monotonic clock the test moves."""

    def __init__(self, t: float) -> None:
        self.t = t

    def __call__(self) -> float:
        return self.t

    def wait(self, s: float) -> None:
        self.t += s


class FakeTime:
    """The time module as the coordinator sees it, with monotonic() on a
    test's clock (wall time and formatting stay real)."""

    def __init__(self, clk: SimClock) -> None:
        self.monotonic = clk

    def __getattr__(self, name: str) -> object:
        return getattr(time, name)


class Fenced(Exception):
    """The coordinator declared the waiting worker dead (its fence would stop it)."""


class GateCascadeTest(QuietTest):
    """15 December functional run: one worker stalled inside Webots' step
    held the world clock, and every other worker waited at its clock gate.
    A waiting worker's only other sign of life is its reply to the
    coordinator's checkpoint requests, so whenever those come less often
    than dead_s, a stall of dead_s took the healthy waiters with the stalled
    worker. Here the worker's real gate loop (dphys_runtime.wait_at_gate)
    runs against the coordinator's real handler, reaper, gates, leases and
    checkpoint requests, on one fake clock, with --checkpoint-s 5 (longer
    than the 3 s dead_s)."""

    def setUp(self) -> None:
        super().setUp()
        self.clk = SimClock(5000.0)
        patcher = mock.patch.object(co, "time", FakeTime(self.clk))
        patcher.start()
        self.addCleanup(patcher.stop)
        self.loop = asyncio.new_event_loop()
        self.addCleanup(self.loop.close)
        self.addCleanup(self.close_links)
        self.c = make("--checkpoint-s", "5")
        place(self.c, SPREAD)
        self.events = record_events(self.c)
        self.links: dict[str, LiveLink] = {}
        self.last_lease = self.last_cp = self.clk.t

    def close_links(self) -> None:
        for link in self.links.values():
            link.reader.feed_eof()
        self.loop.run_until_complete(asyncio.gather(*(link.task for link in self.links.values())))

    def settle(self) -> None:
        self.loop.run_until_complete(settle())

    def connect(self, wid: str, t_ms: float, ents: list[str]) -> None:
        async def go() -> LiveLink:
            link = LiveLink(self.c)
            await link.send({"type": "hello", "worker": wid, "host": "qc03", "basic_ms": 8, "agent_ms": 32,
                             "webots_pid": 4000 + int(wid[1:]), "own_applied": True, "t_ms": t_ms,
                             "proto": co.PROTOCOL},
                            {"type": "state", "t_ms": t_ms, "own_applied": True,
                             "ents": {n: {"p": SPREAD[n], "v": [0, 0, 0]} for n in ents}})
            return link

        self.links[wid] = self.loop.run_until_complete(go())

    def run_for(self, seconds: float) -> None:
        """The coordinator's control loop for that long, in its 20 ms ticks:
        reaper, gates, leases (0.5 s) and checkpoint requests."""
        end = self.clk.t + seconds
        while self.clk.t < end - 1e-12:
            self.clk.t = min(end, self.clk.t + 0.02)
            self.settle()
            self.c.reap()
            self.c.push_gates(tick=True)
            if self.clk.t - self.last_lease >= 0.5:
                self.last_lease = self.clk.t
                self.c.send_leases()
            if self.clk.t - self.last_cp >= self.c.args.checkpoint_s:
                self.last_cp = self.clk.t
                for w in self.c.live():
                    w.send({"type": "checkpoint"})
            self.settle()

    def wait_at_gate(self, wid: str, sim_ms: float) -> tuple[str, rt.Gate, list[float]]:
        """The worker's gate loop on its LiveLink; returns why it ended, its
        gate, and when it sent each message."""
        test, link = self, self.links[wid]
        gate, lease = rt.Gate(), {"fence": True, "dead_s": None}
        sent: list[float] = []

        def handle(msg: dict) -> None:
            if msg["type"] == "gate":
                gate.on_gate(msg)
            elif msg["type"] == "lease":
                lease.update(fence=msg["fence"], dead_s=msg["dead_s"])
                gate.on_lease(msg)
            elif msg["type"] == "checkpoint":  # the worker answers from its gate loop
                end.send({"type": "checkpoint", "t_ms": sim_ms, "states": {}})

        class End:
            last_rx = last_tx = test.clk.t
            read = 0

            def connected(self) -> bool:
                return True

            def ensure(self) -> None:
                pass

            def send(self, msg: dict) -> None:
                link.reader.feed_data((json.dumps(msg) + "\n").encode())
                self.last_tx = test.clk.t
                sent.append(test.clk.t)
                test.settle()

            def poll(self, timeout: float) -> list[dict]:
                test.run_for(timeout)
                if not test.c.workers[wid].alive:
                    raise Fenced(test.clk.t)
                new, self.read = link.writer.sent[self.read:], len(link.writer.sent)
                if new:
                    self.last_rx = test.clk.t
                return new

        end = End()
        for msg in link.writer.sent:  # what the coordinator said before the wait: lease, gate
            handle(msg)
        end.read = len(link.writer.sent)
        why = rt.wait_at_gate(gate, sim_ms, end, lease, lambda: False, lambda: False, handle,
                              clock=self.clk, sleep=self.clk.wait)
        return why, gate, sent

    def deaths(self) -> dict[str, dict]:
        return {e["worker"]: {**e, "at": e["_at"]} for e in self.events if e["ev"] == "worker_dead"}

    def stamp_events(self) -> None:
        orig = self.c.event

        def event(**kw: object) -> None:
            orig(**kw, _at=self.clk.t)

        self.c.event = event  # type: ignore[method-assign]

    def start(self) -> float:
        """w0 holds every body and is the window base; w1 (this version) and
        w2 (an older worker, no gate_wait) are at their gates, 64 ms ahead.
        Then w0 freezes inside a step: it never sends again."""
        self.stamp_events()
        self.connect("w0", 1000.0, sorted(self.c.owner))
        self.connect("w1", 1064.0, [])
        self.connect("w2", 1064.0, [])
        self.assertEqual(last_gate(self.links["w1"].writer), 1064.0)
        return self.clk.t

    def test_a_waiter_outlives_the_stalled_worker(self) -> None:
        t0 = self.start()
        why, gate, sent = self.wait_at_gate("w1", 1064.0)
        dead = self.deaths()
        # The stalled worker is declared dead dead_s after its last report,
        # exactly as before; so is the older waiter, which has nothing to say.
        for wid in ("w0", "w2"):
            self.assertGreater(dead[wid]["at"] - t0, 3.0)
            self.assertLessEqual(dead[wid]["at"] - t0, 3.0 + 0.02 + 1e-9)
            self.assertEqual((dead[wid]["last_msg"], dead[wid]["limit_s"]), ("state", 3.0))
        # The waiter is not: its gate opens as soon as the stalled worker is
        # out of the window.
        self.assertNotIn("w1", dead)
        self.assertTrue(self.c.workers["w1"].alive)
        self.assertEqual(why, "open")
        self.assertEqual(gate.gate_ms, 1128.0)
        self.assertEqual(self.clk.t, dead["w0"]["at"])
        self.assertGreaterEqual(self.c.workers["w1"].gate_waits, 11)
        gaps = [b - a for a, b in zip([t0] + sent, sent + [self.clk.t])]
        self.assertLessEqual(max(gaps), rt.GATE_HEARTBEAT_S + rt.GATE_POLL_S + 1e-9)
        workers = self.c.status_doc()["workers"]
        self.assertEqual((workers["w1"]["gate_waits"] > 0, workers["w2"]["gate_waits"]), (True, 0))
        # Its gate open, w1 steps and freezes inside that step: silent from
        # its last heartbeat, it is declared dead dead_s later, as before.
        self.run_for(4.0)
        d1 = self.deaths()["w1"]
        self.assertEqual(d1["last_msg"], "gate_wait")
        self.assertGreater(d1["at"] - sent[-1], 3.0)
        self.assertLessEqual(d1["at"] - sent[-1], 3.0 + 0.02 + 1e-9)

    def test_without_the_heartbeat_the_waiter_dies_with_it(self) -> None:
        # The loop as it was (no gate_wait): the 15 December cascade. Also
        # what an older worker still does under this coordinator.
        t0 = self.start()
        with mock.patch.object(rt, "gate_heartbeat_s", lambda _dead_s: math.inf):
            with self.assertRaises(Fenced) as caught:
                self.wait_at_gate("w1", 1064.0)
        dead = self.deaths()
        self.assertEqual(set(dead), {"w0", "w1", "w2"})
        self.assertEqual(dead["w1"]["at"], dead["w0"]["at"])
        self.assertEqual(caught.exception.args[0], dead["w0"]["at"])
        self.assertLessEqual(dead["w0"]["at"] - t0, 3.0 + 0.02 + 1e-9)

    def test_checkpoint_replies_alone_kept_it_alive_at_the_default_period(self) -> None:
        # With checkpoint requests every 1 s (the default --checkpoint-s) a
        # waiter that answers them was never silent for dead_s, heartbeat or
        # not: the heartbeat removes that dependence on the period.
        self.c.args.checkpoint_s = 1.0
        self.start()
        with mock.patch.object(rt, "gate_heartbeat_s", lambda _dead_s: math.inf):
            why, _gate, sent = self.wait_at_gate("w1", 1064.0)
        self.assertEqual(why, "open")
        self.assertEqual(set(self.deaths()), {"w0", "w2"})
        self.assertEqual(self.c.workers["w1"].gate_waits, 0)
        self.assertGreaterEqual(len(sent), 3)  # checkpoint replies


class GateWaitProtocolTest(QuietTest):
    """gate_wait and mixed versions on the coordinator's side."""

    def test_unknown_early_and_late_messages_are_harmless(self) -> None:
        c = make()
        seen = record_events(c)
        run_session(c, [
            {"type": "gate_wait"},  # before any hello: no worker yet, ignored
            {"type": "hello", "worker": "w0", "host": "qc03", "own_applied": True, "t_ms": 1000.0},
            {"type": "gate_wait"},
            {"type": "some_later_message", "x": 1},  # a newer worker's: a sign of life, ignored
            {"type": "state", "t_ms": 1032.0, "own_applied": True, "ents": {}},
        ])
        self.assertEqual([e for e in seen if e["ev"] == "link_error"], [])
        w = c.workers["w0"]
        self.assertEqual((w.gate_waits, w.last_msg, w.t_ms), (1, "state", 1032.0))
        # An older worker never sends it.
        old = make()
        run_session(old, [{"type": "hello", "worker": "w1", "host": "qc03", "own_applied": True},
                          {"type": "state", "t_ms": 32.0, "own_applied": True, "ents": {}}])
        self.assertEqual(old.workers["w1"].gate_waits, 0)

    def test_a_heartbeat_does_not_move_the_clock_or_the_gates(self) -> None:
        c = make()

        async def go() -> None:
            l0, l1 = LiveLink(c), LiveLink(c)
            await l0.send({"type": "hello", "worker": "w0", "host": "a", "own_applied": True},
                          {"type": "state", "t_ms": 1000.0, "own_applied": True, "ents": {}})
            await l1.send({"type": "hello", "worker": "w1", "host": "b", "own_applied": True},
                          {"type": "state", "t_ms": 1064.0, "own_applied": True, "ents": {}})
            before = (len(l0.writer.sent), len(l1.writer.sent))
            await l1.send(*[{"type": "gate_wait"}] * 5)
            self.assertEqual((len(l0.writer.sent), len(l1.writer.sent)), before)
            self.assertEqual(c.workers["w1"].t_ms, 1064.0)
            await l0.close()
            await l1.close()

        asyncio.run(go())

    def test_a_dead_worker_is_not_revived_by_its_heartbeat(self) -> None:
        c = make()
        seen = record_events(c)

        async def go() -> None:
            link = LiveLink(c)
            await link.send({"type": "hello", "worker": "w0", "host": "a", "own_applied": True},
                            {"type": "state", "t_ms": 1000.0, "own_applied": True, "ents": {}})
            c.workers["w0"].seen -= 3.5
            c.reap()
            self.assertFalse(c.workers["w0"].alive)
            sent = len(link.writer.sent)
            await link.send({"type": "gate_wait"})
            c.reap()
            c.send_leases()
            c.push_gates()
            self.assertFalse(c.workers["w0"].alive)
            self.assertEqual(len(link.writer.sent), sent)  # no lease, no gate
            await link.close()

        asyncio.run(go())
        dead = [e for e in seen if e["ev"] == "worker_dead"]
        self.assertEqual(len(dead), 1)
        self.assertEqual((dead[0]["last_msg"], dead[0]["limit_s"]), ("state", 3.0))
        self.assertGreaterEqual(dead[0]["silent_s"], 3.5)
