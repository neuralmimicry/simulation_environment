# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Unit tests for the distributed-physics load balancer (scripts/dphys/balancer.py)."""

from __future__ import annotations

import dataclasses
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from balancer import (  # noqa: E402
    Balancer,
    BalancerConfig,
    HostPolicy,
    Unit,
    WorkerState,
    unit_key,
)

# The six-robot fleet plus two props, as islands of one body each.
FLEET = {
    "AARNN_NETWORK_SHARED_SNN": (4.4, "room_e", 16),
    "AARNN_NETWORK_NAO_0": (4.4, "room_w", 16),
    "AARNN_NETWORK_CELEGANS_01": (4.0, "centre", 8),
    "AARNN_SLOT_06": (20.0, "orchard_s", 8),
    "AARNN_SLOT_09": (20.0, "orchard_n", 8),
    "AARNN_SLOT_07": (1.5, "stream", 8),
    "NM_PLAY_BALL_RED": (0.05, "room_e", 32),
    "NM_PLAY_CRATE": (0.05, "room_w", 32),
}


def units(owner: dict[str, str | None], **overrides: object) -> list[Unit]:
    out = []
    for name, (cost, cell, step) in FLEET.items():
        out.append(Unit(unit_key([name]), (name,), cost, cell, owner.get(name), step,
                        **overrides))  # type: ignore[arg-type]
    return out


def pool(**extra: WorkerState) -> dict[str, WorkerState]:
    """sm00 (world host) plus two qc arm64 workers; sm01 present but off by policy."""
    workers = {
        "w0": WorkerState("w0", "sm00", "amd64", 4, 16000, 2.15, world_host=True),
        "w1": WorkerState("w1", "qc04", "arm64", 2, 6000, 2.2),
        "w2": WorkerState("w2", "qc03", "arm64", 2, 8000, 2.2),
        "w3": WorkerState("w3", "qc03", "arm64", 2, 8000, 2.2),
        "s1": WorkerState("s1", "sm01", "amd64", 2, 4000, 2.15),
    }
    workers.update(extra)
    return workers


def hosts() -> dict[str, HostPolicy]:
    return {"sm01": HostPolicy(enabled=False), "sm00": HostPolicy(max_share=0.5)}


def place_all(balancer: Balancer, workers: dict[str, WorkerState], owner: dict[str, str | None],
              now: float = 0.0, rounds: int = 20) -> dict[str, str]:
    """Run plan rounds, applying moves, until no move is proposed."""
    owner = dict(owner)
    for i in range(rounds):
        plan = balancer.plan(workers, units(owner), now + i * 1000.0)
        if not plan.moves:
            return owner
        for move in plan.moves:
            for m in move.members:
                owner[m] = move.dst
            balancer.record_move(move.members, now + i * 1000.0)
    raise AssertionError("placement did not settle")


class InitialPlacement(unittest.TestCase):
    def test_unowned_fleet_is_spread_heaviest_first(self) -> None:
        b = Balancer(BalancerConfig(), hosts())
        plan = b.plan(pool(), units({}), 0.0)
        self.assertEqual(plan.unplaced, [])
        self.assertEqual({m.reason for m in plan.moves}, {"orphan"})
        # Each fly gets a worker to itself: the fly island bounds the world.
        fly_workers = {plan.assignment[unit_key(["AARNN_SLOT_06"])],
                       plan.assignment[unit_key(["AARNN_SLOT_09"])]}
        self.assertEqual(len(fly_workers), 2)
        for wid in fly_workers:
            held = [k for k, w in plan.assignment.items() if w == wid]
            self.assertEqual(len(held), 1, f"{wid} holds {held}")
        self.assertIn(plan.bound_by, {unit_key(["AARNN_SLOT_06"]), unit_key(["AARNN_SLOT_09"])})

    def test_both_architectures_are_used(self) -> None:
        b = Balancer(BalancerConfig(), hosts())
        plan = b.plan(pool(), units({}), 0.0)
        self.assertEqual(set(plan.arch_share), {"amd64", "arm64"})
        self.assertEqual(set(plan.assignment.values()), {"w0", "w1", "w2", "w3"})

    def test_disabled_host_gets_nothing(self) -> None:
        b = Balancer(BalancerConfig(), hosts())
        plan = b.plan(pool(), units({}), 0.0)
        self.assertNotIn("s1", plan.assignment.values())
        self.assertNotIn("s1", plan.eligible)

    def test_slower_worker_carries_less(self) -> None:
        # Two workers only; the arm64 one calibrated at half the rate.
        workers = {"a": WorkerState("a", "h1", "amd64", 4, 8000, 2.2),
                   "b": WorkerState("b", "h2", "arm64", 4, 8000, 1.1)}
        b = Balancer(BalancerConfig(world_host_ms=0.0))
        plan = b.plan(workers, units({}), 0.0)
        cost = {"a": 0.0, "b": 0.0}
        for key, wid in plan.assignment.items():
            cost[wid] += sum(FLEET[m][0] for m in key.split("+"))
        self.assertGreater(cost["a"], cost["b"])
        self.assertAlmostEqual(plan.speed["b"], 0.5, places=3)

    def test_step_constraint(self) -> None:
        # A 16 ms worker may hold NAOs and props, never a fly, the worm or the fish.
        workers = {"n": WorkerState("n", "h1", "amd64", 4, 8000, 2.2, basic_ms=16),
                   "f": WorkerState("f", "h2", "arm64", 4, 8000, 2.2, basic_ms=8)}
        b = Balancer(BalancerConfig())
        plan = b.plan(workers, units({}), 0.0)
        for key, wid in plan.assignment.items():
            if wid == "n":
                self.assertTrue(all(FLEET[m][2] >= 16 for m in key.split("+")), key)

    def test_no_usable_worker_is_reported(self) -> None:
        workers = {"s1": WorkerState("s1", "sm01", "amd64", 2, 4000, 2.15)}
        b = Balancer(BalancerConfig(), hosts())
        plan = b.plan(workers, units({}), 0.0)
        self.assertEqual(len(plan.unplaced), len(FLEET))
        self.assertEqual(plan.assignment, {})

    def test_low_memory_worker_is_not_used(self) -> None:
        workers = pool(w4=WorkerState("w4", "qc04", "arm64", 2, 512, 2.2))
        b = Balancer(BalancerConfig(), hosts())
        plan = b.plan(workers, units({}), 0.0)
        self.assertNotIn("w4", plan.eligible)


class Stickiness(unittest.TestCase):
    def test_settled_placement_proposes_nothing(self) -> None:
        b = Balancer(BalancerConfig(max_moves=2), hosts())
        owner = place_all(b, pool(), {})
        for i in range(5):
            plan = b.plan(pool(), units(owner), 10_000.0 + i)
            self.assertEqual(plan.moves, [], f"round {i}: {plan.moves}")

    def test_small_imbalance_is_kept(self) -> None:
        # Two equal workers; NAOs 4.4 + 4.4 against worm 4.0 + fish 1.5: the
        # difference is far below 15 % of the maximum after any single move.
        workers = {"a": WorkerState("a", "h1", "amd64", 4, 8000, 2.2),
                   "b": WorkerState("b", "h2", "arm64", 4, 8000, 2.2)}
        owner = {"AARNN_NETWORK_SHARED_SNN": "a", "AARNN_NETWORK_NAO_0": "a",
                 "AARNN_NETWORK_CELEGANS_01": "b", "AARNN_SLOT_07": "b",
                 "NM_PLAY_BALL_RED": "a", "NM_PLAY_CRATE": "b"}
        b = Balancer(BalancerConfig(world_host_ms=0.0))
        robots = [u for u in units(owner) if u.members[0] in owner]
        plan = b.plan(workers, robots, 0.0)
        self.assertEqual(plan.moves, [])

    def test_large_imbalance_moves_one_island_per_round(self) -> None:
        workers = {"a": WorkerState("a", "h1", "amd64", 4, 8000, 2.2),
                   "b": WorkerState("b", "h2", "arm64", 4, 8000, 2.2)}
        owner = {name: "a" for name in FLEET}
        b = Balancer(BalancerConfig(max_moves=1))
        plan = b.plan(workers, units(owner), 0.0)
        self.assertEqual(len(plan.moves), 1)
        self.assertEqual(plan.moves[0].reason, "balance")
        self.assertEqual(plan.moves[0].dst, "b")
        self.assertGreater(plan.moves[0].gain_ms, 0)

    def test_cooldown_holds_a_recently_moved_island(self) -> None:
        workers = {"a": WorkerState("a", "h1", "amd64", 4, 8000, 2.2),
                   "b": WorkerState("b", "h2", "arm64", 4, 8000, 2.2)}
        owner = {name: "a" for name in FLEET}
        b = Balancer(BalancerConfig(max_moves=1, cooldown_s=30.0))
        first = b.plan(workers, units(owner), 0.0).moves[0]
        b.record_move(first.members, 100.0)
        # Undo the move as if it had not happened: the same island is cooling.
        again = b.plan(workers, units(owner), 110.0)
        self.assertTrue(all(m.unit != first.unit for m in again.moves))
        # Past the cooldown it may move again (the plans above were not
        # applied, so region owners, the tie-breaker, may favour another fly).
        cooled = Balancer(BalancerConfig(max_moves=1, cooldown_s=30.0))
        cooled.record_move(first.members, 100.0)
        self.assertEqual(cooled.plan(workers, units(owner), 200.0).moves[0].unit, first.unit)

    def test_region_owner_is_sticky(self) -> None:
        workers = {"a": WorkerState("a", "h1", "amd64", 4, 8000, 2.2),
                   "b": WorkerState("b", "h2", "arm64", 4, 8000, 2.2)}
        b = Balancer(BalancerConfig(), region_owner={"room_e": "a"})
        room = [Unit("x", ("x",), 1.0, "room_e", "a"), Unit("y", ("y",), 1.1, "room_e", "b")]
        self.assertEqual(b.plan(workers, room, 0.0).region_owner["room_e"], "a")
        room = [Unit("x", ("x",), 1.0, "room_e", "a"), Unit("y", ("y",), 3.0, "room_e", "b")]
        self.assertEqual(b.plan(workers, room, 0.0).region_owner["room_e"], "b")

    def test_empty_region_of_a_dead_worker_moves(self) -> None:
        workers = {"a": WorkerState("a", "h1", "amd64", 4, 8000, 2.2),
                   "b": WorkerState("b", "h2", "arm64", 4, 8000, 2.2, alive=False)}
        b = Balancer(BalancerConfig(), region_owner={"stream": "b"})
        plan = b.plan(workers, [Unit("x", ("x",), 1.0, "room_e", "a")], 0.0)
        self.assertEqual(plan.region_owner["stream"], "a")


class Failures(unittest.TestCase):
    def test_dead_worker_islands_move_without_hysteresis(self) -> None:
        b = Balancer(BalancerConfig(max_moves=0), hosts())
        owner = place_all(Balancer(BalancerConfig(), hosts()), pool(), {})
        workers = pool()
        lost = "w2"
        workers[lost].alive = False
        plan = b.plan(workers, units(owner), 0.0)
        moved = {m.unit for m in plan.moves}
        expected = {k for k, w in ((unit_key([n]), owner[n]) for n in FLEET) if w == lost}
        self.assertEqual(moved, expected)
        self.assertTrue(all(m.reason == "orphan" for m in plan.moves))
        self.assertNotIn(lost, plan.assignment.values())

    def test_recovery_spreads_over_live_workers(self) -> None:
        b = Balancer(BalancerConfig(), hosts())
        workers = pool()
        held: list[Unit] = []
        chosen = []
        for name in ("AARNN_SLOT_06", "AARNN_SLOT_09", "AARNN_NETWORK_SHARED_SNN"):
            cost, cell, step = FLEET[name]
            wid = b.choose_worker(workers, held, cost, cell, step)
            self.assertIsNotNone(wid)
            chosen.append(wid)
            held.append(Unit(unit_key([name]), (name,), cost, cell, wid, step))
        self.assertEqual(len(set(chosen[:2])), 2, chosen)
        self.assertEqual(b.region_owner, {})  # recovery placement changes no sticky state

    def test_host_share_cap_sheds_islands(self) -> None:
        # Everything starts on sm00, which may carry at most half the cost.
        owner = {name: "w0" for name in FLEET}
        b = Balancer(BalancerConfig(max_moves=0), hosts())
        plan = b.plan(pool(), units(owner), 0.0)
        self.assertTrue(plan.moves)
        self.assertTrue(all(m.reason == "host_cap" for m in plan.moves))
        self.assertLessEqual(plan.host_share["sm00"], 0.5 + b.cfg.share_tolerance)

    def test_islands_on_disabled_host_are_moved_off(self) -> None:
        owner = {name: "s1" for name in FLEET}
        b = Balancer(BalancerConfig(), hosts())
        plan = b.plan(pool(), units(owner), 0.0)
        self.assertNotIn("s1", plan.assignment.values())
        self.assertEqual(len(plan.assignment), len(FLEET))

    def test_pinned_island_goes_to_its_worker_and_stays(self) -> None:
        b = Balancer(BalancerConfig(max_moves=3), hosts())
        pinned = {name: ("w1" if name == "AARNN_NETWORK_SHARED_SNN" else None) for name in FLEET}
        owner: dict[str, str | None] = {name: "w0" for name in FLEET}
        us = [Unit(u.key, u.members, u.cost_ms, u.cell, u.owner, u.max_step_ms,
                   pinned=pinned[u.members[0]]) for u in units(owner)]
        plan = b.plan(pool(), us, 0.0)
        self.assertEqual(plan.assignment[unit_key(["AARNN_NETWORK_SHARED_SNN"])], "w1")
        self.assertIn("pin", {m.reason for m in plan.moves})

    def test_unmovable_island_is_left_alone(self) -> None:
        workers = {"a": WorkerState("a", "h1", "amd64", 4, 8000, 2.2),
                   "b": WorkerState("b", "h2", "arm64", 4, 8000, 2.2)}
        owner = {name: "a" for name in FLEET}
        frozen = units(owner, movable=False)
        plan = Balancer(BalancerConfig(max_moves=5)).plan(workers, frozen, 0.0)
        self.assertEqual(plan.moves, [])


class Learning(unittest.TestCase):
    def test_correction_follows_measured_step_time(self) -> None:
        w = WorkerState("a", "h1", "amd64", 4, 8000, 2.2)
        b = Balancer(BalancerConfig(correction_alpha=1.0, base_ms=0.0))
        # Predicted 4.4 ms per step at speed 1; measured 8.8 ms: half as fast.
        self.assertAlmostEqual(b.observe(w, 4.4, 8.8), 0.5, places=6)
        self.assertAlmostEqual(b.speed(w), 0.5, places=6)

    def test_correction_is_bounded_and_smoothed(self) -> None:
        w = WorkerState("a", "h1", "amd64", 4, 8000, 2.2)
        b = Balancer(BalancerConfig(correction_alpha=0.5, correction_max=2.0, base_ms=0.0))
        b.observe(w, 20.0, 1.0)  # 20x faster than predicted: clamped to 2, half way
        self.assertAlmostEqual(b.correction["a"], 1.5, places=6)
        self.assertEqual(b.observe(w, 1.0, 0.0), 1.5)  # no sample, no change

    def test_paced_step_never_lowers_the_correction(self) -> None:
        # 14 Dec soak: an idle realtime worker reported ~7.5 ms per 8 ms step
        # for a 0.2 ms prediction, and its correction sank to the floor.
        w = WorkerState("a", "h1", "amd64", 2, 3072, 2.2)
        b = Balancer(BalancerConfig(correction_alpha=1.0))
        self.assertEqual(b.observe(w, 0.1, 7.5), 1.0)
        self.assertEqual(b.observe(w, 0.1, 8.1), 1.0)  # within the floor
        self.assertLess(b.observe(w, 4.0, 9.0), 1.0)  # slower than real time: learnt
        b.correction["a"] = 0.6
        self.assertEqual(b.observe(w, 0.1, 7.5), 0.6)  # paced: no lower, no higher
        self.assertGreater(b.observe(w, 12.0, 7.5), 0.6)  # fast enough to show it

    def test_a_fast_mode_step_is_measured_even_under_basic_ms(self) -> None:
        # Fast mode: no real-time sleep inside the step, so a short step is the
        # step's own cost, and a worker slower than believed is learnt.
        w = WorkerState("a", "h1", "amd64", 2, 3072, 2.2, realtime=False)
        b = Balancer(BalancerConfig(correction_alpha=1.0, base_ms=0.0))
        b.correction["a"] = 2.0
        self.assertAlmostEqual(b.observe(w, 4.0, 7.5), 4.0 / 7.5, places=6)
        rt = WorkerState("b", "h2", "amd64", 2, 3072, 2.2)  # real-time mode (the default)
        b.correction["b"] = 2.0
        self.assertEqual(b.observe(rt, 4.0, 7.5), 2.0)

    def test_idle_correction_relaxes_toward_one(self) -> None:
        b = Balancer(BalancerConfig(idle_relax_s=100.0))
        self.assertEqual(b.relax("a", 50.0), 1.0)  # nothing learnt: nothing to do
        b.correction["a"] = 0.5
        self.assertAlmostEqual(b.relax("a", 100.0), 0.75, places=6)
        self.assertAlmostEqual(b.relax("a", 100.0), 0.875, places=6)
        b.correction["b"] = 1.8
        self.assertAlmostEqual(b.relax("b", 200.0), 1.2, places=6)
        self.assertEqual(b.relax("b", 0.0), b.correction["b"])

    def test_parked_replicas_count_in_load_and_learning(self) -> None:
        # 14 Dec soak: sm01's workers held one live fly and parked fly
        # replicas; measured against the live fly alone their correction
        # sank to the floor (0.5). Counted, the same step time learns 1.
        b = Balancer(BalancerConfig(correction_alpha=1.0, base_ms=0.0))
        bare = WorkerState("a", "sm01", "amd64", 2, 3072, 2.2)
        parked = WorkerState("a", "sm01", "amd64", 2, 3072, 2.2, extra_ms=20.0)
        self.assertAlmostEqual(b.load_of(parked, 20.0), 2 * b.load_of(bare, 20.0), places=6)
        self.assertAlmostEqual(b.observe(bare, 20.0, 40.0), 0.5, places=6)
        b.forget("a")
        self.assertAlmostEqual(b.observe(parked, 20.0, 40.0), 1.0, places=6)

    def test_uncalibrated_worker_runs_at_reference_speed(self) -> None:
        b = Balancer(BalancerConfig())
        self.assertEqual(b.speed(WorkerState("a", "h", "amd64", 4, 8000, None)), 1.0)
        self.assertEqual(b.speed(WorkerState("a", "h", "amd64", 0.5, 8000, None)), 0.5)


# The 16 December soak (R2027a, wall pacing, sm01 max_share 0.5): five qc03
# workers and two on sm01, with the calibrated step rates and the learnt
# speeds the coordinator reported at 11:15. A bio fly takes about 33.5 ms per
# 32 ms agent step on qc03 and 27 ms on sm01; the corrections follow what
# each worker carries (w5, with the worm, at the 2.0 ceiling).
SOAK_RATE = {"qc03": 1.6841, "sm01": 2.2574}
SOAK_SPEEDS = {"w0": ("qc03", 1.28), "w1": ("qc03", 1.53), "w2": ("qc03", 0.77),
               "w3": ("qc03", 0.92), "w4": ("qc03", 1.43),
               "w5": ("sm01", 2.05), "w6": ("sm01", 1.15)}
SOAK_COSTS = {"AARNN_NETWORK_NAO_0": 4.4, "AARNN_SLOT_07": 1.5, "AARNN_SLOT_06": 6.5,
              "AARNN_SLOT_09": 6.5, "AARNN_NETWORK_CELEGANS_01": 5.8,
              **{f"NM_PLAY_W{i}": 0.05 for i in range(6)},
              **{f"NM_PLAY_C{i}": 0.05 for i in range(4)}}
FLY = unit_key(["AARNN_SLOT_06"])
WORM = unit_key(["AARNN_NETWORK_CELEGANS_01"])
OTHER_FLY = unit_key(["AARNN_SLOT_09"])
WORM_ON_W4 = {"AARNN_NETWORK_CELEGANS_01": "w4", **{f"NM_PLAY_C{i}": "w4" for i in range(4)}}


def soak(speeds: dict[str, float] | None = None, extra: dict[str, tuple[str, float]] | None = None,
         region_owner: dict[str, str] | None = None, rates: dict[str, float] | None = None,
         worker_rates: dict[str, float | None] | None = None,
         **cfg: object) -> tuple[Balancer, dict[str, WorkerState]]:
    """A balancer and workers whose speed() gives the soak's figures: the
    host's calibrated rate times a learnt correction."""
    table = {wid: (host, (speeds or {}).get(wid, speed)) for wid, (host, speed) in SOAK_SPEEDS.items()}
    table.update(extra or {})
    rate = {**SOAK_RATE, **(rates or {})}
    b = Balancer(BalancerConfig(**cfg), {"sm01": HostPolicy(max_share=0.5)},  # type: ignore[arg-type]
                 region_owner=region_owner)
    workers = {}
    for wid, (host, speed) in table.items():
        step_rate = (worker_rates or {}).get(wid, rate.get(host))
        workers[wid] = WorkerState(wid, host, "amd64" if host == "sm01" else "arm64", 2, 8000,
                                   step_rate, realtime=False)
        b.correction[wid] = speed / b.base_speed(workers[wid])
    for wid, (host, speed) in table.items():
        assert abs(b.speed(workers[wid]) - speed) < 1e-9
    return b, workers


def soak_units(owner: dict[str, str], groups: tuple[tuple[str, ...], ...] = (),
               pinned: dict[str, str] | None = None) -> list[Unit]:
    """One island per body (each in its own cell), except the given groups;
    the heaviest body anchors each, as in the coordinator."""
    grouped = {m for g in groups for m in g}
    islands = [g for g in groups] + [(n,) for n in SOAK_COSTS if n not in grouped]
    out = []
    for g in islands:
        anchor = max(g, key=lambda m: (SOAK_COSTS[m], m))
        out.append(Unit(unit_key(g), tuple(g), round(sum(SOAK_COSTS[m] for m in g), 4), f"cell_{anchor}",
                        owner[anchor], 8 if any(SOAK_COSTS[m] > 0.05 for m in g) else 32,
                        pinned=(pinned or {}).get(anchor), anchor=anchor))
    return out


def soak_owner(**moved: str) -> dict[str, str]:
    """11:15 UTC: a drain left the female fly on qc03 (w3) and the worm on sm01 (w5)."""
    owner = {"AARNN_NETWORK_NAO_0": "w0", "AARNN_SLOT_07": "w1", "AARNN_SLOT_06": "w3",
             "AARNN_NETWORK_CELEGANS_01": "w5", "AARNN_SLOT_09": "w6"}
    owner.update({f"NM_PLAY_W{i}": "w0" for i in range(6)})
    owner.update({f"NM_PLAY_C{i}": "w5" for i in range(4)})
    owner.update(moved)
    return owner


# 16 December 13:41, after the coordinator restart onto the bound-island
# balancer: the learnt speeds the coordinator reported, and the placement.
LIVE_1341 = {"w0": 0.9777, "w1": 0.9854, "w2": 0.7656, "w3": 0.8375, "w4": 1.531,
             "w5": 2.0522, "w6": 1.615}


def live_1341_owner() -> dict[str, str]:
    return soak_owner(AARNN_SLOT_06="w0", AARNN_SLOT_09="w1", AARNN_SLOT_07="w1", AARNN_NETWORK_NAO_0="w6",
                      **{f"NM_PLAY_W{i}": "w6" for i in range(6)}, **{f"NM_PLAY_C{i}": "w4" for i in range(4)})


def host_of(wid: str, extra: dict[str, tuple[str, float]] | None = None) -> str:
    return {**SOAK_SPEEDS, **(extra or {})}[wid][0]


def sm01_share(owner: dict[str, str], extra: dict[str, tuple[str, float]] | None = None) -> float:
    return (sum(c for n, c in SOAK_COSTS.items() if host_of(owner[n], extra) == "sm01")
            / sum(SOAK_COSTS.values()))


def applied(b: Balancer, owner: dict[str, str], plan, now: float) -> dict[str, str]:  # type: ignore[no-untyped-def]
    owner = dict(owner)
    for m in plan.moves:
        for name in m.members:
            owner[name] = m.dst
        b.record_move(m.members, now)
    return owner


class BoundIsland(unittest.TestCase):
    def test_lone_island_moves_to_a_faster_host_with_room(self) -> None:
        # 10:20-11:10: sm01's w5 was empty (the worm on qc03), the fly stayed on qc03.
        owner = soak_owner(**WORM_ON_W4)
        b, workers = soak()
        plan = b.plan(workers, soak_units(owner), 1000.0)
        self.assertEqual([(m.unit, m.src, m.dst, m.reason) for m in plan.moves],
                         [(FLY, "w3", "w5", "balance")])
        self.assertGreater(plan.moves[0].gain_ms, 0)
        self.assertLessEqual(sm01_share(applied(b, owner, plan, 1000.0)), 0.5 + b.cfg.share_tolerance)

    def test_room_is_made_then_the_island_follows(self) -> None:
        owner = soak_owner()
        b, workers = soak()
        plan = b.plan(workers, soak_units(owner), 1000.0)
        self.assertEqual(plan.room_for, (FLY, "w5"))
        self.assertGreater(plan.room_gain_ms, 0)
        self.assertEqual(plan.assignment[FLY], "w3")  # the fly waits for the handoffs
        self.assertEqual(plan.bottleneck, "w3")  # nothing got worse meanwhile
        evicted = {m.unit for m in plan.moves}
        # w5 is freed (the worm), and props leave it only as far as the
        # share needs (13.1 / 25.2 = 0.5198): the fly is alone beside the rest.
        self.assertEqual(evicted, {WORM, unit_key(["NM_PLAY_C0"]), unit_key(["NM_PLAY_C1"])})
        self.assertNotIn(OTHER_FLY, evicted)
        for m in plan.moves:
            self.assertEqual((m.src, m.reason, m.gain_ms), ("w5", "make_room", 0.0))
            self.assertNotEqual(m.dst, "w3")  # never onto the bound worker
            self.assertEqual(host_of(m.dst), "qc03")
        owner = applied(b, owner, plan, 1000.0)
        follow = b.plan(workers, soak_units(owner), 1002.0)
        self.assertEqual([(m.unit, m.dst, m.reason) for m in follow.moves], [(FLY, "w5", "balance")])
        self.assertLessEqual(sm01_share(applied(b, owner, follow, 1002.0)), 0.5 + b.cfg.share_tolerance)
        self.assertLess(follow.max_load, plan.max_load)

    def test_room_frees_the_share_held_by_a_sibling_worker(self) -> None:
        # sm01's w6 is empty but w5 holds the other fly, the worm and its props:
        # the host is full, and only the lighter islands may leave it.
        owner = soak_owner(AARNN_SLOT_09="w5")
        b, workers = soak()
        plan = b.plan(workers, soak_units(owner), 1000.0)
        self.assertEqual(plan.room_for, (FLY, "w6"))
        # Only as much as the share needs: the worm and two props
        # (13.1 / 25.2 = 0.5198 of the world, within 0.5 + 0.02).
        self.assertEqual({m.unit for m in plan.moves},
                         {WORM, unit_key(["NM_PLAY_C0"]), unit_key(["NM_PLAY_C1"])})
        owner = applied(b, owner, plan, 1000.0)
        follow = b.plan(workers, soak_units(owner), 1002.0)
        self.assertEqual([(m.unit, m.dst) for m in follow.moves], [(FLY, "w6")])
        self.assertLessEqual(sm01_share(applied(b, owner, follow, 1002.0)), 0.5 + b.cfg.share_tolerance)

    def test_lone_island_never_moves_on_a_learnt_speed(self) -> None:
        # qc03's empty w2 reads 1.5 against w3's 0.92 under the fly, but the
        # calibration is the same: on the same host, or on an identical one
        # (the hop the review found when planning on learnt speeds).
        owner = soak_owner(AARNN_SLOT_09="w1", **WORM_ON_W4)
        for extra in ({}, {"z1": ("qc03b", 1.53)}):
            with self.subTest(extra=sorted(extra)):
                b, workers = soak({"w2": 1.5}, extra=extra, rates={"qc03b": SOAK_RATE["qc03"]})
                workers = {w: s for w, s in workers.items() if s.host != "sm01"}
                plan = b.plan(workers, soak_units(owner), 1000.0)
                self.assertEqual((plan.bottleneck, plan.bound_by), ("w3", FLY))
                self.assertEqual(plan.moves, [])
                self.assertIsNone(plan.room_for)

    def test_bound_island_joins_only_a_worker_holding_next_to_nothing(self) -> None:
        # w5 holds one prop (0.05 ms, within the hysteresis of the fly's
        # 6.5): the fly joins it, alone there all the same.
        owner = soak_owner(**WORM_ON_W4)
        owner["NM_PLAY_C0"] = "w5"
        b, workers = soak()
        plan = b.plan(workers, soak_units(owner), 1000.0)
        self.assertEqual([(m.unit, m.src, m.dst) for m in plan.moves], [(FLY, "w3", "w5")])
        self.assertIsNone(plan.room_for)
        # w5 holds the fish (1.5 ms): room is made instead.
        owner = soak_owner(AARNN_SLOT_07="w5", **WORM_ON_W4)
        b, workers = soak()
        plan = b.plan(workers, soak_units(owner), 1000.0)
        self.assertEqual(plan.room_for, (FLY, "w5"))
        self.assertEqual([(m.unit, m.reason) for m in plan.moves], [(unit_key(["AARNN_SLOT_07"]), "make_room")])
        # Likewise with the share to spare (the other fly on qc03, the NAO on
        # w6): the fly does not join the fish, though the host would fit both.
        owner = soak_owner(AARNN_SLOT_07="w5", AARNN_SLOT_09="w1", AARNN_NETWORK_NAO_0="w6", **WORM_ON_W4)
        b, workers = soak()
        plan = b.plan(workers, soak_units(owner), 1000.0)
        self.assertNotIn(FLY, {m.unit for m in plan.moves})
        self.assertIsNotNone(plan.room_for)

    def test_bound_island_under_real_time_stays(self) -> None:
        # The bound worker keeps real time (load below 1): no churn, though
        # the move would pass the hysteresis.
        owner = soak_owner(AARNN_SLOT_09="w1", **WORM_ON_W4)
        b, workers = soak({"w3": 1.0})
        plan = b.plan(workers, soak_units(owner), 1000.0)
        self.assertLess(plan.max_load, 1.0)
        self.assertEqual(plan.moves, [])
        self.assertEqual(plan.bound_by, FLY)
        b, workers = soak({"w3": 1.0}, bound_min_load=0.5)
        moved = b.plan(workers, soak_units(owner), 1000.0)
        self.assertEqual([(m.unit, m.dst) for m in moved.moves], [(FLY, "w5")])

    def test_each_body_acts_once_per_bound_cooldown(self) -> None:
        owner = soak_owner(**WORM_ON_W4)
        b, workers = soak()
        self.assertTrue(b.plan(workers, soak_units(owner), 1000.0).moves)
        # Measured slower than predicted, back on qc03 and now touching a prop
        # (another island key): the fly waits out the cooldown all the same.
        owner["NM_PLAY_W0"] = "w3"
        touching = soak_units(owner, groups=(("AARNN_SLOT_06", "NM_PLAY_W0"),))
        self.assertEqual(b.plan(workers, touching, 1300.0).moves, [])
        self.assertTrue(b.plan(workers, touching, 1601.0).moves)
        # Room, likewise.
        r, workers = soak()
        self.assertIsNotNone(r.plan(workers, soak_units(soak_owner()), 1000.0).room_for)
        later = r.plan(workers, soak_units(soak_owner()), 1300.0)
        self.assertEqual((later.room_for, later.moves), (None, []))
        self.assertIsNotNone(r.plan(workers, soak_units(soak_owner()), 1601.0).room_for)

    def test_bound_cooldown_holds_the_island_once_others_join_it(self) -> None:
        owner = soak_owner(**WORM_ON_W4)
        b, workers = soak()
        owner = applied(b, owner, b.plan(workers, soak_units(owner), 1000.0), 1000.0)
        self.assertEqual(owner["AARNN_SLOT_06"], "w5")
        # The NAO and the worm join the fly on w5 (no share cap here), which
        # outweigh it, and w5 reads slow: on learnt speeds the fly, no longer
        # the island w5 is bound by, would go back to qc03's fast-reading w2.
        b.hosts.clear()
        owner.update(AARNN_NETWORK_NAO_0="w5", AARNN_NETWORK_CELEGANS_01="w5")
        b.correction["w5"] = 0.8 / b.base_speed(workers["w5"])
        b.correction["w2"] = 1.5 / b.base_speed(workers["w2"])
        before = b.plan(workers, soak_units(owner), 1100.0, max_moves=0, sticky=False)
        self.assertEqual((before.bottleneck, before.bound_by), ("w5", None))
        held = b.plan(workers, soak_units(owner), 1100.0)
        self.assertTrue(held.moves)
        self.assertNotIn(FLY, {m.unit for m in held.moves})
        self.assertIn(FLY, {m.unit for m in b.plan(workers, soak_units(owner), 1700.0).moves})

    def test_no_room_is_made_when_the_move_would_not_pay(self) -> None:
        # sm01 calibrated only 16 % faster: the fly's own 0.92 on qc03 carries
        # over as 1.07, and the freed worker reads 1.0, nearly as slow.
        b, workers = soak({"w5": 1.0}, rates={"sm01": SOAK_RATE["qc03"] * 1.16})
        plan = b.plan(workers, soak_units(soak_owner()), 1000.0)
        self.assertEqual((plan.bottleneck, plan.bound_by), ("w3", FLY))
        self.assertIsNone(plan.room_for)
        self.assertEqual(plan.moves, [])

    def test_room_is_made_beside_a_second_bottleneck(self) -> None:
        # The other fly's sm01 worker reads nearly as slow as the bound one:
        # the maximum barely drops, but the bound worker cannot keep real
        # time and every worker the plan touches stays below it.
        b, workers = soak({"w6": 0.98})
        before = b.plan(workers, soak_units(soak_owner()), 1000.0, max_moves=0, sticky=False).max_load
        plan = b.plan(workers, soak_units(soak_owner()), 1000.0)
        self.assertEqual(plan.room_for, (FLY, "w5"))
        self.assertGreaterEqual(plan.room_gain_ms, max(b.cfg.hysteresis * before * 8, b.cfg.min_gain_ms))
        self.assertAlmostEqual(plan.max_load, before, places=9)  # nothing got worse meanwhile

    def test_room_charges_the_island_a_full_region_affinity(self) -> None:
        # w5 owns the fly's cell, so the move is free of affinity now; the
        # make_room moves may change that. With the fly expected at 1.10 on
        # w5 (its 0.92 on qc03 times the calibrated ratio) the local gain
        # (about 1.39 ms) clears the 1.27 ms threshold only without the
        # affinity. The other fly's worker (0.98) keeps the maximum, so only
        # the local gain can pay.
        owners = {"cell_AARNN_SLOT_06": "w5"}
        for expected, room in ((1.10, None), (1.15, (FLY, "w5"))):
            b, workers = soak({"w5": 1.0, "w6": 0.98}, region_owner=owners,
                              rates={"sm01": SOAK_RATE["qc03"] * expected / 0.92})
            self.assertEqual(b.plan(workers, soak_units(soak_owner()), 1000.0).room_for, room, expected)

    def test_no_room_is_made_when_evictions_would_make_a_new_bottleneck(self) -> None:
        # Every other qc03 worker slow: the worm would outweigh the bound fly.
        slow = {"w0": 0.8, "w1": 0.8, "w2": 0.8, "w4": 0.8}
        b, workers = soak(slow)
        plan = b.plan(workers, soak_units(soak_owner()), 1000.0)
        self.assertEqual((plan.bottleneck, plan.bound_by), ("w3", FLY))
        self.assertIsNone(plan.room_for)
        self.assertEqual(plan.moves, [])

    def test_evicted_islands_leave_the_destination_host(self) -> None:
        # A third, empty sm01 worker: moving the worm there frees no share.
        extra = {"w7": ("sm01", 1.15)}
        b, workers = soak(extra=extra)
        plan = b.plan(workers, soak_units(soak_owner()), 1000.0)
        self.assertIsNotNone(plan.room_for)
        for m in plan.moves:
            self.assertEqual(host_of(m.dst, extra), "qc03")

    def test_what_if_plans_leave_no_cooldown(self) -> None:
        for owner in (soak_owner(**WORM_ON_W4), soak_owner()):
            b, workers = soak()
            plan = b.plan(workers, soak_units(owner), 1000.0, sticky=False)
            self.assertTrue(plan.moves)
            self.assertEqual((b.bound_moved_at, b.room_made_at), ({}, {}))
        # Nor do they prune.
        b, workers = soak()
        b.bound_moved_at["AARNN_SLOT_07"] = 0.0
        b.plan(workers, soak_units(soak_owner()), 10_000.0, sticky=False)
        self.assertEqual(b.bound_moved_at, {"AARNN_SLOT_07": 0.0})

    def test_uncalibrated_or_same_host_worker_is_never_faster(self) -> None:
        # A worker whose calibration failed runs at the reference speed (1.0,
        # above qc03's calibrated 0.77); one on the bound worker's own host
        # may carry a newer calibration. Neither says the hardware is faster.
        owner = soak_owner(AARNN_SLOT_09="w1", **WORM_ON_W4)
        cases = {"uncalibrated, other host": ({"z1": ("qc03b", 1.5)}, {"z1": None}),
                 "recalibrated, same host": ({"z1": ("qc03", 1.5)}, {"z1": SOAK_RATE["sm01"]})}
        for name, (extra, worker_rates) in cases.items():
            with self.subTest(name):
                b, workers = soak(extra=extra, worker_rates=worker_rates, rates={"qc03b": SOAK_RATE["qc03"]})
                workers = {w: s for w, s in workers.items() if s.host != "sm01"}
                plan = b.plan(workers, soak_units(owner), 1000.0)
                self.assertEqual((plan.bottleneck, plan.bound_by), ("w3", FLY))
                self.assertEqual(plan.moves, [])

    def test_a_prop_carries_no_bound_cooldown_away(self) -> None:
        # The fly moves alone with a prop it touched; the prop then joins the
        # NAO on an overloaded worker, which it binds: the NAO's island may
        # still move alone, here to an empty worker on a third, fast host.
        extra = {"w7": ("sm02", 2.0)}
        owner = soak_owner(NM_PLAY_W0="w3", **WORM_ON_W4)
        b, workers = soak(extra=extra, rates={"sm02": SOAK_RATE["sm01"]})
        plan = b.plan(workers, soak_units(owner, groups=(("AARNN_SLOT_06", "NM_PLAY_W0"),)), 1000.0)
        self.assertEqual([(m.unit, m.dst) for m in plan.moves], [(unit_key(["AARNN_SLOT_06", "NM_PLAY_W0"]), "w5")])
        owner = applied(b, owner, plan, 1000.0)
        owner["NM_PLAY_W0"] = "w0"
        b.correction["w0"] = 0.6 / b.base_speed(workers["w0"])
        nao = unit_key(["AARNN_NETWORK_NAO_0", "NM_PLAY_W0"])
        later = b.plan(workers, soak_units(owner, groups=(("AARNN_NETWORK_NAO_0", "NM_PLAY_W0"),)), 1100.0)
        self.assertEqual([(m.unit, m.src, m.dst) for m in later.moves], [(nao, "w0", "w7")])

    def test_room_is_made_only_on_a_worker_that_can_be_freed(self) -> None:
        # The worm pinned to w5 would stay: the fly could never be alone there.
        b, workers = soak()
        plan = b.plan(workers, soak_units(soak_owner(), pinned={"AARNN_NETWORK_CELEGANS_01": "w5"}), 1000.0)
        self.assertIsNone(plan.room_for)
        self.assertEqual(plan.moves, [])
        # Nor where the worm could leave but the pinned fish would stay (sm01's
        # w6 out of the pool, so w5 is the only faster worker).
        b, workers = soak()
        del workers["w6"]
        owner = soak_owner(AARNN_SLOT_09="w1", AARNN_SLOT_07="w5")
        plan = b.plan(workers, soak_units(owner, pinned={"AARNN_SLOT_07": "w5"}), 1000.0)
        self.assertEqual((plan.bottleneck, plan.bound_by), ("w3", FLY))
        self.assertEqual((plan.moves, plan.room_for), ([], None))
        # A pinned prop may stay: next to nothing beside the fly.
        b, workers = soak()
        plan = b.plan(workers, soak_units(soak_owner(), pinned={"NM_PLAY_C3": "w5"}), 1000.0)
        self.assertEqual(plan.room_for, (FLY, "w5"))
        self.assertNotIn(unit_key(["NM_PLAY_C3"]), {m.unit for m in plan.moves})

    def test_a_fly_touching_a_prop_does_not_evict_the_other_fly(self) -> None:
        # The female fly touches a prop (6.55 ms) and is bound on w3; the
        # male (6.5) holds sm01's w6, the fish is pinned to w5. The male is as
        # heavy: evicted to qc03 he would be bound there and come back for
        # room of his own, moving nothing but the bottleneck.
        group = (("AARNN_SLOT_06", "NM_PLAY_W0"),)
        owner = soak_owner(NM_PLAY_W0="w3", AARNN_SLOT_07="w5", **WORM_ON_W4)
        units = soak_units(owner, groups=group, pinned={"AARNN_SLOT_07": "w5"})
        b, workers = soak()
        plan = b.plan(workers, units, 1000.0)
        self.assertEqual((plan.bottleneck, plan.bound_by), ("w3", unit_key(group[0])))
        self.assertEqual((plan.moves, plan.room_for), ([], None))
        # Without the margin, the strictly lighter male would make room.
        b, workers = soak(evict_margin_ms=0.0)
        plan = b.plan(workers, units, 1000.0)
        self.assertEqual([(m.unit, m.src) for m in plan.moves], [(OTHER_FLY, "w6")])

    def test_an_island_in_its_own_bound_cooldown_is_not_evicted(self) -> None:
        # The worm moved alone off a bound worker a moment ago.
        b, workers = soak()
        b.bound_moved_at["AARNN_NETWORK_CELEGANS_01"] = 950.0
        plan = b.plan(workers, soak_units(soak_owner()), 1000.0)
        self.assertIsNone(plan.room_for)
        self.assertEqual(plan.moves, [])

    def test_two_bottlenecks_on_qc03_clear_one_at_a_time(self) -> None:
        # 16 December 13:41: after a coordinator restart the female fly held
        # w0 (the world host) alone and the male fly shared w1 with the fish;
        # sm01 held the worm and the NAO's room. Neither move alone lowered
        # the maximum by the hysteresis (each was capped by the other fly),
        # so nothing moved. Now each clears in turn and both flies reach sm01.
        b, workers = soak(LIVE_1341)
        workers["w0"] = dataclasses.replace(workers["w0"], world_host=True)
        owner = live_1341_owner()
        start = b.plan(workers, soak_units(owner), 1000.0, max_moves=0, sticky=False)
        self.assertEqual((start.bottleneck, start.bound_by), ("w1", OTHER_FLY))
        # The male fly leaves the fish for a worker holding only props (no
        # bound cooldown: alone there, it cannot repeat this).
        shed = b.plan(workers, soak_units(owner), 1000.0)
        self.assertEqual([(m.unit, m.src, m.dst, m.reason) for m in shed.moves], [(OTHER_FLY, "w1", "w4", "balance")])
        self.assertGreaterEqual(shed.moves[0].gain_ms, b.cfg.hysteresis * start.max_load * 8)
        self.assertEqual(b.bound_moved_at, {})
        owner = applied(b, owner, shed, 1000.0)
        # The female fly, bound on w0, gets room on sm01 and follows.
        room = b.plan(workers, soak_units(owner), 1031.0)
        self.assertEqual(room.room_for, (FLY, "w6"))
        self.assertEqual({m.reason for m in room.moves}, {"make_room"})
        self.assertIn(unit_key(["AARNN_NETWORK_NAO_0"]), {m.unit for m in room.moves})
        owner = applied(b, owner, room, 1031.0)
        follow = b.plan(workers, soak_units(owner), 1062.0)
        self.assertEqual([(m.unit, m.src, m.dst) for m in follow.moves], [(FLY, "w0", "w6")])
        owner = applied(b, owner, follow, 1062.0)
        for i in range(20):
            settled = b.plan(workers, soak_units(owner), 1093.0 + 31 * i)
            self.assertEqual((settled.moves, settled.room_for), ([], None))
        # w4 then reads slow under the male fly (as a fly does on qc03) and
        # w0, empty since the female fly left, fast (as idle qc03 workers do):
        # the male fly is alone and bound, so the worm makes room on w5 and
        # the fly follows.
        b.correction["w4"] = 0.92 / b.base_speed(workers["w4"])
        b.correction["w0"] = 1.5 / b.base_speed(workers["w0"])
        room = b.plan(workers, soak_units(owner), 1800.0)
        self.assertEqual(room.room_for, (OTHER_FLY, "w5"))
        self.assertIn(WORM, {m.unit for m in room.moves})  # and props, for the share
        self.assertEqual({(m.reason, host_of(m.dst)) for m in room.moves}, {("make_room", "qc03")})
        owner = applied(b, owner, room, 1800.0)
        follow = b.plan(workers, soak_units(owner), 1831.0)
        self.assertEqual([(m.unit, m.src, m.dst) for m in follow.moves], [(OTHER_FLY, "w4", "w5")])
        owner = applied(b, owner, follow, 1831.0)
        self.assertEqual((host_of(owner["AARNN_SLOT_06"]), host_of(owner["AARNN_SLOT_09"])), ("sm01", "sm01"))
        self.assertLessEqual(sm01_share(owner), 0.5 + b.cfg.share_tolerance)

    def test_the_local_gain_waits_for_a_worker_behind_real_time(self) -> None:
        # The same two bottlenecks on faster workers: both keep real time,
        # so the fish stays (only the maximum's own gain could move it).
        b, workers = soak({w: s * 1.2 for w, s in LIVE_1341.items()})
        workers["w0"] = dataclasses.replace(workers["w0"], world_host=True)
        plan = b.plan(workers, soak_units(live_1341_owner()), 1000.0)
        self.assertLess(plan.max_load, 1.0)
        self.assertEqual(plan.moves, [])

    def test_a_fly_beside_props_moves_only_by_the_bound_rules(self) -> None:
        # Two props beside the female fly on w3: it is alone there. The other
        # fly is on sm01 and the worm is pinned to w5 (no room). On
        # learnt speeds the fly would hop to qc03's fast-reading w2 (one prop,
        # so free for it) and on, the cycle the 16 December model showed; it
        # moves only to a faster host, so it stays.
        owner = soak_owner(NM_PLAY_W0="w3", NM_PLAY_W1="w3", NM_PLAY_W2="w2", NM_PLAY_W3="w4")
        pinned = {"AARNN_NETWORK_CELEGANS_01": "w5"}
        b, workers = soak({"w2": 1.5, "w4": 1.5})
        plan = b.plan(workers, soak_units(owner, pinned=pinned), 1000.0)
        self.assertEqual((plan.bottleneck, plan.bound_by), ("w3", FLY))
        self.assertGreater(plan.max_load, 1.0)
        self.assertEqual((plan.moves, plan.room_for), ([], None))
        # The fish joins it (the fly still outweighs it, but is no longer
        # alone) and w4 is empty: the fly leaves for w4 once, with no bound
        # cooldown, the move cannot repeat.
        owner.update(AARNN_SLOT_07="w3", NM_PLAY_W3="w0")
        for slow in ("w1", "w2"):  # the other free qc03 workers read slow
            b.correction[slow] = 0.77 / b.base_speed(workers[slow])
        before = b.plan(workers, soak_units(owner, pinned=pinned), 1000.0, max_moves=0, sticky=False)
        self.assertEqual((before.bottleneck, before.bound_by), ("w3", FLY))
        moved = b.plan(workers, soak_units(owner, pinned=pinned), 1000.0)
        self.assertEqual([(m.unit, m.src, m.dst) for m in moved.moves], [(FLY, "w3", "w4")])
        self.assertEqual(b.bound_moved_at, {})
        owner = applied(b, owner, moved, 1000.0)
        # w4 then reads slow under the fly and w3 fast: the fly stays.
        b.correction["w4"] = 0.92 / b.base_speed(workers["w4"])
        b.correction["w3"] = 1.5 / b.base_speed(workers["w3"])
        later = b.plan(workers, soak_units(owner, pinned=pinned), 1100.0)
        self.assertEqual((later.bottleneck, later.bound_by), ("w4", FLY))
        self.assertGreater(later.max_load, 1.0)
        self.assertEqual((later.moves, later.room_for), ([], None))

    def test_two_equal_islands_bind_no_worker(self) -> None:
        # Both flies on w3 (a drain): neither outweighs the other, so one
        # leaves by the maximum's own gain, as before.
        owner = soak_owner(AARNN_SLOT_09="w3", **WORM_ON_W4)
        b, workers = soak()
        before = b.plan(workers, soak_units(owner), 1000.0, max_moves=0, sticky=False)
        self.assertEqual((before.bottleneck, before.bound_by), ("w3", None))
        plan = b.plan(workers, soak_units(owner), 1000.0)
        self.assertEqual([(m.src, m.reason) for m in plan.moves], [("w3", "balance")])
        self.assertIn(plan.moves[0].unit, {FLY, OTHER_FLY})

    def test_the_local_gain_never_moves_the_heaviest_island(self) -> None:
        # The female fly shares w3 with the worm and the fish, which together
        # outweigh it; the male fly's slow w6 caps the maximum's gain. Only a
        # lighter island may move on the local gain (the worm, here): the
        # fly, moved on learnt speeds, would hop on.
        owner = soak_owner(AARNN_NETWORK_CELEGANS_01="w3", AARNN_SLOT_07="w3")
        b, workers = soak({"w3": 1.6, "w6": 0.92})
        plan = b.plan(workers, soak_units(owner), 1000.0)
        self.assertEqual((plan.bottleneck if not plan.moves else plan.moves[0].src), "w3")
        self.assertEqual([m.unit for m in plan.moves], [WORM])

    def test_cooldowns_are_pruned(self) -> None:
        owner = soak_owner(**WORM_ON_W4)
        b, workers = soak()
        owner = applied(b, owner, b.plan(workers, soak_units(owner), 1000.0), 1000.0)
        self.assertEqual(set(b.bound_moved_at), {"AARNN_SLOT_06"})
        # Settled (the fly on sm01): a plan past the cooldown drops the entry.
        settled = b.plan(workers, soak_units(owner), 1000.0 + b.cfg.bound_cooldown_s)
        self.assertEqual(settled.moves, [])
        self.assertEqual(b.bound_moved_at, {})



# 16 December 20:00, after the restart onto #31: the female fly reached sm01
# (w6); the male fly sat alone on qc03 (w4) while sm01's other worker (w5)
# stood empty, its correction relaxed to 1.0, so the move read 0.95 ms against
# the 1.27 ms threshold. w6 ran the other fly at 1.15.
LIVE_2000 = {"w0": 0.94, "w1": 1.2137, "w2": 0.7655, "w3": 1.5307, "w4": 0.9264, "w5": 1.0307, "w6": 1.1507}


def live_2000_owner() -> dict[str, str]:
    return soak_owner(AARNN_SLOT_06="w6", AARNN_SLOT_09="w4", AARNN_SLOT_07="w1", AARNN_NETWORK_NAO_0="w1",
                      AARNN_NETWORK_CELEGANS_01="w3", **{f"NM_PLAY_W{i}": "w1" for i in range(6)},
                      NM_PLAY_C0="w1", NM_PLAY_C1="w1", NM_PLAY_C2="w6", NM_PLAY_C3="w6")


class TransferSpeed(unittest.TestCase):
    def test_a_free_worker_on_a_faster_host_is_judged_by_the_islands_own_speed(self) -> None:
        b, workers = soak(LIVE_2000)
        plan = b.plan(workers, soak_units(live_2000_owner()), 1000.0)
        self.assertEqual([(m.unit, m.src, m.dst, m.reason) for m in plan.moves],
                         [(OTHER_FLY, "w4", "w5", "balance")])
        # The fly's 0.93 on qc03, times sm01's calibrated 1.34: 1.24 on w5.
        self.assertGreaterEqual(plan.moves[0].gain_ms, max(b.cfg.hysteresis * 1.0525 * 8, b.cfg.min_gain_ms))
        self.assertLessEqual(sm01_share(applied(b, live_2000_owner(), plan, 1000.0)), 0.5 + b.cfg.share_tolerance)
        # It stays: qc03 is not faster, though w5's learnt speed still reads
        # 1.03 until its correction follows the fly.
        owner = applied(b, live_2000_owner(), plan, 1000.0)
        later = b.plan(workers, soak_units(owner), 1000.0 + b.cfg.bound_cooldown_s + 1)
        self.assertNotIn(OTHER_FLY, [m.unit for m in later.moves])

    def test_room_is_made_on_an_idle_reading_worker_of_a_faster_host(self) -> None:
        # The worm's sm01 worker reads 1.0 (relaxed): room is still made,
        # judged by the fly's own speed carried over by calibration.
        b, workers = soak({"w5": 1.0})
        plan = b.plan(workers, soak_units(soak_owner()), 1000.0)
        self.assertEqual((plan.bottleneck, plan.bound_by, plan.room_for), ("w3", FLY, (FLY, "w5")))
        self.assertIn(WORM, [m.unit for m in plan.moves if m.reason == "make_room"])

    def test_a_faster_workers_own_higher_reading_still_counts(self) -> None:
        # sm01 calibrated only 16 % faster carries the fly's 0.92 over as
        # 1.07, too little; the empty w5 itself reads 1.5, and that counts.
        b, workers = soak({"w5": 1.5}, rates={"sm01": SOAK_RATE["qc03"] * 1.16})
        plan = b.plan(workers, soak_units(soak_owner(**WORM_ON_W4)), 1000.0)
        self.assertEqual([(m.unit, m.src, m.dst) for m in plan.moves], [(FLY, "w3", "w5")])

    def test_a_free_worker_that_measured_slow_keeps_its_reading(self) -> None:
        # w5 measured slow (0.80, contention on its cores, say): the fly's
        # speed carried over is scaled down with it, so the fly stays put.
        # The bound rules would give it no way back to qc03.
        b, workers = soak({**LIVE_2000, "w5": 0.8})
        plan = b.plan(workers, soak_units(live_2000_owner()), 1000.0)
        self.assertNotIn(OTHER_FLY, [m.unit for m in plan.moves])
        # A reading a little below 1 still lets it go.
        b, workers = soak({**LIVE_2000, "w5": 0.95})
        plan = b.plan(workers, soak_units(live_2000_owner()), 1000.0)
        self.assertEqual([(m.unit, m.dst) for m in plan.moves], [(OTHER_FLY, "w5")])

    def test_a_fast_reading_is_not_counted_twice(self) -> None:
        # sm01 calibrated 16 % faster carries the fly's 0.92 over as 1.07;
        # the empty w5 reads 1.0 (correction 1.13). Neither pays, and the
        # correction above 1 does not scale the carried-over speed up.
        b, workers = soak({"w5": 1.0}, rates={"sm01": SOAK_RATE["qc03"] * 1.16})
        plan = b.plan(workers, soak_units(soak_owner(**WORM_ON_W4)), 1000.0)
        self.assertGreater(b.correction["w5"], 1.0)
        self.assertNotIn(FLY, [m.unit for m in plan.moves])

    def test_a_light_island_is_judged_on_learnt_speeds(self) -> None:
        # The fish shares the fly's qc03 worker; the fly is in its bound
        # cooldown. The fly's speed says nothing about the fish, so the fish
        # does not move to sm01 on it (the NAO's w5 reads 0.8, the share has
        # room): every worker it could join reads too slow.
        b, workers = soak({"w0": 0.75, "w3": 0.92, "w5": 0.8, "w6": 0.98})
        for wid in ("w1", "w2", "w4"):
            del workers[wid]
        b.bound_moved_at["AARNN_SLOT_06"] = 990.0
        owner = soak_owner(AARNN_SLOT_07="w3", AARNN_NETWORK_NAO_0="w5", AARNN_NETWORK_CELEGANS_01="w0")
        plan = b.plan(workers, soak_units(owner), 1000.0)
        self.assertEqual((plan.bottleneck, plan.bound_by), ("w3", FLY))
        self.assertEqual(plan.moves, [])

    def test_a_move_within_a_host_is_judged_on_learnt_speeds(self) -> None:
        # The fly shares w3 with the pinned fish; the free qc03 workers read
        # 0.8 and sm01's workers are taken. The calibration says nothing
        # within a host, so the fly's own 1.0 is not carried over: no move.
        owner = soak_owner(AARNN_SLOT_07="w3")
        b, workers = soak({"w1": 0.8, "w2": 0.77, "w3": 1.0, "w4": 0.8})
        plan = b.plan(workers, soak_units(owner, pinned={"AARNN_SLOT_07": "w3"}), 1000.0)
        self.assertEqual((plan.bottleneck, plan.bound_by), ("w3", FLY))
        self.assertNotIn(FLY, [m.unit for m in plan.moves])


# Both flies on sm01 (max_share 0.5) are 13.0 of the world's 25.2 ms, 0.516:
# three props merging with one of them take the host to 0.522.
FLY_WITH_PROPS = (("AARNN_SLOT_06", "NM_PLAY_W0", "NM_PLAY_W1", "NM_PLAY_W2"),)


def flies_on_sm01(**moved: str) -> dict[str, str]:
    return soak_owner(**{"AARNN_SLOT_06": "w5", **WORM_ON_W4, **moved})


class ShedBand(unittest.TestCase):
    def test_a_host_inside_the_shed_band_keeps_its_islands(self) -> None:
        owner = flies_on_sm01(**{f"NM_PLAY_W{i}": "w5" for i in range(3)})
        self.assertAlmostEqual(sm01_share(owner), 13.15 / 25.2)
        b, workers = soak(LIVE_1341)
        plan = b.plan(workers, soak_units(owner, FLY_WITH_PROPS), 1000.0, max_moves=0, sticky=False)
        self.assertEqual((plan.moves, plan.cap_violations), ([], []))
        # Without the band the cap sheds a fly to qc03 for three props.
        b, workers = soak(LIVE_1341, shed_band=0.0)
        plan = b.plan(workers, soak_units(owner, FLY_WITH_PROPS), 1000.0, max_moves=0, sticky=False)
        self.assertEqual([(m.unit, m.reason) for m in plan.moves], [(OTHER_FLY, "host_cap")])

    def test_a_host_past_the_band_sheds_back_down_to_its_share(self) -> None:
        # The fish and four props join the flies: 0.583. Shedding the fish
        # alone would leave 0.524, inside the band but over the share.
        owner = flies_on_sm01(AARNN_SLOT_07="w6", **{f"NM_PLAY_C{i}": "w5" for i in range(4)})
        b, workers = soak(LIVE_1341)
        plan = b.plan(workers, soak_units(owner), 1000.0, max_moves=0, sticky=False)
        self.assertTrue(plan.moves)
        self.assertTrue(all(m.reason == "host_cap" for m in plan.moves))
        self.assertEqual(plan.moves[0].unit, unit_key(["AARNN_SLOT_07"]))
        self.assertLessEqual(plan.host_share["sm01"], 0.5 + b.cfg.share_tolerance)
        self.assertGreater(plan.host_share["sm01"], 0.5)  # no more than it must
        self.assertEqual(plan.cap_violations, [])

    def test_an_island_joins_a_host_only_within_its_share(self) -> None:
        # sm01 inside the band takes nothing more: a prop left without a
        # worker (0.524 if it joined) goes to qc03, not to the empty sm01
        # worker that would carry it fastest, as it does when sm01 may
        # carry 0.6.
        owner = flies_on_sm01(NM_PLAY_C0="gone", **{f"NM_PLAY_W{i}": "w5" for i in range(3)})
        prop = unit_key(["NM_PLAY_C0"])
        for share, on_sm01 in ((0.5, False), (0.6, True)):
            b, workers = soak(LIVE_1341, extra={"w7": ("sm01", 2.2)})
            b.hosts["sm01"] = HostPolicy(max_share=share)
            plan = b.plan(workers, soak_units(owner, FLY_WITH_PROPS), 1000.0, max_moves=0, sticky=False)
            self.assertEqual([(m.unit, m.reason) for m in plan.moves], [(prop, "orphan")])
            self.assertEqual(plan.assignment[prop] == "w7", on_sm01, share)
            self.assertEqual(host_of(plan.assignment[prop], {"w7": ("sm01", 2.2)}) == "sm01", on_sm01)

    def test_a_move_between_a_hosts_own_workers_ignores_the_band(self) -> None:
        # Both flies on w5 (w6 back from a drain), sm01 at 0.522: the share
        # does not change if one crosses to w6, so it may.
        owner = flies_on_sm01(AARNN_SLOT_09="w5", **{f"NM_PLAY_W{i}": "w5" for i in range(3)})
        b, workers = soak(LIVE_1341)
        plan = b.plan(workers, soak_units(owner, FLY_WITH_PROPS), 1000.0, sticky=False)
        self.assertEqual([(m.unit, m.src, m.dst, m.reason) for m in plan.moves],
                         [(OTHER_FLY, "w5", "w6", "balance")])


class Config(unittest.TestCase):
    def test_config_from_dict(self) -> None:
        cfg = BalancerConfig.from_dict({"hysteresis": 0.2, "max_moves": 2})
        self.assertEqual((cfg.hysteresis, cfg.max_moves), (0.2, 2))
        with self.assertRaises(ValueError):
            BalancerConfig.from_dict({"no_such": 1})
        with self.assertRaises(ValueError):
            BalancerConfig.from_dict({"hysteresis": 1.5})
        with self.assertRaises(ValueError):
            BalancerConfig.from_dict({"realtime_floor": 0.9})
        with self.assertRaises(ValueError):
            BalancerConfig.from_dict({"idle_relax_s": 0})
        cfg = BalancerConfig.from_dict({"bound_min_load": 0.9, "bound_cooldown_s": 300})
        self.assertEqual((cfg.bound_min_load, cfg.bound_cooldown_s), (0.9, 300.0))
        with self.assertRaises(ValueError):
            BalancerConfig.from_dict({"bound_min_load": -1})
        with self.assertRaises(ValueError):
            BalancerConfig.from_dict({"bound_cooldown_s": -1})
        self.assertEqual(BalancerConfig.from_dict({"evict_margin_ms": 0.2}).evict_margin_ms, 0.2)
        with self.assertRaises(ValueError):
            BalancerConfig.from_dict({"evict_margin_ms": -0.1})
        self.assertEqual(BalancerConfig.from_dict({"shed_band": 0.05}).shed_band, 0.05)
        for key in ("shed_band", "share_tolerance"):
            with self.assertRaises(ValueError):
                BalancerConfig.from_dict({key: -0.01})

    def test_host_policy_from_dict(self) -> None:
        self.assertEqual(HostPolicy.from_dict({"enabled": False}), HostPolicy(False, 1.0))
        with self.assertRaises(ValueError):
            HostPolicy.from_dict({"max_share": 2})
        self.assertEqual(HostPolicy.from_dict({"dead_s": 8}).dead_s, 8.0)
        self.assertIsNone(HostPolicy.from_dict({}).dead_s)
        with self.assertRaises(ValueError):
            HostPolicy.from_dict({"dead_s": 0.5})  # not above the lease margin

    def test_plan_is_deterministic(self) -> None:
        plans = [Balancer(BalancerConfig(), hosts()).plan(pool(), units({}), 0.0) for _ in range(3)]
        self.assertEqual(plans[0].assignment, plans[1].assignment)
        self.assertEqual(plans[1].assignment, plans[2].assignment)


if __name__ == "__main__":
    unittest.main()
