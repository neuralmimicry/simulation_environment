# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Arch-aware load balancer for distributed Webots physics.

The coordinator asks this module where each island should run. An island
(``Unit``) is an interaction group: bodies close enough to touch, which must
share one ODE solver, or a single body. Regions (the coordinator's cells) are
the default home of the islands standing in them: they seed placement and
break ties, and each has a sticky owner, but an island is not handed over
just because it crosses a cell edge.

Cost model. Each body costs ``cost_ms``: wall milliseconds per physics step
on the reference core (sm01, Xeon E5-2620 v4, 8 ms step; the "Measured"
table in docs/distributed-physics.md). A worker's speed is its calibrated
step rate (one waving NAO, scripts/dphys/calibration) over the reference
core's, times a correction learnt from the step times it reports, times its
CPU share when it has less than one CPU. The correction only learns
"slower" from a step that took longer than the physics step itself: a worker
in Webots' realtime mode (or waiting for the world's pace) reports at least
real time however little it carries, so a step at or under
``basic_ms * realtime_floor`` says only that the worker is fast enough. A
worker that holds nothing measures nothing, so its correction relaxes back
toward 1 with a half-life of ``idle_relax_s``; a stale penalty cannot keep a
host empty for good. Its load is wall seconds per sim second::

    load = (base_ms + world_host_ms + extra_ms + sum(cost_ms)) / (basic_ms * speed)

``extra_ms`` is the cost of the replicas the worker holds: a replica parked
in its garage still runs physics. Left out, a worker carrying parked copies
measured as slow as the correction floor (sm01 in the 14 December soak).

The world runs at the pace of its most loaded worker, about 1 / max(load),
so the balancer minimises the maximum load:

1. Islands with no usable worker (dead, disabled host, too little memory, a
   physics step the island cannot use) are placed first, heaviest first,
   each on the worker where it raises the maximum least (LPT).
2. Hosts over their ``max_share`` of the world's physics cost shed islands.
   An island joins a host only within its share (``share_tolerance`` above
   it), but a host sheds only past ``shed_band`` more, and then back down
   to the share: props merging with a fly that sits near the cap shed
   nothing. A move between a host's own workers leaves its share as it is.
3. Then at most ``max_moves`` improvement moves per round, each taking one
   island off the most loaded worker, and only if it lowers the maximum by
   more than ``hysteresis`` of it and by at least ``min_gain_ms``. An island
   whose bodies moved within ``cooldown_s`` stays. When that worker cannot
   keep real time (its load above ``bound_min_load``), a move also passes if
   it lowers the highest load among the workers it touches by as much (the
   local gain): with two bottlenecks neither move alone lowers the maximum.
   On 16 December one fly held a qc03 worker alone and the other shared one
   with the fish; each move was capped by the other fly, and nothing moved.
   The local gain moves only islands lighter than the heaviest on the worker,
   and the island the worker is bound by under the rules below. Each such
   move lowers the sorted list of loads, so step 3 moves on fixed loads
   cannot cycle (make_room moves on their own need not lower it, but never
   raise the maximum).

A bottleneck worker is ``bound_by`` its heaviest island when that island
outweighs the rest of what it carries together (one alone, or a fly with
props beside it): more workers alone cannot help. A faster host can,
though: a bio fly needs about 33.5 ms per 32 ms agent step on qc03 and
about 27 ms on sm01 (16 December soak). So when the bound worker's load is above ``bound_min_load`` (by
default 1.0: it cannot keep real time), the island may go to a worker on
another host whose calibrated speed (step rate times CPU share, without the
learnt correction) beats the bound worker's by ``hysteresis``; both must be
calibrated:

- alone, by the step 3 rule, onto such a worker that holds next to nothing
  (islands weighing less than ``hysteresis`` of it together, such as props),
  so that it is alone there and only these rules can move it again. Step 3
  moves an island alone in that sense no other way (steps 1 and 2 still
  repair a broken placement: a dead worker, a host over its share). One
  that shares its worker with more may also move onto any worker holding
  next to nothing, with no cooldown: it is then alone, and moves that way
  again only once something more joins it (an orphan from a drain, an
  evicted island, a contact merge);
- if no such move passes, because that host is full (its ``max_share``) or
  busy, the plan makes room: it frees one such worker (moves islands off it,
  heaviest first, until what is left is next to nothing), and while the
  host is still over its share, moves lighter islands off the host's
  workers too, all onto workers off that host (``make_room`` moves).
  Lighter means by more than ``evict_margin_ms``: a fly touching a prop
  does not evict the other fly. It
  does so only if the island's own move would then pass the step 3 rule,
  charged a full region affinity, with every worker an evicted island goes
  to counted in its local gain. The island follows in a later round, by
  the rule above, once the handoffs are done (a swap leaves an evicted
  island's copy in the old worker's garage until it is dropped, about two
  minutes on R2027a). The coordinator carries out one handoff at a time and
  plans again between them, so the plan never moves the island onto a host
  that has not made room yet.

Calibrated, not learnt, because a correction follows what the worker
carries: in that soak sm01's worker with the worm read 2.05 and the one with
a fly 1.15, and qc03's idle workers read up to 1.53 against 0.92 under a
fly. Planned on learnt speeds, a fly hopped between identical hosts, and a
fly with two props beside it hopped between qc03 workers that read fast only
because they carried little (a model of the soak, once the other fly had
reached sm01); so only these rules move the island a worker is bound by,
props or not. For the same reason only islands lighter than the bound one
(by ``evict_margin_ms``) make room: one as heavy would only move the
bottleneck.

The gain of the bound island's move to a calibrated-faster worker, and of
the room made for it, is judged by the island's own learnt speed on its
worker, scaled by the two workers' calibrated speeds (or the destination's
learnt speed, if higher): a free worker's correction says little about a
heavy island, relaxing towards 1 while the worker is idle. A destination
that measured slow (a correction below 1) keeps that: it slows any island,
and the bound rules have no way back to a calibrated-slower host. After the
restart onto #31 (16 December 20:00) the male fly stayed on qc03 (0.93)
beside an empty sm01 worker that read 1.03, while the other sm01 worker ran
the female fly at 1.15: the move read 0.95 ms against the 1.27 ms
threshold. Carried over, the fly's 0.93 is 1.24 on sm01. Other islands, and
moves within a host, are judged on learnt speeds.

Each island moves to a faster host, and has room made for it there, at
most once per ``bound_cooldown_s`` (600 s), counted on its heaviest body
(a prop that touched it carries nothing away); until then step 3 does not
move it either, even once others have joined it. A move off a shared worker
onto a free one carries no cooldown: the island is alone after it. A
prediction the next measurements prove wrong costs one round trip, not a
cycle. If a make_room handoff is dropped, the island waits out the cooldown.
A bound island on a calibrated-faster host that has become slow (other jobs
on it) has no way back by these rules; its host's ``max_share`` and pacing
bound what it can take from that host.

Steps 1 and 2 ignore the hysteresis, because they repair a broken placement.
Every rule is deterministic, so the same inputs give the same plan.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Iterable, Mapping

# Reference wall ms per physics step for each kind of body (sm01, 8 ms
# step, no cameras). Override per kind or per body in the coordinator config
# (kind_costs_ms, entity_costs_ms).
#
# Units: CPU ms per 8 ms physics step on the reference core (sm01, step
# rate 2.2). Profiles give CPU ms per 32 ms agent step on a host: subtract
# the empty-worker floor (base_ms below), divide by the 4 physics steps and
# by the host's cost ratio to sm01 (qc03, aarch64: 1.27 for a whole fly
# worker, 1.23 for the LCP alone). From the 15 December profile (R2027a):
# - fly: the bio flies the worlds place now (DrosophilaMelanogaster and
#   DrosophilaMelanogasterMale, slots 06 and 09) take 31.2 ms per agent
#   step on sm01 and 39.6 ms on qc03, about 6.5 ms per physics step once the
#   floor is taken off. The legacy connectome flies (DrosophilaBancRobot,
#   DrosophilaFafbRobot) cost 20 ms: a world that still places them sets
#   kind_costs_ms {"fly": 20}. At 20 ms the bio flies drove every loaded
#   worker's speed correction to its 2.0 ceiling, and the balancer then
#   planned no moves.
# - worm: 35.6 ms per agent step on qc03, about 5.8 ms (it was 4.0); part of
#   it is the scene-graph cost the Webots fork is removing.
# - NAO: 4.4 ms, measured on sm01; the qc03 profile (NAO and three props,
#   27.2 ms per agent step) gives about 4.0, within the speed correction's
#   reach, so it stays.
# Step times measured in real-time mode cannot show these: each physics
# step there costs whole 8 ms timer ticks (a fly 16 ms of wall time for
# 9.9 ms of CPU). Fast mode (wall pacing) measures CPU.
DEFAULT_COSTS_MS: dict[str, float] = {"nao": 4.4, "fly": 6.5, "worm": 5.8, "fish": 1.5, "prop": 0.05}
# The coarsest physics step each kind may run at: flies, the worm and the
# fish need 8 ms; a NAO-only worker may run at 16 ms (docs: "Time step").
DEFAULT_MAX_STEP_MS: dict[str, int] = {"nao": 16, "fly": 8, "worm": 8, "fish": 8, "prop": 32}
REFERENCE_STEP_MS = 8


@dataclass(frozen=True)
class HostPolicy:
    """Per-host placement limits.

    enabled: False keeps every island off the host (sm01, Gail's host, by
    default). max_share: the largest fraction of the world's physics cost the
    host may carry, over all its workers. dead_s: the silence after which
    the host's workers are declared dead (None: the coordinator's
    --dead-s); a shared host whose other jobs stall it for seconds (sm01
    when a Gail job starts) can get a longer one.
    """

    enabled: bool = True
    max_share: float = 1.0
    dead_s: float | None = None

    @classmethod
    def from_dict(cls, raw: Mapping[str, object] | None) -> "HostPolicy":
        raw = raw or {}
        share = float(raw.get("max_share", 1.0))  # type: ignore[arg-type]
        if not 0.0 <= share <= 1.0:
            raise ValueError(f"max_share must be within 0..1, not {share}")
        dead = raw.get("dead_s")
        dead_s = None if dead is None else float(dead)  # type: ignore[arg-type]
        if dead_s is not None and dead_s <= 0.5:
            raise ValueError(f"dead_s must be above the 0.5 s lease margin, not {dead_s}")
        return cls(enabled=bool(raw.get("enabled", True)), max_share=share, dead_s=dead_s)


@dataclass
class WorkerState:
    """What the balancer knows about one physics worker."""

    wid: str
    host: str
    arch: str = "unknown"
    cores: float = 1.0
    mem_mb: int = 0
    step_rate: float | None = None
    basic_ms: int = REFERENCE_STEP_MS
    world_host: bool = False
    alive: bool = True
    # Reference ms per step of bodies the worker steps without owning them:
    # replicas parked in its garage still run physics (14 December soak).
    extra_ms: float = 0.0
    # Webots in real-time mode: a step never takes less than basic_ms of wall
    # time, so a step that short says nothing about the worker's speed. In
    # fast mode it is the step's own cost, and is measured like any other.
    realtime: bool = True


@dataclass(frozen=True)
class Unit:
    """An island: bodies that must share one worker."""

    key: str
    members: tuple[str, ...]
    cost_ms: float
    cell: str
    owner: str | None
    max_step_ms: int = REFERENCE_STEP_MS
    movable: bool = True
    pinned: str | None = None
    # Workers that refused to import one of its bodies recently (a PROTO
    # their engine or world lacks): never planned there.
    avoid: tuple[str, ...] = ()
    # Its heaviest body. The bound cooldown follows it, not the props that
    # happened to touch it (None: every member).
    anchor: str | None = None


@dataclass
class BalancerConfig:
    """Tuning; every field can be set from the coordinator config's ``balancer``."""

    reference_rate: float = 2.2
    hysteresis: float = 0.15
    min_gain_ms: float = 0.5
    cooldown_s: float = 30.0
    max_moves: int = 1
    # A worker's own cost per physics step with no body: the agent, the
    # ecology supervisor, Webots. 6.4 ms CPU per agent step on qc03 (15
    # December profile), 1.3 ms per physics step on the reference core.
    base_ms: float = 1.3
    world_host_ms: float = 0.5
    affinity_ms: float = 0.25
    correction_alpha: float = 0.2
    correction_min: float = 0.5
    correction_max: float = 2.0
    realtime_floor: float = 1.02
    idle_relax_s: float = 1800.0
    min_mem_mb: int = 1536
    share_tolerance: float = 0.02
    # A host takes islands up to max_share + share_tolerance but sheds only
    # past shed_band more (then back down to the share): both flies on sm01
    # are 0.516 of the world, and three props merging with them reach 0.522.
    shed_band: float = 0.02
    # A worker bound by one island: the load above which that island may
    # move alone to another host, or have room made for it there, and how
    # often each island may do either.
    bound_min_load: float = 1.0
    bound_cooldown_s: float = 600.0
    # An island must be lighter than the bound one by more than this to make
    # room for it: a fly touching a prop (6.55 ms) is as heavy as a bare fly.
    evict_margin_ms: float = 0.5

    @classmethod
    def from_dict(cls, raw: Mapping[str, object] | None) -> "BalancerConfig":
        cfg = cls()
        for key, value in (raw or {}).items():
            if not hasattr(cfg, key):
                raise ValueError(f"unknown balancer setting {key!r}")
            setattr(cfg, key, type(getattr(cfg, key))(value))
        if cfg.reference_rate <= 0 or cfg.max_moves < 0 or not 0.0 <= cfg.hysteresis < 1.0:
            raise ValueError("balancer: reference_rate > 0, max_moves >= 0, 0 <= hysteresis < 1")
        if not 0.0 < cfg.correction_min <= 1.0 <= cfg.correction_max:
            raise ValueError("balancer: correction_min <= 1 <= correction_max")
        if cfg.realtime_floor < 1.0 or cfg.idle_relax_s <= 0:
            raise ValueError("balancer: realtime_floor >= 1, idle_relax_s > 0")
        if cfg.bound_min_load < 0 or cfg.bound_cooldown_s < 0 or cfg.evict_margin_ms < 0:
            raise ValueError("balancer: bound_min_load >= 0, bound_cooldown_s >= 0, evict_margin_ms >= 0")
        if cfg.share_tolerance < 0 or cfg.shed_band < 0:
            raise ValueError("balancer: share_tolerance >= 0, shed_band >= 0")
        return cfg


@dataclass(frozen=True)
class Move:
    unit: str
    members: tuple[str, ...]
    src: str | None
    dst: str
    reason: str  # "orphan", "pin", "host_cap", "balance" or "make_room"
    gain_ms: float = 0.0


@dataclass
class Plan:
    moves: list[Move] = field(default_factory=list)
    assignment: dict[str, str] = field(default_factory=dict)  # unit key -> worker
    predicted_ms: dict[str, float] = field(default_factory=dict)  # worker -> wall ms per 8 ms of sim
    load: dict[str, float] = field(default_factory=dict)  # worker -> wall s per sim s
    speed: dict[str, float] = field(default_factory=dict)
    region_owner: dict[str, str] = field(default_factory=dict)
    host_share: dict[str, float] = field(default_factory=dict)
    arch_share: dict[str, float] = field(default_factory=dict)
    eligible: list[str] = field(default_factory=list)
    bottleneck: str | None = None
    bound_by: str | None = None
    # (island, worker): the bound island this plan's make_room moves are for,
    # and the gain in ms its own move is predicted to bring once they are done.
    room_for: tuple[str, str] | None = None
    room_gain_ms: float = 0.0
    unplaced: list[str] = field(default_factory=list)
    cap_violations: list[str] = field(default_factory=list)

    @property
    def max_load(self) -> float:
        return max(self.load.values(), default=0.0)

    @property
    def predicted_pace(self) -> float | None:
        """Real-time factor the plan predicts (1 / max load), None if idle."""
        top = self.max_load
        return None if top <= 0 else round(1.0 / top, 4)


class Balancer:
    """Placement of islands on workers; owns the sticky state between rounds."""

    def __init__(self, cfg: BalancerConfig | None = None,
                 hosts: Mapping[str, HostPolicy] | None = None,
                 default_host: HostPolicy | None = None,
                 region_owner: Mapping[str, str] | None = None) -> None:
        self.cfg = cfg or BalancerConfig()
        self.hosts = dict(hosts or {})
        self.default_host = default_host or HostPolicy()
        self.region_owner: dict[str, str] = dict(region_owner or {})
        self.correction: dict[str, float] = {}
        self.moved_at: dict[str, float] = {}  # body -> monotonic time of its last balancer move
        # Body -> time of its island's last move alone off a bound worker, and
        # of the last room made for its island (bound_cooldown_s). Per body,
        # like moved_at: an island's key changes when a prop joins it.
        self.bound_moved_at: dict[str, float] = {}
        self.room_made_at: dict[str, float] = {}

    # ----- workers
    def policy(self, host: str) -> HostPolicy:
        return self.hosts.get(host, self.default_host)

    def base_speed(self, w: WorkerState) -> float:
        """The calibrated speed (step rate times CPU share), without the
        correction learnt from what the worker carries."""
        rate = (w.step_rate / self.cfg.reference_rate) if w.step_rate and w.step_rate > 0 else 1.0
        share = min(1.0, w.cores) if w.cores and w.cores > 0 else 1.0
        return rate * share

    def speed(self, w: WorkerState) -> float:
        return self.base_speed(w) * self.correction.get(w.wid, 1.0)

    def eligible(self, w: WorkerState) -> bool:
        if not w.alive or not self.policy(w.host).enabled:
            return False
        return w.mem_mb <= 0 or w.mem_mb >= self.cfg.min_mem_mb

    def overhead_ms(self, w: WorkerState) -> float:
        return self.cfg.base_ms + (self.cfg.world_host_ms if w.world_host else 0.0) + max(w.extra_ms, 0.0)

    def load_of(self, w: WorkerState, cost_ms: float) -> float:
        """Wall seconds per sim second for a worker carrying ``cost_ms`` of bodies."""
        return (self.overhead_ms(w) + cost_ms) / (max(w.basic_ms, 1) * self.speed(w))

    @staticmethod
    def step_ok(unit: Unit, w: WorkerState) -> bool:
        """The worker can host the island: its physics step is fine enough,
        and it has not refused one of the island's bodies."""
        return w.basic_ms <= unit.max_step_ms and w.wid not in unit.avoid

    def observe(self, w: WorkerState, cost_ms: float, measured_ms_per_step: float) -> float:
        """Learn a worker's speed correction from a measured step time.

        cost_ms: the reference cost of the bodies it held while measuring;
        measured_ms_per_step: its reported wall ms per physics step, outside
        the clock gate. Returns the new correction.
        """
        if measured_ms_per_step <= 0:
            return self.correction.get(w.wid, 1.0)
        rate = (w.step_rate / self.cfg.reference_rate) if w.step_rate and w.step_rate > 0 else 1.0
        share = min(1.0, w.cores) if w.cores and w.cores > 0 else 1.0
        target = (self.overhead_ms(w) + cost_ms) / (rate * share * measured_ms_per_step)
        target = min(max(target, self.cfg.correction_min), self.cfg.correction_max)
        old = self.correction.get(w.wid, 1.0)
        if w.realtime and measured_ms_per_step <= max(w.basic_ms, 1) * self.cfg.realtime_floor:
            # Paced by Webots' real-time mode, not loaded: real time bounds the
            # step from below, so it can show the worker faster, never slower.
            target = max(target, old)
        new = old + self.cfg.correction_alpha * (target - old)
        self.correction[w.wid] = new
        return new

    def relax(self, wid: str, dt_s: float) -> float:
        """Let an idle worker's correction decay toward 1 (half-life
        ``idle_relax_s``): with nothing to measure, an old penalty or bonus
        would otherwise last for ever. Returns the new correction."""
        old = self.correction.get(wid)
        if old is None or dt_s <= 0:
            return 1.0 if old is None else old
        new = 1.0 + (old - 1.0) * 0.5 ** (dt_s / self.cfg.idle_relax_s)
        self.correction[wid] = new
        return new

    def forget(self, wid: str) -> None:
        self.correction.pop(wid, None)

    def record_move(self, members: Iterable[str], now: float) -> None:
        for name in members:
            self.moved_at[name] = now

    def cooling(self, unit: Unit, now: float) -> bool:
        return any(now - self.moved_at.get(m, -math.inf) < self.cfg.cooldown_s for m in unit.members)

    def bound_cooling(self, unit: Unit, last: Mapping[str, float], now: float) -> bool:
        return any(now - last.get(m, -math.inf) < self.cfg.bound_cooldown_s for m in unit.members)

    @staticmethod
    def bound_bodies(unit: Unit) -> tuple[str, ...]:
        """The bodies a bound cooldown is recorded for: the island's anchor,
        so that a prop that touched it carries nothing to its next island."""
        return (unit.anchor,) if unit.anchor in unit.members else unit.members

    def prune_bound(self, now: float) -> None:
        for last in (self.bound_moved_at, self.room_made_at):
            for name in [n for n, t in last.items() if now - t >= self.cfg.bound_cooldown_s]:
                del last[name]

    # ----- planning
    def plan(self, workers: Mapping[str, WorkerState], units: Iterable[Unit], now: float,
             max_moves: int | None = None, sticky: bool = True) -> Plan:
        """One balancing round.

        max_moves overrides the configured number of improvement moves;
        sticky=False leaves the region owners as they were (a what-if plan).
        """
        units = sorted(units, key=lambda u: u.key)
        by_key = {u.key: u for u in units}
        usable = {wid: w for wid, w in sorted(workers.items()) if self.eligible(w)}
        plan = Plan(eligible=sorted(usable))
        assign: dict[str, str | None] = {u.key: u.owner for u in units}
        cost: dict[str, float] = {wid: 0.0 for wid in usable}
        for u in units:
            if assign[u.key] in cost:
                cost[assign[u.key]] += u.cost_ms  # type: ignore[index]
        total_cost = sum(u.cost_ms for u in units) or 1.0
        host_cost: dict[str, float] = {}
        for u in units:
            owner = assign[u.key]
            if owner in workers:
                host = workers[owner].host
                host_cost[host] = host_cost.get(host, 0.0) + u.cost_ms

        def load(wid: str, extra: float = 0.0) -> float:
            return self.load_of(usable[wid], cost[wid] + extra)

        def cap(host: str) -> float:
            return self.policy(host).max_share + self.cfg.share_tolerance

        def share_ok(unit: Unit, dst: str) -> bool:
            host = usable[dst].host
            src = assign[unit.key]
            if src in workers and workers[src].host == host:
                return True  # the host's share stays as it is, inside the band too
            return (host_cost.get(host, 0.0) + unit.cost_ms) / total_cost <= cap(host)

        def shift(unit: Unit, dst: str) -> None:
            src = assign[unit.key]
            if src in cost:
                cost[src] -= unit.cost_ms  # type: ignore[index]
            if src in workers:
                h = workers[src].host  # type: ignore[index]
                host_cost[h] = host_cost.get(h, 0.0) - unit.cost_ms
            cost[dst] += unit.cost_ms
            host_cost[usable[dst].host] = host_cost.get(usable[dst].host, 0.0) + unit.cost_ms
            assign[unit.key] = dst

        def apply(unit: Unit, dst: str, reason: str, gain_ms: float = 0.0) -> None:
            src = assign[unit.key]
            shift(unit, dst)
            plan.moves.append(Move(unit.key, unit.members, src, dst, reason, round(gain_ms, 3)))

        def snapshot() -> tuple[dict[str, float], dict[str, float], dict[str, str | None]]:
            return dict(cost), dict(host_cost), dict(assign)

        def restore(saved: tuple[dict[str, float], dict[str, float], dict[str, str | None]]) -> None:
            for live, old in zip((cost, host_cost, assign), saved):
                live.clear()
                live.update(old)  # type: ignore[arg-type]

        def affinity(unit: Unit, dst: str) -> float:
            return 0.0 if self.region_owner.get(unit.cell, dst) == dst else self.cfg.affinity_ms

        def best_destination(unit: Unit, exclude: str | None, respect_share: bool) -> str | None:
            choices = []
            for wid in usable:
                if wid == exclude or not self.step_ok(unit, usable[wid]):
                    continue
                if respect_share and not share_ok(unit, wid):
                    continue
                others = max((load(o) for o in usable if o not in (wid, exclude)), default=0.0)
                after = load(wid, unit.cost_ms)
                score = max(others, after) * REFERENCE_STEP_MS + affinity(unit, wid)
                choices.append((round(score, 9), round(after, 9), wid))
            return min(choices)[2] if choices else None

        # 1. Islands without a usable worker: heaviest first, each where it
        #    raises the maximum least (longest processing time first).
        orphans = [u for u in units if u.movable and (
            assign[u.key] not in usable or not self.step_ok(u, usable[assign[u.key]])  # type: ignore[index]
            or (u.pinned is not None and u.pinned in usable and assign[u.key] != u.pinned))]
        for u in sorted(orphans, key=lambda x: (-x.cost_ms, x.key)):
            if u.pinned is not None and u.pinned in usable and self.step_ok(u, usable[u.pinned]):
                apply(u, u.pinned, "pin")
                continue
            dst = best_destination(u, None, True) or best_destination(u, None, False)
            if dst is None:
                plan.unplaced.append(u.key)
            else:
                apply(u, dst, "orphan")

        # 2. Hosts past their share and the shed band shed islands back down
        #    to the share, the move that leaves the lowest maximum load first.
        shedding = {h for h, c in host_cost.items() if c / total_cost > cap(h) + self.cfg.shed_band}
        for _ in range(len(units)):
            over = sorted(h for h in shedding if host_cost.get(h, 0.0) / total_cost > cap(h))
            if not over:
                break
            candidates = []
            for host in over:
                for u in units:
                    src = assign[u.key]
                    if (not u.movable or u.pinned or src not in usable or usable[src].host != host):  # type: ignore[index]
                        continue
                    for wid in usable:
                        if usable[wid].host == host or not self.step_ok(u, usable[wid]) or not share_ok(u, wid):
                            continue
                        after = max(max((load(o) for o in usable if o not in (src, wid)), default=0.0),
                                    load(src, -u.cost_ms), load(wid, u.cost_ms))  # type: ignore[arg-type]
                        candidates.append((round(after, 9), u.key, wid))
            if not candidates:
                plan.cap_violations = over
                break
            _, key, wid = min(candidates)
            apply(by_key[key], wid, "host_cap")

        def move_gain(u: Unit, top: str, top_ms: float, wid: str,
                      speed: float | None = None) -> tuple[float, float, float] | None:
            """(gain, new max, local gain) in ms if island ``u`` went from
            ``top`` to ``wid`` now; None if the move is not allowed. The local
            gain counts only the two workers the move touches. ``speed``, if
            given, is the speed ``wid`` is expected to run the island at
            instead of its learnt one (see ``transfer_speed``)."""
            if wid == top or not self.step_ok(u, usable[wid]) or not share_ok(u, wid):
                return None
            others = max((load(o) for o in usable if o not in (top, wid)), default=0.0)
            landing = load(wid, u.cost_ms)
            if speed is not None:
                w = usable[wid]
                landing = (self.overhead_ms(w) + cost[wid] + u.cost_ms) / (max(w.basic_ms, 1) * speed)
            local_ms = max(load(top, -u.cost_ms), landing) * REFERENCE_STEP_MS
            new_ms = max(others * REFERENCE_STEP_MS, local_ms)
            aff = affinity(u, wid)
            return top_ms - new_ms - aff, new_ms, top_ms - local_ms - aff

        def passes(gain: float, local: float, threshold: float, behind: bool) -> bool:
            """A move pays if it lowers the maximum by the threshold, or, when
            the most loaded worker cannot keep real time, if it lowers the
            highest load among the workers it touches by the threshold: with
            two bottlenecks neither move alone lowers the maximum. Each such
            move lowers the sorted list of loads, so moves on fixed loads
            cannot cycle."""
            return gain >= threshold or (behind and local >= threshold)

        def bound_island(held: list[Unit]) -> Unit | None:
            """The island a worker carrying ``held`` is bound by: the heaviest
            (by cost, then key), if it outweighs the rest together."""
            if not held:
                return None
            top_unit = max(held, key=lambda u: (u.cost_ms, u.key))
            rest = sum(u.cost_ms for u in held) - top_unit.cost_ms
            return top_unit if len(held) == 1 or top_unit.cost_ms > rest else None

        def faster(top: str, wid: str) -> bool:
            """``wid`` is on another host, both workers are calibrated, and
            ``wid``'s calibrated speed beats the bound worker's by the
            hysteresis. Calibrated, not learnt: a correction follows what the
            worker carries (see the module docstring). A worker whose
            calibration failed runs at the reference speed, which says
            nothing about its host."""
            a, b = usable[top], usable[wid]
            if a.host == b.host or not (a.step_rate and a.step_rate > 0 and b.step_rate and b.step_rate > 0):
                return False
            return self.base_speed(b) >= self.base_speed(a) * (1.0 + self.cfg.hysteresis)

        def transfer_speed(top: str, wid: str) -> float:
            """The speed the bound island on ``top`` is expected to run at on
            the calibrated-faster worker ``wid``: its own learnt speed on
            ``top`` scaled by the two workers' calibrated speeds, and by
            ``wid``'s correction where that is below 1, or ``wid``'s learnt
            speed if that is higher. A free worker's correction above 1 says
            little about a heavy island: it relaxes towards 1 while the worker
            is idle (an empty sm01 worker read 1.03 while its sibling ran a fly
            at 1.15, 16 December), or reads fast from props. The island's own
            worker measures it, and the calibration carries that across. One
            below 1 is kept: the worker measured slow (contention on its cores,
            say), which slows any island, and the bound rules have no way back
            to a calibrated-slower host."""
            a, b = usable[top], usable[wid]
            slow = min(1.0, self.correction.get(wid, 1.0))
            return max(self.speed(b), self.speed(a) * self.base_speed(b) / self.base_speed(a) * slow)

        def next_to_nothing(cost_ms: float, u: Unit) -> bool:
            """Islands weighing ``cost_ms`` together are within the
            hysteresis of island ``u``: props beside a fly. They do not keep a
            worker from counting as free for it, nor it from counting as
            alone on its own."""
            return cost_ms < self.cfg.hysteresis * u.cost_ms

        def bound_may_act(u: Unit, top: str, last: Mapping[str, float]) -> bool:
            return (u.movable and not u.pinned and not self.cooling(u, now)
                    and load(top) > self.cfg.bound_min_load and not self.bound_cooling(u, last, now))

        def evictable(v: Unit, u: Unit) -> bool:
            # Lighter only, by evict_margin_ms: an island as heavy (the other
            # fly, against a fly touching a prop) would only move the
            # bottleneck, and then come back for room of its own.
            return (v.movable and not v.pinned and not self.cooling(v, now)
                    and v.cost_ms < u.cost_ms - self.cfg.evict_margin_ms
                    and not self.bound_cooling(v, self.bound_moved_at, now))

        def eviction_target(v: Unit, top: str, dst: str) -> str | None:
            """The worker off ``dst``'s host (and not ``top``) that takes island
            ``v`` with the lowest resulting load."""
            choices = []
            for wid in usable:
                if (wid in (top, dst) or usable[wid].host == usable[dst].host
                        or not self.step_ok(v, usable[wid]) or not share_ok(v, wid)):
                    continue
                choices.append((round(load(wid, v.cost_ms), 9), round(affinity(v, wid), 9), wid))
            return min(choices)[2] if choices else None

        def make_room(u: Unit, top: str, top_ms: float,
                      threshold: float) -> tuple[str, list[tuple[Unit, str]], float] | None:
            """The cheapest way to free a calibrated-faster worker for the
            bound island ``u``: (worker, [(island, new worker)], predicted
            gain). The worker is freed (next to nothing is left on it), so the
            island will be alone there; then, while the host is over its
            share, lighter islands leave the host's workers too, the freed one
            included. Evicted islands go off that host.

            The island's own move is charged a full region affinity: the
            moves change the region owners, and with them the tie-breaker
            the follow-up round charges the island. Its local gain counts
            the bound worker, the freed one and every worker an evicted
            island goes to, so nothing gets worse while it waits: each of
            them stays below the bound worker by the threshold."""
            def pays(dst: str, evicted: list[tuple[Unit, str]]) -> tuple[float, float] | None:
                move = move_gain(u, top, top_ms, dst, transfer_speed(top, dst))
                if move is None:
                    return None
                charge = self.cfg.affinity_ms - affinity(u, dst)
                landed_ms = max((load(to) for _, to in evicted), default=0.0) * REFERENCE_STEP_MS
                return move[0] - charge, min(move[2] - charge, top_ms - landed_ms - self.cfg.affinity_ms)

            def by_weight(vs: Iterable[Unit]) -> list[Unit]:
                return sorted(vs, key=lambda v: (-v.cost_ms, v.key))

            best: tuple[tuple[float, float, int, float, str], str, list[tuple[Unit, str]], float] | None = None
            for dst in usable:
                if dst == top or not faster(top, dst) or not self.step_ok(u, usable[dst]):
                    continue
                host = usable[dst].host
                saved = snapshot()
                evicted: list[tuple[Unit, str]] = []
                freed = True
                for v in by_weight(v for v in units if assign[v.key] == dst):
                    if next_to_nothing(sum(w.cost_ms for w in units if assign[w.key] == dst), u):
                        break  # props may stay: the island is alone beside them
                    to = eviction_target(v, top, dst) if evictable(v, u) else None
                    if to is None:
                        freed = False
                        break
                    shift(v, to)
                    evicted.append((v, to))
                # The host's share counts what stayed on the freed worker too.
                on_host = by_weight(v for v in units if assign[v.key] in usable
                                    and usable[assign[v.key]].host == host)  # type: ignore[index]
                for v in on_host if freed else []:
                    if share_ok(u, dst):
                        break
                    to = eviction_target(v, top, dst) if evictable(v, u) else None
                    if to is not None:
                        shift(v, to)
                        evicted.append((v, to))
                paid = pays(dst, evicted) if freed else None
                # Only called behind real time (bound_may_act), so the local
                # gain may carry it, as in step 3.
                if evicted and paid is not None and passes(*paid, threshold, True):
                    gain, local = paid
                    rank = (round(-gain, 9), round(-local, 9), len(evicted),
                            round(sum(v.cost_ms for v, _ in evicted), 9), dst)
                    if best is None or rank < best[0]:
                        best = (rank, dst, evicted, gain if gain >= threshold else local)
                restore(saved)
            return None if best is None else (best[1], best[2], best[3])

        # 3. Improvement: one island off the most loaded worker per move,
        #    only past the hysteresis.
        if sticky:
            self.prune_bound(now)
        for _ in range(self.cfg.max_moves if max_moves is None else max_moves):
            if len(usable) < 2:
                break
            top = max(usable, key=lambda wid: (load(wid), wid))
            top_ms = load(top) * REFERENCE_STEP_MS
            on_top = [u for u in units if assign[u.key] == top]
            if not on_top:
                break
            # The worker is bound by its heaviest island when that island
            # outweighs the rest of what it carries (props beside a fly do not
            # change that): only the bound rules move it, on calibrated speeds.
            bound = bound_island(on_top)
            candidates = [bound] if bound is not None and bound_may_act(bound, top, self.bound_moved_at) else []
            # Its neighbours move as before; an island that moved alone off a
            # bound worker stays for bound_cooldown_s, also once others join it.
            candidates += [u for u in on_top if u is not bound and u.movable and not u.pinned
                           and not self.cooling(u, now) and not self.bound_cooling(u, self.bound_moved_at, now)]
            threshold = max(self.cfg.hysteresis * top_ms, self.cfg.min_gain_ms)
            behind = load(top) > self.cfg.bound_min_load
            heaviest = max(u.cost_ms for u in on_top)
            alone = bound is not None and next_to_nothing(sum(u.cost_ms for u in on_top) - bound.cost_ms, bound)
            best: tuple[bool, float, float, float, str, str] | None = None
            for u in candidates:
                for wid in usable:
                    if u is bound:
                        # Only to a worker that holds next to nothing, where
                        # it is alone and only these rules move it again: alone
                        # already, only to a calibrated-faster one; sharing
                        # its worker, to any (once, it is then alone).
                        if not next_to_nothing(sum(v.cost_ms for v in units if assign[v.key] == wid), u):
                            continue
                        if alone and not faster(top, wid):
                            continue
                        may_local = behind
                        # On a faster host, judged by its own measured speed.
                        speed = transfer_speed(top, wid) if faster(top, wid) else None
                    else:
                        # The local gain moves only islands lighter than the
                        # heaviest on the worker: the heaviest, moved on learnt
                        # speeds onto a worker that reads fast because it
                        # carries little, hops on.
                        may_local = behind and u.cost_ms < heaviest
                        speed = None
                    found = move_gain(u, top, top_ms, wid, speed)
                    if found is None:
                        continue
                    gain, new_ms, local = found
                    cand = (not passes(gain, local, threshold, may_local), round(-gain, 9), round(-local, 9),
                            round(new_ms, 9), u.key, wid)
                    if best is None or cand < best:
                        best = cand
            if best is not None and not best[0]:
                gain, local = -best[1], -best[2]
                # The cooldown is for a move to a faster host, a prediction the
                # measurements there may prove wrong; a move off a shared
                # worker onto a free one cannot repeat (it is alone there).
                if by_key[best[4]] is bound and faster(top, best[5]) and sticky:
                    for m in self.bound_bodies(bound):
                        self.bound_moved_at[m] = now
                apply(by_key[best[4]], best[5], "balance", gain if gain >= threshold else local)
                continue
            # Room only for an island whose own move may follow at once.
            if (bound is not None and bound_may_act(bound, top, self.room_made_at)
                    and bound_may_act(bound, top, self.bound_moved_at)):
                room = make_room(bound, top, top_ms, threshold)
                if room is not None:
                    dst, evicted, gain = room
                    for v, to in evicted:
                        apply(v, to, "make_room")
                    plan.room_for, plan.room_gain_ms = (bound.key, dst), round(gain, 3)
                    if sticky:
                        for m in self.bound_bodies(bound):
                            self.room_made_at[m] = now
            break

        # Results.
        for key, wid in assign.items():
            if wid in usable:
                plan.assignment[key] = wid  # type: ignore[assignment]
        for wid, w in usable.items():
            plan.load[wid] = round(load(wid), 4)
            plan.predicted_ms[wid] = round(load(wid) * REFERENCE_STEP_MS, 3)
            plan.speed[wid] = round(self.speed(w), 4)
        if plan.load:
            plan.bottleneck = max(plan.load, key=lambda wid: (plan.load[wid], wid))
            if plan.bound_by is None:
                held = bound_island([u for u in units if assign[u.key] == plan.bottleneck])
                plan.bound_by = None if held is None else held.key
        for host, c in sorted(host_cost.items()):
            if c > 0:
                plan.host_share[host] = round(c / total_cost, 4)
        arch_cost: dict[str, float] = {}
        for u in units:
            wid = assign[u.key]
            if wid in usable:
                arch = usable[wid].arch  # type: ignore[index]
                arch_cost[arch] = arch_cost.get(arch, 0.0) + u.cost_ms
        plan.arch_share = {a: round(c / total_cost, 4) for a, c in sorted(arch_cost.items())}
        saved = dict(self.region_owner)
        plan.region_owner = self.update_regions(units, assign, usable, load)
        if not sticky:
            self.region_owner = saved
        return plan

    def placement(self, workers: Mapping[str, WorkerState], units: Iterable[Unit]) -> Plan:
        """Repair only (islands without a usable worker, host caps): no
        improvement moves, no cooldowns, sticky state unchanged. Recovery
        uses it to place a dead worker's islands."""
        return self.plan(workers, units, math.inf, max_moves=0, sticky=False)

    def update_regions(self, units: list[Unit], assign: Mapping[str, str | None],
                       usable: Mapping[str, WorkerState],
                       load: Callable[[str], float]) -> dict[str, str]:
        """Sticky region owners: a region changes owner only when another
        worker holds more than (1 + hysteresis) times its current owner's
        share of the region's cost, or its owner is gone."""
        per_cell: dict[str, dict[str, float]] = {}
        for u in units:
            wid = assign[u.key]
            if wid in usable:
                cell = per_cell.setdefault(u.cell, {})
                cell[wid] = cell.get(wid, 0.0) + u.cost_ms  # type: ignore[index]
        for cell in set(self.region_owner) | set(per_cell):
            held = per_cell.get(cell, {})
            prev = self.region_owner.get(cell)
            if held:
                best = max(sorted(held), key=lambda wid: held[wid])
                if prev in usable and held.get(prev, 0.0) * (1.0 + self.cfg.hysteresis) >= held[best]:
                    continue
                self.region_owner[cell] = best
            elif prev not in usable and usable:
                self.region_owner[cell] = min(sorted(usable), key=lambda wid: (load(wid), wid))
        return dict(sorted(self.region_owner.items()))

    def choose_worker(self, workers: Mapping[str, WorkerState], units: Iterable[Unit],
                      cost_ms: float, cell: str, max_step_ms: int = REFERENCE_STEP_MS,
                      exclude: Iterable[str] = ()) -> str | None:
        """Best live worker for one more island (recovery placement).

        Leaves the balancer's sticky state (region owners) unchanged.
        """
        probe = Unit("__probe__", ("__probe__",), cost_ms, cell, None, max_step_ms)
        excluded = set(exclude)
        pool = {wid: w for wid, w in workers.items() if wid not in excluded}
        return self.placement(pool, list(units) + [probe]).assignment.get("__probe__")


def unit_key(members: Iterable[str]) -> str:
    return "+".join(sorted(members))
