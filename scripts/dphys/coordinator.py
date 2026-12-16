#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Distributed Webots physics coordinator.

Owns the authority map of one shared world that several Webots physics
workers simulate together. Each entity (robot or loose prop) is simulated by
exactly one worker; the others show it as a ghost avatar.

Interaction groups: entities closer than their pair's merge radius form one
group, which always lives in a single worker, so contact between them (two
NAOs, a NAO and a ball) is solved exactly by one ODE island. Co-located pairs
split only beyond 1.33x the merge radius (hysteresis).

Placement, ``--placement balanced`` (default): every group, or single body,
is an island, and balancer.py places the islands on the workers so as to
minimise the most loaded worker's step time. Workers register their
architecture, CPUs, memory and calibrated step rate, and report the wall time
their steps take; arm64 and amd64 workers are used together. Islands stay
where they are unless a move lowers the maximum by more than the hysteresis,
outside a per-body cooldown; hosts can be disabled (sm01 by default) or
capped to a share of the world. Regions (cells) seed placement and break
ties, and have sticky owners, but crossing a cell edge alone hands nothing
over.

``--placement static`` keeps the prototype's rules for its trials: an entity
belongs to the worker that the config's cell_worker map gives its cell; a
group lives on the worker that owns its robots' cells when every robot
stands inside that worker's cells (past the margin), else on the worker that
already holds most of it (robots count double).

Status: GET /status (placement, per-worker load, regions, islands, holds),
/metrics (Prometheus text) and /healthz on ``--status-listen``.

Restart safety: with ``--state-file`` the owner map, the latest checkpoint of
every body and the balancer's sticky state are saved every few seconds and on
SIGTERM. A restarted coordinator reloads them; fresh workers then remove
those bodies at start-up and import them from the checkpoints, and resuming
workers keep the bodies they still hold. A body the saved map gives a
resuming worker that it does not hold becomes unhosted: another resuming
worker may claim it, else it is imported from its checkpoint after the
start-up grace.

State identity: the config's ``world`` block (make_trial_config.py) names
the worker world: a hash of the world file and of every PROTO it declares,
local PROTO files by content. The state file records it, and a state saved
for another world (or by an older coordinator, with no identity) is never
restored: it is archived beside itself (``<state>.stale-<UTC time>``), a
``state_stale`` (or ``state_version_mismatch``) event names why, and the
coordinator starts from the config. Restoring checkpoints of PROTOs the new
world no longer declares made every import fail on redeploy (15 December).
Only the bodies' part is discarded (owner map, checkpoints, poses, regions,
corrections): the world clock and the workers' clock offsets are restored
from any readable state file, so workers that keep running across the
restart keep their clocks.

Failed imports: a worker whose import Webots refuses (a PROTO not declared
importable, a syntax error) answers ``adopted`` with an error, and the body
is lost, never hosted. Then, in order: a live worker that holds it keeps it
(never the handoff's source, whose last report may predate its export); a
swap whose fallback import was refused goes back to its source, which keeps
the body parked; while the coordinator stops, the checkpoint is kept for the
next one (``recovery_deferred``); the checkpoint is retried where recovery
placement would put it, among the workers the balancer may use (host policy,
memory, not drained, a fine enough physics step, protocol 2) that have not
refused it, the handoff's source first if it qualifies (``import_retry``),
else on the handoff's source as a last resort (``last_resort``; even
drained or with a coarse physics step, never on a disabled host), since the
checkpoint is the body's live state (the source is kept for the whole
recovery, which ends when the body is hosted again); while eligible
workers are still starting (a fenced dead one counts, its Webots
restarting), or none is eligible at all, it waits
(``recovery_deferred``, ``deferral_end``), going to an eligible protocol 1
worker if no protocol 2 worker is eligible (a rollout; once per worker and
body per ``--refusal-memory-s``); once eligible workers exist and every one
has refused it, it is dropped (``checkpoint_dropped``); then the body is
placed from the world file's copy the same way, waiting the same way
(``adopt`` with source ``default``, event ``default_restore``); otherwise it
is unhosted (``body_unrecoverable``): a disabled host is never used, and a
drain is waived only for the source's last resort. Recoveries of a dead
worker's bodies and of unhosted bodies follow the same rules. A refusal is
remembered per worker and body for ``--refusal-memory-s`` (at least
``REFUSAL_MEMORY_MIN_S``): the planner (for the body's whole island),
handoffs and prebuilds leave that worker alone for that body until then (or
until its Webots restarts, it imports the body after all, or the body's node
type changes). Within one recovery the workers that refused are never asked
again, however short the memory; the recovery ends when the body is hosted
again by any path. A worker that loses a body's node (an invalid handle)
reports it (``lost``), and an owner that has not reported a body it
owns, with nothing in flight, for ``--missing-grace-s`` loses it
(``owner_missing``); either way it is re-created like any unhosted body.
A checkpoint or swap state that is not finite (a body whose physics blew
up) never replaces the last good checkpoint (``checkpoint_nonfinite``,
``state_nonfinite``): the last good one is imported instead.

Protocol (PROTOCOL): workers name theirs in their hello, and leases announce
the coordinator's. Refused-import replies, ``lost`` reports and adopts from
the world default are protocol 2. A protocol-2 worker sends import errors
only to a coordinator that announced 2 (an older one resent the refused
checkpoint for ever, and took a refused prebuild for a replica), and this
coordinator retries and places defaults only on protocol-2 workers. Deploy
the coordinator first, or together with the workers.

Wall pacing: Webots' real-time mode never makes up a stall, and workers
tied together by the window each lose time on every jitter (world pace 0.95
with every worker empty, 15 December). Workers may instead run in Webots'
fast mode while the coordinator paces the world: every gate is also capped
by a line that advances one sim ms per wall ms, so a worker that fell
behind catches up as fast as it can and nothing ever runs ahead of real
time. Each worker's cap is the line minus its agent step: a step it may
start ends at or before the line. The line is anchored at the window base
when pacing starts (a coordinator start, or after every worker left), so a
restarted coordinator never bursts to make up its downtime, and it is moved
back whenever the window base falls more than ``--pace-debt-ms`` (default
``--max-lag-ms``) behind it: catch-up is bounded. With the default 500 ms a
2 s stall makes up 0.5 s and gives up 1.5 s. Slides come in episodes
(``pace_slide`` start and end, one each): an episode ends once the world is
back within half the bound, or after 1 s without a slide, so a world below
real time logs one episode, not a slide per push. The cap moves with the
wall clock, so it is refreshed on the control loop's 20 ms tick; a push on a
worker's message keeps the cap last sent (gate traffic linear in the worker
count). Workers name their Webots mode in their hello; ``--pace auto``
(default) paces the world whenever a live worker runs in fast mode (a
paused or unknown mode does not), ``--pace wall`` always. There is no way to
run a fast worker without the wall cap, and the worker paces itself to real
time whenever no coordinator caps it. basicTimeStep, the agent step and
sensor periods are untouched. ``world_pace`` stays sim seconds per wall
second of the slowest worker in the window.

Lease hold: on SIGTERM (a planned restart) the coordinator stops planning,
lets the handoffs in flight finish (``--exit-drain-s``), sends every worker
a hold of ``--exit-hold-s``, waits for each to acknowledge it (up to
``--exit-hold-ack-s``), saves its state and exits. Held workers wait at
their clock gates instead of fencing themselves and reconnect to the
restarted coordinator, which resumes them with the bodies they hold: the
world pauses for the restart but is not restarted. A coordinator that dies
without SIGTERM sends no hold, and the workers fence themselves as before.

Clock: every worker may run at most WINDOW ms ahead of the slowest live one.
A worker silent for DEAD_S seconds is dropped from the window, and its
entities are re-adopted elsewhere from their last checkpoint. Any message
counts as a sign of life. A worker waiting at its clock gate has nothing
to report, so it sends ``gate_wait`` while it waits (every 0.25 s at most,
from its gate loop between two Webots steps): one held at its gate by a
stalled worker is never taken for silent with it, while a worker frozen
inside Webots still goes silent. Coordinators older than the message count
it as a sign of life too and ignore it, and workers older than it simply
never send it, so mixed versions work either way round.

World clock and worker clocks: Webots cannot set its own sim clock, and in
real-time mode a worker behind the world never catches up. So each worker
has a clock offset, world time = its own sim time + offset, applied to every
time it reports (state, export, adoption, checkpoint) and to every gate sent
to it. The offset is 0 unless the worker joins more than --align-ms behind
the world clock (the highest window base seen, kept in the state file): a
restarted Webots starts at 0 while the world may be hours on. Such a worker
is offset onto the world clock at its hello, stays out of the window base
(and, not having reported, out of placement) until its first report, and is
then offset again by what it fell behind while it started. Until that
report its gate allows one step, so it never steps against a gate that its
new offset makes stale. The same Webots
process (same host and pid, its clock not gone back) keeps its offset when
it reconnects: to this coordinator, or after a coordinator restart from the
state file, so a resumed worker's clock stays continuous.

Handoff: the source and target workers are held at a common sim time T; the
source exports the node (pose, hidden joint positions and body velocities)
and removes it; the target imports it. The robot's controller restarts in
the target from the shared world clock. A handoff whose source answers with
an error, or exports nothing within --migrate-timeout-s, is aborted and the
body stays with the source; once exported, the body belongs to the target.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import re
import signal
import socket
import time
from dataclasses import dataclass, field, replace
from typing import Any

from balancer import (
    DEFAULT_COSTS_MS,
    DEFAULT_MAX_STEP_MS,
    Balancer,
    BalancerConfig,
    HostPolicy,
    Plan,
    Unit,
    WorkerState,
    unit_key,
)

# 2: the state names the world it belongs to ("world"); a version 1 state
# has no identity and is archived, not restored.
STATE_VERSION = 2
# Seconds before a worker retries a prebuild that Webots refused there.
PREBUILD_RETRY_S = 60.0
# The shortest --refusal-memory-s: a shorter memory lets the planner offer a
# body back to a worker that refused it before the handoff round trip (plan,
# cooldown, export, refusal) is over, the loop the memory exists to stop.
REFUSAL_MEMORY_MIN_S = 60.0
# Import errors that are not Webots refusing the body: the worker had nothing
# to import (no checkpoint text, no copy in its world file). They end the
# current retry ladder there (Coordinator.ladder), but are not remembered as
# refusals for --refusal-memory-s.
NOT_REFUSALS = frozenset({"nothing to import", "no world default"})
# Worker protocol. 2: workers report refused imports (adopted/prebuilt with
# an error), lost nodes and their Webots mode, and accept adopt with source
# "default". The coordinator announces it in every lease, and a worker sends
# import errors only to a coordinator that announced 2: an older one resent
# the same refused checkpoint for ever. Workers name theirs in their hello.
PROTOCOL = 2
# A pace_slide episode ends once the world is back under half the debt bound,
# or after this long without a slide.
SLIDE_QUIET_S = 1.0
# Owner of a body no live worker is known to hold. adopt_unhosted imports it
# from its checkpoint (after the start-up grace), unless a resuming worker
# claims it first.
UNHOSTED = "-"
# Hosts the balancer leaves alone unless the config's "hosts" says otherwise:
# sm01 is Gail's host, and Gail has priority there.
DEFAULT_HOSTS: dict[str, dict[str, Any]] = {"sm01": {"enabled": False}}

KINDS = {  # prefix -> (kind, merge radius m)
    "AARNN_NETWORK_SHARED_SNN": ("nao", 1.2),
    "AARNN_NETWORK_NAO": ("nao", 1.2),
    "AARNN_NETWORK_CELEGANS": ("worm", 0.3),
    "AARNN_SLOT_06": ("fly", 0.3),
    "AARNN_SLOT_09": ("fly", 0.3),
    "AARNN_SLOT_07": ("fish", 0.4),
    "NM_PLAY_": ("prop", 0.35),
}


def kind_of(name):
    for prefix, (kind, radius) in KINDS.items():
        if name.startswith(prefix):
            return kind, radius
    return "prop", 0.35


def pair_radius(a, b):
    ka, ra = kind_of(a)
    kb, rb = kind_of(b)
    if ka == "prop" and kb == "prop":
        return 0.25
    if "prop" in (ka, kb):
        other = rb if ka == "prop" else ra
        return min(0.6, max(0.35, other * 0.5))
    return max(ra, rb)


def finite_vec(values: Any, size: int = 3) -> list[float] | None:
    """The first ``size`` values as floats if all are finite, else None. A
    worker that reports a NaN pose (an invalid node, broken physics) must
    not have it stored, nor sent to the other workers as a ghost."""
    try:
        out = [float(v) for v in list(values)[:size]]
    except (TypeError, ValueError):
        return None
    return out if len(out) == size and all(math.isfinite(v) for v in out) else None


def finite_text(wbt: str) -> bool:
    """No NaN or infinity among a node's numbers: a body whose physics blew
    up exports non-finite fields, and such a checkpoint must not replace the
    last good one. Token-aware: quoted strings, comments, DEF/USE/IS names
    and node types (a name before ``{``) may be called nan or inf."""
    if NONFINITE_RE.search(wbt) is None:
        return True  # the common case, without tokenising
    toks = [t for t in WBT_TOKEN_RE.findall(wbt) if t[0] not in '"#']
    for i, tok in enumerate(toks):
        if NONFINITE_TOKEN_RE.fullmatch(tok) is None:
            continue
        if i > 0 and toks[i - 1] in ("DEF", "USE", "IS"):
            continue
        if i + 1 < len(toks) and toks[i + 1] == "{":
            continue
        return False
    return True


NONFINITE_RE = re.compile(r"(?<![A-Za-z0-9_.])[-+]?(?:nan|inf(?:inity)?)(?![A-Za-z0-9_])", re.I)
NONFINITE_TOKEN_RE = re.compile(r"[-+]?(?:nan|inf(?:inity)?)", re.I)
# A quoted string, a comment, a bracket or comma, or any other run.
WBT_TOKEN_RE = re.compile(r'"(?:[^"\\]|\\.)*"|#[^\n]*|[{}\[\],]|[^\s{}\[\],"#]+')
NODE_TYPE_RE = re.compile(r"\s*(?:DEF\s+\S+\s+)?([A-Za-z_][A-Za-z0-9_]*)")


def node_type(wbt: str | None) -> str | None:
    """The node type of an exported body (its PROTO), DEF name skipped."""
    m = NODE_TYPE_RE.match(wbt or "")
    return m.group(1) if m else None


@dataclass
class Refusal:
    """A worker that refused to import a body: Webots there could not
    import its node type (an engine or world without that PROTO)."""

    node_type: str | None  # what it refused; None for the world default
    pid: int | None  # that worker's Webots: a restarted one may import it
    at: float  # monotonic time


@dataclass
class Deferral:
    """A recovery that waits (Coordinator.retry_deferred): no worker may take
    the body now, but workers are still starting, or none is eligible at
    all. A worker still starting holds it for Coordinator.deferral_limit_s()
    of that worker at most, from ``since``."""

    since: float  # monotonic time
    source: str  # "checkpoint" or "default": what to import
    why: str  # what started the recovery, for the events
    tag: str = "import_retry"  # the event (and adopt tag) of the import that ends it
    reason: str = ""  # why it waits now: "workers still starting" or "no eligible worker"
    waiting: list[str] = field(default_factory=list)  # the workers still starting


def finite_state(state: Any) -> bool:
    """A swap state whose root pose is finite (joints and velocities are
    sanitised where it is applied)."""
    return (isinstance(state, dict) and finite_vec(state.get("t"), 3) is not None
            and finite_vec(state.get("r"), 4) is not None)


class WallPacer:
    """The world's real-time line (see "Wall pacing" above).

    line(now) = anchor_sim + (now - anchor_wall), in sim ms. It is anchored
    at the window base the first time it is asked for (no burst after a
    coordinator start), advances one sim ms per wall ms, and is moved back
    to base + max_debt_ms whenever the base falls further behind it, so it
    never runs ahead of the wall clock and the world never catches up more
    than max_debt_ms in a burst.

    A world below real time slides on almost every push: slides are grouped
    into episodes, which end once the debt is back under max_debt_ms / 2 or
    after SLIDE_QUIET_S without a slide."""

    def __init__(self, max_debt_ms: float) -> None:
        self.max_debt_ms = max(0.0, float(max_debt_ms))
        self.anchor_sim_ms: float | None = None
        self.anchor_wall = 0.0
        self.slid_ms = 0.0  # sim time the line has been moved back by, in total
        self.slides = 0  # episodes
        self.episode: tuple[float, float] | None = None  # (wall start, slid_ms at start)
        self.last_slide = 0.0

    def reset(self) -> None:
        self.anchor_sim_ms = None
        self.episode = None

    def line(self, now: float) -> float | None:
        if self.anchor_sim_ms is None:
            return None
        return self.anchor_sim_ms + (now - self.anchor_wall) * 1000.0

    def advance(self, base_ms: float, now: float) -> tuple[float, str | None]:
        """The line now, for a window base of base_ms, and what changed:
        "anchor" (first use), "slide_start", "slide_end" or None."""
        line = self.line(now)
        if line is None:
            self.anchor_sim_ms, self.anchor_wall = base_ms, now
            return base_ms, "anchor"
        if line - base_ms > self.max_debt_ms:
            new = base_ms + self.max_debt_ms
            started = self.episode is None
            if started:
                self.episode = (now, self.slid_ms)
                self.slides += 1
            self.slid_ms += line - new
            self.last_slide = now
            self.anchor_sim_ms, self.anchor_wall = new, now
            return new, "slide_start" if started else None
        if self.episode is not None and (line - base_ms < self.max_debt_ms / 2
                                         or now - self.last_slide >= SLIDE_QUIET_S):
            return line, "slide_end"
        return line, None

    def end_episode(self, now: float) -> tuple[float, float]:
        """Close the episode: (sim ms given up in it, wall s it lasted)."""
        start, slid0 = self.episode or (now, self.slid_ms)
        self.episode = None
        return self.slid_ms - slid0, now - start


class Worker:
    def __init__(self, wid: str, writer: asyncio.StreamWriter) -> None:
        self.wid = wid
        self.writer = writer
        self.t_ms = 0.0
        self.pace = 0.0
        self.seen = time.monotonic()  # the last message of any kind: the reaper's silence clock
        self.last_msg: str | None = None  # its type, named when the worker is declared dead
        self.gate_waits = 0  # gate_wait heartbeats heard (it waited at its clock gate)
        self.basic_ms = 8
        self.agent_ms = 32
        self.host = "?"
        self.alive = True
        # Registration (balancer inputs) and the reported load.
        self.arch = "unknown"
        self.cores = 1.0
        self.mem_mb = 0
        self.step_rate: float | None = None
        self.webots = ""
        self.ghost_removal = False
        self.world_host = False
        self.step_ms: float | None = None  # wall ms per agent step inside Webots' step
        self.comp: frozenset[str] = frozenset()  # bodies held, and since when
        self.comp_since = time.monotonic()
        self.restore_names: list[str] = []  # checkpoints to import once ownership is applied
        self.resuming = False  # had applied an ownership before it said hello (coordinator restart)
        self.drained = False  # operator drain: islands move off, nothing new arrives
        self.last_observe = 0.0
        self.hello_at = time.monotonic()
        self.hold_ms = None
        self.ents = {}
        self.busy = False  # inside a blocking scene change (import, controller start)
        self.reported = False  # has sent a state message since hello
        self.catching_up = False  # paused for a scene change, now running free
        self.gate_sent = None  # world time of the last gate sent (window gate, capped when paced)
        self.cap_sent: float | None = None  # world time of the last wall cap sent
        self.window_gate: float | None = None  # the window gate alone, without the wall cap
        # Webots simulation mode named in the hello: "realtime", "fast",
        # "pause" or "unknown". A worker too old to name it ran real time.
        self.mode = "realtime"
        self.proto = 1  # its protocol (PROTOCOL above); 1: older than refused-import reports
        self.faults: dict[str, int] = {}  # the worker's own counters (non-finite poses, lost nodes)
        # Fencing: how to stop this worker's Webots, and whether it has been.
        self.webots_pid = None
        self.pgid = None
        self.fence_started = False
        self.fenced = False
        self.hold_acked = False  # answered the lease hold of a planned exit
        self.last_ents = set()
        # World time = this worker's sim time + offset_ms (see "World clock").
        self.offset_ms = 0.0
        self.aligning = False  # offset onto the world clock at hello; out of the window until it reports

    def world(self, local_ms: float) -> float:
        return float(local_ms) + self.offset_ms

    def send(self, msg):
        if not self.alive:
            return
        try:
            self.writer.write((json.dumps(msg, separators=(",", ":")) + "\n").encode())
        except Exception:
            self.alive = False


class Coordinator:
    def __init__(self, cfg: dict[str, Any], args: argparse.Namespace) -> None:
        self.cfg = cfg
        self.args = args
        self.workers: dict[str, Worker] = {}
        self.owner: dict[str, str] = dict(cfg["initial_owner"])  # entity -> worker id
        self.pos = {}
        self.vel = {}
        self.checkpoints = {}  # entity -> (t_ms, wbt)
        self.migrating = {}  # entity -> migration record
        self.events = open(args.events, "a") if args.events else None
        self.t0 = time.monotonic()
        self.contacts = {}
        self.cell_of = {}
        # World hold: time during which every live worker is blocked at once.
        self.hold_cur_ms = 0.0
        self.hold_max_ms = 0.0
        self.hold_total_ms = 0.0
        self.hold_count = 0
        self.hold_busy = set()
        self.hold_prev_blocked = False
        self.last_hold_check = None
        # Pre-built replicas on each worker, as the workers report them.
        self.replicas = {}  # wid -> set of names
        self.prebuild_inflight = {}  # wid -> (name, wall)
        self.replica_needed = {}  # (wid, name) -> last wall time it was a likely owner
        self.yaw = {}
        self.observers = []
        self.links = 0  # open TCP connections (workers and observers)
        self.fence_tasks = set()
        # Balanced placement.
        self.placement = args.placement
        self.balancer = Balancer(
            BalancerConfig.from_dict(cfg.get("balancer")),
            {h: HostPolicy.from_dict(p) for h, p in {**DEFAULT_HOSTS, **(cfg.get("hosts") or {})}.items()},
            HostPolicy.from_dict(cfg.get("default_host")),
            region_owner=cfg.get("cell_worker") or {})
        self.costs: dict[str, float] = {**DEFAULT_COSTS_MS, **(cfg.get("kind_costs_ms") or {})}
        self.entity_costs: dict[str, float] = dict(cfg.get("entity_costs_ms") or {})
        self.max_steps: dict[str, int] = {**DEFAULT_MAX_STEP_MS, **(cfg.get("max_step_ms") or {})}
        self.pins: dict[str, str] = dict(cfg.get("pins") or {})
        self.unit_targets: dict[str, tuple[str, float, str]] = {}  # entity -> (worker, since, reason)
        self.last_plan: Plan | None = None
        self.last_plan_at = 0.0
        self.last_bound: str | None = None
        self.moves_total = 0
        self.handoffs_total = 0
        self.recoveries_total = 0
        # Restart safety.
        self.restore: set[str] = set()  # bodies to import from checkpoints on their owner
        self.pending_adopt: dict[str, tuple[str, float]] = {}  # entity -> (worker, since)
        # Second copies being removed (a "drop" release sent, no answer yet):
        # entity -> {worker id: the link it was sent on}.
        self.dropping: dict[str, dict[str, Worker]] = {}
        # Duplicates seen in reports: (worker, entity) -> since, last logged.
        self.dup_since: dict[tuple[str, str], float] = {}
        self.dup_logged: dict[tuple[str, str], float] = {}
        self.unhosted_logged: set[str] = set()
        self.group_logged: dict[str, float] = {}
        self.loop_tick = time.monotonic()
        self.last_saved = 0.0
        self.last_fsync = -math.inf
        self.last_state_body = b""  # last state written, without its save time
        self.save_task: asyncio.Future[None] | None = None
        self.world_t_ms: float | None = None
        self.world_pace: float | None = None
        self.world_floor_ms: float | None = None  # highest window base seen: the world clock
        self.saved_clocks: dict[str, dict[str, Any]] = {}  # worker -> clock of its Webots, from the state file
        self.stopping = False  # planned exit: no new handoffs, plans or adoptions
        # The world this coordinator runs (config "world", from
        # make_trial_config.py); a state file saved for another is not restored.
        world = cfg.get("world") if isinstance(cfg.get("world"), dict) else {}
        self.world: dict[str, Any] = {"id": world.get("id"), "file": world.get("file"),
                                      "protos": list(world.get("protos") or []),
                                      "importable": list(world.get("importable") or [])}
        # Failed imports and lost nodes.
        # (worker, body) -> (checkpoint time, wall time) of a prebuild Webots refused
        self.prebuild_failed: dict[tuple[str, str], tuple[float | None, float]] = {}
        self.missing_since: dict[tuple[str, str], float] = {}  # (owner, body) -> first report without it
        # (worker, body, "checkpoint" or "default") -> a recent refusal there
        # (see "Failed imports" above)
        self.refused: dict[tuple[str, str, str], Refusal] = {}
        self.refusal_skips: set[tuple[str, str]] = set()  # (worker, body) handoffs skipped, logged
        # (body, "checkpoint" or "default") -> (checkpoint time, None for the
        # default; {worker: its Webots pid}): the workers that refused during
        # the current recovery. Unlike refused it does not expire with time,
        # so a retry ladder always ends, however short --refusal-memory-s is.
        self.ladder: dict[tuple[str, str], tuple[float | None, dict[str, int | None]]] = {}
        self.deferred: dict[str, Deferral] = {}  # body -> a recovery that waits (retry_deferred)
        # body -> the handoff's source, for the whole recovery that a refused
        # handoff import started (retry_checkpoint's last resort)
        self.recovery_src: dict[str, str] = {}
        # (worker, body) -> when a recovery last fell back to that protocol 1
        # worker (retry_checkpoint): at most once per --refusal-memory-s
        self.p1_tried: dict[tuple[str, str], float] = {}
        self.unplaced_state: tuple[tuple[str, ...], tuple[str, ...]] = ((), ())  # last balance_unplaced
        self.bad_checkpoint: set[str] = set()  # bodies whose last checkpoint offered was not finite
        # Wall pacing.
        self.pacer = WallPacer(args.max_lag_ms if args.pace_debt_ms is None else args.pace_debt_ms)
        self.pace_on = False
        self.last_base: float | None = None  # window base of the last gates pushed
        if args.state_file:
            self.load_state(args.state_file)

    # ----- logging
    def event(self, **kw):
        kw["wall_s"] = round(time.monotonic() - self.t0, 3)
        kw["t"] = round(time.time(), 3)
        line = json.dumps(kw, separators=(",", ":"))
        print(line, flush=True)
        if self.events:
            self.events.write(line + "\n")
            self.events.flush()

    # ----- geometry
    def cell(self, p):
        for c in self.cfg["cells"]:
            if c["x"][0] <= p[0] < c["x"][1] and c["y"][0] <= p[1] < c["y"][1]:
                return c["name"]
        return self.cfg.get("default_cell", "centre")

    def inside_margin(self, p, name, margin=0.25):
        for c in self.cfg["cells"]:
            if c["name"] == name:
                return (c["x"][0] + margin <= p[0] < c["x"][1] - margin
                        and c["y"][0] + margin <= p[1] < c["y"][1] - margin)
        return True

    def live(self):
        return [w for w in self.workers.values() if w.alive]

    def ready_ids(self) -> list[str]:
        """Workers whose Webots has loaded its world: alive and reporting.

        A worker reports (a state message) only from its supervisor, which
        Webots starts once the world has loaded. Observers get the list with
        the owners: the merger opens a worker's W3D stream only once it is
        named here, because a W3D client that connects while Webots is still
        loading the world crashes webots-bin (R2027a, soak start 13 Dec).
        """
        return sorted(w.wid for w in self.live() if w.reported)

    def owners_line(self) -> bytes:
        return (json.dumps({"type": "owners", "owners": self.owner, "ready": self.ready_ids()},
                           separators=(",", ":")) + "\n").encode()

    # ----- placement
    def entity_cost(self, name: str) -> float:
        if name in self.entity_costs:
            return float(self.entity_costs[name])
        return float(self.costs.get(kind_of(name)[0], self.costs.get("prop", 0.05)))

    def entity_max_step(self, name: str) -> int:
        return int(self.max_steps.get(kind_of(name)[0], 8))

    def groups(self) -> list[list[str]]:
        """Interaction groups (islands) of the entities with a known position."""
        names = [n for n in self.owner if n in self.pos]
        parent = {n: n for n in names}

        def find(x: str) -> str:
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        for i, a in enumerate(names):
            pa = self.pos[a]
            for b in names[i + 1:]:
                pb = self.pos[b]
                r = pair_radius(a, b)
                if self.owner.get(a) == self.owner.get(b):
                    r *= 1.33  # hysteresis: co-located groups split later
                if math.hypot(pa[0] - pb[0], pa[1] - pb[1]) < r:
                    parent[find(a)] = find(b)
        groups: dict[str, list[str]] = {}
        for n in names:
            groups.setdefault(find(n), []).append(n)
        return [sorted(g) for g in groups.values()]

    def predicted_ms(self, wid: str) -> float:
        plan = self.last_plan
        if plan is not None and wid in plan.predicted_ms:
            return plan.predicted_ms[wid]
        return self.cost_on(wid)

    def unit_owner(self, members: list[str], live_ids: set[str]) -> str | None:
        """The worker holding most of an island's cost (ties: the less loaded)."""
        held: dict[str, float] = {}
        for m in members:
            o = self.owner.get(m)
            if o in live_ids:
                held[o] = held.get(o, 0.0) + self.entity_cost(m)
        if not held:
            return self.owner.get(members[0])
        return max(sorted(held), key=lambda w: (held[w], -self.predicted_ms(w)))

    def build_units(self) -> list[Unit]:
        live_ids = {w.wid for w in self.live()}
        units = []
        for members in self.groups():
            anchor = max(members, key=lambda m: (self.entity_cost(m), m))
            pinned = next((self.pins[m] for m in members if m in self.pins), None)
            movable = not any(m in self.migrating or m in self.pending_adopt for m in members)
            # Workers that refused a member, less that member's own holder
            # (it imported it). A worker that refused one member while it
            # holds another is avoided: the island cannot join it there.
            avoid: set[str] = set()
            for m in members:
                avoid |= self.refusers(m) - {self.owner.get(m)}
            units.append(Unit(unit_key(members), tuple(members),
                              round(sum(self.entity_cost(m) for m in members), 4),
                              self.cell(self.pos[anchor]), self.unit_owner(members, live_ids),
                              min(self.entity_max_step(m) for m in members), movable, pinned,
                              tuple(sorted(avoid)), anchor))
        return units

    def worker_states(self) -> dict[str, WorkerState]:
        # A worker is offered islands once it has reported (it has loaded its
        # world and applied its start-up ownership).
        return {w.wid: WorkerState(w.wid, w.host, w.arch, w.cores, w.mem_mb, w.step_rate,
                                   w.basic_ms, w.world_host, w.alive and w.reported and not w.drained,
                                   extra_ms=self.replica_ms(w.wid), realtime=w.mode != "fast")
                for w in self.workers.values()}

    def replica_ms(self, wid: str) -> float:
        """Reference cost of the replicas a worker holds. A parked replica
        still runs physics in the worker's garage; in the 14 December soak
        each parked fly cost about as much as a live one, and leaving them
        out drove sm01's slower readings into its correction.

        A replica pre-built for a move planned onto this worker, or for a
        handoff on its way here, is left out: it becomes the live body, so
        the planner counts it once, as the island's cost."""
        held = self.replicas.get(wid) or set()
        incoming = {n for n, m in self.migrating.items() if m["dst"] == wid}
        incoming |= {n for n, t in self.unit_targets.items() if t[0] == wid}
        return round(self.args.replica_cost * sum(self.entity_cost(n) for n in held
                                                  if self.owner.get(n) != wid and n not in incoming), 4)

    def desired_owners(self):
        if self.placement == "balanced":
            return self.desired_owners_balanced()
        return self.desired_owners_static()

    def desired_owners_balanced(self) -> dict[str, str]:
        """Every member of an island goes to the island's worker: the one
        the last balancer plan chose for it, else the one holding most of it."""
        live_ids = {w.wid for w in self.live()}
        desired: dict[str, str] = {}
        for members in self.groups():
            target = self.unit_owner(members, live_ids)
            planned = {self.unit_targets[m][0] for m in members if m in self.unit_targets}
            if len(planned) == 1 and all(m in self.unit_targets for m in members):
                t = next(iter(planned))
                if t in live_ids:
                    target = t
            if target is None:
                continue
            for m in members:
                desired[m] = target
            if len(members) > 1 and len({self.owner.get(m) for m in members}) > 1:
                self.log_group(members, target)
        return {m: w for m, w in desired.items() if w in live_ids}

    def log_group(self, members: list[str], target: str) -> None:
        """A group split over workers, logged once per target (and again
        after 5 s), not on every loop round."""
        key = unit_key(members) + ">" + target
        now = time.monotonic()
        if now - self.group_logged.get(key, -math.inf) >= 5.0:
            self.group_logged[key] = now
            self.event(ev="group", members=sorted(members), target=target)

    def desired_owners_static(self):
        cell_map = self.cfg["cell_worker"]
        live_ids = {w.wid for w in self.live()}
        desired = {}
        for members in self.groups():
            robots = [m for m in members if not m.startswith("NM_PLAY_")]
            if len(members) > 1:
                count = {}
                for m in members:
                    count[self.owner[m]] = count.get(self.owner[m], 0) + (2 if m in robots else 1)
                target = max(sorted(count), key=lambda w: (count[w], -self.load(w)))
                # A group follows its robots across a region boundary: when
                # every robot in it stands inside (past the margin) cells of
                # one live worker, the whole group moves there. Otherwise a
                # NAO with props near it would never leave its first worker.
                if robots:
                    owners = {cell_map.get(self.cell(self.pos[r])) for r in robots}
                    if (len(owners) == 1 and owners <= live_ids
                            and all(self.inside_margin(self.pos[r], self.cell(self.pos[r]))
                                    for r in robots)):
                        target = owners.pop()
                for m in members:
                    desired[m] = target
                if len({self.owner[m] for m in members}) > 1:
                    self.log_group(members, target)
            else:
                m = members[0]
                c = self.cell(self.pos[m])
                target = cell_map.get(c, self.owner[m])
                if target != self.owner[m] and not self.inside_margin(self.pos[m], c):
                    target = self.owner[m]
                desired[m] = target
        return {m: w for m, w in desired.items() if w in live_ids}

    def load(self, wid):
        return sum(1 for o in self.owner.values() if o == wid)

    def cost_on(self, wid: str) -> float:
        return round(sum(self.entity_cost(n) for n, o in self.owner.items() if o == wid), 3)

    # ----- balancing
    def balance_round(self, now: float) -> None:
        """Plan once; planned moves become targets the handoff loop carries out."""
        for name, (wid, since, _reason) in list(self.unit_targets.items()):
            w = self.workers.get(wid)
            if (self.owner.get(name) == wid or w is None or not w.alive
                    or now - since > self.args.target_ttl_s):
                self.unit_targets.pop(name, None)
        units = self.build_units()
        states = self.worker_states()
        plan = self.balancer.plan(states, units, now)
        self.last_plan, self.last_plan_at = plan, now
        for mv in plan.moves:
            src = self.workers.get(mv.src) if mv.src else None
            if src is not None and not src.alive:
                continue  # a dead worker's bodies are recovered once it is fenced
            if all(self.unit_targets.get(m, (None,))[0] == mv.dst for m in mv.members):
                continue
            for m in mv.members:
                self.unit_targets[m] = (mv.dst, now, mv.reason)
            self.balancer.record_move(mv.members, now)
            self.moves_total += 1
            self.event(ev="balance_move", unit=mv.unit, members=list(mv.members), src=mv.src,
                       dst=mv.dst, reason=mv.reason, gain_ms=mv.gain_ms,
                       predicted_ms=plan.predicted_ms, max_load=plan.max_load)
        if plan.room_for is not None:
            # Once per island per bound_cooldown_s: the island's own move
            # follows in a later round, once these handoffs are done.
            self.event(ev="balance_room", unit=plan.room_for[0], worker=plan.room_for[1],
                       bound_on=plan.bottleneck, gain_ms=plan.room_gain_ms,
                       moved=[mv.unit for mv in plan.moves if mv.reason == "make_room"])
        if plan.bound_by != self.last_bound:
            self.last_bound = plan.bound_by
            if plan.bound_by:
                self.event(ev="balance_bound", unit=plan.bound_by, worker=plan.bottleneck,
                           predicted_ms=plan.predicted_ms.get(plan.bottleneck or "", 0.0))
        state = (tuple(plan.unplaced), tuple(plan.cap_violations))
        if state != self.unplaced_state:
            # Logged when it changes (once more, empty, when it clears), not
            # every round.
            self.unplaced_state = state
            self.event(ev="balance_unplaced", unplaced=plan.unplaced, cap_violations=plan.cap_violations)

    def recovery_targets(self, names: list[str]) -> dict[str, str]:
        """Live workers for bodies whose worker is gone, by the balancer: the
        island's placement where it qualifies (a worker the balancer may
        use, whose step suits the island and that has not refused one of
        its bodies, speaking protocol 2), else place_target. A body with no
        such worker is left out."""
        states = self.worker_states()
        units = self.build_units()
        plan = self.balancer.placement(states, units)
        out: dict[str, str] = {}
        by_member = {m: u for u in units for m in u.members}
        for name in names:
            refused = self.refusers(name)
            u = by_member.get(name)
            target = plan.assignment.get(u.key) if u is not None else None
            # An island the planner could not place keeps its owner in the
            # plan, even one it must avoid.
            if target is not None and (u is None or target in refused or self.workers[target].proto < PROTOCOL
                                       or not self.balancer.eligible(states[target])
                                       or not self.balancer.step_ok(u, states[target])):
                target = None
            if target is None:
                w = self.place_target(name, refused)
                target = w.wid if w is not None else None
            if target is not None:
                out[name] = target
        return out

    def cancel_moves_to(self, wid: str, name: str, why: str) -> None:
        """Drop planned moves of a body's island to a worker that refused
        the body; the next plan avoids that worker."""
        members = next((g for g in self.groups() if name in g), [name])
        dropped = [mb for mb in members if self.unit_targets.get(mb, (None,))[0] == wid]
        for mb in dropped:
            self.unit_targets.pop(mb, None)
        if dropped:
            self.event(ev="move_cancelled", members=dropped, dst=wid, why=why)

    def migration_ready(self, name: str, target: str, now: float) -> bool:
        """A planned move waits (up to --prebuild-wait-s) for its replica, so
        the handoff is a state swap; contact merges never wait."""
        if self.placement != "balanced" or self.args.handoff != "swap" or self.import_only(name):
            return True
        planned = self.unit_targets.get(name)
        if planned is None or planned[0] != target:
            return True
        if name in self.replicas.get(target, set()):
            return True
        return now - planned[1] >= self.args.prebuild_wait_s

    def observe_load(self, w: Worker, now: float) -> None:
        """Feed a worker's measured step time to the balancer's speed
        correction once its bodies have been unchanged for a while. A worker
        that holds nothing measures nothing; its correction relaxes toward 1
        instead, so a host once measured slow is tried again."""
        if not w.comp:
            if w.last_observe and now - w.last_observe >= 2.0:
                self.balancer.relax(w.wid, now - w.last_observe)
            if not w.last_observe or now - w.last_observe >= 2.0:
                w.last_observe = now
            return
        if (w.step_ms is None or w.busy or w.catching_up or now - w.comp_since < self.args.observe_settle_s
                or now - w.last_observe < 2.0):
            return
        if any(m["src"] == w.wid or m["dst"] == w.wid for m in self.migrating.values()):
            return
        w.last_observe = now
        cost = sum(self.entity_cost(n) for n in w.comp)
        per_step = w.step_ms * w.basic_ms / max(w.agent_ms, w.basic_ms)
        state = self.worker_states()[w.wid]
        self.balancer.observe(state, cost, per_step)

    # ----- pre-built replicas
    def likely_owners(self, name):
        """Workers other than the owner that may own this body soon."""
        p = self.pos.get(name)
        own = self.owner.get(name)
        if p is None or own is None:
            return set()
        out = set()
        if self.placement == "balanced":
            # Cells hand nothing over here: replicas go where the balancer
            # plans to move the body, and to workers whose bodies it is about
            # to meet.
            target = self.unit_targets.get(name)
            if target is not None and target[0] != own:
                out.add(target[0])
            for other, q in self.pos.items():
                o = self.owner.get(other)
                if other == name or o is None or o == own:
                    continue
                if math.hypot(p[0] - q[0], p[1] - q[1]) < pair_radius(name, other) * 1.6:
                    out.add(o)
            return out & {w.wid for w in self.live()}
        band = self.args.prebuild_band_m
        v = self.vel.get(name) or [0.0, 0.0, 0.0]
        moving = math.hypot(v[0], v[1]) > 0.02
        for c in self.cfg["cells"]:
            w = self.cfg["cell_worker"].get(c["name"])
            if w is None or w == own or not moving:
                continue
            # Nearest point of the cell; count it only when heading towards it.
            nx = min(max(p[0], c["x"][0]), c["x"][1])
            ny = min(max(p[1], c["y"][0]), c["y"][1])
            dx, dy = nx - p[0], ny - p[1]
            if math.hypot(dx, dy) <= band and dx * v[0] + dy * v[1] > 0.0:
                out.add(w)
        v = self.vel.get(name)
        if v is not None:
            q = [p[0] + v[0] * self.args.prebuild_horizon_s, p[1] + v[1] * self.args.prebuild_horizon_s]
            w = self.cfg["cell_worker"].get(self.cell(q))
            if w is not None and w != own:
                out.add(w)
        for other, q in self.pos.items():
            o = self.owner.get(other)
            if other == name or o is None or o == own:
                continue
            if math.hypot(p[0] - q[0], p[1] - q[1]) < pair_radius(name, other) * 1.6:
                out.add(o)
        live_ids = {w.wid for w in self.live()}
        return out & live_ids

    def schedule_prebuilds(self, now):
        if self.args.handoff != "swap":
            return
        for wid, (name, since) in list(self.prebuild_inflight.items()):
            if now - since > 60.0:
                self.prebuild_inflight.pop(wid)
        wanted = []
        for name in list(self.owner):
            if name in self.migrating or self.import_only(name):
                continue
            for wid in self.likely_owners(name):
                self.replica_needed[(wid, name)] = now
                if name not in self.replicas.get(wid, set()):
                    wanted.append((wid, name))
        for wid, name in wanted:
            w = self.workers.get(wid)
            cp = self.checkpoints.get(name)
            if w is None or not w.alive or cp is None or wid in self.prebuild_inflight:
                continue
            if wid in self.refusers(name, now=now):
                continue  # refused there recently (remember_refusal)
            failed = self.prebuild_failed.get((wid, name))
            if failed is not None and (failed[0] == cp[0] or now - failed[1] < PREBUILD_RETRY_S):
                # That checkpoint failed to import there: retry only a newer
                # one, and not before PREBUILD_RETRY_S (a prebuild blocks its
                # worker for up to ~2 s, and checkpoints come every second).
                continue
            # A prebuild blocks its worker for up to ~2 s. Never start one
            # while every other worker is busy or migrating, or the whole
            # world stops; one prebuild at a time keeps a worker free.
            others = [o for o in self.live() if o.wid != wid]
            if self.prebuild_inflight or not others or all(o.busy for o in others) or self.migrating:
                continue
            self.prebuild_inflight[wid] = (name, now)
            w.send({"type": "prebuild", "name": name, "wbt": cp[1]})
            self.event(ev="prebuild_start", name=name, worker=wid, checkpoint_t_ms=cp[0])
        # Replicas nobody is likely to need any more are dropped.
        for wid, names in self.replicas.items():
            ttl = self.replica_ttl(wid)
            for name in names:
                last = self.replica_needed.get((wid, name), now)
                self.replica_needed.setdefault((wid, name), now)
                if (ttl > 0 and now - last > ttl
                        and self.owner.get(name) != wid):
                    w = self.workers.get(wid)
                    if w is not None and w.alive:
                        w.send({"type": "drop_replica", "name": name})
                        self.replica_needed[(wid, name)] = now
                        self.event(ev="drop_replica", name=name, worker=wid)

    def replica_ttl(self, wid: str) -> float:
        """Seconds an unneeded replica is kept; 0 keeps it for good.

        Auto (a negative --replica-ttl-s): 120 s on a worker whose Webots
        removes runtime-imported nodes safely (it registered ghost_removal),
        else 0, because removing a replica hung R2025a (hb5).
        """
        if self.args.replica_ttl_s >= 0:
            return self.args.replica_ttl_s
        w = self.workers.get(wid)
        return 120.0 if w is not None and w.ghost_removal else 0.0

    def broadcast_world(self):
        msg = {"type": "world", "owners": self.owner, "migrating": sorted(self.migrating),
               "pos": {n: [round(c, 4) for c in p] for n, p in self.pos.items()},
               "yaw": {n: round(y, 4) for n, y in self.yaw.items()}}
        for w in self.live():
            w.send(msg)
        line = self.owners_line()
        for ob in list(self.observers):
            try:
                closing = getattr(ob, "is_closing", None)
                if closing is not None and closing():
                    raise ConnectionError("observer closed")
                ob.write(line)
            except Exception:
                self.observers.remove(ob)

    # ----- clock
    def window_base(self):
        """Lowest clock among workers inside the window.

        A worker inside a blocking scene change is left out, so the rest of
        the world keeps stepping. Afterwards it runs free until it is back
        within one window; past --max-lag-ms it rejoins and the world waits.
        """
        live = self.live()
        if not live:
            return None
        exempt = self.args.handoff != "hold"

        def base_of():
            parts = [w for w in live if not w.aligning and not (exempt and (w.busy or w.catching_up))]
            return min(w.t_ms for w in (parts or live))

        base = base_of()
        changed = False
        for w in live:
            if w.catching_up and not w.busy:
                lag = base - w.t_ms
                if lag <= self.args.window_ms:
                    w.catching_up = False
                    changed = True
                    self.event(ev="caught_up", worker=w.wid, t_ms=w.t_ms)
                elif lag > self.args.max_lag_ms:
                    w.catching_up = False
                    changed = True
                    self.event(ev="lag_cap", worker=w.wid, lag_ms=round(lag, 1))
        return base_of() if changed else base

    def window_gate(self):
        base = self.window_base()
        return None if base is None else base + self.args.window_ms

    def pacing_wanted(self) -> bool:
        """--pace wall, or a live worker in fast mode: a fast worker is never
        left without the wall cap, and a world of real-time workers (or of
        paused or unknown ones) is never paced."""
        return self.args.pace == "wall" or any(w.mode == "fast" for w in self.live())

    def wall_line(self, base: float, now: float | None = None) -> float | None:
        """The world's real-time line for this window base, None when the
        world is not paced (see "Wall pacing")."""
        now = time.monotonic() if now is None else now
        if not self.pacing_wanted():
            if self.pace_on:
                self.pace_on = False
                self.end_slide(now, base)
                self.pacer.reset()
                self.event(ev="pace_off", modes={w.wid: w.mode for w in self.live()})
            return None
        line, change = self.pacer.advance(base, now)
        if change == "anchor":
            self.pace_on = True
            self.event(ev="pace_anchor", base_ms=round(base, 1), max_debt_ms=self.pacer.max_debt_ms,
                       modes={w.wid: w.mode for w in self.live()})
        elif change == "slide_start":
            # The world fell more than --pace-debt-ms behind real time (a
            # stall, or a world below real time): the line waits for it.
            # Logged once per episode, when it starts and when it ends, with
            # the sim time given up.
            self.event(ev="pace_slide", stage="start", base_ms=round(base, 1))
        elif change == "slide_end":
            self.end_slide(now, base)
        return line

    def end_slide(self, now: float, base: float) -> None:
        if self.pacer.episode is not None:
            slid, dur = self.pacer.end_episode(now)
            self.event(ev="pace_slide", stage="end", slid_ms=round(slid, 1), s=round(dur, 2),
                       base_ms=round(base, 1))

    def push_gates(self, now: float | None = None, tick: bool = False):
        """Send each live worker its gate when it changed: the window gate,
        capped by the wall line when the world is paced. The cap moves with
        the wall clock, so it is refreshed on the control loop's tick (every
        20 ms) only; a push on a worker's message keeps the cap last sent.
        Otherwise every message would resend a gate to every worker, and the
        gate traffic would grow with the square of the worker count."""
        g = self.window_gate()
        if g is None:
            if self.pace_on:
                self.pace_on = False
                self.end_slide(time.monotonic() if now is None else now, self.last_base or 0.0)
                self.pacer.reset()  # no live worker: re-anchored when the world comes back
                self.event(ev="pace_off", modes={})
            return
        base = g - self.args.window_ms
        self.last_base = base
        if self.world_floor_ms is None or base > self.world_floor_ms:
            self.world_floor_ms = base
        line = self.wall_line(base, now)
        for w in self.live():
            gate = g if w.hold_ms is None else min(g, w.hold_ms)
            if w.aligning:
                # Still starting: one step, whose report re-offsets its clock
                # (end_alignment), so it never steps against a stale gate.
                gate = min(gate, w.t_ms + w.agent_ms)
            w.window_gate = gate
            cap = None
            if line is not None:
                # A step from t to t + agent_ms starts only while t < cap, so
                # it ends at or before the line: never ahead of real time.
                cap = line - w.agent_ms
                if not tick and w.cap_sent is not None:
                    cap = min(cap, w.cap_sent)  # refreshed on the tick
                gate = min(gate, cap)
            if gate != w.gate_sent or cap != w.cap_sent:
                w.gate_sent, w.cap_sent = gate, cap
                # In the worker's own clock.
                msg: dict[str, Any] = {"type": "gate", "t_ms": gate - w.offset_ms}
                if cap is not None:
                    msg["cap_ms"] = round(cap - w.offset_ms, 3)
                w.send(msg)

    @staticmethod
    def clock_of(w: Worker) -> dict[str, Any]:
        return {"webots_pid": w.webots_pid, "host": w.host, "offset_ms": round(w.offset_ms, 3),
                "local_t_ms": round(w.t_ms - w.offset_ms, 3), "aligning": w.aligning}

    def set_clock(self, w: Worker, old: Worker | None, local_ms: float) -> str:
        """Set a new link's clock offset (see "World clock" above); returns
        how: kept (same Webots), aligned (joined far behind) or zero."""
        known = self.clock_of(old) if old is not None else self.saved_clocks.get(w.wid)
        if (known and w.webots_pid and known.get("webots_pid") == w.webots_pid
                and known.get("host") == w.host
                and local_ms + self.args.window_ms >= float(known.get("local_t_ms") or 0.0)):
            w.offset_ms = float(known.get("offset_ms") or 0.0)
            # Still starting when its link dropped: it re-aligns at its first report.
            w.aligning = bool(known.get("aligning"))
            how = "kept"
        else:
            lag = 0.0 if self.world_floor_ms is None else self.world_floor_ms - local_ms
            how = "zero"
            if lag > self.args.align_ms:
                w.offset_ms, w.aligning, how = lag, True, "aligned"
                self.event(ev="clock_align", worker=w.wid, stage="hello", lag_ms=round(lag, 1),
                           offset_ms=round(w.offset_ms, 1))
        w.t_ms = local_ms + w.offset_ms
        return how

    def end_alignment(self, w: Worker) -> None:
        """An aligning worker's first report: offset it again by what it fell
        behind while it started, then let it into the window."""
        w.aligning = False
        lag = 0.0 if self.world_floor_ms is None else self.world_floor_ms - w.t_ms
        if lag > self.args.window_ms:
            w.offset_ms += lag
            w.t_ms += lag
            w.gate_sent = None  # the same world gate is another time in its clock now
            self.event(ev="clock_align", worker=w.wid, stage="first report", lag_ms=round(lag, 1),
                       offset_ms=round(w.offset_ms, 1))

    def track_world_hold(self):
        """Accumulate intervals in which every live worker is blocked."""
        now = time.monotonic()
        dt = 0.0 if self.last_hold_check is None else (now - self.last_hold_check) * 1000.0
        self.last_hold_check = now
        live = self.live()
        # The interval since the last check counts if the world was blocked
        # at the last check: a hold usually ends with the very message (busy
        # off, a state past the gate) that is being handled now.
        if self.hold_prev_blocked:
            self.hold_cur_ms += dt
            for m in self.migrating.values():
                m["world_hold_ms"] = m.get("world_hold_ms", 0.0) + dt
        # The window gate, not the wall cap: a paced world whose workers all
        # wait for the wall clock runs at real time; it is not held.
        blocked = bool(live) and all(
            w.busy or (w.window_gate is not None and w.t_ms >= w.window_gate) for w in live)
        self.hold_prev_blocked = blocked
        if blocked:
            self.hold_busy |= {w.wid for w in live if w.busy}
        elif self.hold_cur_ms > 0.0:
            ms = self.hold_cur_ms
            self.hold_total_ms += ms
            self.hold_max_ms = max(self.hold_max_ms, ms)
            self.hold_count += 1
            if ms > self.args.window_ms:
                self.event(ev="world_hold", ms=round(ms, 1), busy=sorted(self.hold_busy),
                           migrating=sorted(self.migrating))
            self.hold_cur_ms = 0.0
            self.hold_busy = set()

    # ----- migrations
    def start_migration(self, name, src, dst, reason):
        ws, wd = self.workers.get(src), self.workers.get(dst)
        if not ws or not wd or not ws.alive or not wd.alive:
            return
        if self.args.handoff == "hold":
            # Original protocol: hold both workers at a common time T.
            lcm = ws.basic_ms * wd.basic_ms // math.gcd(ws.basic_ms, wd.basic_ms)
            step = max(lcm, 32)
            T = math.ceil((max(ws.t_ms, wd.t_ms) + step) / step) * step
            ws.hold_ms = T
            wd.hold_ms = T
            phase = "hold"
        else:
            # Asynchronous: the source exports at its own time and keeps
            # stepping; the destination imports at its own time, which is
            # within one window of the source's. With a replica already
            # built on the destination, the handoff is a state swap.
            T, phase = None, "export"
        self.migrating[name] = {"src": src, "dst": dst, "T": T, "phase": phase,
                                "wall0": time.monotonic(), "reason": reason,
                                "pos0": self.pos.get(name), "world_hold_ms": 0.0}
        self.event(ev="migrate_start", name=name, src=src, dst=dst, T_ms=T, reason=reason,
                   mode=self.args.handoff)
        if phase == "export":
            swap = (self.args.handoff == "swap" and name in self.replicas.get(dst, set())
                    and not self.import_only(name))
            self.migrating[name]["swap"] = swap
            ws.send({"type": "release", "name": name, "tag": "async", "mode": "swap" if swap else "export"})
        self.push_gates()

    def progress_migrations(self):
        now = time.monotonic()
        for name, m in list(self.migrating.items()):
            ws, wd = self.workers.get(m["src"]), self.workers.get(m["dst"])
            if m["phase"] == "hold" and ws and wd and ws.t_ms >= m["T"] and wd.t_ms >= m["T"]:
                m["phase"] = "export"
                ws.send({"type": "release", "name": name, "tag": m["T"]})
            # Once exported (import or swap phase) the body is on its way to
            # the destination, and the source no longer matters.
            given_up = m["phase"] in ("import", "swap")
            if not (wd and wd.alive):
                self.abort_migration(name, "destination dead")
            elif not given_up and not (ws and ws.alive):
                self.abort_migration(name, "source dead")
            elif not given_up and now - m["wall0"] > self.args.migrate_timeout_s:
                # A release nobody answers must not block every later handoff.
                self.abort_migration(name, "timeout")

    def start_next_handoff(self, now: float) -> str | None:
        """Start one handoff towards the desired owners (one at a time)."""
        for name, target in self.desired_owners().items():
            if (target == self.owner.get(name) or name in self.migrating
                    or name in self.pending_adopt or not self.migration_ready(name, target, now)):
                continue
            if target in self.refusers(name):
                # It refused this body recently: the handoff would stop the
                # body's controller, export it and have it refused again.
                if (target, name) not in self.refusal_skips:
                    self.refusal_skips.add((target, name))
                    self.event(ev="handoff_skipped", name=name, dst=target, why="refused there")
                continue
            src = self.workers.get(self.owner.get(name, ""))
            if src is None or not src.alive:
                # Unhosted, or its worker is dead: adopt_unhosted or the
                # fenced recovery re-creates it. Picking it here would start
                # nothing and block every other handoff.
                continue
            if not src.reported or name in src.restore_names:
                # A fresh Webots that has not reported yet still holds its
                # world file's copy of the body, and is about to import the
                # real one from its checkpoint (restore). Releasing it would
                # hand the destination the world file's stale copy while the
                # restore makes a second one: in the 14 December soak a fly
                # ran twice for 44 min (w5/w6) and 1.8 h (w3/w4) that way.
                continue
            reason = "group/cell"
            if self.placement == "balanced":
                planned = self.unit_targets.get(name)
                reason = planned[2] if planned and planned[0] == target else "group"
            self.start_migration(name, self.owner[name], target, reason)
            return name
        return None

    def abort_migration(self, name: str, why: str, owner: str | None = None) -> None:
        """End a handoff without completing it. Before the source has given
        the body up (hold, export) it stays the source's. After (import,
        swap) it is the destination's: a destination that died with it is
        recovered from the checkpoint once fenced, like its other bodies."""
        m = self.migrating.pop(name, None)
        if m is None:
            return
        for wid in (m["src"], m["dst"]):
            w = self.workers.get(wid)
            if w is not None:
                w.hold_ms = None
        if owner is not None:
            self.owner[name] = owner
        elif m["phase"] in ("import", "swap"):
            self.owner[name] = m["dst"]
        self.unit_targets.pop(name, None)
        self.event(ev="migrate_abort", name=name, src=m["src"], dst=m["dst"], phase=m["phase"],
                   why=why, owner=self.owner.get(name),
                   wall_ms=round((time.monotonic() - m["wall0"]) * 1000, 1))
        self.push_gates()

    def store_checkpoint(self, name: str, t_ms: float, wbt: str, w: Worker | None, why: str) -> bool:
        """Keep a body's export as its checkpoint, unless it is not finite (a
        body whose physics blew up exports NaN fields): then the last good
        checkpoint stays, and ``checkpoint_nonfinite`` is logged once until a
        good one comes. True if stored."""
        if math.isfinite(t_ms) and finite_text(wbt):
            self.checkpoints[name] = (t_ms, wbt)
            self.bad_checkpoint.discard(name)
            return True
        if name not in self.bad_checkpoint:
            self.bad_checkpoint.add(name)
            kept = self.checkpoints.get(name)
            self.event(ev="checkpoint_nonfinite", name=name, worker=w.wid if w is not None else None,
                       why=why, kept_t_ms=kept[0] if kept is not None else None)
        return False

    def restore_on(self, name: str, w: Worker, tag: str) -> None:
        """Put a body back on a live worker that has just lost it: from its
        checkpoint, else from the world file's own copy (protocol 2), else
        it is unhosted."""
        if name in self.checkpoints:
            self.adopt_from_checkpoint(name, w.wid, tag)
        elif w.alive and w.proto >= PROTOCOL and not self.stopping:
            if w.wid in self.refusers(name, "default"):
                self.place_default(name, tag, worker=w.wid)  # it refused the default there
            else:
                self.default_restore(name, w, why=tag)
        else:
            self.owner[name] = UNHOSTED
            self.unhosted_logged.discard(name)
            self.event(ev="unhosted", name=name, owner=UNHOSTED, why=f"{tag}: no checkpoint")

    def default_restore(self, name: str, w: Worker, why: str) -> None:
        """Place a body again from the copy in a worker's own world file."""
        self.owner[name] = w.wid
        self.unit_targets.pop(name, None)
        self.pending_adopt[name] = (w.wid, time.monotonic())
        w.send({"type": "adopt", "name": name, "source": "default", "tag": "default_restore"})
        self.recoveries_total += 1
        self.event(ev="default_restore", name=name, dst=w.wid, why=why)

    def remember_refusal(self, w: Worker, name: str, source: str, wbt: str | None = None) -> None:
        """Remember for --refusal-memory-s that a worker refused to import a
        body (source "checkpoint": its checkpoint, a prebuild or a handoff
        export; "default": the world file's copy). Until then the planner
        never places the body there, no handoff or prebuild goes there, and
        retries pass it by. A restarted Webots there, or a checkpoint of
        another node type, ends it sooner."""
        if wbt is None and source == "checkpoint":
            cp = self.checkpoints.get(name)
            wbt = cp[1] if cp is not None else None
        self.refused[(w.wid, name, source)] = Refusal(node_type(wbt) if source == "checkpoint" else None,
                                                      w.webots_pid, time.monotonic())
        self.refusal_skips.discard((w.wid, name))

    def refusers(self, name: str, source: str = "checkpoint", now: float | None = None) -> set[str]:
        """Workers whose refusal of this body still applies: a remembered
        refusal (remember_refusal), or one in the current retry ladder."""
        if not self.refused and not self.ladder:
            return set()
        return self.timed_refusers(name, source, now) | self.ladder_refusers(name, source)

    def timed_refusers(self, name: str, source: str = "checkpoint", now: float | None = None) -> set[str]:
        """Workers whose remembered refusal (--refusal-memory-s) applies."""
        if not self.refused:
            return set()
        now = time.monotonic() if now is None else now
        cp = self.checkpoints.get(name)
        cur = node_type(cp[1]) if source == "checkpoint" and cp is not None else None
        out = set()
        for key, r in list(self.refused.items()):
            wid, n, src = key
            if n != name or src != source:
                continue
            w = self.workers.get(wid)
            if (now - r.at > self.args.refusal_memory_s
                    or (w is not None and r.pid and w.webots_pid and w.webots_pid != r.pid)):
                del self.refused[key]
                self.refusal_skips.discard((wid, n))
                continue
            if cur is not None and r.node_type is not None and r.node_type != cur:
                # It refused another node type. A handoff skipped for that
                # refusal is logged again if the type comes back.
                self.refusal_skips.discard((wid, n))
                continue
            out.add(wid)
        return out

    def ladder_refusers(self, name: str, source: str = "checkpoint") -> set[str]:
        """Workers that refused during the body's current recovery."""
        lad = self.ladder.get((name, source))
        if lad is None:
            return set()
        cp = self.checkpoints.get(name)
        cp_t = cp[0] if source == "checkpoint" and cp is not None else None
        if lad[0] != cp_t:
            del self.ladder[(name, source)]  # another checkpoint: a new ladder
            return set()
        out = set()
        for wid, pid in lad[1].items():
            w = self.workers.get(wid)
            if w is None or not pid or not w.webots_pid or w.webots_pid == pid:
                out.add(wid)  # a restarted Webots there may import it
        return out

    def refusal_rows(self, now: float) -> list[dict[str, Any]]:
        """The exclusions in force, one row per worker, body and source:
        whether a remembered refusal applies (with its age and node type)
        and whether the current ladder holds it."""
        rows = []
        keys = {(n, src) for (_wid, n, src) in self.refused} | set(self.ladder)
        for n, src in sorted(keys):
            timed = self.timed_refusers(n, src, now)
            ladder = self.ladder_refusers(n, src)
            for wid in sorted(timed | ladder):
                r = self.refused.get((wid, n, src)) if wid in timed else None
                rows.append({"worker": wid, "name": n, "source": src,
                             "node_type": r.node_type if r is not None else None,
                             "age_s": round(now - r.at, 1) if r is not None else None,
                             "remembered": r is not None, "ladder": wid in ladder})
        return rows

    def ladder_add(self, w: Worker, name: str, source: str) -> None:
        """A refusal (or a failed import of any kind) in the current retry
        ladder: never retried there until the ladder ends (a successful
        import, another checkpoint, a restarted Webots there)."""
        cp = self.checkpoints.get(name)
        cp_t = cp[0] if source == "checkpoint" and cp is not None else None
        lad = self.ladder.get((name, source))
        if lad is None or lad[0] != cp_t:
            lad = self.ladder[(name, source)] = (cp_t, {})
        lad[1][w.wid] = w.webots_pid

    def forget_refusals(self, wid: str, name: str) -> None:
        """The worker imported the body after all (an adopt, or a prebuild)."""
        for source in ("checkpoint", "default"):
            self.refused.pop((wid, name, source), None)
            lad = self.ladder.get((name, source))
            if lad is not None:
                lad[1].pop(wid, None)
        self.refusal_skips.discard((wid, name))
        self.p1_tried.pop((wid, name), None)

    def end_recovery(self, name: str) -> None:
        """The body has an owner that holds it again, by any path (an
        adopt, reconcile, a resumed claim, a duplicate resolved, a holder
        found): its recovery is over, with its retry ladders (checkpoint
        and world default) and the handoff's source kept for it."""
        if self.ladder:
            self.ladder.pop((name, "checkpoint"), None)
            self.ladder.pop((name, "default"), None)
        self.recovery_src.pop(name, None)

    def place_target(self, name: str, exclude: set[str], prefer: str | None = None,
                     protocol1: bool = False) -> Worker | None:
        """Where to import a body now (a retry, a world default), chosen as
        recovery placement chooses: a worker the balancer may use (its host
        enabled, enough memory, reported, not drained), whose physics step
        suits the body, that speaks protocol 2 (it says when it refuses) and
        is not in exclude. The preferred worker if it qualifies, else the
        balancer's choice. None: no such worker, and host policy is never
        broken to place a body.

        protocol1: among protocol 1 workers instead (a rollout's old
        workers), less those a recovery of this body already fell back to
        within --refusal-memory-s (p1_tried)."""
        states = self.worker_states()
        now = time.monotonic()
        ok = {wid for wid, st in states.items()
              if wid not in exclude and self.balancer.eligible(st)
              and ((self.workers[wid].proto < PROTOCOL
                    and now - self.p1_tried.get((wid, name), -math.inf) > self.args.refusal_memory_s)
                   if protocol1 else self.workers[wid].proto >= PROTOCOL)}
        if not ok:
            return None
        cost, max_step = self.entity_cost(name), self.entity_max_step(name)
        cell = self.cell(self.pos.get(name, [0.0, 0.0, 0.0]))
        probe = Unit("__probe__", (name,), cost, cell, None, max_step)
        if prefer in ok and self.balancer.step_ok(probe, states[prefer]):  # type: ignore[index]
            return self.workers[prefer]  # type: ignore[index]
        units = [u for u in self.build_units() if name not in u.members and u.owner in ok]
        wid = self.balancer.choose_worker({w: states[w] for w in ok}, units, cost, cell, max_step)
        return self.workers.get(wid) if wid is not None else None

    def still_starting(self, name: str, exclude: set[str], since: float | None = None) -> list[str]:
        """Workers that may yet take the body once they have started, each
        for deferral_limit_s of that worker from since (default now): live
        ones that have not reported (loading their world); dead ones that
        were fenced (their Webots restarting), seen within that limit; and,
        within the start-up grace, workers the config or the state file names
        that have not connected yet (a fleet coming back after a restart).
        Host policy, drain, protocol 2 and the physics step apply as in
        place_target, where known."""
        out = []
        now = time.monotonic()
        since = now if since is None else since
        states = self.worker_states()
        cost, max_step = self.entity_cost(name), self.entity_max_step(name)
        probe = Unit("__probe__", (name,), cost, "", None, max_step)
        for w in self.workers.values():
            if w.wid in exclude or w.proto < PROTOCOL or w.drained:
                continue
            limit = self.deferral_limit_s(w)
            if now - since > limit:
                continue
            if w.alive and w.reported:
                continue
            if not w.alive and (not w.fenced or now - w.seen > limit):
                continue
            st = replace(states[w.wid], alive=True)
            if self.balancer.eligible(st) and self.balancer.step_ok(probe, st):
                out.append(w.wid)
        if now - self.t0 < self.args.startup_grace_s and now - since <= self.deferral_limit_s():
            for wid in self.expected_workers() - set(self.workers) - exclude:
                host = (self.saved_clocks.get(wid) or {}).get("host")
                if host is None or self.balancer.policy(host).enabled:
                    out.append(wid)
        return sorted(out)

    def expected_workers(self) -> set[str]:
        """Worker ids the config (start-up owners, cell map) or the state
        file's clocks name."""
        named = (set(self.cfg.get("initial_owner", {}).values())
                 | set((self.cfg.get("cell_worker") or {}).values()))
        return {str(w) for w in named | set(self.saved_clocks) if w and w != UNHOSTED}

    def deferral_limit_s(self, w: Worker | None = None) -> float:
        """How long a worker still starting may hold a deferred recovery:
        the start-up grace, or the silence limit for a starting worker on
        its host (busy_dead_s_of) if longer. A worker that connects but never
        reports holds nothing for ever."""
        busy = self.busy_dead_s_of(w) if w is not None else self.args.busy_dead_s
        return max(self.args.startup_grace_s, busy)

    def waiting(self, name: str, refused: set[str], since: float) -> tuple[str, list[str]] | None:
        """Why a body that no worker may take now waits rather than giving
        up: eligible workers still starting (still_starting), or no eligible
        worker at all (all drained, say), which says nothing about the body.
        None: eligible workers exist and every one has refused it."""
        starting = self.still_starting(name, refused, since)
        if starting:
            return "workers still starting", starting
        if self.place_target(name, set()) is None:
            return "no eligible worker", []
        return None

    def defer(self, name: str, d: Deferral, wait: tuple[str, list[str]], refused: set[str],
              worker: str | None) -> None:
        """Keep a recovery waiting, unhosted (logged once per deferral)."""
        self.owner[name] = UNHOSTED
        self.unit_targets.pop(name, None)
        d.reason, d.waiting = wait
        if name in self.deferred:
            return
        self.deferred[name] = d
        self.unhosted_logged.discard(name)
        self.event(ev="recovery_deferred", name=name, worker=worker, source=d.source, why=wait[0],
                   waiting=wait[1], refused_by=sorted(refused),
                   checkpoint=name in self.checkpoints)

    def end_deferral(self, name: str, outcome: str) -> None:
        """A deferred recovery stops waiting: an import was sent
        ("import_sent"; a refusal of it starts the next step), its checkpoint
        was dropped, it was given up ("unrecoverable"), found meanwhile, or
        the coordinator stops. Logged with how long it waited."""
        d = self.deferred.pop(name, None)
        if d is not None:
            self.event(ev="deferral_end", name=name, source=d.source, outcome=outcome,
                       waited_s=round(time.monotonic() - d.since, 1))

    def lost_body(self, name: str, why: str, holder_not: Worker | None = None) -> None:
        """A body its owner does not hold: it goes to a live worker that
        reports holding it, else it is unhosted, and adopt_unhosted imports
        it from its checkpoint."""
        holder = next((o for o in self.live() if o is not holder_not and self.holds(o, name)), None)
        self.owner[name] = holder.wid if holder is not None else UNHOSTED
        if holder is not None:
            self.end_recovery(name)
        self.unit_targets.pop(name, None)
        self.unhosted_logged.discard(name)
        self.event(ev="body_lost", name=name, why=why,
                   holder=holder.wid if holder is not None else None)

    # One rule for every path (reconcile, on_adopted, lost_body,
    # adopt_unhosted, a drop's answer): the first live copy the coordinator
    # hears of keeps the body. An import still pending elsewhere is not a
    # copy yet: it is cancelled, and removed ("drop") if it lands anyway. A
    # copy being dropped never counts as a holder, and the copy dropped is
    # imported back if it turns out to have been the last one.
    def being_dropped(self, w: Worker, name: str) -> bool:
        return self.dropping.get(name, {}).get(w.wid) is w

    def holds(self, w: Worker, name: str) -> bool:
        """A live copy: a live worker that reported the body (or whose
        adoption of it was accepted) and is not having it dropped."""
        return w.alive and name in w.last_ents and not self.being_dropped(w, name)

    def drop_copy(self, w: Worker, name: str, **why: Any) -> None:
        self.event(ev="duplicate_adopt", name=name, worker=w.wid, **why)
        self.dropping.setdefault(name, {})[w.wid] = w
        w.send({"type": "release", "name": name, "tag": "drop"})

    def drop_answered(self, w: Worker, msg: dict[str, Any]) -> None:
        """The answer to a drop: the second copy is gone. If no live copy is
        left elsewhere and nothing is on its way (its owner died or lost it
        meanwhile), the dropped copy was the last one: import it back."""
        name = msg["name"]
        left = self.dropping.get(name, {})
        if left.get(w.wid) is w:
            del left[w.wid]
        if not left:
            self.dropping.pop(name, None)
        cur = self.owner.get(name)
        holder = self.workers.get(cur) if cur is not None else None
        kept = (holder is not None and holder is not w and self.holds(holder, name)) \
            or name in self.pending_adopt or name in self.migrating
        self.event(ev="drop_done", name=name, worker=w.wid, owner=cur, err=msg.get("error"),
                   restore=not kept and "wbt" in msg)
        if kept or "wbt" not in msg:
            return
        self.store_checkpoint(name, w.world(msg["t_ms"]), msg["wbt"], w, "drop")
        if w.alive:
            self.restore_on(name, w, "drop_restore")
        else:
            self.owner[name] = UNHOSTED

    def reconcile(self, w: Worker, names: set[str]) -> None:
        """Bodies a live worker reports holding that no live worker owns
        (unhosted, a gone or dead worker's, or awaiting an import elsewhere)
        become its own, and an import of them elsewhere is cancelled (if it
        lands, it is dropped). A handoff cut short by a restart lands late,
        and must not leave the body imported twice."""
        for name in sorted(names):
            cur = self.owner.get(name)
            if cur == w.wid and name not in self.migrating and not self.being_dropped(w, name):
                # Its owner reports holding it: any recovery of it is over,
                # even one whose adopted reply was lost (the adopt timed out).
                self.end_recovery(name)
                continue
            if cur is None or cur == w.wid or name in self.migrating or self.being_dropped(w, name):
                continue
            holder = self.workers.get(cur)
            pend = self.pending_adopt.get(name)
            # A resuming owner that has not claimed yet loses it to the first
            # claim, as in claim_resumed.
            if (cur == UNHOSTED or holder is None or not holder.alive or holder.resuming
                    or (pend is not None and pend[0] != w.wid)):
                self.owner[name] = w.wid
                if pend is not None and pend[0] != w.wid:
                    self.pending_adopt.pop(name, None)
                self.unit_targets.pop(name, None)
                self.end_recovery(name)
                self.event(ev="body_found", name=name, worker=w.wid, was=cur,
                           cancelled_adopt=pend[0] if pend is not None and pend[0] != w.wid else None)

    def track_duplicates(self, w: Worker, dup: list[str], t_world: float) -> None:
        """Bodies a live worker reports while the owner map names another
        live worker (reconcile has already taken those whose owner is gone).

        Logged (``duplicate_body``) when first seen and every 5 s after, not
        on every report. One that outlasts ``--dup-grace-s`` is resolved by
        the first-live-copy rule: if the owner reports the body too, this
        copy is the second and is dropped; if the owner does not, this copy
        is the only one and becomes the owner's. An owner that has not
        reported yet (a fresh Webots still loading) is waited for. Such a
        duplicate used to be only logged, so two copies of a fly ran side by
        side until a drain happened to end them (14 December soak)."""
        now = time.monotonic()
        for key in [k for k in self.dup_since if k[0] == w.wid and k[1] not in dup]:
            self.dup_since.pop(key, None)
            self.dup_logged.pop(key, None)
        for name in dup:
            key = (w.wid, name)
            since = self.dup_since.setdefault(key, now)
            cur = self.owner.get(name)
            if key not in self.dup_logged or now - self.dup_logged[key] >= 5.0:
                self.dup_logged[key] = now
                self.event(ev="duplicate_body", worker=w.wid, t_ms=t_world, names=[name],
                           owners={name: cur}, since_s=round(now - since, 1))
            if not w.alive or now - since < self.args.dup_grace_s or name in self.pending_adopt:
                continue
            holder = self.workers.get(cur) if cur is not None else None
            if holder is not None and holder.alive and not holder.reported:
                continue
            if holder is not None and holder is not w and self.holds(holder, name):
                self.drop_copy(w, name, owner=cur, why="duplicate_body",
                               since_s=round(now - since, 1))
            else:
                self.owner[name] = w.wid
                self.unit_targets.pop(name, None)
                self.end_recovery(name)
                self.event(ev="body_found", name=name, worker=w.wid, was=cur, cancelled_adopt=None,
                           why="duplicate_body")
            self.dup_since.pop(key, None)
            self.dup_logged.pop(key, None)

    def track_missing(self, w: Worker, names: set[str]) -> None:
        """Bodies the owner map gives a live, reporting worker that it does
        not report, with no handoff or import of them in flight. One missing
        for --missing-grace-s is lost (``owner_missing``, then ``body_lost``):
        an owner that cannot see a body must not keep it, or nothing ever
        re-creates it (an import that timed out, a node gone from under its
        worker)."""
        now = time.monotonic()
        missing = {n for n, o in self.owner.items()
                   if o == w.wid and n not in names and n not in self.migrating
                   and n not in self.pending_adopt and n not in w.restore_names}
        for key in [k for k in self.missing_since if k[0] == w.wid and k[1] not in missing]:
            del self.missing_since[key]
        for name in sorted(missing):
            since = self.missing_since.setdefault((w.wid, name), now)
            if now - since < self.args.missing_grace_s:
                continue
            del self.missing_since[(w.wid, name)]
            self.event(ev="owner_missing", name=name, worker=w.wid, s=round(now - since, 1))
            self.lost_body(name, f"its owner {w.wid} has not reported it for {now - since:.1f} s",
                           holder_not=w)

    def on_lost(self, w: Worker, msg: dict[str, Any]) -> None:
        """A worker no longer holds a body's node (its handle went invalid):
        it is lost, and re-created like any unhosted body."""
        name = str(msg.get("name"))
        w.last_ents = set(w.last_ents) - {name}
        if self.owner.get(name) == w.wid and name not in self.migrating:
            self.lost_body(name, f"{w.wid} reports it lost: {msg.get('why')}", holder_not=w)
        else:
            self.event(ev="lost_report", name=name, worker=w.wid, why=msg.get("why"),
                       owner=self.owner.get(name))

    def late_export(self, w: Worker, msg: dict[str, Any]) -> None:
        """A release answered after its handoff was aborted: the body has left
        the source. If the source still owns it, it is put back there."""
        name = msg["name"]
        if msg.get("tag") == "drop":
            self.drop_answered(w, msg)
            return
        if "wbt" not in msg and "state" not in msg:
            self.event(ev="export_error", name=name, worker=w.wid, err=msg.get("error"), late=True)
            return
        self.event(ev="late_export", name=name, worker=w.wid, owner=self.owner.get(name))
        if self.owner.get(name) != w.wid:
            return
        if "wbt" in msg:
            self.store_checkpoint(name, w.world(msg["t_ms"]), msg["wbt"], w, "late export")
            self.restore_on(name, w, "abort_restore")
        elif finite_state(msg["state"]):
            # A swap release parked the body as a replica on the source.
            w.send({"type": "swap_in", "name": name, "state": msg["state"], "tag": "abort_restore"})
        else:
            # Its pose is not finite: the last good checkpoint replaces the
            # parked replica (an import removes it first).
            self.event(ev="state_nonfinite", name=name, worker=w.wid, why="late swap export")
            self.restore_on(name, w, "abort_restore")

    def on_exported(self, w, msg):
        name = msg["name"]
        m = self.migrating.get(name)
        if m is None or m["src"] != w.wid:
            self.late_export(w, msg)
            return
        if "state" in msg:
            m["export_ms"] = msg.get("export_ms")
            m["phase"] = "swap"
            m["pos_export"] = msg.get("pos")
            m["vel_export"] = msg.get("vel")
            m["t_export"] = w.world(msg["t_ms"]) if msg.get("t_ms") is not None else None
            dst = self.workers[m["dst"]]
            if not finite_state(msg["state"]):
                # A body whose physics blew up on the source: its state is not
                # sent anywhere. The destination imports the last good
                # checkpoint instead (replacing its replica), as when it has
                # no replica.
                m["state"] = None
                self.event(ev="state_nonfinite", name=name, worker=w.wid, why="swap export",
                           checkpoint=name in self.checkpoints)
                if name in self.checkpoints:
                    m["phase"] = "import"
                    dst.send({"type": "adopt", "name": name, "wbt": self.checkpoints[name][1],
                              "tag": m["T"]})
                elif dst.proto >= PROTOCOL and dst.wid not in self.refusers(name, "default"):
                    m["phase"] = "import"
                    dst.send({"type": "adopt", "name": name, "source": "default", "tag": m["T"]})
                    self.event(ev="default_restore", name=name, dst=dst.wid, why="swap state not finite")
                else:
                    # It refused this body's world default, or cannot import
                    # one (protocol 1): the handoff ends, and the default goes
                    # where place_default puts it. A non-finite state is
                    # never sent anywhere.
                    self.abort_migration(name, "swap state not finite, no world default there",
                                         owner=UNHOSTED)
                    self.place_default(name, "swap state not finite", worker=dst.wid)
                return
            m["state"] = msg["state"]  # to put the body back if the destination cannot take it
            dst.send({"type": "swap_in", "name": name, "state": msg["state"], "tag": "swap"})
            return
        if "wbt" not in msg:
            err = msg.get("error")
            if m["phase"] in ("import", "swap"):
                # A stale answer to an earlier release (one aborted after a
                # timeout, whose late export this handoff took): the body is
                # already on its way to the destination.
                self.event(ev="export_error", name=name, worker=w.wid, err=err, stale=True)
                return
            # The source still holds the body, or never did ("not owned").
            self.event(ev="export_error", name=name, worker=w.wid, err=err)
            self.abort_migration(name, f"export error: {err}")
            if err == "not owned" and name not in w.last_ents:
                self.lost_body(name, "its owner answered a release with 'not owned'", holder_not=w)
            return
        m["export_ms"] = msg.get("export_ms")
        m["phase"] = "import"
        m["pos_export"] = msg.get("pos")
        m["t_export"] = w.world(msg["t_ms"])
        m["vel_export"] = msg.get("vel")
        wbt = msg["wbt"]
        if not self.store_checkpoint(name, m["t_export"], wbt, w, "export") and name in self.checkpoints:
            wbt = self.checkpoints[name][1]  # the last good one, not the blown-up export
        self.workers[m["dst"]].send({"type": "adopt", "name": name, "wbt": wbt, "tag": m["T"]})

    def import_failed(self, w: Worker, msg: dict[str, Any]) -> None:
        """A full import that Webots refused (a PROTO the world does not
        declare importable, a syntax error): nothing was created, so the body
        is lost, never hosted (see "Failed imports" above). The refusal is
        remembered (remember_refusal). Then, in order:

        1. a live worker that holds it keeps it (never the handoff's source,
           which exported or parked it: its last report may predate that);
        2. a swap whose fallback import was refused goes back to its source,
           which keeps the body parked;
        3. while the coordinator stops, the checkpoint is kept, unhosted, for
           the next coordinator;
        4. a refused checkpoint is retried where recovery placement would put
           it, among the workers that have not refused it (the handoff's
           source first if it qualifies), else on the handoff's source as a
           last resort, even drained or with a coarse step (never on a
           disabled host): the checkpoint is the body's live state
           (retry_checkpoint);
        5. else, while eligible workers are still starting or none is
           eligible at all, it waits (retry_deferred);
        6. else every eligible worker refused it: the checkpoint is dropped,
           and the world file's own copy is placed the same way, among the
           workers that have not refused it, or waits the same way
           (place_default);
        7. otherwise the body is unhosted (body_unrecoverable).
        Each step is logged. A refusal is remembered for --refusal-memory-s
        unless the worker had nothing to import (NOT_REFUSALS), and joins
        the current retry ladder either way, so the ladder ends however
        short the memory."""
        name = msg["name"]
        source = msg.get("source") or "checkpoint"
        m = self.migrating.get(name)
        if m is not None and m["dst"] != w.wid:
            m = None
        pend = self.pending_adopt.get(name)
        mine = m is not None or (pend is not None and pend[0] == w.wid) or self.owner.get(name) == w.wid
        self.event(ev="import_failed", name=name, worker=w.wid, err=msg.get("error"), source=source,
                   tag=msg.get("tag"), stale=not mine,
                   remember_s=self.args.refusal_memory_s if mine else None)
        if not mine:
            return  # an import cancelled meanwhile (another copy won): nothing was lost
        kind = "default" if source == "default" else "checkpoint"
        if msg.get("error") not in NOT_REFUSALS:
            self.remember_refusal(w, name, kind)
        self.ladder_add(w, name, kind)
        if m is not None:
            self.migrating.pop(name, None)
            src = self.workers.get(m["src"])
            if src is not None:
                src.hold_ms = None
            w.hold_ms = None
            # Its last resort for the whole recovery, not only this step.
            self.recovery_src[name] = m["src"]
        if pend is not None and pend[0] == w.wid:
            self.pending_adopt.pop(name, None)
        w.last_ents = set(w.last_ents) - {name}
        self.restore.discard(name)
        self.unit_targets.pop(name, None)
        cp = self.checkpoints.get(name)
        src = self.workers.get(m["src"]) if m is not None else None
        not_holders = {w.wid}
        if m is not None and m["phase"] in ("import", "swap"):
            not_holders.add(m["src"])
        holder = next((o for o in self.live() if o.wid not in not_holders and self.holds(o, name)), None)
        if holder is not None:
            self.owner[name] = holder.wid
            self.end_recovery(name)
            self.event(ev="body_found", name=name, worker=holder.wid, was=w.wid, cancelled_adopt=None,
                       why="import failed")
        elif (m is not None and m.get("state") is not None and src is not None and src.alive
              and src is not w):
            # The source parked the body as a replica at the swap release:
            # it takes it back, as it is.
            self.owner[name] = src.wid
            self.end_recovery(name)
            src.send({"type": "swap_in", "name": name, "state": m["state"], "tag": "abort_restore"})
            self.event(ev="migrate_abort", name=name, src=src.wid, dst=w.wid, phase=m["phase"],
                       why="fallback import refused", owner=src.wid,
                       wall_ms=round((time.monotonic() - m["wall0"]) * 1000, 1))
        elif self.stopping:
            # No new placements while stopping: the next coordinator imports
            # the kept checkpoint (or the world default).
            self.owner[name] = UNHOSTED
            self.unhosted_logged.discard(name)
            self.event(ev="recovery_deferred", name=name, worker=w.wid, source=kind, why="stopping",
                       waiting=[], checkpoint=name in self.checkpoints)
        else:
            if kind == "checkpoint" and cp is not None:
                d = Deferral(time.monotonic(), "checkpoint", "import failed")
                self.retry_checkpoint(name, d, worker=w.wid, err=msg.get("error"))
            else:
                why = "import failed" if kind != "default" else f"world default refused by {w.wid}"
                self.place_default(name, why, worker=w.wid, err=msg.get("error"))
        self.push_gates()
        self.broadcast_world()

    def retry_checkpoint(self, name: str, d: Deferral, worker: str | None = None, err: Any = None) -> None:
        """Import a body's checkpoint where recovery placement puts it, among
        the workers that have not refused it (the handoff's source first if
        it qualifies). Else, as a last resort, on the handoff's source even
        if it is drained or its physics step is too coarse for the body: it
        ran the body until the handoff, and the checkpoint is the body's live
        state (a drain is a soft request, and moves the body on later; the
        refusal memory keeps it off the refuser). Never on a disabled host:
        that is hard policy.
        The source is kept for the whole recovery (recovery_src), however
        many workers refuse first. Else it waits
        (deferred) while eligible workers are still starting; with no
        eligible protocol 2 worker at all, it goes to an eligible protocol 1
        worker (a rollout's old workers, which do not say when they refuse:
        at most once per worker and body per --refusal-memory-s, the adopt
        timing out otherwise), or waits. Else every eligible worker refused
        it: the checkpoint is dropped, and the world default placed
        (place_default)."""
        refused = self.refusers(name)
        src_wid = self.recovery_src.get(name)
        target = self.place_target(name, refused, prefer=src_wid)
        extra: dict[str, Any] = {}
        if target is None and src_wid is not None:
            s = self.workers.get(src_wid)
            if (s is not None and s.alive and s.reported and s.proto >= PROTOCOL
                    and self.balancer.policy(s.host).enabled and s.wid not in refused):
                target, extra = s, {"last_resort": "the handoff's source"}
        wait = self.waiting(name, refused, d.since) if target is None else None
        if wait is not None and wait[0] == "no eligible worker":
            target = self.place_target(name, refused, protocol1=True)
            if target is not None:
                self.p1_tried[(target.wid, name)] = time.monotonic()
                extra = {"protocol": target.proto, "why": "no eligible protocol 2 worker"}
        if target is not None:
            self.end_deferral(name, "import_sent")  # its answer is a new step of the recovery
            self.adopt_from_checkpoint(name, target.wid, d.tag, refused_by=sorted(refused), **extra)
            self.recoveries_total += 1
            return
        if wait is not None:
            # A restart (others still loading), or no worker it may go to:
            # the checkpoint is kept, and retry_deferred imports it as soon
            # as a worker qualifies, never on a refuser.
            self.defer(name, d, wait, refused, worker)
            return
        # Refused by every worker that may take it: it would fail the same
        # way again.
        self.end_deferral(name, "checkpoint dropped")
        cp = self.checkpoints.pop(name)
        self.ladder.pop((name, "checkpoint"), None)
        self.recovery_src.pop(name, None)
        self.event(ev="checkpoint_dropped", name=name, checkpoint_t_ms=cp[0], why=d.why,
                   refused_by=sorted(refused))
        self.place_default(name, d.why, worker=worker, err=err)

    def retry_deferred(self) -> None:
        """Recoveries that wait (retry_checkpoint, place_default): retried
        until a worker qualifies; a checkpoint is dropped, and a world
        default given up, once eligible workers exist and every one has
        refused it."""
        for name, d in list(self.deferred.items()):
            if (self.owner.get(name) != UNHOSTED or name in self.pending_adopt or name in self.migrating
                    or (d.source == "checkpoint" and name not in self.checkpoints) or self.stopping):
                # Found, placed or dropped meanwhile, or the coordinator stops.
                self.end_deferral(name, "stopping" if self.stopping else "found")
                continue
            if d.source == "checkpoint":
                self.retry_checkpoint(name, d)
            else:
                self.place_default(name, d.why, since=d.since)

    def place_default(self, name: str, why: str, worker: str | None = None, err: Any = None,
                      since: float | None = None) -> None:
        """Place a body from the world file's copy where the balancer would
        put it, among the workers that may take it and have not refused the
        default. Else it waits (deferred) while eligible workers are still
        starting or none is eligible at all; else every eligible worker
        refused it, and it is unhosted (host policy is never broken)."""
        refused = self.refusers(name, "default")
        dflt = self.place_target(name, refused)
        if dflt is not None:
            self.end_deferral(name, "import_sent")
            self.default_restore(name, dflt, why=why)
            return
        since = time.monotonic() if since is None else since
        wait = self.waiting(name, refused, since)
        if wait is not None and not self.stopping:
            d = self.deferred.get(name)
            if d is None or d.source != "default":
                self.end_deferral(name, "world default")
                d = Deferral(since, "default", why, tag="default_restore")
            self.defer(name, d, wait, refused, worker)
            return
        self.end_deferral(name, "unrecoverable")
        self.owner[name] = UNHOSTED
        self.unhosted_logged.discard(name)  # adopt_unhosted logs it once more, as unhosted
        self.event(ev="body_unrecoverable" if refused else "unhosted", name=name, worker=worker, err=err,
                   refused_by=sorted(refused), why="no eligible worker can place it")

    def on_adopted(self, w, msg):
        name = msg["name"]
        if msg.get("error") and msg.get("mode") == "import":
            self.import_failed(w, msg)
            return
        if msg.get("error"):
            # No replica after all: fall back to the last checkpoint.
            cp = self.checkpoints.get(name)
            m = self.migrating.get(name)
            self.event(ev="swap_fallback", name=name, worker=w.wid, err=msg["error"])
            if m is None and self.owner.get(name) != w.wid:
                return  # not this worker's to import: that would make a second copy
            if cp is not None:
                w.send({"type": "adopt", "name": name, "wbt": cp[1], "tag": "fallback"})
            elif m is not None:
                # Nothing to import here: the body goes back to its source,
                # which keeps it parked as a replica since the swap release.
                ws = self.workers.get(m["src"])
                self.abort_migration(name, "no replica and no checkpoint", owner=m["src"])
                if ws is not None and ws.alive and m.get("state") is not None:
                    ws.send({"type": "swap_in", "name": name, "state": m["state"], "tag": "abort_restore"})
            return
        m = self.migrating.get(name)
        if m is not None and m["dst"] != w.wid:
            m = None  # someone else's handoff of this body: not completed by this reply
        self.forget_refusals(w.wid, name)  # this worker imports it; others' refusals stand
        self.end_recovery(name)
        pend = self.pending_adopt.get(name)
        if m is not None and pend is not None and pend[0] != w.wid:
            # A handoff lands while an import of the same body is pending on
            # another worker (a restore racing a handoff): the handoff's copy
            # is the first live one. The import is cancelled, and dropped if
            # it lands.
            self.pending_adopt.pop(name, None)
            self.event(ev="adopt_cancelled", name=name, worker=pend[0], by=w.wid)
            pend = None
        expected = m is not None or (pend is not None and pend[0] == w.wid)
        cur = self.owner.get(name)
        holder = self.workers.get(cur) if cur not in (None, w.wid) else None
        if not expected and (name in self.migrating or (holder is not None and self.holds(holder, name))):
            # A live copy exists elsewhere, or the body is on its way to
            # another worker, so this one is the second (an import cancelled
            # by body_found, or a stale one): remove it.
            self.drop_copy(w, name, owner=cur, mode=msg.get("mode"))
            return
        if not expected and pend is not None:
            # The first live copy: an import still pending elsewhere is
            # cancelled (and dropped if it lands), as in reconcile.
            self.pending_adopt.pop(name, None)
            self.unit_targets.pop(name, None)
            self.event(ev="body_found", name=name, worker=w.wid, was=cur, cancelled_adopt=pend[0],
                       mode=msg.get("mode"))
            pend = None
        if m is not None:
            self.migrating.pop(name, None)
        self.owner[name] = w.wid
        w.last_ents = set(w.last_ents) | {name}  # it holds the body from now on
        if pend is not None and pend[0] == w.wid:
            self.pending_adopt.pop(name, None)
        self.restore.discard(name)
        if m:
            if msg.get("mode") != "already":  # already there: no body moved by this reply
                self.handoffs_total += 1
            self.workers[m["src"]].hold_ms = None
            w.hold_ms = None
            self.event(ev="migrate_done", name=name, src=m["src"], dst=w.wid, T_ms=m["T"],
                       reason=m["reason"], mode=self.args.handoff,
                       wall_ms=round((time.monotonic() - m["wall0"]) * 1000, 1),
                       world_hold_ms=round(m.get("world_hold_ms", 0.0), 1),
                       handoff=msg.get("mode", "import"),
                       dst_busy_ms=round(msg.get("busy_ms") or 0, 1),
                       t_export_ms=m.get("t_export"),
                       t_adopt_ms=w.world(msg["t_ms"]) if msg.get("t_ms") is not None else None,
                       export_ms=round(m.get("export_ms") or 0, 2),
                       import_ms=round(msg.get("import_ms") or 0, 2),
                       pos_export=m.get("pos_export"), pos_adopt=msg.get("pos"),
                       vel_export=m.get("vel_export"))
        self.push_gates()
        self.broadcast_world()

    # ----- failure handling
    def reap(self):
        if self.stopping:
            # A planned exit holds the workers; a silent one is the next
            # coordinator's to judge, never fenced on the way out.
            return
        now = time.monotonic()
        for w in list(self.workers.values()):
            # A busy worker, or one still starting (ghost imports, first
            # controller starts), is blocked inside Webots and cannot report;
            # it gets the longer limit. Declaring a live worker dead would
            # re-adopt its bodies elsewhere while it still runs them.
            limit = self.dead_s_of(w) if (w.reported and not w.busy) else self.busy_dead_s_of(w)
            if w.alive and now - w.seen > limit:
                w.alive = False
                # last_msg: what it sent last. "state": it went on into a
                # step; "gate_wait": it was waiting at its gate; else a reply
                # (a checkpoint, say). Silent since: frozen inside Webots, or
                # cut off.
                self.event(ev="worker_dead", worker=w.wid, last_t_ms=w.t_ms, last_msg=w.last_msg,
                           silent_s=round(now - w.seen, 2), limit_s=limit)
                self.start_fence(w, "silent")
        # A dead worker's bodies are re-created only once it is fenced:
        # its Webots is confirmed stopped, or its lease has run out.
        dead = {w.wid for w in self.workers.values() if not w.alive and w.fenced}
        live = self.live()
        if not live:
            return
        lost = [n for n, wid in self.owner.items() if wid in dead and n not in self.migrating]
        if not lost:
            return
        if self.placement == "balanced":
            targets = self.recovery_targets(lost)
        else:
            targets = {}
        for name in lost:
            cp = self.checkpoints.get(name)
            if not cp:
                continue
            wid = targets.get(name)
            if wid is None or wid not in self.workers or not self.workers[wid].alive:
                # The same rules as any recovery: host policy, drain, step,
                # protocol 2 and refusals (place_target).
                w = self.place_target(name, self.refusers(name))
                wid = w.wid if w is not None else None
            if wid is None:
                # Nowhere it may go now: it waits, unhosted with its
                # checkpoint, or the checkpoint is dropped if every eligible
                # worker refused it (retry_checkpoint).
                self.retry_checkpoint(name, Deferral(now, "checkpoint", "recover", tag="recover"))
                continue
            self.adopt_from_checkpoint(name, wid, "recover")
            self.recoveries_total += 1

    def adopt_from_checkpoint(self, name: str, wid: str, tag: str, **extra: Any) -> None:
        cp = self.checkpoints[name]
        target = self.workers[wid]
        self.owner[name] = wid
        self.unit_targets.pop(name, None)
        self.pending_adopt[name] = (wid, time.monotonic())
        target.send({"type": "adopt", "name": name, "wbt": cp[1], "tag": tag})
        self.event(ev=tag, name=name, dst=wid, checkpoint_t_ms=cp[0], **extra)

    def adopt_unhosted(self, now: float) -> None:
        """Bodies whose worker never connected (after a restart, or a host
        left the fleet) are imported elsewhere from their checkpoints once
        the start-up grace is over."""
        if (self.placement != "balanced" or self.stopping
                or now - self.t0 < self.args.startup_grace_s):
            return
        if not any(w.alive and w.reported for w in self.workers.values()):
            return
        # A body a live worker reports holding is its own at that worker's
        # next report (reconcile), never imported a second time.
        held = set().union(*(w.last_ents for w in self.live() if w.reported))
        # A deferred recovery is retry_deferred's: placed by its rules (never
        # on a refuser or a protocol 1 worker), or given up.
        lost = [n for n, wid in self.owner.items()
                if wid not in self.workers and n not in self.pending_adopt and n not in self.migrating
                and n not in held and n not in self.deferred]
        if not lost:
            return
        targets = self.recovery_targets(lost)
        for name in lost:
            if name not in self.checkpoints:
                if name not in self.unhosted_logged:
                    self.unhosted_logged.add(name)
                    self.event(ev="unhosted", name=name, owner=self.owner.get(name))
                continue
            wid = targets.get(name)
            if wid is not None:
                self.adopt_from_checkpoint(name, wid, "adopt_unhosted")
                self.recoveries_total += 1
            else:
                # No worker it may go to: it waits (retry_deferred), or its
                # checkpoint is dropped if every eligible worker refused it.
                d = Deferral(now, "checkpoint", "adopt_unhosted", tag="adopt_unhosted")
                self.retry_checkpoint(name, d)

    def import_only(self, name):
        """Bodies handed over by export and import, never by a state swap."""
        return bool(self.args.import_handoff) and re.search(self.args.import_handoff, name) is not None

    # ----- fencing
    def start_fence(self, w, reason, self_wait_s=0.0):
        if w.fence_started:
            return
        w.fence_started = True
        if not self.args.fence:
            w.fenced = True  # control trials: recover at once, as before
            self.event(ev="fence", worker=w.wid, reason=reason, method="off", confirmed=False)
            return
        task = asyncio.ensure_future(self.fence(w, reason, self_wait_s))
        self.fence_tasks.add(task)
        task.add_done_callback(self.fence_tasks.discard)

    async def fence(self, w, reason, self_wait_s=0.0):
        t0 = time.monotonic()
        # A worker fencing itself kills its own Webots, after a backtrace
        # when a debugger is set up; give it that long before killing it.
        deadline = t0 + self_wait_s
        if self_wait_s and w.host not in (socket.gethostname(), "localhost", "127.0.0.1"):
            await asyncio.sleep(self_wait_s)  # remote: no cheap way to watch the pid
        while self_wait_s and time.monotonic() < deadline and w.webots_pid \
                and self.pid_running(w.webots_pid):
            await asyncio.sleep(0.1)
        try:
            ok, how = await self.kill_worker(w)
            if self_wait_s and how == "kill":
                how = "self" if time.monotonic() < deadline else "kill after self-fence wait"
        except Exception as e:  # never leave a worker unfenced on a bug
            ok, how = False, f"error {e}"
        if not ok:
            # Fall back on the lease: the agent kills its own Webots once
            # it has heard nothing for its limit (minus a margin). Nothing
            # is sent to a dead worker, so waiting out the limit is enough.
            grace = self.busy_dead_s_of(w) if (w.busy or not w.reported) else self.dead_s_of(w)
            self.event(ev="fence_wait_lease", worker=w.wid, method=how, wait_s=grace + 1.0)
            await asyncio.sleep(grace + 1.0)
            how += "+lease"
        w.fenced = True
        self.event(ev="fence", worker=w.wid, reason=reason, method=how, confirmed=ok,
                   webots_pid=w.webots_pid, host=w.host,
                   ms=round((time.monotonic() - t0) * 1000.0, 1))

    @staticmethod
    def pid_running(pid):
        """True if pid exists and is not a zombie (a zombie runs no physics)."""
        try:
            with open(f"/proc/{pid}/stat") as f:
                return f.read().rsplit(")", 1)[1].split()[0] != "Z"
        except (OSError, IndexError):
            return False

    @staticmethod
    def webots_process(pid: int) -> str | None:
        """None if pid is a Webots process of this coordinator's user, else
        why it is not. A hello's pid is never trusted blindly: a stale or
        forged one must not make the coordinator kill an unrelated process."""
        try:
            st = os.stat(f"/proc/{pid}")
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                cmdline = f.read()
        except OSError:
            return "no such process"
        if st.st_uid != os.geteuid():
            return f"owned by uid {st.st_uid}"
        if b"webots" not in cmdline.lower():
            return "not a Webots process"
        return None

    async def kill_worker(self, w):
        try:
            pid, pg = int(w.webots_pid or 0), int(w.pgid or 0)
        except (TypeError, ValueError):
            return False, "bad pid"
        if pid <= 1:
            return False, "no pid"
        local = w.host in (socket.gethostname(), "localhost", "127.0.0.1")
        if local:
            if not self.pid_running(pid):
                return True, "gone"
            why = self.webots_process(pid)
            if why is not None:
                self.event(ev="fence_refused", worker=w.wid, webots_pid=pid, why=why)
                return False, f"refused ({why})"
            # The group only if it is Webots' own, and never this process's.
            try:
                group_ok = pg > 1 and pg != os.getpgid(0) and os.getpgid(pid) == pg
            except OSError:
                group_ok = False
            for target, kill in ((pg if group_ok else 0, os.killpg), (pid, os.kill)):
                if not target:
                    continue
                try:
                    kill(target, signal.SIGKILL)
                except (ProcessLookupError, PermissionError):
                    pass
            for _ in range(100):
                if not self.pid_running(pid):
                    return True, "kill"
                await asyncio.sleep(0.05)
            return False, "kill unconfirmed"
        script = (f"[ {pg} -gt 1 ] && kill -KILL -- -{pg} 2>/dev/null; kill -KILL {pid} 2>/dev/null; "
                  f"for i in $(seq 50); do s=$(ps -o stat= -p {pid}); "
                  f"case \"$s\" in ''|Z*) exit 0;; esac; sleep 0.1; done; exit 1")
        try:
            proc = await asyncio.create_subprocess_exec(
                "ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=3", "--", w.host, script,
                stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL)
            rc = await asyncio.wait_for(proc.wait(), 15.0)
        except (OSError, asyncio.TimeoutError):
            return False, "ssh failed"
        return rc == 0, "ssh kill" if rc == 0 else f"ssh kill rc={rc}"

    def reset_correction(self, w: Worker, old: Worker | None) -> None:
        """A fresh Webots (a new PID) starts with a clean speed correction.
        The old one described the previous process, with whatever it had
        built up (parked replicas, a slow start); kept in the state file, a
        penalty learnt from them outlived the process in the 14 December
        soak. The correction re-learns within minutes of the first bodies."""
        known = self.clock_of(old) if old is not None else (self.saved_clocks.get(w.wid) or {})
        cur = self.balancer.correction.get(w.wid)
        if cur is None or not w.webots_pid or known.get("webots_pid") == w.webots_pid:
            return
        self.balancer.forget(w.wid)
        self.event(ev="correction_reset", worker=w.wid, old=round(cur, 4), webots_pid=w.webots_pid,
                   was_pid=known.get("webots_pid"))

    def dead_s_of(self, w: Worker) -> float:
        """Silence after which a worker is declared dead: its host policy's
        dead_s (a shared host such as sm01, stalled for seconds when a Gail
        job starts), else --dead-s."""
        own = self.balancer.policy(w.host).dead_s
        return float(own) if own else self.args.dead_s

    def busy_dead_s_of(self, w: Worker) -> float:
        return max(self.args.busy_dead_s, self.dead_s_of(w))

    def send_leases(self):
        for w in self.live():
            w.send({"type": "lease", "fence": bool(self.args.fence), "dead_s": self.dead_s_of(w),
                    "busy_dead_s": self.busy_dead_s_of(w), "margin_s": 0.5, "proto": PROTOCOL})

    async def prepare_exit(self) -> list[str]:
        """Planned exit: stop planning, let handoffs and adoptions in flight
        finish (up to --exit-drain-s), then put every worker on a lease hold.
        Returns the bodies still in flight when the drain ran out."""
        self.stopping = True
        deadline = time.monotonic() + self.args.exit_drain_s
        while (self.migrating or self.pending_adopt) and time.monotonic() < deadline:
            await asyncio.sleep(0.05)
        inflight = sorted(set(self.migrating) | set(self.pending_adopt))
        held = []
        if self.args.exit_hold_s > 0:
            for w in self.live():
                w.hold_acked = False
                w.send({"type": "hold", "s": self.args.exit_hold_s})
                held.append(w.wid)
            for w in self.live():
                try:
                    await asyncio.wait_for(w.writer.drain(), timeout=2.0)
                except (asyncio.TimeoutError, ConnectionError, AttributeError):
                    pass
            # Each held worker answers once it has the hold. This process
            # exits with reports unread, which resets the links, and a reset
            # can reach a worker before the hold does: it then fences itself.
            deadline = time.monotonic() + self.args.exit_hold_ack_s
            while time.monotonic() < deadline and any(
                    not w.hold_acked for w in self.live() if w.wid in held):
                await asyncio.sleep(0.02)
        acked = sorted(w.wid for w in self.workers.values() if w.wid in held and w.hold_acked)
        self.event(ev="exit_hold", hold_s=self.args.exit_hold_s, workers=held, acked=acked,
                   inflight=inflight)
        return inflight

    def expire_adopts(self, now: float) -> None:
        for name, (wid, since) in list(self.pending_adopt.items()):
            w = self.workers.get(wid)
            if w is None or not w.alive or now - since > self.args.adopt_timeout_s:
                self.pending_adopt.pop(name, None)
                if w is not None and w.alive:
                    self.event(ev="adopt_timeout", name=name, worker=wid)
                    if self.owner.get(name) == wid and self.holds(w, name):
                        self.end_recovery(name)  # it landed; only the reply was lost

    # ----- restart safety
    def state_doc(self) -> dict[str, Any]:
        return {
            "version": STATE_VERSION,
            "saved_at": round(time.time(), 3),
            "world": dict(self.world),
            "owner": dict(self.owner),
            "checkpoints": {n: [t, wbt] for n, (t, wbt) in self.checkpoints.items()},
            "pos": {n: [round(c, 4) for c in p] for n, p in self.pos.items()},
            "region_owner": dict(self.balancer.region_owner),
            "correction": {w: round(c, 4) for w, c in self.balancer.correction.items()},
            # The world clock and each live Webots' offset onto it, so a
            # resumed worker keeps its clock and a fresh one joins the world's.
            "world_t_ms": self.world_floor_ms,
            "clocks": {w.wid: self.clock_of(w) for w in self.live() if w.webots_pid},
        }

    @staticmethod
    def write_atomic(path: str, data: bytes, durable: bool = True) -> None:
        """Write to a temporary file and rename it over the old one: a crash
        of this process leaves the old file or the new one, never a torn one.
        durable: also fsync the file and the directory, so a crash of the
        host keeps the new file too."""
        directory = os.path.dirname(os.path.abspath(path))
        tmp = f"{path}.tmp.{os.getpid()}"
        fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        try:
            with os.fdopen(fd, "wb") as f:
                f.write(data)
                f.flush()
                if durable:
                    os.fsync(f.fileno())
            os.replace(tmp, path)
        except BaseException:
            try:
                os.unlink(tmp)
            except OSError:
                pass
            raise
        if not durable:
            return
        dfd = os.open(directory, os.O_RDONLY)
        try:
            os.fsync(dfd)
        finally:
            os.close(dfd)

    def encode_state(self) -> tuple[bytes, bytes]:
        """(content without the save time, the document to write)."""
        doc = self.state_doc()
        saved_at = doc.pop("saved_at")
        body = json.dumps(doc, separators=(",", ":")).encode()
        return body, json.dumps({"saved_at": saved_at, **doc}, separators=(",", ":")).encode()

    def save_state_soon(self) -> None:
        """Encode now, write in a thread; one write at a time. Skipped when
        nothing changed; fsynced at most every --state-fsync-s (the
        periodic writes only guard against this process crashing; the save
        on exit is always fsynced)."""
        if self.save_task is not None and not self.save_task.done():
            return
        body, data = self.encode_state()
        if body == self.last_state_body:
            return
        now = time.monotonic()
        durable = now - self.last_fsync >= self.args.state_fsync_s
        loop = asyncio.get_running_loop()
        self.save_task = loop.run_in_executor(None, self.write_atomic, self.args.state_file, data, durable)
        self.save_task.add_done_callback(lambda fut: self._saved(fut, body, durable, now))

    def _saved(self, fut: asyncio.Future[None], body: bytes = b"", durable: bool = True,
               started: float = 0.0) -> None:
        if fut.cancelled():
            return
        err = fut.exception()
        if err is not None:
            self.event(ev="state_save_error", err=str(err))
        else:
            self.last_saved = time.monotonic()
            self.last_state_body = body
            if durable:
                self.last_fsync = started

    def save_state_now(self) -> None:
        try:
            body, data = self.encode_state()
            self.write_atomic(self.args.state_file, data)
            self.last_state_body, self.last_fsync = body, time.monotonic()
            self.event(ev="state_saved", path=self.args.state_file, bodies=len(self.checkpoints))
        except OSError as e:
            self.event(ev="state_save_error", err=str(e))

    def archive_state(self, path: str) -> str | None:
        """Move a state file that will not be restored aside, beside itself,
        so the next save cannot overwrite what it held."""
        stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
        dst = f"{path}.stale-{stamp}"
        if os.path.exists(dst):
            dst = f"{dst}-{os.getpid()}"
        try:
            os.replace(path, dst)
        except OSError as e:
            self.event(ev="state_archive_error", path=path, err=str(e))
            return None
        return dst

    def load_state(self, path: str) -> None:
        try:
            with open(path, "rb") as f:
                doc = json.loads(f.read())
            if not isinstance(doc, dict):
                raise ValueError("not a JSON object")
        except FileNotFoundError:
            self.event(ev="state_none", path=path)
            return
        except (OSError, ValueError) as e:
            # A broken file must not stop the world: start from the config.
            self.event(ev="state_unreadable", path=path, err=str(e), archived=self.archive_state(path))
            return
        # The world clock and the workers' clock offsets are kept whatever the
        # file's version or world: they describe the running workers, not the
        # bodies. Without them a resuming worker whose clock is ahead would
        # get offset 0 and wait at the gate for the whole difference.
        if isinstance(doc.get("world_t_ms"), (int, float)) and math.isfinite(doc["world_t_ms"]):
            self.world_floor_ms = float(doc["world_t_ms"])
        clocks = doc.get("clocks")
        self.saved_clocks = {str(w): dict(c) for w, c in (clocks.items() if isinstance(clocks, dict) else ())
                             if isinstance(c, dict)}
        if doc.get("version") != STATE_VERSION:
            # Only the bodies' part (owner map, checkpoints, poses, regions,
            # corrections) is discarded.
            self.event(ev="state_version_mismatch", path=path, version=doc.get("version"),
                       archived=self.archive_state(path), clocks=sorted(self.saved_clocks))
            return
        saved = doc.get("world") if isinstance(doc.get("world"), dict) else {}
        if saved.get("id") != self.world["id"]:
            # Saved for another world: its checkpoints may name PROTOs this
            # world does not declare, and every import of them would fail.
            old, new = set(saved.get("protos") or []), set(self.world["protos"])
            old_imp, new_imp = set(saved.get("importable") or []), set(self.world["importable"])
            self.event(ev="state_stale", path=path, archived=self.archive_state(path),
                       saved_at=doc.get("saved_at"), saved_world=saved.get("id"), world=self.world["id"],
                       saved_file=saved.get("file"), file=self.world["file"],
                       protos_gone=sorted(old - new), protos_new=sorted(new - old),
                       importable_gone=sorted(old_imp - new_imp), importable_new=sorted(new_imp - old_imp),
                       bodies=sorted((doc.get("checkpoints") or {}).keys()), clocks=sorted(self.saved_clocks))
            return
        known = set(self.owner)
        for name, wid in (doc.get("owner") or {}).items():
            if name in known:
                self.owner[name] = str(wid)
        for name, (t_ms, wbt) in (doc.get("checkpoints") or {}).items():
            if name in known:
                self.store_checkpoint(name, float(t_ms), str(wbt), None, "state file")
        for name, p in (doc.get("pos") or {}).items():
            p = finite_vec(p)
            if name in known and p is not None:
                self.pos[name] = p
        self.balancer.region_owner.update(doc.get("region_owner") or {})
        self.balancer.correction.update({w: float(c) for w, c in (doc.get("correction") or {}).items()})
        self.restore = set(self.checkpoints)
        self.event(ev="state_loaded", path=path, saved_at=doc.get("saved_at"), world=self.world["id"],
                   bodies=sorted(self.checkpoints), owner=self.owner)

    # ----- status
    def status_doc(self) -> dict[str, Any]:
        now = time.monotonic()
        plan = self.last_plan
        units = self.build_units()
        states = self.worker_states()
        workers = {}
        for w in sorted(self.workers.values(), key=lambda x: x.wid):
            state = states[w.wid]
            workers[w.wid] = {
                "host": w.host, "arch": w.arch, "cores": w.cores, "mem_mb": w.mem_mb,
                "step_rate": w.step_rate, "webots": w.webots, "ghost_removal": w.ghost_removal,
                "webots_pid": w.webots_pid, "pgid": w.pgid, "dead_s": self.dead_s_of(w),
                "world_host": w.world_host, "basic_ms": w.basic_ms, "agent_ms": w.agent_ms,
                "alive": w.alive, "reported": w.reported, "busy": w.busy, "drained": w.drained,
                "fenced": w.fenced, "eligible": self.balancer.eligible(state),
                "t_ms": w.t_ms, "offset_ms": round(w.offset_ms, 1), "aligning": w.aligning,
                "pace": round(w.pace, 4), "silent_s": round(now - w.seen, 2),
                "step_ms": w.step_ms,
                "speed": round(self.balancer.speed(state), 4),
                "correction": round(self.balancer.correction.get(w.wid, 1.0), 4),
                "cost_ms": self.cost_on(w.wid),
                "predicted_ms": plan.predicted_ms.get(w.wid) if plan else None,
                "load": plan.load.get(w.wid) if plan else None,
                "owns": sorted(n for n, o in self.owner.items() if o == w.wid),
                "replicas": sorted(self.replicas.get(w.wid, set())),
                "replica_ms": state.extra_ms,
                "mode": w.mode,
                "proto": w.proto,
                # Heartbeats heard while it waited at its gate; 0 for a
                # worker older than gate_wait (or one that never waited).
                "gate_waits": w.gate_waits,
                "faults": dict(w.faults),
            }
        live_ids = {w.wid for w in self.live()}
        line = self.pacer.line(now) if self.pace_on else None
        base = self.last_base
        return {
            "version": STATE_VERSION,
            "world": self.world["id"],
            "placement_mode": self.placement,
            "uptime_s": round(now - self.t0, 1),
            "world_t_ms": self.world_t_ms,
            "world_pace": None if self.world_pace is None else round(self.world_pace, 4),
            "pacing": {"mode": self.args.pace, "on": self.pace_on,
                       "line_ms": None if line is None else round(line, 1),
                       # How far the slowest worker in the window is behind
                       # real time (catch-up still owed, at most max_debt_ms).
                       "debt_ms": None if line is None or base is None else round(line - base, 1),
                       "max_debt_ms": self.pacer.max_debt_ms, "slides": self.pacer.slides,
                       "slid_ms": round(self.pacer.slid_ms, 1)},
            "workers": workers,
            "placement": {
                "owner": dict(sorted(self.owner.items())),
                "islands": [{"key": u.key, "members": list(u.members), "cost_ms": u.cost_ms,
                             "cell": u.cell, "owner": u.owner,
                             "target": (plan.assignment.get(u.key) if plan else None),
                             "max_step_ms": u.max_step_ms, "movable": u.movable, "pinned": u.pinned}
                            for u in units],
                "targets": {n: {"worker": wid, "age_s": round(now - since, 1), "reason": r}
                            for n, (wid, since, r) in sorted(self.unit_targets.items())},
                "region_owner": dict(sorted(self.balancer.region_owner.items())),
                "host_share": plan.host_share if plan else {},
                "arch_share": plan.arch_share if plan else {},
                "bottleneck": plan.bottleneck if plan else None,
                "bound_by": plan.bound_by if plan else None,
                "max_load": plan.max_load if plan else None,
                "predicted_pace": plan.predicted_pace if plan else None,
                "unplaced": plan.unplaced if plan else [],
                "cap_violations": plan.cap_violations if plan else [],
                "plan_age_s": round(now - self.last_plan_at, 1) if plan else None,
                "unhosted": sorted(n for n, o in self.owner.items() if o not in live_ids),
            },
            "migrating": {n: {"src": m["src"], "dst": m["dst"], "phase": m["phase"],
                              "reason": m["reason"], "age_s": round(now - m["wall0"], 1)}
                          for n, m in self.migrating.items()},
            "pending_adopt": {n: {"worker": wid, "age_s": round(now - since, 1)}
                              for n, (wid, since) in self.pending_adopt.items()},
            # Workers a body is kept from: a refusal remembered for
            # --refusal-memory-s, the body's current retry ladder, or both.
            "refusals": self.refusal_rows(now),
            # Recoveries that wait (retry_deferred).
            "deferred": {n: {"source": d.source, "why": d.why, "reason": d.reason,
                             "waiting": list(d.waiting), "age_s": round(now - d.since, 1),
                             "since": time.strftime("%Y-%m-%dT%H:%M:%SZ",
                                                    time.gmtime(time.time() - (now - d.since)))}
                         for n, d in sorted(self.deferred.items())},
            "world_hold": {"max_ms": round(self.hold_max_ms, 1), "total_ms": round(self.hold_total_ms, 1),
                           "count": self.hold_count},
            "checkpoints": {n: round(t, 1) for n, (t, _wbt) in sorted(self.checkpoints.items())},
            "counters": {"moves": self.moves_total, "handoffs": self.handoffs_total,
                         "recoveries": self.recoveries_total},
            "state_saved_s_ago": round(now - self.last_saved, 1) if self.last_saved else None,
        }

    def metrics_text(self) -> str:
        def esc(v: object) -> str:
            return str(v).replace("\\", "\\\\").replace("\"", "\\\"").replace("\n", "\\n")

        doc = self.status_doc()
        out: list[str] = []

        def gauge(name: str, help_: str, rows: list[tuple[dict[str, object], float | None]],
                  kind: str = "gauge") -> None:
            out.append(f"# HELP {name} {help_}")
            out.append(f"# TYPE {name} {kind}")
            for labels, value in rows:
                if value is None:
                    continue
                lab = ",".join(f'{k}="{esc(v)}"' for k, v in labels.items())
                out.append(f"{name}{{{lab}}} {float(value):g}" if lab else f"{name} {float(value):g}")

        ws = doc["workers"]

        def lab(wid: str) -> dict[str, object]:
            return {"worker": wid, "host": ws[wid]["host"], "arch": ws[wid]["arch"]}

        gauge("dphys_worker_up", "1 if the worker is alive and reporting",
              [(lab(w), 1.0 if v["alive"] and v["reported"] else 0.0) for w, v in ws.items()])
        gauge("dphys_worker_bodies", "bodies the worker simulates",
              [(lab(w), float(len(v["owns"]))) for w, v in ws.items()])
        gauge("dphys_worker_cost_ms", "reference cost of the worker's bodies, ms per step",
              [(lab(w), v["cost_ms"]) for w, v in ws.items()])
        gauge("dphys_worker_predicted_ms", "predicted wall ms per 8 ms of simulated time",
              [(lab(w), v["predicted_ms"]) for w, v in ws.items()])
        gauge("dphys_worker_step_ms", "measured wall ms per agent step inside Webots",
              [(lab(w), v["step_ms"]) for w, v in ws.items()])
        gauge("dphys_worker_pace", "simulated seconds per wall second",
              [(lab(w), v["pace"]) for w, v in ws.items()])
        gauge("dphys_worker_speed", "speed relative to the reference core",
              [(lab(w), v["speed"]) for w, v in ws.items()])
        gauge("dphys_worker_drained", "1 if drained by an operator",
              [(lab(w), 1.0 if v["drained"] else 0.0) for w, v in ws.items()])
        pl = doc["placement"]
        gauge("dphys_world_pace", "simulated seconds per wall second of the slowest worker",
              [({}, doc["world_pace"])])
        gauge("dphys_max_load", "planned wall seconds per sim second of the most loaded worker",
              [({}, pl["max_load"])])
        gauge("dphys_arch_share", "share of the world's physics cost per architecture",
              [({"arch": a}, v) for a, v in pl["arch_share"].items()])
        gauge("dphys_host_share", "share of the world's physics cost per host",
              [({"host": h}, v) for h, v in pl["host_share"].items()])
        gauge("dphys_bodies_unhosted", "bodies whose worker is not live", [({}, float(len(pl["unhosted"])))])
        gauge("dphys_migrations_inflight", "handoffs in progress", [({}, float(len(doc["migrating"])))])
        gauge("dphys_world_hold_max_ms", "longest time every worker was blocked at once",
              [({}, doc["world_hold"]["max_ms"])])
        gauge("dphys_wall_debt_ms", "how far the slowest worker in the window is behind real time "
              "(wall pacing on)", [({}, doc["pacing"]["debt_ms"])])
        gauge("dphys_pace_slid_ms_total", "sim time given up when the world fell more than max_debt_ms "
              "behind real time", [({}, doc["pacing"]["slid_ms"])], kind="counter")
        for key, help_ in (("moves", "balancer moves planned"), ("handoffs", "handoffs completed"),
                           ("recoveries", "bodies re-created from checkpoints")):
            gauge(f"dphys_{key}_total", help_, [({}, float(doc["counters"][key]))], kind="counter")
        return "\n".join(out) + "\n"

    def healthy(self) -> bool:
        return time.monotonic() - self.loop_tick < 5.0

    def set_drain(self, wid: str, on: bool) -> bool:
        w = self.workers.get(wid)
        if w is None:
            return False
        w.drained = on
        self.event(ev="drain" if on else "undrain", worker=wid)
        return True

    async def handle_http(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        """Tiny HTTP/1.1 endpoint: GET /status, /metrics, /healthz; POST
        /drain?worker=ID and /undrain?worker=ID. It has no authentication:
        bind it to localhost or a trusted network. Drains are accepted only
        from the coordinator's own host (a loopback peer)."""
        code, ctype, body = 400, "text/plain", b"bad request\n"
        try:
            head = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), timeout=5.0)
            method, target, _ = head.split(b"\r\n", 1)[0].decode("latin-1").split(" ", 2)
            path, _, query = target.partition("?")
            params = dict(kv.partition("=")[::2] for kv in query.split("&") if kv)
            if method == "GET" and path == "/healthz":
                ok = self.healthy()
                code, body = (200, b"ok\n") if ok else (503, b"control loop stalled\n")
            elif method == "GET" and path == "/status":
                code, ctype = 200, "application/json"
                body = (json.dumps(self.status_doc(), indent=1) + "\n").encode()
            elif method == "GET" and path == "/metrics":
                code, ctype = 200, "text/plain; version=0.0.4"
                body = self.metrics_text().encode()
            elif method == "POST" and path in ("/drain", "/undrain"):
                peer = writer.get_extra_info("peername")
                if not peer or peer[0] not in ("127.0.0.1", "::1"):
                    code, body = 403, b"drains only from the coordinator's host\n"
                else:
                    ok = self.set_drain(params.get("worker", ""), path == "/drain")
                    code, body = (200, b"ok\n") if ok else (404, b"no such worker\n")
            else:
                code, body = 404, b"not found\n"
        except (asyncio.TimeoutError, asyncio.IncompleteReadError, asyncio.LimitOverrunError,
                ValueError, ConnectionError):
            pass
        reason = {200: "OK", 400: "Bad Request", 403: "Forbidden", 404: "Not Found",
                  503: "Service Unavailable"}[code]
        try:
            writer.write(f"HTTP/1.1 {code} {reason}\r\nContent-Type: {ctype}\r\n"
                         f"Content-Length: {len(body)}\r\nConnection: close\r\n\r\n".encode() + body)
            await asyncio.wait_for(writer.drain(), timeout=5.0)
        except (asyncio.TimeoutError, ConnectionError):
            pass
        finally:
            writer.close()

    # ----- protocol
    @staticmethod
    def register(w: Worker, msg: dict[str, Any]) -> None:
        w.webots_pid = msg.get("webots_pid")
        w.pgid = msg.get("pgid")
        w.basic_ms = int(msg.get("basic_ms", 8))
        # A resuming worker's clock, so the window is right before it reports.
        w.t_ms = float(msg.get("t_ms") or 0.0)
        w.agent_ms = int(msg.get("agent_ms", w.basic_ms * 4))
        w.host = str(msg.get("host", "?"))
        w.arch = str(msg.get("arch") or "unknown")
        w.cores = float(msg.get("cores") or 1.0)
        w.mem_mb = int(msg.get("mem_mb") or 0)
        rate = msg.get("step_rate")
        w.step_rate = float(rate) if rate else None
        w.webots = str(msg.get("webots") or "")
        w.ghost_removal = bool(msg.get("ghost_removal", False))
        w.world_host = bool(msg.get("world_host", False))
        # Workers older than wall pacing name no mode; they ran real time.
        w.mode = str(msg.get("mode") or "realtime")
        try:
            w.proto = int(msg.get("proto") or 1)
        except (TypeError, ValueError):
            w.proto = 1

    def claim_resumed(self, w: Worker, names: set[str]) -> None:
        """A resuming worker's first report: it keeps what it holds unless a
        live worker already owns it. Bodies the saved owner map gives it that
        it does not hold are unhosted (or go to a live worker reporting
        them): nothing else would ever re-create them."""
        w.resuming = False
        unclaimed = sorted(n for n, o in self.owner.items()
                           if o == w.wid and n not in names and n not in self.migrating
                           and n not in self.pending_adopt)
        for name in unclaimed:
            self.lost_body(name, f"not held by its resumed owner {w.wid}", holder_not=w)
        claimed, refused = [], []
        for name in sorted(names):
            cur = self.owner.get(name)
            other = self.workers.get(cur) if cur is not None else None
            # Refused only if another live worker has reported holding it
            # too; a handoff cut short by the restart leaves the body with
            # its destination while the owner map still names the source.
            held_elsewhere = (cur not in (None, w.wid) and other is not None and other.alive
                              and other.reported and name in other.last_ents)
            if held_elsewhere:
                refused.append(name)
            else:
                self.owner[name] = w.wid
                self.restore.discard(name)
                self.pending_adopt.pop(name, None)
                self.end_recovery(name)
                claimed.append(name)
        self.event(ev="resume_claim", worker=w.wid, claimed=claimed, refused=refused, unclaimed=unclaimed)
        if refused:
            # First claim wins: the worker drops its second copy.
            w.send({"type": "own", "names": claimed})

    async def handle(self, reader, writer):
        w = None
        if self.links >= self.args.max_links:
            self.event(ev="link_refused", peer=str(writer.get_extra_info("peername")), links=self.links)
            writer.close()
            return
        self.links += 1
        try:
            while True:
                if w is None and writer not in self.observers:
                    # A peer names itself (hello or observe) at once, in a
                    # short line; an idle or oversized one is dropped.
                    line = await asyncio.wait_for(reader.readline(), self.args.hello_timeout_s)
                    if len(line) > 65536:
                        raise ValueError("first line too long")
                else:
                    line = await reader.readline()
                if not line:
                    break
                msg = json.loads(line)
                t = msg.get("type")
                if t == "observe":
                    if writer not in self.observers:
                        self.observers.append(writer)
                    writer.write(self.owners_line())
                    continue
                if t == "hello":
                    old = self.workers.get(msg["worker"])
                    resuming = bool(msg.get("own_applied", False))
                    if (old is not None and not old.alive and self.args.fence
                            and (resuming or not old.fenced)):
                        # Declared dead: its bodies may already live elsewhere.
                        # A fresh Webots (restarted by its unit) is welcome
                        # once the old one is fenced; it starts empty.
                        writer.write((json.dumps({"type": "fenced"}) + "\n").encode())
                        self.event(ev="rehello_refused", worker=msg["worker"], resuming=resuming)
                        continue
                    w = Worker(msg["worker"], writer)
                    for name in [n for n, d in self.dropping.items() if d.pop(w.wid, None) and not d]:
                        del self.dropping[name]  # a drop sent on the old link is answered there or never
                    for key in [k for k in self.missing_since if k[0] == w.wid]:
                        del self.missing_since[key]  # the old link's reports say nothing about this one
                    for key in [k for k in self.prebuild_failed if k[0] == w.wid]:
                        del self.prebuild_failed[key]
                    self.register(w, msg)
                    if not resuming:
                        self.reset_correction(w, old)
                    clock = self.set_clock(w, old, w.t_ms)
                    if old is not None:
                        w.drained = old.drained
                    self.workers[w.wid] = w
                    mine = [n for n, o in self.owner.items() if o == w.wid]
                    if resuming:
                        # It kept running while this coordinator restarted
                        # (no fencing): it keeps the bodies it holds, which
                        # its first state message claims.
                        w.resuming = True
                    else:
                        # A fresh Webots holds every body of its world file.
                        # Seed checkpoints for bodies that have none, so any
                        # of them can be imported elsewhere later.
                        seed = [n for n in self.owner if n not in self.checkpoints]
                        if seed and (self.placement == "balanced" or self.args.state_file):
                            w.send({"type": "checkpoint", "names": seed})
                        # Bodies saved by a previous coordinator, or held by
                        # this worker's previous instance, come back from
                        # their checkpoints, not from the world file.
                        w.restore_names = [n for n in mine if (n in self.restore or old is not None)
                                           and n in self.checkpoints]
                        w.send({"type": "own", "names": [n for n in mine if n not in w.restore_names]})
                    self.event(ev="hello", worker=w.wid, host=w.host, basic_ms=w.basic_ms, owns=mine,
                               webots_pid=w.webots_pid, pgid=w.pgid, slurm_job=msg.get("slurm_job"),
                               arch=w.arch, cores=w.cores, mem_mb=w.mem_mb, step_rate=w.step_rate,
                               webots=w.webots, ghost_removal=w.ghost_removal, resuming=resuming,
                               restore=w.restore_names, clock=clock, offset_ms=round(w.offset_ms, 1),
                               mode=w.mode, proto=w.proto)
                    self.send_leases()
                    if self.args.watch:
                        w.send({"type": "watch_contacts", "names": self.args.watch.split(",")})
                    self.push_gates()
                    continue
                if w is None:
                    continue
                # Any message is a sign of life, gate_wait included (and any
                # type this coordinator does not know: newer workers may send
                # more).
                w.seen = time.monotonic()
                w.last_msg = str(t)[:32]
                if t == "gate_wait":
                    # Waiting at its clock gate, between two Webots steps:
                    # alive (w.seen above) with nothing to report. Its clock
                    # has not moved, so no gate, window or pacing changes.
                    w.gate_waits += 1
                elif t == "state":
                    # Physics after death: a worker declared dead that still
                    # steps runs bodies that may exist elsewhere too.
                    names = set(msg["ents"])
                    t_world = w.world(msg["t_ms"])
                    if not w.alive:
                        self.event(ev="zombie_state", worker=w.wid, t_ms=t_world,
                                   ents=sorted(names))
                    if w.resuming and w.alive:
                        self.claim_resumed(w, names)
                    if msg.get("own_applied") and w.alive:
                        self.reconcile(w, names)
                    if w.restore_names and msg.get("own_applied") and w.alive:
                        for name in w.restore_names:
                            if (self.owner.get(name) == w.wid and name in self.checkpoints
                                    and name not in self.migrating):
                                self.adopt_from_checkpoint(name, w.wid, "restore")
                            self.restore.discard(name)
                        w.restore_names = []
                    now_m = time.monotonic()
                    comp = frozenset(names)
                    if comp != w.comp:
                        w.comp, w.comp_since = comp, now_m
                    if msg.get("step_ms") is not None:
                        w.step_ms = float(msg["step_ms"])
                        self.observe_load(w, now_m)
                    # Before it applies its start-up ownership a worker still
                    # holds every entity of the world file.
                    # A copy being dropped is a known duplicate (duplicate_adopt).
                    dup = sorted(n for n in names
                                 if msg.get("own_applied", True)
                                 and self.owner.get(n) not in (None, w.wid) and n not in self.migrating
                                 and not self.being_dropped(w, n))
                    self.track_duplicates(w, dup, t_world)
                    w.last_ents = names
                    w.reported = True
                    w.t_ms = t_world
                    if w.aligning:
                        self.end_alignment(w)
                    w.pace = msg.get("pace", 0.0)
                    if isinstance(msg.get("faults"), dict):
                        w.faults = {str(k): int(v) for k, v in msg["faults"].items()
                                    if isinstance(v, (int, float))}
                    for name, e in msg["ents"].items():
                        if self.owner.get(name) == w.wid:
                            # Only finite values: a NaN stored here would go
                            # to every other worker as a ghost pose.
                            p, v = finite_vec(e.get("p")), finite_vec(e.get("v"))
                            if p is not None:
                                self.pos[name] = p
                            if v is not None:
                                self.vel[name] = v
                            yaw = e.get("yaw")
                            if isinstance(yaw, (int, float)) and math.isfinite(yaw):
                                self.yaw[name] = yaw
                    if (self.placement == "balanced" and msg.get("own_applied") and w.alive
                            and not w.resuming and not self.stopping):
                        self.track_missing(w, names)
                    if "replicas" in msg:
                        self.replicas[w.wid] = set(msg["replicas"])
                    self.push_gates()
                    for name, c in (msg.get("contacts") or {}).items():
                        if c:
                            self.event(ev="contact", worker=w.wid, name=name, t_ms=w.t_ms, contacts=c)
                elif t == "busy":
                    w.busy = bool(msg.get("on"))
                    if not w.busy:
                        w.catching_up = True
                    self.push_gates()
                elif t == "fencing":
                    self.event(ev="fencing_self", worker=w.wid, why=msg.get("why"))
                    if w.alive:
                        w.alive = False
                        self.event(ev="worker_dead", worker=w.wid, last_t_ms=w.t_ms, reason="self-fencing")
                    self.start_fence(w, "self-fencing", self_wait_s=130.0 if msg.get("gdb") else 5.0)
                elif t == "hold_ack":
                    w.hold_acked = True
                elif t == "ctl_exit":
                    self.event(ev="ctl_exit", worker=w.wid, name=msg.get("name"),
                               acked=msg.get("acked"), steps=msg.get("steps"),
                               ms=round(msg.get("ms", 0.0), 1))
                elif t == "exported":
                    self.on_exported(w, msg)
                elif t == "adopted":
                    self.on_adopted(w, msg)
                elif t == "lost":
                    self.on_lost(w, msg)
                elif t == "prebuilt" and msg.get("error"):
                    # The checkpoint did not import there (Webots refused it):
                    # no replica, and no retry until a newer checkpoint.
                    self.prebuild_inflight.pop(w.wid, None)
                    cp = self.checkpoints.get(msg["name"])
                    self.prebuild_failed[(w.wid, msg["name"])] = (cp[0] if cp is not None else None,
                                                                  time.monotonic())
                    self.event(ev="prebuild_failed", name=msg["name"], worker=w.wid, err=msg.get("error"),
                               checkpoint_t_ms=cp[0] if cp is not None else None,
                               remember_s=self.args.refusal_memory_s)
                    self.remember_refusal(w, msg["name"], "checkpoint")
                    self.cancel_moves_to(w.wid, msg["name"], "prebuild refused")
                elif t == "prebuilt":
                    self.prebuild_inflight.pop(w.wid, None)
                    self.replicas.setdefault(w.wid, set()).add(msg["name"])
                    self.forget_refusals(w.wid, msg["name"])  # it imported the body after all
                    self.event(ev="prebuild_done", name=msg["name"], worker=w.wid,
                               import_ms=round(msg.get("import_ms", 0.0), 1),
                               busy_ms=round(msg.get("busy_ms", 0.0), 1))
                elif t == "checkpoint":
                    for name, wbt in msg["states"].items():
                        # Only the owner's copy is the body; another worker's
                        # (a start-up seed) only fills a gap.
                        m = self.migrating.get(name)
                        if (self.owner.get(name) == w.wid or name not in self.checkpoints
                                or (m is not None and m["dst"] == w.wid)):
                            self.store_checkpoint(name, w.world(msg["t_ms"]), wbt, w, "checkpoint")
        except (ConnectionError, ValueError, KeyError, TypeError, asyncio.TimeoutError) as e:
            # ValueError: bad JSON, or a line over the stream limit.
            self.event(ev="link_error", worker=w.wid if w else None, err=f"{type(e).__name__}: {e}")
        finally:
            self.links -= 1
            if writer in self.observers:
                self.observers.remove(writer)
            if w is None or self.workers.get(w.wid) is not w or not w.alive:
                pass
            elif self.stopping:
                # A planned exit: the worker is on a lease hold, waiting for
                # the restarted coordinator. Its link closing as this process
                # ends is no death, and a held worker is never fenced.
                pass
            else:
                w.alive = False
                self.event(ev="worker_disconnected", worker=w.wid, last_t_ms=w.t_ms)
                self.start_fence(w, "disconnected")

    async def control_loop(self):
        last_ghost = last_cp = last_report = 0.0
        last_min_t, last_min_wall = None, None
        drives_sent = set()
        seek_sent, last_seek = {}, 0.0
        last_prebuild = 0.0
        last_lease = 0.0
        last_balance = 0.0
        last_deferred = 0.0
        last_save = time.monotonic()
        patrol_dir = {}
        while True:
            await asyncio.sleep(0.02)
            now = time.monotonic()
            self.loop_tick = now
            self.reap()
            self.adopt_unhosted(now)
            if self.deferred and now - last_deferred >= 0.25:
                last_deferred = now
                self.retry_deferred()
            self.expire_adopts(now)
            self.progress_migrations()
            self.push_gates(tick=True)
            self.track_world_hold()
            if now - last_lease >= 0.5:
                last_lease = now
                self.send_leases()
            if now - last_prebuild >= 0.25:
                last_prebuild = now
                self.schedule_prebuilds(now)
                self.broadcast_world()
            if (self.placement == "balanced" and not self.migrating and not self.stopping
                    and now - last_balance >= self.args.balance_s):
                last_balance = now
                self.balance_round(now)
            if not self.migrating and not self.stopping:
                self.start_next_handoff(now)
            if self.args.state_file and now - last_save >= self.args.state_save_s:
                last_save = now
                self.save_state_soon()
            if now - last_ghost >= self.args.ghost_s:
                last_ghost = now
                for w in self.live():
                    items = {n: [kind_of(n)[0], p] for n, p in self.pos.items()
                             if self.owner.get(n) != w.wid and not n.startswith("NM_PLAY_")}
                    w.send({"type": "ghosts", "items": items})
            if now - last_cp >= self.args.checkpoint_s:
                last_cp = now
                for w in self.live():
                    w.send({"type": "checkpoint"})
            # Scenario drives (test only): name -> [[start_s, stop_s, vx, vy], ...]
            for name, windows in self.cfg.get("drives", {}).items():
                if windows and not isinstance(windows[0], list):
                    windows = [windows]
                el = now - self.t0
                owner = self.workers.get(self.owner.get(name))
                active = next((i for i, (a, b, _x, _y) in enumerate(windows) if a <= el < b), None)
                key = (name, self.owner.get(name), active)
                if key in drives_sent or owner is None or name in self.migrating:
                    continue
                drives_sent.add(key)
                v = None if active is None else [windows[active][2], windows[active][3]]
                owner.send({"type": "drive", "name": name, "v": v})
                self.event(ev="drive", name=name, worker=owner.wid, active=active is not None, v=v)
            # Patrols (test only): name -> [start_s, stop_s, axis, lo, hi, speed]:
            # move along x (axis 0) or y (1) between lo and hi, turning at
            # each end, so a body crosses a cell boundary again and again.
            for name, (start, stop, axis, lo, hi, speed) in self.cfg.get("patrols", {}).items():
                owner = self.workers.get(self.owner.get(name))
                if owner is None or name in self.migrating or name not in self.pos:
                    continue
                el = now - self.t0
                d = patrol_dir.get(name, 1.0)
                if start <= el < stop:
                    p = self.pos[name][int(axis)]
                    if p <= lo:
                        d = 1.0
                    elif p >= hi:
                        d = -1.0
                    patrol_dir[name] = d
                    v = [0.0, 0.0]
                    v[int(axis)] = d * speed
                else:
                    v = None
                if seek_sent.get(name) != (owner.wid, v):
                    seek_sent[name] = (owner.wid, v)
                    owner.send({"type": "drive", "name": name, "v": v})
                    self.event(ev="patrol", name=name, worker=owner.wid, v=v)
            # Seek drives (test only): name -> (start_s, stop_s, target, speed).
            # Re-aimed at the target's current position every 0.5 s, so two
            # robots on different workers are brought together.
            if now - last_seek >= 0.5:
                last_seek = now
                el = now - self.t0
                for name, (start, stop, target, speed) in self.cfg.get("seeks", {}).items():
                    owner = self.workers.get(self.owner.get(name))
                    if owner is None or name in self.migrating:
                        continue
                    v = None
                    if start <= el < stop and name in self.pos and target in self.pos:
                        dx = self.pos[target][0] - self.pos[name][0]
                        dy = self.pos[target][1] - self.pos[name][1]
                        d = math.hypot(dx, dy)
                        v = [round(speed * dx / d, 3), round(speed * dy / d, 3)] if d > 0.15 else [0.0, 0.0]
                    if seek_sent.get(name) != (owner.wid, v):
                        seek_sent[name] = (owner.wid, v)
                        owner.send({"type": "drive", "name": name, "v": v})
                        self.event(ev="seek", name=name, worker=owner.wid, target=target, v=v)
            if now - last_report >= self.args.report_s:
                last_report = now
                live = self.live()
                if live:
                    min_t = min(w.t_ms for w in ([x for x in live if not x.aligning] or live))
                    world_pace = None
                    if last_min_t is not None and now > last_min_wall:
                        world_pace = (min_t - last_min_t) / 1000.0 / (now - last_min_wall)
                    last_min_t, last_min_wall = min_t, now
                    self.world_t_ms, self.world_pace = min_t, world_pace
                    line = self.pacer.line(now) if self.pace_on else None
                    self.event(ev="report", world_t_ms=min_t,
                               world_pace=round(world_pace, 4) if world_pace is not None else None,
                               wall_debt_ms=round(line - min_t, 1) if line is not None else None,
                               workers={w.wid: {"t_ms": w.t_ms, "pace": round(w.pace, 4), "host": w.host,
                                                "arch": w.arch, "step_ms": w.step_ms, "mode": w.mode,
                                                "cost_ms": self.cost_on(w.wid),
                                                "predicted_ms": (self.last_plan.predicted_ms.get(w.wid)
                                                                 if self.last_plan else None),
                                                "owns": sorted(n for n, o in self.owner.items() if o == w.wid)}
                                        for w in self.workers.values() if w.alive},
                               pos={n: [round(c, 3) for c in p] for n, p in self.pos.items()
                                    if not n.startswith("NM_PLAY_")},
                               world_hold={"max_ms": round(self.hold_max_ms, 1),
                                           "total_ms": round(self.hold_total_ms, 1),
                                           "count": self.hold_count},
                               lagging={w.wid: round(min_t - w.t_ms, 1) for w in live
                                        if w.busy or w.catching_up})


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    ap.add_argument("--config", required=True)
    ap.add_argument("--listen", default="0.0.0.0:47391")
    ap.add_argument("--window-ms", type=float, default=64.0)
    ap.add_argument("--dead-s", type=float, default=3.0)
    ap.add_argument("--busy-dead-s", type=float, default=30.0,
                    help="silence limit for a busy or still-starting worker")
    ap.add_argument("--ghost-s", type=float, default=0.064)
    ap.add_argument("--checkpoint-s", type=float, default=1.0)
    ap.add_argument("--report-s", type=float, default=5.0)
    ap.add_argument("--events", default="")
    ap.add_argument("--watch", default="", help="robots whose contacts the owner reports")
    ap.add_argument("--handoff", choices=("swap", "async", "hold"), default="swap",
                    help="swap: pre-build replicas on likely next owners and hand over by state; "
                         "async: no holds, import on handoff, a worker in a scene change leaves "
                         "the window; hold: hold both workers at a common time (original protocol)")
    ap.add_argument("--prebuild-band-m", type=float, default=0.75)
    ap.add_argument("--prebuild-horizon-s", type=float, default=3.0)
    # Removing a runtime-imported robot was followed by a worker hang in hb5
    # (R2025a), like ghost removal before; R2027a fixed node removal.
    ap.add_argument("--replica-ttl-s", type=float, default=-1.0,
                    help="drop replicas unused for this long; 0 keeps them; negative (default): "
                         "120 s on workers that remove nodes safely (R2027a), keep on R2025a")
    ap.add_argument("--replica-cost", type=float, default=1.0,
                    help="share of a body's cost a parked replica adds to its worker's load "
                         "(the 14 December soak measured about 1 for parked flies)")
    # A swap teleports the body (into the garage on the source, out of it on
    # the destination). For the 240-joint worm that left ODE's LCP solver
    # stuck in the next step in 3 of 15 swaps (gdb: dLCP::solve1 in
    # dWorldStep); export and import never did.
    ap.add_argument("--import-handoff", default="CELEGANS",
                    help="regex of bodies handed over by export/import, not by swap ('' for none)")
    ap.add_argument("--fence", action=argparse.BooleanOptionalAction, default=True,
                    help="stop a dead worker's Webots (kill, or its lease) before re-creating "
                         "its bodies; --no-fence is for control trials only")
    ap.add_argument("--max-lag-ms", type=float, default=500.0,
                    help="sim-time lag after which a catching-up worker rejoins the window; also the "
                         "most the paced world catches up on real time in a burst")
    ap.add_argument("--pace", choices=("auto", "wall"), default="auto",
                    help="wall: cap every gate by real time; auto: whenever a live worker does not run "
                         "Webots in real-time mode (a fast worker is never run without the cap)")
    ap.add_argument("--pace-debt-ms", type=float, default=None,
                    help="most sim time the paced world makes up at full speed after a stall; it gives up "
                         "the rest (default: --max-lag-ms)")
    ap.add_argument("--refusal-memory-s", type=float, default=900.0,
                    help="a worker that refused to import a body is not offered that body again (planner, "
                         "handoffs, prebuilds, retries) for this long, unless its Webots restarts or the "
                         "body's node type changes")
    ap.add_argument("--missing-grace-s", type=float, default=10.0,
                    help="a body its owner has not reported for this long, with nothing in flight, is lost "
                         "and re-created")
    ap.add_argument("--align-ms", type=float, default=10000.0,
                    help="a worker joining more than this behind the world clock (a restarted "
                         "Webots) gets a clock offset instead of holding the world back")
    ap.add_argument("--placement", choices=("balanced", "static"), default="balanced",
                    help="balanced: islands placed by balancer.py; static: the config's cell map "
                         "(the prototype trials)")
    ap.add_argument("--balance-s", type=float, default=2.0, help="seconds between balancing rounds")
    ap.add_argument("--target-ttl-s", type=float, default=60.0,
                    help="a planned move not carried out by then is planned again")
    ap.add_argument("--prebuild-wait-s", type=float, default=10.0,
                    help="how long a planned move waits for its replica before export/import")
    ap.add_argument("--observe-settle-s", type=float, default=10.0,
                    help="a worker's step time is learnt only once its bodies are unchanged this long")
    ap.add_argument("--startup-grace-s", type=float, default=120.0,
                    help="bodies whose worker has not connected by then are imported elsewhere")
    ap.add_argument("--adopt-timeout-s", type=float, default=120.0)
    ap.add_argument("--dup-grace-s", type=float, default=2.0,
                    help="a body reported by a worker other than its owner for this long is resolved: "
                         "the second copy is dropped, or the only copy becomes the owner's")
    ap.add_argument("--migrate-timeout-s", type=float, default=60.0,
                    help="a handoff whose source has not exported the body by then is aborted "
                         "(the body stays with the source)")
    ap.add_argument("--status-listen", default="127.0.0.1:47393",
                    help="HTTP status endpoint (/status, /metrics, /healthz); '' disables it")
    ap.add_argument("--state-file", default="",
                    help="owner map, checkpoints and balancer state, saved for restarts")
    ap.add_argument("--state-save-s", type=float, default=2.0,
                    help="seconds between state writes (skipped when nothing changed)")
    ap.add_argument("--state-fsync-s", type=float, default=30.0,
                    help="periodic state writes are fsynced at most this often; the write on exit "
                         "always is")
    ap.add_argument("--exit-hold-s", type=float, default=30.0,
                    help="lease hold sent to the workers on SIGTERM, so they wait for the restarted "
                         "coordinator instead of fencing themselves; 0: no hold (workers fence)")
    ap.add_argument("--exit-hold-ack-s", type=float, default=3.0,
                    help="on SIGTERM, how long to wait for every held worker to acknowledge the "
                         "hold before exiting (a worker that has not read it fences itself)")
    ap.add_argument("--exit-drain-s", type=float, default=15.0,
                    help="on SIGTERM, how long to wait for handoffs in flight before the hold")
    ap.add_argument("--max-links", type=int, default=64,
                    help="open worker and observer connections accepted at once")
    ap.add_argument("--hello-timeout-s", type=float, default=10.0,
                    help="a new connection must name itself (hello or observe) within this")
    return ap


def validate_args(args: argparse.Namespace) -> None:
    """Bodies of a worker that never reconnects are adopted elsewhere after
    the start-up grace; by then a held worker must have fenced itself."""
    if args.pace_debt_ms is not None and not args.pace_debt_ms > 0:
        raise SystemExit(f"--pace-debt-ms must be above 0, not {args.pace_debt_ms:g}")
    if not args.refusal_memory_s >= REFUSAL_MEMORY_MIN_S:
        raise SystemExit(f"--refusal-memory-s must be at least {REFUSAL_MEMORY_MIN_S:g} "
                         f"(a handoff round trip), not {args.refusal_memory_s:g}")
    if args.exit_hold_s > 0 and args.startup_grace_s <= args.exit_hold_s + args.busy_dead_s:
        raise SystemExit(f"--startup-grace-s ({args.startup_grace_s:g}) must exceed --exit-hold-s "
                         f"({args.exit_hold_s:g}) plus --busy-dead-s ({args.busy_dead_s:g})")


async def main() -> None:
    args = build_parser().parse_args()
    validate_args(args)
    with open(args.config) as f:
        cfg = json.load(f)
    c = Coordinator(cfg, args)
    h, p = args.listen.rsplit(":", 1)
    # Checkpoint lines carry whole exported robots (tens of KiB each).
    server = await asyncio.start_server(c.handle, h, int(p), limit=1 << 24)
    servers = [server]
    if args.status_listen:
        sh, sp = args.status_listen.rsplit(":", 1)
        servers.append(await asyncio.start_server(c.handle_http, sh, int(sp), limit=1 << 14))
    c.event(ev="listening", addr=args.listen, status=args.status_listen, placement=args.placement,
            initial_owner=cfg["initial_owner"])
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(sig, stop.set)
    control = asyncio.ensure_future(c.control_loop())
    stopper = asyncio.ensure_future(stop.wait())
    await asyncio.wait({control, stopper}, return_when=asyncio.FIRST_COMPLETED)
    if stop.is_set() and not control.done():
        await c.prepare_exit()  # the control loop keeps handoffs moving meanwhile
    # Whatever ends this process, it fences nobody on the way out: asyncio.run
    # cancels the open worker links below, and a held worker must survive
    # that. Without a hold the workers fence themselves (their lease).
    c.stopping = True
    control.cancel()
    stopper.cancel()
    for srv in servers:
        srv.close()
    if args.state_file:
        if c.save_task is not None and not c.save_task.done():
            await asyncio.wait({c.save_task}, timeout=10.0)
        c.save_state_now()
    c.event(ev="stopped", reason="signal" if stop.is_set() else "control loop ended")
    if control.done() and not control.cancelled() and control.exception() is not None:
        raise control.exception()


if __name__ == "__main__":
    asyncio.run(main())
