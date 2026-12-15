# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Host and engine facts for the distributed-physics worker agent.

Pure functions with no Webots import, so they are unit-tested outside Webots
(scripts/dphys/tests/test_runtime.py):

- which Webots release runs this worker (from WEBOTS_HOME or the controller
  library's location), and whether removing a runtime-imported ghost Solid
  is safe on it;
- the worker's architecture, CPUs and memory as its cgroup sees them;
- a small exponentially weighted mean for the step-time report;
- the lease hold that lets a worker outlive a planned coordinator restart,
  and the messages still readable from a link that has just failed;
- the guards of the worker's main loop: finite poses only (a NaN written
  to a ghost floods Webots' log), rate-limited error lines, and the
  real-time ceiling of a worker in Webots' fast mode that no coordinator
  paces;
- the wait at the clock gate, with the heartbeat that keeps a waiting
  worker from looking silent (``gate_wait``).
"""

from __future__ import annotations

import json
import math
import os
import platform
import re
import time
from dataclasses import dataclass, field

# Webots R2025a segfaulted on the step after a supervisor removed a
# runtime-imported Solid whose fields it, or another supervisor, had set in
# the same step. Upstream #7080 (drop a removed node's queued field sets) and
# #7023 (purge the controller's pose cache on removal) are first in R2027a.
FIRST_SAFE_REMOVAL = (2027, "a")
GHOST_REMOVAL_MODES = ("auto", "remove", "park")
_RELEASE = re.compile(r"R(\d{4})([a-z])")


def parse_release(version: str | None) -> tuple[int, str] | None:
    """(year, revision letter) of a Webots version string such as "R2027a" or
    "R2027a revision 1"; None if the string names no release."""
    if not version:
        return None
    match = _RELEASE.search(version)
    return (int(match.group(1)), match.group(2)) if match else None


def removal_safe(version: str | None) -> bool:
    """True if this Webots release removes runtime-imported nodes safely."""
    release = parse_release(version)
    return release is not None and release >= FIRST_SAFE_REMOVAL


def webots_version(env: dict[str, str] | None = None, controller_file: str | None = None) -> str:
    """The release of the Webots running this controller, e.g. "R2027a"; ""
    if unknown.

    Webots exports WEBOTS_VERSION to MATLAB controllers only, so for a Python
    controller the release comes from resources/version.txt: under
    WEBOTS_HOME when set, else next to the controller library this process
    imported (WEBOTS_HOME/lib/controller/python/controller/__init__.py).
    """
    env = os.environ if env is None else env
    if parse_release(env.get("WEBOTS_VERSION")):
        return env["WEBOTS_VERSION"].strip()
    homes = []
    if env.get("WEBOTS_HOME"):
        homes.append(env["WEBOTS_HOME"])
    if controller_file:
        homes.append(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
            os.path.dirname(os.path.realpath(controller_file)))))))
    for home in homes:
        text = _read(os.path.join(home, "resources", "version.txt"))
        if text and parse_release(text):
            return text.splitlines()[0].strip()
    return ""


def resolve_ghost_removal(mode: str | None, version: str | None) -> bool:
    """Whether the agent removes unused ghosts (True) or parks them (False).

    remove: always remove; park: always park (the R2025a workaround); auto:
    remove on releases known to be safe, park on any other or unknown one.
    """
    mode = (mode or "auto").strip().lower()
    if mode not in GHOST_REMOVAL_MODES:
        raise ValueError(f"NM_DPHYS_GHOST_REMOVAL must be one of {GHOST_REMOVAL_MODES}, not {mode!r}")
    if mode == "remove":
        return True
    if mode == "park":
        return False
    return removal_safe(version)


def normalise_arch(machine: str | None = None) -> str:
    """amd64 or arm64 for the two worker architectures; anything else as is."""
    m = (machine if machine is not None else platform.machine()).lower()
    if m in ("x86_64", "amd64", "x64"):
        return "amd64"
    if m in ("aarch64", "arm64", "armv8l"):
        return "arm64"
    return m


def _read(path: str) -> str | None:
    try:
        with open(path, encoding="utf-8") as f:
            return f.read().strip()
    except OSError:
        return None


def cgroup_cpu_limit(cpu_max: str | None) -> float | None:
    """CPUs allowed by a cgroup v2 cpu.max line ("max 100000" or "200000 100000")."""
    if not cpu_max:
        return None
    parts = cpu_max.split()
    if len(parts) != 2 or parts[0] == "max":
        return None
    try:
        quota, period = float(parts[0]), float(parts[1])
    except ValueError:
        return None
    return quota / period if quota > 0 and period > 0 else None


def available_cpus(root: str = "/sys/fs/cgroup") -> float:
    """CPUs this process may use: its affinity, capped by its cgroup quota."""
    try:
        cpus = float(len(os.sched_getaffinity(0)))
    except (AttributeError, OSError):
        cpus = float(os.cpu_count() or 1)
    limit = cgroup_cpu_limit(_read(os.path.join(root, "cpu.max")))
    return round(min(cpus, limit), 2) if limit else cpus


def available_memory_mb(root: str = "/sys/fs/cgroup", meminfo: str = "/proc/meminfo") -> int:
    """Memory this process may use: MemTotal, capped by its cgroup memory.max."""
    total = None
    text = _read(meminfo) or ""
    match = re.search(r"^MemTotal:\s+(\d+) kB", text, re.M)
    if match:
        total = int(match.group(1)) // 1024
    limit_text = _read(os.path.join(root, "memory.max"))
    limit = int(limit_text) // (1024 * 1024) if limit_text and limit_text.isdigit() else None
    values = [v for v in (total, limit) if v]
    return min(values) if values else 0


@dataclass
class Ewma:
    """Exponentially weighted mean; the first sample sets it."""

    alpha: float = 0.1
    value: float | None = field(default=None)

    def update(self, sample: float) -> float:
        self.value = sample if self.value is None else self.value + self.alpha * (sample - self.value)
        return self.value


# A hold never lasts longer than this, whatever the coordinator asks.
MAX_HOLD_S = 300.0


@dataclass
class LeaseHold:
    """A planned coordinator restart, as one worker sees it.

    Before a coordinator exits on purpose it sends ``{"type": "hold", "s": H}``
    once no handoff is in flight. For H seconds the worker then neither fences
    itself when the link drops or goes silent, nor runs past its last clock
    gate: the world waits at its gates, as one world, until a coordinator
    (the restarted one, which reloads its state file) answers again. The
    first lease on a later connection ends the hold. If none comes in time
    the lease rules apply again and the worker fences itself, so a
    coordinator that never returns still cannot leave bodies running twice.
    """

    until: float = 0.0
    generation: int = -1  # link connection the hold was asked on

    def start(self, seconds: float, generation: int, now: float) -> bool:
        if not seconds or seconds <= 0:
            return False
        self.until = now + min(float(seconds), MAX_HOLD_S)
        self.generation = generation
        return True

    def active(self, now: float) -> bool:
        return now < self.until

    def on_lease(self, generation: int) -> bool:
        """A lease on a later connection ends the hold; True if it did."""
        if self.until and generation != self.generation:
            self.until = 0.0
            return True
        return False


def salvage(sock, buf: bytes = b"", limit: int = 64) -> tuple[list[dict], bytes]:
    """The complete messages still readable from a link that has just failed,
    and the bytes left over.

    A coordinator that exits with worker reports unread resets its links.
    The reset can surface on this side's next send, before this side has
    read what the coordinator sent last (its lease hold). Linux still hands
    over queued data before it reports the reset, so read until it runs out.
    """
    try:
        sock.setblocking(False)
    except OSError:
        return [], buf
    for _ in range(limit):
        try:
            chunk = sock.recv(1 << 20)
        except OSError:  # BlockingIOError: nothing more; anything else: gone
            break
        if not chunk:
            break
        buf += chunk
    out = []
    while b"\n" in buf:
        line, buf = buf.split(b"\n", 1)
        if line.strip():
            try:
                out.append(json.loads(line))
            except ValueError:
                continue
    return out, buf


# Webots' simulation modes (Supervisor.SIMULATION_MODE_*), as the worker
# names its mode in its hello.
SIMULATION_MODES = {0: "pause", 1: "realtime", 2: "fast"}


def mode_name(mode: int | None) -> str:
    return SIMULATION_MODES.get(mode, "unknown") if mode is not None else "unknown"


def finite_vec(values, size: int = 3) -> list[float] | None:
    """The first ``size`` values as floats if they are all finite, else None.

    Webots answers a pose query on an invalid node, and a body whose physics
    blew up, with NaN. Such a value is never written to a ghost (Webots logs
    every NaN set, about 15 lines/s per worker in the 15 December soak) nor
    reported to the coordinator."""
    try:
        out = [float(v) for v in list(values)[:size]]
    except (TypeError, ValueError):
        return None
    if len(out) < size or not all(math.isfinite(v) for v in out):
        return None
    return out


@dataclass
class RateLimit:
    """At most one line per key every ``interval_s``; the lines held back
    in between are counted and reported with the next one."""

    interval_s: float = 10.0
    last: dict[str, float] = field(default_factory=dict)
    held: dict[str, int] = field(default_factory=dict)

    def allow(self, key: str, now: float) -> int | None:
        """None to stay quiet; else how many lines were held back since the
        last one for this key."""
        if now - self.last.get(key, -math.inf) < self.interval_s:
            self.held[key] = self.held.get(key, 0) + 1
            return None
        self.last[key] = now
        return self.held.pop(key, 0)


@dataclass
class RealTimeGuard:
    """The real-time ceiling of a worker in Webots' fast mode.

    A coordinator that paces the world sends each worker a wall cap with its
    clock gate, so nothing runs ahead of real time. When none does (no
    coordinator yet, the link lost without a lease, a gate released after a
    silence, or a coordinator too old to pace), the worker paces itself: a
    step from sim time t to t + step may start only once t + step <= the
    line, which advances one sim ms per wall ms from where the guard was
    anchored. A worker that fell behind the line (a stall) catches up as
    fast as it can, by at most ``max_debt_ms``: further behind, the line is
    moved back to it, so a long stall is never made up in a burst.
    """

    max_debt_ms: float = 500.0
    anchor_sim_ms: float | None = None
    anchor_wall: float = 0.0

    def reset(self) -> None:
        self.anchor_sim_ms = None

    def line(self, now: float) -> float | None:
        if self.anchor_sim_ms is None:
            return None
        return self.anchor_sim_ms + (now - self.anchor_wall) * 1000.0

    def wait_s(self, sim_ms: float, step_ms: float, now: float) -> float:
        """Seconds to wait before a step of ``step_ms`` from ``sim_ms``."""
        line = self.line(now)
        if line is None or line - sim_ms > self.max_debt_ms:
            # First use, or too far behind: (re)anchor where the worker is,
            # or max_debt_ms ahead of it.
            ahead = 0.0 if line is None else self.max_debt_ms
            self.anchor_sim_ms, self.anchor_wall = sim_ms + ahead, now
            line = sim_ms + ahead
        return max(0.0, (sim_ms + step_ms - line) / 1000.0)


SELF_PACE_MIN_S = 1e-4  # waits shorter than this are not worth a poll


def self_pace(guard: RealTimeGuard, sim_ms: float, step_ms: float, clock, paced, wait) -> float:
    """Fast mode with no coordinator capping the world: block until a step of
    ``step_ms`` from ``sim_ms`` no longer runs ahead of the wall clock.

    ``paced()`` says whether a coordinator's wall cap (or a lease hold)
    bounds the worker instead: then the guard is reset and nothing waits. It
    is asked again after every wait, as a cap may arrive meanwhile.
    ``wait(s)`` blocks for up to s seconds (polling the link); ``clock()`` is
    the monotonic clock. Returns the seconds waited."""
    if paced():
        guard.reset()
        return 0.0
    waited = 0.0
    while True:
        need = guard.wait_s(sim_ms, step_ms, clock())
        if need <= SELF_PACE_MIN_S:
            # Done, to within float rounding: a wait that short would only
            # spin.
            return waited
        t0 = clock()
        wait(min(need, 0.05))
        waited += clock() - t0
        if paced():
            guard.reset()
            return waited


# The coordinator protocol a worker speaks (see PROTOCOL in coordinator.py).
PROTOCOL = 2


@dataclass
class Gate:
    """The clock gate a worker holds, from the coordinator's messages.

    gate_ms: a step may start only while sim time < gate_ms (inf: no gate).
    cap_ms: the wall cap within it, when the coordinator paces the world
    (fast mode): a step that starts below it ends at or before real time.
    paced: the gate in force carries such a cap. proto: the protocol the
    coordinator announced in its leases; an older one gets no import-error
    replies (it would resend the refused import for ever)."""

    gate_ms: float = math.inf
    cap_ms: float = math.inf
    paced: bool = False
    proto: int = 1

    def new_link(self) -> None:
        """A new connection: nothing is known of this coordinator yet."""
        self.paced = False
        self.proto = 1

    def on_gate(self, msg: dict) -> None:
        self.gate_ms = float(msg["t_ms"])
        cap = msg.get("cap_ms")
        self.paced = cap is not None
        self.cap_ms = float(cap) if cap is not None else math.inf

    def on_lease(self, msg: dict) -> None:
        try:
            self.proto = int(msg.get("proto") or 1)
        except (TypeError, ValueError):
            self.proto = 1

    def release(self) -> None:
        """A silent coordinator (no fencing): the worker runs free."""
        self.gate_ms = math.inf

    def blocks(self, sim_ms: float) -> bool:
        return sim_ms >= self.gate_ms

    def scene_step_ok(self, sim_ms: float) -> bool:
        """A scene change may take its one step past the clock gate, never
        past the wall cap."""
        return sim_ms < self.cap_ms

    def coordinator_paces(self, connected: bool) -> bool:
        return connected and self.paced and self.gate_ms != math.inf

    def reports_errors(self) -> bool:
        """The coordinator handles adopted/prebuilt replies with an error."""
        return self.proto >= PROTOCOL


# Gate heartbeat. The coordinator declares a worker dead after its host's
# dead_s of silence. A worker waiting at its clock gate has nothing to
# report, since its clock does not move until the gate does. Until now only
# its replies to the coordinator's checkpoint requests (every
# --checkpoint-s, 1 s by default) kept it from looking silent, so a world
# held up for dead_s by one stalled worker could take healthy waiters with
# it whenever that period was not well under dead_s. A waiting worker
# therefore says that it is waiting, {"type": "gate_wait"}, whenever it has
# sent nothing for GATE_HEARTBEAT_S (or a quarter of its lease's dead_s, if
# that is shorter).
#
# Only wait_at_gate sends it, on the agent's main thread, between two of
# Webots' steps and between two coordinator messages. A worker blocked
# inside Webots (in a step, or in a call such as a checkpoint's
# exportString, because webots-bin is frozen) sends nothing and is declared
# dead as before. Never send it from a thread (the lease watchdog or any
# other): a thread keeps running while Webots is frozen, and would keep a
# frozen worker looking alive.
#
# Every coordinator, including those older than this message, counts any
# message from a worker as a sign of life and ignores types it does not
# know, so it is sent whatever protocol the coordinator announced.
GATE_HEARTBEAT_S = 0.25
GATE_POLL_S = 0.05  # how long one wait at the gate polls the link
GATE_RELEASE_S = 2.0  # fencing off: a coordinator silent this long releases the gate


def gate_heartbeat_s(dead_s) -> float:
    """Seconds between a waiting worker's gate_wait messages, for its
    lease's dead_s (None before the first lease)."""
    try:
        limit = float(dead_s)
    except (TypeError, ValueError):
        return GATE_HEARTBEAT_S
    if not math.isfinite(limit) or limit <= 0:
        return GATE_HEARTBEAT_S
    return min(GATE_HEARTBEAT_S, limit / 4.0)


def wait_at_gate(gate: Gate, sim_ms: float, link, lease: dict, holding, scene_change, handle,
                 clock=time.monotonic, sleep=time.sleep, log=None) -> str:
    """Block at the clock gate, so Webots waits, until the coordinator lets
    the worker past it.

    ``link`` is the agent's coordinator link: connected(), ensure(),
    poll(timeout) (the messages that arrived), send(msg), and last_rx and
    last_tx, the monotonic times of the last message received and sent.
    ``lease`` holds the lease's "fence" and "dead_s". ``holding()``: a lease
    hold is on (a planned coordinator restart), so the worker waits at its
    gate, reconnecting, even with no link. ``scene_change()``: a scene change
    is pending, and it needs one step. ``handle(msg)`` applies one
    coordinator message; a gate message moves the gate.

    While it waits, connected, the worker sends gate_wait whenever it has
    sent nothing for gate_heartbeat_s (see "Gate heartbeat" above).

    Returns why the wait ended: "open" (the gate does not block, or the link
    is gone with no hold, and the worker runs free), "scene" (a scene change
    takes its one step past the window gate; never past the wall cap) or
    "released" (fencing off, and the coordinator silent for GATE_RELEASE_S).
    """
    while (link.connected() or holding()) and gate.blocks(sim_ms):
        if not link.connected():
            link.ensure()
            if not link.connected():
                sleep(GATE_POLL_S)
            continue
        if clock() - link.last_tx >= gate_heartbeat_s(lease.get("dead_s")):
            link.send({"type": "gate_wait"})
        for msg in link.poll(GATE_POLL_S):
            handle(msg)
        if scene_change() and gate.scene_step_ok(sim_ms):
            # A scene change needs one step to take effect, and a busy worker
            # must take that step to finish: waiting at the gate here would
            # hold it busy until the other workers' gates move, and when they
            # are busy too the whole world stops. The overshoot is a single
            # agent step per change. The wall cap is never overshot: it moves
            # with the wall clock alone, so waiting for it stops nothing.
            return "scene"
        if not lease.get("fence") and clock() - link.last_rx > GATE_RELEASE_S:
            if log is not None:
                log(f"coordinator silent for {GATE_RELEASE_S:g} s; releasing the clock gate")
            gate.release()
            return "released"
    return "open"


def import_last(children, wbt: str):
    """Import a node at the end of an MF field (Webots' root children): the
    new node, or None if Webots refused the import, which then adds nothing.

    The new node is told by its id, not by the child count: Webots numbers
    nodes in creation order, so a node this import created has a higher id
    than the field's last child had before it. A count could be fooled by
    another supervisor in the same Webots removing a node meanwhile, and
    getMFNode(-1) would then answer an older node."""
    before = children.getMFNode(-1) if children.getCount() > 0 else None
    last_id = before.getId() if before is not None else -1
    children.importMFNodeFromString(-1, wbt)
    if children.getCount() <= 0:
        return None
    node = children.getMFNode(-1)
    if node is None or node.getId() <= last_id:
        return None
    return node
