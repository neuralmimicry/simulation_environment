# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Distributed-physics worker agent.

One runs as the supervisor of every Webots physics worker. Each worker loads
the same world file, so static scenery has identical node IDs everywhere,
but simulates only the entities (robots and loose props) the coordinator
assigns to it. The agent:

- reports the sim time, wall pace and the pose and velocity of every owned
  entity to the coordinator;
- keeps the worker inside the coordinator's clock window (gate), blocking
  its own step so Webots waits;
- holds a lease from the coordinator: once connected, a worker that loses
  the coordinator, or whose Webots stops stepping, kills its own Webots
  before the coordinator could re-create its bodies elsewhere (fencing);
- hands entities over: ``release`` exports the node, including its hidden
  joint positions and body velocities, and removes it; ``adopt`` imports it;
- shows other workers' robots as ghost avatars: static capsules with a
  bounding object, so sonars, distance sensors and cameras still see them.
  An unused ghost is removed on Webots R2027a or later and parked below the
  floor on older releases (NM_DPHYS_GHOST_REMOVAL=auto|remove|park);
- registers its architecture, CPUs, memory and calibrated step rate
  (NM_DPHYS_STEP_RATE, from calibration/calibrate_worker.sh), and reports
  the wall time its steps take, for the coordinator's load balancer;
- applies test drives and reports robot-to-robot contacts for the trials;
- names its Webots mode in its hello. In fast mode it runs as fast as it
  can up to the coordinator's wall cap (sent with each gate), so it catches
  up after a stall and never runs ahead of real time; with no coordinator
  cap it paces itself to real time (dphys_runtime.RealTimeGuard);
- never owns a node it cannot see: an import Webots refuses is reported
  (``adopted`` with an error) instead of taking the root's last node, and a
  body whose node handle goes invalid is dropped and reported (``lost``),
  not polled; ghosts are never given a non-finite position, and such
  errors are logged at most once per NM_DPHYS_LOG_EVERY_S (default 10 s)
  per body, with counts in the state reports (``faults``).

Protocol: JSON lines over TCP (NM_DPHYS_COORD=host:port).
"""

import collections
import json
import math
import os
import re
import select
import signal
import socket
import subprocess
import sys
import threading
import time

import controller as webots_controller
from controller import Supervisor

import dphys_runtime

sup = Supervisor()
basic = int(sup.getBasicTimeStep())
agent_step = basic * max(1, int(os.environ.get("NM_DPHYS_AGENT_STEP_MULT", "4")))
worker = os.environ.get("NM_DPHYS_WORKER", "w0")
coord_addr = os.environ.get("NM_DPHYS_COORD", "")
# The host name the coordinator's host policies and fencing use. Inside a
# container gethostname() is the container's, so the unit passes the host's.
host = os.environ.get("NM_DPHYS_HOST") or socket.gethostname()
root_children = sup.getRoot().getField("children")
ROBOT_PREFIX = "AARNN_"
PROP_DEFS = [d for d in os.environ.get("NM_DPHYS_PROP_DEFS", "").split(",") if d]
WEBOTS_VERSION = dphys_runtime.webots_version(controller_file=webots_controller.__file__)
# Ghost removal (see dphys_runtime): parked on R2025a, whose removal of a
# runtime-imported Solid crashed the next step; removed where that is fixed.
GHOST_REMOVAL = dphys_runtime.resolve_ghost_removal(os.environ.get("NM_DPHYS_GHOST_REMOVAL"),
                                                    WEBOTS_VERSION)
ARCH = dphys_runtime.normalise_arch()
CPUS = dphys_runtime.available_cpus()
MEM_MB = dphys_runtime.available_memory_mb()
try:
    STEP_RATE = float(os.environ.get("NM_DPHYS_STEP_RATE", "") or 0.0) or None
except ValueError:
    STEP_RATE = None
# Webots' simulation mode: in fast mode the agent paces the world (above).
MODE = dphys_runtime.mode_name(sup.simulationGetMode())
FAST = MODE == "fast"
GHOST_STYLE = {
    "nao": (0.16, 0.34, "0.9 0.5 0.1"),
    "fly": (0.02, 0.02, "0.2 0.2 0.2"),
    "worm": (0.02, 0.10, "0.8 0.7 0.6"),
    "fish": (0.03, 0.12, "0.3 0.5 0.8"),
    "prop": (0.06, 0.06, "0.6 0.6 0.6"),
}


_trace_path = os.environ.get("NM_DPHYS_TRACE")
_trace = open(_trace_path, "a", buffering=1) if _trace_path else None


def trace(msg):
    """Flushed per-line trace that survives a Webots crash."""
    if _trace is not None:
        _trace.write(f"{time.time():.3f} {msg}\n")


def log(msg):
    print(f"[nm_dphys {worker}] {msg}", flush=True)


# Errors that can repeat every step (a lost node, a NaN pose) are logged at
# most once per key and interval, with the count held back; the 15 December
# soak's workers logged about 150 lines/s of Webots errors from polling a
# node that was gone, and the log handling cost much of the main thread.
_quiet = dphys_runtime.RateLimit(float(os.environ.get("NM_DPHYS_LOG_EVERY_S", "10") or 10))
faults = collections.Counter()  # reported to the coordinator with each state


def log_limited(key, msg):
    held = _quiet.allow(key, time.monotonic())
    if held is not None:
        log(msg + (f" ({held} more since the last such line)" if held else ""))


def entity_name(node):
    """Name of a top-level entity node, or None for scenery."""
    try:
        d = node.getDef()
    except Exception:
        d = ""
    if d and d in PROP_DEFS:
        return d
    f = node.getField("name")
    if f is None:
        return None
    try:
        n = f.getSFString()
    except Exception:
        return None
    return n if n.startswith(ROBOT_PREFIX) else None


def scan_entities():
    found = {}
    for i in range(root_children.getCount()):
        node = root_children.getMFNode(i)
        name = entity_name(node)
        if name:
            found[name] = node
    return found


def import_root(wbt):
    """Append a node to the root's children: the new node, or None if
    Webots refused the import (a PROTO the world does not declare
    IMPORTABLE, a syntax error). Webots then adds nothing, and
    getMFNode(-1) would answer the root's previous last node (scenery, a
    ghost, this agent's own robot): in the 15 December soak every restore
    of a renamed fly PROTO failed that way, and the worker took the wrong
    node for the fly, then polled it after it was gone. The new node is told
    by its id (dphys_runtime.import_last)."""
    return dphys_runtime.import_last(root_children, wbt)


# Lease (fencing). The coordinator declares a worker dead after dead_s of
# silence (busy_dead_s while it is busy or starting) and re-creates its
# bodies elsewhere. The agent applies the same limits, minus a margin, to
# the coordinator's messages: when they stop arriving, because the link is
# cut or because this Webots hung inside a step, it kills its own Webots
# first. A watchdog thread does this, as the main thread may be blocked in
# Webots. Leases carry the limits; with "fence": false (control trials) the
# old behaviour applies and a silent coordinator releases the clock gate.
lease = {"fence": False, "dead_s": None, "busy_dead_s": 30.0, "margin_s": 0.5,
         "busy": False, "reported": False}
_fencing = threading.Lock()
# A planned coordinator restart suspends the lease (dphys_runtime.LeaseHold).
hold = dphys_runtime.LeaseHold()


def dump_backtrace(pid, why):
    gdb = os.environ.get("NM_DPHYS_GDB")
    out_dir = os.environ.get("NM_DPHYS_TRACE_DIR") or os.path.dirname(_trace_path or "") or "."
    if not gdb:
        return
    path = os.path.join(out_dir, f"{worker}.gdb.{int(time.time())}.txt")
    try:
        with open(path, "w") as f:
            f.write(f"# {why}\n")
            f.flush()
            subprocess.run([gdb, "-q", "-batch", "-p", str(pid), "-ex", "set pagination off",
                            "-ex", "info threads", "-ex", "thread apply all bt 40"],
                           stdout=f, stderr=subprocess.STDOUT, timeout=120)
        trace(f"backtrace {path}")
    except Exception as e:  # never let diagnostics stop the fence
        trace(f"backtrace failed {e}")


def fence_self(why):
    """Stop this worker's Webots for good (it no longer holds the lease)."""
    if not _fencing.acquire(blocking=False):
        return
    webots_pid = os.getppid()
    trace(f"fence self: {why}")
    log(f"FENCE: {why}; killing this worker's Webots (pid {webots_pid})")
    # Tell the coordinator, so it waits for this fence (and the backtrace)
    # instead of killing the debugger with the worker.
    try:
        if link.sock is not None:
            os.write(link.sock.fileno(), (json.dumps(
                {"type": "fencing", "why": why, "gdb": bool(os.environ.get("NM_DPHYS_GDB"))})
                + "\n").encode())
    except OSError:
        pass
    dump_backtrace(webots_pid, why)
    try:
        os.kill(webots_pid, signal.SIGKILL)
    except OSError:
        pass
    os._exit(3)


def lease_watchdog():
    while True:
        time.sleep(0.1)
        if not (lease["fence"] and lease["dead_s"] and link.ever):
            continue
        if hold.active(time.monotonic()):
            continue
        limit = (lease["dead_s"] if (lease["reported"] and not lease["busy"])
                 else lease["busy_dead_s"]) - lease["margin_s"]
        silent = time.monotonic() - link.last_rx
        if silent > limit:
            fence_self(f"lease expired: no coordinator message for {silent:.1f} s "
                       f"(limit {limit:.1f} s, busy={lease['busy']})")


class Link:
    def __init__(self, addr):
        self.addr = addr
        self.sock = None
        self.buf = b""
        self.last_rx = 0.0
        self.next_try = 0.0
        self.ever = False  # connected once: from then on the lease applies
        self.generation = 0  # connections made so far

    def connected(self):
        return self.sock is not None

    def ensure(self):
        if self.sock or not self.addr or time.monotonic() < self.next_try:
            return
        h, p = self.addr.rsplit(":", 1)
        try:
            s = socket.create_connection((h, int(p)), timeout=1.0)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.setblocking(False)
            self.sock = s
            self.generation += 1
            self.last_rx = time.monotonic()
            clock_gate.new_link()  # no wall cap, no protocol known until this coordinator says
            # The coordinator fences a dead worker by these: Webots is this
            # agent's parent, and the launcher gives each worker its own
            # process group.
            self.send({"type": "hello", "worker": worker, "host": host, "basic_ms": basic,
                       "agent_ms": agent_step, "pid": os.getpid(), "webots_pid": os.getppid(),
                       "pgid": os.getpgid(0), "slurm_job": os.environ.get("SLURM_JOB_ID"),
                       "arch": ARCH, "cores": CPUS, "mem_mb": MEM_MB, "step_rate": STEP_RATE,
                       "webots": WEBOTS_VERSION, "ghost_removal": GHOST_REMOVAL,
                       "world_host": world_host, "mode": MODE, "proto": dphys_runtime.PROTOCOL,
                       # A worker that has applied an ownership before is
                       # resuming (its coordinator restarted): it keeps its
                       # bodies rather than restoring them from checkpoints.
                       "own_applied": _own_applied, "t_ms": sup.getTime() * 1000.0})
            self.ever = True
            log(f"connected to coordinator {self.addr}")
        except OSError:
            self.next_try = time.monotonic() + 1.0

    def drop(self, why):
        if self.sock:
            # The coordinator's last messages may still be unread: a planned
            # exit resets the link, and the reset can surface on a send
            # before the hold that preceded it was read. Without this a held
            # worker fenced itself (w6, 14 December soak).
            msgs, self.buf = dphys_runtime.salvage(self.sock, self.buf)
            for msg in msgs:
                if msg.get("type") == "hold":
                    start_hold(msg, ack=False)
                elif msg.get("type") == "fenced":
                    fence_self("the coordinator has declared this worker dead")
        holding = hold.active(time.monotonic())
        if self.sock and lease["fence"] and not holding:
            fence_self(f"coordinator link lost ({why})")
        if self.sock:
            log(f"coordinator link lost ({why}); "
                + ("holding at the clock gate for the coordinator's restart" if holding else "running free"))
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None
        self.buf = b""
        self.next_try = time.monotonic() + 1.0

    def send(self, msg):
        if not self.sock:
            return
        if msg.get("type") == "busy":
            lease["busy"] = bool(msg.get("on"))
        elif msg.get("type") == "state":
            lease["reported"] = True
        data = (json.dumps(msg, separators=(",", ":")) + "\n").encode()
        try:
            self.sock.setblocking(True)
            self.sock.sendall(data)
            self.sock.setblocking(False)
        except OSError as e:
            self.drop(e)

    def poll(self, timeout):
        if not self.sock:
            return []
        try:
            r, _, _ = select.select([self.sock], [], [], timeout)
        except (OSError, ValueError) as e:
            self.drop(e)
            return []
        if not r:
            return []
        try:
            chunk = self.sock.recv(1 << 20)
        except BlockingIOError:
            return []
        except OSError as e:
            self.drop(e)
            return []
        if not chunk:
            self.drop("closed")
            return []
        self.last_rx = time.monotonic()
        self.buf += chunk
        out = []
        while b"\n" in self.buf:
            line, self.buf = self.buf.split(b"\n", 1)
            if line.strip():
                out.append(json.loads(line))
        return out


link = Link(coord_addr)
threading.Thread(target=lease_watchdog, name="lease", daemon=True).start()
owned = scan_entities()
# Each owned node's id when it was taken: a handle whose id no longer
# matches (or is -1) names a node that is gone, and is dropped, not polled.
owned_ids = {name: node.getId() for name, node in owned.items()}
# The world file's own copy of every body, exported before the first step
# and before start-up placement removes any: the coordinator places a body
# again from it (adopt with source "default") when its checkpoint cannot be
# imported.
world_defaults = {}
for _name, _node in owned.items():
    try:
        world_defaults[_name] = _node.exportString()
    except Exception as _e:  # a body without a default is unhosted if its checkpoint fails
        log(f"no world default for {_name}: {_e}")
ghosts = {}
parked = set()
drives = {}
# The coordinator's clock gate, its wall cap (fast mode: a step may start
# only while sim time < cap_ms, in this worker's clock; inf when the
# coordinator does not pace the world) and the protocol it announced.
clock_gate = dphys_runtime.Gate()
rt_guard = dphys_runtime.RealTimeGuard(float(os.environ.get("NM_DPHYS_MAX_DEBT_MS", "500") or 500))
watch_contacts = set()
pending_own = None
# Scene-tree changes (imports, removals) are applied one per simulation step.
# On R2025a ghosts are never removed: removing a ghost Solid crashed Webots
# (segfault on the next step) in every handoff trial. There a ghost that is
# not needed is parked out of reach below the floor and reused later. R2027a
# fixed the crash (upstream #7080, #7023; scripts/dphys/ghost_repro), so
# there an unused ghost is removed (GHOST_REMOVAL). See
# docs/distributed-physics.md.
ops = collections.deque()
after_step = []
# Pre-built replicas: controller-less copies of bodies owned elsewhere, parked
# in a garage below the world. A handoff onto a replica sets its state (root
# pose, joint positions, body velocities) instead of importing a node.
replicas = {}  # name -> {"node", "layout", "controller"}
layouts = {}  # name -> body_layout of the owned node
GARAGE_Z = -60.0
garage_slots = {}
garage_built = False


def garage_slot(name, height=1.0):
    """Garage slot for a parked body, ``height`` above the garage floor.

    Bodies are parked at the height they had above the world's ground, so
    they land without a drop: a C. elegans body (240 joints) dropped 1 m on
    the garage floor left ODE's LCP solver stuck in the next step in `wp2`.
    """
    k = garage_slots.setdefault(name, len(garage_slots))
    return [-150.0 + 4.0 * (k % 50), -150.0 - 4.0 * (k // 50), GARAGE_Z + min(max(height, 0.0), 1.0) + 0.002]


def own_node(name, node):
    owned[name] = node
    owned_ids[name] = node.getId()


def drop_lost(name, why):
    """A body whose node this worker can no longer see: drop it, tell the
    coordinator (which re-creates it), never poll the handle again."""
    owned.pop(name, None)
    owned_ids.pop(name, None)
    layouts.pop(name, None)
    drives.pop(name, None)
    faults["lost_node"] += 1
    log_limited(f"lost:{name}", f"{name}: {why}; dropped and reported to the coordinator")
    link.send({"type": "lost", "name": name, "why": why})


def busy(on, why="", ms=None):
    msg = {"type": "busy", "on": on, "why": why}
    if ms is not None:
        msg["ms"] = ms
    link.send(msg)


def controller_field(node):
    try:
        return node.getField("controller")
    except Exception:
        return None


EXIT_TIMEOUT_S = float(os.environ.get("NM_DPHYS_EXIT_TIMEOUT_S", "5"))
CLEAN_EXIT = os.environ.get("NM_DPHYS_CLEAN_EXIT", "1") == "1"
CTL_DIR = os.environ.get("NM_DPHYS_CTL_DIR", "")


def _write_atomic(path, text):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        f.write(text + "\n")
    os.replace(tmp, path)


def _remove(*paths):
    for p in paths:
        try:
            os.remove(p)
        except OSError:
            pass


def stop_controller(name, node, cf, then):
    """Stop a robot's controller, then call ``then`` one step after it has gone.

    The controller is asked to exit by itself and acknowledges before it
    exits, so Webots never stops a running controller: setting the
    controller field to <none> under a running controller hung R2025a
    workers in 3 of 13 worm handoffs. The request is a file
    NM_DPHYS_CTL_DIR/<robot name>.exit holding a token; the controller
    answers in <robot name>.exit_ack (see nm_api_robot_controller). Files,
    not customData, because a PROTO such as the worm's keeps customData
    internal. A controller that does not answer in time is stopped through
    the field as before.
    """
    if not (CLEAN_EXIT and CTL_DIR):
        trace(f"controller stop {name} by field")
        cf.setSFString("<none>")
        after_step.append(then)
        return
    t0 = time.monotonic()
    base = os.path.join(CTL_DIR, name)
    token = f"{worker}:{name}:{sup.getTime():.3f}"
    _remove(base + ".exit_ack")
    _write_atomic(base + ".exit", token)
    trace(f"controller exit requested {name}")

    def check(steps=1):
        try:
            with open(base + ".exit_ack") as f:
                acked = f.read().strip() == token
        except OSError:
            acked = False
        if acked or time.monotonic() - t0 > EXIT_TIMEOUT_S:
            _remove(base + ".exit", base + ".exit_ack")
            ms = (time.monotonic() - t0) * 1000.0
            if acked:
                trace(f"controller exited {name} steps={steps} ms={ms:.0f}")
            else:
                trace(f"controller exit timeout {name} steps={steps}; stopping it by field")
                cf.setSFString("<none>")
            link.send({"type": "ctl_exit", "name": name, "acked": acked, "steps": steps, "ms": ms})
            after_step.append(then)  # one more step: the process has gone
        else:
            after_step.append(lambda: check(steps + 1))

    after_step.append(check)


def start_controller(node, ctrl):
    """Start ``ctrl`` on a robot whose controller is not running."""
    cf = controller_field(node)
    if cf.getSFString() == ctrl:
        # Left in place by a clean exit: the field already names it.
        node.restartController()
    else:
        cf.setSFString(ctrl)


# A parked replica still runs physics: a props-only worker spent 43 % of its
# CPU on an awake NAO replica (15 December profile). Where the engine has the
# Webots fork's supervisor call to pause a body's physics, a replica is
# paused while parked and resumed when it is taken over, before its
# velocities are set (resuming zeroes them). Elsewhere nothing changes.
# NM_DPHYS_PAUSE_REPLICAS=0 turns it off.
REPLICA_PAUSE = (os.environ.get("NM_DPHYS_PAUSE_REPLICAS", "1") != "0"
                 and hasattr(webots_controller.Node, "pausePhysics")
                 and hasattr(webots_controller.Node, "resumePhysics"))


def replica_physics(name, node, on):
    """Resume (on) or pause a replica's physics, if the engine can."""
    if not REPLICA_PAUSE:
        return
    try:
        node.resumePhysics() if on else node.pausePhysics()
    except Exception as e:
        log_limited(f"replica_physics:{name}", f"{name}: {'resume' if on else 'pause'} physics failed: {e}")


def park(name, node):
    """Move a body to its garage slot, out of reach of the world."""
    tf = node.getField("translation")
    slot = garage_slot(name, tf.getSFVec3f()[2])
    tf.setSFVec3f(slot)
    node.resetPhysics()
    replica_physics(name, node, False)


# Robots whose real controller starts only on the owning worker (the world
# loads them with no controller; see make_worker_world.py --keep-controller).
DEFERRED_CONTROLLERS = dict(a[len("--start="):].split(":", 1) for a in sys.argv[1:]
                            if a.startswith("--start=") and ":" in a)


_own_applied = False


def apply_ownership(names):
    """Remove every entity this worker does not own (start-up placement)."""
    global _own_applied
    _own_applied = True
    keep = set(names)
    for name in list(owned):
        if name not in keep:
            owned.pop(name).remove()
    started = []
    for name, ctrl in DEFERRED_CONTROLLERS.items():
        node = owned.get(name)
        cf = controller_field(node) if node is not None else None
        if cf is not None and cf.getSFString() == "<none>":
            cf.setSFString(ctrl)
            started.append(name)
            log(f"start controller {ctrl} for {name}")
    if started and link.connected():
        # Webots blocks the next step until the new controllers connect.
        t0 = time.monotonic()
        busy(True, "start controllers")
        after_step.append(lambda: busy(False, ms=(time.monotonic() - t0) * 1000.0))
    log(f"owns {sorted(owned)}")


def refuse_ghost(name, pos):
    """A ghost pose that is not finite is never written: Webots logs every
    NaN set (about 15 lines/s per worker in the 15 December soak)."""
    faults["ghost_nonfinite"] += 1
    log_limited(f"ghost:{name}", f"ghost {name}: non-finite position {pos} not written")


def set_ghost(name, kind, pos):
    p = dphys_runtime.finite_vec(pos)
    if p is None:
        refuse_ghost(name, pos)
        return
    node = ghosts.get(name)
    if node is None:
        r, h, colour = GHOST_STYLE.get(kind, GHOST_STYLE["prop"])
        geom = f"Capsule {{ radius {r} height {h} }}"
        node = import_root(
            f'DEF NMG_{name} Solid {{ name "NM_GHOST_{name}" translation {p[0]} {p[1]} {p[2]} '
            f"children [ Shape {{ appearance PBRAppearance {{ baseColor {colour} roughness 1 metalness 0 }} "
            f"geometry {geom} }} ] boundingObject {geom} }}",
        )
        if node is None:
            faults["ghost_import_failed"] += 1
            log_limited(f"ghost_import:{name}", f"ghost {name}: import refused")
            return
        ghosts[name] = node
    move_ghost(name, node, p)


PARK_Z = -100.0
# Agent steps taken, and the step in which each ghost's fields were last set:
# a ghost is removed only in a later step than any field set on it, so no
# queued set ever names a removed node (the R2025a crash; see GHOST_REMOVAL).
agent_steps = 0
ghost_touched = {}
wanted_ghosts = set()  # ghosts the coordinator's last ghost list asks for


def move_ghost(name, node, pos):
    p = dphys_runtime.finite_vec(pos)
    if p is None:
        refuse_ghost(name, pos)
        return
    parked.discard(name)
    ghost_touched[name] = agent_steps
    node.getField("translation").setSFVec3f(p)


def drop_ghost(name):
    """Retire a ghost: park it out of reach now, and remove it later.

    Parking takes effect in this step, so a body arriving where the ghost
    stood never meets it. With GHOST_REMOVAL the ghost is then removed by an
    ``unghost`` op in a later step (one scene-tree change per step); without
    it (R2025a) it stays parked and is reused when it is wanted again.
    """
    node = ghosts.get(name)
    if node is None:
        return
    if name not in parked:
        trace(f"park ghost {name}")
        tf = node.getField("translation")
        p = tf.getSFVec3f()
        tf.setSFVec3f([p[0], p[1], PARK_Z])
        parked.add(name)
        ghost_touched[name] = agent_steps
    if GHOST_REMOVAL and not any(op[0] == "unghost" and op[1] == name for op in ops):
        ops.append(("unghost", name))


def run_one_op():
    """Apply at most one scene-tree change; return True if one was applied."""
    deferred = []
    try:
        return _run_one_op(deferred)
    finally:
        ops.extend(deferred)


def _run_one_op(deferred):
    while ops:
        op = ops.popleft()
        kind, name = op[0], op[1]
        if kind == "ghost":
            if name in owned:
                continue
            if name in ghosts:
                set_ghost(name, op[2], op[3])
                continue
            trace(f"import ghost {name}")
            set_ghost(name, op[2], op[3])
            return True
        if kind == "unghost":
            # Still parked and unused when its turn comes (it may have been
            # wanted again), and untouched in this step.
            if name not in ghosts or name not in parked or name in wanted_ghosts:
                continue
            if ghost_touched.get(name, -1) >= agent_steps:
                deferred.append(op)
                continue
            trace(f"remove ghost {name}")
            ghosts.pop(name).remove()
            parked.discard(name)
            ghost_touched.pop(name, None)
            return True
        if kind == "garage":
            root_children.importMFNodeFromString(
                -1, f'DEF NM_DPHYS_GARAGE Solid {{ translation -50 -160 {GARAGE_Z - 0.5} '
                    f'name "nm_dphys_garage" boundingObject Box {{ size 240 60 1 }} }}')
            trace("import garage")
            return True
        if kind == "prebuild":
            msg = op[2]
            if name in owned or name in replicas:
                # Already here: answer at once so the coordinator's one
                # prebuild slot is not held.
                link.send({"type": "prebuilt", "name": name, "import_ms": 0.0, "busy_ms": 0.0})
                continue
            wbt = msg["wbt"]
            ctrl = None
            m = re.search(r'\n  controller "([^"]*)"', wbt)
            if m:
                ctrl = m.group(1)
                wbt = wbt[:m.start()] + '\n  controller "<none>"' + wbt[m.end():]
            mz = re.search(r'\n  translation \S+ \S+ (\S+)', wbt)
            try:
                height = float(mz.group(1)) if mz else 1.0
            except ValueError:
                height = 1.0
            slot = garage_slot(name, height)
            wbt = re.sub(r'\n  translation [^\n]+', f'\n  translation {slot[0]} {slot[1]} {slot[2]}',
                         wbt, count=1)
            wbt = "\n".join(l for l in wbt.split("\n")
                            if "hidden linearVelocity" not in l and "hidden angularVelocity" not in l)
            trace(f"import prebuild {name} {len(wbt)} bytes")
            busy(True, f"prebuild {name}")
            t0 = time.monotonic()
            node = import_root(wbt)
            imp = (time.monotonic() - t0) * 1000.0
            if node is None:
                faults["import_failed"] += 1
                trace(f"prebuild {name} refused")
                log_limited(f"import:{name}", f"prebuild {name}: Webots refused the import")
                busy(False, ms=imp)
                if clock_gate.reports_errors():
                    link.send({"type": "prebuilt", "name": name, "error": "import failed",
                               "import_ms": imp})
                # An older coordinator took any prebuilt for a replica, and
                # would swap onto one that is not there: it gets no answer,
                # and its prebuild slot expires.
                return True
            replicas[name] = {"node": node, "layout": None, "controller": ctrl}

            def reply(name=name, node=node, t0=t0, imp=imp):
                replicas[name]["layout"] = body_layout(node)
                replica_physics(name, node, False)
                ms = (time.monotonic() - t0) * 1000.0
                busy(False, ms=ms)
                link.send({"type": "prebuilt", "name": name, "import_ms": imp, "busy_ms": ms})

            after_step.append(reply)
            return True
        if kind == "swap_in":
            msg = op[2]
            r = replicas.pop(name, None)
            if r is None or name in owned:
                link.send({"type": "adopted", "name": name, "error": "no replica"})
                continue
            node = r["node"]
            trace(f"swap in {name}")
            busy(True, f"swap {name}")
            t_sim = sup.getTime() * 1000.0
            t0 = time.monotonic()
            layout = r["layout"] or body_layout(node)
            replica_physics(name, node, True)  # before apply_state sets its velocities
            apply_state(node, msg["state"], layout=layout)
            calls = (time.monotonic() - t0) * 1000.0
            own_node(name, node)
            layouts[name] = layout
            drop_ghost(name)

            def finish(name=name, node=node, msg=msg, t0=t0, calls=calls, t_sim=t_sim):
                ms = (time.monotonic() - t0) * 1000.0
                busy(False, ms=ms)
                link.send({"type": "adopted", "name": name, "t_ms": t_sim, "mode": "swap",
                           "pos": node.getPosition(), "import_ms": calls, "busy_ms": ms,
                           "tag": msg.get("tag")})

            def reply(node=node, ctrl=r["controller"], finish=finish):
                # The controller starts one step after the body moved in, so
                # the teleport and physics reset are not in the same step as
                # the controller's device setup. The worker stays busy
                # through that step, because Webots blocks it until the new
                # controller connects.
                if ctrl:
                    start_controller(node, ctrl)
                    after_step.append(finish)
                else:
                    finish()

            after_step.append(reply)
            return True
        if kind == "drop_replica":
            r = replicas.pop(name, None)
            if r is None:
                continue
            trace(f"remove replica {name}")
            r["node"].remove()
            return True
        if kind == "adopt":
            msg = op[2]
            if name in ghosts and name not in parked:
                drop_ghost(name)
                ops.appendleft(op)  # import on the next step
                return True
            if name in owned:
                # Already here (an import queued twice, or a handoff that
                # landed before a coordinator restart): say so, or the
                # coordinator waits for a reply that never comes.
                node = owned[name]
                link.send({"type": "adopted", "name": name, "t_ms": sup.getTime() * 1000.0,
                           "mode": "already", "pos": node.getPosition(), "import_ms": 0.0,
                           "busy_ms": 0.0, "tag": msg.get("tag")})
                continue
            stale = replicas.pop(name, None)
            if stale is not None:
                # A full import (recovery, or no swap) supersedes a parked
                # replica; two robots with one name would make Webots rename
                # the new one and its controller lose the fleet binding.
                trace(f"remove replica {name} before adopt")
                stale["node"].remove()
                ops.appendleft(op)  # import on the next step
                return True
            # A checkpoint, or (source "default") the world file's own copy.
            source = msg.get("source") or "checkpoint"
            wbt = world_defaults.get(name) if source == "default" else msg.get("wbt")
            if not wbt:
                link.send({"type": "adopted", "name": name, "mode": "import", "source": source,
                           "error": "no world default" if source == "default" else "nothing to import",
                           "tag": msg.get("tag")})
                continue
            trace(f"import adopt {name} {len(wbt)} bytes from {source}")
            # The import, and the controller start on the next step, block this
            # worker's Webots; the coordinator leaves it out of the clock window
            # meanwhile, so the rest of the world keeps stepping.
            link.send({"type": "busy", "on": True, "why": f"import {name}"})
            t_sim = sup.getTime() * 1000.0
            t0 = time.monotonic()
            node = import_root(wbt)
            imp = (time.monotonic() - t0) * 1000.0
            if node is None:
                # Nothing was created: say so, never take another node for it.
                faults["import_failed"] += 1
                trace(f"import adopt {name} refused")
                log_limited(f"import:{name}", f"import of {name} ({source}) refused by Webots")
                link.send({"type": "busy", "on": False, "ms": imp})
                if clock_gate.reports_errors():
                    link.send({"type": "adopted", "name": name, "mode": "import", "source": source,
                               "error": "import failed", "tag": msg.get("tag")})
                # An older coordinator answered the error by resending the
                # same import for ever: it gets no answer, and its adopt
                # times out.
                return True
            got = entity_name(node)
            if got != name:
                log_limited(f"rename:{name}", f"imported {name} is named {got!r} in this world")
            own_node(name, node)

            def reply(name=name, node=node, msg=msg, t0=t0, imp=imp, t_sim=t_sim):
                def finish():
                    busy_ms = (time.monotonic() - t0) * 1000.0
                    link.send({"type": "busy", "on": False, "ms": busy_ms})
                    link.send({"type": "adopted", "name": name, "t_ms": t_sim,
                               "pos": node.getPosition(), "import_ms": imp, "busy_ms": busy_ms,
                               "tag": msg.get("tag")})

                # A start-up seed checkpoint is exported before the body's
                # deferred controller starts, so it names no controller:
                # start it now, as apply_ownership would have. Webots blocks
                # the next step until the controller connects.
                ctrl = DEFERRED_CONTROLLERS.get(name)
                cf = controller_field(node)
                if ctrl and cf is not None and cf.getSFString() == "<none>":
                    cf.setSFString(ctrl)
                    log(f"start controller {ctrl} for imported {name}")
                    after_step.append(finish)
                else:
                    finish()

            after_step.append(reply)
            return True
    return False


def contact_points(node):
    return [tuple(cp.point) for cp in node.getContactPoints(True)]


def robot_contacts(name, cache):
    """Count contact points shared between this robot and other owned entities.

    A contact point's node_id names the robot's own solid, not the other
    body, so contacts are paired by location: a point that two entities
    report within 2 mm of each other is a contact between them. Only
    entities simulated in this worker can match, so every count is an exact,
    in-worker contact.
    """
    if name not in owned:
        return {}
    mine = cache.setdefault(name, contact_points(owned[name]))
    if not mine:
        return {}
    counts = {}
    for other, node in owned.items():
        if other == name:
            continue
        theirs = cache.setdefault(other, contact_points(node))
        n = sum(1 for a in mine if any(abs(a[0] - b[0]) < 2e-3 and abs(a[1] - b[1]) < 2e-3
                                        and abs(a[2] - b[2]) < 2e-3 for b in theirs))
        if n:
            counts[other] = n
    return counts


# Body state transfer: a handoff onto a pre-built replica sets the root pose,
# every joint position and every body velocity instead of importing a node.
JOINT_AXES = {"HingeJoint": 1, "SliderJoint": 1, "Hinge2Joint": 2, "BallJoint": 3}
PARAM_FIELDS = ("jointParameters", "jointParameters2", "jointParameters3")
GROUPING = {"Group", "Transform", "Pose", "Solid", "Robot", "Charger"}


def _field(node, name):
    try:
        return node.getBaseNodeField(name) if node.isProto() else node.getField(name)
    except Exception:
        return None


def body_layout(node):
    """Joints (node, axes) and Solids of a body, in a fixed depth-first order."""
    joints, solids = [], []

    def walk(n):
        if n is None:
            return
        base = n.getBaseTypeName()
        if base in JOINT_AXES:
            joints.append((n, JOINT_AXES[base]))
            ep = _field(n, "endPoint")
            if ep is not None:
                walk(ep.getSFNode())
            return
        if base not in GROUPING:
            return
        if base in ("Solid", "Robot", "Charger"):
            solids.append(n)
        ch = _field(n, "children")
        if ch is not None:
            for i in range(ch.getCount()):
                walk(ch.getMFNode(i))

    walk(node)
    return joints, solids


def joint_positions(joints):
    out = []
    for jn, axes in joints:
        row = []
        for k in range(axes):
            pf = _field(jn, PARAM_FIELDS[k])
            params = pf.getSFNode() if pf is not None else None
            f = _field(params, "position") if params is not None else None
            row.append(f.getSFFloat() if f is not None else None)
        out.append(row)
    return out


def capture_state(node, layout=None):
    joints, solids = layout or body_layout(node)
    return {"t": node.getField("translation").getSFVec3f(),
            "r": node.getField("rotation").getSFRotation(),
            "j": joint_positions(joints),
            "v": [s.getVelocity() for s in solids]}


def apply_state(node, state, offset=(0.0, 0.0, 0.0), layout=None):
    joints, solids = layout or body_layout(node)
    t = state["t"]
    node.getField("translation").setSFVec3f([t[0] + offset[0], t[1] + offset[1], t[2] + offset[2]])
    node.getField("rotation").setSFRotation(state["r"])
    node.resetPhysics()
    for (jn, _axes), row in zip(joints, state["j"]):
        for k, pos in enumerate(row):
            if pos is not None and math.isfinite(pos):
                jn.setJointPosition(pos, k + 1)
    for sn, vel in zip(solids, state["v"]):
        sn.setVelocity(safe_velocity(vel))
    return len(joints), len(solids)


MAX_LIN_V = float(os.environ.get("NM_DPHYS_MAX_LIN_V", "5.0"))  # m/s
MAX_ANG_V = float(os.environ.get("NM_DPHYS_MAX_ANG_V", "60.0"))  # rad/s


def safe_velocity(vel):
    """A body velocity that cannot destabilise ODE: no NaN or infinity, and
    linear and angular parts limited to what the robots can reach. ODE's
    LCP solver never returned from a step after a worm swap in `wp` (gdb:
    dLCP::solve1 inside dWorldStep)."""
    if not vel or len(vel) < 6 or not all(math.isfinite(c) for c in vel):
        return [0.0] * 6

    def cap(v, limit):
        n = math.sqrt(sum(c * c for c in v))
        return list(v) if n <= limit else [c * limit / n for c in v]

    return cap(vel[:3], MAX_LIN_V) + cap(vel[3:6], MAX_ANG_V)


ownership_path = os.environ.get("NM_DPHYS_OWNERSHIP_FILE")
world_host = os.environ.get("NM_DPHYS_WORLD_HOST", "0") == "1"
_own_epoch = [0, None]


def write_ownership(msg):
    """Publish ownership for other supervisors in this Webots (the ecology).

    owned: bodies this worker simulates; entities: every body's owner, pose
    and heading from the coordinator. epoch changes when owned changes.
    """
    if not ownership_path or not _own_applied or pending_own is not None:
        return  # before start-up placement this worker still holds everything
    mine = sorted(owned)
    if mine != _own_epoch[1]:
        _own_epoch[0] += 1
        _own_epoch[1] = mine
    pos, yaw = msg.get("pos", {}), msg.get("yaw", {})
    for name, node in owned.items():
        p = dphys_runtime.finite_vec(node.getPosition())
        if p is not None:
            pos[name] = p
    doc = {"worker": worker, "world_host": world_host, "epoch": _own_epoch[0],
           "t_ms": sup.getTime() * 1000.0, "owned": mine,
           "entities": {n: {"owner": o, "p": pos.get(n), "yaw": yaw.get(n)}
                        for n, o in msg.get("owners", {}).items()}}
    tmp = ownership_path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(doc, f, separators=(",", ":"))
    os.replace(tmp, ownership_path)


def start_hold(msg, ack=True):
    """A planned coordinator restart: hold, and say so. The coordinator waits
    for the answer before it exits, so its exit cannot overtake the hold."""
    if not hold.start(msg.get("s", 0), link.generation, time.monotonic()):
        return False
    log(f"lease hold for {float(msg['s']):.0f} s: the coordinator is restarting")
    if ack:
        link.send({"type": "hold_ack", "s": float(msg["s"])})
    return True


def handle(msg):
    global pending_own
    kind = msg.get("type")
    if kind == "own":
        pending_own = msg["names"]
    elif kind == "lease":
        for k in ("fence", "dead_s", "busy_dead_s", "margin_s"):
            if k in msg:
                lease[k] = msg[k]
        clock_gate.on_lease(msg)
        if hold.on_lease(link.generation):
            log("coordinator is back; lease hold over")
    elif kind == "hold":
        start_hold(msg)
    elif kind == "fenced":
        fence_self("the coordinator has declared this worker dead")
    elif kind == "gate":
        # A paced world's gate carries the wall cap (fast mode); none: the
        # world is not paced, and a fast worker paces itself (pace_alone).
        clock_gate.on_gate(msg)
    elif kind == "release" and msg.get("mode") == "swap":
        # Hand over by state: keep this copy as a parked replica.
        name = msg["name"]
        node = owned.pop(name, None)
        if node is None:
            link.send({"type": "exported", "name": name, "error": "not owned", "tag": msg.get("tag")})
            return
        t0 = time.monotonic()
        layout = layouts.pop(name, None) or body_layout(node)
        drives.pop(name, None)
        trace(f"release swap {name}")
        cf = controller_field(node)
        ctrl = cf.getSFString() if cf is not None else None
        busy(True, f"release {name}")
        t1 = time.monotonic()
        replicas[name] = {"node": node, "layout": layout, "controller": ctrl}

        def hand_over(name=name, node=node, t1=t1, layout=layout, tag=msg.get("tag")):
            # The destination starts its swap only once this worker is free
            # again. Each side blocks its own Webots for one or two agent
            # steps (a controller stop or start alone is 100-200 ms); done
            # in turn, one worker is always stepping, so the world never
            # stops for both. The body is absent for that one step.
            # The state is taken here, after the controller has gone, so the
            # destination continues from the body as it is now.
            t2 = time.monotonic()
            st = capture_state(node, layout)
            pos, vel = node.getPosition(), node.getVelocity()
            t_cap = sup.getTime() * 1000.0
            export_ms = (time.monotonic() - t2) * 1000.0
            park(name, node)

            def done():
                busy(False, ms=(time.monotonic() - t1) * 1000.0)
                link.send({"type": "exported", "name": name, "state": st, "t_ms": t_cap,
                           "pos": pos, "vel": vel, "export_ms": export_ms, "tag": tag})

            after_step.append(done)

        if cf is not None and ctrl and ctrl != "<none>":
            # Stop the controller first and move the body away a step after
            # it has gone, so a controller change and a teleport never share
            # a step.
            stop_controller(name, node, cf, hand_over)
        else:
            hand_over()
    elif kind == "release":
        name = msg["name"]
        node = owned.pop(name, None)
        if node is None:
            link.send({"type": "exported", "name": name, "error": "not owned", "tag": msg.get("tag")})
            return
        drives.pop(name, None)
        tag = msg.get("tag")

        def export_remove(name=name, node=node, tag=tag):
            t0 = time.monotonic()
            wbt = node.exportString()
            pos, vel = node.getPosition(), node.getVelocity()
            trace(f"release {name} {len(wbt)} bytes")
            node.remove()
            link.send({"type": "exported", "name": name, "wbt": wbt, "t_ms": sup.getTime() * 1000.0,
                       "pos": pos, "vel": vel, "export_ms": (time.monotonic() - t0) * 1000.0,
                       "tag": tag})

        # Export and import (no replica, no teleport): the path for bodies
        # whose state swap stalled ODE (the worm). The controller still
        # exits by itself first; the exported node keeps its controller
        # field, so the import on the destination starts it again.
        cf = controller_field(node)
        ctrl = cf.getSFString() if cf is not None else None
        if tag == "async" and cf is not None and ctrl and ctrl != "<none>":
            t1 = time.monotonic()
            busy(True, f"release {name}")

            def then(export_remove=export_remove, t1=t1):
                export_remove()
                busy(False, ms=(time.monotonic() - t1) * 1000.0)

            stop_controller(name, node, cf, then)
        else:
            export_remove()
    elif kind == "adopt":
        trace(f"queue adopt {msg['name']}")
        ops.append(("adopt", msg["name"], msg))
    elif kind in ("prebuild", "swap_in", "drop_replica"):
        trace(f"queue {kind} {msg['name']}")
        ops.append((kind, msg["name"], msg))
    elif kind == "checkpoint":
        out = {}
        for name in msg.get("names", list(owned)):
            if name in owned:
                out[name] = owned[name].exportString()
        link.send({"type": "checkpoint", "t_ms": sup.getTime() * 1000.0, "states": out})
    elif kind == "ghosts":
        queued = {op[1] for op in ops if op[0] in ("ghost", "adopt")}
        wanted_ghosts.clear()
        wanted_ghosts.update(n for n in msg["items"] if n not in owned)
        for name, (gkind, pos) in msg["items"].items():
            if name in owned or name in queued:
                continue
            if dphys_runtime.finite_vec(pos) is None:
                refuse_ghost(name, pos)
                continue
            node = ghosts.get(name)
            if node is None:
                ops.append(("ghost", name, gkind, pos))
            else:
                move_ghost(name, node, pos)
        for name in list(ghosts):
            if name not in msg["items"]:
                drop_ghost(name)
    elif kind == "drive":
        log(f"drive {msg['name']} v={msg.get('v')} owned={msg['name'] in owned}")
        if msg.get("v") is None:
            drives.pop(msg["name"], None)
        else:
            drives[msg["name"]] = msg["v"]
    elif kind == "watch_contacts":
        watch_contacts.clear()
        watch_contacts.update(msg.get("names", []))
    elif kind == "world":
        write_ownership(msg)
    elif kind == "quit":
        sup.simulationQuit(0)


static_own = os.environ.get("NM_DPHYS_OWN")
if static_own is not None:
    pending_own = [n for n in static_own.split(",") if n]
selftest = [n for n in os.environ.get("NM_DPHYS_SELFTEST", "").split(",") if n]
selftest_mode = os.environ.get("NM_DPHYS_SELFTEST_MODE", "reimport")


def timed_steps(n):
    out = []
    for _ in range(n):
        t0 = time.monotonic()
        sup.step(agent_step)
        out.append(round((time.monotonic() - t0) * 1000.0, 1))
    return out


if selftest and selftest_mode == "swap":
    # State transfer fidelity: copy a live body's state onto a replica 3 m away.
    if pending_own is not None:
        apply_ownership(pending_own)
        pending_own = None
    timed_steps(40)
    for name in selftest:
        orig = owned[name]
        wbt = orig.exportString()
        wbt = re.sub(r'\n  controller "[^"]*"', '\n  controller "<none>"', wbt, count=1)
        root_children.importMFNodeFromString(-1, wbt)
        rep = root_children.getMFNode(-1)
        timed_steps(2)
        lo, lr = body_layout(orig), body_layout(rep)
        j1 = joint_positions(lo[0])
        timed_steps(10)
        t0 = time.monotonic()
        st = capture_state(orig, lo)
        cap = (time.monotonic() - t0) * 1000.0
        live = sum(1 for a_, b_ in zip(j1, st["j"]) for x, y in zip(a_, b_)
                   if x is not None and y is not None and abs(x - y) > 1e-6)
        t0 = time.monotonic()
        nj, ns = apply_state(rep, st, offset=(3.0, 0.0, 0.0), layout=lr)
        app = (time.monotonic() - t0) * 1000.0
        t0 = time.monotonic()
        sup.step(basic)
        step_ms = (time.monotonic() - t0) * 1000.0
        devs = []
        for a_, b_ in zip(lo[1], lr[1]):
            pa, pb = a_.getPosition(), b_.getPosition()
            devs.append(((pa[0] + 3.0 - pb[0]) ** 2 + (pa[1] - pb[1]) ** 2 + (pa[2] - pb[2]) ** 2) ** 0.5)
        res = {"name": name, "joints": nj, "solids": ns, "solids_rep": len(lr[1]),
               "joint_fields_changed_in_10_steps": live, "capture_ms": round(cap, 2),
               "apply_ms": round(app, 2), "step_after_apply_ms": round(step_ms, 1),
               "max_dev_mm": round(max(devs) * 1000.0, 2) if devs else None,
               "mean_dev_mm": round(sum(devs) / len(devs) * 1000.0, 2) if devs else None}
        log("SWAP " + json.dumps(res))
        rep.remove()
        timed_steps(3)
    sup.simulationQuit(0)
if selftest and selftest_mode == "swapparts":
    # Which part of a state transfer is expensive? Replica imported 3 m away.
    if pending_own is not None:
        apply_ownership(pending_own)
        pending_own = None
    timed_steps(40)
    for name in selftest:
        orig = owned[name]
        wbt = orig.exportString()
        wbt = re.sub(r'\n  controller "[^"]*"', '\n  controller "<none>"', wbt, count=1)
        m = re.search(r'\n  translation ([-0-9.e]+) ([-0-9.e]+) ([-0-9.e]+)', wbt)
        if m:
            wbt = wbt[:m.start()] + f'\n  translation {float(m.group(1)) + 3.0} {m.group(2)} {m.group(3)}' + wbt[m.end():]
        root_children.importMFNodeFromString(-1, wbt)
        rep = root_children.getMFNode(-1)
        timed_steps(5)
        lo, lr = body_layout(orig), body_layout(rep)
        res = {"name": name, "joints": len(lo[0]), "solids": len(lo[1])}
        for part in ("root", "velocities", "joints_set", "joint_fields", "reset_physics"):
            st = capture_state(orig, lo)
            t0 = time.monotonic()
            if part == "root":
                t = st["t"]
                rep.getField("translation").setSFVec3f([t[0] + 3.0, t[1], t[2]])
                rep.getField("rotation").setSFRotation(st["r"])
            elif part == "velocities":
                for sn, vel in zip(lr[1], st["v"]):
                    sn.setVelocity(vel)
            elif part == "joints_set":
                for (jn, _a), row in zip(lr[0], st["j"]):
                    for k, pos in enumerate(row):
                        if pos is not None:
                            jn.setJointPosition(pos, k + 1)
            elif part == "joint_fields":
                for (jn, axes), row in zip(lr[0], st["j"]):
                    for k, pos in enumerate(row):
                        pf = _field(jn, PARAM_FIELDS[k])
                        params = pf.getSFNode() if pf is not None else None
                        f = _field(params, "position") if params is not None else None
                        if f is not None and pos is not None:
                            f.setSFFloat(pos)
            elif part == "reset_physics":
                rep.resetPhysics()
            call = (time.monotonic() - t0) * 1000.0
            t0 = time.monotonic()
            sup.step(basic)
            res[part] = {"calls_ms": round(call, 1), "step_ms": round((time.monotonic() - t0) * 1000.0, 1)}
            timed_steps(2)
        devs = []
        st = capture_state(orig, lo)
        apply_state(rep, st, offset=(3.0, 0.0, 0.0), layout=lr)
        sup.step(basic)
        for a_, b_ in zip(lo[1], lr[1]):
            pa, pb = a_.getPosition(), b_.getPosition()
            devs.append(((pa[0] + 3.0 - pb[0]) ** 2 + (pa[1] - pb[1]) ** 2 + (pa[2] - pb[2]) ** 2) ** 0.5)
        res["max_dev_mm"] = round(max(devs) * 1000.0, 2) if devs else None
        res["mean_dev_mm"] = round(sum(devs) / len(devs) * 1000.0, 2) if devs else None
        log("PARTS " + json.dumps(res))
        rep.remove()
        timed_steps(3)
    sup.simulationQuit(0)
if selftest and selftest_mode == "cost":
    # Handoff cost breakdown per entity: node build versus controller start.
    if pending_own is not None:
        apply_ownership(pending_own)
        pending_own = None
    timed_steps(30)
    for name in selftest:
        node = owned.pop(name)
        wbt = node.exportString()
        node.remove()
        base = timed_steps(5)
        res = {"name": name, "bytes": len(wbt), "base_step_ms": base}
        for variant in ("controller", "none", "none_then_controller"):
            text = wbt
            ctrl = None
            if variant != "controller":
                m = re.search(r'\n  controller "([^"]*)"', text)
                if m:
                    ctrl = m.group(1)
                    text = text[:m.start()] + '\n  controller "<none>"' + text[m.end():]
            t0 = time.monotonic()
            root_children.importMFNodeFromString(-1, text)
            imp = (time.monotonic() - t0) * 1000.0
            new = root_children.getMFNode(-1)
            steps = timed_steps(3)
            entry = {"import_call_ms": round(imp, 1), "steps_after_ms": steps}
            if variant == "none_then_controller" and ctrl:
                t0 = time.monotonic()
                new.getField("controller").setSFString(ctrl)
                entry["set_controller_ms"] = round((time.monotonic() - t0) * 1000.0, 1)
                entry["steps_after_controller_ms"] = timed_steps(4)
            res[variant] = entry
            new.remove()
            timed_steps(3)
        log("COST " + json.dumps(res))
    sup.simulationQuit(0)
if selftest:
    # Handoff self-test inside one worker: export, remove, step, import.
    sup.step(agent_step * 30)
    for name in selftest:
        node = owned.pop(name)
        t0 = time.monotonic()
        wbt = node.exportString()
        if selftest_mode == "strip-hidden":
            wbt = "\n".join(l for l in wbt.split("\n") if "hidden " not in l)
        log(f"selftest export {name} {len(wbt)} bytes in {(time.monotonic() - t0) * 1000:.1f} ms")
        open(f"/tmp/nm_dphys_{name}.wbt", "w").write(wbt)
        node.remove()
        if selftest_mode != "nostep":
            sup.step(agent_step)
        log(f"selftest removed {name}")
        root_children.importMFNodeFromString(-1, wbt)
        log(f"selftest import requested {name}")
        if selftest_mode != "nostep":
            sup.step(agent_step)
        own_node(name, root_children.getMFNode(-1))
        log(f"selftest imported {name} at {owned[name].getPosition()}")
        sup.step(agent_step * 10)
        log(f"selftest survived 10 steps after {name}")


def coordinator_paces():
    """The gates in force carry a coordinator's wall cap."""
    return clock_gate.coordinator_paces(link.connected())


def pace_alone(sim_ms):
    """Fast mode with no coordinator capping the world (none yet, the link
    lost without a lease, a gate released after a silence, a coordinator too
    old to pace): never run ahead of real time on its own. During a lease
    hold the last gate bounds the worker instead."""
    def wait(s):
        if not link.connected():
            time.sleep(s)
            return
        for msg in link.poll(s):
            handle(msg)

    dphys_runtime.self_pace(rt_guard, sim_ms, agent_step, time.monotonic,
                            lambda: coordinator_paces() or hold.active(time.monotonic()), wait)


def entity_report(name, node):
    """The pose report of one owned body; None if its node is gone (then
    it is dropped and reported lost)."""
    nid = node.getId()  # -1 (one Webots error line) once the node is gone
    if nid < 0 or nid != owned_ids.get(name, nid):
        drop_lost(name, f"its node handle is invalid (id {nid}, was {owned_ids.get(name)})")
        return None
    owned_ids.setdefault(name, nid)
    p = dphys_runtime.finite_vec(node.getPosition())
    if p is None:
        # Broken physics, not a lost node: still reported as held, with no
        # pose, so the coordinator keeps its last finite one.
        faults["pose_nonfinite"] += 1
        log_limited(f"pose:{name}", f"{name}: non-finite pose, not reported")
        return {"p": None, "v": None}
    v = dphys_runtime.finite_vec(node.getVelocity())
    o = node.getOrientation()
    yaw = math.atan2(o[3], o[0])
    return {"p": p, "v": v, "yaw": yaw if math.isfinite(yaw) else None}


last_wall = time.monotonic()
last_sim = sup.getTime()
pace = 0.0
step_ms = dphys_runtime.Ewma(alpha=0.05)
log(f"start basic={basic}ms agent={agent_step}ms coord={coord_addr or '-'} owned={sorted(owned)} "
    f"webots={WEBOTS_VERSION or '?'} ghost_removal={'remove' if GHOST_REMOVAL else 'park'} "
    f"arch={ARCH} cpus={CPUS} mem_mb={MEM_MB} step_rate={STEP_RATE} mode={MODE} "
    f"replica_pause={REPLICA_PAUSE}")
while True:
    link.ensure()
    for msg in link.poll(0):
        handle(msg)
    if pending_own is not None:
        apply_ownership(pending_own)
        pending_own = None
        if not garage_built:
            ops.appendleft(("garage", "", None))
            garage_built = True
    # Test drive: an invisible hand moves the robot's root at v (m/s) in
    # the ground plane; physics still resolves every contact it makes.
    for name, v in drives.items():
        node = owned.get(name)
        if node is not None:
            tf = node.getField("translation")
            p = tf.getSFVec3f()
            dt = agent_step / 1000.0
            tf.setSFVec3f([p[0] + v[0] * dt, p[1] + v[1] * dt, p[2]])
    run_one_op()
    t_step = time.monotonic()
    if sup.step(agent_step) == -1:
        break
    agent_steps += 1
    step_ms.update((time.monotonic() - t_step) * 1000.0)
    due, after_step[:] = list(after_step), []
    for fn in due:
        fn()  # may queue a callback for the following step
    now = time.monotonic()
    sim = sup.getTime()
    if now - last_wall >= 1.0:
        pace = (sim - last_sim) / (now - last_wall)
        last_wall, last_sim = now, sim
        if int(now) % 10 == 0 or not link.connected():
            log(f"pace sim={sim:.3f}s pace={pace:.4f} owned={len(owned)}")
    if link.connected():
        ents = {}
        for name, node in list(owned.items()):
            e = entity_report(name, node)
            if e is not None:
                ents[name] = e
        state = {"type": "state", "worker": worker, "t_ms": sim * 1000.0, "pace": pace,
                 "wall": time.time(), "ents": ents, "replicas": sorted(replicas),
                 "own_applied": _own_applied,
                 # Wall ms per agent step spent inside Webots' step (physics,
                 # controllers), not waiting at the gate: the worker's load.
                 "step_ms": round(step_ms.value, 3) if step_ms.value is not None else None,
                 "agent_ms": agent_step}
        if faults:
            state["faults"] = dict(faults)
        if watch_contacts:
            cache = {}
            state["contacts"] = {n: robot_contacts(n, cache) for n in watch_contacts if n in owned}
        link.send(state)
    # Clock window: block (so Webots waits) until the coordinator lets this
    # worker past the gate. A silent coordinator releases the gate, except
    # during a lease hold: then the worker waits at its gate, reconnecting,
    # until the restarted coordinator answers (or the hold runs out).
    while (link.connected() or hold.active(time.monotonic())) and clock_gate.blocks(sim * 1000.0):
        if not link.connected():
            link.ensure()
            if not link.connected():
                time.sleep(0.05)
            continue
        for msg in link.poll(0.05):
            handle(msg)
        if ((after_step or pending_own is not None
                or any(op[0] in ("adopt", "swap_in", "prebuild") for op in ops))
                and clock_gate.scene_step_ok(sim * 1000.0)):
            # A scene change needs one step to take effect, and a busy worker
            # must take that step to finish: waiting at the gate here would
            # hold it busy until the other workers' gates move, and when they
            # are busy too the whole world stops. The overshoot is a single
            # agent step per change. The wall cap is never overshot: it moves
            # with the wall clock alone, so waiting for it stops nothing.
            break
        if not lease["fence"] and time.monotonic() - link.last_rx > 2.0:
            log("coordinator silent for 2 s; releasing the clock gate")
            clock_gate.release()
            break
    if FAST:
        pace_alone(sim * 1000.0)
