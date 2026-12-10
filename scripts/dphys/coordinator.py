#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Distributed Webots physics coordinator (prototype).

Owns the authority map of one shared world that several Webots physics
workers simulate together. Each entity (robot or loose prop) is simulated by
exactly one worker; the others show it as a ghost avatar.

Placement (hybrid of spatial regions and interaction groups):
- every entity belongs to the worker that owns the region cell it stands in;
- entities closer than their pair's merge radius form one interaction group,
  which always lives in a single worker, so contact between them (two NAOs,
  a NAO and a ball) is solved exactly by one ODE island;
- a group lives on the worker that owns its robots' cells when every robot
  stands inside that worker's cells (past the margin), else on the worker
  that already holds most of it (robots count double);
- co-located pairs split only beyond 1.33x the merge radius (hysteresis).

Clock: every worker may run at most WINDOW ms ahead of the slowest live one.
A worker silent for DEAD_S seconds is dropped from the window, and its
entities are re-adopted elsewhere from their last checkpoint.

Handoff: the source and target workers are held at a common sim time T; the
source exports the node (pose, hidden joint positions and body velocities)
and removes it; the target imports it. The robot's controller restarts in
the target from the shared world clock.
"""

import argparse
import asyncio
import json
import math
import os
import re
import signal
import socket
import time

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


class Worker:
    def __init__(self, wid, writer):
        self.wid = wid
        self.writer = writer
        self.t_ms = 0.0
        self.pace = 0.0
        self.seen = time.monotonic()
        self.basic_ms = 8
        self.host = "?"
        self.alive = True
        self.hold_ms = None
        self.ents = {}
        self.busy = False  # inside a blocking scene change (import, controller start)
        self.reported = False  # has sent a state message since hello
        self.catching_up = False  # paused for a scene change, now running free
        self.gate_sent = None
        # Fencing: how to stop this worker's Webots, and whether it has been.
        self.webots_pid = None
        self.pgid = None
        self.fence_started = False
        self.fenced = False
        self.last_ents = set()

    def send(self, msg):
        if not self.alive:
            return
        try:
            self.writer.write((json.dumps(msg, separators=(",", ":")) + "\n").encode())
        except Exception:
            self.alive = False


class Coordinator:
    def __init__(self, cfg, args):
        self.cfg = cfg
        self.args = args
        self.workers = {}
        self.owner = dict(cfg["initial_owner"])  # entity -> worker id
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
        self.fence_tasks = set()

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

    # ----- placement
    def desired_owners(self):
        names = [n for n in self.owner if n in self.pos]
        parent = {n: n for n in names}

        def find(x):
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
        groups = {}
        for n in names:
            groups.setdefault(find(n), []).append(n)
        cell_map = self.cfg["cell_worker"]
        live_ids = {w.wid for w in self.live()}
        desired = {}
        for members in groups.values():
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
                    self.event(ev="group", members=sorted(members), target=target)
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

    # ----- pre-built replicas
    def likely_owners(self, name):
        """Workers other than the owner that may own this body soon."""
        p = self.pos.get(name)
        own = self.owner.get(name)
        if p is None or own is None:
            return set()
        out = set()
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
            for name in names:
                last = self.replica_needed.get((wid, name), now)
                self.replica_needed.setdefault((wid, name), now)
                if (self.args.replica_ttl_s > 0 and now - last > self.args.replica_ttl_s
                        and self.owner.get(name) != wid):
                    w = self.workers.get(wid)
                    if w is not None and w.alive:
                        w.send({"type": "drop_replica", "name": name})
                        self.replica_needed[(wid, name)] = now
                        self.event(ev="drop_replica", name=name, worker=wid)

    def broadcast_world(self):
        msg = {"type": "world", "owners": self.owner, "migrating": sorted(self.migrating),
               "pos": {n: [round(c, 4) for c in p] for n, p in self.pos.items()},
               "yaw": {n: round(y, 4) for n, y in self.yaw.items()}}
        for w in self.live():
            w.send(msg)
        line = (json.dumps({"type": "owners", "owners": self.owner}, separators=(",", ":")) + "\n").encode()
        for ob in list(self.observers):
            try:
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
            parts = [w for w in live if not (exempt and (w.busy or w.catching_up))]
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

    def push_gates(self):
        g = self.window_gate()
        if g is None:
            return
        for w in self.live():
            gate = g if w.hold_ms is None else min(g, w.hold_ms)
            if gate != w.gate_sent:
                w.gate_sent = gate
                w.send({"type": "gate", "t_ms": gate})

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
        blocked = bool(live) and all(
            w.busy or (w.gate_sent is not None and w.t_ms >= w.gate_sent) for w in live)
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
        for name, m in list(self.migrating.items()):
            ws, wd = self.workers.get(m["src"]), self.workers.get(m["dst"])
            if m["phase"] == "hold" and ws and wd and ws.t_ms >= m["T"] and wd.t_ms >= m["T"]:
                m["phase"] = "export"
                ws.send({"type": "release", "name": name, "tag": m["T"]})
            if not (ws and ws.alive) or not (wd and wd.alive):
                self.event(ev="migrate_abort", name=name)
                if ws:
                    ws.hold_ms = None
                if wd:
                    wd.hold_ms = None
                self.migrating.pop(name)

    def on_exported(self, w, msg):
        name = msg["name"]
        m = self.migrating.get(name)
        if m and "state" in msg:
            m["export_ms"] = msg.get("export_ms")
            m["phase"] = "swap"
            m["pos_export"] = msg.get("pos")
            m["vel_export"] = msg.get("vel")
            m["t_export"] = msg.get("t_ms")
            self.workers[m["dst"]].send({"type": "swap_in", "name": name, "state": msg["state"],
                                         "tag": "swap"})
            return
        if not m or "wbt" not in msg:
            self.event(ev="export_error", name=name, err=msg.get("error"))
            return
        m["export_ms"] = msg.get("export_ms")
        m["phase"] = "import"
        m["pos_export"] = msg.get("pos")
        m["t_export"] = msg.get("t_ms")
        m["vel_export"] = msg.get("vel")
        self.checkpoints[name] = (msg["t_ms"], msg["wbt"])
        self.workers[m["dst"]].send({"type": "adopt", "name": name, "wbt": msg["wbt"], "tag": m["T"]})

    def on_adopted(self, w, msg):
        name = msg["name"]
        if msg.get("error"):
            # No replica after all: fall back to the last checkpoint.
            cp = self.checkpoints.get(name)
            self.event(ev="swap_fallback", name=name, worker=w.wid, err=msg["error"])
            if cp is not None:
                w.send({"type": "adopt", "name": name, "wbt": cp[1], "tag": "fallback"})
            return
        m = self.migrating.pop(name, None)
        self.owner[name] = w.wid
        if m:
            self.workers[m["src"]].hold_ms = None
            w.hold_ms = None
            self.event(ev="migrate_done", name=name, src=m["src"], dst=w.wid, T_ms=m["T"],
                       reason=m["reason"], mode=self.args.handoff,
                       wall_ms=round((time.monotonic() - m["wall0"]) * 1000, 1),
                       world_hold_ms=round(m.get("world_hold_ms", 0.0), 1),
                       handoff=msg.get("mode", "import"),
                       dst_busy_ms=round(msg.get("busy_ms") or 0, 1),
                       t_export_ms=m.get("t_export"), t_adopt_ms=msg.get("t_ms"),
                       export_ms=round(m.get("export_ms") or 0, 2),
                       import_ms=round(msg.get("import_ms") or 0, 2),
                       pos_export=m.get("pos_export"), pos_adopt=msg.get("pos"),
                       vel_export=m.get("vel_export"))
        self.push_gates()
        self.broadcast_world()

    # ----- failure handling
    def reap(self):
        now = time.monotonic()
        for w in list(self.workers.values()):
            # A busy worker, or one still starting (ghost imports, first
            # controller starts), is blocked inside Webots and cannot report;
            # it gets the longer limit. Declaring a live worker dead would
            # re-adopt its bodies elsewhere while it still runs them.
            limit = self.args.dead_s if (w.reported and not w.busy) else self.args.busy_dead_s
            if w.alive and now - w.seen > limit:
                w.alive = False
                self.event(ev="worker_dead", worker=w.wid, last_t_ms=w.t_ms)
                self.start_fence(w, "silent")
        # A dead worker's bodies are re-created only once it is fenced:
        # its Webots is confirmed stopped, or its lease has run out.
        dead = {w.wid for w in self.workers.values() if not w.alive and w.fenced}
        live = self.live()
        if not live:
            return
        for name, wid in list(self.owner.items()):
            if wid in dead and name not in self.migrating:
                target = min(live, key=lambda x: self.load(x.wid))
                cp = self.checkpoints.get(name)
                if cp:
                    self.owner[name] = target.wid
                    target.send({"type": "adopt", "name": name, "wbt": cp[1], "tag": "recover"})
                    self.event(ev="recover", name=name, dst=target.wid, checkpoint_t_ms=cp[0])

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
            grace = self.args.busy_dead_s if (w.busy or not w.reported) else self.args.dead_s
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

    async def kill_worker(self, w):
        if not w.webots_pid:
            return False, "no pid"
        local = w.host in (socket.gethostname(), "localhost", "127.0.0.1")
        if local:
            own_group = os.getpgid(0)
            for target, kill in ((w.pgid, os.killpg), (w.webots_pid, os.kill)):
                if not target or (kill is os.killpg and target == own_group):
                    continue
                try:
                    kill(target, signal.SIGKILL)
                except (ProcessLookupError, PermissionError):
                    pass
            for _ in range(100):
                if not self.pid_running(w.webots_pid):
                    return True, "kill"
                await asyncio.sleep(0.05)
            return False, "kill unconfirmed"
        pid, pg = int(w.webots_pid), int(w.pgid or 0)
        script = (f"[ {pg} -gt 1 ] && kill -KILL -- -{pg} 2>/dev/null; kill -KILL {pid} 2>/dev/null; "
                  f"for i in $(seq 50); do s=$(ps -o stat= -p {pid}); "
                  f"case \"$s\" in ''|Z*) exit 0;; esac; sleep 0.1; done; exit 1")
        try:
            proc = await asyncio.create_subprocess_exec(
                "ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=3", w.host, script,
                stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL)
            rc = await asyncio.wait_for(proc.wait(), 15.0)
        except (OSError, asyncio.TimeoutError):
            return False, "ssh failed"
        return rc == 0, "ssh kill" if rc == 0 else f"ssh kill rc={rc}"

    def send_leases(self):
        for w in self.live():
            w.send({"type": "lease", "fence": bool(self.args.fence), "dead_s": self.args.dead_s,
                    "busy_dead_s": self.args.busy_dead_s, "margin_s": 0.5})

    # ----- protocol
    async def handle(self, reader, writer):
        w = None
        try:
            while True:
                line = await reader.readline()
                if not line:
                    break
                msg = json.loads(line)
                t = msg.get("type")
                if t == "observe":
                    self.observers.append(writer)
                    writer.write((json.dumps({"type": "owners", "owners": self.owner}) + "\n").encode())
                    continue
                if t == "hello":
                    old = self.workers.get(msg["worker"])
                    if old is not None and not old.alive and self.args.fence:
                        # Declared dead: its bodies may already live elsewhere.
                        writer.write((json.dumps({"type": "fenced"}) + "\n").encode())
                        self.event(ev="rehello_refused", worker=msg["worker"])
                        continue
                    w = Worker(msg["worker"], writer)
                    w.webots_pid = msg.get("webots_pid")
                    w.pgid = msg.get("pgid")
                    w.basic_ms = int(msg.get("basic_ms", 8))
                    w.host = msg.get("host", "?")
                    self.workers[w.wid] = w
                    mine = [n for n, o in self.owner.items() if o == w.wid]
                    w.send({"type": "own", "names": mine})
                    self.event(ev="hello", worker=w.wid, host=w.host, basic_ms=w.basic_ms, owns=mine,
                               webots_pid=w.webots_pid, pgid=w.pgid, slurm_job=msg.get("slurm_job"))
                    self.send_leases()
                    if self.args.watch:
                        w.send({"type": "watch_contacts", "names": self.args.watch.split(",")})
                    self.push_gates()
                    continue
                if w is None:
                    continue
                w.seen = time.monotonic()
                if t == "state":
                    # Physics after death: a worker declared dead that still
                    # steps runs bodies that may exist elsewhere too.
                    names = set(msg["ents"])
                    if not w.alive:
                        self.event(ev="zombie_state", worker=w.wid, t_ms=msg["t_ms"],
                                   ents=sorted(names))
                    # Before it applies its start-up ownership a worker still
                    # holds every entity of the world file.
                    dup = sorted(n for n in names
                                 if msg.get("own_applied", True)
                                 and self.owner.get(n) not in (None, w.wid) and n not in self.migrating)
                    if dup:
                        self.event(ev="duplicate_body", worker=w.wid, t_ms=msg["t_ms"], names=dup,
                                   owners={n: self.owner.get(n) for n in dup})
                    w.last_ents = names
                    w.reported = True
                    w.t_ms = msg["t_ms"]
                    w.pace = msg.get("pace", 0.0)
                    for name, e in msg["ents"].items():
                        if self.owner.get(name) == w.wid:
                            self.pos[name] = e["p"]
                            self.vel[name] = e["v"]
                            if "yaw" in e:
                                self.yaw[name] = e["yaw"]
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
                elif t == "ctl_exit":
                    self.event(ev="ctl_exit", worker=w.wid, name=msg.get("name"),
                               acked=msg.get("acked"), steps=msg.get("steps"),
                               ms=round(msg.get("ms", 0.0), 1))
                elif t == "exported":
                    self.on_exported(w, msg)
                elif t == "adopted":
                    self.on_adopted(w, msg)
                elif t == "prebuilt":
                    self.prebuild_inflight.pop(w.wid, None)
                    self.replicas.setdefault(w.wid, set()).add(msg["name"])
                    self.event(ev="prebuild_done", name=msg["name"], worker=w.wid,
                               import_ms=round(msg.get("import_ms", 0.0), 1),
                               busy_ms=round(msg.get("busy_ms", 0.0), 1))
                elif t == "checkpoint":
                    for name, wbt in msg["states"].items():
                        self.checkpoints[name] = (msg["t_ms"], wbt)
        except (ConnectionError, json.JSONDecodeError) as e:
            self.event(ev="link_error", worker=w.wid if w else None, err=str(e))
        finally:
            if w is not None and self.workers.get(w.wid) is w and w.alive:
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
        patrol_dir = {}
        while True:
            await asyncio.sleep(0.02)
            now = time.monotonic()
            self.reap()
            self.progress_migrations()
            self.push_gates()
            self.track_world_hold()
            if now - last_lease >= 0.5:
                last_lease = now
                self.send_leases()
            if now - last_prebuild >= 0.25:
                last_prebuild = now
                self.schedule_prebuilds(now)
                self.broadcast_world()
            if not self.migrating:
                for name, target in self.desired_owners().items():
                    if target != self.owner.get(name) and name not in self.migrating:
                        self.start_migration(name, self.owner[name], target, "group/cell")
                        break  # one handoff at a time keeps the prototype simple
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
                    min_t = min(w.t_ms for w in live)
                    world_pace = None
                    if last_min_t is not None and now > last_min_wall:
                        world_pace = (min_t - last_min_t) / 1000.0 / (now - last_min_wall)
                    last_min_t, last_min_wall = min_t, now
                    self.event(ev="report", world_t_ms=min_t,
                               world_pace=round(world_pace, 4) if world_pace is not None else None,
                               workers={w.wid: {"t_ms": w.t_ms, "pace": round(w.pace, 4), "host": w.host,
                                                "owns": sorted(n for n, o in self.owner.items() if o == w.wid)}
                                        for w in self.workers.values() if w.alive},
                               pos={n: [round(c, 3) for c in p] for n, p in self.pos.items()
                                    if not n.startswith("NM_PLAY_")},
                               world_hold={"max_ms": round(self.hold_max_ms, 1),
                                           "total_ms": round(self.hold_total_ms, 1),
                                           "count": self.hold_count},
                               lagging={w.wid: round(min_t - w.t_ms, 1) for w in live
                                        if w.busy or w.catching_up})


async def main():
    ap = argparse.ArgumentParser()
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
    # Replicas are kept by default: removing a runtime-imported robot was
    # followed by a worker hang in hb5 (R2025a), like ghost removal before.
    ap.add_argument("--replica-ttl-s", type=float, default=0.0,
                    help="drop replicas unused for this long (0: keep them)")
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
                    help="sim-time lag after which a catching-up worker rejoins the window")
    args = ap.parse_args()
    with open(args.config) as f:
        cfg = json.load(f)
    c = Coordinator(cfg, args)
    h, p = args.listen.rsplit(":", 1)
    # Checkpoint lines carry whole exported robots (tens of KiB each).
    server = await asyncio.start_server(c.handle, h, int(p), limit=1 << 24)
    c.event(ev="listening", addr=args.listen, initial_owner=cfg["initial_owner"])
    async with server:
        await asyncio.gather(server.serve_forever(), c.control_loop())


if __name__ == "__main__":
    asyncio.run(main())
