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

    # ----- logging
    def event(self, **kw):
        kw["wall_s"] = round(time.monotonic() - self.t0, 3)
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

    # ----- clock
    def window_gate(self):
        live = self.live()
        if not live:
            return None
        return min(w.t_ms for w in live) + self.args.window_ms

    def push_gates(self):
        g = self.window_gate()
        if g is None:
            return
        for w in self.live():
            gate = g if w.hold_ms is None else min(g, w.hold_ms)
            w.send({"type": "gate", "t_ms": gate})

    # ----- migrations
    def start_migration(self, name, src, dst, reason):
        ws, wd = self.workers.get(src), self.workers.get(dst)
        if not ws or not wd or not ws.alive or not wd.alive:
            return
        lcm = ws.basic_ms * wd.basic_ms // math.gcd(ws.basic_ms, wd.basic_ms)
        step = max(lcm, 32)
        T = math.ceil((max(ws.t_ms, wd.t_ms) + step) / step) * step
        ws.hold_ms = T
        wd.hold_ms = T
        self.migrating[name] = {"src": src, "dst": dst, "T": T, "phase": "hold",
                                "wall0": time.monotonic(), "reason": reason,
                                "pos0": self.pos.get(name)}
        self.event(ev="migrate_start", name=name, src=src, dst=dst, T_ms=T, reason=reason)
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
        if not m or "wbt" not in msg:
            self.event(ev="export_error", name=name, err=msg.get("error"))
            return
        m["export_ms"] = msg.get("export_ms")
        m["phase"] = "import"
        m["pos_export"] = msg.get("pos")
        m["vel_export"] = msg.get("vel")
        self.checkpoints[name] = (msg["t_ms"], msg["wbt"])
        self.workers[m["dst"]].send({"type": "adopt", "name": name, "wbt": msg["wbt"], "tag": m["T"]})

    def on_adopted(self, w, msg):
        name = msg["name"]
        m = self.migrating.pop(name, None)
        self.owner[name] = w.wid
        if m:
            self.workers[m["src"]].hold_ms = None
            w.hold_ms = None
            self.event(ev="migrate_done", name=name, src=m["src"], dst=w.wid, T_ms=m["T"],
                       reason=m["reason"], wall_ms=round((time.monotonic() - m["wall0"]) * 1000, 1),
                       export_ms=round(m.get("export_ms") or 0, 2),
                       import_ms=round(msg.get("import_ms") or 0, 2),
                       pos_export=m.get("pos_export"), pos_adopt=msg.get("pos"),
                       vel_export=m.get("vel_export"))
        self.push_gates()

    # ----- failure handling
    def reap(self):
        now = time.monotonic()
        for w in list(self.workers.values()):
            if w.alive and now - w.seen > self.args.dead_s:
                w.alive = False
                self.event(ev="worker_dead", worker=w.wid, last_t_ms=w.t_ms)
        dead = {w.wid for w in self.workers.values() if not w.alive}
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
                if t == "hello":
                    w = Worker(msg["worker"], writer)
                    w.basic_ms = int(msg.get("basic_ms", 8))
                    w.host = msg.get("host", "?")
                    self.workers[w.wid] = w
                    mine = [n for n, o in self.owner.items() if o == w.wid]
                    w.send({"type": "own", "names": mine})
                    self.event(ev="hello", worker=w.wid, host=w.host, basic_ms=w.basic_ms, owns=mine)
                    if self.args.watch:
                        w.send({"type": "watch_contacts", "names": self.args.watch.split(",")})
                    self.push_gates()
                    continue
                if w is None:
                    continue
                w.seen = time.monotonic()
                if t == "state":
                    w.t_ms = msg["t_ms"]
                    w.pace = msg.get("pace", 0.0)
                    for name, e in msg["ents"].items():
                        if self.owner.get(name) == w.wid:
                            self.pos[name] = e["p"]
                            self.vel[name] = e["v"]
                    self.push_gates()
                    for name, c in (msg.get("contacts") or {}).items():
                        if c:
                            self.event(ev="contact", worker=w.wid, name=name, t_ms=w.t_ms, contacts=c)
                elif t == "exported":
                    self.on_exported(w, msg)
                elif t == "adopted":
                    self.on_adopted(w, msg)
                elif t == "checkpoint":
                    for name, wbt in msg["states"].items():
                        self.checkpoints[name] = (msg["t_ms"], wbt)
        except (ConnectionError, json.JSONDecodeError) as e:
            self.event(ev="link_error", worker=w.wid if w else None, err=str(e))
        finally:
            if w is not None and self.workers.get(w.wid) is w:
                w.alive = False
                self.event(ev="worker_disconnected", worker=w.wid, last_t_ms=w.t_ms)

    async def control_loop(self):
        last_ghost = last_cp = last_report = 0.0
        last_min_t, last_min_wall = None, None
        drives_sent = set()
        seek_sent, last_seek = {}, 0.0
        while True:
            await asyncio.sleep(0.02)
            now = time.monotonic()
            self.reap()
            self.progress_migrations()
            self.push_gates()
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
            # Scenario drives (test only): name -> (start_s, stop_s, vx, vy)
            for name, (start, stop, vx, vy) in self.cfg.get("drives", {}).items():
                el = now - self.t0
                owner = self.workers.get(self.owner.get(name))
                key = (name, self.owner.get(name), start <= el < stop)
                if key in drives_sent or owner is None:
                    continue
                drives_sent.add(key)
                owner.send({"type": "drive", "name": name, "v": [vx, vy] if start <= el < stop else None})
                self.event(ev="drive", name=name, worker=owner.wid, active=start <= el < stop)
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
                                    if not n.startswith("NM_PLAY_")})


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", required=True)
    ap.add_argument("--listen", default="0.0.0.0:47391")
    ap.add_argument("--window-ms", type=float, default=64.0)
    ap.add_argument("--dead-s", type=float, default=3.0)
    ap.add_argument("--ghost-s", type=float, default=0.064)
    ap.add_argument("--checkpoint-s", type=float, default=1.0)
    ap.add_argument("--report-s", type=float, default=5.0)
    ap.add_argument("--events", default="")
    ap.add_argument("--watch", default="", help="robots whose contacts the owner reports")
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
