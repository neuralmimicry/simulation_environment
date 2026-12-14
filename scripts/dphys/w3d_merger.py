#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Merge the W3D streams of several Webots physics workers into one scene.

Browsers (and the webots service proxy) connect here exactly as they would
to one Webots instance (WebSocket on "/", plain HTTP GET for assets). The
merger:
- takes the static scenery, the ecology NPCs and labels from the world host
  (the first worker);
- takes every robot and loose prop from the worker that currently owns it,
  renumbering that worker's node IDs into its own range (worker k adds
  k * 1,000,000), so a robot handed to another worker reappears under new
  IDs without colliding;
- drops the ghost avatars each worker shows for robots it does not own;
- keeps a field cache, so a viewer joining late gets the current state;
- is read-only: it never forwards pause, step, reset, load or mode
  messages, and it subscribes to each worker with "w3d;broadcast", which
  stops Webots pausing itself when a viewer's timeout expires.
"""

import argparse
import asyncio
import json
import re
import time
import urllib.request

import websockets
from websockets.http11 import Response
from websockets.datastructures import Headers

ID_RE = re.compile(r"\b(id|USE)='n(\d+)'")
NAME_RE = re.compile(r'name="([^"]*)"')
OFFSET = 1_000_000


def is_entity(name):
    return name.startswith("AARNN_") or name.startswith("nm_play_") and name in ENTITY_PROP_NAMES


def is_ghost(name):
    return name.startswith("NM_GHOST_")


ENTITY_PROP_NAMES = {
    "nm_play_ball_red", "nm_play_ball_yellow", "nm_play_ball_blue", "nm_play_block_white",
    "nm_play_block_tall", "nm_play_crate", "nm_play_skittle", "nm_play_roller", "nm_play_gate",
    "nm_play_npc_rover",
}


def top_name(xml):
    m = NAME_RE.search(xml[: xml.find(">") + 1])
    return m.group(1) if m else ""


def remap_xml(xml, off):
    if not off:
        return xml
    return ID_RE.sub(lambda m: f"{m.group(1)}='n{int(m.group(2)) + off}'", xml)


def ids_in(xml):
    return {int(m.group(2)) for m in ID_RE.finditer(xml) if m.group(1) == "id"}


class Source:
    """One worker's W3D stream."""

    def __init__(self, merger, index, url):
        self.m = merger
        self.index = index
        self.url = url
        self.off = index * OFFSET
        self.wid = f"w{index}"
        self.entities = {}  # entity name -> (root id, set(ids), xml)
        self.id_owner = {}  # local id -> entity name
        self.static_ids = set()
        self.ready = False
        self.updates = 0

    async def wait_ready(self, need):
        """With a coordinator, wait until an owners message numbered `need` or
        later names this worker ready (its Webots has loaded the world).

        A W3D client that connects while Webots is still loading the world
        crashes webots-bin, and the retry loop would hit that window on every
        restart. A coordinator without the ready list (older) does not gate.
        """
        waited = False
        while self.m.gated:
            if self.m.ready_seq >= need and (self.m.ready is None or self.wid in self.m.ready):
                break
            if not waited:
                self.m.log(f"source {self.index}: waiting for {self.wid} to load its world")
                waited = True
            await asyncio.sleep(0.25)
        if waited:
            self.m.log(f"source {self.index}: {self.wid} ready")

    async def run(self):
        need = 1
        while True:
            await self.wait_ready(need)
            try:
                async with websockets.connect(self.url, max_size=None, open_timeout=10) as ws:
                    await ws.send("w3d;broadcast")
                    async for msg in ws:
                        if isinstance(msg, bytes):
                            continue
                        await self.on_message(msg)
            except Exception as e:  # worker down: keep its last entities until another worker adopts them
                self.m.log(f"source {self.index} {self.url}: {e!r}; retrying")
            self.ready = False
            await asyncio.sleep(1.0)
            # A list sent after the pause: the coordinator has seen the old
            # Webots go (its supervisor's link closes with it), so a worker
            # named ready is a Webots that has loaded the world since.
            need = self.m.ready_seq + 1

    async def on_message(self, msg):
        if msg.startswith("model:"):
            self.load_model(msg[6:])
        elif msg.startswith("application/json:"):
            self.updates += 1
            await self.m.relay_update(self, json.loads(msg[17:]))
        elif msg.startswith("node:"):
            _, parent, xml = msg.split(":", 2)
            inner = xml[len("<nodes>"):-len("</nodes>")] if xml.startswith("<nodes>") else xml
            name = top_name(inner)
            if is_ghost(name) or is_entity(name):
                self.m.root_parent = parent  # top-level additions name the scene root
            if is_ghost(name):
                return
            if is_entity(name):
                self.add_entity(name, inner)
                await self.m.reconcile(name)
            elif self.index == 0:
                await self.m.broadcast(msg)
        elif msg.startswith("delete:"):
            nid = int(msg[7:])
            name = self.id_owner.get(nid)
            if name and self.entities.get(name, (None,))[0] == nid:
                self.drop_entity(name)
                await self.m.reconcile(name)
            elif self.index == 0 and nid in self.static_ids:
                await self.m.broadcast(msg)
        elif self.index == 0 and msg.startswith(("world:", "robot window:")):
            self.m.host_info[msg.split(":", 1)[0]] = msg

    def load_model(self, xml):
        s, e = xml.index("<Scene>") + len("<Scene>"), xml.index("</Scene>")
        self.m.model_head, self.m.model_tail = xml[:s], xml[e:]
        static = []
        for name in list(self.entities):
            self.drop_entity(name)
            self.m.pending_reconcile.add(name)
        for line in xml[s:e].split("\n"):
            if not line.strip():
                continue
            name = top_name(line)
            if is_ghost(name):
                continue
            if is_entity(name):
                self.add_entity(name, line)
            else:
                static.append(line)
                self.static_ids |= ids_in(line)
        if self.index == 0:
            self.m.static_lines = static
        self.ready = True
        self.m.pending_reconcile.update(self.entities)
        self.m.log(f"source {self.index}: model with {len(self.entities)} entities: {sorted(self.entities)}")

    def add_entity(self, name, xml):
        ids = ids_in(xml)
        m = ID_RE.search(xml)
        root = int(m.group(2))
        self.entities[name] = (root, ids, xml)
        for i in ids:
            self.id_owner[i] = name

    def drop_entity(self, name):
        root, ids, _ = self.entities.pop(name)
        for i in ids:
            self.id_owner.pop(i, None)
        for i in ids:
            self.m.cache.pop(i + self.off, None)


class Merger:
    def __init__(self, urls, asset_base, gated=False):
        self.sources = [Source(self, i, u) for i, u in enumerate(urls)]
        self.asset_base = asset_base
        self.clients = set()
        self.cache = {}  # canonical id -> {field: value}
        self.static_lines = []
        self.model_head = self.model_tail = ""
        self.host_info = {}
        self.owner = {}  # entity -> Source shown to viewers
        self.shown = {}  # entity -> canonical root id viewers have
        self.root_parent = "0"
        self.pending_reconcile = set()
        # Ownership from the coordinator (entity -> source index). A state
        # handoff onto a pre-built replica adds or deletes no node, so the
        # stream alone cannot tell which copy is live.
        self.coord_owner = {}
        # Workers the coordinator names ready (None: it sends no list), and
        # how many owners messages have come; with gated, sources wait for it.
        self.gated = gated
        self.ready = None
        self.ready_seq = 0
        self.tasks = []  # strong references (start_tasks)
        self.last_time = 0.0
        self.t0 = time.monotonic()

    def log(self, s):
        print(f"[w3d_merger {time.monotonic() - self.t0:8.2f}] {s}", flush=True)

    async def reconcile(self, name):
        """Show each entity from exactly one worker: the one that has it.

        At start-up every worker briefly has every entity, until its agent
        applies the coordinator's placement; during a handoff the entity is
        briefly in neither or (on recovery) in two. Viewers see one copy.
        """
        cur = self.owner.get(name)
        holders = [s for s in self.sources if name in s.entities]
        pref = self.coord_owner.get(name)
        want = None
        if pref is not None and 0 <= pref < len(self.sources) and self.sources[pref] in holders:
            want = self.sources[pref]
        if want is None:
            if cur in holders and len(holders) == 1:
                return
            new = cur if cur in holders else (holders[-1] if holders else None)
        else:
            new = want
        if new is cur:
            return
        if len(holders) > 1:
            self.log(f"{name}: held by workers {[h.index for h in holders]}; showing w{new.index}")
        if cur is not None and name in self.shown:
            await self.broadcast(f"delete:{self.shown.pop(name)}")
        if new is None:
            self.owner.pop(name, None)
            return
        self.owner[name] = new
        root, _, xml = new.entities[name]
        self.shown[name] = root + new.off
        await self.broadcast(f"node:{self.root_parent}:<nodes>{remap_xml(xml, new.off)}</nodes>")
        self.log(f"{name}: now shown from w{new.index}")

    def composed_model(self):
        parts = list(self.static_lines)
        for name, src in sorted(self.owner.items()):
            parts.append(remap_xml(src.entities[name][2], src.off))
            self.shown[name] = src.entities[name][0] + src.off
        return self.model_head + "\n".join(parts) + "\n" + self.model_tail

    async def relay_update(self, src, data):
        out = []
        for u in data.get("updates", []):
            nid = u["id"]
            name = src.id_owner.get(nid)
            if name is not None:
                if self.owner.get(name) is not src:
                    continue
                cid = nid + src.off
            elif src.index == 0 and nid in src.static_ids:
                cid = nid
            else:
                continue
            fields = {k: v for k, v in u.items() if k != "id"}
            self.cache.setdefault(cid, {}).update(fields)
            out.append({"id": cid, **fields})
        if src.index == 0:
            self.last_time = data.get("time", self.last_time)
        if not out and src.index != 0:
            return
        msg = {"time": self.last_time, "updates": out}
        if src.index == 0 and "labels" in data:
            msg["labels"] = data["labels"]
        await self.broadcast("application/json:" + json.dumps(msg, separators=(",", ":")))

    async def broadcast(self, text):
        dead = []
        for c in self.clients:
            try:
                await c.send(text)
            except Exception:
                dead.append(c)
        for c in dead:
            self.clients.discard(c)

    async def serve_client(self, ws):
        try:
            async for msg in ws:
                if isinstance(msg, str) and msg.startswith("w3d"):
                    while not self.sources[0].ready:
                        await asyncio.sleep(0.2)
                    if "world" in self.host_info:
                        await ws.send(self.host_info["world"])
                    await ws.send("model:" + self.composed_model())
                    state = [{"id": i, **f} for i, f in self.cache.items()]
                    await ws.send("application/json:" + json.dumps({"time": self.last_time, "updates": state},
                                                                   separators=(",", ":")))
                    await ws.send("scene load completed")
                    await ws.send("real-time")
                    self.clients.add(ws)
                    self.log(f"viewer joined ({len(self.clients)} connected)")
                # Every other viewer message (pause, step, reset, load:, real-time:, robot:) is dropped:
                # the shared world is never controlled from a viewer.
        finally:
            self.clients.discard(ws)

    def http(self, connection, request):
        if request.headers.get("Upgrade", "").lower() == "websocket":
            return None
        try:
            with urllib.request.urlopen(self.asset_base + request.path, timeout=10) as r:
                body = r.read()
                ctype = r.headers.get("Content-Type", "application/octet-stream")
            return Response(200, "OK", Headers({"Content-Type": ctype, "Content-Length": str(len(body))}), body)
        except Exception:
            return Response(404, "Not Found", Headers({"Content-Length": "0"}), b"")


async def follow_coordinator(m, addr):
    """Track entity ownership from the coordinator's observer feed."""
    h, p = addr.rsplit(":", 1)
    while True:
        try:
            reader, writer = await asyncio.open_connection(h, int(p), limit=1 << 24)
            writer.write(b'{"type":"observe"}\n')
            await writer.drain()
            m.log(f"following coordinator {addr}")
            while True:
                line = await reader.readline()
                if not line:
                    break
                msg = json.loads(line)
                if msg.get("type") != "owners":
                    continue
                m.ready = set(msg["ready"]) if isinstance(msg.get("ready"), list) else None
                m.ready_seq += 1
                for n, wid in msg["owners"].items():
                    key = n.lower() if n.startswith("NM_PLAY_") else n
                    idx = int(wid[1:]) if wid and wid[1:].isdigit() else None
                    if m.coord_owner.get(key) != idx:
                        m.coord_owner[key] = idx
                        m.pending_reconcile.add(key)
        except Exception as e:  # reconnect while the coordinator restarts
            m.log(f"coordinator link: {e!r}")
        await asyncio.sleep(1.0)


def start_tasks(m, coordinator=""):
    """Start the source tasks and the coordinator link; keep the list.

    The event loop holds tasks only weakly, and a client stream's protocol
    holds its reader weakly too, so an unreferenced task waiting on a read
    can be garbage-collected mid-wait, closing its socket without a word.
    The coordinator link went that way at the soak start (13 Dec), which
    froze the ready list and left six sources waiting.
    """
    tasks = [asyncio.create_task(s.run()) for s in m.sources]
    if coordinator:
        tasks.append(asyncio.create_task(follow_coordinator(m, coordinator)))

    def ended(t):
        if not t.cancelled():
            m.log(f"task ended: {t.get_coro()!r} {t.exception()!r}")
    for t in tasks:
        t.add_done_callback(ended)
    m.tasks = tasks
    return tasks


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--listen", default="0.0.0.0:47392")
    ap.add_argument("--coordinator", default="",
                    help="host:port of the coordinator; source i is worker wi")
    ap.add_argument("sources", nargs="+", help="ws://host:port of each worker; the first is the world host")
    args = ap.parse_args()
    asset_base = args.sources[0].replace("ws://", "http://").rstrip("/")
    m = Merger(args.sources, asset_base, gated=bool(args.coordinator))
    tasks = start_tasks(m, args.coordinator)  # noqa: F841 (held for the loop's lifetime)
    h, p = args.listen.rsplit(":", 1)
    async with websockets.serve(m.serve_client, h, int(p), max_size=None, process_request=m.http):
        m.log(f"listening on {args.listen}; sources {args.sources}")
        last = 0.0
        while True:
            await asyncio.sleep(0.5)
            for name in list(m.pending_reconcile):
                m.pending_reconcile.discard(name)
                await m.reconcile(name)
            if time.monotonic() - last < 30:
                continue
            last = time.monotonic()
            m.log("entities: " + ", ".join(f"{n}@w{s.index}" for n, s in sorted(m.owner.items())
                                            if not n.startswith("nm_play_"))
                  + f"; viewers={len(m.clients)}; cached ids={len(m.cache)}")


if __name__ == "__main__":
    asyncio.run(main())
