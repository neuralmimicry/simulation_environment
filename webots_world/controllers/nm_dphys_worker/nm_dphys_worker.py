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
  its own step so Webots waits; a silent coordinator never stalls the world;
- hands entities over: ``release`` exports the node, including its hidden
  joint positions and body velocities, and removes it; ``adopt`` imports it;
- shows other workers' robots as ghost avatars: static capsules with a
  bounding object, so sonars, distance sensors and cameras still see them;
- applies test drives and reports robot-to-robot contacts for the trials.

Protocol: JSON lines over TCP (NM_DPHYS_COORD=host:port).
"""

import collections
import json
import os
import select
import socket
import time

from controller import Supervisor

sup = Supervisor()
basic = int(sup.getBasicTimeStep())
agent_step = basic * max(1, int(os.environ.get("NM_DPHYS_AGENT_STEP_MULT", "4")))
worker = os.environ.get("NM_DPHYS_WORKER", "w0")
coord_addr = os.environ.get("NM_DPHYS_COORD", "")
host = socket.gethostname()
root_children = sup.getRoot().getField("children")
ROBOT_PREFIX = "AARNN_"
PROP_DEFS = [d for d in os.environ.get("NM_DPHYS_PROP_DEFS", "").split(",") if d]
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


class Link:
    def __init__(self, addr):
        self.addr = addr
        self.sock = None
        self.buf = b""
        self.last_rx = 0.0
        self.next_try = 0.0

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
            self.last_rx = time.monotonic()
            self.send({"type": "hello", "worker": worker, "host": host, "basic_ms": basic,
                       "agent_ms": agent_step, "pid": os.getpid()})
            log(f"connected to coordinator {self.addr}")
        except OSError:
            self.next_try = time.monotonic() + 1.0

    def drop(self, why):
        if self.sock:
            log(f"coordinator link lost ({why}); running free")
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
owned = scan_entities()
ghosts = {}
parked = set()
drives = {}
gate_ms = float("inf")
watch_contacts = set()
pending_own = None
# Scene-tree changes (imports) are applied one per simulation step, and
# ghosts are never removed: removing a ghost Solid crashed Webots R2025a
# (segfault on the next step) in every handoff trial. A ghost that is not
# needed is parked out of reach below the floor and reused later. See
# docs/distributed-physics.md.
ops = collections.deque()
after_step = []


def apply_ownership(names):
    """Remove every entity this worker does not own (start-up placement)."""
    keep = set(names)
    for name in list(owned):
        if name not in keep:
            owned.pop(name).remove()
    log(f"owns {sorted(owned)}")


def set_ghost(name, kind, pos):
    node = ghosts.get(name)
    if node is None:
        r, h, colour = GHOST_STYLE.get(kind, GHOST_STYLE["prop"])
        geom = f"Capsule {{ radius {r} height {h} }}"
        root_children.importMFNodeFromString(
            -1,
            f'DEF NMG_{name} Solid {{ name "NM_GHOST_{name}" translation {pos[0]} {pos[1]} {pos[2]} '
            f"children [ Shape {{ appearance PBRAppearance {{ baseColor {colour} roughness 1 metalness 0 }} "
            f"geometry {geom} }} ] boundingObject {geom} }}",
        )
        node = root_children.getMFNode(-1)
        ghosts[name] = node
    parked.discard(name)
    node.getField("translation").setSFVec3f([float(pos[0]), float(pos[1]), float(pos[2])])


PARK_Z = -100.0


def drop_ghost(name):
    """Park a ghost out of reach; removal is avoided (see above)."""
    node = ghosts.get(name)
    if node is not None and name not in parked:
        trace(f"park ghost {name}")
        tf = node.getField("translation")
        p = tf.getSFVec3f()
        tf.setSFVec3f([p[0], p[1], PARK_Z])
        parked.add(name)


def run_one_op():
    """Apply at most one scene-tree change; return True if one was applied."""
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
        if kind == "adopt":
            msg = op[2]
            if name in ghosts and name not in parked:
                drop_ghost(name)
                ops.appendleft(op)  # import on the next step
                return True
            if name in owned:
                continue
            trace(f"import adopt {name} {len(msg['wbt'])} bytes")
            t0 = time.monotonic()
            root_children.importMFNodeFromString(-1, msg["wbt"])
            node = root_children.getMFNode(-1)
            owned[name] = node

            def reply(name=name, node=node, msg=msg, t0=t0):
                link.send({"type": "adopted", "name": name, "t_ms": sup.getTime() * 1000.0,
                           "pos": node.getPosition(), "import_ms": (time.monotonic() - t0) * 1000.0,
                           "tag": msg.get("tag")})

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


def handle(msg):
    global gate_ms, pending_own
    kind = msg.get("type")
    if kind == "own":
        pending_own = msg["names"]
    elif kind == "gate":
        gate_ms = float(msg["t_ms"])
    elif kind == "release":
        name = msg["name"]
        node = owned.pop(name, None)
        if node is None:
            link.send({"type": "exported", "name": name, "error": "not owned", "tag": msg.get("tag")})
            return
        t0 = time.monotonic()
        wbt = node.exportString()
        pos, vel = node.getPosition(), node.getVelocity()
        trace(f"release {name} {len(wbt)} bytes")
        node.remove()
        drives.pop(name, None)
        link.send({"type": "exported", "name": name, "wbt": wbt, "t_ms": sup.getTime() * 1000.0,
                   "pos": pos, "vel": vel, "export_ms": (time.monotonic() - t0) * 1000.0,
                   "tag": msg.get("tag")})
    elif kind == "adopt":
        trace(f"queue adopt {msg['name']}")
        ops.append(("adopt", msg["name"], msg))
    elif kind == "checkpoint":
        out = {}
        for name in msg.get("names", list(owned)):
            if name in owned:
                out[name] = owned[name].exportString()
        link.send({"type": "checkpoint", "t_ms": sup.getTime() * 1000.0, "states": out})
    elif kind == "ghosts":
        queued = {op[1] for op in ops if op[0] in ("ghost", "adopt")}
        for name, (gkind, pos) in msg["items"].items():
            if name in owned or name in queued:
                continue
            node = ghosts.get(name)
            if node is None:
                ops.append(("ghost", name, gkind, pos))
            else:
                parked.discard(name)
                node.getField("translation").setSFVec3f([float(pos[0]), float(pos[1]), float(pos[2])])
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
    elif kind == "quit":
        sup.simulationQuit(0)


selftest = [n for n in os.environ.get("NM_DPHYS_SELFTEST", "").split(",") if n]
selftest_mode = os.environ.get("NM_DPHYS_SELFTEST_MODE", "reimport")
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
        owned[name] = root_children.getMFNode(-1)
        log(f"selftest imported {name} at {owned[name].getPosition()}")
        sup.step(agent_step * 10)
        log(f"selftest survived 10 steps after {name}")
last_wall = time.monotonic()
last_sim = sup.getTime()
pace = 0.0
static_own = os.environ.get("NM_DPHYS_OWN")
if static_own is not None:
    pending_own = [n for n in static_own.split(",") if n]
log(f"start basic={basic}ms agent={agent_step}ms coord={coord_addr or '-'} owned={sorted(owned)}")
while True:
    link.ensure()
    for msg in link.poll(0):
        handle(msg)
    if pending_own is not None:
        apply_ownership(pending_own)
        pending_own = None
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
    if sup.step(agent_step) == -1:
        break
    for fn in after_step:
        fn()
    after_step.clear()
    now = time.monotonic()
    sim = sup.getTime()
    if now - last_wall >= 1.0:
        pace = (sim - last_sim) / (now - last_wall)
        last_wall, last_sim = now, sim
        if int(now) % 10 == 0 or not link.connected():
            log(f"pace sim={sim:.3f}s pace={pace:.4f} owned={len(owned)}")
    if link.connected():
        ents = {}
        for name, node in owned.items():
            ents[name] = {"p": node.getPosition(), "v": node.getVelocity()[:3]}
        state = {"type": "state", "worker": worker, "t_ms": sim * 1000.0, "pace": pace,
                 "wall": time.time(), "ents": ents}
        if watch_contacts:
            cache = {}
            state["contacts"] = {n: robot_contacts(n, cache) for n in watch_contacts if n in owned}
        link.send(state)
    # Clock window: block (so Webots waits) until the coordinator lets this
    # worker past the gate. A silent coordinator releases the gate.
    while link.connected() and sim * 1000.0 >= gate_ms:
        for msg in link.poll(0.05):
            handle(msg)
        if pending_own is not None or any(op[0] == "adopt" for op in ops):
            # An adoption needs one step to take effect; the overshoot is a
            # single agent step, inside the clock window.
            break
        if time.monotonic() - link.last_rx > 2.0:
            log("coordinator silent for 2 s; releasing the clock gate")
            gate_ms = float("inf")
            break
