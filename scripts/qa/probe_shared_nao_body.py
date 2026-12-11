#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License. See LICENSE in the project root.
"""Probe the shared-SNN NAO body against a scripted local AARNN API stub.

Scenarios (run one per process; Webots runs headless with --no-rendering):

  fall    Three forward pushes on a flat floor: StandUpFromFront versus resets.
  flat    NAO alone on a flat floor. Checks the 32/16 channel alignment,
          standing while silent, forward and turn primitives, deferral (HTTP
          202) handling and fall recovery (forward push and a back fall).
  shared  The real shared_fleet_neuroworld.wbt with only the NAO bound, so the
          ecology supervisor prunes every other slot. Checks the NAO play area:
          objects move when the NAO walks into them, the button and dock react,
          the NPC keeps moving, upkeep returns an escaped object, and sensory
          channel groups respond to the objects.
  speed   Fast-mode simulation speed of a world (no assertions).
  pace    Real-time world clock pace of the shared world (the production
          mode) with the shared NAO alone (--variant shared_only) or with
          nao_0 bound too, on its NAO+ label contract, with its cameras
          rendered every --nao0-camera-ms (no assertions). --babble spikes
          nao_0's vocal muscles at random; --stub-acoustics feeds each NAO+
          its own voice at its microphones (stock Webots has no simulated
          acoustics), so the hearing encoder runs every step.

The activity stub is synthetic: it proves plumbing, body control and world
interaction, not that the trained network produces these outputs.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import resource
import shutil
import subprocess
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock, Thread

ROOT = Path(__file__).resolve().parents[2]
WORLD = ROOT / "webots_world/worlds/shared_fleet_neuroworld.wbt"
SITE_PROFILE = ROOT / "ansible/vars/neuralmimicry-site.yml"
SLOT = "AARNN_NETWORK_SHARED_SNN"
NETWORK = "synthetic-local-nao-probe"
NAO_0_SLOT = "AARNN_NETWORK_NAO_0"
NAO_0_NETWORK = "synthetic-local-nao0-probe"

PUSH_S = 100.0
# Output channel indices of the nao_descending_v1 contract.
GAZE_LEFT, WALK_FORWARD, TURN_LEFT, LEFT_ARM_RAISE = 0, 4, 6, 10

OBSERVER = r'''
from controller import Supervisor
import json, math, os
plan = json.loads(os.environ["NM_PROBE_PLAN"])
s = Supervisor()
step = int(s.getBasicTimeStep())
robot = None
children = s.getRoot().getField("children")
def find_robot():
    # The ecology supervisor prunes unbound slots during its first steps, so
    # the child list can shrink while it is being scanned.
    for i in range(children.getCount()):
        node = children.getMFNode(i) if i < children.getCount() else None
        field = node.getField("name") if node else None
        if field and field.getSFString() == plan["robot"]:
            return node
    return None
objects = {name: s.getFromDef(name) for name in plan.get("objects", [])}
touch = {}
def pose(node):
    p = node.getPosition()
    o = node.getOrientation()
    return {"p": [round(v, 4) for v in p], "heading": round(math.atan2(o[3], o[0]), 4),
            "up_z": round(o[8], 4)}
def field_value(path):
    node = s.getFromDef(path[0])
    for name in path[1:-1]:
        f = node.getField(name)
        node = f.getSFNode() if f.getTypeName() == "SFNode" else f.getMFNode(0)
    f = node.getField(path[-1])
    t = f.getTypeName()
    if t == "SFBool": return f.getSFBool()
    if t == "SFFloat": return round(f.getSFFloat(), 4)
    if t in ("SFColor", "SFVec3f"): return [round(v, 4) for v in (f.getSFColor() if t == "SFColor" else f.getSFVec3f())]
    return None
samples = []
actions = sorted(plan.get("actions", []), key=lambda a: a["t"])
next_sample = 0.0
started = None
import time
while s.step(step) != -1:
    t = s.getTime()
    if started is None:
        started = time.monotonic()
    if robot is None or t < 0.5:
        robot = find_robot()
    while actions and t >= actions[0]["t"]:
        a = actions.pop(0)
        target = robot if a.get("target", "robot") == "robot" else s.getFromDef(a["target"])
        if a["kind"] == "force":
            # relative=True pushes along the body's own axes (x is forward).
            target.addForce(a["force"], bool(a.get("relative", False)))
            if a.get("repeat", 1) > 1:
                actions.insert(0, dict(a, t=t + step / 1000.0, repeat=a["repeat"] - 1))
        elif a["kind"] == "place":
            target.getField("translation").setSFVec3f(a["translation"])
            target.getField("rotation").setSFRotation(a["rotation"])
            target.resetPhysics()
        print("[nao_probe] action", a["kind"], a.get("target", "robot"), "t=%.2f" % t, flush=True)
    if t >= next_sample and robot is not None:
        row = {"t": round(t, 3)}
        if robot:
            row["robot"] = pose(robot)
        row["objects"] = {k: pose(v) for k, v in objects.items() if v}
        row["fields"] = {k: field_value(v) for k, v in plan.get("fields", {}).items()}
        samples.append(row)
        next_sample = t + plan["sample_s"]
    if t >= plan["end_s"]:
        break
wall = time.monotonic() - started if started else 0.0
open(os.environ["NM_PROBE_TRACE"], "w").write(json.dumps({"samples": samples, "wall_s": wall,
                                                         "sim_s": s.getTime()}))
s.simulationQuit(0)
'''


class Stub:
    """Scripted /api/simulation/aer/inject and /api/activity endpoints."""

    def __init__(self, phases, latency_ms=0, defer_after_s=None, defer_count=0,
                 networks=(NETWORK,)):
        self.phases = phases
        self.networks = tuple(networks)
        # Defer a fixed number of POSTs: the back-off is wall-clock, so a
        # sim-time window would stretch or shrink with fast-mode speed.
        self.defer_after_ms = None if defer_after_s is None else defer_after_s * 1000.0
        self.defer_remaining = defer_count
        self.latency_s = latency_ms / 1000.0
        self.lock = Lock()
        self.injects = []
        self.activity_reads = []
        self.latest_step = 0

    def phase(self, time_ms):
        seconds = time_ms / 1000.0
        for start, end, kind, outputs in self.phases:
            if start <= seconds < end:
                return kind, outputs
        return "silent", []

    def handler(self):
        stub = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_args):
                pass

            def reply(self, status, payload):
                body = json.dumps(payload).encode()
                self.send_response(status)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_POST(self):
                if self.path != "/api/simulation/aer/inject":
                    self.send_error(404)
                    return
                payload = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                if stub.latency_s:
                    time.sleep(stub.latency_s)
                kind, _ = stub.phase(float(payload["time_ms"]))
                with stub.lock:
                    if (stub.defer_after_ms is not None and stub.defer_remaining > 0
                            and float(payload["time_ms"]) >= stub.defer_after_ms):
                        stub.defer_remaining -= 1
                        kind = "deferred"
                    stub.injects.append({"wall": time.monotonic(), "time_ms": payload["time_ms"],
                                         "step": payload["step_index"], "phase": kind,
                                         "network": payload.get("network_id", NETWORK),
                                         "spikes": payload["spike_indices"]})
                    if kind != "deferred":
                        stub.latest_step = max(stub.latest_step, int(payload["step_index"]))
                if kind == "deferred":
                    self.reply(202, {"status": "deferred", "reason": "llm_mirror_active",
                                     "retry_after_ms": 1800,
                                     "llm_mirror": {"active": True, "idle_ms": 1200,
                                                    "hold_ms": 3000}})
                else:
                    # Today's server: a plain 2xx without a status field.
                    self.reply(200, {"ok": True})

            def do_GET(self):
                if not any(self.path.startswith(f"/api/activity?network_id={network}")
                           for network in stub.networks):
                    self.send_error(404)
                    return
                if stub.latency_s:
                    time.sleep(stub.latency_s)
                with stub.lock:
                    last = stub.injects[-1] if stub.injects else None
                    kind, outputs = stub.phase(last["time_ms"]) if last else ("silent", [])
                    if last and last["phase"] == "deferred":
                        kind, outputs = "deferred", []
                    stub.activity_reads.append({"wall": time.monotonic(), "phase": kind})
                    step = stub.latest_step
                self.reply(200, {"sim_step": step, "output": {"indices": outputs},
                                 "llm_mirror": {"active": kind == "deferred", "idle_ms": None,
                                                "hold_ms": 3000}})

        return Handler


def site_binding(slot=SLOT):
    import yaml  # PyYAML ships with Ansible.
    profile = yaml.safe_load(SITE_PROFILE.read_text())
    return dict(profile["simulation_environment_webots_network_bindings"][slot])


def nao_node_text(world_text):
    lines = world_text.splitlines()
    start = next(i for i, line in enumerate(lines) if re.match(r"^(DEF \S+ )?Nao(Plus)? \{", line))
    end = next(i for i in range(start, len(lines)) if lines[i] == "}")
    return "\n".join(lines[start:end + 1])


def flat_world(nao_text):
    nao_text = re.sub(r"translation [-\d.]+ [-\d.]+ [-\d.]+", "translation 0 0 0.334", nao_text, 1)
    nao_text = re.sub(r"rotation [-\d.]+ [-\d.]+ [-\d.]+ [-\d.]+", "rotation 0 0 1 0", nao_text, 1)
    nao_text = re.sub(r'customData "[^\n]*"',
                      r'customData "{\\"nm_home\\":{\\"translation\\":[0,0,0.334],\\"yaw\\":0,'
                      r'\\"bounds\\":[-6,6,-6,6]}}"', nao_text, 1)
    header = WORLD.read_text().split("Viewpoint {")[0]
    externs = "\n".join(line for line in header.splitlines()
                         if "Nao.proto" in line or "NaoPlus.proto" in line)
    world_info = header[header.index("WorldInfo {"):]
    return f"""#VRML_SIM R2025a utf8

{externs}

{world_info}Viewpoint {{ position 3 0 1.2 orientation 0 0 1 3.14159 }}
DirectionalLight {{ direction -0.4 -0.3 -0.9 intensity 1.0 }}
Solid {{
  name "probe_floor"
  translation 0 0 -0.05
  children [ Shape {{ appearance PBRAppearance {{ baseColor 0.4 0.42 0.45 roughness 1 }} geometry Box {{ size 12 12 0.1 }} }} ]
  boundingObject Box {{ size 12 12 0.1 }}
}}
{nao_text}
Robot {{ name "nao_probe_observer" supervisor TRUE controller "nao_probe_observer" }}
"""


def prepare_project(out, world_text, extra_controllers=("nm_api_robot_controller",)):
    project = out / "project"
    if project.exists():
        shutil.rmtree(project)
    (project / "worlds").mkdir(parents=True)
    controllers = project / "controllers"
    controllers.mkdir()
    for name in extra_controllers:
        (controllers / name).symlink_to(ROOT / "webots_world/controllers" / name,
                                        target_is_directory=True)
    observer = controllers / "nao_probe_observer"
    observer.mkdir()
    (observer / "nao_probe_observer.py").write_text(OBSERVER)
    (project / "protos").symlink_to(ROOT / "webots_world/protos", target_is_directory=True)
    world = project / "worlds/probe.wbt"
    world.write_text(world_text)
    return project, world


def write_fleet(out, port, binding, extra_bindings=None):
    token = out / "token"
    token.write_text("synthetic-local-probe-token\n")
    entry = dict(binding, network_id=NETWORK)
    robots = {SLOT: entry}
    robots.update(extra_bindings or {})
    config = {"api_base": f"http://127.0.0.1:{port}/api", "access_token_file": str(token),
              "input_spike_threshold": 0.5, "inference_interval_ms": 100,
              "output_hold_ms": 1500, "robots": robots}
    path = out / "fleet.json"
    path.write_text(json.dumps(config, indent=2))
    return path


def run_webots(out, world, env, timeout_s, memory_max, mode="fast"):
    log = out / "webots.log"
    command = ["webots", "--batch", f"--mode={mode}", "--no-rendering", "--minimize",
               "--stdout", "--stderr", str(world)]
    xvfb = shutil.which("xvfb-run")
    if xvfb:
        command = [xvfb, "-a", "-s", "-screen 0 1280x1024x24 +extension GLX +render -noreset",
                   *command]
    if memory_max and shutil.which("systemd-run"):
        command = ["systemd-run", "--user", "--scope", "-q", "-p", f"MemoryMax={memory_max}",
                   "-p", "MemorySwapMax=0", "env", *[f"{k}={v}" for k, v in env.items()
                                                     if k.startswith(("NM_", "WEBOTS", "PATH",
                                                                      "__GLX", "LIBGL"))],
                   *command]
    started = time.monotonic()
    before = resource.getrusage(resource.RUSAGE_CHILDREN)
    with log.open("w") as stream:
        completed = subprocess.run(command, env=env, stdout=stream, stderr=subprocess.STDOUT,
                                   timeout=timeout_s, check=False)
    after = resource.getrusage(resource.RUSAGE_CHILDREN)
    # CPU seconds of the whole Webots process tree (simulator, controllers,
    # software rendering): a cost measure that host contention does not skew.
    run_webots.cpu_s = (after.ru_utime - before.ru_utime) + (after.ru_stime - before.ru_stime)
    return completed.returncode, time.monotonic() - started, log.read_text(errors="replace")


def base_env(out, fleet, plan):
    env = dict(os.environ)
    env.update({
        "NM_WEBOTS_FLEET_CONFIG": str(fleet),
        "NM_PROBE_PLAN": json.dumps(plan),
        "NM_PROBE_TRACE": str(out / "trace.json"),
        # Keep Webots on Mesa/llvmpipe under Xvfb; never touch the NVIDIA GPU.
        "__GLX_VENDOR_LIBRARY_NAME": "mesa",
        "LIBGL_ALWAYS_SOFTWARE": "1",
    })
    return env


def angle_delta(a, b):
    return (b - a + math.pi) % (2 * math.pi) - math.pi


def window(samples, start, end):
    return [s for s in samples if start <= s["t"] < end]


def displacement(rows, key="robot", name=None):
    if len(rows) < 2:
        return 0.0
    first = rows[0][key] if name is None else rows[0][key][name]
    last = rows[-1][key] if name is None else rows[-1][key][name]
    return math.hypot(last["p"][0] - first["p"][0], last["p"][1] - first["p"][1])


def heading_change(rows, key="robot", name=None):
    """Cumulative, unwrapped heading change across consecutive samples."""
    pick = (lambda r: r[key]) if name is None else (lambda r: r[key][name])
    return sum(angle_delta(pick(a)["heading"], pick(b)["heading"]) for a, b in zip(rows, rows[1:]))


def upright_fraction(rows):
    return sum(1 for r in rows if r["robot"]["up_z"] > math.cos(math.radians(20))) / max(1, len(rows))


def spikes_by_phase(stub, channels):
    counts = {}
    for item in stub.injects:
        bucket = counts.setdefault(item["phase"], {"frames": 0, "spikes": 0})
        bucket["frames"] += 1
        bucket["spikes"] += sum(1 for c in item["spikes"] if c in channels)
    return counts


def run_flat(args, out):
    binding = site_binding()
    nao_text = nao_node_text(WORLD.read_text())
    phases = [
        (0, 12, "silent", []),
        (12, 30, "forward", [WALK_FORWARD]),
        (30, 34, "silent", []),
        (34, 46, "turn", [TURN_LEFT]),
        (46, 50, "silent", []),
        (50, 58, "posture", [GAZE_LEFT, LEFT_ARM_RAISE]),
        (58, 62, "silent", []),
        # Forward walking is still executing when the deferrals begin at 66 s.
        (62, 67, "forward", [WALK_FORWARD]),
        (67, 400, "silent", []),
    ]
    plan = {"robot": SLOT, "sample_s": 0.1, "end_s": args.duration or 150.0, "actions": [
        # Push the torso forward for 0.25 s: a real fall onto the front.
        {"t": PUSH_S, "kind": "force", "force": [55.0, 0.0, 0.0], "relative": True, "repeat": 31},
        # Lay it on its back: StandUpFromFront cannot help, a reset must.
        {"t": 120.0, "kind": "place", "translation": [0.0, 0.0, 0.12],
         "rotation": [0.0, 1.0, 0.0, -1.5708]},
    ]}
    stub = Stub(phases, args.latency_ms, defer_after_s=66.0, defer_count=4)
    server = ThreadingHTTPServer(("127.0.0.1", 0), stub.handler())
    Thread(target=server.serve_forever, daemon=True).start()
    try:
        project, world = prepare_project(out, flat_world(nao_text))
        fleet = write_fleet(out, server.server_port, binding)
        env = base_env(out, fleet, plan)
        code, wall, log = run_webots(out, world, env, args.timeout, args.memory_max)
    finally:
        server.shutdown()
        server.server_close()
    (out / "stub.json").write_text(json.dumps({"injects": stub.injects,
                                               "activity_reads": stub.activity_reads}))
    trace = json.loads((out / "trace.json").read_text()) if (out / "trace.json").exists() else {}
    samples = trace.get("samples", [])
    report = {"scenario": "flat", "returncode": code, "wall_s": round(wall, 1),
              "sim_s": trace.get("sim_s"), "observer_wall_s": trace.get("wall_s")}
    connected = re.search(r"connected robot=(\S+) network=(\S+) sensors=(\d+) actuators=(\d+)", log)
    channel_map = re.search(r"nao channel map robot=\S+ sensors=(\S+) actuators=(\S+)", log)
    body = re.search(r"nao body ready robot=\S+ (.*)", log)
    report["alignment"] = {
        "connected": connected.groups() if connected else None,
        "sensors": channel_map.group(1).split(",") if channel_map else [],
        "actuators": channel_map.group(2).split(",") if channel_map else [],
        "body": body.group(1) if body else None,
    }

    def seg(start, end):
        rows = window(samples, start, end)
        if not rows:
            return {}
        return {"displacement_m": round(displacement(rows), 3),
                "heading_change_rad": round(heading_change(rows), 3),
                "upright_fraction": round(upright_fraction(rows), 3),
                "min_up_z": min(r["robot"]["up_z"] for r in rows)}

    report["segments"] = {
        "silent_0_12": seg(2, 12), "forward_12_34": seg(12, 34), "turn_34_50": seg(34, 50),
        "posture_50_62": seg(50, 62),
        "push_recovery_100_120": seg(100, 120), "back_fall_120_end": seg(120, plan["end_s"]),
    }
    deferred_injects = [i for i in stub.injects if i["phase"] == "deferred"]
    gaps = [b["wall"] - a["wall"] for a, b in zip(deferred_injects, deferred_injects[1:])]
    reads_while_deferred = 0
    if deferred_injects:
        first, last = deferred_injects[0]["wall"], deferred_injects[-1]["wall"]
        reads_while_deferred = sum(1 for r in stub.activity_reads
                                   if first < r["wall"] <= last + 0.05)
    starts = re.findall(r"nao primitive started robot=\S+ network=\S+ primitive=(\S+)", log)
    timed = [(name, float(t)) for name, t in re.findall(
        r"nao primitive started robot=\S+ network=\S+ primitive=(\S+) sim_s=([\d.]+)", log)]
    paused = re.search(r"exploration paused .* step=(\d+)", log)
    resumed = re.search(r"exploration resumed .* step=(\d+)", log)
    pause_window = None
    if paused and resumed:
        # Frame steps use the shared 32 ms source-sequence quantum.
        start_s, end_s = int(paused.group(1)) * 0.032, int(resumed.group(1)) * 0.032
        # Any primitive executing at the pause (Forwards lasts 2.6 s) has
        # finished 3 s later; from then on the body must stand still.
        settle_s = start_s + 3.0
        pause_window = {
            "paused_sim_s": round(start_s, 2), "resumed_sim_s": round(end_s, 2),
            # Primitive-start log lines are rate-limited after the first ten,
            # so the trace below (no displacement) is the stronger evidence.
            "logged_primitive_starts_while_paused": sum(1 for _, t in timed
                                                         if start_s < t < end_s),
            # Stop before the scripted push so only standing is measured.
            "after_running_primitive_finished": seg(max(start_s, settle_s),
                                                    min(end_s, PUSH_S - 0.1)),
        }
    report["deferral"] = {
        "deferred_frames": len(deferred_injects),
        "min_gap_between_deferred_posts_s": round(min(gaps), 2) if gaps else None,
        "activity_reads_while_deferred": reads_while_deferred,
        "paused_logged": "exploration paused" in log,
        "resumed_logged": "exploration resumed" in log,
        "pause_window": pause_window,
    }
    report["primitives_started"] = {k: starts.count(k) for k in sorted(set(starts))}
    report["safety"] = {
        "falls": re.findall(r"nao fall detected robot=\S+ sim_s=\S+ kind=(\S+)", log),
        "stand_ups": len(re.findall(r"action=stand_up_from_front", log)),
        "resets": re.findall(r"nao reset to home robot=\S+ reason=(\S+)", log),
        "recovered_events": len(re.findall(r"nao recovered robot=", log)),
    }
    posture_frames = [i for i in stub.injects if i["phase"] == "posture"]
    report["closed_loop"] = {
        "posture_frames": len(posture_frames),
        "frames_with_head_yaw_left_feedback_during_gaze": sum(1 for i in posture_frames
                                                              if 20 in i["spikes"]),
        "frames_with_head_yaw_left_while_silent": sum(1 for i in stub.injects
                                                      if i["phase"] == "silent"
                                                      and 20 in i["spikes"]),
    }
    report["frames"] = {"admitted": sum(1 for i in stub.injects if i["phase"] != "deferred"),
                        "activity_reads": len(stub.activity_reads),
                        "max_spike_index": max((max(i["spikes"]) for i in stub.injects
                                                if i["spikes"]), default=None)}
    return report, log


def run_fall(args, out):
    """Repeated forward pushes on a flat floor: self-righting versus resets."""
    binding = site_binding()
    pushes = [8.0, 48.0, 88.0]
    plan = {"robot": SLOT, "sample_s": 0.1, "end_s": args.duration or 125.0,
            "actions": [{"t": t, "kind": "force", "force": [55.0, 0.0, 0.0], "relative": True,
                         "repeat": 31} for t in pushes]}
    stub = Stub([(0, 10000, "silent", [])], args.latency_ms)
    server = ThreadingHTTPServer(("127.0.0.1", 0), stub.handler())
    Thread(target=server.serve_forever, daemon=True).start()
    try:
        project, world = prepare_project(out, flat_world(nao_node_text(WORLD.read_text())))
        fleet = write_fleet(out, server.server_port, binding)
        code, wall, log = run_webots(out, world, base_env(out, fleet, plan), args.timeout,
                                     args.memory_max)
    finally:
        server.shutdown()
        server.server_close()
    samples = json.loads((out / "trace.json").read_text()).get("samples", [])
    episodes = []
    for start, end in zip(pushes, pushes[1:] + [plan["end_s"]]):
        rows = window(samples, start, end)
        stand_ups = [float(t) for t in re.findall(
            r"nao self-righting robot=\S+ sim_s=([\d.]+)", log) if start <= float(t) < end]
        resets = [float(t) for t in re.findall(
            r"nao reset to home robot=\S+ reason=\S+ sim_s=([\d.]+)", log)
            if start <= float(t) < end]
        fell = next((r["t"] for r in rows if r["robot"]["up_z"] < 0.5), None)
        upright = next((r["t"] for r in rows if fell and r["t"] > fell + 2.5
                        and r["robot"]["up_z"] > 0.94), None)
        method = None
        if upright is not None:
            method = "reset" if any(t <= upright for t in resets) else (
                "stand_up" if stand_ups else "none_needed")
        episodes.append({"push_s": start, "fell": fell is not None,
                         "stand_up_attempts": len(stand_ups), "resets": len(resets),
                         "upright_again_after_s": round(upright - start, 2) if upright else None,
                         "recovered_by": method})
    return {"scenario": "fall", "returncode": code, "wall_s": round(wall, 1),
            "episodes": episodes,
            "falls": re.findall(r"nao fall detected robot=\S+ sim_s=\S+ kind=(\S+)", log)}, log


SENSE_GROUPS = {
    "sonar": range(0, 4), "bumpers": range(4, 8), "foot_load": range(8, 12),
    "tilt": range(12, 16), "rotation": range(16, 20), "head": range(20, 24),
    "vision_on": range(24, 27), "vision_off": range(27, 30), "efference": [30], "alarm": [31],
}

PLAY_OBJECTS = ["NM_PLAY_BALL_RED", "NM_PLAY_BALL_YELLOW", "NM_PLAY_BALL_BLUE",
                "NM_PLAY_BLOCK_WHITE", "NM_PLAY_BLOCK_TALL", "NM_PLAY_CRATE", "NM_PLAY_SKITTLE",
                "NM_PLAY_ROLLER", "NM_PLAY_NPC"]


def sense_rates(stub, phases):
    """Mean input spikes per admitted frame for each channel group and phase."""
    rates = {}
    for phase in phases:
        frames = [i for i in stub.injects if i["phase"] == phase]
        if not frames:
            continue
        rates[phase] = {"frames": len(frames)}
        for group, channels in SENSE_GROUPS.items():
            channels = set(channels)
            rates[phase][group] = round(sum(sum(1 for c in f["spikes"] if c in channels)
                                            for f in frames) / len(frames), 3)
    return rates


def shared_world_text(with_play_area=True, source=None):
    text = source if source is not None else WORLD.read_text()
    if not with_play_area:
        begin = text.index("# --- NAO play area begin ---")
        end = text.index("# --- NAO play area end ---") + len("# --- NAO play area end ---")
        text = text[:begin] + text[end:]
        text = re.sub(r"  children \[\n    TouchSensor \{.*?\n  \]\n", "", text, flags=re.S)
    return text + '\nRobot { name "nao_probe_observer" supervisor TRUE controller "nao_probe_observer" }\n'


def run_world(args, out, world_text, binding, phases, plan, stub_kwargs=None, extra_env=None,
              extra_bindings=None, mode="fast"):
    networks = (NETWORK, *[b["network_id"] for b in (extra_bindings or {}).values()])
    stub = Stub(phases, args.latency_ms, networks=networks, **(stub_kwargs or {}))
    server = ThreadingHTTPServer(("127.0.0.1", 0), stub.handler())
    Thread(target=server.serve_forever, daemon=True).start()
    try:
        project, world = prepare_project(out, world_text,
                                         ("nm_api_robot_controller", "nm_ecology_supervisor"))
        fleet = write_fleet(out, server.server_port, binding, extra_bindings)
        env = base_env(out, fleet, plan)
        (out / "state").mkdir(exist_ok=True)
        env.update({
            "NM_WEBOTS_CAPABILITIES_FILE": str(ROOT / "webots_world/configs/robot_capabilities.json"),
            "NM_WEBOTS_RUNTIME_WORLD_FILE": str(out / "state/shared_fleet_neuroworld.wbt"),
        })
        env.update(extra_env or {})
        code, wall, log = run_webots(out, world, env, args.timeout, args.memory_max, mode)
    finally:
        server.shutdown()
        server.server_close()
    (out / "stub.json").write_text(json.dumps({"injects": stub.injects,
                                               "activity_reads": stub.activity_reads}))
    trace = json.loads((out / "trace.json").read_text()) if (out / "trace.json").exists() else {}
    return stub, trace, code, wall, log


UPKEEP_S, BUTTON_BALL_S, DOCK_ON_S, DOCK_OFF_S = 96.0, 100.0, 106.0, 131.0


def run_shared(args, out):
    binding = site_binding()
    phases = [
        (0, 12, "silent", []),
        (12, 62, "forward", [WALK_FORWARD]),
        (62, 66, "silent_after_walk", []),
        (66, 74, "turn", [TURN_LEFT]),
        (74, 92, "forward_2", [WALK_FORWARD]),
        (92, 400, "silent_late", []),
    ]
    home = [0.35, -5.62, 0.334]
    plan = {"robot": SLOT, "sample_s": 0.25, "end_s": args.duration or 150.0,
            "objects": PLAY_OBJECTS,
            "fields": {"lamp_on": ["NM_PLAY_LAMP_LIGHT", "on"],
                       "dock_light": ["NM_PLAY_DOCK_LIGHT", "intensity"],
                       "dock_bar": ["NM_PLAY_DOCK_BAR", "scale"],
                       "gate_angle": ["NM_PLAY_GATE", "children", "jointParameters", "position"],
                       "skittle_colour": ["NM_PLAY_SKITTLE", "children", "appearance", "baseColor"],
                       "tall_block_colour": ["NM_PLAY_BLOCK_TALL", "children", "appearance",
                                             "baseColor"]},
            "actions": [
                # Throw the yellow ball over the east wall: upkeep must return it.
                {"t": UPKEEP_S, "kind": "place", "target": "NM_PLAY_BALL_YELLOW",
                 "translation": [1.6, -5.2, 0.1], "rotation": [0, 0, 1, 0]},
                # Drop the blue ball onto the button: contact toggles the lamp on.
                {"t": BUTTON_BALL_S, "kind": "place", "target": "NM_PLAY_BALL_BLUE",
                 "translation": [-0.2, -6.55, 0.15], "rotation": [0, 0, 1, 0]},
                # Stand the NAO on the dock for 25 s, then back on its pad.
                {"t": DOCK_ON_S, "kind": "place", "translation": [-1.6, -4.75, 0.334],
                 "rotation": [0, 0, 1, 0]},
                {"t": DOCK_OFF_S, "kind": "place", "translation": home,
                 "rotation": [0, 0, 1, 3.14159]},
                # Roll the blue ball off and step the NAO onto the button: lamp off.
                {"t": DOCK_OFF_S + 3.0, "kind": "place", "target": "NM_PLAY_BALL_BLUE",
                 "translation": [0.2, -6.3, 0.13], "rotation": [0, 0, 1, 0]},
                {"t": DOCK_OFF_S + 6.0, "kind": "place", "translation": [-0.2, -6.5, 0.334],
                 "rotation": [0, 0, 1, 1.5708]},
            ]}
    stub, trace, code, wall, log = run_world(args, out, shared_world_text(True), binding, phases,
                                             plan)
    samples = trace.get("samples", [])
    report = {"scenario": "shared", "returncode": code, "wall_s": round(wall, 1),
              "sim_s": trace.get("sim_s"), "observer_wall_s": trace.get("wall_s"),
              "cpu_s": round(getattr(run_webots, "cpu_s", 0.0), 1)}
    report["pruned"] = re.findall(r"removing unbound robot slot=(\S+)", log)
    report["play_area_ready"] = (re.search(r"\[nm_play\] NAO play area ready (.*)", log) or [None, None])[1]
    report["pace"] = re.findall(r"world clock pace sim_seconds=(\S+) wall_seconds=(\S+) ratio=(\S+)x", log)

    def object_moves(start, end):
        rows = window(samples, start, end)
        if len(rows) < 2:
            return {}
        moves = {}
        for name in PLAY_OBJECTS:
            if name not in rows[0]["objects"]:
                continue
            path = sum(math.hypot(b["objects"][name]["p"][0] - a["objects"][name]["p"][0],
                                  b["objects"][name]["p"][1] - a["objects"][name]["p"][1])
                       for a, b in zip(rows, rows[1:]))
            moves[name] = {"net_m": round(displacement(rows, "objects", name), 3),
                           "path_m": round(path, 3),
                           "min_up_z": min(r["objects"][name]["up_z"] for r in rows)}
        return moves

    report["robot"] = {
        "silent_0_12": {"displacement_m": round(displacement(window(samples, 2, 12)), 3),
                        "upright_fraction": round(upright_fraction(window(samples, 2, 12)), 3)},
        "walk_12_95": {"displacement_m": round(displacement(window(samples, 12, 95)), 3),
                       "heading_change_rad": round(heading_change(window(samples, 12, 95)), 3),
                       "upright_fraction": round(upright_fraction(window(samples, 12, 95)), 3)},
    }
    report["objects_silent_0_12"] = object_moves(0.5, 12)
    report["objects_robot_driven_12_95"] = object_moves(12, 95)
    npc_rows = window(samples, 2, plan["end_s"])
    npc_speeds = []
    for a, b in zip(npc_rows, npc_rows[1:]):
        pa, pb = a["objects"]["NM_PLAY_NPC"]["p"], b["objects"]["NM_PLAY_NPC"]["p"]
        npc_speeds.append(math.hypot(pb[0] - pa[0], pb[1] - pa[1]) / max(1e-6, b["t"] - a["t"]))
    still = longest = 0.0
    for speed in npc_speeds:
        still = still + plan["sample_s"] if speed < 0.02 else 0.0
        longest = max(longest, still)
    report["npc"] = {"path_m": round(sum(v * plan["sample_s"] for v in npc_speeds), 2),
                     "mean_speed_m_s": round(sum(npc_speeds) / max(1, len(npc_speeds)), 3),
                     "longest_still_s": round(longest, 2),
                     "fraction_moving": round(sum(1 for v in npc_speeds if v >= 0.02)
                                              / max(1, len(npc_speeds)), 3)}

    def field_at(t, key):
        rows = [r for r in samples if r["t"] <= t]
        return rows[-1]["fields"].get(key) if rows else None

    yellow_after = [r for r in samples if r["t"] >= UPKEEP_S]
    returned_at = next((r["t"] for r in yellow_after
                        if math.hypot(r["objects"]["NM_PLAY_BALL_YELLOW"]["p"][0] - 0.05,
                                      r["objects"]["NM_PLAY_BALL_YELLOW"]["p"][1] + 5.05) < 0.05
                        and r["t"] > UPKEEP_S + 0.3), None)
    report["upkeep"] = {"returned_after_s": round(returned_at - UPKEEP_S, 2) if returned_at else None,
                        "log": re.findall(r"\[nm_play\] returned (.*)", log)}
    report["button"] = {"lamp_on_before": field_at(BUTTON_BALL_S - 0.5, "lamp_on"),
                        "lamp_on_after_ball": field_at(BUTTON_BALL_S + 4.0, "lamp_on"),
                        "lamp_on_after_nao_step": field_at(plan["end_s"], "lamp_on"),
                        "log": re.findall(r"\[nm_play\] button toggled (.*)", log)}
    report["dock"] = {"light_before": field_at(DOCK_ON_S - 0.5, "dock_light"),
                      "light_after_25s_contact": field_at(DOCK_OFF_S - 0.1, "dock_light"),
                      "bar_scale_after_25s_contact": field_at(DOCK_OFF_S - 0.1, "dock_bar"),
                      "light_at_end": field_at(plan["end_s"], "dock_light"),
                      "log": re.findall(r"\[nm_play\] dock contact (.*)", log)}
    gate = [r["fields"].get("gate_angle") for r in samples if r["fields"].get("gate_angle") is not None]
    report["gate"] = {"max_abs_angle_rad": round(max((abs(g) for g in gate), default=0.0), 3),
                      "final_angle_rad": gate[-1] if gate else None}
    report["colour_changes"] = {
        key: len({tuple(r["fields"][key]) for r in samples if r["fields"].get(key)})
        for key in ("skittle_colour", "tall_block_colour")}
    report["supervisor_events"] = {
        "bumps_logged": re.findall(r"\[nm_play\] summary .*bumps=(\d+)", log),
        "nudges": re.findall(r"\[nm_play\] nudged (.*)", log),
        "rearranged": re.findall(r"\[nm_play\] rearranged (.*)", log)}
    report["senses_per_frame"] = sense_rates(stub, ["silent", "forward", "silent_after_walk",
                                                     "turn", "forward_2", "silent_late"])
    report["primitives_started"] = re.findall(
        r"nao primitive started robot=\S+ network=\S+ primitive=(\S+)", log)
    report["safety"] = {"falls": re.findall(r"nao fall detected robot=\S+ sim_s=\S+ kind=(\S+)", log),
                        "resets": re.findall(r"nao reset to home robot=\S+ reason=(\S+)", log),
                        "stand_ups": len(re.findall(r"action=stand_up_from_front", log))}
    report["alignment"] = (re.search(r"connected robot=(\S+) network=(\S+) sensors=(\d+) actuators=(\d+)",
                                     log) or [None]).__getitem__(0)
    return report, log


def run_speed(args, out):
    """Fast-mode simulation speed for one world variant, outputs silent."""
    variant = args.variant
    if variant == "before":
        source = subprocess.run(["git", "-C", str(ROOT), "show",
                                 f"{args.before_ref}:webots_world/worlds/shared_fleet_neuroworld.wbt"],
                                check=True, capture_output=True, text=True).stdout
        import yaml
        profile = yaml.safe_load(subprocess.run(
            ["git", "-C", str(ROOT), "show", f"{args.before_ref}:ansible/vars/neuralmimicry-site.yml"],
            check=True, capture_output=True, text=True).stdout)
        binding = dict(profile["simulation_environment_webots_network_bindings"][SLOT])
        world_text = shared_world_text(True, source)
        extra_env = {"NM_CAMERA_RETINA_WIDTH_HEX_S_26_HEAD_CAMERA": "1",
                     "NM_CAMERA_RETINA_HEIGHT_HEX_S_26_HEAD_CAMERA": "1",
                     # The old world has no play area config to read.
                     "NM_WEBOTS_PLAY_AREA_FILE": str(out / "absent.json")}
    else:
        binding = site_binding()
        world_text = shared_world_text(variant == "nao_play_area")
        extra_env = {} if variant == "nao_play_area" else {
            "NM_WEBOTS_PLAY_AREA_FILE": str(out / "absent.json")}
    plan = {"robot": SLOT, "sample_s": 1.0, "end_s": args.duration or 90.0, "actions": []}
    stub, trace, code, wall, log = run_world(args, out, world_text, binding,
                                             [(0, 10000, "silent", [])], plan,
                                             extra_env=extra_env)
    sim_s = trace.get("sim_s") or 0.0
    observer_wall = trace.get("wall_s") or 0.0
    cpu_s = getattr(run_webots, "cpu_s", 0.0)
    return {"scenario": "speed", "variant": variant, "returncode": code,
            "sim_s": sim_s, "observer_wall_s": round(observer_wall, 2),
            "cpu_s": round(cpu_s, 1),
            "cpu_s_per_sim_s": round(cpu_s / sim_s, 3) if sim_s else None,
            "load_average_1m_at_end": round(os.getloadavg()[0], 1),
            "speed_x_realtime": round(sim_s / observer_wall, 3) if observer_wall else None,
            "process_wall_s": round(wall, 1),
            "pace_logs": re.findall(r"world clock pace sim_seconds=(\S+) wall_seconds=(\S+) ratio=(\S+)x", log),
            "connected": bool(re.search(r"connected robot=" + SLOT, log)),
            "admitted_frames": len(stub.injects)}, log


def run_pace(args, out):
    """Real-time world clock pace with the shared NAO alone or both NAOs bound."""
    binding = site_binding()
    extra = {}
    if args.variant == "both_naos":
        nao0 = site_binding(NAO_0_SLOT)
        nao0 = dict(nao0, network_id=NAO_0_NETWORK,
                    channel_labels=str(ROOT / "webots_world/configs" / nao0["channel_labels"]))
        if args.nao0_camera_ms:
            nao0["camera_interval_ms"] = args.nao0_camera_ms
        extra[NAO_0_SLOT] = nao0
    plan = {"robot": SLOT, "sample_s": 5.0, "end_s": args.duration or 120.0, "actions": []}
    phases = [(0, 10000, "silent", [])]
    if args.babble:
        # Random vocal-muscle spikes for nao_0 every 0.5 s: breath and
        # adduction most of the time, pitch, jaw, tongue and lips at random.
        # Output indices 57..64 are nao_0's muscles; the shared NAO's 16
        # outputs ignore them.
        labels = json.loads((ROOT / "webots_world/configs/nao_connectome_labels.json").read_text())
        voice = [i for i, n in enumerate(labels["output_nodes"]) if n.startswith("Voice/")]
        rng = __import__("random").Random(11)
        phases = []
        for k in range(int((args.duration or 120.0) * 2)):
            chosen = [voice[0], voice[1]] if rng.random() < 0.7 else []
            chosen += [c for c in voice[2:] if rng.random() < 0.35]
            phases.append((k * 0.5, (k + 1) * 0.5, "babble", chosen))
    extra_env = {"NM_NAO_STUB_ACOUSTICS": "1"} if args.stub_acoustics else None
    load_before = os.getloadavg()[0]
    world_text = shared_world_text(True)
    if args.body == "nao":
        # Cost comparison only: both NAOs as the stock Webots NAO.
        world_text = world_text.replace('EXTERNPROTO "../protos/NaoPlus.proto"', 'EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/softbank/nao/protos/Nao.proto"').replace("\nNaoPlus {\n", "\nNao {\n")
    stub, trace, code, wall, log = run_world(args, out, world_text, binding,
                                             phases, plan, extra_env=extra_env,
                                             extra_bindings=extra, mode="realtime")
    ratios = [float(r) for _, _, r in
              re.findall(r"world clock pace sim_seconds=(\S+) wall_seconds=(\S+) ratio=(\S+)x", log)]
    settled = sorted(ratios[1:]) or ratios
    sim_s = trace.get("sim_s") or 0.0
    observer_wall = trace.get("wall_s") or 0.0
    cpu_s = getattr(run_webots, "cpu_s", 0.0)
    report = {"scenario": "pace", "variant": args.variant, "returncode": code,
              "nao0_camera_interval_ms": (extra.get(NAO_0_SLOT) or {}).get("camera_interval_ms"),
              "pace_ratios": ratios,
              "pace_median_after_first": settled[len(settled) // 2] if settled else None,
              "sim_s": sim_s, "observer_wall_s": round(observer_wall, 1),
              "observer_ratio": round(sim_s / observer_wall, 3) if observer_wall else None,
              "cpu_s_per_sim_s": round(cpu_s / sim_s, 3) if sim_s else None,
              "load_average_1m_before": round(load_before, 1),
              "load_average_1m_after": round(os.getloadavg()[0], 1),
              "connected": re.findall(r"connected robot=(\S+) network=\S+ sensors=(\d+) actuators=(\d+)", log),
              "nao0_label_channels": re.findall(r"nao label channels[^\n]*", log),
              "naoplus_audio": re.findall(r"nao\+ audio[^\n]*", log),
              "naoplus_unconnected": re.findall(r"nao\+ devices unconnected[^\n]*", log),
              "babble": bool(args.babble), "stub_acoustics": bool(args.stub_acoustics),
              "body": args.body}
    frames = [f for f in stub.injects if f.get("network") == NAO_0_NETWORK]
    if frames:
        labels = json.loads((ROOT / "webots_world/configs/nao_connectome_labels.json").read_text())
        names = labels["sensory_nodes"]
        groups = {"vision": lambda n: ".on.r" in n or ".off.r" in n,
                  "touch": lambda n: "/Bumper/" in n or "Fsr." in n,
                  "touch_pads": lambda n: "/Touch/" in n or n == "ChestBoard/Button",
                  "hearing": lambda n: n.startswith(("Microphone/", "Hearing/")),
                  "proximity": lambda n: n.startswith("Sonar/"),
                  "vestibular": lambda n: n.startswith(("accelerometer.", "gyro.", "inertial unit.")),
                  "proprioception": lambda n: n.endswith("S") and "/" not in n}
        per_group = {}
        for group, member in groups.items():
            indices = {i for i, n in enumerate(names) if member(n)}
            per_group[group] = round(sum(sum(1 for c in f["spikes"] if c in indices)
                                         for f in frames) / len(frames), 2)
        report["nao0_frames"] = len(frames)
        report["nao0_mean_input_spikes_by_group"] = per_group
        report["nao0_non_visual_channels_spiking"] = sorted(
            {names[c] for f in frames for c in f["spikes"] if c < len(names)
             and not (".on.r" in names[c] or ".off.r" in names[c])})
    report["shared_frames"] = sum(1 for f in stub.injects if f.get("network") == NETWORK)
    return report, log


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scenario", choices=["flat", "shared", "speed", "fall", "pace"],
                        required=True)
    parser.add_argument("--variant",
                        choices=["before", "nao_only", "nao_play_area", "shared_only", "both_naos"],
                        default=None, help="speed (default nao_play_area) or pace (default "
                                           "both_naos) world variant")
    parser.add_argument("--nao0-camera-ms", type=int, default=0,
                        help="pace: nao_0 camera interval (0 keeps the site binding's)")
    parser.add_argument("--babble", action="store_true",
                        help="pace: random spikes on nao_0's vocal muscles")
    parser.add_argument("--body", choices=["naoplus", "nao"], default="naoplus",
                        help="pace: NAO+ bodies (the world's) or stock NAOs, for a cost comparison")
    parser.add_argument("--stub-acoustics", action="store_true",
                        help="pace: NM_NAO_STUB_ACOUSTICS=1 (each NAO+ hears its own voice)")
    parser.add_argument("--before-ref", default="origin/main",
                        help="git ref of the pre-change world for --variant before")
    parser.add_argument("--out", type=Path, default=ROOT / "target/qa/shared-nao-body")
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--latency-ms", type=int, default=0)
    parser.add_argument("--timeout", type=int, default=1200)
    parser.add_argument("--memory-max", default="12G")
    args = parser.parse_args()
    if args.variant is None:
        args.variant = "both_naos" if args.scenario == "pace" else "nao_play_area"
    suffix = f"-{args.variant}" if args.scenario in ("speed", "pace") else ""
    if args.scenario == "pace" and args.nao0_camera_ms:
        suffix += f"-cam{args.nao0_camera_ms}"
    if args.scenario == "pace":
        suffix += f"-{args.body}"
    out = args.out / f"{args.scenario}{suffix}-{time.strftime('%Y%m%dT%H%M%S')}"
    out.mkdir(parents=True, exist_ok=True)
    runner = {"flat": run_flat, "shared": run_shared, "speed": run_speed,
              "fall": run_fall, "pace": run_pace}[args.scenario]
    report, _ = runner(args, out)
    (out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    print(f"artefacts: {out}")


if __name__ == "__main__":
    main()
