#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License. See LICENSE in the project root.
"""Local stand-in for the AARNN API sensory-inject and activity endpoints.

Not a brain: it admits every frame, counts spike indices per network and
returns seeded random output indices, so the Webots robots are bound and
driven end to end while the pace of the physics is measured. No faults.
"""
import json, random, sys, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

OUTPUTS = {"neuralmimicry-shared-snn": 16, "nao_0": 16, "celegans_0": 96,
           "drosophila_banc_0": 48, "drosophila_fafb_0": 48, "zebrafish_0": 32}
START = time.monotonic()
random.seed(1)
LOCK = threading.Lock()
STATS = {n: {"inject": 0, "admitted": 0, "activity": 0,
             "spikes": 0, "max_index": -1, "steps": 0} for n in OUTPUTS}
LOG = open(sys.argv[2], "a", buffering=1)


def elapsed():
    return time.monotonic() - START


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *args):
        pass

    def reply(self, status, payload):
        body = json.dumps(payload).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0))
        request = json.loads(self.rfile.read(length) or b"{}")
        network = request.get("network_id", "")
        if urlparse(self.path).path != "/api/simulation/aer/inject" or network not in OUTPUTS:
            return self.reply(404, {"error": "unknown network"})
        if not self.headers.get("Authorization", "").startswith("Bearer "):
            return self.reply(401, {"error": "no token"})
        with LOCK:
            s = STATS[network]
            s["inject"] += 1
            s["admitted"] += 1
            spikes = request.get("spike_indices", [])
            s["spikes"] += len(spikes)
            if spikes:
                s["max_index"] = max(s["max_index"], max(spikes))
        self.reply(200, {"status": "accepted"})

    def do_GET(self):
        url = urlparse(self.path)
        network = parse_qs(url.query).get("network_id", [""])[0]
        if url.path != "/api/activity" or network not in OUTPUTS:
            return self.reply(404, {"error": "unknown network"})
        with LOCK:
            s = STATS[network]
            s["activity"] += 1
            s["steps"] += 1
            step = s["steps"]
        count = OUTPUTS[network]
        indices = sorted(random.sample(range(count), k=max(1, count // 4)))
        self.reply(200, {"network_id": network, "sim_step": step, "output": {"indices": indices}})


def report():
    while True:
        time.sleep(10)
        with LOCK:
            LOG.write(json.dumps({"t_s": round(elapsed(), 1), "stats": STATS}) + "\n")


threading.Thread(target=report, daemon=True).start()
ThreadingHTTPServer(("127.0.0.1", int(sys.argv[1])), Handler).serve_forever()
