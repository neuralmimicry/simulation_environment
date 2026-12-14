#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Viewer-side check of the merged stream: one copy of each robot, no ghost
avatars, every update ID present in the scene, robot positions tracked."""
import asyncio
import json
import re
import sys

import websockets

ROBOT_RE = re.compile(r"<Robot id='n(\d+)'[^>]*?translation='([^']*)'[^>]*?name=\"(AARNN_[^\"]+)\"")
ID_RE = re.compile(r"\bid='n(\d+)'")


async def main(url, seconds):
    async with websockets.connect(url, max_size=None) as ws:
        await ws.send("w3d")
        ids, robots, report = set(), {}, {"unknown_update_ids": 0, "updates": 0, "events": []}
        root_of = {}  # a node or delete message may come before the first model
        loop = asyncio.get_running_loop()
        end = loop.time() + seconds
        while loop.time() < end:
            try:
                msg = await asyncio.wait_for(ws.recv(), timeout=max(0.1, end - loop.time()))
            except asyncio.TimeoutError:
                break
            if msg.startswith("model:"):
                ids = {int(i) for i in ID_RE.findall(msg)}
                for rid, tr, name in ROBOT_RE.findall(msg):
                    robots.setdefault(name, []).append(int(rid))
                report["model_robots"] = {n: len(v) for n, v in robots.items()}
                report["ghosts_in_model"] = msg.count("NM_GHOST_")
                root_of = {v[0]: n for n, v in robots.items()}
            elif msg.startswith("node:"):
                xml = msg.split(":", 2)[2]
                new = {int(i) for i in ID_RE.findall(xml)}
                ids |= new
                m = ROBOT_RE.search(xml)
                if m:
                    root_of[int(m.group(1))] = m.group(3)
                    report["events"].append(f"add {m.group(3)} id={m.group(1)}")
            elif msg.startswith("delete:"):
                nid = int(msg[7:])
                if nid in root_of:
                    report["events"].append(f"delete {root_of[nid]} id={nid}")
            elif msg.startswith("application/json:"):
                data = json.loads(msg[17:])
                for u in data.get("updates", []):
                    report["updates"] += 1
                    if u["id"] not in ids:
                        report["unknown_update_ids"] += 1
                    if u["id"] in root_of and "translation" in u:
                        report.setdefault("last_pos", {})[root_of[u["id"]]] = u["translation"]
        print(json.dumps(report, indent=1))


asyncio.run(main(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 20))
