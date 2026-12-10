#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License. See LICENSE in the project root.
"""Summarise pace runs: per-step milliseconds from Webots' performance log,
the supervisor's pace ratios and contact counts."""
import re, sys, pathlib, statistics
root = pathlib.Path(sys.argv[1])
labels = sys.argv[2:] or sorted(p.name for p in (root).iterdir() if p.is_dir())
print(f"{'run':22} {'steps':>6} {'speed':>7} {'pace':>13} {'phys':>6} {'pre':>5} {'post':>5} {'super':>6} {'ctrls':>6} {'rend':>6}  contacts")
for label in labels:
    d = root / label
    perf = d / "perf.log"
    row = {}
    if perf.exists():
        text = perf.read_text()
        m = re.search(r"Average speed factor: ([0-9.e+-]+)x", text)
        row["speed"] = float(m.group(1)) if m else float("nan")
        hdr = [l for l in text.splitlines() if l.startswith("<mode>")]
        tot = [l for l in text.splitlines() if l.startswith("TOT")]
        if hdr and tot:
            cols = re.findall(r"<([^>]+)>", hdr[0])
            vals = tot[0].split()
            data = dict(zip(cols, vals))
            steps = float(data["stepsCount"])
            row["steps"] = int(steps)
            g = lambda k: float(data.get(k, "nan")) / steps if steps else float("nan")
            row["phys"] = g("physics(ms)"); row["pre"] = g("prePhysics(ms)"); row["post"] = g("postPhysics(ms)")
            row["super"] = g("controller:nm_ecology_supervisor(ms)")
            row["ctrls"] = g("controller:nm_api_robot_controller(ms)") if "controller:nm_api_robot_controller(ms)" in data else 0.0
            row["rend"] = g("mainRendering(ms)")
    log = (d / "webots.log").read_text(errors="replace") if (d / "webots.log").exists() else ""
    ratios = [float(x) for x in re.findall(r"ratio=([0-9.e+-]+)x", log)]
    pace = ""
    if len(ratios) >= 2:
        later = ratios[1:]
        pace = f"{min(later):.3f}-{max(later):.3f}"
    elif ratios:
        pace = f"{ratios[0]:.3f}"
    contacts = {}
    for name, mean in re.findall(r"contacts robot=(\S+) mean=([0-9.e+-]+)", log):
        contacts.setdefault(name, []).append(float(mean))
    cstr = " ".join(f"{n.replace('AARNN_','').replace('NETWORK_','')}={statistics.mean(v):.1f}" for n, v in contacts.items())
    f = lambda k, w=6, p=1: f"{row[k]:{w}.{p}f}" if k in row else " " * (w - 1) + "-"
    print(f"{label:22} {row.get('steps', '-'):>6} {f('speed',7,3)} {pace:>13} {f('phys')} {f('pre',5)} {f('post',5)} {f('super')} {f('ctrls')} {f('rend')}  {cstr}")
