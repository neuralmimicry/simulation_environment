#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License. See LICENSE in the project root.
"""Load each Webots world headless and fail on any WARNING or ERROR line.

Each world is copied into a scratch project together with the repository's
PROTOs, so nothing in the checkout changes. Every robot controller in the
copy is set to "<none>": the check covers parsing, PROTO expansion and node
validation, not controllers that need the AARNN cluster. A small supervisor
added to the copy steps the world once, writes a report and quits Webots. The
world counts as loaded only when that report says the world stepped. The
report also counts the nodes Webots kept inside each NmHabitat* instance.

--known-warnings names a file of accepted warnings, one per line as
"<world file name or glob><TAB><regular expression>". Each entry carries its
reason in the file. The check prints how many lines each world had accepted,
and lists entries that matched nothing so stale ones can be removed.

Usage:
  python scripts/qa/check_worlds_load.py --webots "$WEBOTS_HOME/webots" \
      webots_world/worlds/*.wbt
"""

from __future__ import annotations

import argparse
import fnmatch
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
WEBOTS_WORLD = ROOT / "webots_world"
CHECKER = "nm_ci_load_check"
REPORT = "load-report.json"
CONTROLLER_FIELD = re.compile(r'\bcontroller(\s+)"[^"]*"')
# Lines Webots writes for problems found while loading a world.
PROBLEM = re.compile(r"^\s*(\[[^\]]*\]\s*)?(WARNING|ERROR)\b")

# Controller output can be lost when Webots quits, so the checker reports
# through a file named by its controller argument.
CHECKER_SOURCE = '''\
import json
import sys

from controller import Supervisor

supervisor = Supervisor()
report = {"stepped": supervisor.step(int(supervisor.getBasicTimeStep())) != -1, "habitats": {}}
children = supervisor.getRoot().getField("children")
for index in range(children.getCount()):
    node = children.getMFNode(index)
    if node.getTypeName().startswith("NmHabitat"):
        try:
            kept = node.getBaseNodeField("children").getCount()
        except Exception as error:  # noqa: BLE001 - reported, not fatal
            kept = f"unreadable: {error}"
        report["habitats"][node.getTypeName()] = kept
with open(sys.argv[1], "w", encoding="utf-8") as out:
    json.dump(report, out)
supervisor.simulationQuit(0)
'''


def checker_node(report: Path) -> str:
    return f'''
Robot {{
  name "{CHECKER}"
  supervisor TRUE
  controller "{CHECKER}"
  controllerArgs [ "{report}" ]
}}
'''


def stage(world: Path, scratch: Path) -> Path:
    """Copy the world and the project's PROTOs into a scratch project."""
    project = scratch / world.stem
    (project / "worlds").mkdir(parents=True)
    shutil.copytree(WEBOTS_WORLD / "protos", project / "protos")
    text = world.read_text(encoding="utf-8")
    text = CONTROLLER_FIELD.sub(lambda m: f'controller{m.group(1)}"<none>"', text)
    staged = project / "worlds" / world.name
    staged.write_text(text.rstrip("\n") + "\n" + checker_node(project / REPORT), encoding="utf-8")
    controller = project / "controllers" / CHECKER
    controller.mkdir(parents=True)
    (controller / f"{CHECKER}.py").write_text(CHECKER_SOURCE, encoding="utf-8")
    (controller / "runtime.ini").write_text(
        f"[python]\nCOMMAND = {sys.executable}\n", encoding="utf-8"
    )
    return staged


def known_warnings(path: Path | None) -> list[tuple[str, re.Pattern[str]]]:
    """Accepted (world glob, pattern) pairs from a known-warnings file."""
    if path is None:
        return []
    entries = []
    for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        world, separator, pattern = line.partition("\t")
        if not separator or not pattern:
            raise SystemExit(f"{path}:{number}: expected <world><TAB><regular expression>")
        entries.append((world, re.compile(pattern)))
    return entries


def decoded(data: str | bytes | None) -> str:
    if isinstance(data, bytes):
        return data.decode(errors="replace")
    return data or ""


def check(webots: str, world: Path, scratch: Path, timeout: float) -> tuple[list[str], dict]:
    """Problem lines and the checker's report for one world."""
    staged = stage(world, scratch)
    report_path = staged.parent.parent / REPORT
    command = [
        webots,
        "--batch",
        "--mode=fast",
        "--no-rendering",
        "--minimize",
        "--stdout",
        "--stderr",
        str(staged),
    ]
    if not os.environ.get("DISPLAY") and shutil.which("xvfb-run"):
        command = ["xvfb-run", "-a", "-s", "-screen 0 1280x720x24 +extension GLX +render"] + command
    try:
        result = subprocess.run(
            command, capture_output=True, text=True, timeout=timeout, check=False
        )
    except subprocess.TimeoutExpired as error:
        output = decoded(error.stdout) + decoded(error.stderr)
        return [f"timed out after {timeout:.0f} s"] + output.splitlines()[-30:], {}
    output = result.stdout + result.stderr
    # Webots repeats some console lines; report each once.
    problems = list(dict.fromkeys(line for line in output.splitlines() if PROBLEM.match(line)))
    try:
        report = json.loads(report_path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        report = {}
    if not report.get("stepped"):
        problems.append(f"the load check supervisor did not step the world (exit {result.returncode})")
        problems.extend(output.splitlines()[-30:])
    elif result.returncode != 0:
        problems.append(f"webots exited with {result.returncode}")
    return problems, report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    parser.add_argument("worlds", nargs="+", type=Path)
    parser.add_argument("--webots", default="webots", help="Webots launcher to run")
    # A world that fails to parse leaves Webots running without it, so the
    # timeout is what ends that case.
    parser.add_argument("--timeout", type=float, default=180.0, help="seconds per world")
    parser.add_argument("--known-warnings", type=Path, help="accepted warnings file")
    args = parser.parse_args()
    accepted = known_warnings(args.known_warnings)
    used: set[tuple[str, re.Pattern[str]]] = set()

    failed = 0
    with tempfile.TemporaryDirectory(prefix="nm-world-load-") as scratch:
        for world in args.worlds:
            problems, report = check(args.webots, world.resolve(), Path(scratch), args.timeout)
            rules = [(name, pattern) for name, pattern in accepted if fnmatch.fnmatch(world.name, name)]
            known = []
            for line in problems:
                for rule in rules:
                    if rule[1].search(line):
                        known.append(line)
                        used.add(rule)
                        break
            problems = [line for line in problems if line not in known]
            note = f" ({len(known)} known warnings accepted)" if known else ""
            if report.get("habitats"):
                kept = ", ".join(f"{name} keeps {count}" for name, count in report["habitats"].items())
                note += f"; habitat children: {kept}"
            if problems:
                failed += 1
                print(f"FAIL {world}{note}")
                for line in problems:
                    print(f"  {line}")
            else:
                print(f"ok   {world}{note}")
    for name, pattern in accepted:
        if (name, pattern) not in used:
            print(f"note: known warning not seen, consider removing it: {name}\t{pattern.pattern}")
    if failed:
        print(f"{failed} of {len(args.worlds)} worlds did not load cleanly", file=sys.stderr)
        return 1
    print(f"all {len(args.worlds)} worlds loaded without unexpected warnings")
    return 0


if __name__ == "__main__":
    sys.exit(main())
