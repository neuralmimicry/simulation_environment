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
added to the copy steps the world once and quits Webots. The world counts as
loaded only when that supervisor ran.

--known-warnings names a file of accepted warnings, one per line as
"<world file name><TAB><regular expression>". Each entry carries its reason
in the file, and the check prints how many lines each world had accepted.

Usage:
  python scripts/qa/check_worlds_load.py --webots "$WEBOTS_HOME/webots" \
      webots_world/worlds/*.wbt
"""

from __future__ import annotations

import argparse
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
LOADED = f"{CHECKER}: world stepped"
CONTROLLER_FIELD = re.compile(r'\bcontroller(\s+)"[^"]*"')
# Lines Webots writes for problems found while loading a world.
PROBLEM = re.compile(r"^\s*(\[[^\]]*\]\s*)?(WARNING|ERROR)\b")

CHECKER_SOURCE = f'''\
from controller import Supervisor

supervisor = Supervisor()
if supervisor.step(int(supervisor.getBasicTimeStep())) != -1:
    print("{LOADED}", flush=True)
supervisor.simulationQuit(0)
'''

CHECKER_NODE = f'''
Robot {{
  name "{CHECKER}"
  supervisor TRUE
  controller "{CHECKER}"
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
    staged.write_text(text.rstrip("\n") + "\n" + CHECKER_NODE, encoding="utf-8")
    controller = project / "controllers" / CHECKER
    controller.mkdir(parents=True)
    (controller / f"{CHECKER}.py").write_text(CHECKER_SOURCE, encoding="utf-8")
    (controller / "runtime.ini").write_text(
        f"[python]\nCOMMAND = {sys.executable}\n", encoding="utf-8"
    )
    return staged


def known_warnings(path: Path | None) -> list[tuple[str, re.Pattern[str]]]:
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


def check(webots: str, world: Path, scratch: Path, timeout: float) -> list[str]:
    staged = stage(world, scratch)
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
        output = (error.stdout or "") + (error.stderr or "")
        if isinstance(output, bytes):
            output = output.decode(errors="replace")
        return [f"timed out after {timeout:.0f} s"] + output.splitlines()[-20:]
    output = result.stdout + result.stderr
    problems = [line for line in output.splitlines() if PROBLEM.match(line)]
    if LOADED not in output:
        problems.append(f"the load check supervisor never stepped (exit {result.returncode})")
        problems.extend(output.splitlines()[-20:])
    elif result.returncode != 0:
        problems.append(f"webots exited with {result.returncode}")
    return problems


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    parser.add_argument("worlds", nargs="+", type=Path)
    parser.add_argument("--webots", default="webots", help="Webots launcher to run")
    parser.add_argument("--timeout", type=float, default=300.0, help="seconds per world")
    parser.add_argument("--known-warnings", type=Path, help="accepted warnings file")
    args = parser.parse_args()
    accepted = known_warnings(args.known_warnings)

    failed = 0
    with tempfile.TemporaryDirectory(prefix="nm-world-load-") as scratch:
        for world in args.worlds:
            problems = check(args.webots, world.resolve(), Path(scratch), args.timeout)
            rules = [pattern for name, pattern in accepted if name == world.name]
            known = [line for line in problems if any(rule.search(line) for rule in rules)]
            problems = [line for line in problems if line not in known]
            note = f" ({len(known)} known warnings accepted)" if known else ""
            if problems:
                failed += 1
                print(f"FAIL {world}{note}")
                for line in problems:
                    print(f"  {line}")
            else:
                print(f"ok   {world}{note}")
    if failed:
        print(f"{failed} of {len(args.worlds)} worlds did not load cleanly", file=sys.stderr)
        return 1
    print(f"all {len(args.worlds)} worlds loaded without unexpected warnings")
    return 0


if __name__ == "__main__":
    sys.exit(main())
