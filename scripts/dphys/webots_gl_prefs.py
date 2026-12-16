#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Pin the OpenGL preferences Webots renders cameras with, so that a camera
image depends on the renderer only, not on what Webots guessed at first
launch.

On its first launch ([Internal] firstLaunch=true, or no preferences file)
Webots checks the renderer (WbView3D::checkRendererCapabilities). On Mesa
and llvmpipe it turns off shadows, anti-aliasing and ambient occlusion
(GTAO), and lowers the texture quality to 3. On an NVIDIA GPU it keeps the
defaults (shadows and anti-aliasing on, GTAO 2, texture quality 4). dphys
workers start with an empty HOME in their containers, so every start is a
first launch and the camera settings follow the renderer. Pinning the
"mesa" profile (the settings llvmpipe workers get today), with
firstLaunch=false, makes a GPU render comparable with an llvmpipe one.

The file is Qt's INI format (QSettings), at
${XDG_CONFIG_HOME:-$HOME/.config}/Cyberbotics/Webots-<release>.conf. Only
the pinned keys change: every other line, section and escape (such as
[%General]) is kept verbatim.

Usage::

    webots_gl_prefs.py pin [--profile mesa|none] [--conf PATH | --release R2027a]
    webots_gl_prefs.py signature [--profile mesa|none]
    webots_gl_prefs.py path [--release R2027a]

``pin`` prints the profile's signature (for the calibration cache key).
--release defaults to the first word of $WEBOTS_HOME/resources/version.txt.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import sys
from pathlib import Path

PROFILES: dict[str, dict[str, dict[str, str]]] = {
    # What Webots sets on llvmpipe at first launch (the current dphys
    # workers' settings), with the first-launch check turned off.
    "mesa": {
        "OpenGL": {
            "disableShadows": "true",
            "disableAntiAliasing": "true",
            "GTAO": "0",
            "textureQuality": "3",
            "textureFiltering": "4",
        },
        "Internal": {"firstLaunch": "false"},
    },
    "none": {},
}


def signature(profile: str) -> str:
    items = PROFILES[profile]
    if not items:
        return "none"
    text = ";".join(f"{s}/{k}={v}" for s in sorted(items) for k, v in sorted(items[s].items()))
    return f"{profile}-{hashlib.sha256(text.encode()).hexdigest()[:10]}"


def release_name(webots_home: str | None = None) -> str:
    home = webots_home or os.environ.get("WEBOTS_HOME", "/usr/local/webots")
    try:
        first = Path(home, "resources", "version.txt").read_text(encoding="utf-8").split()
    except OSError:
        first = []
    if not first:
        raise SystemExit("webots_gl_prefs: cannot read the Webots release (pass --release)")
    return first[0]


def conf_path(release: str) -> Path:
    base = os.environ.get("XDG_CONFIG_HOME") or os.path.join(os.path.expanduser("~"), ".config")
    return Path(base, "Cyberbotics", f"Webots-{release}.conf")


def apply(text: str, settings: dict[str, dict[str, str]]) -> str:
    """Set the keys in ``settings`` in INI ``text``, keeping everything else."""
    lines = text.splitlines()
    pending = {s: dict(kv) for s, kv in settings.items()}
    out: list[str] = []
    section: str | None = None

    def flush(sec: str | None) -> None:
        # Keys of this section not found in it: appended at its end, before
        # any blank lines that close it.
        if sec is None or sec not in pending:
            return
        rest = pending.pop(sec)
        if not rest:
            return
        trailing = []
        while out and out[-1].strip() == "":
            trailing.append(out.pop())
        out.extend(f"{k}={v}" for k, v in rest.items())
        out.extend(trailing)

    for line in lines:
        stripped = line.strip()
        if stripped.startswith("[") and stripped.endswith("]"):
            flush(section)
            section = stripped[1:-1]
            out.append(line)
            continue
        if section in pending and "=" in line and not stripped.startswith((";", "#")):
            key = line.split("=", 1)[0].strip()
            if key in pending[section]:
                out.append(f"{key}={pending[section].pop(key)}")
                continue
        out.append(line)
    flush(section)
    for sec in sorted(pending):
        if pending[sec]:
            if out and out[-1].strip() != "":
                out.append("")
            out.append(f"[{sec}]")
            out.extend(f"{k}={v}" for k, v in pending[sec].items())
    return "\n".join(out) + "\n"


def pin(path: Path, profile: str) -> str:
    settings = PROFILES[profile]
    if settings:
        try:
            text = path.read_text(encoding="utf-8")
        except FileNotFoundError:
            text = ""
        new = apply(text, settings)
        if new != text:
            path.parent.mkdir(parents=True, exist_ok=True)
            tmp = path.with_name(path.name + ".tmp")
            tmp.write_text(new, encoding="utf-8")
            os.replace(tmp, path)
    return signature(profile)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("pin")
    p.add_argument("--profile", choices=sorted(PROFILES), default="mesa")
    where = p.add_mutually_exclusive_group()
    where.add_argument("--conf", type=Path)
    where.add_argument("--release")
    s = sub.add_parser("signature")
    s.add_argument("--profile", choices=sorted(PROFILES), default="mesa")
    q = sub.add_parser("path")
    q.add_argument("--release")
    args = ap.parse_args(argv)
    if args.cmd == "signature":
        print(signature(args.profile))
        return 0
    if args.cmd == "path":
        print(conf_path(args.release or release_name()))
        return 0
    path = args.conf or conf_path(args.release or release_name())
    print(pin(path, args.profile))
    return 0


if __name__ == "__main__":
    sys.exit(main())
