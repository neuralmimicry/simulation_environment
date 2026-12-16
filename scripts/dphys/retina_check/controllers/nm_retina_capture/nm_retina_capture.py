# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Save raw camera frames for the retina comparison (run_check.sh).

The cameras named in the controller's first argument (comma-separated; the
world gives each robot its own), else in NM_RETINA_CAMERAS (default: the
fly's l_eye_cam and r_eye_cam, the NAO's CameraTop), are sampled every
NM_RETINA_PERIOD_MS (default 64, the live world's camera period) after a
NM_RETINA_WARMUP_MS settle (default 512), NM_RETINA_FRAMES times (default
16). Frames go to $NM_RETINA_OUT/<robot>/<camera>/<n>.bgra (Webots' BGRA
bytes, row-major) with meta.json (width, height, frames, times). When every
robot in NM_RETINA_ROBOTS (default rc_fly,rc_nao) has written its done file,
the simulation quits.
"""

from __future__ import annotations

import json
import os
import sys
from pathlib import Path

from controller import Node, Supervisor  # type: ignore[import-not-found]


def main() -> int:
    robot = Supervisor()  # the world makes both robots supervisors, to quit
    step = int(robot.getBasicTimeStep())
    out = Path(os.environ["NM_RETINA_OUT"])
    period = max(step, int(os.environ.get("NM_RETINA_PERIOD_MS", "64")))
    frames = int(os.environ.get("NM_RETINA_FRAMES", "16"))
    warmup = int(os.environ.get("NM_RETINA_WARMUP_MS", "512"))
    names = sys.argv[1] if len(sys.argv) > 1 else os.environ.get("NM_RETINA_CAMERAS", "l_eye_cam,r_eye_cam,CameraTop")
    robots = [r for r in os.environ.get("NM_RETINA_ROBOTS", "rc_fly,rc_nao").split(",") if r]
    name = robot.getName()
    cams = []
    # Look cameras up by name: enumerating every device fails on a Webots
    # without the fork's Microphone node (getDeviceByIndex raises KeyError).
    for cam in (n for n in names.split(",") if n):
        dev = robot.getDevice(cam)
        if dev is not None and dev.getNodeType() == Node.CAMERA:
            dev.enable(period)
            cams.append(dev)
    if not cams:
        print(f"nm_retina_capture: no camera of {names!r} on {name}", file=sys.stderr)
        return 1
    mine = out / name
    mine.mkdir(parents=True, exist_ok=True)
    meta = {c.getName(): {"width": c.getWidth(), "height": c.getHeight(), "frames": 0, "times_ms": []} for c in cams}
    for c in cams:
        (mine / c.getName()).mkdir(exist_ok=True)
    taken = 0
    next_ms = warmup
    t = 0
    while robot.step(step) != -1:
        t += step
        if taken < frames and t >= next_ms:
            for c in cams:
                image = c.getImage()
                if image is None:
                    continue
                n = meta[c.getName()]["frames"]
                (mine / c.getName() / f"{n:03d}.bgra").write_bytes(bytes(image))
                meta[c.getName()]["frames"] = n + 1
                meta[c.getName()]["times_ms"].append(t)
            taken += 1
            next_ms += period
            if taken == frames:
                (mine / "meta.json").write_text(json.dumps(meta, indent=1, sort_keys=True))
                (mine / "done").write_text("")
        if taken >= frames and all((out / r / "done").exists() for r in robots):
            robot.simulationQuit(0)
    return 0


if __name__ == "__main__":
    sys.exit(main())
