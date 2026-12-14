# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Calibration run of a distributed-physics worker.

The NAO waves its head and arms every 32 ms (as the aarch64 nao_active test
world does), which keeps its physics island awake, so the run measures what
one physics worker can solve on this host, in this runtime image, now. After
NM_DPHYS_CALIBRATION_WARMUP_S of sim time (default 1 s) it times
NM_DPHYS_CALIBRATION_SIM_S of sim time (default 20 s) and writes

  {"step_rate": sim_s / wall_s, "basic_ms": ..., "sim_s": ..., "wall_s": ...,
   "webots": WEBOTS_VERSION, "arch": uname -m}

to NM_DPHYS_CALIBRATION_OUT, then quits. The coordinator divides a worker's
step_rate by its reference rate (one waving NAO on the reference core) to get
the worker's speed.
"""

from __future__ import annotations

import json
import math
import os
import platform
import time

from controller import Supervisor

robot = Supervisor()
basic = int(robot.getBasicTimeStep())
step = 4 * basic
warmup = float(os.environ.get("NM_DPHYS_CALIBRATION_WARMUP_S", "1"))
target = float(os.environ.get("NM_DPHYS_CALIBRATION_SIM_S", "20"))
out = os.environ.get("NM_DPHYS_CALIBRATION_OUT", "calibration.json")
head = robot.getDevice("HeadYaw")
left = robot.getDevice("LShoulderPitch")
right = robot.getDevice("RShoulderPitch")
w = 2.0 * math.pi * 0.5
t0 = None
sim0 = 0.0
while robot.step(step) != -1:
    t = robot.getTime()
    head.setPosition(1.0 * math.sin(w * t))
    left.setPosition(1.4 + 0.5 * math.sin(w * t))
    right.setPosition(1.4 - 0.5 * math.sin(w * t))
    if t0 is None and t >= warmup:
        t0, sim0 = time.monotonic(), t
    if t0 is not None and t - sim0 >= target:
        wall = time.monotonic() - t0
        result = {"step_rate": round((t - sim0) / wall, 4), "basic_ms": basic,
                  "sim_s": round(t - sim0, 3), "wall_s": round(wall, 3),
                  "webots": os.environ.get("WEBOTS_VERSION", ""), "arch": platform.machine()}
        tmp = out + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(result, f)
        os.replace(tmp, out)
        print("nm_dphys_calibrate " + json.dumps(result), flush=True)
        robot.simulationQuit(0)
        robot.step(step)
        break
