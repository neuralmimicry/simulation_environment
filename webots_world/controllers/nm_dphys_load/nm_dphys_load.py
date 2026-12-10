# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Synthetic motor load for distributed-physics trials.

Drives every motor of its robot with a slow sinusoid around the zero pose,
so each body keeps changing its contacts the way an active controller does.
It holds no state: the phase comes from the shared world clock, so a robot
handed to another physics worker resumes the same motion.

This stands in for nm_api_robot_controller in pace trials only; production
keeps the existing controllers.
"""

import math
import os

from controller import Motor, Robot

robot = Robot()
basic = int(robot.getBasicTimeStep())
step = basic * max(1, int(os.environ.get("NM_DPHYS_LOAD_STEP_MULT", "4")))
freq = float(os.environ.get("NM_DPHYS_LOAD_HZ", "0.8"))
amp_cap = float(os.environ.get("NM_DPHYS_LOAD_AMP", "0.25"))

motors = []
for i in range(robot.getNumberOfDevices()):
    dev = robot.getDeviceByIndex(i)
    if not isinstance(dev, Motor):
        continue
    lo, hi = dev.getMinPosition(), dev.getMaxPosition()
    centre = 0.0
    amp = amp_cap
    if lo < hi:
        centre = min(max(0.0, lo), hi)
        amp = min(amp_cap, 0.25 * (hi - lo))
    motors.append((dev, centre, amp, lo, hi, (i * 0.61) % (2 * math.pi)))

while robot.step(step) != -1:
    t = robot.getTime()
    for dev, centre, amp, lo, hi, phase in motors:
        target = centre + amp * math.sin(2 * math.pi * freq * t + phase)
        if lo < hi:
            target = min(max(target, lo), hi)
        dev.setPosition(target)
