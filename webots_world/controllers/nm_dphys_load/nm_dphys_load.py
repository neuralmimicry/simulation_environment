# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Synthetic motor load for distributed-physics trials.

Drives every motor of its robot with a slow sinusoid around the zero pose,
so each body keeps changing its contacts the way an active controller does.
It holds no state: the phase comes from the shared world clock, so a robot
handed to another physics worker resumes the same motion.

This stands in for nm_api_robot_controller in pace trials only; production
keeps the existing controllers. NM_DPHYS_LOAD_RANGE_MS also samples the
robot's distance and light sensors at that period, to include their ray cost.
"""

import math
import os

from controller import DistanceSensor, LightSensor, Motor, Robot

robot = Robot()
basic = int(robot.getBasicTimeStep())
step = basic * max(1, int(os.environ.get("NM_DPHYS_LOAD_STEP_MULT", "4")))
freq = float(os.environ.get("NM_DPHYS_LOAD_HZ", "0.8"))
amp_cap = float(os.environ.get("NM_DPHYS_LOAD_AMP", "0.25"))

# Sensing cost, as nm_api_robot_controller would pay it: distance and light
# sensors cast rays through the physics scene on every sample. Off by default;
# NM_DPHYS_LOAD_RANGE_MS=32 is fleet-pace setting (d).
range_ms = int(os.environ.get("NM_DPHYS_LOAD_RANGE_MS", "0"))
motors = []
ranged = 0
for i in range(robot.getNumberOfDevices()):
    dev = robot.getDeviceByIndex(i)
    if range_ms > 0 and isinstance(dev, (DistanceSensor, LightSensor)):
        dev.enable(max(basic, range_ms - range_ms % basic))
        ranged += 1
        continue
    if not isinstance(dev, Motor):
        continue
    lo, hi = dev.getMinPosition(), dev.getMaxPosition()
    centre = 0.0
    amp = amp_cap
    if lo < hi:
        centre = min(max(0.0, lo), hi)
        amp = min(amp_cap, 0.25 * (hi - lo))
    motors.append((dev, centre, amp, lo, hi, (i * 0.61) % (2 * math.pi)))



EXIT_REQUEST = (os.path.join(os.environ["NM_DPHYS_CTL_DIR"], robot.getName() + ".exit")
                if os.environ.get("NM_DPHYS_CTL_DIR") else None)


def exit_requested():
    """Clean exit before a handoff (see nm_api_robot_controller)."""
    if EXIT_REQUEST is None:
        return False
    try:
        with open(EXIT_REQUEST) as f:
            token = f.read().strip()
    except OSError:
        return False
    ack = EXIT_REQUEST + "_ack"
    with open(ack + ".tmp", "w") as f:
        f.write(token + "\n")
    os.replace(ack + ".tmp", ack)
    return True


while robot.step(step) != -1:
    if exit_requested():
        break
    t = robot.getTime()
    for dev, centre, amp, lo, hi, phase in motors:
        target = centre + amp * math.sin(2 * math.pi * freq * t + phase)
        if lo < hi:
            target = min(max(target, lo), hi)
        dev.setPosition(target)
