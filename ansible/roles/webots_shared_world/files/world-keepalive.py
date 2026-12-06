#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License. See LICENSE in the project root.
"""Resume the shared Webots world when something has left it paused.

The shared world is the body of the AARNN shared brain: the NAO streams its
senses to the brain and acts on its output. Any W3D stream viewer can pause
the simulation from its toolbar, and nothing resumed it. On 6 Dec 2026 a
viewer paused the world at 17:02 UTC and the NAO was cut off from the brain
for 4.5 hours.

A systemd timer runs this check every minute. The world counts as paused
only when both of these hold:

* the service's cgroup used almost no CPU over a short sample (a stepping
  world uses about one core; a paused one uses next to none);
* the ecology supervisor logged no world-clock pace line within the window
  (it logs one about every 30 s of wall time while the world steps).

The check then sends ``real-time:-1`` over the local W3D socket, the command
the viewer's play button sends, and logs that it did. To keep the world
paused on purpose, create the hold file: the check then only reports.
"""

from __future__ import annotations

import argparse
import base64
import os
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

PACE_MARKER = "[nm_ecology] world clock pace"
RESUME_COMMAND = "real-time:-1"


def ws_text_frame(text: str, mask: bytes) -> bytes:
    """A single masked client-to-server WebSocket text frame (RFC 6455)."""
    payload = text.encode()
    if len(mask) != 4:
        raise ValueError("a WebSocket mask is four bytes")
    length = len(payload)
    if length < 126:
        header = bytes([0x81, 0x80 | length])
    elif length < 65536:
        header = bytes([0x81, 0x80 | 126]) + struct.pack(">H", length)
    else:
        raise ValueError("command too long")
    masked = bytes(byte ^ mask[i % 4] for i, byte in enumerate(payload))
    return header + mask + masked


def send_stream_command(port: int, command: str, timeout: float = 5.0) -> None:
    """Send one command to the local Webots W3D stream server, then close."""
    with socket.create_connection(("127.0.0.1", port), timeout=timeout) as conn:
        key = base64.b64encode(os.urandom(16)).decode()
        conn.sendall(
            (
                "GET / HTTP/1.1\r\n"
                f"Host: 127.0.0.1:{port}\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                f"Sec-WebSocket-Key: {key}\r\n"
                "Sec-WebSocket-Version: 13\r\n\r\n"
            ).encode()
        )
        response = b""
        while b"\r\n\r\n" not in response:
            chunk = conn.recv(4096)
            if not chunk:
                break
            response += chunk
        status = response.split(b"\r\n", 1)[0]
        if b" 101 " not in status + b" ":
            raise ConnectionError(f"stream server refused the upgrade: {status[:80]!r}")
        conn.sendall(ws_text_frame(command, os.urandom(4)))
        conn.sendall(bytes([0x88, 0x80]) + os.urandom(4))  # masked close, no body


def world_is_paused(cpu_cores: float, pace_seen: bool, cpu_threshold: float) -> bool:
    """Paused only when the world is both idle and silent."""
    return cpu_cores < cpu_threshold and not pace_seen


def systemctl_show(service: str, prop: str) -> str:
    out = subprocess.run(
        ["systemctl", "show", service, "-p", prop, "--value"],
        capture_output=True,
        text=True,
        timeout=15,
        check=True,
    )
    return out.stdout.strip()


def service_age_seconds(service: str) -> float | None:
    """Seconds since the service became active, or None when it is not active."""
    if systemctl_show(service, "ActiveState") != "active":
        return None
    entered_us = int(systemctl_show(service, "ActiveEnterTimestampMonotonic") or 0)
    return time.monotonic() - entered_us / 1_000_000


def cgroup_cpu_cores(service: str, sample_seconds: float) -> float:
    """Average CPU cores the service's cgroup used over the sample."""
    cgroup = systemctl_show(service, "ControlGroup")
    stat = Path("/sys/fs/cgroup") / cgroup.lstrip("/") / "cpu.stat"

    def usage_us() -> int:
        for line in stat.read_text().splitlines():
            name, _, value = line.partition(" ")
            if name == "usage_usec":
                return int(value)
        raise RuntimeError(f"no usage_usec in {stat}")

    start, began = usage_us(), time.monotonic()
    time.sleep(sample_seconds)
    end, elapsed = usage_us(), time.monotonic() - began
    return (end - start) / 1_000_000 / max(elapsed, 1e-6)


def pace_logged_within(service: str, window_seconds: int) -> bool:
    since = int(time.time()) - window_seconds
    out = subprocess.run(
        ["journalctl", "-u", service, "--since", f"@{since}", "--no-pager", "-o", "cat"],
        capture_output=True,
        text=True,
        timeout=30,
        check=True,
    )
    return PACE_MARKER in out.stdout


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    parser.add_argument("--service", default="nm-webots-shared-world.service")
    parser.add_argument("--port", type=int, default=1234)
    parser.add_argument("--window", type=int, default=180, help="seconds without a pace line")
    parser.add_argument("--sample", type=float, default=3.0, help="CPU sample seconds")
    parser.add_argument("--cpu-threshold", type=float, default=0.05, help="cores")
    parser.add_argument("--hold-file", default="/run/neuralmimicry/webots-world-hold")
    parser.add_argument("--dry-run", action="store_true", help="report, never resume")
    args = parser.parse_args(argv)

    age = service_age_seconds(args.service)
    if age is None or age < args.window:
        return 0  # not running (systemd restarts it) or still loading the world
    cpu = cgroup_cpu_cores(args.service, args.sample)
    pace = pace_logged_within(args.service, args.window)
    if not world_is_paused(cpu, pace, args.cpu_threshold):
        return 0
    state = f"cpu_cores={cpu:.3f} pace_line_within_{args.window}s={pace}"
    if os.path.exists(args.hold_file):
        print(f"shared world paused and held by {args.hold_file}; not resuming ({state})")
        return 0
    if args.dry_run:
        print(f"shared world paused; dry run, not resuming ({state})")
        return 0
    try:
        send_stream_command(args.port, RESUME_COMMAND)
    except OSError as error:
        print(f"shared world paused; resume failed: {error} ({state})", file=sys.stderr)
        return 1
    print(f"shared world was paused; sent {RESUME_COMMAND} on port {args.port} ({state})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
