# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Hold UDP 0.0.0.0:50050 while the private test engine runs.

An AARNN node that cannot reach its configured orchestrator falls back to
listening for discovery beacons on this port and would accept any beacon on
the LAN, including a production orchestrator's. Holding the port makes that
fallback fail, so the test node can only ever join the test orchestrator.
Beacons seen here are logged (address only) and dropped.
"""
import socket, sys
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("0.0.0.0", 50050))
print("udp guard holding 0.0.0.0:50050", flush=True)
seen = set()
while True:
    data, src = s.recvfrom(1024)
    if src[0] not in seen:
        seen.add(src[0])
        print(f"beacon from {src[0]} dropped ({len(data)} bytes)", flush=True)
