#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Stdlib-only WebSocket client: send "w3d" to a Webots W3D streaming server, expect "model:"."""
import base64, os, socket, struct, sys, time

host, port = sys.argv[1], int(sys.argv[2])
deadline = time.time() + float(sys.argv[3] if len(sys.argv) > 3 else 120)
while True:
    try:
        s = socket.create_connection((host, port), timeout=30)
        break
    except OSError:
        if time.time() > deadline:
            print("W3D_FAIL cannot connect"); sys.exit(2)
        time.sleep(1)
key = base64.b64encode(os.urandom(16)).decode()
s.sendall((f"GET / HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
           f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
buf = b""
while b"\r\n\r\n" not in buf:
    d = s.recv(4096)
    if not d:
        print("W3D_FAIL closed during handshake"); sys.exit(2)
    buf += d
head, buf = buf.split(b"\r\n\r\n", 1)
print("handshake:", head.split(b"\r\n")[0].decode())

def recv_exact(n):
    global buf
    while len(buf) < n:
        d = s.recv(1 << 20)
        if not d:
            raise EOFError
        buf += d
    out, buf = buf[:n], buf[n:]
    return out

def send(op, payload):
    mask = os.urandom(4)
    n = len(payload)
    hdr = bytes([0x80 | op])
    hdr += bytes([0x80 | n]) if n < 126 else (bytes([0x80 | 126]) + struct.pack(">H", n) if n < 65536 else bytes([0x80 | 127]) + struct.pack(">Q", n))
    s.sendall(hdr + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(payload)))

def recv_message():
    data, first_op = b"", None
    while True:
        b1, b2 = recv_exact(2)
        op, n = b1 & 0x0F, b2 & 0x7F
        if n == 126:
            n = struct.unpack(">H", recv_exact(2))[0]
        elif n == 127:
            n = struct.unpack(">Q", recv_exact(8))[0]
        mask = recv_exact(4) if b2 & 0x80 else None
        payload = recv_exact(n)
        if mask:
            payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        if op == 9:
            send(10, payload); continue
        if op in (8, 10):
            return op, payload
        if first_op is None:
            first_op = op
        data += payload
        if b1 & 0x80:
            return first_op, data

send(1, b"w3d")
s.settimeout(60)
while time.time() < deadline:
    op, data = recv_message()
    if op == 8:
        print("W3D_FAIL server closed"); sys.exit(1)
    print(f"message op={op} len={len(data)} head={data[:80]!r}")
    if data.startswith(b"model:"):
        print(f"W3D_OK model message received ({len(data)} bytes)")
        send(8, b"")
        sys.exit(0)
print("W3D_FAIL timeout"); sys.exit(1)
