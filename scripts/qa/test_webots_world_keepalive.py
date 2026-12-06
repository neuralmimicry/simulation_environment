# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License. See LICENSE in the project root.
"""Tests for the shared-world keepalive (webots_shared_world/files/world-keepalive.py)."""

import base64
import hashlib
import importlib.util
import socket
import threading
import unittest
from pathlib import Path

SCRIPT = (
    Path(__file__).resolve().parents[2]
    / "ansible/roles/webots_shared_world/files/world-keepalive.py"
)
spec = importlib.util.spec_from_file_location("world_keepalive", SCRIPT)
keepalive = importlib.util.module_from_spec(spec)
spec.loader.exec_module(keepalive)

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def read_frame(conn):
    """Decode one masked client frame: (opcode, payload)."""
    head = conn.recv(2)
    opcode, length = head[0] & 0x0F, head[1] & 0x7F
    assert head[1] & 0x80, "client frames must be masked"
    if length == 126:
        length = int.from_bytes(conn.recv(2), "big")
    mask = conn.recv(4)
    data = b""
    while len(data) < length:
        data += conn.recv(length - len(data))
    return opcode, bytes(b ^ mask[i % 4] for i, b in enumerate(data))


class FakeStreamServer:
    """Accepts one WebSocket client the way the Webots stream server does."""

    def __init__(self, status=b"101 Switching Protocols"):
        self.status = status
        self.frames = []
        self.listener = socket.socket()
        self.listener.bind(("127.0.0.1", 0))
        self.listener.listen(1)
        self.port = self.listener.getsockname()[1]
        self.thread = threading.Thread(target=self.serve, daemon=True)
        self.thread.start()

    def serve(self):
        conn, _ = self.listener.accept()
        with conn:
            request = b""
            while b"\r\n\r\n" not in request:
                request += conn.recv(4096)
            key = [line.split(b": ", 1)[1] for line in request.split(b"\r\n")
                   if line.lower().startswith(b"sec-websocket-key")][0]
            accept = base64.b64encode(hashlib.sha1(key + WS_GUID.encode()).digest())
            conn.sendall(b"HTTP/1.1 " + self.status + b"\r\nUpgrade: websocket\r\n"
                         b"Connection: Upgrade\r\nSec-WebSocket-Accept: " + accept + b"\r\n\r\n")
            if not self.status.startswith(b"101"):
                return
            while True:
                opcode, payload = read_frame(conn)
                self.frames.append((opcode, payload))
                if opcode == 0x8:
                    return


class KeepaliveTests(unittest.TestCase):
    def test_paused_only_when_idle_and_silent(self):
        self.assertTrue(keepalive.world_is_paused(0.0, False, 0.05))
        self.assertFalse(keepalive.world_is_paused(0.9, False, 0.05))  # stepping, supervisor quiet
        self.assertFalse(keepalive.world_is_paused(0.0, True, 0.05))   # pace logged within window
        self.assertFalse(keepalive.world_is_paused(0.9, True, 0.05))

    def test_frame_is_a_masked_text_frame(self):
        frame = keepalive.ws_text_frame("real-time:-1", b"\x01\x02\x03\x04")
        self.assertEqual(frame[0], 0x81)
        self.assertEqual(frame[1], 0x80 | len("real-time:-1"))
        unmasked = bytes(b ^ frame[2:6][i % 4] for i, b in enumerate(frame[6:]))
        self.assertEqual(unmasked, b"real-time:-1")

    def test_resume_sends_real_time_then_closes(self):
        server = FakeStreamServer()
        keepalive.send_stream_command(server.port, keepalive.RESUME_COMMAND)
        server.thread.join(5)
        self.assertEqual(server.frames, [(0x1, b"real-time:-1"), (0x8, b"")])

    def test_refused_upgrade_raises(self):
        server = FakeStreamServer(status=b"403 Forbidden")
        with self.assertRaises(ConnectionError):
            keepalive.send_stream_command(server.port, keepalive.RESUME_COMMAND)
        server.thread.join(5)


if __name__ == "__main__":
    unittest.main()
