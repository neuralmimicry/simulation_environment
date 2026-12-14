# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Unit tests for the W3D merger's ready gate (scripts/dphys/w3d_merger.py):
with a coordinator, a worker's W3D stream is opened only once the coordinator
names the worker ready, because a W3D client that connects while Webots is
still loading the world crashes webots-bin. No Webots needed."""

from __future__ import annotations

import asyncio
import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

try:
    import w3d_merger as wm  # noqa: E402
except ImportError:  # the merger needs websockets
    wm = None


def merger(gated: bool = True):
    m = wm.Merger(["ws://192.0.2.1:43101", "ws://192.0.2.2:43102"], "http://192.0.2.1:43101", gated=gated)
    m.log = lambda s: None
    return m


@unittest.skipIf(wm is None, "websockets is not installed")
class ReadyGateTest(unittest.TestCase):
    def test_waits_for_a_list_that_names_the_worker(self) -> None:
        async def go() -> None:
            m = merger()
            t = asyncio.ensure_future(m.sources[1].wait_ready(1))
            await asyncio.sleep(0.3)
            self.assertFalse(t.done())  # no list yet (coordinator not reached)
            m.ready, m.ready_seq = {"w0"}, 1
            await asyncio.sleep(0.3)
            self.assertFalse(t.done())  # w1 still loading its world
            m.ready, m.ready_seq = {"w0", "w1"}, 2
            await asyncio.wait_for(t, 1.0)
        asyncio.run(go())

    def test_a_list_from_before_the_disconnect_does_not_count(self) -> None:
        async def go() -> None:
            m = merger()
            m.ready, m.ready_seq = {"w0", "w1"}, 5
            t = asyncio.ensure_future(m.sources[1].wait_ready(6))
            await asyncio.sleep(0.3)
            self.assertFalse(t.done())
            m.ready_seq = 6
            await asyncio.wait_for(t, 1.0)
        asyncio.run(go())

    def test_no_coordinator_or_an_older_one_does_not_gate(self) -> None:
        async def go() -> None:
            await asyncio.wait_for(merger(gated=False).sources[0].wait_ready(1), 0.5)
            m = merger()
            m.ready, m.ready_seq = None, 1  # owners without a ready list
            await asyncio.wait_for(m.sources[0].wait_ready(1), 0.5)
        asyncio.run(go())

    def test_a_refused_worker_is_retried_only_after_a_fresh_list(self) -> None:
        calls = []

        class Refused:
            def __init__(self, url, **kw) -> None:
                calls.append(url)

            async def __aenter__(self):
                raise ConnectionRefusedError(111, "refused")

            async def __aexit__(self, *a) -> None:
                return None

        async def go() -> None:
            m = merger()
            m.ready, m.ready_seq = {"w0"}, 1
            real = wm.websockets.connect
            wm.websockets.connect = Refused
            try:
                t = asyncio.ensure_future(m.sources[0].run())
                await asyncio.sleep(1.6)  # one try, the 1 s pause, then the gate
                self.assertEqual(len(calls), 1)
                m.ready_seq = 2  # a list sent after the pause
                await asyncio.sleep(0.5)
                self.assertEqual(len(calls), 2)
                t.cancel()
            finally:
                wm.websockets.connect = real
        asyncio.run(go())

    def test_the_coordinator_feed_sets_the_ready_list(self) -> None:
        async def go() -> None:
            first_seen = asyncio.Event()

            async def serve(reader, writer) -> None:
                await reader.readline()  # {"type":"observe"}
                writer.write(b'{"type":"owners","owners":{"AARNN_SLOT_06":"w1"},"ready":["w1"]}\n')
                await writer.drain()
                await first_seen.wait()
                writer.write(b'{"type":"owners","owners":{"AARNN_SLOT_06":"w1"}}\n')  # an older coordinator
                await writer.drain()
                await asyncio.sleep(5)

            server = await asyncio.start_server(serve, "127.0.0.1", 0)
            port = server.sockets[0].getsockname()[1]
            m = merger()
            t = asyncio.ensure_future(wm.follow_coordinator(m, f"127.0.0.1:{port}"))
            try:
                for _ in range(100):
                    await asyncio.sleep(0.02)
                    if m.ready_seq >= 1:
                        break
                self.assertEqual((m.ready_seq, m.ready), (1, {"w1"}))
                self.assertEqual(m.coord_owner, {"AARNN_SLOT_06": 1})
                first_seen.set()
                for _ in range(100):
                    await asyncio.sleep(0.02)
                    if m.ready_seq >= 2:
                        break
                self.assertEqual(m.ready_seq, 2)
                self.assertIsNone(m.ready)  # no list: the gate stands down
            finally:
                t.cancel()
                server.close()
        asyncio.run(go())

    def test_the_coordinator_link_survives_garbage_collection(self) -> None:
        """An unreferenced task waiting on a stream read can be collected
        mid-wait; start_tasks keeps them, so the link lives through gc."""
        import gc

        async def go() -> None:
            send_next = asyncio.Event()

            async def serve(reader, writer) -> None:
                await reader.readline()
                writer.write(b'{"type":"owners","owners":{},"ready":["w0"]}\n')
                await writer.drain()
                await send_next.wait()
                writer.write(b'{"type":"owners","owners":{},"ready":["w0","w1"]}\n')
                await writer.drain()
                await asyncio.sleep(5)

            server = await asyncio.start_server(serve, "127.0.0.1", 0)
            port = server.sockets[0].getsockname()[1]
            m = merger()
            m.sources = []  # the link only
            wm.start_tasks(m, f"127.0.0.1:{port}")
            try:
                for _ in range(100):
                    await asyncio.sleep(0.02)
                    if m.ready_seq >= 1:
                        break
                self.assertEqual(m.ready, {"w0"})
                for _ in range(3):
                    gc.collect()  # the link waits on its read meanwhile
                send_next.set()
                for _ in range(100):
                    await asyncio.sleep(0.02)
                    if m.ready_seq >= 2:
                        break
                self.assertEqual(m.ready, {"w0", "w1"})
            finally:
                for task in m.tasks:
                    task.cancel()
                server.close()
        asyncio.run(go())

if __name__ == "__main__":
    unittest.main()
