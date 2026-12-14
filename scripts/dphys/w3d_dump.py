#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Connect to a W3D stream like the web viewer, save the first messages."""
import asyncio
import sys

import websockets


async def main(url, out, seconds):
    async with websockets.connect(url, max_size=None) as ws:
        await ws.send("w3d")
        loop = asyncio.get_running_loop()
        end = loop.time() + seconds
        with open(out, "w") as f:
            while loop.time() < end:
                try:
                    msg = await asyncio.wait_for(ws.recv(), timeout=max(0.1, end - loop.time()))
                except asyncio.TimeoutError:
                    break
                f.write(msg if isinstance(msg, str) else msg.decode(errors="replace"))
                f.write("\n<<<END>>>\n")


asyncio.run(main(sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 5))
