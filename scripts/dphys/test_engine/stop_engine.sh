#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
# Stop the engine processes first and wait for them to exit; only then drop
# the UDP guard, so a node never listens for LAN discovery beacons.
E="${DPHYS_ENGINE_DIR:-$HOME/dphys/engine}"
if [ -f "$E/pids" ]; then
  pids=$(cat "$E/pids"); kill $pids 2>/dev/null
  for i in $(seq 1 30); do alive=0; for p in $pids; do kill -0 $p 2>/dev/null && alive=1; done; [ $alive = 0 ] && break; sleep 1; done
  kill -9 $pids 2>/dev/null; sleep 1; rm -f "$E/pids"
fi
[ -f "$E/pids.guard" ] && kill $(cat "$E/pids.guard") 2>/dev/null; rm -f "$E/pids.guard"
