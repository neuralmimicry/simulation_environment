#!/bin/bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
# Items 3 and 4: normal C controller, <extern> controller over TCP, W3D stream.
# Usage: test_extern_w3d.sh <webots_home> [port]
WH=$1; PORT=${2:-1234}
export WEBOTS_HOME=$WH
XVFB=(xvfb-run -a -s '-screen 0 1280x720x24 +extension GLX +render -noreset')
echo "=== normal controller (extern_probe launched by Webots, NAO supervisor TRUE)"
timeout 120 "${XVFB[@]}" "$WH/webots" --batch --stdout --stderr --no-rendering --mode=fast --minimize /test/worlds/nao_normal.wbt 2>&1 | grep -E "extern_probe|rror"
echo "normal: rc=${PIPESTATUS[0]}"
echo "=== Webots with --port=$PORT --stream=w3d, NAO controller <extern>"
"${XVFB[@]}" "$WH/webots" --batch --stdout --stderr --no-rendering --mode=fast --minimize --port=$PORT --stream=w3d \
  /test/worlds/nao_extern.wbt > /tmp/webots_extern.log 2>&1 &
WPID=$!
for i in $(seq 90); do (exec 3<>/dev/tcp/127.0.0.1/$PORT) 2>/dev/null && break; sleep 1; done
echo "port $PORT open after ~${i}s"
echo "=== W3D probe"
python3 /test/ws_w3d_probe.py 127.0.0.1 $PORT 60; echo "w3d: rc=$?"
echo "=== extern controller over TCP"
timeout 120 "$WH/webots-controller" --protocol=tcp --ip-address=127.0.0.1 --port=$PORT --robot-name=NAO \
  /test/controllers/extern_probe/extern_probe; echo "extern: rc=$?"
kill -TERM $WPID 2>/dev/null; sleep 3
echo "=== Webots log"
grep -v -E "^$|GPU|graphics|deactivated|reduced|preferences|requirements|OpenGL features" /tmp/webots_extern.log | head -40
