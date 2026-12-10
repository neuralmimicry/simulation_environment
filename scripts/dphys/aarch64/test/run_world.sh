#!/bin/bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
# Run one world headless and time it: run_world.sh <webots_home> <world> [extra webots args...]
WH=$1; W=$2; shift 2
export WEBOTS_HOME=$WH
start=$(date +%s.%N)
xvfb-run -a -s '-screen 0 1280x720x24 +extension GLX +render -noreset' \
  "$WH/webots" --batch --stdout --stderr --no-rendering --mode=fast --minimize "$@" "$W"
rc=$?
end=$(date +%s.%N)
echo "run_world: rc=$rc total_wall=$(echo "$end - $start" | bc 2>/dev/null || python3 -c "print($end-$start)") s"
