#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License. See LICENSE in the project root.

# Measure the shared world's physics pace for one scene, headless.
#
# Usage: run_pace.sh <label> <built webots_world dir> <scene> <fast|realtime> <seconds>
#
# Copies the world directory (controllers already built) to
# $PACE_RUNS/<label>/world, binds the robots listed in scenes/<scene>.json to
# a local stand-in AARNN API, and runs Webots R2025a under Xvfb inside a
# memory-capped user scope. The ecology supervisor's pace profiler
# (NM_PACE_PROFILE) logs contacts, root height and speed per robot, and quits
# Webots cleanly before <seconds> so --log-performance writes perf.log.
# Summarise with summarise.py $PACE_RUNS.
#
# Run one Webots at a time. Rendering stays on the CPU (no GPU under Xvfb).
# Env: PACE_RUNS (default ./pace-runs), MEMORY_MAX (16G), CAM (camera period
# for DeviceMapper robots, default 10000 ms = effectively off), RANGE
# (NM_WEBOTS_RANGE_SENSOR_PERIOD_MS, default unset = physics step), KEEP=1 to
# keep the world copy. The NAO camera period is fixed in nao_body.hpp; the
# measurements in docs/webots-fleet-pace.md patched it to 10000 ms locally.
set -u
here="$(cd "$(dirname "$0")" && pwd)"
label="$1"; world="$2"; scene="$3"; mode="$4"; seconds="$5"
runs="${PACE_RUNS:-$PWD/pace-runs}"
R="$runs/$label"; rm -rf "$R"; mkdir -p "$R"
cp -a "$world" "$R/world"
printf 'pace-stand-in\n' > "$R/token"
sed "s|@TOKEN_FILE@|$R/token|" "$here/scenes/$scene.json" > "$R/fleet.json"
python3 "$here/standin.py" 18765 "$R/standin.log" & standin=$!
sleep 1
cd "$R/world/worlds" || exit 1
export WEBOTS_HOME="${WEBOTS_HOME:-/usr/local/webots}"
export NM_WEBOTS_FLEET_CONFIG="$R/fleet.json"
export NM_WEBOTS_CAPABILITIES_FILE="$R/world/configs/robot_capabilities.json"
export NM_WEBOTS_PLAY_AREA_FILE="$R/world/configs/nao_play_area.json"
export NM_WEBOTS_RUNTIME_WORLD_FILE="$R/world/worlds/shared_fleet_neuroworld.wbt"
export NM_CAMERA_RETINA_WIDTH_HEX_S_26_HEAD_CAMERA=1 NM_CAMERA_RETINA_HEIGHT_HEX_S_26_HEAD_CAMERA=1
export NM_DROS_CAMERA_RETINA_WIDTH=12 NM_DROS_CAMERA_RETINA_HEIGHT=8
export NM_CAMERA_RETINA_WIDTH_ZEBRAFISH_S_16_EYE_LEFT=1 NM_CAMERA_RETINA_HEIGHT_ZEBRAFISH_S_16_EYE_LEFT=1
export NM_CAMERA_RETINA_WIDTH_ZEBRAFISH_S_18_EYE_RIGHT=1 NM_CAMERA_RETINA_HEIGHT_ZEBRAFISH_S_18_EYE_RIGHT=1
export NM_WEBOTS_CAMERA_PERIOD_MS="${CAM:-10000}"
export NM_WEBOTS_RANGE_SENSOR_PERIOD_MS="${RANGE:-}"
export NM_PACE_PROFILE=1 NM_PACE_QUIT_AFTER_WALL_S=$((seconds - 15))
unit="fleet-pace-$label"
systemctl --user reset-failed "$unit.scope" 2>/dev/null
systemd-run --user --scope --unit="$unit" -p MemoryMax="${MEMORY_MAX:-16G}" \
  /usr/bin/xvfb-run -a -s '-screen 0 1920x1080x24 +extension GLX +render -noreset' \
  "$WEBOTS_HOME/webots" --batch --stdout --stderr --mode="$mode" --no-rendering \
  --log-performance="$R/perf.log" \
  shared_fleet_neuroworld.wbt > "$R/webots.log" 2>&1 &
end=$((SECONDS + seconds + 30))
sleep 5
while [ $SECONDS -lt $end ] && systemctl --user is-active --quiet "$unit.scope"; do sleep 3; done
systemctl --user stop "$unit.scope" 2>/dev/null
kill "$standin"
wait 2>/dev/null
[ -n "${KEEP:-}" ] || rm -rf "$R/world"
echo "done $label"
