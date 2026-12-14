#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Start one headless Webots physics worker with the distributed-physics agent.
# usage: launch_worker.sh WORKER_ID W3D_PORT WORLD_FILE MODE
# Env: NM_DPHYS_COORD=host:port, WEBOTS_HOME, NM_DPHYS_PROP_DEFS (defaults
# to the NAO play-area props), NM_DPHYS_TRACE_DIR (per-worker flushed trace),
# NM_DPHYS_STATE_DIR (per-worker ownership file read by the ecology supervisor),
# NM_DPHYS_WORLD_HOST_WORKER (the worker that runs world-wide props, default
# w0), NM_DPHYS_FLEET_CONFIG (fleet.json for nm_api_robot_controller),
# NM_DPHYS_PTRACER_LIB (debug/ptracer_any.c, built) with NM_DPHYS_GDB (a gdb)
# for a backtrace of a hung Webots before the agent fences it.
# Balancing: unless NM_DPHYS_STEP_RATE is set or NM_DPHYS_CALIBRATE=0, the
# host is calibrated first (calibration/calibrate_worker.sh, cached for a
# week in NM_DPHYS_CALIBRATION_CACHE, default $NM_DPHYS_STATE_DIR/calibration.json)
# and the agent registers the measured step rate with the coordinator.
# NM_DPHYS_GHOST_REMOVAL (auto, remove or park) passes through to the agent.
# NM_DPHYS_HOST names the host when the worker runs in a container without
# --uts=host (host policies, fencing and the calibration cache use it).
set -eu
wid=$1 wport=$2 world=$3 mode=$4
here="$(cd "$(dirname "$0")" && pwd)"
worlds="$(cd "$here/../../webots_world/worlds" && pwd)"
export NM_DPHYS_WORKER="$wid"
if [ -n "${NM_DPHYS_TRACE_DIR:-}" ]; then export NM_DPHYS_TRACE="$NM_DPHYS_TRACE_DIR/$wid.trace"; fi
if [ -n "${NM_DPHYS_STATE_DIR:-}" ]; then
  mkdir -p "$NM_DPHYS_STATE_DIR"
  export NM_DPHYS_OWNERSHIP_FILE="$NM_DPHYS_STATE_DIR/$wid.ownership.json"
  configs="$(cd "$here/../../webots_world/configs" && pwd)"
  export NM_WEBOTS_CAPABILITIES_FILE="${NM_WEBOTS_CAPABILITIES_FILE:-$configs/robot_capabilities.json}"
  export NM_WEBOTS_PLAY_AREA_FILE="${NM_WEBOTS_PLAY_AREA_FILE:-$configs/nao_play_area.json}"
fi
if [ "$wid" = "${NM_DPHYS_WORLD_HOST_WORKER:-w0}" ]; then export NM_DPHYS_WORLD_HOST=1; else export NM_DPHYS_WORLD_HOST=0; fi
if [ -n "${NM_DPHYS_FLEET_CONFIG:-}" ]; then export NM_WEBOTS_FLEET_CONFIG="$NM_DPHYS_FLEET_CONFIG"; fi
export NM_DPHYS_PROP_DEFS="${NM_DPHYS_PROP_DEFS:-NM_PLAY_BALL_RED,NM_PLAY_BALL_YELLOW,NM_PLAY_BALL_BLUE,NM_PLAY_BLOCK_WHITE,NM_PLAY_BLOCK_TALL,NM_PLAY_CRATE,NM_PLAY_SKITTLE,NM_PLAY_ROLLER,NM_PLAY_GATE,NM_PLAY_NPC}"
# Clean controller exits before a handoff: the agent and the controllers
# exchange request and acknowledgement files here (one directory per worker).
if [ -n "${NM_DPHYS_STATE_DIR:-}" ]; then
  export NM_DPHYS_CTL_DIR="${NM_DPHYS_CTL_DIR:-$NM_DPHYS_STATE_DIR/$wid.ctl}"
else
  export NM_DPHYS_CTL_DIR="${NM_DPHYS_CTL_DIR:-${TMPDIR:-/tmp}/nm_dphys_ctl_${wid}_$$}"
fi
mkdir -p "$NM_DPHYS_CTL_DIR"
# Hang diagnosis (test runs): let the agent's debugger attach to Webots.
if [ -n "${NM_DPHYS_PTRACER_LIB:-}" ]; then export LD_PRELOAD="$NM_DPHYS_PTRACER_LIB${LD_PRELOAD:+:$LD_PRELOAD}"; fi
webots_home="${WEBOTS_HOME:-/usr/local/webots}"
if [ -z "${NM_DPHYS_STEP_RATE:-}" ] && [ "${NM_DPHYS_CALIBRATE:-1}" != 0 ]; then
  cache="${NM_DPHYS_CALIBRATION_CACHE:-${NM_DPHYS_STATE_DIR:-${XDG_CACHE_HOME:-$HOME/.cache}/nm-dphys}/calibration.json}"
  if rate=$(WEBOTS_HOME="$webots_home" "$here/calibration/calibrate_worker.sh" "$cache"); then
    export NM_DPHYS_STEP_RATE="$rate"
    echo "worker $wid: calibrated step rate $rate" >&2
  else
    echo "worker $wid: calibration failed; the coordinator learns this worker's speed from its load" >&2
  fi
fi
exec xvfb-run -a -s '-screen 0 640x480x24 +extension GLX +render -noreset' \
  "$webots_home/webots" --batch --stdout --stderr --mode="$mode" --no-rendering --minimize \
  --stream=w3d --port="$wport" "$worlds/$world"
