#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Drive the distributed-physics soak (docs/dphys-deployment.md, Soak plan)
# on the world host, as the operator (sudo to the service user for systemctl
# and podman). Every perturbation is logged as a JSON line, which
# soak_summary.py --perturbations reads.
#
# usage: soak_driver.sh [--dry-run] [--hours 24] [--log FILE]
#        soak_driver.sh [--log FILE] --note KIND [WORKER]
#   --note           only log a perturbation done by hand and exit, e.g.
#                    "--note worker_restart w5" before the h 12 restart
#   --status URL     coordinator status (default http://127.0.0.1:47493)
#   --user NAME      service user (default nm-dphys)
#   --rotation LIST  workers to drain in turn (default w3,w5,w1,w4,w6,w2)
#   --stall-worker W worker whose Webots is stopped for 2 s at h 6:40 and
#                    h 18:40 (default w3; it must run on this host or be
#                    reachable as its host name over ssh)
#
# Schedule, from the start (minutes):
#   every 30 min    drain the next worker for 10 min, then undrain;
#   every 120 min   at +15, restart the coordinator (SIGTERM: lease hold);
#   720 + 45        kill the coordinator (SIGKILL: fencing and restore);
#   400 and 1120    stall the stall worker's Webots for 2 s.
# Drains never start within 5 min of a coordinator restart, nor in the hour
# after the kill. Stop it with Ctrl-C: it undrains whatever it drained.
# A failed curl, systemctl, podman or kill is logged ("driver_error") and the
# soak goes on; it never stops the driver.
set -euo pipefail
dry=0 hours=24 log="$HOME/dphys-soak/perturbations.jsonl" note_only="" note_worker=""
status=http://127.0.0.1:47493 svc=nm-dphys rotation=w3,w5,w1,w4,w6,w2 stall_worker=w3
usage() { sed -n '/^# Drive/,/^set -euo/{/^set -euo/d;s/^# \{0,1\}//;p}' "$0" >&2; exit 2; }
while [ $# -gt 0 ]; do
  case "$1" in
    --dry-run) dry=1; shift ;;
    --note)
      note_only=${2:?--note needs a kind}; shift 2
      if [ $# -gt 0 ] && [ "${1#-}" = "$1" ]; then note_worker=$1; shift; fi ;;
    --hours) hours=$2; shift 2 ;;
    --log) log=$2; shift 2 ;;
    --status) status=$2; shift 2 ;;
    --user) svc=$2; shift 2 ;;
    --rotation) rotation=$2; shift 2 ;;
    --stall-worker) stall_worker=$2; shift 2 ;;
    *) usage ;;
  esac
done
mkdir -p "$(dirname "$log")"
IFS=, read -r -a workers <<< "$rotation"
uid=$(id -u "$svc" 2>/dev/null || echo 0)
drained=""

note() { printf '{"t": %s, "kind": "%s", "worker": "%s"}\n' "$(date +%s.%N)" "$1" "${2:-}" >> "$log"; echo "$(date -u +%H:%M:%S) $1 ${2:-}"; }
if [ -n "$note_only" ]; then note "$note_only" "$note_worker"; exit 0; fi
# A transient failure is logged and the soak goes on.
run() {
  if [ "$dry" = 1 ]; then echo "  would run: $*"; return 0; fi
  local rc=0
  "$@" || rc=$?
  if [ "$rc" != 0 ]; then
    printf '{"t": %s, "kind": "driver_error", "rc": %s, "what": "%s"}\n' "$(date +%s.%N)" "$rc" "$(printf '%s' "$*" | tr -d '"\\' | cut -c1-200)" >> "$log"
    echo "$(date -u +%H:%M:%S) failed (rc $rc): $*" >&2
  fi
  return 0
}
as_svc() { run sudo -u "$svc" env XDG_RUNTIME_DIR="/run/user/$uid" "$@"; }
post() { run curl -fsS -X POST "$status/$1?worker=$2" -o /dev/null; }
owns() { curl -fsS "$status/status" 2>/dev/null | python3 -c "import json,sys; print(len(json.load(sys.stdin)['workers'].get(sys.argv[1], {}).get('owns', ['?'])))" "$1" 2>/dev/null || echo "?"; }
worker_field() { curl -fsS "$status/status" | python3 -c "import json,sys; print(json.load(sys.stdin)['workers'][sys.argv[1]][sys.argv[2]])" "$1" "$2"; }
cleanup() { if [ -n "$drained" ]; then post undrain "$drained" || true; note undrain "$drained"; fi; }
trap cleanup EXIT

[ "$dry" = 1 ] || note start  # soak_summary.py's window starts here
start=$(date +%s) next_drain=0 next_restart=15 killed=0 stalls="400 1120" i=0
end=$((start + hours * 3600))
while [ "$(date +%s)" -lt "$end" ]; do
  min=$(( ($(date +%s) - start) / 60 ))
  if [ "$min" -ge "$next_restart" ] && [ -z "$drained" ]; then
    note coordinator_restart
    as_svc systemctl --user restart nm-dphys-coordinator.service
    next_restart=$((next_restart + 120))
  fi
  if [ "$killed" = 0 ] && [ "$min" -ge 765 ] && [ -z "$drained" ]; then
    note coordinator_kill
    as_svc podman kill --signal KILL nm-dphys-coordinator
    killed=1
  fi
  for s in $stalls; do
    if [ "$min" -eq "$s" ]; then
      pid=$(worker_field "$stall_worker" webots_pid 2>/dev/null || echo "")
      host=$(worker_field "$stall_worker" host 2>/dev/null || echo "")
      if [ -n "$pid" ] && [ "$pid" != None ]; then
        note stall "$stall_worker"
        stall="kill -STOP $pid; sleep 2; kill -CONT $pid"
        if [ "$host" = "$(hostname)" ]; then run sudo -u "$svc" sh -c "$stall"; else run ssh "$host" "sudo -u $svc sh -c '$stall'"; fi
      fi
      stalls=${stalls/$s/}
    fi
  done
  near_restart=$(( (next_restart - min) <= 5 || (min - (next_restart - 120)) < 2 ))
  after_kill=$(( killed == 1 && min < 765 + 60 ))
  if [ -z "$drained" ] && [ "$min" -ge "$next_drain" ] && [ "$near_restart" = 0 ] && [ "$after_kill" = 0 ]; then
    w=${workers[$((i % ${#workers[@]}))]}; i=$((i + 1))
    note drain "$w"; post drain "$w"; drained=$w drain_at=$min
    next_drain=$((next_drain + 30))
  elif [ -n "$drained" ] && [ "$min" -ge $((drain_at + 10)) ]; then
    if [ "$dry" = 1 ] || [ "$(owns "$drained")" = 0 ]; then note drained_empty "$drained"; else note drain_incomplete "$drained"; fi
    post undrain "$drained"; note undrain "$drained"; drained=""
  fi
  if [ "$dry" = 1 ]; then echo "  (dry run: one pass)"; break; fi
  sleep 20
done
