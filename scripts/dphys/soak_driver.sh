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
#        soak_driver.sh [--log FILE] --note KIND [WORKER] [--window-s S]
#   --note           only log a perturbation done by hand and exit, e.g.
#                    "--note worker_restart w5" before the h 12 restart
#   --window-s S     with --note: fences, Webots restarts and lost bodies of
#                    that worker are expected for S seconds after the note
#                    (soak_summary.py's --after-s otherwise, 600)
#   --status URL     coordinator status (default http://127.0.0.1:47493)
#   --user NAME      service user (default nm-dphys)
#   --rotation LIST  workers to drain in turn (default w3,w5,w1,w4,w6,w2)
#   --stall-worker W worker whose Webots is stopped for 2 s at h 6:40 and
#                    h 18:40 (default w3; it must run on this host or be
#                    reachable as its host name over ssh)
#   --stall-at LIST  minutes of the stalls (default 400,1120)
#
# Schedule, from the start (minutes):
#   every 30 min    drain the next worker for 10 min, then undrain;
#   every 120 min   at +15, restart the coordinator (SIGTERM: lease hold);
#   720 + 45        kill the coordinator (SIGKILL: fencing and restore);
#   400 and 1120    stall the stall worker's Webots for 2 s.
# Drains never start within 5 min of a coordinator restart, nor in the hour
# after the kill. Stop it with Ctrl-C: it undrains whatever it drained.
# A failed curl, systemctl, podman or kill is logged ("driver_error") and the
# soak goes on; it never stops the driver. A stall whose Webots PID the
# coordinator's status does not give is logged as a driver_error too. sudo,
# systemctl and podman run from /: rootless podman fails ("cannot chdir")
# when the service user cannot enter the operator's working directory, which
# stopped the 14 December soak's coordinator kill. An undrain is retried 5 times
# (2, 4, 8, 16 s apart); if all fail, it is logged and tried again on the
# next pass, and the driver restarts nothing while a worker stays drained.
set -euo pipefail
dry=0 hours=24 log="$HOME/dphys-soak/perturbations.jsonl" note_only="" note_worker="" note_window=""
status=http://127.0.0.1:47493 svc=nm-dphys rotation=w3,w5,w1,w4,w6,w2 stall_worker=w3 stall_at=400,1120
usage() { sed -n '/^# Drive/,/^set -euo/{/^set -euo/d;s/^# \{0,1\}//;p}' "$0" >&2; exit 2; }
while [ $# -gt 0 ]; do
  case "$1" in
    --dry-run) dry=1; shift ;;
    --note)
      note_only=${2:?--note needs a kind}; shift 2
      if [ $# -gt 0 ] && [ "${1#-}" = "$1" ]; then note_worker=$1; shift; fi ;;
    --window-s)
      note_window=${2:?--window-s needs seconds}; shift 2
      case "$note_window" in ''|*[!0-9]*) echo "--window-s takes whole seconds" >&2; exit 2 ;; esac ;;
    --hours) hours=$2; shift 2 ;;
    --log) log=$2; shift 2 ;;
    --status) status=$2; shift 2 ;;
    --user) svc=$2; shift 2 ;;
    --rotation) rotation=$2; shift 2 ;;
    --stall-worker) stall_worker=$2; shift 2 ;;
    --stall-at) stall_at=$2; shift 2 ;;
    *) usage ;;
  esac
done
if [ -n "$note_window" ] && [ -z "$note_only" ]; then echo "--window-s goes with --note" >&2; exit 2; fi
case "$log" in /*) ;; *) log="$PWD/$log" ;; esac  # the service commands run from /
mkdir -p "$(dirname "$log")"
IFS=, read -r -a workers <<< "$rotation"
uid=$(id -u "$svc" 2>/dev/null || echo 0)
drained="" drain_checked=""

note() {
  local extra=""
  if [ -n "${3:-}" ]; then extra=", \"window_s\": $3"; fi
  printf '{"t": %s, "kind": "%s", "worker": "%s"%s}\n' "$(date +%s.%N)" "$1" "${2:-}" "$extra" >> "$log"
  echo "$(date -u +%H:%M:%S) $1 ${2:-}"
}
if [ -n "$note_only" ]; then note "$note_only" "$note_worker" "$note_window"; exit 0; fi
# A transient failure is logged and the soak goes on.
run() {
  if [ "$dry" = 1 ]; then echo "  would run: $*"; return 0; fi
  local rc=0
  "$@" || rc=$?
  if [ "$rc" != 0 ]; then
    driver_error "$rc" "$*"
    echo "$(date -u +%H:%M:%S) failed (rc $rc): $*" >&2
  fi
  return 0
}
driver_error() {
  printf '{"t": %s, "kind": "driver_error", "rc": %s, "what": "%s"}\n' "$(date +%s.%N)" "$1" "$(printf '%s' "$2" | tr -d '"\\' | cut -c1-200)" >> "$log"
}
# From /: the service user may not be able to enter the operator's directory.
as_svc() { (cd / && run sudo -u "$svc" env XDG_RUNTIME_DIR="/run/user/$uid" "$@"); }
post() { run curl -fsS -X POST "$status/$1?worker=$2" -o /dev/null; }
# A worker left drained stays empty for the rest of the soak, so an undrain
# is retried with a backoff; returns 1 (and logs driver_error) if all fail.
undrain() {
  if [ "$dry" = 1 ]; then echo "  would run: curl -X POST $status/undrain?worker=$1"; return 0; fi
  local try rc=0
  for try in 1 2 3 4 5; do
    rc=0
    curl -fsS -X POST "$status/undrain?worker=$1" -o /dev/null || rc=$?
    if [ "$rc" = 0 ]; then return 0; fi
    echo "$(date -u +%H:%M:%S) undrain $1 failed (rc $rc), try $try of 5" >&2
    if [ "$try" -lt 5 ]; then sleep $((1 << try)); fi
  done
  printf '{"t": %s, "kind": "driver_error", "rc": %s, "what": "undrain %s after 5 tries"}\n' "$(date +%s.%N)" "$rc" "$1" >> "$log"
  return 1
}
owns() { curl -fsS "$status/status" 2>/dev/null | python3 -c "import json,sys; print(len(json.load(sys.stdin)['workers'].get(sys.argv[1], {}).get('owns', ['?'])))" "$1" 2>/dev/null || echo "?"; }
worker_field() { curl -fsS "$status/status" | python3 -c "import json,sys; print(json.load(sys.stdin)['workers'][sys.argv[1]][sys.argv[2]])" "$1" "$2"; }
cleanup() { if [ -n "$drained" ] && undrain "$drained"; then note undrain "$drained"; fi; }
trap cleanup EXIT

[ "$dry" = 1 ] || note start  # soak_summary.py's window starts here
start=$(date +%s) next_drain=0 next_restart=15 killed=0 stalls=" ${stall_at//,/ } " i=0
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
      case "$pid" in
        ''|None|*[!0-9]*)
          # Never silent: the 14 December soak skipped both stalls unnoticed.
          if [ "$dry" = 1 ]; then echo "  would stall $stall_worker (no Webots PID now)"
          else driver_error 1 "stall $stall_worker: no webots_pid in $status/status"; fi ;;
        *)
          note stall "$stall_worker"
          stall="kill -STOP $pid; sleep 2; kill -CONT $pid"
          if [ "$host" = "$(hostname)" ]; then (cd / && run sudo -u "$svc" sh -c "$stall")
          else run ssh "$host" "cd / && sudo -u $svc sh -c '$stall'"; fi ;;
      esac
      stalls=${stalls/ $s / }
    fi
  done
  near_restart=$(( (next_restart - min) <= 5 || (min - (next_restart - 120)) < 2 ))
  after_kill=$(( killed == 1 && min < 765 + 60 ))
  if [ -z "$drained" ] && [ "$min" -ge "$next_drain" ] && [ "$near_restart" = 0 ] && [ "$after_kill" = 0 ]; then
    w=${workers[$((i % ${#workers[@]}))]}; i=$((i + 1))
    note drain "$w"; post drain "$w"; drained=$w drain_at=$min drain_checked=""
    next_drain=$((next_drain + 30))
  elif [ -n "$drained" ] && [ "$min" -ge $((drain_at + 10)) ]; then
    if [ -z "$drain_checked" ]; then
      if [ "$dry" = 1 ] || [ "$(owns "$drained")" = 0 ]; then note drained_empty "$drained"; else note drain_incomplete "$drained"; fi
      drain_checked=1
    fi
    # Still drained if every try failed: the next pass tries again.
    if undrain "$drained"; then note undrain "$drained"; drained=""; fi
  fi
  if [ "$dry" = 1 ]; then echo "  (dry run: one pass)"; break; fi
  sleep 20
done
