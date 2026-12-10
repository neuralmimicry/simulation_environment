#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Run one distributed-physics trial on this host: a coordinator plus the
# listed Webots physics workers, for DURATION seconds, then stop them.
# usage: run_trial.sh OUTDIR CONFIG DURATION MODE WID:PORT:WORLD [...]
# Remote workers (another host) are started separately with
# launch_worker.sh and point NM_DPHYS_COORD at this host.
set -u
out=$1 cfg=$2 dur=$3 mode=$4
shift 4
here="$(cd "$(dirname "$0")" && pwd)"
mkdir -p "$out"
port=${COORD_PORT:-47391}
python3 "$here/coordinator.py" --config "$cfg" --listen "0.0.0.0:$port" \
  --events "$out/events.jsonl" ${COORD_ARGS:-} > "$out/coordinator.log" 2>&1 &
cpid=$!
pids=()
for spec in "$@"; do
  IFS=: read -r wid wport world <<< "$spec"
  NM_DPHYS_COORD="${COORD_HOST:-127.0.0.1}:$port" setsid "$here/launch_worker.sh" "$wid" "$wport" "$world" "$mode" \
    > "$out/$wid.log" 2>&1 &
  pids+=($!)
done
echo "coordinator $cpid workers ${pids[*]}"
# Optional failure test: KILL_AT=INDEX:SECONDS kills that worker (SIGKILL) mid-run.
if [ -n "${KILL_AT:-}" ]; then
  IFS=: read -r kidx kat <<< "$KILL_AT"
  sleep "$kat"; echo "killing worker index $kidx"; kill -KILL -- "-${pids[$kidx]}"
  sleep "$((dur - kat))"
else
  sleep "$dur"
fi
for p in "${pids[@]}"; do kill -TERM -- "-$p" 2>/dev/null; done
sleep 3
for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
kill "$cpid" 2>/dev/null
wait 2>/dev/null
echo done
