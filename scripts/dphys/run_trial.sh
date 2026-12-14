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
# Optional failure tests:
# KILL_AT=INDEX:SECONDS kills that worker (SIGKILL) mid-run.
# STOP_AT=INDEX:SECONDS:webots|group:CONT_SECONDS freezes that worker with
# SIGSTOP (only its Webots, as a hang inside Webots, or its whole process
# group, as a frozen host), then resumes it with SIGCONT after CONT_SECONDS,
# as a host that comes back would. Fencing must have stopped it by then.
if [ -n "${STOP_AT:-}" ]; then
  IFS=: read -r sidx sat swhat scont <<< "$STOP_AT"
  sleep "$sat"
  g=${pids[$sidx]} wb=""
  wb=$(ps -o pid=,comm= -s "$g" | awk '$2=="webots-bin"{print $1}')
  if [ "$swhat" = webots ]; then
    echo "$(date +%s.%N) SIGSTOP webots-bin $wb (worker index $sidx)" | tee -a "$out/fault.log"
    kill -STOP $wb
  else
    echo "$(date +%s.%N) SIGSTOP session $g, webots-bin $wb (worker index $sidx)" | tee -a "$out/fault.log"
    kill -STOP -- "-$g"
  fi
  sleep "$scont"
  echo "$(date +%s.%N) before SIGCONT: $(ps -o pid=,stat=,comm= -s "$g" | tr -s ' ' | tr '\n' ';')" | tee -a "$out/fault.log"
  kill -CONT -- "-$g" 2>/dev/null; [ -n "$wb" ] && kill -CONT "$wb" 2>/dev/null
  sleep 5
  echo "$(date +%s.%N) 5 s after SIGCONT: $(ps -o pid=,stat=,comm= -s "$g" | tr -s ' ' | tr '\n' ';')" | tee -a "$out/fault.log"
  sleep "$((dur - sat - scont - 5))"
elif [ -n "${KILL_AT:-}" ]; then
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
