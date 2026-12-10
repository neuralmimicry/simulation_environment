#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
# Start the private engine, check the ingress contract end to end, stop it.
E="${DPHYS_ENGINE_DIR:-$HOME/dphys/engine}"
H="${DPHYS_TEST_ENGINE_HOME:-$(cd "$(dirname "$0")" && pwd)}"
"$H/start_engine.sh"
T="$(cat "$E/token")"
for i in $(seq 1 60); do curl -s -o /dev/null -w '%{http_code}' http://127.0.0.1:18081/api/auth/mode | grep -q 200 && break; sleep 2; done
echo "web_ui up after ~$((i*2)) s"
sleep 20
for s in 1 2 3; do
  echo "inject $s: $(curl -s -m 10 -H "Authorization: Bearer $T" -H 'Content-Type: application/json' \
    -d '{"network_id":"dphys-test-nao","session_id":"smoke-'$$'","step_index":'$s',"time_ms":'$((s*250))',"dt_ms":250,"aer_base":0,"spike_indices":[0,3,5,9]}' \
    -w ' http=%{http_code}' http://127.0.0.1:18081/api/simulation/aer/inject | cut -c1-300)"
  echo "activity $s: $(curl -s -m 10 -H "Authorization: Bearer $T" -w ' http=%{http_code}' 'http://127.0.0.1:18081/api/activity?network_id=dphys-test-nao' | cut -c1-400)"
  sleep 1
done
echo "no-token inject: $(curl -s -m 10 -H 'Content-Type: application/json' -d '{"network_id":"dphys-test-nao","session_id":"x","step_index":9,"spike_indices":[1]}' -w ' http=%{http_code}' http://127.0.0.1:18081/api/simulation/aer/inject | cut -c1-200)"
"$H/stop_engine.sh"
for f in "$E"/logs/*.log; do echo "== $f"; grep -v "^\s*$" "$f" | tail -8 | cut -c1-240; done
