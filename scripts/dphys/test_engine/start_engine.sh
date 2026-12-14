#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
# Private, NON-production AARNN engine for the distributed-physics controller
# test: orchestrator + one node + web UI + test auth stub, all on 127.0.0.1,
# brain dphys-test-nao, no LAN discovery beacons. Uses the installed binaries
# only as programs; state lives under this directory.
set -u
E="${DPHYS_ENGINE_DIR:-$HOME/dphys/engine}"   # runtime state, logs, tokens
H="$(cd "$(dirname "$0")" && pwd)"            # these scripts
B=dphys-test-nao
mkdir -p "$E/run" "$E/runtime" "$E/logs"
# The test network: the NAO Webots config with the shared-world NAO contract
# (32 sensory channels, 16 outputs).
# DPHYS_TEST_REFLEX=1 wires the untrained test brain as a reflex arc: the
# sensory channels feed one hidden layer that is also the output layer's
# source (p_in = p_out = 0.5). On its own this did not make output cells
# spike (hidden cells fire, the hidden->output weights are too weak).
# DPHYS_TEST_TONIC=<current> adds a tonic input current to every cell type
# (and the global AARNN parameters), so the brain emits real output spikes
# that the NAO's motor decoder turns into motion: a test pacemaker for the
# motor path, not a model. DPHYS_TEST_NO_GROWTH=1 turns neurogenesis and
# layer splitting off: with them on, the tonic brain grew and split its
# layers, the output source moved from layer 1 to layer 3, and the web UI
# then found no worker owning the output stage (HTTP 503 on /activity).
# Use a fresh DPHYS_ENGINE_DIR when changing any of these, so no earlier
# brain state is reused.
if [ ! -s "$E/nao_test_config.json" ]; then
  python3 -c 'import json,sys; c=json.load(open(sys.argv[1])); c.update(num_sensory_neurons=32, num_output_neurons=16)
if sys.argv[3] == "1": c.update(num_hidden_layers=2, sensory_target_layer=1, output_source_layer=1, p_in=0.5, p_out=0.5)
tonic = float(sys.argv[4] or 0)
if tonic:
    c.setdefault("aarnn_bio", {})["tonic_current"] = tonic
    for t in c.get("neuron_types", []): t.setdefault("bio_params", {})["tonic_current"] = tonic
if sys.argv[5] == "1": c.update(growth_enabled=False, morpho_growth_enabled=False, layer_split_threshold=1000000000)
json.dump(c, open(sys.argv[2], "w"), indent=1)' \
    "${AARNN_NAO_CONFIG:?set AARNN_NAO_CONFIG to aarnn_rust/webots_world/configs/config_nao_webots.json}" \
    "$E/nao_test_config.json" "${DPHYS_TEST_REFLEX:-0}" "${DPHYS_TEST_TONIC:-0}" "${DPHYS_TEST_NO_GROWTH:-0}"
fi
cd "$E/run"
# Beacons go only to an unused loopback port; the node never listens for them.
export NM_DISCOVERY_DISABLE_DEFAULTS=1 NM_DISCOVERY_TARGETS=127.0.0.1:50259
export RAYON_NUM_THREADS=2 NM_SIM_PAR_MAX_WORKERS=2
[ -s "$E/token" ] || (umask 077; head -c 24 /dev/urandom | base64 | tr -d '/+=' > "$E/token")
[ -s "$E/mgmt_token" ] || (umask 077; head -c 24 /dev/urandom | base64 | tr -d '/+=' > "$E/mgmt_token")
# Test-only management credential shared by the three private processes.
NM_MANAGEMENT_BEARER_TOKEN="$(cat "$E/mgmt_token")"; export NM_MANAGEMENT_BEARER_TOKEN
export NM_MANAGEMENT_PRINCIPAL=dphys-test-admin
# No management_v1 endpoint on the private engine (it would need mTLS).
export NM_MANAGEMENT_ENABLED=0
python3 "$H/udp_guard.py" > "$E/logs/udp_guard.log" 2>&1 &
echo $! > "$E/pids.guard"
sleep 1
if ! grep -q holding "$E/logs/udp_guard.log"; then echo "UDP 50050 busy: refusing to start a node that could join another cluster"; kill $(cat "$E/pids.guard"); exit 1; fi
python3 "$H/auth_stub.py" 18090 "$E/token" dphys-sim > "$E/logs/auth_stub.log" 2>&1 &
echo $! >> "$E/pids.guard"
: > "$E/pids"
NM_DISTRIBUTE_STARTUP_SNAPSHOT=1 NM_DISTRIBUTED_AUTOSTART=1 \
  /usr/bin/aarnn_rust --orchestrator --brain-id $B --grpc-addr 127.0.0.1:50161 \
  --advertise-addr 127.0.0.1:50161 --config "$E/nao_test_config.json" \
  --execution-mode distributed,sharded --execution-scope cluster --execution-desired-shards 1 \
  > "$E/logs/orchestrator.log" 2>&1 &
echo $! >> "$E/pids"
for i in $(seq 1 60); do ss -H -ltn | awk '{print $4}' | grep -qx 127.0.0.1:50161 && break; sleep 1; done
/usr/bin/aarnn_rust --node --node-id dphys-test-node-1 --brain-id $B --grpc-addr 127.0.0.1:50162 \
  --advertise-addr 127.0.0.1:50162 --orchestrator-addr http://127.0.0.1:50161 \
  --config "$E/nao_test_config.json" > "$E/logs/node.log" 2>&1 &
echo $! >> "$E/pids"
sleep 2
NM_SIMULATION_INGRESS_PRINCIPALS=dphys-sim \
NM_PERIPHERAL_INPUT_GRANTS_JSON='[{"principal":"dphys-sim","brain_id":"'$B'"}]' \
  /usr/bin/web_ui --listen 127.0.0.1:18081 --orchestrator http://127.0.0.1:50161 \
  --auth-mode local --users-file "$E/users.json" --runtime-root "$E/runtime" \
  --central-auth-api-base http://127.0.0.1:18090 --billing-api-base http://127.0.0.1:18090 \
  > "$E/logs/web_ui.log" 2>&1 &
echo $! >> "$E/pids"
echo "engine started: $(cat "$E/pids" "$E/pids.guard" | tr '\n' ' ')"
