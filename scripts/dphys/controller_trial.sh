#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Steps 2+3: a real nm_api_robot_controller on NAO_0 against the private test
# engine, the ecology supervisor on each worker, swap handoffs w1->w0->w1.
# Run from the work directory that holds S (this repository), engine/ (the
# private engine's state, see test_engine/) and the trial config (CTL_CONFIG, default runs/chb.json). The worker
# world is dphys_w8e.wbt:
#   make_worker_world.py --base .../shared_fleet_neuroworld.wbt --out .../dphys_w8e.wbt \
#     --robot-controller nm_dphys_load --basic-step 8 --ecology --keep-controller AARNN_NETWORK_NAO_0
# The fleet file points only at the private engine on 127.0.0.1.
cd ~/dphys; out=runs/${CTL_OUT:-ctl}; rm -rf $out; mkdir -p $out/state
E="${DPHYS_ENGINE_DIR:-$HOME/dphys/engine}"; export DPHYS_ENGINE_DIR="$E"
S/scripts/dphys/test_engine/start_engine.sh
for i in $(seq 1 60); do curl -s -o /dev/null -w '%{http_code}' http://127.0.0.1:18081/api/auth/mode | grep -q 200 && break; sleep 2; done
echo "web_ui up after ~$((i*2)) s"; sleep 15
cat > $out/fleet.json <<JSON
{
  "api_base": "http://127.0.0.1:18081/api",
  "activity_addr": "",
  "access_token_file": "$E/token",
  "input_spike_threshold": 0.5,
  "inference_interval_ms": 250,
  "output_hold_ms": 1500,
  "nao_motions_dir": "/usr/local/webots/projects/robots/softbank/nao/motions",
  "robots": {
    "AARNN_NETWORK_NAO_0": {
      "network_id": "dphys-test-nao", "node_id": "", "robot_profile": "nao",
      "sensor_regex": "^nao_s_[0-9]{2}_.*\$", "actuator_regex": "^nao_o_[0-9]{2}_.*\$",
      "expected_sensory": 32, "expected_outputs": 16,
      "sensory_encoder": "nao_senses_v1", "motor_decoder": "nao_descending_v1",
      "inference_interval_ms": 250
    }
  }
}
JSON
~/dphys-venv/bin/python S/scripts/dphys/w3d_merger.py --listen 0.0.0.0:47392 --coordinator 127.0.0.1:47391 ws://127.0.0.1:1250 ws://127.0.0.1:1251 > $out/merger.log 2>&1 &
mp=$!
( sleep 30; ~/dphys-venv/bin/python S/scripts/dphys/check_merged_view.py ws://127.0.0.1:47392 190 > $out/view_check.json 2>&1 ) &
NM_DPHYS_STATE_DIR=$HOME/dphys/$out/state NM_DPHYS_FLEET_CONFIG=$HOME/dphys/$out/fleet.json \
NM_DPHYS_TRACE_DIR=$HOME/dphys/$out COORD_ARGS="--report-s 5 --handoff swap" \
  S/scripts/dphys/run_trial.sh $out ${CTL_CONFIG:-runs/chb.json} ${CTL_DUR:-230} realtime w0:1250:dphys_w8e.wbt w1:1251:dphys_w8e.wbt
kill $mp 2>/dev/null; wait
S/scripts/dphys/test_engine/stop_engine.sh
cp -r "$E/logs" $out/engine_logs
echo CTL-DONE
