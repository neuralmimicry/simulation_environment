#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
# aarch64 replica of ~/dphys/pace_ad.sh on sm01 (Step 3 pace with (a)+(d)), run inside the
# webots-aarch64 runtime container with --network host and ~/dphys-qc mounted at /d.
# usage: pace_qc.sh RUN...   RUN in q1ad q3ad q4ad qx4ad (qx4ad: w3 is started on a second host)
cd /d
export NM_DPHYS_LOAD_RANGE_MS=32 COORD_PORT=47691 WEBOTS_HOME=/usr/local/webots USER=webots
T=S_ad/scripts/dphys/run_trial.sh
for c in 1 3 4; do python3 S_ad/scripts/dphys/make_trial_config.py --world S_ad/webots_world/worlds/dphys_w8.wbt --layout $c --out runs/cad_$c.json > /dev/null; done
W3="w0:1270:dphys_w8.wbt w1:1271:dphys_w8.wbt w2:1272:dphys_w8.wbt"
for r in "$@"; do
  rm -rf runs/$r; mkdir -p runs/$r
  echo "== $r start $(date -u +%T)"
  case $r in
    q1ad) COORD_ARGS="--report-s 5" $T runs/$r runs/cad_1.json 130 fast w0:1270:dphys_w8.wbt ;;
    q3ad) COORD_ARGS="--report-s 5" $T runs/$r runs/cad_3.json 130 fast $W3 ;;
    q4ad) COORD_ARGS="--report-s 5" $T runs/$r runs/cad_4.json 130 fast $W3 w3:1273:dphys_w8.wbt ;;
    qx4ad) date +%s > runs/$r/READY; COORD_ARGS="--report-s 5" $T runs/$r runs/cad_4.json 160 fast $W3; rm -f runs/$r/READY ;;
  esac
  echo "== $r end $(date -u +%T)"
done
