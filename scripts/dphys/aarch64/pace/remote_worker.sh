#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
# Remote worker w3 for qx4ad: run inside the runtime container on a second qc node (--network host).
# usage: remote_worker.sh COORD_HOST DURATION_S
cd /d
export NM_DPHYS_LOAD_RANGE_MS=32 WEBOTS_HOME=/usr/local/webots USER=webots NM_DPHYS_COORD=$1:47691
timeout "$2" S_ad/scripts/dphys/launch_worker.sh w3 1273 dphys_w8.wbt fast
