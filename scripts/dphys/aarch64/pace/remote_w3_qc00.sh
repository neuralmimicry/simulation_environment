#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
# Host-side launcher for the qx4ad remote worker w3 on qc00 (inside srun). Yields to mn-* jobs.
node=$(hostname -s)
mn_here() { squeue -h -w "$node" -o "%j %T" | awk '$1 ~ /^mn-/ && $2 == "RUNNING"'; }
[ -z "$(mn_here)" ] || { echo "mn-* running on $node: not starting"; exit 1; }
mkdir -p ~/dphys-qc/cache
podman run --rm --name wb-arm-w3 --network host --memory=4g --cpus=2 -v "$HOME/dphys-qc:/d" \
  -v "$HOME/dphys-qc/cache:/root/.cache" localhost/webots-aarch64:r2025a /d/remote_worker.sh "$1" "$2" &
pid=$!
while kill -0 $pid 2>/dev/null; do
  sleep 5
  if [ -n "$(mn_here)" ]; then echo "$(date -u +%T) mn-* started on $node: stopping w3"; podman stop -t 5 wb-arm-w3; fi
done
wait $pid
