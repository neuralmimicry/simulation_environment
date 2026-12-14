#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#SBATCH -J webots-arm-build
#SBATCH -c 14
#SBATCH --mem=12G
#SBATCH --nice=10000
#SBATCH -t 2:00:00
# aarch64 Webots R2025a build and package (rootless podman, incremental), submitted by submit.sh
# from ~/webots-aarch64/kit on the build node (home directories are not shared between nodes).
# Low priority; it yields to the timing-sensitive mn-* experiments: if an mn-* job is running on
# this node when it starts, or starts here while the build runs, the build stops, resubmits itself
# behind those jobs and exits. The clone and objects stay in ~/webots-aarch64/webots.
set -u
node=$(hostname -s)
work=$HOME/webots-aarch64
kit=$work/kit
mn_here() { squeue -h -w "$node" -o "%i %j %T" | awk '$2 ~ /^mn-/ && $3 == "RUNNING" {print $1}' | paste -sd:; }
yield_to() {
  sbatch -w "$node" -o "$work/slurm-%j.out" --dependency=afterany:$1 "$kit/slurm_job.sh"
  echo "$(date -u +%FT%TZ) mn-* running on $node ($1): resubmitted behind them"; exit 0
}
mn=$(mn_here); [ -z "$mn" ] || yield_to "$mn"
cd "$work"
image=localhost/webots-aarch64-build:r2025a
podman image exists "$image" || podman build --memory=6g --cpu-quota=400000 -t "$image" -f "$kit/Containerfile" "$kit" > image.log 2>&1
cname=webots-arm-build-$SLURM_JOB_ID
nice -n 10 podman run --rm --name "$cname" --memory=12g --cpus=${SLURM_CPUS_PER_TASK:-14} \
  -e JOBS=${SLURM_CPUS_PER_TASK:-14} -v "$work:/w" -v "$kit:/kit:ro" -v "$kit/patches:/patches:ro" \
  "$image" bash /kit/build.sh > build.log 2>&1 &
pid=$!
while kill -0 $pid 2>/dev/null; do
  sleep 20
  mn=$(mn_here)
  if [ -n "$mn" ]; then podman stop -t 5 "$cname" >/dev/null 2>&1; wait $pid; yield_to "$mn"; fi
done
wait $pid; rc=$?; echo "exit=$rc"
tail -25 build.log
exit $rc
