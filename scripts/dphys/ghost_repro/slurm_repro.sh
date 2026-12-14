#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#SBATCH -J dphys-ghost-repro
#SBATCH -c 2
#SBATCH --mem=4G
#SBATCH --nice=10000
#SBATCH -t 0:20:00
#
# Ghost-removal repro on an arm64 qc node, inside the fork's runtime image.
# Submit from the node's copy of this directory (home directories are not
# shared between nodes):
#   sbatch -w qc04 -o ~/dphys-ghost-repro/slurm-%j.out ~/dphys-ghost-repro/kit/slurm_repro.sh IMAGE
# IMAGE defaults to localhost/webots-nm-runtime:r2027a-acoustics-1-arm64.
#
# Low priority (--nice=10000), capped at 2 CPUs and 3 GB in the container. It
# yields to the timing-sensitive mn-* experiments and to Gail training
# (gail-*): if one runs on this node it exits without running and says so.
set -u
image=${1:-localhost/webots-nm-runtime:r2027a-acoustics-1-arm64}
node=$(hostname -s)
# Slurm runs a copy of this script from its spool directory, so the kit is
# found by path, not next to $0.
kit=${NM_GHOST_REPRO_KIT:-$HOME/dphys-ghost-repro/kit}
busy=$(squeue -h -w "$node" -o "%i %j %T" | awk '($2 ~ /^mn-/ || $2 ~ /^gail-/) && $3 == "RUNNING" {print $1 ":" $2}' | paste -sd,)
if [ -n "$busy" ]; then
  echo "$(date -u +%FT%TZ) $busy running on $node: not running the repro now"
  exit 0
fi
# Rootless podman needs the user's runtime directory, which exists only while
# the user has a systemd user manager: a lingering user, or an open login
# session for the whole job (phase 2 gives the service user linger).
if [ ! -w "/run/user/$(id -u)" ]; then
  echo "rootless podman needs /run/user/$(id -u) on $node: enable linger for $(id -un) there," \
    "or keep a login session open while the job runs"
  exit 3
fi
if ! podman image exists "$image"; then
  echo "image $image is not on $node; load it first (podman load < webots-nm-runtime-*.tar)"
  exit 3
fi
out="$HOME/dphys-ghost-repro/out-${SLURM_JOB_ID:-$$}"
NM_GHOST_REPRO_CPUS=${SLURM_CPUS_PER_TASK:-2} NM_GHOST_REPRO_MEMORY=3g \
  nice -n 10 bash "$kit/run_repro.sh" --image "$image" --out "$out"
