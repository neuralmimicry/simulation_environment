#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#SBATCH -J dphys-image-build
#SBATCH -c 4
#SBATCH --mem=6G
#SBATCH --nice=10000
#SBATCH -t 1:30:00
#
# Build the arm64 worker image on a qc node (native, rootless podman), at low
# priority. Copy this directory and the tarball (with its .sha256) to the node
# first; home directories are not shared:
#   sbatch -w qc04 -o ~/dphys-images/slurm-%j.out ~/dphys-images/kit/slurm_build.sh \
#     ~/dphys-images/webots-nm-R2027a-aarch64.tar.xz [build_runtime.sh options]
# It yields to the timing-sensitive mn-* experiments and to Gail training
# (gail-*): if one runs on this node it exits without building and says so.
set -u
node=$(hostname -s)
kit=${NM_DPHYS_IMAGES_KIT:-$HOME/dphys-images/kit}
busy=$(squeue -h -w "$node" -o "%i %j %T" | awk '($2 ~ /^mn-/ || $2 ~ /^gail-/) && $3 == "RUNNING" {print $1 ":" $2}' | paste -sd,)
if [ -n "$busy" ]; then
  echo "$(date -u +%FT%TZ) $busy running on $node: not building now"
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
tarball=$1
shift
nice -n 10 bash "$kit/build_runtime.sh" "$@" "$tarball"
