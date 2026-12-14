#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
# Copy this kit to NODE:~/webots-aarch64/kit and submit the low-priority build job there.
# usage: submit.sh NODE_HOST [SLURM_NODE_NAME]   e.g. submit.sh 192.168.1.65 qc05
set -eu
host=$1 node=${2:-$1}
here="$(cd "$(dirname "$0")" && pwd)"
ssh "$host" 'mkdir -p ~/webots-aarch64/kit'
rsync -a --delete --exclude test/controllers/*/build "$here/" "$host:webots-aarch64/kit/"
ssh "$host" "sbatch -w $node -o \$HOME/webots-aarch64/slurm-%j.out \$HOME/webots-aarch64/kit/slurm_job.sh"
