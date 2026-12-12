#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
# Build Webots R2025a for linux/aarch64 from the upstream tag and package the runnable tree.
# Runs inside the image built from ./Containerfile, with the host work directory at /w and
# ./patches at /patches. Incremental: the clone and the objects stay in /w/webots.
# Output: /w/webots-R2025a-aarch64.tar.xz (extracts to webots/; install as /usr/local/webots).
set -euo pipefail
TAG=${WEBOTS_TAG:-R2025a}
N=${JOBS:-14}
cd /w
if [ ! -d webots/.git ]; then
  git clone --depth 1 --branch "$TAG" --recurse-submodules --shallow-submodules \
    https://github.com/cyberbotics/webots.git webots
fi
cd webots
for p in /patches/*.patch; do
  if git apply --check "$p" 2>/dev/null; then
    git apply "$p" && echo "# applied $(basename "$p")"
  elif git apply --reverse --check "$p" 2>/dev/null; then
    echo "# already applied $(basename "$p")"
  else
    echo "cannot apply $p" >&2; exit 1
  fi
done
chmod +x scripts/install/linux_system_dependencies.sh
export WEBOTS_HOME=/w/webots
stamp() { echo "### $(date -u +%FT%TZ) $*"; }
# dependencies (system packages through the patched Makefile.linux), ODE, glad, wren, core
stamp webots_target; make -j"$N" webots_target
# libController, libCppController, Python API, webots-controller launcher (Java/MATLAB skip)
stamp controller; make -j"$N" -C src/controller release
# translations, generic robot window, qt_utils, physics plugin, generic controller
stamp resources; make -j"$N" -C resources release
# default controllers, libraries and plugins (vehicle, ros, ...)
stamp projects/default; make -j"$N" -C projects/default release
stamp package
file bin/webots-bin lib/controller/libController.so webots-controller
cd /w
tar -cf - --exclude='*/build' --exclude='*.o' --exclude='*.d' --exclude='*/.gitignore' \
  webots/webots webots/webots-controller webots/bin webots/lib webots/include webots/resources \
  webots/projects webots/LICENSE \
  | xz -T"$N" -6 > webots-R2025a-aarch64.tar.xz.part
mv webots-R2025a-aarch64.tar.xz.part webots-R2025a-aarch64.tar.xz
ls -la webots-R2025a-aarch64.tar.xz
sha256sum webots-R2025a-aarch64.tar.xz > webots-R2025a-aarch64.tar.xz.sha256
stamp done
