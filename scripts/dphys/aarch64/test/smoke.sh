#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
# Smoke tests of the aarch64 build on a qc node (run from ~/webots-aarch64 after submit.sh/build):
#  1. compile the test controllers in the build image against ~/webots-aarch64/webots;
#  2. build the runtime image from the tarball;
#  3. in the runtime image (Webots from the tarball at /usr/local/webots): the NAO speed worlds
#     (nao_fast: NAO at rest, nao_active: NAO waving, both 60 s sim at 8 ms in --mode=fast),
#     a normal C controller, an <extern> controller over TCP and the W3D stream.
# usage: srun -w NODE --nice=100 -c 2 --mem=4G nice -n 10 ~/webots-aarch64/kit/test/smoke.sh
set -u
work=$HOME/webots-aarch64 kit=$HOME/webots-aarch64/kit
build=localhost/webots-aarch64-build:r2025a runtime=localhost/webots-aarch64:r2025a
rm -rf "$work/test" && cp -r "$kit/test" "$work/test"
podman run --rm --memory=2g -v "$work/webots:/webots:ro" -v "$work/test:/test" "$build" \
  make -s -C /test/controllers -f Makefile.local WEBOTS_HOME=/webots || exit 1
podman image exists "$runtime" || podman build --memory=4g --cpu-quota=400000 -t "$runtime" -f "$kit/Containerfile.runtime" "$work" > "$work/runtime-image.log" 2>&1 || exit 1
run() { podman run --rm --memory=4g --cpus=2 -v "$work/test:/test" "$runtime" "$@"; }
for w in nao_fast nao_active; do
  echo "=== $w"; run /test/run_world.sh /usr/local/webots /test/worlds/$w.wbt 2>&1 | grep -E "timer:|run_world|rror"
done
echo "=== controllers and W3D"; run /test/test_extern_w3d.sh /usr/local/webots 1234
