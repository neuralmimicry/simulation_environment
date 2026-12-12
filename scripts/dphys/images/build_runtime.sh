#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Build the distributed-physics worker image for this machine's architecture
# from a neuralmimicry Webots fork tarball. Nothing is pushed.
#
# usage: build_runtime.sh [options] TARBALL
#   --target runtime|devel|tools
#                            image target (default runtime; devel adds the
#                            C++ toolchain for building controllers, tools
#                            the websockets library for the merger)
#   --build NAME             fork build name (default r2027a-acoustics-1)
#   --repo REPO              image repository (default localhost/webots-nm-runtime)
#   --base IMAGE             Ubuntu base (default docker.io/library/ubuntu:24.04;
#                            must match the tarball's -ubuntuXX.XX suffix)
#   --save FILE              also write the image to FILE (podman save, for
#                            podman load on another host of the same arch)
#   --commit SHA             fork commit recorded in the image label
#
# Tag: REPO:BUILD-ARCH (runtime) or REPO:BUILD-ARCH-TARGET (devel, tools),
# ARCH being amd64 or arm64, e.g.
# localhost/webots-nm-runtime:r2027a-acoustics-1-arm64.
# The tarball must sit next to TARBALL.sha256, which is checked first. Builds
# are native: the tarball's architecture must be this machine's (no qemu).
# Run it at low priority on shared hosts, for example
#   systemd-run --user --scope -p MemoryMax=6G nice -n 10 build_runtime.sh ...
set -euo pipefail
target=runtime build=r2027a-acoustics-1 repo=localhost/webots-nm-runtime
base=docker.io/library/ubuntu:24.04 save="" commit=unknown
while [ $# -gt 1 ]; do
  case "$1" in
    --target) target=$2; shift 2 ;;
    --build) build=$2; shift 2 ;;
    --repo) repo=$2; shift 2 ;;
    --base) base=$2; shift 2 ;;
    --save) save=$2; shift 2 ;;
    --commit) commit=$2; shift 2 ;;
    *) echo "unknown option $1" >&2; exit 2 ;;
  esac
done
[ $# -eq 1 ] || { sed -n '5,28p' "$0" >&2; exit 2; }
tarball=$(realpath "$1")
here="$(cd "$(dirname "$0")" && pwd)"
case "$target" in runtime|devel|tools) ;; *) echo "target must be runtime, devel or tools" >&2; exit 2 ;; esac
name=$(basename "$tarball")
case "$name" in
  *-x86_64*.tar.xz) arch=amd64 machine=x86_64 ;;
  *-aarch64*.tar.xz) arch=arm64 machine=aarch64 ;;
  *) echo "cannot tell the architecture of $name" >&2; exit 2 ;;
esac
if [ "$(uname -m)" != "$machine" ]; then
  echo "$name is for $machine; build it on a $machine host (this is $(uname -m))" >&2
  exit 2
fi
case "$name" in
  *-ubuntu26.04.tar.xz) [ "$base" != docker.io/library/ubuntu:24.04 ] || base=docker.io/library/ubuntu:26.04 ;;
esac
[ -f "$tarball.sha256" ] || { echo "missing $tarball.sha256" >&2; exit 1; }
(cd "$(dirname "$tarball")" && sha256sum -c --status "$name.sha256") \
  || { echo "checksum mismatch for $name" >&2; exit 1; }
tag="$repo:$build-$arch"
[ "$target" = runtime ] || tag="$tag-$target"
ctx=$(mktemp -d "${TMPDIR:-/tmp}/webots-nm-runtime-ctx.XXXXXX")
trap 'rm -rf "$ctx"' EXIT
# The context holds only the tarball: hard link it when possible.
ln "$tarball" "$ctx/$name" 2>/dev/null || cp "$tarball" "$ctx/$name"
podman build --network=host --target "$target" \
  --build-arg BASE="$base" --build-arg TARBALL="$name" \
  --build-arg WEBOTS_BUILD="$build" --build-arg SOURCE_COMMIT="$commit" \
  --label ai.neuralmimicry.webots.tarball-sha256="$(cut -d' ' -f1 "$tarball.sha256")" \
  -t "$tag" -f "$here/Containerfile.runtime" "$ctx"
# Smoke: every Webots library resolves, and Webots reports its version.
podman run --rm "$tag" sh -c '
  cd /usr/local/webots && missing=0
  for f in bin/webots-bin lib/webots/*.so* lib/controller/*.so*; do
    [ -f "$f" ] || continue
    out=$(LD_LIBRARY_PATH=lib/webots:lib/controller ldd "$f" 2>&1 | grep "not found") && { echo "$f: $out"; missing=1; }
  done
  echo "webots $(head -n1 resources/version.txt) ($(cat neuralmimicry-build.txt), $(uname -m))"
  exit $missing'
if [ -n "$save" ]; then
  podman save -o "$save" "$tag"
  echo "saved $tag to $save"
fi
echo "$tag"
