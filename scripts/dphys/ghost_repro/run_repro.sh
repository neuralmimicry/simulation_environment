#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Run the ghost-removal repro once and print a verdict.
#
#   run_repro.sh --webots-home DIR [--out DIR]            # a Webots tree on this host
#   run_repro.sh --image IMAGE [--mount-webots DIR] [--out DIR]
#                                                        # inside a runtime image (rootless podman)
#
# --image runs the image's own Webots (WEBOTS_HOME, default /usr/local/webots);
# with --mount-webots a Webots tree from the host is mounted at /opt/webots and
# used instead (for example the stock R2027a tarball, extracted, in an image
# that only provides the runtime libraries).
# Env: NM_GHOST_REPRO_CYCLES (default 60), NM_GHOST_REPRO_VARIANTS (comma list,
# default all), NM_GHOST_REPRO_TIMEOUT_S (default 600), NM_GHOST_REPRO_CPUS
# and NM_GHOST_REPRO_MEMORY (container limits, default 2 and 3g),
# NM_GHOST_REPRO_ASSET_CACHE (Webots asset cache kept between image runs,
# default ~/.cache/nm-dphys-webots-assets).
#
# Exit status and the verdict line:
#   0 SAFE   every variant completed and Webots exited with status 0;
#   1 CRASH  Webots died (signal or non-zero status) before the last cycle;
#   2 HANG   the timeout ended the run;
#   3 ERROR  the run did not start (no report), or the second supervisor died.
# The JSON-lines report (out/ghost_repro.jsonl) names the variant and cycle a
# crash or hang happened in; Webots' own output is in out/webots.log.
set -u
here="$(cd "$(dirname "$0")" && pwd)"
webots_home="" image="" mount_webots="" out=""
while [ $# -gt 0 ]; do
  case "$1" in
    --webots-home) webots_home=$2; shift 2 ;;
    --image) image=$2; shift 2 ;;
    --mount-webots) mount_webots=$2; shift 2 ;;
    --out) out=$2; shift 2 ;;
    *) echo "unknown argument $1" >&2; exit 3 ;;
  esac
done
if [ -z "$webots_home" ] && [ -z "$image" ]; then
  echo "give --webots-home or --image" >&2; exit 3
fi
out=${out:-$(mktemp -d "${TMPDIR:-/tmp}/nm-ghost-repro.XXXXXX")}
mkdir -p "$out"
out="$(cd "$out" && pwd)"
timeout_s=${NM_GHOST_REPRO_TIMEOUT_S:-600}
# Webots writes project files next to the world, so it runs on a copy.
project="$out/project"
rm -rf "$project"
cp -r "$here" "$project"
rm -f "$project/run_repro.sh" "$project/slurm_repro.sh"
report="$out/ghost_repro.jsonl"
: > "$report"
xvfb=(xvfb-run -a -s '-screen 0 640x480x24 +extension GLX +render -noreset')
args=(--batch --stdout --stderr --mode=fast --no-rendering --minimize)
start=$(date +%s)
if [ -n "$image" ]; then
  name="nm-ghost-repro-$$"
  # The container outlives a killed podman client (scancel, timeout): remove it.
  trap 'podman rm -f -t 2 "$name" > /dev/null 2>&1' EXIT
  trap 'exit 2' TERM INT
  # Webots R2027a downloads the official PROTOs a world names (by their
  # R2027a URL) into its asset cache on first use; keep that cache between
  # runs, so only the first run needs the network.
  cache=${NM_GHOST_REPRO_ASSET_CACHE:-$HOME/.cache/nm-dphys-webots-assets}
  mkdir -p "$cache"
  mounts=(-v "$project:/repro:Z" -v "$out:/out:Z" -v "$cache:/root/.cache/Cyberbotics/Webots/assets:Z")
  launcher='"${WEBOTS_HOME:-/usr/local/webots}/webots"'
  if [ -n "$mount_webots" ]; then
    mounts+=(-v "$(cd "$mount_webots" && pwd):/opt/webots:ro")
    launcher=/opt/webots/webots
  fi
  # --init: xvfb-run must not be PID 1. It waits for Xvfb's SIGUSR1, which
  # PID 1 of a PID namespace can miss, and then hangs for ever.
  timeout --kill-after=30 "$timeout_s" podman run --rm --init --name "$name" \
    --cpus "${NM_GHOST_REPRO_CPUS:-2}" --memory "${NM_GHOST_REPRO_MEMORY:-3g}" \
    -e NM_GHOST_REPRO_REPORT=/out/ghost_repro.jsonl \
    -e NM_GHOST_REPRO_CYCLES="${NM_GHOST_REPRO_CYCLES:-60}" \
    -e NM_GHOST_REPRO_VARIANTS="${NM_GHOST_REPRO_VARIANTS:-}" \
    "${mounts[@]}" "$image" \
    bash -c "${xvfb[*]@Q} $launcher ${args[*]} /repro/worlds/ghost_removal.wbt" \
    > "$out/webots.log" 2>&1
  rc=$?
  podman rm -f "$name" > /dev/null 2>&1 || true
else
  NM_GHOST_REPRO_REPORT="$report" WEBOTS_HOME="$webots_home" \
    timeout --kill-after=30 "$timeout_s" "${xvfb[@]}" "$webots_home/webots" "${args[@]}" \
    "$project/worlds/ghost_removal.wbt" > "$out/webots.log" 2>&1
  rc=$?
fi
wall=$(( $(date +%s) - start ))
last=$(tail -n 1 "$report" 2>/dev/null)
webots=$(grep -m1 '"event":"start"' "$report" 2>/dev/null | sed -n 's/.*"webots":"\([^"]*\)".*/\1/p')
if grep -q "'nm_ghost_setter' controller exited with status: [1-9]" "$out/webots.log" 2>/dev/null; then
  # The second supervisor died, so cross_supervisor did not run as meant.
  verdict=ERROR status=3
elif grep -q '"done":true' "$report" 2>/dev/null && [ "$rc" -eq 0 ]; then
  verdict=SAFE status=0
elif [ "$rc" -eq 124 ] || [ "$rc" -eq 137 ]; then
  verdict=HANG status=2
elif [ ! -s "$report" ]; then
  verdict=ERROR status=3
else
  verdict=CRASH status=1
fi
echo "ghost_repro verdict=$verdict webots=${webots:-?} exit=$rc wall_s=$wall out=$out"
echo "ghost_repro last=$last"
echo "ghost_repro setter=$(grep '"event": *"setter"' "$report" 2>/dev/null | tail -n 1)"
if [ "$verdict" != SAFE ]; then
  grep -E 'Segmentation|signal|crash|ERROR|Traceback|Error' "$out/webots.log" | head -n 5
fi
exit "$status"
