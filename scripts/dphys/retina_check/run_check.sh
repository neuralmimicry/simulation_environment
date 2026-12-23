#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Retina comparison: render worlds/nm_retina_check.wbt twice, once per OpenGL
# vendor (A, then B), and compare what the fly eyes and the NAO's CameraTop
# would feed their networks (compare.py). On a GPU host: A nvidia, B mesa.
# Robots are not handed between renderers until this passes on the host
# (docs/dphys-deployment.md, "GPU rendering").
#
# usage: run_check.sh OUT_DIR --max-retina-delta X [--a nvidia|mesa] [--b nvidia|mesa]
#          [--a-env K=V]... [--b-env K=V]... [--prefs mesa|none] [--port P]
#          [--frames N] [--timeout S]
#
# Each render gets its own empty HOME with the camera preferences pinned
# (webots_gl_prefs.py, profile --prefs, default mesa) and logs the renderer
# Webots got (gl_vendor.py renderer). --port is Webots' TCP port for both
# renders and the probes (default 1244): never a live world's port (1234 on
# the Webots hosts). Local check without a GPU: --a mesa --b mesa, and
# --a-env LP_NUM_THREADS=1 --b-env LP_NUM_THREADS=2. Exit status: that of
# compare.py (0 pass, 1 fail, 2 not comparable); 2 also when a render that
# asked for nvidia did not get it; 3 if a render failed.
# Env: WEBOTS_HOME (default /usr/local/webots).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
dphys="$(cd "$here/.." && pwd)"
protos="$(cd "$here/../../../webots_world/protos" && pwd)"
webots_home="${WEBOTS_HOME:-/usr/local/webots}"

usage() { sed -n '11,13p' "$0" >&2; exit 2; }
[[ $# -ge 1 ]] || usage
out=$1; shift
max_delta="" a_vendor=nvidia b_vendor=mesa prefs=mesa port=1244 frames=16 timeout_s=300
a_env=() b_env=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --max-retina-delta) max_delta=$2; shift 2 ;;
    --a) a_vendor=$2; shift 2 ;;
    --b) b_vendor=$2; shift 2 ;;
    --a-env) a_env+=("$2"); shift 2 ;;
    --b-env) b_env+=("$2"); shift 2 ;;
    --prefs) prefs=$2; shift 2 ;;
    --port) port=$2; shift 2 ;;
    --frames) frames=$2; shift 2 ;;
    --timeout) timeout_s=$2; shift 2 ;;
    *) usage ;;
  esac
done
[[ -n "$max_delta" ]] || { echo "run_check.sh: --max-retina-delta is required (the owner sets it)" >&2; exit 2; }
for v in "$a_vendor" "$b_vendor"; do
  [[ "$v" == nvidia || "$v" == mesa ]] || { echo "run_check.sh: vendor must be nvidia or mesa, not $v" >&2; exit 2; }
done
mkdir -p "$out"

# Remove the current render's temporary project and home on any exit,
# including a timeout or a signal.
project="" home=""
cleanup() { [[ -n "$project" ]] && rm -rf "$project"; [[ -n "$home" ]] && rm -rf "$home"; project="" home=""; }
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

render() {  # render NAME VENDOR [K=V...]
  local name=$1 vendor=$2; shift 2
  local dir="$out/$name"
  rm -rf "$dir"; mkdir -p "$dir"
  project=$(mktemp -d "${TMPDIR:-/tmp}/nm-retina-project.XXXXXX")
  home=$(mktemp -d "${TMPDIR:-/tmp}/nm-retina-home.XXXXXX")
  cp -r "$here/worlds" "$here/controllers" "$project/"
  ln -s "$protos" "$project/protos"
  local -a envs=(HOME="$home" XDG_CONFIG_HOME="$home/.config" WEBOTS_HOME="$webots_home"
                 __GLX_VENDOR_LIBRARY_NAME="$vendor" NM_RETINA_OUT="$dir" NM_RETINA_FRAMES="$frames" "$@")
  env "${envs[@]}" python3 "$dphys/webots_gl_prefs.py" pin --profile "$prefs" > "$dir/prefs.txt"
  env "${envs[@]}" python3 "$dphys/gl_vendor.py" renderer --port "$port" > "$dir/renderer.txt" \
    || echo unknown > "$dir/renderer.txt"
  echo "render $name: vendor $vendor, renderer $(cat "$dir/renderer.txt"), prefs $(cat "$dir/prefs.txt") $*" >&2
  local rc=0
  env "${envs[@]}" timeout --kill-after=15 "$timeout_s" \
    xvfb-run -a -s '-screen 0 640x480x24 +extension GLX +render -noreset' \
    "$webots_home/webots" --batch --stdout --stderr --mode=fast --no-rendering --minimize \
    --port="$port" "$project/worlds/nm_retina_check.wbt" > "$dir/webots.log" 2>&1 || rc=$?
  cleanup
  if [[ ! -e "$dir/rc_fly/done" || ! -e "$dir/rc_nao/done" ]]; then
    echo "render $name failed (webots exit $rc); see $dir/webots.log" >&2
    return 1
  fi
}

render a "$a_vendor" ${a_env[@]+"${a_env[@]}"} || exit 3
render b "$b_vendor" ${b_env[@]+"${b_env[@]}"} || exit 3
# A render that asked for NVIDIA but got another renderer would compare
# Mesa with Mesa and pass: refuse it as not comparable.
for name in a b; do
  vendor=$a_vendor; [[ $name == b ]] && vendor=$b_vendor
  if [[ "$vendor" == nvidia ]] && ! grep -qi nvidia "$out/$name/renderer.txt"; then
    echo "render $name asked for nvidia but got $(cat "$out/$name/renderer.txt"): not a GPU comparison" >&2
    exit 2
  fi
done
rc=0
python3 "$here/compare.py" "$out/a" "$out/b" --max-retina-delta "$max_delta" | tee "$out/compare.json" || rc=$?
exit "$rc"
