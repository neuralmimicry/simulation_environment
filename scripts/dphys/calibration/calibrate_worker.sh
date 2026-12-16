#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Calibrate this host for distributed-physics workers and print its step rate.
# usage: calibrate_worker.sh CACHE_JSON
#
# Runs worlds/nm_dphys_calibration.wbt (one waving NAO, 8 ms step) headless in
# fast mode and prints sim seconds per wall second, for example "2.21". The
# result is cached in CACHE_JSON, keyed by host, architecture, Webots release
# and the calibration world and controller. Workers on one host share the
# cache, and a lock makes them calibrate one at a time. A cached result older
# than NM_DPHYS_CALIBRATION_MAX_AGE_S (default 7 days) is measured again.
# Env: WEBOTS_HOME (default /usr/local/webots), NM_DPHYS_HOST, NM_DPHYS_CALIBRATION_SIM_S
# (default 20), NM_DPHYS_CALIBRATION_TIMEOUT_S (default 180).
# Exit status 1, with nothing on stdout, if the run fails; the worker then
# starts uncalibrated and the coordinator learns its speed from its load.
set -u
cache=$1
here="$(cd "$(dirname "$0")" && pwd)"
webots_home="${WEBOTS_HOME:-/usr/local/webots}"
max_age=${NM_DPHYS_CALIBRATION_MAX_AGE_S:-604800}
mkdir -p "$(dirname "$cache")"
release=$(head -n 1 "$webots_home/resources/version.txt" 2>/dev/null | tr -d '[:space:]')
# The calibration world is in R2027a format; older releases cannot load it.
case "$release" in
  R20[01]*|R202[0-6]*) echo "calibration needs Webots R2027a or later, not $release" >&2; exit 1 ;;
esac
content=$(cat "$here/worlds/nm_dphys_calibration.wbt" "$here/controllers/nm_dphys_calibrate/nm_dphys_calibrate.py" \
  | sha256sum | cut -c1-16)
# NM_DPHYS_HOST: the host's name when this runs in a container (whose own
# hostname changes with every container).
key="${NM_DPHYS_HOST:-$(hostname -s)}|$(uname -m)|${release:-unknown}|$content"
# With GPU rendering (launch_worker.sh, NM_DPHYS_GPU=auto), the renderer and
# the pinned camera preferences are part of the key ("|" replaced: field 3
# must stay the release). Without it the key is as before.
if [ -n "${NM_DPHYS_GL_RENDERER:-}" ]; then
  key="$key|$(printf '%s' "$NM_DPHYS_GL_RENDERER" | tr '|' '/')|$(printf '%s' "${NM_DPHYS_GL_PREFS_SIGNATURE:-none}" | tr '|' '/')"
fi

cached_rate() {
  python3 - "$cache" "$key" "$max_age" <<'PY'
import json, sys, time
path, key, max_age = sys.argv[1], sys.argv[2], float(sys.argv[3])
try:
    with open(path, encoding="utf-8") as f:
        doc = json.load(f)
except (OSError, ValueError):
    sys.exit(1)
if doc.get("key") != key or time.time() - float(doc.get("measured_at", 0)) > max_age:
    sys.exit(1)
rate = float(doc.get("step_rate", 0))
if rate <= 0:
    sys.exit(1)
print(rate)
PY
}

exec 9>"$cache.lock"
flock -w 600 9 || exit 1
if rate=$(cached_rate); then echo "$rate"; exit 0; fi
work=$(mktemp -d "${TMPDIR:-/tmp}/nm-dphys-calibration.XXXXXX")
trap 'rm -rf "$work"' EXIT
cp -r "$here/worlds" "$here/controllers" "$work/"
result="$work/result.json"
NM_DPHYS_CALIBRATION_OUT="$result" WEBOTS_HOME="$webots_home" \
  timeout --kill-after=15 "${NM_DPHYS_CALIBRATION_TIMEOUT_S:-180}" \
  xvfb-run -a -s '-screen 0 640x480x24 +extension GLX +render -noreset' \
  "$webots_home/webots" --batch --stdout --stderr --mode=fast --no-rendering --minimize \
  "$work/worlds/nm_dphys_calibration.wbt" > "$work/webots.log" 2>&1
python3 - "$result" "$cache" "$key" <<'PY' || exit 1
import json, os, sys, time
result, cache, key = sys.argv[1:4]
try:
    with open(result, encoding="utf-8") as f:
        doc = json.load(f)
except (OSError, ValueError):
    sys.exit(1)
if float(doc.get("step_rate", 0)) <= 0:
    sys.exit(1)
doc.update(key=key, measured_at=round(time.time(), 3))
if not doc.get("webots"):
    doc["webots"] = key.split("|")[2]
tmp = cache + ".tmp"
with open(tmp, "w", encoding="utf-8") as f:
    json.dump(doc, f)
os.replace(tmp, cache)
print(doc["step_rate"])
PY
