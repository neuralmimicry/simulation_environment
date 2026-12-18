#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License. See LICENSE in the project root.
set -euo pipefail

webots_home="${WEBOTS_HOME:-/usr/local/webots}"
runtime_world="${NM_WEBOTS_RUNTIME_WORLD_FILE:?NM_WEBOTS_RUNTIME_WORLD_FILE is required}"
source_world="${NM_WEBOTS_SOURCE_WORLD_FILE:?NM_WEBOTS_SOURCE_WORLD_FILE is required}"

source_dir="$(cd "$(dirname "$source_world")/.." && pwd)"
capabilities_file="${NM_WEBOTS_CAPABILITIES_FILE:-$source_dir/configs/robot_capabilities.json}"
legacy_source_revision="$(
  {
    sha256sum "$source_world"
    [[ ! -r "$capabilities_file" ]] || sha256sum "$capabilities_file"
    find "$source_dir/protos" -maxdepth 1 -type f -name '*.proto' -print0 \
      | sort -z \
      | xargs -0 -r sha256sum
  } | sha256sum | cut -d' ' -f1
)"
binding_revision="${NM_WEBOTS_BINDINGS_REVISION:-unconfigured}"
source_revision="$(printf '%s\n%s\n' "$legacy_source_revision" "$binding_revision" | sha256sum | cut -d' ' -f1)"

if [[ "${1:-}" == "--print-source-revision" ]]; then
  printf '%s\n' "$source_revision"
  exit 0
fi

if [[ -s "$runtime_world" ]]; then
  revision_file="${runtime_world}.source-revision"
  saved_revision=""
  [[ -r "$revision_file" ]] && saved_revision="$(<"$revision_file")"
  if [[ "$saved_revision" == "$source_revision" ]]; then
    world="$runtime_world"
  elif [[ "$saved_revision" == "$legacy_source_revision" ]]; then
    # Keep the saved ecology and robot poses during the first deployment of
    # binding-aware robot selection; the supervisor will prune only unbound slots.
    world="$runtime_world"
  else
    # A changed source world or PROTO graph needs a fresh Webots scene. Keep
    # the previous snapshot recoverable; the ecology supervisor preserves
    # elapsed world time independently and marks the new snapshot after save.
    previous_revision="${saved_revision:-legacy}"
    previous_revision="${previous_revision:0:12}"
    backup_world="${runtime_world}.pre-${previous_revision}"
    if [[ ! -e "$backup_world" ]]; then
      cp -a --reflink=auto "$runtime_world" "$backup_world"
    fi
    world="$source_world"
  fi
else
  world="$source_world"
fi

export NM_WEBOTS_SOURCE_REVISION="$source_revision"

# OpenGL for the cameras (NM_WEBOTS_GL_VENDOR: auto, nvidia or mesa; set by the
# unit). gl_vendor.py picks the GPU only when it has room beside Gail (auto),
# leased for this process's life; the camera preferences are pinned
# (NM_WEBOTS_GL_PREFS, none by default); and if Webots does not get an NVIDIA
# renderer the world uses Mesa. Unset: __GLX_VENDOR_LIBRARY_NAME stays as the
# environment has it (the unit before auto existed).
if [[ -n "${NM_WEBOTS_GL_VENDOR:-}" ]]; then
  tools="${NM_WEBOTS_TOOLS_DIR:-}"
  stream_port="${NM_WEBOTS_STREAM_PORT:-1234}"
  NM_GL_VENDOR=mesa NM_GL_REASON="gl_vendor.py unavailable" NM_GL_LEASED=0
  gl_prefs=unpinned gl_renderer=unknown
  if [[ -n "$tools" && -r "$tools/gl_vendor.py" ]]; then
    if gl_choice="$(python3 "$tools/gl_vendor.py" select --purpose webots-shared-world \
        --need-mib "${NM_WEBOTS_GPU_NEED_MIB:-256}" --lease-pid $$ --mode "$NM_WEBOTS_GL_VENDOR")"; then
      eval "$gl_choice"
    fi
    export __GLX_VENDOR_LIBRARY_NAME="$NM_GL_VENDOR"
    gl_prefs="$(WEBOTS_HOME="$webots_home" python3 "$tools/webots_gl_prefs.py" pin \
      --profile "${NM_WEBOTS_GL_PREFS:-none}")" || gl_prefs=unpinned
    # The probe opens Webots' TCP server: on the stream port, which is free
    # until this world starts.
    gl_renderer="$(WEBOTS_HOME="$webots_home" python3 "$tools/gl_vendor.py" renderer --port "$stream_port")" \
      || gl_renderer=unknown
    if [[ "$NM_GL_VENDOR" == nvidia ]] && ! grep -qi nvidia <<<"$gl_renderer"; then
      echo "shared world: GPU chosen ($NM_GL_REASON) but Webots gets renderer '$gl_renderer'; using Mesa" >&2
      if [[ "$NM_GL_LEASED" == 1 ]]; then
        python3 "$tools/gl_vendor.py" unlease --purpose webots-shared-world --pid $$ || true
      fi
      NM_GL_VENDOR=mesa NM_GL_REASON="NVIDIA renderer not available"
      export __GLX_VENDOR_LIBRARY_NAME=mesa
      gl_renderer="$(WEBOTS_HOME="$webots_home" python3 "$tools/gl_vendor.py" renderer --port "$stream_port")" \
        || gl_renderer=unknown
    fi
  else
    # Without the chooser only an explicit vendor is honoured; auto means Mesa.
    if [[ "$NM_WEBOTS_GL_VENDOR" == nvidia ]]; then NM_GL_VENDOR=nvidia NM_GL_REASON="forced (no gl_vendor.py)"; fi
    export __GLX_VENDOR_LIBRARY_NAME="$NM_GL_VENDOR"
  fi
  echo "shared world: OpenGL $NM_GL_VENDOR ($NM_GL_REASON); renderer $gl_renderer; prefs $gl_prefs" >&2
fi

exec "${NM_WEBOTS_XVFB_RUN:-/usr/bin/xvfb-run}" -a -s '-screen 0 1920x1080x24 +extension GLX +render -noreset' \
  "$webots_home/webots" --batch --stdout --stderr --mode=realtime --no-rendering --stream=w3d --port="${NM_WEBOTS_STREAM_PORT:-1234}" "$world"
