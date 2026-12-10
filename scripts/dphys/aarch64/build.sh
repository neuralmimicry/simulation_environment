#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
# Incremental Webots R2025a build for aarch64 inside the nm-webots-build image.
# The source tree lives on the host volume (/w), so a re-run only rebuilds what changed.
set -euo pipefail
cd /w
# Packages found missing after the image was built (kept here so reruns stay incremental).
dpkg -s libglm-dev >/dev/null 2>&1 || { apt-get update -qq && apt-get install -y -qq --no-install-recommends libglm-dev libstb-dev >/dev/null; }
[ -d webots/.git ] || git clone --depth 1 --branch R2025a https://github.com/cyberbotics/webots.git webots
cd webots
export WEBOTS_HOME=/w/webots
A=/usr/lib/aarch64-linux-gnu
mkdir -p lib/webots include bin/qt include/libassimp
# Point Webots' bundled-dependency layout at distro or locally built libraries.
ln -sfn /usr/include/aarch64-linux-gnu/qt6 include/qt
ln -sf /usr/lib/qt6/libexec/moc bin/qt/moc
ln -sf /usr/lib/qt6/bin/lrelease bin/qt/lrelease
ln -sf /usr/lib/qt6/bin/lupdate bin/qt/lupdate
ln -sf $A/libQt6Core.so.6 lib/webots/libQt6Core.so.6.5.3
# bin/qt.conf points Qt at lib/webots/qt; use the distribution's plugins (xcb, offscreen).
mkdir -p lib/webots/qt && ln -sfn $A/qt6/plugins lib/webots/qt/plugins
# Webots includes <OIS/OISJoyStick.h> from include/libOIS; OIS 1.5 installs to include/ois.
[ -L include/libOIS ] && rm include/libOIS
mkdir -p include/libOIS && ln -sfn /usr/local/include/ois include/libOIS/OIS
ln -sf /usr/local/lib/libOIS.so lib/webots/libOIS-1.4.0.so
ln -sf /usr/local/lib/libOIS.so lib/webots/libOIS.so
ln -sfn /usr/include include/libassimp/include
ln -sf $A/libassimp.so lib/webots/libassimp.so
# SVOX pico's headers name parameters `this`, which C++ rejects; Webots'
# bundled copy renames them. Do the same on a copy.
mkdir -p /w/pico_include && for f in /usr/local/include/libpico/*.h; do
  sed -E 's/\bthis\b/this_/g' "$f" > /w/pico_include/$(basename "$f"); done
[ -L include/libpico ] && rm include/libpico
ln -sfn /w/pico_include include/libpico
ln -sf /usr/local/lib/libpico.so lib/webots/libpico.so
[ -e lib/webots/libopenal.so ] || ln -sf $A/libopenal.so lib/webots/libopenal.so
# Webots headers include <QtCore/QObject>, so the Qt include root must be on the path as well.
sed -i 's|^\(QT_CORE_INCLUDE *= -isystem $(WEBOTS_PATH)/include/qt/QtCore\)$|\1 -isystem $(WEBOTS_PATH)/include/qt|' src/webots/Makefile
grep -n '^QT_CORE_INCLUDE' src/webots/Makefile
# stb comes from libstb-dev (/usr/include/stb) on aarch64.
mkdir -p include/stb_compat && for f in /usr/include/stb/*.h; do ln -sf "$f" include/stb_compat/; done
# The controller library looks in src/stb, which x86 fills from a download.
mkdir -p src/stb && for f in /usr/include/stb/*.h; do ln -sf "$f" src/stb/; done
sed -i 's|^\(STB_INCLUDE *= .*\)$|\1 -isystem $(WEBOTS_PATH)/include/stb_compat|' src/webots/Makefile
N=${JOBS:-12}
# Skip dependencies/Makefile.linux (x86-only prebuilt downloads); build the targets directly.
python3 scripts/packaging/generate_proto_list.py || true
for d in src/ode src/glad src/wren src/webots; do
  echo "== $d"
  if ! make -k -j"$N" -C $d release WEBOTS_HOME=$WEBOTS_HOME > /w/make_${d//\//_}.log 2>&1; then
    echo "FAILED in $d"; grep -E "error" /w/make_${d//\//_}.log | sort | uniq -c | sort -rn | head -40; exit 1
  fi
done
echo "== controller"; make -j"$N" -C src/controller release WEBOTS_HOME=$WEBOTS_HOME 2>&1 | tail -30
echo "== resources"; make -j"$N" -C resources release WEBOTS_HOME=$WEBOTS_HOME 2>&1 | tail -30 || true
ls -la bin lib/webots | head -60
file bin/webots-bin 2>/dev/null || true
echo BUILD-DONE
