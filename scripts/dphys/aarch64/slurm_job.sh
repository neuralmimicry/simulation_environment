#!/usr/bin/env bash
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#SBATCH -J dphys-webots-arm
#SBATCH -w qc00
#SBATCH -c 16
#SBATCH --mem=16G
#SBATCH --nice=10000
#SBATCH -t 6:00:00
#SBATCH -o /home/pbisaacs/dphys-arm/slurm-%j.out
# aarch64 Webots R2025a build (rootless podman, incremental). Low priority; it
# yields to the timing-sensitive mn-* experiments on this node: if an mn-* job
# is running here when this starts, or starts here while the build runs, the
# build stops, resubmits itself behind those jobs and exits. The source and
# object tree stay on the host volume, so the next run resumes.
set -u
node=$(hostname -s)
mn_here() { squeue -h -w "$node" -o "%i %j %T" | awk '$2 ~ /^mn-/ && $3 == "RUNNING" {print $1}' | paste -sd:; }
yield_to() {
  mkdir -p ~/dphys-arm; scontrol write batch_script "$SLURM_JOB_ID" ~/dphys-arm/job_resubmit.sh >/dev/null
  sbatch --dependency=afterany:$1 ~/dphys-arm/job_resubmit.sh
  echo "$(date -u +%FT%TZ) mn-* running on $node ($1): resubmitted behind them"; exit 0
}
mn=$(mn_here); [ -z "$mn" ] || yield_to "$mn"
mkdir -p ~/dphys-arm && cd ~/dphys-arm
cat > Containerfile <<'CF'
# Build environment for Webots R2025a on linux/aarch64 (no upstream binaries exist).
FROM docker.io/library/ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      git make g++ gcc python3 pkg-config cmake wget ca-certificates xz-utils bzip2 file \
      qt6-base-dev qt6-base-dev-tools qt6-websockets-dev qt6-declarative-dev libqt6opengl6-dev \
      qt6-l10n-tools qt6-qpa-plugins libqt6svg6 \
      libassimp-dev libopenal-dev libfreetype-dev libglu1-mesa-dev libgl-dev libegl-dev \
      libglm-dev libstb-dev libzip-dev libssh-dev libreadline-dev libssl-dev libx11-dev libxrandr-dev libxi-dev \
      xvfb xauth libgl1-mesa-dri libglx-mesa0 libxkbcommon-x11-0 libxcb-cursor0 lsb-release \
      && rm -rf /var/lib/apt/lists/*
# OIS 1.4 (Webots links libOIS 1.4; distro ships 1.3) and SVOX pico (Webots needs internal headers).
RUN git clone --depth 1 -b v1.5.1 https://github.com/wgois/OIS.git /tmp/ois && \
    cmake -S /tmp/ois -B /tmp/ois/b -DCMAKE_INSTALL_PREFIX=/usr/local -DOIS_BUILD_DEMOS=OFF -DOIS_BUILD_SHARED_LIBS=ON && \
    make -C /tmp/ois/b -j8 install && rm -rf /tmp/ois
RUN git clone --depth 1 https://github.com/naggety/picotts.git /tmp/pico && \
    mkdir -p /usr/local/include/libpico && cp /tmp/pico/pico/lib/*.h /usr/local/include/libpico/ && \
    gcc -shared -fPIC -O2 -w -o /usr/local/lib/libpico.so /tmp/pico/pico/lib/*.c && rm -rf /tmp/pico && ldconfig
CF
cat > build.sh <<'BS'
#!/usr/bin/env bash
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
BS
chmod +x build.sh
podman image exists localhost/nm-webots-build:arm64 || podman build -t localhost/nm-webots-build:arm64 -f Containerfile . > image.log 2>&1
cname=dphys-arm-build-$SLURM_JOB_ID
nice -n 15 podman run --rm --name "$cname" --network host -e JOBS=${SLURM_CPUS_PER_TASK:-8} -v ~/dphys-arm:/w \
  localhost/nm-webots-build:arm64 bash /w/build.sh > build.log 2>&1 &
pid=$!
while kill -0 $pid 2>/dev/null; do
  sleep 20
  mn=$(mn_here)
  if [ -n "$mn" ]; then podman stop -t 5 "$cname" >/dev/null 2>&1; wait $pid; yield_to "$mn"; fi
done
wait $pid; echo exit=$?
tail -25 build.log
