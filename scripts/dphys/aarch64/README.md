# Webots R2025a on linux/aarch64 (work in progress)

Cyberbotics ships no Linux aarch64 build. These files build Webots from the
`R2025a` tag in a rootless podman container on a qc node, using Ubuntu
24.04's Qt 6.4 and locally built OIS 1.5 and SVOX pico in place of the x86
prebuilt dependencies.

```sh
podman build -t localhost/nm-webots-build:arm64 -f Containerfile .
podman run --rm --network host -e JOBS=12 -v "$PWD":/w localhost/nm-webots-build:arm64 bash /w/build.sh
```

Run it through Slurm with a memory cap (`sbatch -c 12 --mem=12G`). `build.sh`
is incremental: the source tree stays on the host volume.

Status (9 December 2026): ODE (with Webots' multi-threaded extension), glad
and wren build; the Webots core build is past the Qt include-path fix and
stopped at a missing `stb_image.h` (the `src/stb` submodule is not in a
shallow clone; `build.sh` now uses libstb-dev). See
`docs/distributed-physics.md`.
