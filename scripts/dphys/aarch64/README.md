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

Status (10 December 2026): ODE (with Webots' multi-threaded extension),
glad, wren, the Webots core (`bin/webots-bin`) and the C, C++ and Python
controller libraries build; `stb` comes from libstb-dev and Qt's plugins
from the distribution. The stock Python sample world runs headless in fast
mode with its controllers. The Qt tools under `resources/` do not build
(not needed by headless workers); the distributed-physics world has not
been run yet. See `docs/distributed-physics.md`.
