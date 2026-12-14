# Webots R2025a on linux/aarch64

Cyberbotics ships no Linux aarch64 build of Webots. These files build the
`R2025a` tag for the qc00-qc05 pool (Ubuntu 24.04, 64k-page kernels). The
build runs in a rootless podman container. It uses two patches and Ubuntu
24.04 packages: Qt 6.4.2, OIS 1.3, SVOX pico, assimp 5.3 and OpenAL. These
replace the x86_64-only prebuilt archives that `dependencies/Makefile.linux`
downloads.

| File | Purpose |
|---|---|
| `Containerfile` | Build image (`localhost/webots-aarch64-build:r2025a`); also compiles the test controllers |
| `build.sh` | Clone the tag with its submodules, apply `patches/`, build, package `webots-R2025a-aarch64.tar.xz` |
| `slurm_job.sh` | The build as a low-priority Slurm job (14 cores, 12 GB); yields to running `mn-*` jobs on its node |
| `submit.sh` | Copy this directory to `NODE:~/webots-aarch64/kit` and submit `slurm_job.sh` there |
| `Containerfile.runtime` | Runtime image (`localhost/webots-aarch64:r2025a`): the tarball at `/usr/local/webots`, runtime libraries, Xvfb, Mesa, Python 3 |
| `test/` | Smoke tests: NAO speed worlds, a normal and an `<extern>` C controller, the W3D stream |
| `patches/` | The Webots patches, as `git format-patch` files |

```sh
scripts/dphys/aarch64/submit.sh 192.168.1.65 qc05          # build and package (about 10 min)
ssh 192.168.1.65 'srun -w qc05 --nice=100 -c 2 --mem=4G nice -n 10 ~/webots-aarch64/kit/test/smoke.sh'
```

The node then holds the following:
- `~/webots-aarch64/webots`: the build tree;
- `~/webots-aarch64/webots-R2025a-aarch64.tar.xz`, with its `.sha256`;
- the two images.

The tarball extracts to `webots/` and installs as `/usr/local/webots`. It
needs the runtime packages listed in `Containerfile.runtime`. The qc hosts
do not have them, and packages are not installed on the hosts, so run it in
the runtime image.

## Patches

1. `0001-install-add-linux_system_dependencies.sh-for-non-x86.patch` adds
   `scripts/install/linux_system_dependencies.sh`. The script lays out the
   distribution packages where the Webots makefiles expect them:
   - `include/qt/<Module>/<Module>` links into the system Qt headers, and
     `bin/qt/{moc,lrelease,lupdate}`;
   - `include/libOIS/OIS` points at `/usr/include/ois`;
   - `include/libpico` is a copy of the SVOX pico headers with the
     identifier `this` renamed, as C++ rejects it;
   - `lib/webots/libpico.so` points at `libttspico`, and
     `resources/pico/lang` at the pico language files;
   - `lib/webots/qt/{plugins,translations}` point at the system Qt.
     `bin/qt.conf` sets the Qt prefix to `lib/webots/qt`, so without these
     links the xcb platform plugin is not found.
2. `0002-dependencies-use-distribution-packages-on-non-x86_64.patch`
   changes `dependencies/Makefile.linux`. On any architecture other than
   x86_64, or with `WEBOTS_SYSTEM_DEPENDENCIES=1`, it runs that script
   instead of downloading the prebuilt archives.

No C or C++ source changes are needed: the core, ODE, wren, the controller
libraries, `resources/` (robot windows, `qt_utils`) and `projects/default`
all build against Qt 6.4 and OIS 1.3 unchanged.

The patches are Webots changes (Apache-2.0) and could go to a neuralmimicry
fork of `cyberbotics/webots` on a feature branch.

Results: see the aarch64 section of `docs/distributed-physics.md`.

## Pace trials on the qc pool

`pace/` repeats the Step 3 pace trials (`s1ad`, `s3ad`, `s4ad`, `x4ad`) in
the runtime image, with `--network host`. Set up `~/dphys-qc` on each node
first. It holds `S_ad`, the sm01 trial copy with fleet assumption (a), and
the `pace/` scripts. The container mounts `~/dphys-qc` at `/d`, and
`~/dphys-qc/cache` at `/root/.cache`.

```sh
srun -w qc05 --nice=100 -c 12 --mem=14G nice -n 10 podman run --rm --network host --memory=14g --cpus=12 \
  -v ~/dphys-qc:/d -v ~/dphys-qc/cache:/root/.cache localhost/webots-aarch64:r2025a /d/pace_qc.sh q1ad q3ad q4ad
# qx4ad: start it on qc05 (same command, run qx4ad), then w3 on qc00 once runs/qx4ad/READY exists:
srun -w qc00 --nice=100 -c 2 --mem=4G nice -n 10 ~/dphys-qc/remote_w3_qc00.sh 192.168.1.65 175
python3 pace_stats.py 3 runs/q*/events.jsonl
```

`remote_w3_qc00.sh` does not start while an `mn-*` job is running on its
node, and it stops the worker if one starts.
