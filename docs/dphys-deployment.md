# Distributed physics on R2027a: phase 2 deployment design

Status: design only, December 2026. Nothing here is deployed.
`nm-webots-shared-world` on sm00 is unchanged. Phase 1 is the
`feat/webots-r2027a-dphys` branch. It holds:
- the R2027a worlds;
- the balancer;
- restart safety;
- the worker images.

This document covers phase 2: running the distributed world for the shared
fleet on sm00, qc03 and qc04. The design, the prototype and the measurements
are in [distributed-physics.md](distributed-physics.md).

## Goal and constraints

The goal is the neuralmimicry Webots fork (R2027a with engine acoustics)
running the shared world's physics, balanced across arm64 and amd64 hosts.
What users see does not change:
- one coherent world and one merged view in the existing web viewer;
- traversal between habitats;
- NAO-NAO contact solved in one ODE island;
- the existing controllers and API path;
- the AARNN link of the shared NAO.

| Host | Arch | Role | Notes |
|---|---|---|---|
| sm00 | amd64, 32 cores, 90 GB | world host: coordinator, merger, worker `w0` (scenery, ecology supervisor), one or two more workers | production Webots host today |
| qc04 | arm64, 46 cores, 32 GB, 64k pages | workers | AARNN warm copies use about 19 GB: two workers |
| qc03 | arm64, 46 cores, 64 GB, 64k pages | workers | needs a container runtime first (no podman today): three workers |
| sm01 | amd64 | none | Gail's host; disabled in the balancer by default (`DEFAULT_HOSTS`) |

Rules this design keeps:
- Every worker runs the same fork build (`r2027a-acoustics-1`), because
  R2027a changed the controller wire format.
- Nothing is installed on the hosts. Webots runs in rootless podman
  containers from `localhost/webots-nm-runtime:r2027a-acoustics-1-{amd64,arm64}`.
- No unattended restarts of production services. Restarts are quiet, gated
  on failover, and done one host at a time. NMC drains a host, maintains
  it, lets it rejoin and rebalances, through per-service hooks.

## Topology

```
browser -> k8s ingress -> sm00:1234 (nm-webots-stream-firewall)
                               |
                         nm-dphys-merger (W3D, one scene)
                          /        |        \
            ws://sm00:4310x  ws://qc04:4310x  ws://qc03:4310x   (worker W3D streams, LAN only)
                 |                 |                |
            worker w0..w2     worker w3,w4     worker w5..w7    (Webots + nm_dphys_worker agent)
                  \________________|________________/
                         tcp sm00:47391  (coordinator: ownership, gates, handoffs, checkpoints)
                         http 127.0.0.1:47393 on sm00 (/status, /metrics, /healthz, drains)

robot controllers in every worker -> AARNN API (fleet.json, token file), as today
```

The coordinator is the only writer of ownership. Each body (robot or prop)
lives in exactly one worker, and the other workers show a ghost. The merger
composes the workers' W3D streams and drops ghosts and parked replicas.

## Balancing (what the coordinator does)

The full description is in `scripts/dphys/balancer.py` (module docstring)
and in distributed-physics.md, section
[R2027a, balancing and restart safety](distributed-physics.md#r2027a-balancing-and-restart-safety-12-december).
In short:
- **Inputs.** Workers register their architecture, CPUs (from cgroup
  limits), memory, Webots release, whether they remove nodes safely, and a
  calibrated step rate (one waving NAO, cached per host for a week). The
  balancer learns a speed correction per worker from the step times the
  worker reports.
- **Rule.** An island is an interaction group or a single body. Islands are
  placed to minimise the largest per-worker step time. arm64 and amd64
  workers are used together.
- **Stability.**
  - Moves are sticky: an island moves only if the move lowers the maximum
    by more than 15 % and by at least 0.5 ms, at most one move per 2 s
    round, and never within 30 s of the island's last move.
  - Region cells keep sticky owners and seed placement, but crossing a cell
    edge hands nothing over.
- **Host caps.** Hosts can be disabled (`"enabled": false`) or capped to a
  share of the world's physics cost (`"max_share"`). sm01 is disabled
  unless the config enables it.
- **Single-island bound.** If the bottleneck worker holds a single island,
  the status names it (`bound_by`), because more workers cannot help.

## Units per host

All units run as a dedicated service user (`nm-dphys`, lingering enabled)
with rootless podman. Linger is required. Without it, the user's runtime
directory (`/run/user/UID`) and systemd user manager exist only while a
login session is open. Rootless podman then fails, or the container is
killed when the last session closes. Phase 1 saw both under Slurm on qc04. Each unit is a Quadlet `.container` file under
`~nm-dphys/.config/containers/systemd/`, or a plain systemd unit running
`podman run --rm --replace`. Each container mounts the following read-only:
- the repo checkout, pinned to the deployed commit;
- `fleet.json`;
- the AARNN access token file.

The token is mounted, never copied into an image or an environment
variable. Every Webots container also needs two more things:
- `--init` (Quadlet `RunInit=true`). `xvfb-run` must not be PID 1, because
  it waits for Xvfb's ready signal, which PID 1 can miss; it then hangs
  for ever. This was seen in phase 1.
- `--uts=host --pid=host`, so the agent reports the host's name and the
  Webots PID as the host sees it.
  - The coordinator's host policies (sm01 off, `max_share`) and the
    calibration cache use the name. `NM_DPHYS_HOST` overrides it when
    `--uts=host` is not wanted.
  - Fencing kills by PID, locally or over ssh, as the service user. In a
    private PID namespace that kill misses, and fencing falls back to the
    worker's lease: still safe, but slower (4 s, or 31 s while busy).
  - With `--pid=host`, `xvfb-run` is not PID 1 either.
- A persistent Webots asset cache at
  `/root/.cache/Cyberbotics/Webots/assets`, shared by the host's workers.
  R2027a downloads the official PROTOs a world names, such as `Nao` and
  `RectangleArena`, from `raw.githubusercontent.com` at the R2027a tag on
  first use. The fork build does not map them to its own `projects/`
  tree. Either seed the cache once per host, or let the first start reach
  GitHub. State lives in `/var/lib/nm-dphys` (sm00) and `~nm-dphys/state`
(qc nodes).

### sm00

| Unit | Container | Notes |
|---|---|---|
| `nm-dphys-coordinator.service` | runtime image, `python3 scripts/dphys/coordinator.py --config /etc/nm-dphys/coordinator.json --state-file /var/lib/nm-dphys/coordinator-state.json --status-listen 127.0.0.1:47393 --events /var/lib/nm-dphys/events.jsonl` | `--network=host`; `Restart=on-failure`; `TimeoutStopSec=20` (SIGTERM saves the state file) |
| `nm-dphys-merger.service` | runtime image, `python3 scripts/dphys/w3d_merger.py --listen 0.0.0.0:1234 --coordinator 127.0.0.1:47391 ws://sm00:43101 ...` | takes port 1234 behind the existing stream firewall at cut-over |
| `nm-dphys-controllers@amd64.service` | `-devel` image, oneshot | copies `webots_world/` to `/var/lib/nm-dphys/project-amd64/` and builds the C++ controllers there against the image's libController |
| `nm-dphys-worker@w0.service` ... | runtime image, `scripts/dphys/launch_worker.sh wN PORT WORLD fast` | `Requires=nm-dphys-controllers@amd64.service`; `--cpus=2 --memory=4g`; the same environment as `nm-webots-shared-world.service` (camera periods, fleet config, capabilities, play area) plus `NM_DPHYS_COORD=sm00:47391`, `NM_DPHYS_STATE_DIR`, `NM_DPHYS_WORLD_HOST_WORKER=w0` |

### qc04 and qc03

- `nm-dphys-controllers@arm64.service` and `nm-dphys-worker@wN.service`,
  as on sm00, with the arm64 image.
- `CPUWeight=50` and `Nice=5`, so the AARNN warm copies and Slurm jobs win
  any contention.
- `--memory=3g` per worker.
- The qc nodes are also Slurm nodes, and the `mn-*` experiments are timing
  sensitive. Before an `mn-*` job lands on a qc node, NMC drains that
  node's workers (see quiet restarts below); it undrains them afterwards.

## Images

- **Build.** `scripts/dphys/images/build_runtime.sh TARBALL` builds
  natively, at low priority.
  - It checks `TARBALL.sha256` and tags
    `localhost/webots-nm-runtime:r2027a-acoustics-1-<arch>` (`-devel` for
    the toolchain target).
  - Then it runs a smoke test: every Webots and controller library
    resolves, and Webots reports its version.
  - On qc nodes, use `images/slurm_build.sh` under Slurm (`--nice=10000`,
    4 CPUs, 6 GB). It yields to `mn-*` and `gail-*` jobs. Rootless podman
    in a Slurm job needs the submitting user's runtime directory: give the
    user linger, or keep a login session open for the job's length. The
    script exits with a message if the directory is missing.
- **arm64.** Built on qc04 in phase 1: image `5963c45b5ae9`, 1.86 GB. It was
  also saved to `~/dphys-images/webots-nm-runtime-r2027a-acoustics-1-arm64.tar`
  on qc04, so qc03 can `podman load` it.
- **amd64.** This needs the fork's x86_64 tarball from CI run 48973758364,
  or the laptop recipe in that run's notes. Build it on sm00 at
  `nice 10` with `--memory` capped.
- **Multi-arch name.** The units reference the per-arch tags. Once a
  registry is chosen, one manifest list names both:
  `podman manifest create localhost/webots-nm-runtime:r2027a-acoustics-1`,
  then `podman manifest add` each arch image. Phase 1 pushes nothing.
- **Rollback image.** `scripts/dphys/aarch64/Containerfile.runtime` (R2025a
  aarch64) stays for rollback.

## Configuration

`/etc/nm-dphys/coordinator.json` is rendered from the site vars. It has the
same shape as `make_trial_config.py` output, plus:

```json
{
  "cells": [...], "cell_worker": {...}, "initial_owner": {...},
  "hosts": {"sm01": {"enabled": false}, "sm00": {"max_share": 0.5}},
  "balancer": {"hysteresis": 0.15, "cooldown_s": 30, "max_moves": 1},
  "kind_costs_ms": {"nao": 4.4, "fly": 20.0, "worm": 4.0, "fish": 1.5, "prop": 0.05},
  "pins": {"AARNN_NETWORK_SHARED_SNN": "w0"}
}
```

- `kind_costs_ms` must be measured again on R2027a. Run one body per
  worker (`NM_DPHYS_OWN`) on sm00 and on qc04.
- The pin keeps the shared NAO on sm00 for the first weeks: no handoffs of
  the shared-brain body, and no change to its AARNN link latency. Remove
  the pin once handoffs of real controllers have soaked.
- `NM_DPHYS_GHOST_REMOVAL`:
  - set it to `auto` (removal on R2027a) only after the ghost repro has
    passed on the deployed fork build on both architectures. arm64 passed
    in phase 1 (two SAFE runs on qc04, 1,300 cycles); amd64 waits for its
    tarball;
  - until then, set it to `park` on amd64 workers;
  - the coordinator's replica TTL follows the workers' registrations
    automatically.

## Health checks

| Check | Healthy | Action |
|---|---|---|
| `GET /healthz` (coordinator) | 200: the control loop ticked within 5 s | systemd watchdog script restarts the coordinator; this costs a world restart (below) |
| `GET /status` | every configured worker `alive` and `reported`; `placement.unhosted` empty; `world_pace` at least 0.9 | alert (Tracey); drain a slow host |
| `/metrics` | `dphys_world_pace`, `dphys_worker_*`, `dphys_max_load`, `dphys_arch_share`, `dphys_moves_total` | Tracey scrapes it through an sm00-local exporter (the endpoint binds to loopback) |
| merger | TCP 1234 open; merged entity count equals the bound robots plus props | restart the merger (no physics impact) |
| AARNN path | `[nm_api_robot] sensory frame admitted` for every robot; `GAIL_AUDIT_AARNN_MIRROR_RESPONSE ... accepted=true` | as for every Webots deploy (`verify_shared_world_io.yml`) |

A worker that loses the coordinator kills its own Webots (lease fencing),
and its unit restarts it (`Restart=always`, `RestartSec=10`). The
coordinator accepts a restarted worker's fresh hello once the old instance
is fenced. The new instance starts empty, and the balancer moves islands
back to it.

## Quiet restarts

- **Worker host (qc03, qc04, a worker on sm00):**
  1. For each worker on the host, run
     `curl -X POST 'http://127.0.0.1:47393/drain?worker=wN'` on sm00. NMC's
     hook runs this over ssh; drains are accepted from loopback only.
  2. The balancer moves the drained workers' islands off, one handoff at a
     time, by state swap.
  3. Wait until `/status` shows `owns: []` for those workers.
  4. Stop the units, do the maintenance, start them, then
     `POST /undrain`.
  5. The islands return as improvement moves, under the hysteresis and the
     cooldown.

  The world keeps running throughout.
- **Coordinator:**
  - A restart costs a world restart. With fencing on, every worker stops
    when its coordinator link drops; that is deliberate, so no body runs
    twice.
  - SIGTERM saves the state file: the owner map, a checkpoint of every body
    (at most 1 s old), sticky regions and speed corrections. The units
    restart the workers, and fresh workers import their bodies from those
    checkpoints.
  - Expect about a minute: Webots start, world load and imports. Measure it
    in phase 2. Do this only in a quiet window.
  - The coordinator already supports workers that keep running across its
    restart (`own_applied` in the hello, `resume_claim`). A later "lease
    hold" message would let a planned coordinator restart skip the world
    restart.
- **sm00:** a restart of the whole world (world host, coordinator, merger)
  is a quiet-window operation, as today.

## Cut-over from `nm-webots-shared-world`

Prerequisites:
- the single-process world already runs on R2027a on sm00 (#10 and #11
  rolled out), so both rollback targets exist;
- both images are built;
- the ghost repro has passed on both architectures, or the workers run
  with `park`;
- `make_worker_world.py` worlds pass the CI world-load check;
- qc03 has podman.

1. **Flag off.** Deploy the units with
   `simulation_environment_webots_distributed_physics: false`: the files
   are in place and nothing is started. Verify that the production world is
   unchanged.
2. **Parallel run.** Run the distributed world for a day:
   - on test ports: coordinator 47491, merger 47492, workers 4320x;
   - with the fleet's own bindings, but never `AARNN_NETWORK_SHARED_SNN`,
     whose AARNN link stays on the production world;
   - watch `/status`, handoffs, pace and the controllers' sensory frames.
3. **Quiet window:**
   1. save the production world (`NM_WEBOTS_RUNTIME_WORLD_FILE`);
   2. generate the worker worlds from that save;
   3. stop `nm-webots-shared-world`;
   4. start the coordinator with an empty state file, then the workers,
      then the merger on 1234.
4. **Checks within 10 minutes**, or roll back:
   - every robot admitted;
   - the Gail mirror audit accepted;
   - the merged view complete in a browser;
   - `/status` healthy;
   - a NAO handoff between two architectures seen in the events.

## Rollback

- **To the single-process R2027a world** (one flag, one restart):
  1. set the flag false and deploy;
  2. the role stops the dphys units and starts `nm-webots-shared-world`
     from the last single-process save.

  Phase 2 adds `merge_checkpoints.py`, which writes the coordinator's
  per-body checkpoints into one world file, so robot poses survive the
  rollback.
- **To R2025a:** the #11 install keeps the R2025a tree next to the fork.
  1. Flip `/opt/webots-nm/current` back to R2025a.
  2. Check out the last R2025a world tag.
  3. Rebuild the controllers.
  4. Restart.

  The R2027a worlds do not load on R2025a: `Pose` nodes and light
  intensities changed.

## AARNN NAO link and Gail

- **Controllers.** They run unchanged inside the workers. They use the same
  `nm_api_robot_controller`, `fleet.json`, API base and token file. A
  handoff stops the controller on the old owner and starts it on the new
  one. The prototype showed it resumes the same AARNN binding
  (distributed-physics.md, "Real controllers through handoffs").
- **The shared NAO** is pinned to `w0` on sm00 at first, so its link
  behaves as today. When it is unpinned, a handoff pauses its controller
  for one or two agent steps (100-200 ms). Gail's mirror hold must tolerate
  that; check `GAIL_AUDIT_AARNN_MIRROR_RESPONSE ... accepted=true` across a
  handoff before unpinning.
- **Gail** talks to the AARNN shared brain, not to Webots, so dphys does not
  touch that path. Nothing runs on sm01: the balancer disables the host by
  default, and no unit is installed there.

## swarmhpc role (to write in phase 2; no change in phase 1)

`webots_distributed_physics`:
- **Inventory.** `dphys_world_host` (sm00) and `dphys_workers` (sm00, qc03,
  qc04). Host vars hold each host's workers (`id`, W3D port, step) and its
  `max_share`.
- **Tasks:**
  - podman on qc03;
  - the service user with linger;
  - a pinned repo checkout;
  - image load (`podman load` of the saved tar from the artifact store, or
    a GHCR pull once images are pushed);
  - the controller build oneshot per arch;
  - the rendered `coordinator.json`;
  - Quadlet units;
  - firewall: 47391 and the worker W3D ports reachable from sm00 only, and
    47393 on loopback;
  - a timer that copies `coordinator-state.json` into the owner-backup
    path.
- **Flag.** `simulation_environment_webots_distributed_physics: false` by
  default. When true, the role stops `nm-webots-shared-world` and enables
  the dphys units, in the quiet window only.
- **Handlers.** They never restart a running world. Changed units are
  staged, and a restart needs `-e dphys_restart=true`, one host at a time,
  with the drain hooks above.

## What phase 2 needs

- **amd64.** The x86_64 fork tarball and its image, then the ghost repro
  and a calibration on sm00.
- **arm64.** The image loaded on qc03, which needs podman. The ghost repro
  (SAFE) and a calibration (1.63) are done on qc04.
- **Costs.** Per-body costs on R2027a on both architectures, to replace the
  R2025a reference costs in `balancer.py`.
- **Windows.**
  - a quiet window for the cut-over, about 1 h with the checks;
  - a day for the parallel run;
  - qc04 and qc03 time outside `mn-*` runs.
- **Code:**
  - `merge_checkpoints.py` (rollback with poses);
  - the lease-hold message (coordinator restart without a world restart);
  - the swarmhpc role above.
