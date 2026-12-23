# Distributed physics on R2027a: phase 2 deployment design

Status: December 2026. Nothing here is deployed, and
`nm-webots-shared-world` on sm00 is unchanged.
- **Phase 1** is the `feat/webots-r2027a-dphys` branch (#12). It holds the
  R2027a worlds, the balancer, restart safety and the worker images.
- **Phase 2** is `feat/webots-r2027a-dphys-phase2` (#13). It holds the
  coordinator's lease hold, `merge_checkpoints.py` and the soak tools.
  The swarmhpc role is neuralmimicry/swarmhpc#398.
- The current fork release is neuralmimicry/webots `nm-r2027a-acoustics-5`
  (merge commit 12326d84, release run 49674847446). It is `nm-r2027a-acoustics-4`
  plus lower per-step cost: pose and WREN transform matrices are no longer
  re-flagged when already flagged (an O(N²) walk after each physics step in
  nested bodies), and a minimized headless GUI is not painted (#9, #12, #13).
  In fast and real-time modes Webots waits for controller requests instead of
  polling, so a worker no longer keeps a core busy while its controller waits
  at the gate (#10). The Supervisor can pause and resume the physics of a node
  (#11). Results are bit-identical when nothing is paused.
  `nm-r2027a-acoustics-4` (merge commit 8f3f2cd7, release run 49482511083) is
  `nm-r2027a-acoustics-3`
  plus an ODE fix: the LCP solver's factorization update no longer loses its
  digits for light bodies with small inertias, so the male connectome fly no
  longer turns NaN when it lies passive (neuralmimicry/webots#8).
  `nm-r2027a-acoustics-3` (merge commit 61f6ef32, release run 49412860042) is
  `nm-r2027a-acoustics-2` plus two fixes. The Hinge2Joint second-axis stops
  are now placed again when the joint axes are re-applied. A handoff
  teleports the body, and before this fix the fly's stops stayed at their
  pre-move place. Joint positions no longer jump by 2π above about
  5.6 rad per step. The images pin the acoustics-5 tarballs. The first soak ran on
  `nm-r2027a-acoustics-1`, the second on `nm-r2027a-acoustics-2`.
- The soak below has not started. Current status: last section.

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
| sm01 | amd64 | none in production; two workers in the soak | Gail's host; disabled in the balancer by default (`DEFAULT_HOSTS`) |

Rules this design keeps:
- Every worker runs the same fork build (`r2027a-acoustics-5`), because
  R2027a changed the controller wire format.
- Nothing is installed on the hosts. Webots runs in rootless podman
  containers from `localhost/webots-nm-runtime:r2027a-acoustics-5-{amd64,arm64}`.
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
  - It learns "slower" only from steps longer than the physics step. Workers
    run Webots in realtime mode, so a lightly loaded worker reports about
    real time whatever it holds. In the 14 December soak that read as slow
    and drove both sm01 workers' corrections to the 0.5 floor, so they held
    nothing. Steps at or under `basic_ms × realtime_floor` (1.02) can now
    raise the correction but never lower it. This applies to real-time
    workers only: in fast mode a step has no real-time sleep in it, so a
    short step is its own cost and is measured like any other.
  - A worker that holds nothing measures nothing. Its correction relaxes
    toward 1 with a half-life of `idle_relax_s` (1800 s), so an old penalty
    cannot keep a host empty for good.
  - Parked replicas count. A replica parked in a worker's garage still runs
    physics: in the 14 December soak an sm01 worker that owned nothing
    stepped at 99-175 ms per 32 ms agent step while it held one or two
    parked fly replicas (about one live fly each), and at 30-33 ms once
    ghost removal dropped them (h 12). The coordinator now adds the
    replicas' cost (`--replica-cost`, default 1 times the body's cost) to
    the worker's load and to what its measured step time is compared with
    (`replica_ms` in `/status`), so they no longer read as a slow host.
    A replica pre-built for a move planned onto the worker is left out
    (it becomes the live body). In park mode (no ghost removal) every
    handoff leaves its source a parked copy for good, so the source gains
    nothing from the move, and a worker full of parked copies can become
    a bottleneck no move fixes; ghost removal (replica TTL 120 s) is the
    remedy, which is why amd64 should start with it.
  - A fresh Webots (a hello with a new PID that does not resume) starts
    with no correction (`correction_reset`); the old one described the old
    process and its replicas, and the state file kept it across restarts.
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
  unless the config enables it. An island joins a host only within its
  share (plus `share_tolerance`, 0.02), but the host sheds islands only past
  `shed_band` (0.02) more, and then back down to its share; a move between
  the host's own workers leaves its share as it is and may go ahead. A
  host can also get its own silence limit
  (`"dead_s"`, above 0.5 s; default `--dead-s`, 3 s): its workers' leases
  and the reaper use it, and the busy limit is at least as long. For
  sm01, where two two-way silences of the 14 December soak coincided with
  Gail job starts, a longer one (for example 8 s) keeps a stall from
  becoming a fence, at the price of a slower recovery when the worker
  really is gone.
- **Silence means frozen, not waiting.** Any message from a worker counts
  as a sign of life. A worker held at its clock gate by a stalled one has
  nothing to report, so it sends `gate_wait` whenever it has sent nothing
  for 0.25 s (or a quarter of its lease's `dead_s`, if shorter). Before,
  only its replies to the coordinator's checkpoint requests (every
  `--checkpoint-s`, 1 s by default) kept a waiter from looking silent, so a
  checkpoint period near or above `dead_s` let one stalled worker take the
  waiters with it. The heartbeat comes only from the agent's gate loop, on
  its main thread between two Webots steps, never from a thread: a worker
  frozen inside Webots (a step, or a call such as a checkpoint's export)
  still goes silent and is declared dead `dead_s` after its last message,
  as before. `worker_dead` names what the worker sent last (`last_msg`:
  `state` means it went on into a step, `gate_wait` that it was waiting at
  its gate), how long it was silent and the limit; `/status` counts each
  worker's heartbeats (`gate_waits`).
- **Bound island.** When the bottleneck worker's heaviest island outweighs
  the rest of what it carries, the status names it (`bound_by`): more
  workers alone cannot help. When that worker cannot keep real time
  (predicted load above `bound_min_load`, 1.0), the improvement step moves
  the island only onto a worker that holds next to nothing (less than the
  hysteresis of its cost, such as props); orphan placement and host caps
  still apply. If the island is alone in that sense, only onto one whose
  calibrated speed (not the learnt correction) beats its own by the
  hysteresis, which keeps it off its own host; if it shares its worker with
  more (a fly beside the fish), onto any, without a cooldown, and it is
  alone after. If the faster host is full (`max_share`) or busy, islands
  lighter by more than `evict_margin_ms` (0.5) leave it first until the
  worker holds next to nothing and the share fits (`make_room` moves, one
  `balance_room` event), and the island follows in a later round. Each
  island goes to a faster host, or has room made there, at most once per
  `bound_cooldown_s` (600 s), counted per body. Both moves are judged by
  the island's own learnt speed scaled by the calibrated speeds (or the
  destination's learnt speed, if higher): an idle worker's correction
  relaxes towards 1. A destination correction below 1 (it measured slow)
  scales the carried-over speed down too. After the restart onto #31
  (16 December 20:00) the male fly stayed on qc03 beside an empty sm01
  worker reading 1.03 while the other sm01 worker ran a fly at 1.15.
  In the 16 December soak a drain left a bio fly on qc03 (33.5 ms per 32 ms
  step, pace 0.91) for hours while sm01 had room for it; with props beside
  it, the fly hopped between qc03 workers in a model of the soak.
- **Two bottlenecks.** Behind real time, a move off the most loaded worker
  also passes if it lowers the highest load among the workers it touches by
  the hysteresis, though another worker keeps the maximum: for islands
  lighter than the heaviest on the worker, for the bound island's own move,
  and for the room made for it. After the coordinator restart on
  16 December one fly held a qc03 worker alone and the other shared one with
  the fish: each move was capped by the other fly, and nothing moved (pace
  0.82). Each such move lowers the sorted list of loads, so it cannot cycle
  on fixed loads. Both flies on sm01 are 13.0 of 25.2 ms, 0.516 against the
  0.52 the cap admits; three props merging with a fly there reach 0.522,
  inside the shed band, so the cap no longer sheds a fly to qc03 for them.
- **Aborted handoffs.** One handoff runs at a time, so a stuck one would
  block every later move. A `migrate_abort` event (with `why` and `phase`)
  ends a handoff that cannot finish:
  - The source answers the release with an error, or does not export the
    body within `--migrate-timeout-s` (60 s), or dies first. The body stays
    with the source. A source that answers "not owned" and does not report
    the body loses it: the body goes to a live worker that reports it,
    else it is unhosted and imported from its checkpoint (`body_lost`).
  - A release answered after its abort puts the body back on the source
    (`late_export`). An error that answers an earlier release once the body
    has left the source changes nothing (`export_error` with `stale`).
  - Once the source has exported the body, only the destination matters.
    If it dies, the body is counted as its, and it is recovered from the
    exported checkpoint once the destination is fenced.
- **Owner map follows the reports: the first live copy wins.** A live
  worker that reports a body (or answers an import nobody asked for now)
  keeps it if the owner map gives it to nobody (`-`), to a dead or
  resuming worker, or to another worker's import that has not landed
  (`body_found`); that import is cancelled. A copy that lands while
  another live worker holds the body is removed again (`duplicate_adopt`,
  then a `drop` release). A copy being dropped is no holder: it is not
  reported as a duplicate, and no path gives it the body. If the drop
  removed the last copy (the holder died meanwhile), the dropped copy is
  imported back (`drop_restore`); otherwise `drop_done`. Unhosted bodies
  are imported only if no live worker reports them. A worker asked to
  import a body it already holds answers at once (`adopted`, mode
  `already`); a handoff completed that way is not counted as a handoff.
  - A swap whose destination has no replica falls back to the last
    checkpoint. With no checkpoint either, the body returns to the source's
    parked replica.
  - A body a live worker reports while the owner map gives it to another
    live worker is logged (`duplicate_body`, once and then every 5 s, with
    `since_s`) and resolved after `--dup-grace-s` (2 s): if the owner
    reports it too, this copy is dropped (`duplicate_adopt` with `why`
    `duplicate_body`, then a `drop` release); if not, this copy becomes
    the owner's (`body_found` with `why` `duplicate_body`). An owner that
    has not reported yet is waited for. Before, it was only logged: in the
    14 December soak a fly ran twice for 44 min and for the last 1 h 45 min.
  - A fresh Webots that has not reported yet, or still has a body to
    restore from its checkpoint, is never the source of a handoff of it:
    it holds its world file's stale copy, and releasing that while the
    restore imports the real one made those two duplicates. A restore of a
    body already on its way elsewhere is skipped, and a handoff that lands
    while an import of the same body is pending elsewhere cancels that
    import (`adopt_cancelled`); if it lands anyway, it is dropped.

## Units per host

All units run as a dedicated service user (`nm-dphys`, lingering enabled)
with rootless podman. The swarmhpc role `webots_distributed_physics`
installs them (below). Linger is required. Without it, the user's runtime
directory (`/run/user/UID`) and systemd user manager exist only while a
login session is open. Rootless podman then fails, or the container is
killed when the last session closes. Phase 1 saw both under Slurm on qc04.

Each unit is a Quadlet `.container` file under
`~nm-dphys/.config/containers/systemd/`. Each container mounts the
following:
- the project directory: the deployed commit's `scripts/dphys` and
  `webots_world`, with the generated worker world and the controllers built
  for that commit and Webots tarball;
- the state directory (coordinator state file, events, per-worker files,
  the host's calibration cache);
- with the AARNN link only (production), `fleet.json` and the AARNN access
  token file, read-only. The token is mounted, never copied into an image
  or an environment variable.

A Webots container also needs:
- **xvfb-run not as PID 1.** As PID 1 it waits for Xvfb's ready signal,
  which PID 1 can miss, and then hangs for ever (seen in phase 1). Either
  `--pid=host`, or `--init` (Quadlet `RunInit=true`). Podman refuses the
  two together ("cannot add init binary as PID 1 (PID namespace isn't
  private)"), so the workers use `--pid=host`.
- **`--uts=host --pid=host`**, so the agent reports the host's name and the
  Webots PID as the host sees it.
  - The coordinator's host policies (sm01 off, `max_share`) and the
    calibration cache use the name. `NM_DPHYS_HOST` overrides it when
    `--uts=host` is not wanted.
  - The coordinator also runs with `--pid=host`, so it can kill a worker on
    its own host by PID. It kills only a process whose
    `/proc/PID/cmdline` names Webots and whose owner is the coordinator's
    own user, and the process group only if it is that process's group.
    Otherwise it logs `fence_refused` and waits out the worker's lease.
  - A worker on another host is fenced by ssh (`ssh ... -- HOST`), which
    needs an ssh client and keys between the service users. The role sets
    up neither, so remote workers are fenced by their lease: still safe,
    but slower (4 s, or 31 s while busy).
  - The worker port accepts at most `--max-links` (64) connections at once.
    A new connection must send its hello, or `observe`, within
    `--hello-timeout-s` (10 s) in a line under 64 KiB. A malformed line
    closes only its own link. The port has no authentication, so a
    firewall must limit it to the worker hosts.
- **A persistent Webots asset cache** at
  `/root/.cache/Cyberbotics/Webots/assets`, shared by the host's workers.
  R2027a downloads the official PROTOs a world names, such as `Nao` and
  `RectangleArena`, from `raw.githubusercontent.com` at the R2027a tag on
  first use. The fork build does not map them to its own `projects/`
  tree. Either seed the cache once per host, or let the first start reach
  GitHub.

Everything lives in `/var/lib/nm-dphys`, the service user's home.

### World host (sm00 in production, qc03 in the soak)

| Unit | Image and command | Notes |
|---|---|---|
| `nm-dphys-coordinator.service` | `-tools` image: `coordinator.py --config .../etc/coordinator.json --listen 0.0.0.0:PORT --status-listen 127.0.0.1:STATUS --state-file .../state/coordinator-state.json --events .../state/events.jsonl --exit-hold-s 30 --exit-drain-s 15` | `--network=host --uts=host --pid=host`; `Restart=on-failure`; `--stop-timeout=25` (through `PodmanArgs`: Podman 4.9's Quadlet, on qc03 and qc04, has no `StopTimeout` key and skips a unit with an unknown key), `TimeoutStopSec=30` (SIGTERM drains handoffs, holds the workers and saves the state file) |
| `nm-dphys-merger.service` | `-tools` image: `w3d_merger.py --listen 0.0.0.0:PORT --coordinator 127.0.0.1:PORT ws://IP:43101 ...` (every worker, in id order) | `--init`; restarting it has no physics impact. With `--coordinator` it opens a worker's W3D stream only once the coordinator names the worker ready (alive and reporting): a W3D client that connects while Webots is still loading the world crashes `webots-bin` (seen at the soak start, 13 Dec). It takes port 1234 only at the cut-over, which the role does not do |
| `nm-dphys-worker-w0.service` ... | runtime image: `launch_worker.sh wN PORT WORLD realtime` | real-time mode, like the single-process world (the soak checks R2027a's real-time timer); `--cpus=2 --memory=4g`; `NM_DPHYS_COORD`, `NM_DPHYS_STATE_DIR`, `NM_DPHYS_WORLD_HOST_WORKER=w0`, `NM_DPHYS_GHOST_REMOVAL` per architecture; with the AARNN link, the environment of `nm-webots-shared-world.service` (camera periods, fleet config, capabilities, play area) |

Ports: the parallel run and the soak use coordinator 47491, status 47493
(loopback) and merger 47492; production would use 47391 and 47393, and the
merger 1234 after the cut-over. The role refuses the production ports.

The coordinator configuration is rendered on the world host from the worker
world by `make_trial_config.py`, with a cell layout file (`--layout`), the
host policies, balancer settings, pins and costs (`--extra`) and the bodies
the world leaves out (`--exclude`).

### Worker hosts (qc04, qc03; sm01 in the soak)

- Worker units as above, with the arm64 or amd64 `worker` image (the
  runtime plus this commit's compiled controllers), and `--memory=3g` per
  worker on the qc nodes.
- The controllers are compiled in CI, in the `worker` image build, against
  that image's libController: `nm_ecology_supervisor` and
  `nm_api_robot_controller`. The role copies them from the image into the
  project directory (an Ansible step, not a unit) after checking that the
  image's controller source trees match the deployed commit's. No host
  compiles anything.
- **Priority: a cgroup weight, not Slurm.**
  - The service user's systemd instance runs in `nm-dphys.slice`, with
    `CPUWeight=10` and `IOWeight=10` against 100 for `system.slice`. On
    the qc nodes, Slurm job steps run in `system.slice`
    (`proctrack/linuxproc`, under `slurmstepd.scope`), so the weight must
    sit at the top level. Inside `user.slice` it would only compete with
    other users' processes, including the rootless containers that
    Slurm jobs start.
  - A dash nests a slice: `nm-dphys.slice` is the cgroup
    `/nm.slice/nm-dphys.slice`, and a weight only competes with its
    siblings. So the role gives the top-level parent `nm.slice` the same
    weights (a drop-in), as `actions_runner_host` does for
    `actions-runners.slice`.
  - The role writes the slice and the `user@UID.service` drop-in, and
    reloads systemd, before linger first starts the user manager. It then
    reads the cgroup the manager really runs in (`ControlGroup`; after a
    daemon-reload the `Slice` property already names the new slice while
    the process stays where it was). A manager outside the slice is
    restarted into it only when it runs no `nm-dphys-*` container (the
    first install); otherwise the run stops, unless
    `-e webots_dphys_allow_user_manager_restart=true` allows killing those
    containers without a drain.
  - Under full contention, jobs get about ten times the workers' CPU. The
    workers slow down, and the balancer's learnt speed correction moves
    islands to less loaded workers.
  - The per-container `--cpus` and `--memory` caps, and `MemoryMax` on the
    slice, bound the footprint in any case.
  - Why not run the workers as Slurm jobs, preempted or suspended by
    `mn-*` and `gail-*`: a suspended worker stalls the whole world (every
    worker waits at the clock window) until it is fenced. A weight
    degrades gracefully instead.
  - Why not `CPUWeight=idle`: a starved worker is eventually fenced too.
  - The timing-sensitive `mn-*` experiments still get a drain. Before a job
    lands on a qc node, NMC drains that node's workers (quiet restarts,
    below) and undrains them afterwards.
  - Slurm does not know about the workers' memory. Lower `RealMemory` or
    set `MemSpecLimit` on qc03 and qc04 by the slice's `MemoryMax` before
    production. The role does not change the Slurm configuration.

## Images

Images are built in CI only. No qc host builds images or controllers
outside CI.

- **CI.** `.github/workflows/dphys-images.yml` builds the images on
  GitHub-hosted runners, natively per architecture: `ubuntu-24.04` for
  amd64 and `ubuntu-24.04-arm` for arm64 (this repository is public, and the
  fork's release workflow uses the same runners). It runs on pushes to
  `main` that touch the images or the compiled controllers, and on demand
  (`workflow_dispatch`).
  - It downloads each architecture's tarball from the fork release and
    checks the sha256 pinned in the workflow before anything uses it.
  - It runs `build_runtime.sh` at the pushed commit for the `runtime`,
    `devel`, `tools` and `worker` targets. Each build ends with the smoke
    test.
  - On arm64 it checks that a 64 KiB-page kernel can load every ELF file
    in the devel, tools and worker images (`check_elf_alignment.py`; qc03
    and qc04 run 64k kernels, and the runner has 4 KiB pages).
  - It pushes them to the private package
    `ghcr.io/neuralmimicry/webots-nm-runtime` with the workflow's
    `GITHUB_TOKEN`. Tags never move. Each names the build, the target, the
    commit and the tarball sha256, for example
    `r2027a-acoustics-1-worker-src<commit12>-arm64-tb<tarball12>`. A tag
    that already exists is kept, never pushed again.
  - It joins the two architectures of each target into a multi-arch
    manifest,
    `r2027a-acoustics-1-<target>-src<commit12>-tb<amd64 tarball12>-<arm64 tarball12>`.
  - The job summary lists every digest, plus the pins for the swarmhpc role
    (`webots_dphys_images_by_arch`). The `dphys-images` artifact holds the
    same data as JSON.
- **Targets.**
  - `runtime`: Webots, Xvfb, Mesa and Python 3.
  - `devel`: adds the toolchain.
  - `tools`: adds the Python `websockets` library the merger needs
    (Ubuntu 24.04's `python3-websockets` 10.4 lacks the asyncio server
    API). The coordinator and the merger run from `tools`.
  - `worker`: the runtime plus the commit's compiled controllers. The
    workers run from `worker`. Its labels
    `ai.neuralmimicry.dphys.controller.<name>` hold the git tree hashes of
    the controller sources, and `ai.neuralmimicry.dphys.aarnn-include`
    holds the aarnn_rust commit of the headers.
  - Every image carries `org.opencontainers.image.revision` (the commit),
    `ai.neuralmimicry.webots.fork` (the fork release) and
    `ai.neuralmimicry.webots.tarball-sha256`.
- **Local build** (debugging only, never on a qc host):
  `scripts/dphys/images/build_runtime.sh TARBALL` builds natively. It
  checks `TARBALL.sha256`, tags
  `localhost/webots-nm-runtime:r2027a-acoustics-5-<arch>[-<target>]` and
  runs the smoke test. `worker` also needs `--controllers` and
  `--aarnn-include`. `images/slurm_build.sh` was the phase-1 path on qc04
  and is superseded by CI.
- **Phase 1 (arm64).** Built on qc04 (64k pages) from a CI-run artifact of
  the fork: image `5963c45b5ae9`, 1.86 GB, ghost repro SAFE. The release
  images from CI replace it.
- **Release tarballs, first soak.** neuralmimicry/webots `nm-r2027a-acoustics-1`
  (merge commit 2ee9256c, release run 48983263487). These are fresh builds,
  so they differ from the CI-run artifacts that phase 1 and the smoke test
  used.

  | Asset | sha256 |
  |---|---|
  | `webots-nm-R2027a-x86_64.tar.xz` (Ubuntu 24.04, the image base) | `270a0877e5ebc18ebb706b2255758b605eabf2124aeb102476a6e9a5fbc258d0` |
  | `webots-nm-R2027a-aarch64.tar.xz` | `4218aca5b1d457c52a76e607bb94913a94b263f1be945733ec5e75e01c0bbe13` |
  | `webots-nm-R2027a-x86_64-ubuntu26.04.tar.xz` (native install on sm00, swarmhpc#397) | `478f6c4a1e4215a225f1c4bdfe6af56cf87b076acb8799197008876f918b2f7b` |

- **Release tarballs, current.** neuralmimicry/webots `nm-r2027a-acoustics-5`
  (merge commit 12326d84, release run 49674847446).

  | Asset | sha256 |
  |---|---|
  | `webots-nm-R2027a-x86_64.tar.xz` (Ubuntu 24.04, the image base) | `9760a4f2d4c82d49c99150be0e8b5b16db720600502bd500d49d8cc135a5ec29` |
  | `webots-nm-R2027a-aarch64.tar.xz` | `8d1e70551ccf59fac8ad5e68334da7a4cb265282713c3b248e154d76e44e7f10` |
  | `webots-nm-R2027a-x86_64-ubuntu26.04.tar.xz` (native install on sm00) | `1b93e61a31a95d35858f55eac276104632d4333f85babfabefaaf697fddea2ba` |

- **Release tarballs, previous.** neuralmimicry/webots `nm-r2027a-acoustics-4`
  (merge commit 8f3f2cd7, release run 49482511083).

  | Asset | sha256 |
  |---|---|
  | `webots-nm-R2027a-x86_64.tar.xz` (Ubuntu 24.04, the image base) | `f6349ad6c89efc097d83726944cedfe79efb876665175ab9415fe50e3e738df1` |
  | `webots-nm-R2027a-aarch64.tar.xz` | `c0a10ff3fe236e093ce735053b68f28174bd35423f2262647ebf01792a157663` |
  | `webots-nm-R2027a-x86_64-ubuntu26.04.tar.xz` (native install on sm00) | `23fa309992fdc7b14e0ca23cd5d75b8df763e151cdb4f5827b2c0c1ce5706953` |

- **Release tarballs, acoustics-3.** neuralmimicry/webots `nm-r2027a-acoustics-3`
  (merge commit 61f6ef32, release run 49412860042).

  | Asset | sha256 |
  |---|---|
  | `webots-nm-R2027a-x86_64.tar.xz` (Ubuntu 24.04, the image base) | `be1b490699b5325de7cdea51a7ff8f27996c413e5e7b6759747a6b63ae5e6300` |
  | `webots-nm-R2027a-aarch64.tar.xz` | `5986a4d353569dd9b1a21ed7a152deaf0efeddf42cfd6de99f72adf3d298d7b1` |
  | `webots-nm-R2027a-x86_64-ubuntu26.04.tar.xz` (native install on sm00) | `30909d0ff4a786b73e386fa2a72b968663cc124d9638bd0c987c856d455c2443` |

- **Release tarballs, acoustics-2.** neuralmimicry/webots `nm-r2027a-acoustics-2`
  (merge commit 30579ec9, release run 49318715319).

  | Asset | sha256 |
  |---|---|
  | `webots-nm-R2027a-x86_64.tar.xz` (Ubuntu 24.04, the image base) | `e99f91480e23d7bf4d23d9a59aa344f9e24c3a1175d6379561d93180e21de573` |
  | `webots-nm-R2027a-aarch64.tar.xz` | `f62af0c1d9affc44be00352540417856280ca66fbda94b43360a15535786315b` |
  | `webots-nm-R2027a-x86_64-ubuntu26.04.tar.xz` (native install on sm00) | `6359d649b5cdd5d5850833df49a6907baa6112e6917fc734b4069d2039659254` |

  The images use the Ubuntu 24.04 x86_64 tarball whatever the host runs,
  because the image base is Ubuntu 24.04.
- **Deployment.** The role pulls each host's images by digest
  (`webots_dphys_images_by_arch`: `worker` on worker hosts, `tools` on the
  world host), as the service user, at low priority in a memory-capped
  scope. It never builds them.
  - The credential is `GITHUB_USER`/`GITHUB_TOKEN` from the controller's
    environment, as for the continuum tenant roles. The token needs
    `read:packages`. It is used only in `no_log` tasks. It goes to
    `podman login` on stdin, into an auth file in the service user's
    runtime directory (`/run/user/UID`, tmpfs, mode 0600), and the role
    logs out and deletes that file after the pulls. It also deletes the
    file first thing in every run's image step, and in a disabled run, in
    case a killed run left it behind. The units use `Pull=never`, so they
    never need it.
  - The role checks each pulled image's architecture, and that its
    `tarball-sha256` label matches the pinned tarball for that
    architecture (`webots_dphys_webots_tarballs`).
  - Moving to new images means a CI run, then copying the pins from its
    job summary into the role defaults.
  - This replaces the earlier per-host builds: building on the qc hosts
    outside CI is not allowed.
- **Rollback image.** `scripts/dphys/aarch64/Containerfile.runtime` (R2025a
  aarch64) stays for rollback.

## Configuration

`/var/lib/nm-dphys/etc/coordinator.json` is rendered on the world host by
`make_trial_config.py --layout coordinator-layout.json --extra
coordinator-extra.json`, both written from the role's variables:

```json
{
  "cells": [...], "cell_worker": {...}, "initial_owner": {...},
  "hosts": {"sm01": {"enabled": false}, "sm00": {"max_share": 0.5}},
  "balancer": {"hysteresis": 0.15, "cooldown_s": 30, "max_moves": 1},
  "kind_costs_ms": {"nao": 4.4, "fly": 6.5, "worm": 5.8, "fish": 1.5, "prop": 0.05},
  "pins": {"AARNN_NETWORK_SHARED_SNN": "w0"},
  "world": {"id": "<sha256>", "file": "dphys_world.wbt", "protos": [...], "importable": [...]}
}
```

- `kind_costs_ms` must be measured again on R2027a. Run one body per
  worker (`NM_DPHYS_OWN`) on sm00 and on qc04, in fast mode (real-time
  mode floors a worker's step at `basic_ms`, so it cannot measure a body
  cheaper than that).
  - The defaults (`balancer.py`, `DEFAULT_COSTS_MS`) are those above, in
    reference-core (sm01) CPU ms per 8 ms physics step, plus the balancer's
    per-worker `base_ms` (1.3, the empty-worker floor). A profile's CPU ms
    per 32 ms agent step on a host converts as: subtract the floor, divide
    by the 4 physics steps and by the host's cost ratio to sm01 (qc03 1.27
    for a whole fly worker, 1.23 for the LCP alone).
  - 15 December profile (R2027a, CPU per agent step): fly 31.2 ms on sm01
    and 39.6 ms on qc03, worm 35.6 ms and a NAO with three props 27.2 ms on
    qc03, an empty worker 6.4 ms on qc03. That gives fly 6.5, worm 5.8 (was
    4.0) and a floor of 1.3 (was 0.1); the NAO's 4.0 is within 10 % of the
    4.4 measured on sm01, which stays.
  - The fly default was 20 ms, measured for the legacy connectome flies
    (`DrosophilaBancRobot`, `DrosophilaFafbRobot`). With the bio flies the
    worlds place now, 20 ms drove every loaded worker's speed correction to
    its 2.0 ceiling in the 15 December soak, and the balancer then planned no
    moves. A world that still places a legacy fly sets
    `kind_costs_ms: {"fly": 20}` (the role's `webots_dphys_kind_costs_ms`).
  - Real-time mode cannot measure these: R2027a's real-time step timer
    fires every 8 ms, and a step whose controllers have not answered by a
    tick waits for the next one, so every physics step costs whole ticks
    (the female fly 16 ms of wall time for 9.9 ms of CPU; `step_ms` is a
    staircase). Fast mode measures CPU.
- `world` (written by `make_trial_config.py`, never by `--extra`) names
  the worker world: a hash of the world file and of every PROTO it declares
  (local PROTO files by content, and the PROTOs they declare in turn;
  remote ones by URL), with the PROTOs it declares and those a worker may
  import. The coordinator's state file records it (state identity, below).
- **Speed.** Interleaved A/B runs found no meaningful per-core regression
  on either architecture. Both used `nao_active` with `--cpus=2`, nice 10
  and `--mode=fast`, and the NAO end positions were identical:
  - arm64, idle qc05, 8 pairs: R2027a fork over R2025a 0.999 (2.080x
    against 2.083x);
  - amd64, sm01 (Slurm job 5368), 3 interleaved rounds:

    | Run | Speed |
    |---|---|
    | A: native R2025a deb | 2.100x |
    | B: R2027a CI runtime image | 1.990x |
    | C: R2025a tree in the same Ubuntu 24.04 image | 2.050x |

    B/C (the release, container against container) is 0.97, or 0.99
    without round 1, which ran under higher load. The container costs
    about 2-3 % against native (C/A). `nao_fast` is equal at about 50-51x.
  - The 1.63 calibration on qc04 and the 1.36x smoke run reflect qc04's
    load (load average about 30 of 46, plus ollama), not R2027a. A
    calibration is not a per-core figure for the release: the balancer's
    learnt speed correction absorbs host load.
  - Real-time pacing (upstream #6898) has its own A/B, step 4 of "Before
    the soak": R2027a holds real time, R2025a runs 7-8 % slow, and
    neither catches up after an overrun.
- The pin keeps the shared NAO on sm00 for the first weeks: no handoffs of
  the shared-brain body, and no change to its AARNN link latency. Remove
  the pin once handoffs of real controllers have soaked.
- `NM_DPHYS_GHOST_REMOVAL`:
  - set it to `auto` (removal on R2027a) only after the ghost repro has
    passed on the deployed fork build on both architectures. arm64 passed
    in phase 1 (two SAFE runs on qc04, 1,300 cycles). amd64 passed on
    13 December on the CI runtime image (one SAFE run, 1,000 cycles;
    status below);
  - the soak still starts amd64 workers with `park` and switches them to
    `auto` at h 12 (schedule below);
  - the coordinator's replica TTL follows the workers' registrations
    automatically.

## Health checks

| Check | Healthy | Action |
|---|---|---|
| `GET /healthz` (coordinator) | 200: the control loop ticked within 5 s | systemd watchdog script restarts the coordinator: a lease hold if the loop still handles SIGTERM, otherwise a world restart (quiet restarts, below) |
| `GET /status` | every configured worker `alive` and `reported`; `placement.unhosted` empty; `world_pace` at least 0.9 | alert (Tracey); drain a slow host |
| `/metrics` | `dphys_world_pace`, `dphys_worker_*`, `dphys_max_load`, `dphys_arch_share`, `dphys_moves_total` | Tracey scrapes it through an sm00-local exporter (the endpoint binds to loopback) |
| merger | TCP 1234 open; merged entity count equals the bound robots plus props | restart the merger (no physics impact) |
| AARNN path | `[nm_api_robot] sensory frame admitted` for every robot; `GAIL_AUDIT_AARNN_MIRROR_RESPONSE ... accepted=true` | as for every Webots deploy (`verify_shared_world_io.yml`) |

A worker that loses the coordinator kills its own Webots (lease fencing),
and its unit restarts it (`Restart=always`, `RestartSec=10`). The
coordinator accepts a restarted worker's fresh hello once the old instance
is fenced. The new instance starts empty, and the balancer moves islands
back to it.

**World clock and worker clocks.** A restarted Webots starts its sim clock
at 0, Webots cannot set it, and in real-time mode a worker that is behind
never catches up. Until 13 December a fresh worker's hello lowered the
window base to its own clock, so every other worker waited at its gate for
as long as the world had already run: the world froze. Now:
- Each worker has a clock offset: world time = its own sim time + offset.
  The coordinator applies it to every time the worker reports (state,
  export, adoption, checkpoint) and to every gate it sends. Event and
  `/status` times are world times; `/status` shows each worker's
  `offset_ms`.
- The world clock is the highest window base seen. The state file keeps
  it (`world_t_ms`).
- A worker whose hello is more than `--align-ms` (10 s) behind the world
  clock is offset onto it (`clock_align` event, stage `hello`). It stays out
  of the window base until its first report and, having not reported, out
  of placement. At that report it is offset again by whatever it fell
  behind while it started (stage `first report`), and joins the window.
  Until that report its gate allows a single step, so it never steps
  against a gate that the new offset makes stale. Islands then reach it by
  ordinary handoffs, whose times line up.
- Within `--align-ms` the offset stays 0 and the world waits for the
  worker, as before. The usual case is a fresh world start, where the
  workers' clocks start within seconds of each other.
- The same Webots process keeps its offset when it reconnects: same host,
  same pid, and a clock that has not gone back. After a planned
  coordinator restart the offset comes from the state file (`clocks`), so a
  resumed worker's clock stays continuous with the world's. A worker that
  was still aligning keeps that state and is offset again at its first
  report.
- What remains: robot controllers read their own Webots clock. After a
  worker restart, a controller on that worker sees a time offset from the
  rest of the world. `nm_dphys_load` takes its gait phase from that clock,
  so a body handed between workers with different offsets jumps in phase
  once (synthetic load only). Production controllers must not compare
  their sim time across workers.

**Wall pacing (fast mode).** Webots' real-time mode never makes up a stall,
and workers tied together by the window each lose time on every jitter: the
15 December soak ran at a world pace of 0.95 with every worker empty, under
the 0.98 bar. Workers may instead run Webots in fast mode while the
coordinator paces the world:
- Every gate is also capped by the wall line, which advances one sim ms per
  wall ms. A worker's cap is the line minus its agent step, so a step it
  may start ends at or before the line: no worker ever runs ahead of real
  time, and one that fell behind catches up at full speed.
- The line is anchored at the window base when pacing starts: at a
  coordinator start, or once workers come back after every worker left. A
  restarted coordinator therefore never bursts to make up its downtime
  (`pace_anchor` event).
- Catch-up is bounded: when the window base falls more than
  `--pace-debt-ms` (default `--max-lag-ms`, 500 ms) behind the line, the
  line moves back to it. A 2 s stall makes up 0.5 s at full speed and
  gives up 1.5 s. Slides are grouped into episodes: one `pace_slide` event
  with `stage` `start`, and one with `stage` `end` (with `slid_ms`, the sim
  time given up, and `s`, its length). An episode ends when the world is
  back within half the bound, or after 1 s with no slide. A world that runs
  below real time slides on almost every push; it now logs one episode, not
  hundreds of events. `slides` in `/status` counts episodes.
- The cap moves with the wall clock alone, so the coordinator refreshes it
  on its 20 ms control-loop tick. A gate pushed on a worker's message keeps
  the cap last sent. Before, every message re-sent every worker's cap, and
  the gate traffic grew with the square of the worker count (81 gates per
  worker per second at 6 paced workers in a simulation, 50 now, at any
  count).
- Workers name their Webots mode in their hello. `--pace auto` (the
  default) paces the world whenever a live worker runs in fast mode (a
  paused, stepping or unknown mode does not turn pacing on); `--pace wall`
  always. `--pace-debt-ms` must be above 0. A fast worker is never run without the cap,
  and a worker in fast mode that no coordinator caps (none yet, the link
  lost without a lease, a gate released after a silence) holds itself to
  real time with the same bound (`NM_DPHYS_MAX_DEBT_MS`, 500).
- A world of real-time workers is not paced and runs exactly as before.
- `basicTimeStep`, the agent step and the sensor periods do not change.
  Waiting at the wall cap is not a world hold (`world_hold` counts the
  window gate alone).
- `world_pace` stays sim seconds per wall second of the slowest worker in
  the window. `/status` adds each worker's `mode` and a `pacing` block
  (`on`, `line_ms`, `debt_ms`, `slides`, `slid_ms`); `/metrics` adds
  `dphys_wall_debt_ms` and `dphys_pace_slid_ms_total`; the `report` event
  adds `wall_debt_ms`.
- To use it, the swarmhpc role sets `webots_dphys_mode: fast` (it is
  `realtime` today; not changed here). Fast mode also removes the
  real-time timer's tick rounding (each physics step a whole number of 8 ms
  ticks: 24 ms lost per 32 ms step for the female fly in the 15 December
  profile, 9-10 ms for the male fly, the worm and the NAO) and lets
  `step_ms` measure CPU.
- Cost: in fast mode Webots' main loop never sleeps. While it waits for a
  controller, the agent at its gate included, it polls again at once (a
  0 ms step timer, `WbSimulationWorld::modeChanged`), so each fast worker
  keeps one core busy: 99.9 % per `webots-bin` in a laptop trial whose
  physics needed about 1 %. Real-time workers do not spin. Pausing the
  simulation from the agent while it waits (`simulationSetMode`) was tried
  and is worse (274 % CPU per Webots, `step_ms` from 0.4 to 14 ms), so the
  fix belongs in the engine: in fast mode, wait for the controllers'
  requests as paused and step modes already do (`retryStepLater`) instead
  of polling. That fix is neuralmimicry/webots#10, in
  `nm-r2027a-acoustics-5`: a fast-mode step that waits for a controller
  runs as soon as the request arrives, and the step timer stays only as a
  safety net at one tick per basic time step. On older builds, a host that
  shares its cores (sm01 with Gail) can keep its workers in real-time mode:
  mixed modes are paced together.

**State identity.** The state file records the `world` block of the
config it was saved with (state version 2). A state saved for another world
(a changed world file, a PROTO renamed, dropped or no longer importable, a
PROTO file edited), a version 1 state (no identity), or an unreadable file
is never restored: it is moved aside, beside itself
(`coordinator-state.json.stale-<UTC time>`), a `state_stale`,
`state_version_mismatch` or `state_unreadable` event says why (for a stale
state: the PROTOs and importable PROTOs gone and new, and the bodies whose
checkpoints were set aside), and the coordinator starts from the config. On
15 December a state from the previous world was restored after a redeploy:
its checkpoints named PROTOs the new world no longer declared importable,
and every import failed. The first start after this change archives the
existing version 1 state, once, by design. Only the bodies' part is set
aside (owner map, checkpoints, poses, regions, corrections): the world
clock (`world_t_ms`) and the workers' clock offsets (`clocks`) are restored
from any readable state file, version 1 included. Without them, a worker
that kept running across the restart with a clock ahead of the world got
offset 0 and waited at its gate for the whole difference (an hour in the
review's probe).

**Failed imports and lost nodes.** An import Webots refuses creates
nothing. The worker checks that the scene really has a new node: the
root's last child after the import must have a higher node id than the
last child before it (Webots numbers nodes in creation order; a child count
could be fooled by another supervisor removing a node at the same time).
Before, a refused import took the root's previous last node as the body,
whose handle went invalid later and flooded the log with NaN poses. The
worker answers `adopted` with an error (`import_failed`), and the
coordinator goes down this list:
1. A live worker that reports holding the body keeps it (`body_found`).
   The handoff's source does not count: it exported or parked the body, and
   its last report may predate that.
2. A swap whose fallback import was refused goes back to its source, which
   still has the body parked (`swap_in` with tag `abort_restore`,
   `migrate_abort` with `why` `fallback import refused`).
3. While the coordinator stops (lease hold), the checkpoint is kept and the
   body is left unhosted for the next coordinator (`recovery_deferred`).
4. The checkpoint is retried where recovery placement would put it
   (`import_retry`, with `refused_by`): the balancer's choice among the
   workers it may use (host enabled, so never sm01 while Gail owns it;
   enough memory; reported; not drained) whose physics step suits the body,
   that speak protocol 2 and have not refused it. The handoff's source is
   first choice when it qualifies.
5. Else the handoff's source takes the body back as a last resort, even
   drained or with a physics step too coarse for it (`import_retry` with
   `last_resort`): it ran the body until the handoff, and the checkpoint is
   the body's live state. The planner moves it on once a worker qualifies;
   a drain is a soft request, and the refusal memory keeps the next move
   off the worker that refused it. A source on a disabled host is never a
   last resort (hard policy, such as Gail's host), and the checkpoint goes
   on down the list. The source
   stays the last resort for the whole recovery, however many workers
   refuse before it, until the body is hosted again (by any path, its
   owner's report included, even when an adopt reply was lost).
6. Else, while such workers are still starting (a fleet coming back after a
   restart: connected but not reported; dead, fenced and seen recently,
   their Webots restarting, so the only worker able to host a body is
   waited for; or, within the start-up grace, named by the config or the
   state file and not connected yet, on a host that is not disabled), or
   while no worker is eligible at all (all drained, say), the checkpoint is
   kept and the body waits, unhosted (`recovery_deferred`, with `why` and
   `waiting`); it is retried every 0.25 s and imported as soon as a worker
   qualifies. A worker still starting holds it for the start-up grace or
   its host's silence limit for a starting worker (`--busy-dead-s`, or the
   host's `dead_s` if longer), whichever is longer. With no eligible
   protocol 2 worker at all, an otherwise eligible protocol 1 worker takes
   the checkpoint (a rollout's old workers; event with `protocol` 1), at
   most once per worker and body per `--refusal-memory-s`: it cannot say
   if it refuses, so its adopt times out instead. `deferral_end` logs how
   each wait ended (`outcome`, `waited_s`), and `/status` lists the
   recoveries waiting (`deferred`: source, why, reason, waiting, since).
7. Else eligible workers exist and every one has refused it: the checkpoint
   is dropped (`checkpoint_dropped`, with `refused_by`), and the body is
   placed again from the copy in a worker's own world file (`adopt` with
   source `default`, event `default_restore`), on the balancer's choice
   among the same workers, less those that refused the default. It waits
   the same way (`recovery_deferred` with `source` `default`).
8. Otherwise the body is unhosted (`body_unrecoverable` when workers refused
   the default, else `unhosted`): a disabled host is never used to place a
   body (a drain is waived only for the source's last resort, step 5), and
   a body is never owned by a worker that cannot see it.
- Every step is logged. Retries, defaults and every recovery (a dead
  worker's bodies, unhosted bodies) go to protocol 2 workers (below),
  protocol 1 only as in step 6, never to a worker that refused the body,
  and follow host policy. A refusal from a worker already declared dead is
  handled the same way, on the live workers.
- Refusals are remembered for `--refusal-memory-s` (900 s; at least 60 s,
  a handoff's round trip) per worker and body: a refused import, prebuild
  or handoff import, and separately a refused world default. An import
  error that is not Webots refusing (`nothing to import`, `no world
  default`) is not remembered. Until then the planner never places the
  body's island there, nor an island holding the body together with
  bodies on that worker (the balancer's `step_ok` checks the island's
  `avoid` list: every member's refusers, less that member's own holder), a
  handoff there is skipped (`handoff_skipped`, once per refusal), no
  prebuild goes there, a planned move there is cancelled
  (`move_cancelled`), and retries pass that worker by. A worker's own
  successful import or prebuild of the body ends its refusal, and so do a
  restarted Webots there (a new pid) and a checkpoint of another node type;
  other workers' refusals stand. Without this, a fleet with one engine that
  lacks a body's PROTO stopped, exported and re-imported that body about
  every 40 s (plan, cooldown, refusal, retry on the source). `/status`
  lists the exclusions in force (`refusals`: one row per worker and body,
  with `remembered` and `ladder`).
- Within one recovery, the workers that refused (with any error) are never
  asked again until the body is hosted again (by an import, a report that
  finds it, a resumed claim or a duplicate resolved), its checkpoint
  changes or their Webots restarts, whatever the memory: the ladder always
  ends, and never outlasts the recovery.
- `balance_unplaced` is logged when the islands the planner cannot place
  change, and once, empty, when they clear; not every round.
- A checkpoint that is not finite (NaN or infinity among its numbers, not
  in quoted strings, comments, DEF/USE names or node types: a body whose
  physics blew up) never replaces the last good one
  (`checkpoint_nonfinite`, logged once until a good one comes). An import
  handoff then sends the last good checkpoint. A swap state whose root pose
  is not finite is not applied: the destination imports the last good
  checkpoint instead (`state_nonfinite`); with no checkpoint, the
  destination imports its world default, unless it refused it or speaks
  protocol 1, when the handoff ends and the default is placed as in
  step 7. A non-finite state is never sent to a worker.
- a refused prebuild leaves no replica and is not retried with the same
  checkpoint, nor within 60 s (`prebuild_failed`), nor at all while the
  refusal is remembered;
- a worker drops an owned body whose node handle has gone invalid and
  reports it (`lost`, then `body_lost`); an owner that has not reported a
  body it owns, with no handoff or import of it in flight, for
  `--missing-grace-s` (10 s) loses it (`owner_missing`). Either way it is
  re-created like any unhosted body.
- Workers never write a non-finite pose to a ghost, nor report one; the
  coordinator never stores one, nor restores one from the state file.
  Errors that can repeat every step are logged at most once per
  `NM_DPHYS_LOG_EVERY_S` (10 s) per body, with the count held back, and
  the worker's counters (`faults`: `import_failed`, `ghost_import_failed`,
  `lost_node`, `pose_nonfinite`, `ghost_nonfinite`) are in its state
  reports and `/status`.
- `soak_summary.py` fails a soak with any import refused for real
  (`no_failed_imports`; a refusal of an import cancelled meanwhile is
  `stale` and does not count) and lists the stale states archived. It
  counts the recoveries that waited next to `unhosted`
  (`recoveries_deferred`: events, ended, outcomes, longest wait, and the
  bodies still waiting at the window's end).

**Gate heartbeat and mixed versions.** `gate_wait` needs no protocol
number. Every coordinator since the first dphys release, this one included,
counts any message from a worker as a sign of life and ignores types it
does not know, so a new worker sends it whatever its coordinator announced.
An older worker never sends it, and a new coordinator judges it as before.
The usual order (coordinator first, then workers) is fine, and so is the
reverse. A rollout is complete when every worker that has waited at its
gate shows `gate_waits` above 0 in `/status`.

**Protocol and deploy order.** Refused-import replies (`adopted` and
`prebuilt` with an error), `lost` reports and adopts from the world default
are worker protocol 2. Workers name their protocol in their hello
(`"proto": 2`, none before), and the coordinator announces its own in every
lease. A coordinator older than this change answered an import error by
resending the same refused checkpoint for ever, and took a refused
`prebuilt` for a replica. A protocol 2 worker therefore sends import errors
only to a coordinator that announced protocol 2: an older one gets no
answer, its adopt times out and its prebuild slot expires after 60 s. This
coordinator sends retries and world-default adopts only to protocol 2
workers, and recovers bodies onto protocol 2 workers where it can. While
no protocol 2 worker is eligible (every live worker still speaks protocol
1), a dead worker's bodies go to an eligible protocol 1 worker, as before
this change, at most once per worker and body per `--refusal-memory-s`
(a protocol 1 worker cannot say it refused; its adopt times out). Even so,
**deploy the coordinator first, or together with the workers**, never
workers first: mixed versions work, but the new recovery needs both
sides. `/status` shows each worker's `proto`, and the `hello` event names
it: after a rollout every worker should show 2.

**Parked replicas.** A replica parked in its garage still runs physics: a
props-only worker spent 43 % of its CPU on an awake NAO replica (15 December
profile). Where the engine has the Webots fork's supervisor call to pause a
body's physics (`Node.pausePhysics()` and `Node.resumePhysics()`, wrapping
`WbSolid::pausePhysics` and `resumePhysics`), the worker pauses a replica
once it is parked (a swap release or a prebuild) and resumes it at its
swap-in, before its velocities are set, since resuming zeroes them. On an
engine without the call nothing changes; `NM_DPHYS_PAUSE_REPLICAS=0` turns
it off. The balancer still counts replicas at `--replica-cost`: lower it
once paused replicas are measured.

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
- **Coordinator (lease hold):**
  - `systemctl restart nm-dphys-coordinator` sends SIGTERM. The
    coordinator stops adopting and balancing, and waits up to
    `--exit-drain-s` (15 s) for in-flight handoffs and adoptions.
  - It then sends every live worker `{"type": "hold", "s": 30}`
    (`--exit-hold-s`), waits up to `--exit-hold-ack-s` (3 s) for each to
    answer `hold_ack`, saves the state file and exits. The `exit_hold`
    event lists the held workers, those that acknowledged, and any handoff
    still in flight.
  - Why the acknowledgement: the coordinator exits with worker reports
    unread, so the kernel resets the links instead of closing them. A
    worker's next report then fails with `ECONNRESET`, possibly before it
    has read the hold queued ahead of the reset. In the 14 December soak,
    w6 fenced itself that way at one coordinator restart in six. Two fixes
    close it: the coordinator waits for the acknowledgements, and a worker
    whose link fails reads what is still queued (`dphys_runtime.salvage`)
    and applies a hold found there before it decides to fence.
  - From SIGTERM on, the coordinator declares no worker dead and fences
    nobody: not a silent worker, and not a worker whose link closes as the
    process ends. Until 13 December the links closing during the exit
    marked every worker dead, and the fence SIGKILLed the Webots of every
    worker on the coordinator's own host. Any other exit of the process
    fences nobody either: without a hold, the workers fence themselves.
  - A held worker waits at its clock gate, does not fence when its link
    drops, and keeps reconnecting. The first lease on the new connection
    ends the hold. The restarted coordinator resumes each worker from its
    hello (`own_applied`, `t_ms`): bodies stay where they are, and no
    Webots restarts. The world pauses for the restart, a few seconds, and
    the merged view freezes for that time.
  - A resumed worker's first report claims the bodies it holds. A body the
    saved owner map gives it that it does not hold goes to a live worker
    that reports it, or becomes unhosted (`body_lost`). Another resuming
    worker that holds it claims it, which is the case of a handoff cut
    short by the restart, and so does any live worker that reports it
    (`body_found`). Otherwise it is imported from its checkpoint once the
    start-up grace (`--startup-grace-s`, 120 s) is over. `soak_summary.py`
    fails a planned restart whose `exit_hold` lists handoffs in flight.
  - If the coordinator is not back within 30 s, each worker fences, as
    after a crash. The units restart the workers, and fresh workers import
    their bodies from the state file's checkpoints (at most 1 s old).
    Expect about a minute for that path: Webots start, world load and
    imports.
  - The state file is rewritten every `--state-save-s` (2 s) when it has
    changed, by an atomic rename. To spare the disk, those periodic writes
    are fsynced at most every `--state-fsync-s` (30 s); the write on exit
    always is. A coordinator crash or SIGKILL loses nothing written, since
    the page cache survives the process. A crash of the host can roll the
    file back to the last fsynced copy (on a filesystem that does not
    flush on rename-over, possibly to an unreadable file, and then the
    coordinator starts from the config).
  - A crash, SIGKILL or a wedged event loop that misses SIGTERM still
    fences every worker, deliberately, so no body runs twice.
    `TimeoutStopSec=30` leaves room for the drain and the save.
  - The coordinator refuses to start unless `--startup-grace-s` (120)
    exceeds `--exit-hold-s` plus `--busy-dead-s`: a held worker must be
    back before the coordinator adopts its bodies elsewhere.
- **sm00:** a restart of the whole world (world host, coordinator, merger)
  is a quiet-window operation, as today.

## Cut-over from `nm-webots-shared-world`

Prerequisites:
- the single-process world already runs on R2027a on sm00 (#10 and #11
  rolled out), so both rollback targets exist;
- the soak below has passed;
- the ghost repro has passed on both architectures, or the amd64 workers
  run with `park`;
- `make_worker_world.py` worlds pass the CI world-load check;
- qc03 has podman (the role installs it).

1. **Flag off.** Run `webots_distributed_physics_site.yml` with
   `webots_dphys_enable: false` (the default): nothing is installed or
   started. Verify that the production world is unchanged.
2. **Soak.** See "Soak plan" below. It runs on qc03, qc04 and sm01,
   with synthetic controllers.
   - A parallel run with the fleet's own bindings is not possible while the
     production world runs: both worlds would feed the same AARNN networks.
     So the AARNN link is tested only at the cut-over. The role refuses
     `webots_dphys_aarnn_link` without `webots_dphys_production_ack`.
3. **Quiet window:**
   1. save the production world (`NM_WEBOTS_RUNTIME_WORLD_FILE`);
   2. generate the worker worlds from that save;
   3. stop `nm-webots-shared-world`;
   4. start the coordinator with an empty state file, then the workers,
      then the merger on 1234. This step needs a cut-over change to the
      role (production ports, the merger behind the stream firewall). That
      change is not written yet.
4. **Checks within 10 minutes**, or roll back:
   - every robot admitted;
   - the Gail mirror audit accepted;
   - the merged view complete in a browser;
   - `/status` healthy;
   - a NAO handoff between two architectures seen in the events.

## Rollback

- **To the single-process R2027a world** (one flag, one restart). Set the
  flag false and deploy. In the quiet window the role then:
  1. stops the merger, the workers and the coordinator (its SIGTERM writes
     the final state file; the workers fence when their hold expires);
  2. merges the coordinator's checkpoints into the last single-process
     save, so robot poses survive:

     ```
     python3 scripts/dphys/merge_checkpoints.py \
       --state /var/lib/nm-dphys/state/coordinator-state.json \
       --world "$NM_WEBOTS_RUNTIME_WORLD_FILE" \
       --protos-from /var/lib/nm-dphys/projects/<project>/webots_world/worlds/<worker world> \
       --out /var/lib/nm-dphys/rollback.wbt
     ```

  3. starts `nm-webots-shared-world` on `rollback.wbt`, keeping the
     previous save next to it. If the merge fails, it starts from the
     previous save, as before phase 2.

  How the merge works:
  - Robots are matched by name and props by DEF. Each matched node is
    replaced by its checkpoint, with the pose, joint positions and
    velocities its owner exported. Everything else in the save is kept
    byte for byte.
  - Bodies missing from the save are appended. Their PROTOs must be
    declared in the save or in `--protos-from`, or the tool exits 2 and
    writes nothing.
  - The JSON summary lists `replaced`, `appended` and `kept` bodies.
    `--check` reports without writing.
  - CI merges a world from checkpoints and loads it in the fork on every
    change (`scripts/dphys/tests/rollback_fixture.py`).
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
  touch that path. In production nothing runs on sm01: the balancer
  disables the host by default, and no unit is installed there. The soak
  runs two low-weight, memory-capped workers there (see "Soak plan").

## swarmhpc role

`webots_distributed_physics` with `webots_distributed_physics_site.yml`, in
neuralmimicry/swarmhpc#398 (draft; not run against any host).
- **Switch.** `webots_dphys_enable: false` by default. A disabled run only
  stops and removes units that an earlier run installed. The role never
  touches `nm-webots-shared-world`, and never takes the production ports
  (1234, 47391-47393).
- **Guards.**
  - sm00 is a protected host. A topology that names it, or an AARNN link,
    needs `webots_dphys_production_ack`.
  - The check covers the whole topology, so a run limited to qc03 with the
    production topology is refused too.
  - sm01 is not in the production topology and is disabled in the
    coordinator's policy there. The soak enables it for its amd64 workers.
- **Inventories.**
  - `inventory/hosts.ini` `[webots_dphys]` (qc04, qc03) with the
    production topology in the role defaults. sm00 is left out of the
    group until the cut-over, which adds it back first;
  - `inventory/webots-dphys-soak` (qc03, qc04, sm01) with the soak
    topology below, and sm01's memory cap in `host_vars/sm01.yml`.
- **Tasks:**
  - a start-time memory guard (`webots_dphys_min_mem_available_gb`, 30
    on sm01 and off elsewhere), before anything else;
  - podman and its helpers where missing, plus `acl` for Ansible's become
    and `dbus-user-session`, with `NEEDRESTART_SUSPEND=1` and without
    recommends; then asserts Podman 4.9 or newer;
  - the `nm-dphys` user with fixed subordinate ids;
  - the slice, its top-level parent's weights and the `user@UID` drop-in,
    then linger; a check that the user manager runs under the slice
    (`ControlGroup`) and has the `cpu` and `memory` controllers;
  - narrow UFW rules if UFW is present;
  - the deployed commit unpacked by `git archive` into a project directory;
  - the worker world and the coordinator configuration generated there;
  - the CI images pulled by digest, checked against the pinned tarballs;
  - the CI-compiled controllers copied from the worker image;
  - Quadlet units, started in topology order.
- **Restarts.** Changed units of running services are staged, never
  restarted unattended. `-e webots_dphys_restart=true` applies them one
  host at a time:
  - workers: drain, wait until the worker owns nothing, restart, undrain;
  - the coordinator: a lease hold, then the role waits for its `/healthz`.
    No drain starts within 5 min of a coordinator restart in the same run
    (the soak's rule): the workers wait instead, so every restart stays a
    drained one;
  - the merger: a plain restart;
  - w0: left for a quiet window.
- **Disabled run:** stops and removes the units, fails if an
  `nm-dphys-*` container is left, deletes the registry auth file and
  removes the role's UFW rules. The user, linger and the slice stay.
- **Tests.** `tests/webots-dphys-template.yml` covers the defaults, 11
  refused topologies, the memory guard (two refusals), the soak topology
  per host, the inventories (no sm00 in the default group; the soak's
  pinned source ref), the host preparation's order and apt settings, the
  auth file's removal, and the rendered units (only Quadlet keys that
  Podman 4.9 knows). CI runs it and syntax-checks the play against both
  inventories.
  `--check --diff` runs on the soak inventory, limited to qc04 and to sm01,
  changed nothing. They showed that the role would install `acl` (sm01, on
  Ubuntu 26.04, has every other package), create the user, add the
  subordinate ids and enable linger.
- **Not in the role yet:**
  - the cut-over;
  - ssh fencing between the service users;
  - a timer that copies `coordinator-state.json` to the owner-backup path;
  - a Slurm memory reservation on qc03 and qc04.

## GPU rendering (opt-in)

Workers and the shared world render camera images on the CPU (Mesa
llvmpipe) unless a GPU is spare. GPU rendering is off by default for the
workers, and the soak does not use it.

**Workers.** swarmhpc sets `webots_dphys_gpu: auto` on a host with
`nm_gpu_host: true`. With that, the worker unit adds the GPU's CDI device
and `NM_DPHYS_GPU=auto`. With it off, the units are byte for byte as
before. `launch_worker.sh` then, before calibration:

1. asks `gl_vendor.py select` for a vendor (purpose
   `webots-dphys-<worker>`, a lease held by the launcher's PID);
2. pins Webots' camera preferences to the `mesa` profile
   (`webots_gl_prefs.py`), so that both renderers use the same shadow,
   anti-aliasing, ambient-occlusion and texture settings;
3. starts Webots once with `--sysinfo` to read the OpenGL renderer, and
   falls back to Mesa if NVIDIA was chosen but did not load.

The calibration key gains the renderer and the preference signature, so a
GPU worker never reuses a CPU worker's calibration.

`gl_vendor.py select` asks the `nm-gpu` arbiter when it can run (exit 0
and `vendor=nvidia` = spare; anything else = Mesa). Without the arbiter it
probes for itself. It picks NVIDIA only if all of these hold:
- `/dev/nvidia0` exists;
- `libGLX_nvidia.so.0` is installed;
- no `llama-server` runs with `--fit` (Gail keeps GPU priority);
- `nvidia-smi` reports at least the need plus 1024 MiB free.

**Shared world.** `start-world.sh` uses the same tools, all opt-in. The
defaults start the world exactly as before: `__GLX_VENDOR_LIBRARY_NAME=nvidia`
and no tool runs.
- `simulation_environment_webots_open_gl_vendor`: `nvidia` (default),
  `mesa`, or `auto`. `auto` waits for an owner decision: on sm00, with a
  `--fit` llama-server, it renders with Mesa.
- `simulation_environment_webots_gl_prefs`: `none` (default) leaves
  Webots' own camera preferences alone.
- `simulation_environment_webots_gl_probe`: `false` (default). When true,
  the start script asks Webots for its renderer and logs it. With `auto`, an
  NVIDIA choice that did not load falls back to Mesa. A forced `nvidia` or
  `mesa` never falls back.

**Handoffs between renderers.** A robot's camera image must not change
when it moves between a GPU worker and a CPU worker. Until
`retina_check/run_check.sh` passes on the target host, keep GPU and CPU
workers out of each other's handoff paths:

```bash
WEBOTS_HOME=<webots> scripts/dphys/retina_check/run_check.sh <out> \
  --max-retina-delta <owner threshold> --a nvidia --b mesa --prefs mesa
```

The check renders one world (a fly and a NAO+ in front of coloured
blocks, with shadows) once with each renderer. It compares the cameras
frame by frame, both as full images and as the AARNN retina sees them.
The retina view uses the same grey level, cell grid and log encoding as
`device_mapper.hpp`: 12x8 for the fly eyes, 16x12 and 8x6 for the NAO
cameras. Exit codes:
- 0: every retina cell is within the threshold;
- 1: at least one cell is over it;
- 2: the renders cannot be compared;
- 3: a render failed.

**Still open.**
- **Owner decisions:**
  - the retina threshold (proposal: 0.02, a quarter of the 0.08 event
    threshold);
  - whether the shared world pins the `mesa` profile. That makes it
    comparable with the workers, but changes what the robots see.
- **Images:** the runtime image needs `libglx0` and `libegl1`. That means
  a `dphys-images` run and a swarmhpc pin bump.
- **Arbiter:** a host-built `nm-gpu` may not run inside the container
  (glibc), so the workers fall back to the probe. The arbiter trusts only
  lease files it owns, so it may ignore leases taken as container root.
  Its configuration must be world-readable, or absent.

## Soak plan (about 24 h; not started)

**Goal.** Run the distributed world for one day on both architectures
without touching production, and show five things:
- real-time pace;
- handoffs both ways between arm64 and amd64 workers;
- no ghost or duplicate bodies;
- coordinator restarts that pause the world without restarting it;
- how R2027a's real-time timer behaves when a step overruns.

### Setup

| Host | Arch | Units | Caps |
|---|---|---|---|
| qc03 | arm64, 46 cores, 64 GB | coordinator, merger, w0 (scenery, ecology supervisor), w1-w4 | 2 CPUs and 3 GB per worker; slice 23G at CPUWeight 10; start-time memory floor 34 GiB; drained in Slurm for the soak (Gail's jobs all name qc03) |
| sm01 (Gail's host) | amd64, 32 cores, 76 GB, Ubuntu 26.04 | w5, w6 | 2 CPUs and 3 GB per worker; slice 10G at CPUWeight 10; at most 40 % of the world's physics cost |

- **World.** The shared fleet world without the shared NAO and the unbound
  slots. Every robot runs `nm_dphys_load`, a synthetic gait that also casts
  sensor rays. There is no `fleet.json` and no token.
- **Untouched:** sm00 (`nm-webots-shared-world`, `aarnn-node`), sm01's
  services (Gail's Slurm jobs, llama-cpp, ollama, `aarnn-node`), the k8s
  `aarnn` namespace and every AARNN network. The owner's workstation (the
  laptop) is not part of the soak.
- **sm01's share.** Gail's Slurm jobs, llama-cpp, ollama and sm01's
  `aarnn-node` run in `system.slice`. The workers' slice has `CPUWeight=10`
  against its 100, so under contention Gail gets about ten times the
  workers' CPU, and the balancer moves islands to qc03. The
  coordinator's policy also holds sm01 to at most 40 % of the world's
  physics cost.
- **sm01's memory cap: 10 GiB for the slice** (swarmhpc
  `inventory/webots-dphys-soak/host_vars/sm01.yml`).
  - sm01 has about 40 GB available with a Gail job running. On 12 Dec at
    15:12 UTC: 76 GB total, a Gail job holding a 40 GiB allocation, the
    kernel reporting 57 GB available, `aarnn-node` at 8.4 GB, llama-cpp at
    about 10 GB.
  - `aarnn-node` has `MemoryMax=20G` (`MemoryHigh=16G`). Growing to its cap
    takes about 12 GB more.
  - The slice takes at most 10 GiB: the two workers' 3 GiB caps, plus
    4 GiB for the user manager, conmon and Podman.
  - **Enforced at start** (swarmhpc `webots_dphys_min_mem_available_gb: 30`
    for sm01): every run on sm01 refuses to pull or start anything unless
    `MemAvailable`, plus what `nm-dphys.slice` already holds, is at least
    30 GiB. This is go/no-go item 6, checked by the role.
  - From that floor, the worst case leaves 8 GB: 30, less the slice's 10,
    less `aarnn-node`'s 12 of growth. 8 GB is the stop rule below. From the
    ~40 GB seen on 12 Dec, the same sums leave about 18 GB for a model load
    or the next Gail job.
  - The role pulls the images before it starts the workers, so the pull's
    own 2 GiB scope does not overlap them (the soak never changes the
    images). That is why the cap is below the role's default of 12
    (workers plus 6 GiB headroom).
  - The kernel enforces the cap. If the slice overruns it, the OOM killer
    picks a process inside `nm-dphys.slice`: a worker, which the
    coordinator fences, and whose islands move. Never `aarnn-node` or Gail.
  - **Enforced all the time:** only the slice's `MemoryMax=10G`. The role
    checks memory only when a run starts.
  - **Watched by hand** (the hourly check in the schedule): the stop rule.
    If sm01's `MemAvailable` drops below 8 GB, or `aarnn-node` reaches its
    `MemoryHigh`, drain w5 and w6 and stop them.
- **Coordinator settings.**
  - Balanced placement (as in production), real-time mode, 64 ms window,
    fencing on.
  - Ghost removal `auto` on arm64. On amd64, `park` for the first 12 h,
    then `auto` (the amd64 ghost repro passed on 13 December).
  - The host policy disables sm00 and enables sm01 with `max_share: 0.4`.
- **Ports on qc03:** coordinator 47491, status 127.0.0.1:47493, merger
  47492. Workers use 43101-43107.
- **Inventory:** swarmhpc `inventory/webots-dphys-soak`. The role refuses
  sm00 and any AARNN link without `webots_dphys_production_ack`.

### Before the soak (go/no-go)

1. **Reviews.** simulation_environment#13 and swarmhpc#398 are reviewed.
   The soak deploys simulation_environment `55d5de02e464` (the commit the
   images were built from; it has the soak tools). The soak inventory pins
   it as `webots_dphys_source_ref` in `group_vars/all.yml`, so every run of
   the soak, reruns included, deploys the same tree. To deploy another
   commit on the same images, change that pin in a reviewed swarmhpc
   change, never with `-e`. Fetch the commit into the controller's
   checkout first: `git -C ~/Developer/neuralmimicry/simulation_environment
   fetch origin 55d5de02e464dfc42bf9f73a155b9e5d61a5d8c6`.
   - **`55d5de02e464` is not fit for the soak.** Its planned coordinator
     restart SIGKILLs the workers on the world host, and the h 12 worker
     restart freezes the world (both fixed on 13 December, "Status" below).
     Move the pin to a reviewed commit with those fixes. They change only
     `coordinator.py`, the soak tools and the docs, none of the controllers
     compiled into the images, so the images stay as pinned.
2. **Images.** Hosts download no tarball and build nothing. Each pulls its
   CI images by digest (`webots_dphys_images_by_arch` in the role
   defaults: `worker` on worker hosts, `tools` on qc03) from the private
   GHCR package, and the role checks each image's architecture and its
   `tarball-sha256` label against the pinned tarball digests (table under
   "Images"). Check that the digests are still the ones in the job summary
   of `dphys-images` run 49089653363, and that the tarball pins still
   match the release:
   `gh release view nm-r2027a-acoustics-1 --repo neuralmimicry/webots --json assets --jq '.assets[] | [.name, .digest] | @tsv'`.
3. **amd64 image.** Done. CI builds it (`dphys-images.yml`), and its ghost
   repro was SAFE on 13 December (status below). amd64 workers start with
   `park` and switch to `auto` at h 12.
4. **Real-time pacing A/B, R2027a against R2025a.** Done on 13 December,
   on both architectures. The coordinator does not have to compensate for
   overruns (verdict at the end of this step).
   - Why: upstream #6898 replaced the adaptive real-time sleep with a
     fixed `Qt::PreciseTimer` at `basicTimeStep`. That affects real-time
     mode only, which the live world uses; all earlier A/B runs were
     `--mode=fast`.
   - Method: the fast-mode A/B harness, switched to `--mode=realtime`.
     - World: `nao_active` (NAO waving, 8 ms step), 2 CPUs and 4 GB per
       run, 400 s of sim time per run.
     - Four interleaved pairs: A B, B A, A B, B A.
     - A probe supervisor prints the wall and sim clocks every 200 ms of
       sim time.
     - Clock ratio: sim time over wall time, from 20 s to 320 s of sim
       time (5 min).
     - Overrun: at 320 s, `kill -STOP` the run's `webots-bin`, wait 2 s,
       then `kill -CONT`. The deficit is the wall time elapsed since the
       last sample before the stop, minus the sim time elapsed. It is read
       10 s and 60 s after the `kill -CONT`.
     - "Made up" is how much of the stall a run had won back 60 s later,
       measured against its own pace (0 means no catch-up).
   - **arm64, qc05** (Falkor, 64 KiB pages; load average under 1.3):
     - R2025a: the stock aarch64 build from the fast-mode A/B.
     - R2027a: the CI runtime image `sha256:69bc8f2d…`. These were the
       release image's first runs on a 64 KiB-page host.
     - Both ran in podman with keep-id, nice 19, pinned to four idle
       cores. All eight runs exited with status 0.

     | Pair | R2025a ratio | R2027a ratio | R2025a deficit at 10 s / 60 s | R2027a deficit at 10 s / 60 s |
     |---|---|---|---|---|
     | 1 (A B) | 0.9284 | 0.9980 | 2.65 s / 6.27 s | 2.05 s / 2.14 s |
     | 2 (B A) | 0.9279 | 0.9977 | 2.64 s / 6.17 s | 2.02 s / 2.13 s |
     | 3 (A B) | 0.9282 | 0.9979 | 2.72 s / 6.34 s | 2.03 s / 2.11 s |
     | 4 (B A) | 0.9307 | 0.9981 | 2.68 s / 6.14 s | 2.00 s / 2.12 s |
     | mean | 0.929 | 0.998 | 2.67 s / 6.23 s | 2.03 s / 2.13 s |

     Made up by 60 s: R2025a 0.05 s (from -0.02 to 0.16 s), R2027a 0.00 s
     (from -0.02 to 0.03 s).
   - **amd64, sm01** (Xeon E5-2620 v4, 4 KiB pages; a Gail Slurm job
     held CPUs 0-7 and the load average was 10-15 throughout):
     - R2025a: the host's stock R2025a package, run natively in a scope
       capped at 2 CPUs, on its own port.
     - R2027a: the CI runtime image `sha256:6c7b0835…`, in podman as
       container root (keep-id's ownership copy stalled on the busy disk).
     - Both ran at nice 19 and CPU weight 10, pinned to two physical
       cores. All eight runs exited with status 0 and ended with the same
       NAO position as on arm64.

     | Pair | R2025a ratio | R2027a ratio | R2025a deficit at 10 s / 60 s | R2027a deficit at 10 s / 60 s |
     |---|---|---|---|---|
     | 1 (A B) | 0.9248 | 1.0000 | 2.68 s / 6.54 s | 2.00 s / 2.00 s |
     | 2 (B A) | 0.9226 | 1.0000 | 2.75 s / 6.97 s | 2.01 s / 2.01 s |
     | 3 (A B) | 0.9184 | 1.0000 | 2.73 s / 6.71 s | 2.01 s / 2.01 s |
     | 4 (B A) | 0.9161 | 0.9999 | 2.74 s / 6.67 s | 2.00 s / 2.00 s |
     | mean | 0.920 | 1.000 | 2.73 s / 6.72 s | 2.01 s / 2.01 s |

     Made up by 60 s: R2025a 0.07 s (from -0.30 to 0.39 s, noisier under
     the host's load), R2027a 0.01 s (from 0.00 to 0.01 s).
   - **Verdict: no compensation.**
     - Neither engine catches up after an overrun. The 2 s stays as a
       fixed offset between the world clock and the wall clock, so the
       fixed timer loses nothing that R2025a had.
     - R2025a's deficit keeps growing (6.2-6.7 s at 60 s) only because it
       runs 7-8 % slower than real time all the time (0.929 on arm64, 0.920
       on amd64). R2027a holds real time to within 0.2 % on both.
     - In the distributed world, the coordinator's 64 ms window holds
       every worker to the slowest one. An overrun in one worker delays
       the whole world by its length, and the workers do not drift apart.
     - Nothing in the current setup needs the world to track the wall
       clock: R2025a already falls behind it by 7-8 %. If that ever
       matters, it needs a catch-up mode, which neither engine has.
     - The soak's overruns at h 6:40 and h 18:40 check the same thing under
       the coordinator.
     - Capacity: in real-time mode, R2027a runs 7-9 % more steps per
       wall second than R2025a, so a world close to its CPU limit has
       that much less headroom after the switch.
5. **Hosts.**
   - qc03 has no Gail Slurm job for the soak's 25 h. Gail's QLoRA jobs (40
     GiB per node on qc02, qc03, sm00 and sm01) ran back to back from 12
     December, and Slurm does not count the soak's slice. Take qc03 out of
     Slurm for the soak (owner decision; Gail's jobs then run on other
     nodes) or start in a gap between training campaigns. The role's 30
     GiB start-time floor on qc03 refuses to start beside a running job.
   - qc03, qc04 and sm01 each have at least 10 GB free on `/`; the images
     take about 2-4 GB per host.
   - Podman is at least 4.9 (qc04 4.9.3, sm01 5.7.0; qc03 gets Ubuntu
     24.04's 4.9.3 from the role), and `nm-dphys`'s user manager has the
     `cpu` and `memory` controllers delegated (all three hosts delegate
     `cpu memory pids` to `user@`; checked 13 December). The role asserts
     both and stops a run that fails either. Its units use only Quadlet
     keys that Podman 4.9 knows: the rendered units generate with qc04's
     Quadlet (`quadlet -dryrun -user`, 13 December).
   - The role installs packages with `NEEDRESTART_SUSPEND=1`, without
     recommends and with a 300 s dpkg lock timeout. The hosts'
     `/etc/needrestart/conf.d` already keeps needrestart off `aarnn-node`,
     `llama-cpp`, `slurmd`, `ollama` and `tracey`.
   - The controller exports `GITHUB_USER` and a `GITHUB_TOKEN` with
     `read:packages` for the pulls (the gh CLI token lacks the packages
     scope).
   - `squeue -w qc03,qc04,sm01` shows the `mn-*` and `gail-*` schedule.
     Agree the 24 h window: the workers yield by weight, and a host can be
     drained for an `mn-*` job.
6. **sm01.**
   - Gail's owner agrees to the window. sm01 shows at least 30 GB
     available (`free -g`) with Gail's job running, and `aarnn-node` is
     below its `MemoryHigh`
     (`systemctl show aarnn-node -p MemoryCurrent -p MemoryHigh`).
   - The role enforces the 30 GB at the start of every run on sm01
     (`webots_dphys_min_mem_available_gb`, counting what `nm-dphys.slice`
     already holds as available): short of it, the run stops before it
     pulls or starts anything. Wait for memory; do not lower the floor.
     The `aarnn-node` check and the 8 GB stop rule stay manual.
   - After the start, check that qc03 can reach sm01's workers:
     `nc -zv 192.168.1.68 43106` from qc03.
7. **Dry run.** Run `--check --diff` per host first: `--limit qc04`, then
   `qc03`, then `sm01`. On a fresh host the check stops after the
   packages, the user, the subordinate ids and the slice, by design.

### Start (t = 0)

```
cd swarmhpc/swarmhpc/ansible
export ANSIBLE_CONFIG=$PWD/ansible.cfg ANSIBLE_LOG_PATH=/dev/null
export GITHUB_USER=masterkiga GITHUB_TOKEN="$(tr -d '[:space:]' < ~/GitHub-pat)"
/usr/bin/ansible-playbook -i inventory/webots-dphys-soak webots_distributed_physics_site.yml \
  -e webots_dphys_enable=true
```

Every run of the soak, reruns included, needs both
`-i inventory/webots-dphys-soak` and `-e webots_dphys_enable=true`.
Without the inventory it runs against the default inventory and the
production topology. Without the flag the role takes its disable path and
stops the units. The source ref comes from the soak inventory's pin (step
1), never from `-e`.

- **First run.** It pulls the images by digest (about 1-2 GB per host) and
  copies the controllers out of the worker image. Then it starts the units:
  the coordinator and the merger, then w0-w4 on qc03 and w5-w6 on sm01
  (qc04 left the soak: its Gail advisor model and AARNN worker left too
  little room, swarmhpc#401 and #405). Before any unit starts, each host gets the role's
  nftables guard (table `inet nm_dphys`, swarmhpc#403): the coordinator,
  merger and worker W3D ports are reachable only from the topology hosts
  and loopback.
  Each worker calibrates its host first, which takes about a minute.
- **t = 0** is when `curl -s http://127.0.0.1:47493/status` on qc03 shows
  all seven workers `alive` and `reported`.
- **Start the driver** on qc03, in tmux, as the operator:
  `scripts/dphys/soak_driver.sh --hours 24` from the deployed project
  directory (`/var/lib/nm-dphys/projects/<project>/`). Try `--dry-run`
  first.

### Schedule

`soak_driver.sh` runs everything below except the hourly checks and the
ghost-removal switch. It logs each perturbation to
`~/dphys-soak/perturbations.jsonl`, after a `start` record that marks the
soak's t = 0. A failed `curl`, `systemctl`, `podman` or `kill` (the
coordinator restarting, say) is logged as `driver_error` and the soak goes
on; only Ctrl-C stops the driver. A stall whose Webots PID `/status` does
not give is a `driver_error` too (`--stall-at` sets its minutes).

Run every `sudo -u nm-dphys ... podman` from `/`, as the driver now does
and as the hourly commands below do with `cd /`. Rootless podman changes
to the caller's working directory first and fails ("cannot chdir to
/home/<operator>/...: Permission denied") when the service user cannot
enter it. In the 14 December soak that stopped the h 12:45 kill and every
hourly view check and `podman stats` (24 empty view files); `systemctl`
does not change directory, so the coordinator restarts ran.

| When | Action | Exercises |
|---|---|---|
| every 30 min | drain the next worker in w3, w5, w1, w4, w6, w2 for 10 min (`POST /drain`), then undrain | handoffs both ways between architectures; swap handoffs, and import for the worm |
| every 2 h at +15 min (12 times) | `systemctl --user restart nm-dphys-coordinator` as `nm-dphys` (SIGTERM, lease hold) | coordinator restart without a world restart |
| h 12:45 | `podman kill --signal KILL nm-dphys-coordinator` as `nm-dphys` | crash path: fencing, restore from the state file, adoption |
| h 6:40 and h 18:40 | stop w3's Webots for 2 s (`kill -STOP`, `kill -CONT`) | overrun behaviour under the coordinator |
| hourly at :50 | on qc03, in the merger's container (it has the `websockets` the checker needs), from `/`: `out=~/dphys-soak/views/$(date +%H%M).json; (cd / && sudo -u nm-dphys env XDG_RUNTIME_DIR=/run/user/$(id -u nm-dphys) podman exec nm-dphys-merger python3 /opt/nm-dphys/project/scripts/dphys/check_merged_view.py ws://127.0.0.1:47492 60) > "$out" 2> "${out%.json}.err"`. The redirections are the operator's, so `~` is the operator's home; an empty file or a non-empty `.err` is a failed check (the summary counts it) | ghosts, avatars shown twice, unknown update ids |
| hourly | `(cd / && sudo -u nm-dphys env XDG_RUNTIME_DIR=/run/user/$(id -u nm-dphys) podman stats --no-stream)` on each host, plus `free -m` and `uptime`; on sm01 also `systemctl show aarnn-node -p MemoryCurrent` and `squeue -w sm01` | memory growth, host load, the stop rule on sm01 |
| h 12 | the amd64 repro was SAFE (13 December), so rerun the play on sm01 with ghost removal on for amd64, from `swarmhpc/ansible` with the environment of the start (`ANSIBLE_CONFIG`, `ANSIBLE_LOG_PATH`): `/usr/bin/ansible-playbook -i inventory/webots-dphys-soak webots_distributed_physics_site.yml --limit sm01 -e webots_dphys_enable=true -e webots_dphys_restart=true -e '{"webots_dphys_ghost_removal": {"aarch64": "auto", "x86_64": "auto"}}'`. It drains, restarts and undrains w5, then w6. It pulls nothing, so it needs no registry credential; it uses the pinned source ref; sm01's memory guard applies (30 GiB, the workers' slice counted as available). Log it first, from the deployed project directory on qc03: `scripts/dphys/soak_driver.sh --note worker_restart w5 --window-s 3600` and `... --note worker_restart w6 --window-s 3600`. w6 restarts only after w5 has drained, restarted and rejoined, so its fence and new Webots PID can come well past the default 10 min; the hour covers both workers even if every wait in the play runs to its timeout (about 46 min). Without those records the summary fails the two workers' fences and new Webots PIDs. Each restarted worker starts its clock at 0 and joins with a clock offset (`clock_align` events; "World clock and worker clocks" above); the world does not wait for it | ghost removal on amd64; a fresh worker joining a running world |

The driver never starts a drain within 5 min of a coordinator restart, nor
in the hour after the kill. It undrains on exit. A failed undrain is tried
5 times, 2, 4, 8 and 16 s apart; if every try fails it logs a
`driver_error` and tries again on the next pass, and starts no restart,
kill or drain while the worker stays drained.

### What to measure

At the end, copy `/var/lib/nm-dphys/state/events.jsonl` and the driver's
log from qc03, then run:

```
python3 scripts/dphys/soak_summary.py --events events.jsonl \
  --perturbations perturbations.jsonl --views views/
```

It prints the metrics and a verdict per criterion. It exits 0 only when
every criterion passes.

- Both logs are appended across runs. Only events and perturbations from
  the driver's last `start` record on count; `--since` and `--until`
  (epoch seconds or ISO 8601 UTC) set another window. The view checks have
  no time, so give each soak a fresh `views/` directory.
- A line torn by the SIGKILL is skipped and counted (`skipped_lines`).

- **Pace.**
  - World pace from the coordinator's reports (every 5 s): median, 5th
    percentile and hourly means.
  - The share of reports at 0.9 or above, leaving out the 60 s after each
    perturbation.
  - Per-worker pace and step times, in the same reports.
- **Handoffs.**
  - Completed and aborted, by architecture pair and by body kind (NAO,
    worm, prop).
  - Wall times (median and p95).
- **Ghosts.**
  - From the merged-view checks: ghost nodes, a robot shown twice, and
    unknown update ids.
  - From the coordinator: `duplicate_body` events, grouped into episodes
    per worker and body (`duplicate_episodes`, with durations).
  - A view file that is empty, not JSON, or has no model is a failed check
    (`views.invalid`), not a crash.
- **Coordinator restarts.**
  - Planned (with an `exit_hold`) against unplanned.
  - The world pause, from the hold to the first report with a moving
    clock.
  - Whether any worker's Webots PID changed across a planned restart.
- **Overruns.** The clock deficit 10 s and 60 s after each 2 s stall,
  compared with the A/B in step 4. A stall the driver did not log fails
  `stalls_recorded` (`--expected-stalls`, 2).
- **Driver errors.** Every `driver_error` record, listed; any fails
  `driver_clean`, because the perturbation it stood for did not happen.
- **Also:**
  - fences (reason and method), Webots restarts and lost bodies, each
    marked expected or not (see the fencing criterion);
  - aborted handoffs, with their reasons;
  - adoption timeouts;
  - worker memory per hour from `podman stats`;
  - host load;
  - any `mn-*` or `gail-*` job that ran beside the soak, and its wall time
    against its usual.

### Pass criteria

| Criterion | Pass |
|---|---|
| duration | at least 22 h of coordinator events |
| pace | median world pace at least 0.98; at least 95 % of reports at 0.9 or above outside the 60 s after a perturbation; every full hour's mean at least 0.9 (an hour without a report fails) |
| handoffs | at least 50 arm64-to-amd64 and 50 amd64-to-arm64; at least 3 worm handoffs (export/import); aborts at most 2 %; p95 wall time at most 2 s |
| ghosts | no ghost node and no robot shown twice in any hourly view check, and no view file empty, unreadable or without a model; no `duplicate_body` event |
| coordinator restarts | at least 10 planned restarts. In each, no worker's Webots restarts (same PIDs), the `exit_hold` lists no handoff in flight, and the world pauses at most 30 s. The only unplanned restart is the deliberate kill, after which every body is hosted again (all in one report's owners) within 10 min |
| fencing | fences, Webots restarts (a new Webots PID) and lost bodies (`body_lost`) only within 10 min of the deliberate kill or of a logged restart of that worker (h 12; or within the note's `--window-s`); no adoption timeout |
| memory | each worker's memory at h 23 within 20 % of h 2, and below its 3 GB cap |
| neighbours | no `mn-*` or `gail-*` job on qc03, qc04 or sm01 slower than usual by more than its normal spread; sm01's stop rule never fired; `aarnn-node` on sm01 never reached its `MemoryHigh` |
| overruns | both stalls recorded (`stalls_recorded`); their deficits recorded, not pass or fail. If R2027a never catches up after a stall while R2025a does, decide before the cut-over whether the coordinator should compensate (for example by pacing the window to wall time) |
| driver | no `driver_error` in the perturbation log (`driver_clean`); a kill that was due but left no unplanned restart fails `bodies_hosted_after_kill` too |

A failed criterion stops the cut-over. Fix it, then run the soak again.

### Stop and clean up

1. Stop the driver with Ctrl-C (it undrains).
2. Rerun the play with the soak inventory and the flag off:
   `/usr/bin/ansible-playbook -i inventory/webots-dphys-soak webots_distributed_physics_site.yml -e webots_dphys_enable=false`.
   It stops the workers, the merger and the coordinator, in that order,
   removes the units, checks that no `nm-dphys-*` container is left (the
   run fails if one is), deletes any registry auth file and removes the
   role's UFW rules (every rule whose comment starts with `nm-dphys`).
   Images, projects and state stay for the analysis and for
   `merge_checkpoints.py`. So do the `nm-dphys` user, its linger, the slice
   and its drop-ins.
3. Images stay on qc03, qc04 and sm01 for a rerun or the cut-over. When
   they are no longer needed, remove them as `nm-dphys`:
   `podman rmi ghcr.io/neuralmimicry/webots-nm-runtime@sha256:<digest>`
   (worker images on every worker host; the tools image only on qc03).

## Status after phase 2, and what is still blocked

- **Code (simulation_environment#13):**
  - the lease hold;
  - `merge_checkpoints.py`, with CI loading a merged rollback world;
  - `make_trial_config.py --layout/--extra/--exclude`;
  - the `tools` image target;
  - `soak_driver.sh` and `soak_summary.py`.

  The 13 December fixes after an independent review (branch
  `fix/dphys-soak-blockers`): no fencing on a planned exit, per-worker
  clock offsets, aborted handoffs, unclaimed bodies on resume, kill-target
  checks, and the stricter summary and tolerant driver. After a second
  review: the owner map follows the workers' reports (`body_found`,
  `duplicate_adopt`), restart notes carry their own window, and the
  driver retries a failed undrain. 127 unit tests pass.
- **Fork release:** neuralmimicry/webots `nm-r2027a-acoustics-1` (merge
  commit 2ee9256c, release run 48983263487). `dphys-images.yml` builds the
  images from its x86_64 and aarch64 tarballs, and swarmhpc#398 pins the
  resulting digests. swarmhpc#397 pins its Ubuntu 26.04 tarball for sm00's
  shared world, but still selects R2025a there: the sm00 cut-over is a
  separate, announced step.
- **Role (swarmhpc#398, draft):** written and tested on the controller.
  `--check` runs on qc04 and sm01 changed nothing. Its rendered units
  generate with Podman 4.9.3's Quadlet on qc04 (`quadlet -dryrun -user`
  on copies in a temporary directory, 13 December; the earlier
  `StopTimeout` units did not). Not run against any host.
- **arm64:** CI builds the image from the release tarball
  (`dphys-images.yml`), with the 64 KiB-page load check. Phase 1's image
  `5963c45b5ae9`, built on qc04 from a CI-run artifact of the fork, passed
  the ghost repro twice on qc04 (64k pages), calibration 1.63 under qc04's
  load. The release runtime image ran on qc05 (64 KiB pages) in the
  real-time A/B on 13 December: four 400 s runs, all with exit status 0.
  It has not run on qc03 or qc04 yet. qc03 gets podman from the role.
- **amd64:** CI builds the image (`dphys-images.yml`). The ghost repro on
  its runtime image was SAFE on 13 December:

  ```bash
  NM_GHOST_REPRO_CYCLES=200 systemd-run --user --scope -p MemoryMax=8G nice -n 10 \
    scripts/dphys/ghost_repro/run_repro.sh \
    --image ghcr.io/neuralmimicry/webots-nm-runtime@sha256:6c7b08358a5a0aa1dfa9dfd71c9d80375f43804e38339b0dd8b9a7e88c6ceeeb \
    --out <dir>/repro-amd64
  ```

  - Where: the operator's laptop (amd64, 4 KiB pages), as the only heavy
    job. Its rootless podman networking needed `netns = "host"` in a
    `CONTAINERS_CONF_OVERRIDE` file.
  - Image: the runtime image built by CI at `55d5de02e464` from the
    `nm-r2027a-acoustics-1` x86_64 tarball (`270a0877…`), the same
    Webots as the worker image the role pins.
  - Result: SAFE, Webots exit status 0. All five variants completed
    200 cycles each: 1,000 cycles in 82 s, container start included.
  - The second supervisor set 48,122 fields through 466 handles. 42
    times, a node it had found by DEF was deleted before it read the
    node's field, and R2027a returned no field each time (arm64 on qc04:
    48,324 fields, 536 handles, 34 times).
  - `webots.log` has 13 `wb_supervisor_node_get_id()` errors for removed
    nodes, which are API errors returned to the controller, and no crash.

  amd64 workers start the soak with `park` and switch to `auto` at h 12.
  Calibration on the real amd64 hosts waits for the soak.
- **Pacing:** Real-time pacing A/B done on 13 December on arm64 (qc05) and
  amd64 (sm01), four interleaved pairs each. R2027a's fixed timer holds
  real time (ratio 0.998 and 1.000); R2025a runs 7-8 % slow (0.929 and
  0.920). Neither catches up after a 2 s overrun, so the coordinator
  needs no compensation (go/no-go item 4).
- **Blocked or open:**
  - R2027a per-body costs on both architectures;
  - the soak itself, which needs a 24 h window on qc03, qc04 and sm01.
    Gail's owner agreed on 13 December to sm01 for the soak, after the
    rotation windows; the window itself is still to be set;
  - the cut-over change to the role, remote ssh fencing, the state-file
    backup timer and the Slurm memory reservation;
  - a quiet window of about 1 h for the cut-over.
