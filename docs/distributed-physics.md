# Distributed physics for the shared Webots world

Status: design and prototype, December 2026. Nothing here is deployed. The
production world (`nm-webots-shared-world` on sm00) is unchanged.

## Summary

One shared Webots world currently runs all of its physics on one core. This
document explains where that limit comes from and chooses a design that
spreads the physics of one coherent world over several hosts. It also covers
the prototype built on test hosts and a production rollout plan.

The choice is a hybrid of spatial regions and interaction groups: **replicated
scenery, partitioned authority**.

- Every physics worker is an ordinary Webots instance. All workers load the
  same world file, so the static scenery has the same node IDs everywhere.
- Each robot or loose prop is simulated by exactly one worker. The other
  workers show it as a ghost.
- The world is cut into region cells, and each cell is assigned to a worker.
  Bodies within contact range of each other form an interaction group, and a
  group always lives in one worker, so contact between bodies in a group is
  solved exactly. This covers two NAOs meeting, or a NAO and a ball.
- A body that crosses into a cell owned by another worker is handed over. The
  handover is a node export at a common sim time: pose, hidden joint
  positions and body velocities. The receiving worker imports the node.
- A coordinator keeps every worker inside a small clock window, so the world
  has one clock.
- A W3D merger composes the workers' streams into one scene for the existing
  web viewer.

The design assumes two of the fleet-pace prototypes:
- (a), channel-only fly outputs;
- (d), range sensors at 32 ms.

It does not assume (b), the 16 ms step. It supports a step per region once
that step passes QA. See
[Assumed physics cost](#assumed-physics-cost-fleet-pace-prototypes).

The prototype needs no change to the Webots core. The Webots changes listed
below improve ghost fidelity and per-island cost, but none of them is a
prerequisite.

The measured results are in [Prototype results](#prototype-results). In
short:
- one world ran split over sm01 and a second host;
- robots and toys crossed regions and hosts with their posture and
  velocities;
- two NAOs that met were moved into one worker, and their contact was
  solved exactly;
- a killed worker's robots came back on a live worker from a checkpoint;
- each handoff pauses the world for about 1-3.5 s today, which is the main
  gap;
- distribution scales the fleet until each worker holds one expensive body;
- beyond that, the pace is bounded by the single most expensive island,
  which today is one Drosophila (about 0.4x real time on one sm01 core);
- distribution cannot split one articulated body, so that bound needs a
  cheaper fly model or a faster solver, as covered under
  [Webots changes](#webots-changes).

## Where the single-core limit comes from

References are to Webots R2025a (`github.com/cyberbotics/webots`, tag
`R2025a`).

### 1. The step loop is serial

`WbSimulationWorld::step()` runs once per `basicTimeStep` on the main (Qt)
thread (`src/webots/engine/WbSimulationWorld.cpp:181-292`). In order, it:

1. processes every robot's queued requests (lines 229-232);
2. runs `prePhysicsStep` on every top-level Solid (235-237);
3. runs collision detection and the ODE step in `mCluster->step()` (249);
4. runs `postPhysicsStep` on every Solid, which writes the new poses back
   into the scene tree (264-265);
5. renders every enabled camera of every robot whose controller has started
   (281-286).

`WbControlledWorld::step()` (`src/webots/control/WbControlledWorld.cpp:196-286`)
wraps this. It waits until every synchronous controller has answered
(`needToWait`, 288-306) before it calls the simulation step.

### 2. Physics multi-threading is off unless a preference is set

`WorldInfo.optimalThreadCount` is only an upper bound. The thread count is

```cpp
qMin(WbPreferences::instance()->value("General/numberOfThreads", 1).toInt(),
     WbWorld::instance()->optimalThreadCount());
```

(`WbSimulationWorld.cpp:361-365`). The user preference defaults to 1, so on
a headless server raising `optimalThreadCount` alone changes nothing.
`WbWorldInfo.cpp:233-251` only warns about this when the field is edited
live. That explains the earlier observation that "4 physics threads gave no
gain".

### 3. Even when enabled, ODE multi-threading cannot split our hot spots

Cyberbotics' ODE fork has a multi-threaded mode
(`src/ode/ode/src/ode_MT/`). It does the following:

- **Clusters bodies on a coarse spatial grid.** The grid step is the largest
  world extent divided by `gridsize = 5`
  (`clustering/cluster.cpp:467-475, 1902`). Our ground is 20 m, so the cells
  are 4 m. The whole NAO pen, with both NAOs and every toy, is one cluster.
- **Steps each cluster with the normal step function on a thread.**
  `clusterLCP`, `ode_MT.cpp:123-143`. Clusters go to threads by geom count
  (`findLeastLoadedThread`, 40-53, and `clusterChangeCallback`, 69-92).
- **Throws the clustering away whenever any body or geom is created, removed
  or added to a space** (`dBodyCreate_MT` ... `dSpaceAdd_MT`,
  `ode_MT.cpp:424-485`), and then rebuilds it.
- **Is not deterministic** (the `WbWorldInfo` warning, line 237).

A single articulated body is one island. No amount of threading speeds up
one island.

### 4. The solver is the exact O(n³) LCP, per island

`WbSimulationCluster::step()` calls
`dWorldStepAndSpaceCollide(..., &dWorldStep, ...)`
(`src/webots/engine/WbSimulationCluster.cpp:109-137`). That is ODE's
big-matrix Dantzig solver, not the iterative `dWorldQuickStep`
(`src/ode/ode/src/ode.cpp:1767-1789`). Webots' own comment at line 51-53
says the step time "scales with the cube of the number of joints".
Islands are solved one after another in `dxProcessIslands`
(`src/ode/ode/src/util.cpp:533`). Two consequences:

- A fly is an articulated body of dozens of tiny links, and it is the most
  expensive island in the world, even at 8 ms.
- Two NAOs in contact form one island with twice the constraint rows, which
  costs about eight times one NAO.

The root collision space is a simple O(n²) space
(`src/webots/ode/WbOdeContext.cpp:28`), but the empty world measures at 86x
real time, so collision against the scenery is not the cost.

### 5. Measured: the cost is a few heavy islands

Measurements on sm01 (Xeon E5-2620 v4, 2.1 GHz):
- headless Webots, `--mode=fast`, the fleet world at 8 ms;
- each robot on the synthetic motor load described below;
- no cameras enabled.

| Bodies simulated | Speed factor | Wall time per 8 ms step |
|---|---:|---:|
| none (scenery only) | 86x | 0.09 ms |
| one NAO | 1.8x | 4.4 ms |
| one Drosophila (BANC) | 0.40x | 20 ms |
| whole fleet (2 NAO, 2 fly, worm, fish, 10 toys) | 0.145x | 55 ms |

The two flies are about 73% of the fleet's cost.

**Conclusion.** The limit is the serial per-island solve inside one serial
step loop. To scale with bodies, independent islands have to run in
different processes. The floor of a distributed world's step time is then
the step time of its heaviest island.

## Prior art

- **Spatial decomposition with ghosts.** Molecular dynamics codes (LAMMPS)
  and granular codes (Project Chrono's `ChSystemDistributed`) do this:
  - each rank owns a sub-domain;
  - bodies near a boundary are copied to the neighbouring rank as ghost
    (shared) bodies;
  - bodies migrate when they cross.

  These codes run in lockstep over MPI, with a halo exchange every step.
  That suits many small, loosely coupled particles. It does not suit a few
  stiff articulated robots, where an exact contact needs the whole island in
  one solver.
- **Distributed robot simulation.** Gazebo (gz-sim) has a primary and
  several secondaries:
  - performers (robots) are assigned to secondaries;
  - the primary syncs their state every step in lockstep;
  - performers in different secondaries do not interact physically.

  This is the closest robotics precedent. It also shows the cost of
  per-step lockstep over a network.
- **Authority and replication.** This is the model of game-server
  replication (SpatialOS workers and Unreal's multi-server replication):
  - every server holds a replica of every actor;
  - exactly one server has authority over an actor and simulates it;
  - authority is handed over at boundaries;
  - the other servers show proxies.

  It is the model chosen here.
- **Island-level parallelism.** Bullet's `btSimulationIslandManagerMt`,
  PhysX and Box2D v3 parallelise inside one process, as Webots' `ode_MT`
  does. This works only while islands stay separate, and it is bounded by
  the largest island.
- **Clock coupling.** Parallel discrete-event simulation uses conservative
  time windows (bounded lag). Every process may run ahead of the slowest by
  at most a window W. If bodies in different processes never share an
  island, W can be several physics steps.

**LAN budget.** A LAN round trip between our hosts is about 0.1-0.3 ms.
Strict per-step lockstep at 8 ms would spend 2-4% of every step on the
network, and it would tie every worker to the slowest one in every step. A
bounded window removes the per-step round trip, and the design below only
exchanges state every 32 ms.

## Options evaluated

| | (a) Spatial region sharding | (b) Networked island solving in one Webots | (c) Hybrid: regions plus interaction groups |
|---|---|---|---|
| Scaling with bodies and hosts | Linear while regions hold similar load; a region with two interacting heavy bodies is a hot spot | Bounded by the serial main loop (controllers, pre/post physics, cameras) that stays on one core | Linear until each worker holds one interaction group; then bounded by the heaviest group |
| Real-time pace | Good inside a region; boundary contact needs ghost exchange every step | Every step waits for the slowest remote island plus a LAN round trip | Good; no per-step network wait (32 ms state, bounded window) |
| Determinism | Lost at boundaries (ghost lag) | Possible with ordered reduction, but Webots MT is already non-deterministic | Exact inside each group; across groups only sensing is approximate (ghosts), never contact |
| Fidelity at boundaries | Contact across a boundary is one-way (ghost pushes, is not pushed) and one exchange late | Exact | Exact: bodies that can touch are in one solver by construction |
| Webots code changes | Large if ghosts must collide exactly (kinematic proxies) | Very large: ODE island extraction, remote ODE workers, Webots joint and contact state | None for the prototype; small optional ones for exact ghosts |
| Controllers | Restart or reconnect on every crossing | Unchanged | Restart only when the body changes worker (crossing an owned cell edge, or joining a group) |
| Merged view | Stream merger | Unchanged | Stream merger |
| Failure of a worker | Its region is gone until restarted | The whole world stalls | Its bodies are re-adopted elsewhere from a checkpoint up to 1 s old; nobody else stops |

**Choice: (c).**
- (b) cannot beat the serial main loop, and every remote island adds a round
  trip to every step.
- (a) breaks exactly the case the user cares about, two NAOs pushing each
  other across a boundary, unless contacts are exchanged every step.
- (c) keeps (a)'s scaling. It solves contact exactly by moving bodies that
  can touch into one solver before they touch. Its worst case is a cluster
  of interacting bodies that is too heavy for one core. That limit is
  physics, not the design: one island is one solve.

## Design

### Components

| Component | Where | What it does |
|---|---|---|
| Physics worker | One headless Webots per worker (`--batch --no-rendering --stream=w3d`), on any host with Webots | Loads the shared world, simulates the entities it owns, runs their controllers |
| Worker agent `nm_dphys_worker` | Supervisor controller in every worker (`webots_world/controllers/nm_dphys_worker/`) | Reports owned state, applies the clock gate, exports and imports entities, shows ghosts |
| Coordinator | One small process (`scripts/dphys/coordinator.py`) | Authority map, cells, interaction groups, handoffs, clock window, checkpoints, failure recovery |
| W3D merger | One process in front of the webots service (`scripts/dphys/w3d_merger.py`) | One W3D stream of the whole world, built from all workers |
| World host | Worker 0 | Also runs the ecology supervisor (NPCs, light cycle, snapshots); its scenery is the merged view's scenery |

### Entities and placement

An entity is a top-level robot (`name "AARNN_*"`) or a loose prop (the play
area's balls, blocks, crate, skittle, roller, gate and rover, by DEF). The
habitats, the NPC wildlife driven by the ecology supervisor, the lights,
pads and dock are scenery. They are replicated in every worker and never
move between workers.

Placement rules, evaluated by the coordinator every 20 ms:

1. **Cells.** The ground is divided into named rectangles that follow the
   habitats (`scripts/dphys/make_trial_config.py`). The NAO pen is split
   west and east so the two NAOs can run on different workers while they
   are apart. Each cell is assigned to one worker. A body standing alone
   belongs to its cell's worker. It moves only once it is 0.25 m inside the
   new cell, so a body on an edge does not bounce between workers.
2. **Interaction groups.** Two entities closer than their pair's merge
   radius are in one group:
   - NAO-NAO: 1.2 m (contact begins at about 0.6 m);
   - fly: 0.3 m;
   - NAO-toy: 0.6 m;
   - toy-toy: 0.25 m.

   A group always lives in one worker: the one already holding most of it,
   with ties going to the less loaded worker. Members already in the same
   worker split only beyond 1.33x the radius, which is the hysteresis. A
   group ignores cells, so two NAOs playing on a cell edge stay together.
3. **Time step.** A worker has one `basicTimeStep`. A group that contains a
   fly needs 8 ms. A NAO-only worker can run at 16 ms. A group moves only
   to workers whose step it can use. In the prototype this is set by cell
   assignment; in production the coordinator checks it.

### Handoff protocol

The coordinator decides to move entity E from worker A to worker B:

1. It picks a common sim time T: the next multiple of
   `max(32 ms, lcm(step_A, step_B))` after both workers' clocks. It holds
   both workers at T by lowering their gates.
2. When both report `t >= T`, it sends `release E` to A. A calls
   `wb_supervisor_node_export_string`. For a PROTO instance this writes
   every hidden kinematic field: `translation_i`, `rotation_i`,
   `position_i_j` (joint angles), `linearVelocity_i` and
   `angularVelocity_i` (`WbGroup::writeParameters`,
   `src/webots/nodes/WbGroup.cpp:412-475`; called from
   `WbSupervisorUtilities.cpp:1155-1162`). A then removes the node and
   returns the string.
3. The coordinator sends `adopt E` with the string to B. B calls
   `wb_supervisor_field_import_mf_node_from_string` on the root
   `children`. The robot PROTOs are declared `IMPORTABLE EXTERNPROTO` in
   the world for this (`WbProtoManager.cpp:107-130`). B removes its ghost
   of E.
4. B's Webots starts E's controller, because its `controller` field is
   kept. The gates are released.

What carries over is exact posture, root pose and every body's velocity, at
the same sim time. Two things do not carry over:
- the controller process restarts;
- per-motor targets start from the posture until the controller commands
  them.

The existing controllers already survive a restart:
- each process takes a fresh `session_id`;
- frame sequences and timestamps derive from the shared world clock;
- the brain lives in the AARNN engine, not in the controller.

Short-term controller state, such as the NAO safety state or the motor hold,
can ride along in the robot's `customData`, which is exported with the
node.

The prototype logs every handoff with the export and import times, the
total wall time, and the pose and velocity on both sides. The handoff
numbers are in [Prototype results](#prototype-results).

### Ghosts

A worker shows every robot it does not own as a ghost avatar:
- a static capsule Solid with a bounding object, at the owner's last
  reported pose;
- updated every 64 ms of wall time.

Sonars, distance sensors and cameras therefore still see the other robots.
Ghosts never take part in contact that matters, because any two bodies that
could touch are in one group and therefore in one worker. Avatars are named
`NM_GHOST_*`, and the merger drops them from the merged view.

Ghosts are never removed. When a worker adopts an entity, or the entity
leaves its view, the worker parks the ghost 100 m below the floor and
reuses it later. Removing a runtime-imported ghost Solid crashed stock
R2025a on the next step every time; see
[Handoffs, contact and failure](#handoffs-contact-and-failure). The worker
also applies at most one scene-tree import per simulation step, and it
reads a new node only after a step.

The exact ghost (Webots change 1 below) would replace the capsule with a
kinematic copy of the real body. That copy would be posed every exchange and
would push, but not be pushed by, local bodies. ODE in Webots already has
`dBodySetKinematic` (`src/ode/ode/src/ode.cpp:823`).

### Clock

Every worker reports its sim time every agent step (32 ms). The coordinator
gives each worker a gate of `min(t of live workers) + W`, with W = 64 ms,
and pushes new gates as soon as a state message arrives. A worker that
reaches its gate blocks in its agent's step loop. The agent is a
synchronous supervisor, so Webots waits.

The result is one world clock that skews by at most W between workers, with
no per-step network round trip. The world's pace is the pace of its slowest
worker, and that worker never waits.

If a worker hears nothing from the coordinator for 2 s, it releases its own
gate and runs free, so a dead coordinator never stalls the world. A worker
silent for 3 s drops out of the window.

### Merged stream

The merger connects to every worker's W3D server and subscribes with
`w3d;broadcast`. It serves browsers, and the webots service proxy, on one
port, exactly as one Webots would:
- a WebSocket on `/`;
- HTTP GET for assets, proxied to the world host.

Composition:
- **Scenery.** Static scenery, NPCs, lights and labels come from the world
  host's stream (worker 0). Their node IDs are the same in every worker.
- **Entities.** Each robot and prop comes from the worker that owns it. That
  worker's node IDs are renumbered into its own range: worker k adds
  k × 1,000,000. A handed-over robot leaves as a `delete:` from A and
  arrives as a `node:` from B under new IDs, so IDs never collide.
- **Updates.** An update from worker k passes only if its ID belongs to an
  entity k owns, or to scenery when k is 0.
- **Late joiners.** A field cache lets a viewer that connects late start
  from the current state.

The merger is read-only. It drops `pause`, `step`, `reset`, `load:`,
`real-time:`, `fast:` and robot-window messages, so no viewer can control
the shared world. This also closes the frozen-world failure seen on
6 December. A viewer that subscribes with plain `w3d` sets the server's
pause timeout to 0 (`WbW3dStreamingServer.cpp:73-83`), and Webots then
pauses the whole simulation at the next update package
(`WbTcpServer.cpp:627-638`) unless the viewer keeps sending `real-time:-1`.

### Controllers and the AARNN path

Controllers stay normal Webots controllers, started by the owning worker
with the same environment as today:
- the binding and fleet configuration;
- the token file;
- the AARNN API base.

`nm_api_robot_controller`, the play-area logic and the keepalive need no
change to run inside a worker.

Two parts need work for production:
- **The ecology supervisor runs on the world host only.** It must become
  ownership-aware: it moves NPCs and scenery only, and it touches robots and
  toys only through the coordinator, for example to right a fallen NAO that
  another worker owns.
- **The keepalive's job moves to the merger.** The keepalive sends
  `real-time:-1` to port 1234. With the merger in front there is no viewer
  pause to undo. It stays in place as a guard on each worker.

An extern TCP controller (`webots-controller --protocol=tcp`) would also
work. A launcher would reconnect it to the new owner after a handoff. That
is useful when a controller must run on a different host from its body. It
is not needed: the local IPC path is faster, and it keeps camera images in
shared memory.

### Failure handling

| Failure | Effect | Handling |
|---|---|---|
| A worker dies or hangs | Its entities stop updating | The coordinator marks it dead after 3 s, drops it from the clock window, and re-adopts its entities on the least-loaded live workers from the last checkpoint (every 1 s) |
| The coordinator dies | No handoffs, no gates | Workers release their gates after 2 s and run free; entities stay where they are; the merged view keeps streaming. On restart, workers reconnect and the coordinator rebuilds ownership from their reports |
| The merger dies | The viewer loses the stream | No effect on physics; systemd restarts it; viewers reconnect |
| A handoff fails mid-way (export or import error, either worker dies) | The entity is in neither worker, or in one | Aborted handoffs release the holds; the exported string is kept as a checkpoint and re-adopted |
| Split brain (two workers report the same entity) | The merger would show two | The merger keeps one owner per entity and logs it; the coordinator is the only writer of ownership |
| A slow worker | The whole world slows to its pace | The coordinator reports per-worker pace; the autoscaler adds a worker and moves cells (see the rollout plan) |
| AARNN API outage | Unchanged from today | The controllers' existing parked-session and backoff rules apply in every worker |

### Webots changes

The prototype runs on stock Webots R2025a. These changes would go on a
feature branch of a `neuralmimicry/webots` fork, keeping upstream's
Apache-2.0 licence and attribution. They are listed in order of value.

1. **Exact kinematic ghosts.** Add two supervisor calls:
   - `wb_supervisor_node_get_body_states(node)`, which returns position,
     quaternion, and linear and angular velocity for every ODE body in the
     subtree in a fixed order;
   - `wb_supervisor_node_set_body_states(node, states, kinematic)`, which
     applies them with `dBodySetKinematic`/`dBodySetDynamic` and seeds motor
     targets from the current joint positions.

   With these calls, a ghost is the real robot made kinematic, and a
   handoff becomes a flag flip with no node creation. About 300 lines in
   `WbSupervisorUtilities`, `WbSolid` and the controller library.
2. **Solver choice per world.** Add a `WorldInfo` field selecting
   `dWorldQuickStep` with an iteration count. Today Webots always uses
   `dWorldStep`, which is O(n³) per island
   (`WbSimulationCluster.cpp:114-115`). The fly island bounds the
   distributed pace, and this is the only change that shortens one island.
   It trades exactness for speed. Gazebo uses ODE quickstep by default, but
   for our articulated flies it needs a fidelity check against `dWorldStep`
   before use.
3. **Viewer pause.** Make `w3d` without `;broadcast` stop pausing the
   simulation in `--batch` streaming, or add a flag for this. The merger
   already avoids it.
4. **aarch64 Linux build.** `dependencies/Makefile.linux` downloads x86-only
   prebuilt Qt, OIS, assimp and pico. On aarch64 the build has to use the
   distribution's Qt 6 and locally built OIS and pico. See the aarch64
   section below.
5. **Thread count from the command line.** The
   `General/numberOfThreads` preference is only reachable through the
   preferences file. It is not needed by this design.
6. **Removing a runtime-imported Solid crashes.** Reproduce the
   ghost-removal segfault (see
   [Handoffs, contact and failure](#handoffs-contact-and-failure)) under a
   debug build, fix it, and offer the fix upstream. The prototype avoids it
   by parking ghosts.

### Assumed physics cost (fleet-pace prototypes)

The fleet pace work on `feat/webots-fleet-pace` (`docs/webots-fleet-pace.md`)
profiled where a single instance spends its physics time. It prototyped
three cheaper settings:

| Label | Change |
|---|---|
| (a) | Fly outputs channel-only, mass folded into the thorax |
| (b) | 16 ms basic step |
| (d) | Range sensors sampled every 32 ms |

That work is the single-host baseline here. It was not repeated. Its
numbers come from a loaded laptop, so its ratios transfer better than its
absolute speeds.

| Setting | Two NAOs | Fly alone | Whole fleet, one instance |
|---|---:|---:|---:|
| Base, 8 ms | 0.56-0.85x | 0.28x | 0.075-0.095x |
| (a)+(b)+(d) | 1.58x | 1.60x | 0.61x |

Distribution and those settings compose, because they work on different
things:
- (a), (b) and (d) make each island cheaper;
- distribution spreads the islands over cores and hosts.

A distributed world runs at the pace of its most expensive island or
interaction group. On one host, the world runs at the pace of the sum of
all of them. Each setting stands as follows:
- **(a) assumed, as a prerequisite.** Without it, the fly island bounds the
  distributed world at the base fly pace: 0.28x on the laptop and about
  0.40x on an sm01 core, as the scaling table below shows. With (a), the fly
  alone runs at 0.70x at 8 ms on the laptop. It is the largest gain for
  distribution as well.
- **(d) assumed.** It is set by each controller when it enables its
  sensors, so it travels with the robot through a handoff. It has no effect
  on the protocol.
- **(b) not assumed.** It needs NAO stand-up, NAO-NAO pushing and fly
  landing checks first. The design already allows a different basic step
  per worker:
  - handoffs happen at a common multiple of both steps;
  - the agent's 32 ms step divides evenly by 8 and 16 ms;
  - one trial ran the NAO workers at 16 ms and the rest at 8 ms.

  Each region can therefore adopt 16 ms once its bodies pass those checks.
  An interaction group always runs at one step, the step of its worker. So
  two NAOs pushing each other are always solved together at one step.
- **NAO self-collision stays off,** as it is today. Turning it on halves
  the two-NAO pace (0.45x on the laptop). Distribution can give each NAO a
  worker while they are apart, but not once they meet: a meeting is one
  group in one worker, and so it is a bound like the fly island.

The following are projections, not measurements. They apply the laptop
ratios to the layouts measured below:

| Settings | Bound | Projection |
|---|---|---|
| (a)+(d) at 8 ms, 3-4 workers | The two-NAO group (0.56-0.85x) or one fly (0.70x) | About 0.6-0.7x. That matches one instance with all three settings, but leaves headroom for more bodies |
| (a)+(b)+(d), 3-4 workers | Fly alone 1.60x, two NAOs 1.58x | Real time with about 1.5x headroom, against 0.61x for one instance |

The projections still need measuring on the production CPUs.

## Prototype

### What was built

| Path | Purpose |
|---|---|
| `webots_world/controllers/nm_dphys_worker/nm_dphys_worker.py` | Worker agent (Python supervisor) |
| `webots_world/controllers/nm_dphys_load/nm_dphys_load.py` | Synthetic motor load: every motor follows a slow sinusoid from the shared clock (stands in for the AARNN controllers in pace trials) |
| `scripts/dphys/coordinator.py` | Coordinator |
| `scripts/dphys/w3d_merger.py` | Merged W3D stream |
| `scripts/dphys/check_merged_view.py` | Viewer-side check of the merged stream |
| `scripts/dphys/make_worker_world.py` | Worker world from `shared_fleet_neuroworld.wbt`: importable robot PROTOs, the agent on the world supervisor node, unbound slots dropped, optional per-worker step |
| `scripts/dphys/make_trial_config.py` | Cells, cell-to-worker layouts, start owners, test drives |
| `scripts/dphys/launch_worker.sh`, `run_trial.sh` | Start one worker, or a whole trial on one host |

How to run, on a host with Webots:

```sh
S=~/dphys/S   # a copy of this repository
python3 $S/scripts/dphys/make_worker_world.py \
  --base $S/webots_world/worlds/shared_fleet_neuroworld.wbt \
  --out $S/webots_world/worlds/dphys_w8.wbt --robot-controller nm_dphys_load --basic-step 8
python3 $S/scripts/dphys/make_trial_config.py \
  --world $S/webots_world/worlds/shared_fleet_neuroworld.wbt --layout 4 --out c4.json
srun -w sm01 -c 10 --mem=14G nice -n 10 \
  $S/scripts/dphys/run_trial.sh runs/s4 c4.json 150 realtime \
  w0:1250:dphys_w8.wbt w1:1251:dphys_w8.wbt w2:1252:dphys_w8.wbt w3:1253:dphys_w8.wbt
python3 $S/scripts/dphys/w3d_merger.py ws://127.0.0.1:1250 ws://127.0.0.1:1251   # merged view on :47392
```

A worker on another host runs `launch_worker.sh` with `NM_DPHYS_COORD`
pointing at the coordinator.

### Prototype results

The runs used the following setup, except the cross-host trial, which is
described in its own section:
- **Host and Slurm.** sm01, with `srun`/`sbatch -c 10 --mem=14G --nice=10`.
  The Gail trainer was running on the same host.
- **Webots.** Stock R2025a, headless, `--mode=realtime`.
- **Scene.** The fleet world at 8 ms: both NAOs, the C. elegans, both
  Drosophila and the zebrafish, plus the ten play-area toys. The three
  unbound slots are removed, as the site profile does.
- **Load.** Every robot runs `nm_dphys_load`.
- **Measurement.** Pace is world sim time over wall time from the
  coordinator's 5 s reports. The first 15 s after every worker had
  connected are skipped.

#### Pace against the number of workers (six-robot fleet)

| Workers | Layout (robots per worker) | World pace | Speed-up |
|---:|---|---:|---:|
| 1 | all six | 0.142x | 1.0 |
| 2 | {BANC fly, shared NAO, worm, fish} {FAFB fly, NAO 0} | 0.251x | 1.8 |
| 3 | {NAOs, worm, fish} {BANC fly} {FAFB fly} | 0.387x | 2.7 |
| 4 | {shared NAO, worm} {NAO 0, fish} {BANC fly} {FAFB fly} | 0.379x | 2.7 |
| 4, NAO workers at 16 ms | as above | 0.380x | 2.7 |

Every worker in a run reports the same pace, within 0.01. That is the clock
window working: faster workers wait at their gate for the slowest.

From three workers on, each fly has a worker to itself, and the world is
held at the cost of one fly island. That is 0.40x on one sm01 core, measured
alone in the "Measured" table above. A fourth worker, or a coarser NAO step,
cannot help until the fly itself is cheaper.

With the per-body costs above, the same layouts would give:
- real time with four workers, once each fly island costs under about
  8 ms per step on the production core;
- real time with two workers, once each fly island costs under about 4 ms.

#### Handoffs, contact and failure

Trial `val6` used two workers on sm01, layout `2x`:
- **w1:** the west half of the NAO room, the south orchard, both flies,
  NAO 0 and three toys.
- **w0:** the rest.

Test drives started 40 s into the run:
- the worm was drawn west across the orchard boundary at 0.25 m/s;
- NAO 0 was drawn east towards the shared NAO at 0.12 m/s.

At 215 s, w1 was killed with SIGKILL. Every robot runs `nm_dphys_load`.
The "drive" is a scripted test hand that moves the root pose each agent
step. Physics still resolves every contact the body makes.

Every handoff completed. The position change is the root position on
export versus on the destination after its first step.

| Entity | From → to | Handoff sim time | Wall time held | Export | Import | Position change |
|---|---|---:|---:|---:|---:|---:|
| C. elegans | w0 → w1 | 9.952 s | 3.47 s | 151 ms | 2564 ms | 0.2 mm |
| white block | w0 → w1 | 11.008 s | 0.88 s | 15 ms | 434 ms | 0 |
| skittle | w0 → w1 | 12.800 s | 0.93 s | 15 ms | 452 ms | 0 |
| red ball | w0 → w1 | 17.280 s | 0.92 s | 13 ms | 474 ms | 0 |
| blue ball | w0 → w1 | 18.752 s | 0.90 s | 4 ms | 443 ms | 0 |
| shared NAO | w0 → w1 | 20.032 s | 1.88 s | 71 ms | 1139 ms | 0.5 mm |
| crate (pushed, 2.2 m/s) | w0 → w1 | 21.152 s | 1.21 s | 9 ms | 479 ms | 37 mm, one step of its own motion |
| red ball | w1 → w0 | 27.040 s | 0.89 s | 17 ms | 135 ms | 2.5 mm |

What this shows:
- The worm crossed the region boundary and kept its posture and velocity.
- The toys moved one by one into NAO 0's interaction group as it reached
  the play area.
- When the NAOs came within 1.2 m of each other, the shared NAO was handed
  to w1. From then on, both NAOs and the toys between them were simulated in
  one worker, so their contacts are solved exactly.
- The red ball went back to w0 when it rolled away.

The cost of a handoff is the import. The coordinator holds both workers at
T until the destination has imported the node, so the whole world pauses
for that time. The pause is 0.9 s for a toy, 1.9 s for a NAO and 3.5 s for
the worm, whose PROTO is the most expensive to build. Webots change 1
(kinematic ghosts) removes the import from the handoff.

At 215 s, w1 was killed with SIGKILL:
- After 3 s, the coordinator re-adopted all 12 of w1's entities on w0. It
  used the checkpoint taken at 28.000 s, 32 ms of sim time before w1's last
  report.
- Each import takes a step of its own, so the recovery took 9 s of wall
  time. The world kept running throughout, at 0.064x over that 15 s report.
- w0 then ran all 16 entities until the end of the trial, at 0.13x. That is
  the one-worker pace.

The merged view was checked from a viewer's side for 200 s across the
handoffs and the kill:
- every robot was present exactly once;
- no ghost leaked into the view;
- there were 709,160 pose updates, with 0 for unknown node IDs;
- each robot handoff appeared to the viewer as one `delete` and one `add`.

Two crashes were found and fixed on the way:
- **Removing a ghost Solid crashed Webots.** Stock R2025a segfaulted on the
  step after the supervisor removed a runtime-imported ghost Solid. In trial
  `val4`, and in `val5` with a per-line trace, both workers died this way at
  the first handoff. Removing and re-importing robots did not crash, even
  with no step in between, as tested on the worm and a NAO. The worker now
  parks unused ghosts 100 m below the floor and never removes them. It also
  applies one import per step, and reads a new node only after a step. The
  likely cause is translation updates queued on the ghost while the worker
  waits at its gate, which then apply to a deleted node. It is not yet
  confirmed in the Webots source.
- **Long checkpoint lines broke the coordinator's reader.** A checkpoint
  line carries whole exported robots, and it overflowed asyncio's 64 KiB
  line limit. The limit is now 16 MiB.

#### Across hosts, and two NAOs meeting

Trial `xh3` split one world over two hosts:
- **w0 on sm01** (Slurm) held the coordinator, the merger and every region
  except the west half of the NAO room: the shared NAO, the worm, both
  flies, the fish and most toys.
- **w1 on the laptop** (`cortex`, 192.168.1.70) held the west room: NAO 0
  and three toys. It ran in a `systemd-run` scope capped at 4 GB and two
  cores.
- **The link** was an ssh tunnel to the coordinator and the merger on
  sm01.

A test hand steered NAO 0 towards the shared NAO at 0.25 m/s. It re-aimed
every 0.5 s and stopped pushing at 0.15 m between the two roots. Both
worlds were byte-identical (`md5sum`).

| Event | Sim time | Detail |
|---|---:|---|
| The NAOs come within 1.2 m and form one group | 5.3 s | Ties go to the less-loaded worker, so the group goes to the laptop |
| Shared NAO handed sm01 → laptop | 5.376 s | 1.79 s of wall time held; export 82 ms, import 1175 ms; root moved 2.7 mm |
| Toys between the NAOs follow into the group | 5.3-6.8 s | Skittle, red, yellow and blue balls, white block, each 0.6-1.1 s (the first one 3.4 s) |
| Toys that roll out of the group go back to sm01 | 7.7-11.9 s | Blue, red and yellow balls, 0.6-0.9 s each, 2-6 mm of their own motion |
| First NAO-to-NAO contact | 10.464 s | In w1 (laptop) |
| NAO-to-NAO contact continues | 10.5-37.0 s | 824 of the 32 ms reports show contact, with up to 8 shared contact points |

Every contact was found in the one worker that simulates both bodies. A
contact point counts only when both entities report it within 2 mm. A ghost
never reports contacts, so each count is an exact contact solved by ODE,
never an approximation between workers. NAO 0 also touched the NPC, the
gate, the skittle and the balls on the laptop worker.

Other results from the run:
- The world ran at 0.159x across the two hosts, averaged over 38 reports.
  That is the pace of w0, which held five of the six robots. The tunnel's
  latency is hidden by the 64 ms clock window.
- The merged view, checked from a viewer for 160 s, again showed each robot
  once, no ghosts, and 0 unknown IDs in 820,057 updates.
- An earlier run, `xh2`, made the same handoff and 10 more across hosts. It
  reported no contacts because of a bug in the contact counter, since
  fixed: a contact point's `node_id` names the robot's own solid, not the
  other body.

### What works and what does not

**Works (measured):**
- **Physics split by region.** One coherent world splits across workers on
  one host or on two hosts, with one clock (skew at most 64 ms) and one
  merged scene for the existing viewer.
- **Scaling.** The six-robot fleet goes from 0.142x on one worker to 0.251x
  on two and 0.387x on three, on one host. From three workers on, the bound
  is one fly island.
- **Crossing regions.** A robot crosses between regions and hosts with its
  posture and velocities. Toys follow robots into interaction groups and
  leave them again.
- **NAO contact.** Two NAOs that meet are put in one worker, across what was
  a host boundary, and their contact is solved exactly.
- **Worker loss.** A lost worker's entities come back on a live worker from
  a checkpoint at most 1 s old, without stopping the world.
- **No Webots core change.** Stock R2025a, Python agents, no rebuild.

**Does not work yet, or is untested:**
- **Handoff pause.** A handoff pauses the whole world for the import: 0.6-1
  s for a toy, about 1.8 s for a NAO and 3.5 s for the worm. While a robot
  approaches a boundary or another robot, there are several handoffs in a
  row. See phase 1, item 5.
- **Controllers restart on handoff.** The prototype used `nm_dphys_load`.
  The real `nm_api_robot_controller` and AARNN bindings have not yet run
  through a handoff, so session resume and motor hold over a restart are
  untested.
- **Ecology supervisor.** It is not ownership-aware, and the prototype did
  not run it. Every worker would run its own copy today.
- **Ghosts are capsules.** Other robots' sensors see a capsule, not the
  body.
- **Bound by the heaviest island.** No layout beats it. Cheaper bodies, (a)
  above, are the remedy.
- **No aarch64 Webots yet.** The qc pool is not usable until the aarch64
  build passes.
- **Pace across hosts is untested.** It was not measured with more than one
  worker per host on several hosts. The functional cross-host run was not
  a scaling layout.
- **Ghost-removal crash.** It is worked around by parking ghosts, but not
  fixed in Webots.


### aarch64 (qc00-qc05)

Cyberbotics publishes no Linux aarch64 build of Webots.
`scripts/dphys/aarch64/` builds the `R2025a` tag in a rootless podman
container (Ubuntu 24.04). It uses the distribution's Qt 6.4, OIS 1.5 and a
locally built SVOX pico in place of the x86 prebuilt dependencies.

Results on qc00, 9 December:

| Part | Result |
|---|---|
| ODE, including Webots' `ode_MT` | Builds |
| glad | Builds |
| wren (renderer) | Builds, once `libglm-dev` is installed |
| Webots core | Compiles once the Qt include root is added (`<QtCore/QObject>`); next stop is `stb_image.h`, because `src/stb` is a submodule that a shallow clone lacks (`build.sh` now takes it from `libstb-dev`) |
| Run a world, controllers, W3D | Not reached |

The build was stopped when timing-sensitive experiments started on qc00 and
qc04, and it resumes after them. The remaining risks:
- further Qt 6.4 versus 6.5 API differences in the core;
- the 64k-page kernels on the qc nodes;
- llvmpipe start-up cost, although workers never render.

The design does not depend on aarch64. It adds the qc pool when the build
passes.

## Production rollout plan

Nothing below is done yet. Every step is a separate PR and a separate
deploy. Each step keeps the single-instance service as the fallback.

### Phase 0: cheapen the heaviest bodies (in progress elsewhere)

Distribution is bounded by the heaviest island, so the cheaper-physics work
on `feat/webots-fleet-pace` comes first. Take (a), channel-only fly outputs,
and (d), range sensors at 32 ms, before or with distribution. Take (b), the
16 ms step, per region once its QA passes (see
[Assumed physics cost](#assumed-physics-cost-fleet-pace-prototypes)). Measure each body alone with
`NM_DPHYS_OWN=<name> launch_worker.sh ... fast`, the "Measured" table
above, on the production CPU type. Record the result per body in
`robot_capabilities.json`, for example as `physics_cost_ms_per_step`, so
the balancer can use it.

### Phase 1: simulation_environment (S) changes

1. **Promote the prototype.**
   - Agent, coordinator and merger move under `webots_world/controllers/`
     and a `distributed_physics/` package.
   - The coordinator gets a small HTTP endpoint (`/status`, `/metrics`) and
     a config file. The trial drives are removed.
   - Rewrite the merger and the coordinator in Rust, the estate default. The
     agent stays a Webots supervisor; a C++ version is preferred over Python,
     because it runs inside every worker's step.
2. **World build.** `build_webots_multi_world.py` emits:
   - the shared world with robot PROTOs declared `IMPORTABLE EXTERNPROTO`;
   - an `NM_DPHYS_AGENT` supervisor Robot node at the end of the file (after
     every robot, so scenery IDs never shift);
   - per-step variants (8 ms and 16 ms).
3. **Ecology supervisor.** It runs on the world host only, and becomes
   ownership-aware:
   - it animates scenery and NPCs;
   - requests that touch a robot or toy go through the coordinator. These
     are righting a fallen NAO, returning lost toys and pad effects.
   - it publishes the shared ecology clock that every worker's controllers
     read.
4. **Ansible.**
   - Add a `webots_physics_worker` role: a systemd template
     `nm-webots-physics@.service` with one instance per worker, its port and
     its step, the same hardening and environment as
     `nm-webots-shared-world.service`, and controllers built on the host.
   - Add `webots_physics_coordinator` and `webots_w3d_merger` roles.
   - The merger listens where the webots service expects the stream (port
     1234 behind `nm-webots-stream-firewall`), and the workers' W3D ports are
     only reachable from the merger's host.
   - Gate everything on a site variable,
     `simulation_environment_webots_distributed_physics: false` by default.
     While it is false, the role deploys today's single instance unchanged.
5. **Shorter handoff pause.** A handoff pauses the world for the import:
   0.9 s for a toy, 1.9 s for a NAO and 3.5 s for the worm in `val6`. In
   order of effort, the remedies are:
   - release the source's hold as soon as it has exported, because the
     destination is the only worker that must wait;
   - pre-build the robot in a hidden pool on neighbouring workers when it
     comes within a margin of a boundary, so a handoff only sets its state;
   - make ghosts exact kinematic copies (Webots change 1), so a handoff is
     a flag flip with no import at all.

   Recovery after a worker loss should also spread its imports over the
   live workers rather than one.
6. **Contract check.** `check_shared_world_contract.py` must also check:
   - the cell layout covers the ground;
   - every bound robot has a cost and a merge radius;
   - the merger's entity list matches the bindings.

### Phase 2: swarmhpc (H) changes and hosts

- **Inventory.** Add a group `webots_physics_workers`. The coordinator and
  merger run on the world host (sm00), next to today's service.
- **Workers.** All bodies are x86-only until the aarch64 build passes:
  - while the fleet is held back, worker 0 runs on sm00 (scenery, the world
    supervisor and the shared NAO);
  - with today's costs, the six-robot fleet needs 3-4 workers: each fly
    alone, and the NAOs (together or apart) with the worm and fish;
  - sm01 hosts workers 1-3, each pinned to one core and kept off the Gail
    trainer's cores, at a Slurm priority below `gailtrain`.
- **aarch64.** Once the aarch64 build passes item 2 of the aarch64 section,
  the worker image runs on qc00-qc05 (46 cores each), the large pool:
  - publish it as a GHCR image, built by CI, from the fork branch with the
    build patches;
  - run one worker per body there, and keep sm00 for the world host and the
    merger.

  Falkor's single-core speed sets each body's pace there. Measure it first
  (the aarch64 section).
- **Network.** Coordinator port (47391) and W3D worker ports are allowed
  only on the cluster LAN, through the same firewall pattern as the stream.

### Phase 3: automatic scaling (NMC and Tracey)

The physics worker pool scales like the AARNN engine's node pool. The
coordinator is the sensor; NMC is the actuator.

- **Signals.** `/metrics` from the coordinator:
  - world pace;
  - per-worker pace and step cost;
  - per-entity cost, measured by the owning worker as its step-time
    increase when the entity arrives;
  - group sizes;
  - the bottleneck worker;
  - handoff rate and latency.

  Tracey scrapes these with its fleet telemetry and alerts on pace below 0.9
  for 5 minutes, a dead worker, or a handoff storm.
- **Rebalance first (seconds).** Inside the current pool, the coordinator
  moves whole cells, and splits or joins cells, from the slowest to the
  least-loaded worker. It uses the per-entity costs (bin packing), with a
  30 s cooldown per cell.
- **Scale out (minutes).** World pace below the target (0.95) for 2 minutes
  while the bottleneck worker holds more than one group means more workers
  would help:
  1. the coordinator asks NMC for a worker;
  2. NMC starts one, either as `nm-webots-physics@N` on a host with free
     cores or as a Slurm job on qc nodes, below `gailtrain` priority;
  3. the new worker registers, and the coordinator moves cells to it.
- **Hold.** If the bottleneck worker holds a single group, adding workers
  cannot help. The coordinator reports this ("bound by group X") instead of
  scaling out, and the fix is cheaper physics for that body (phase 0).
- **Scale in.** If two workers' summed load stays under 70% of one core for
  10 minutes, the coordinator drains one, moving its cells by handoff, and
  asks NMC to stop it. Worker 0 (the world host) is never drained.
- **Placement order** follows the estate's compute order: qc0x, then sm0x,
  then n1sdp. Gail training jobs have priority, and workers are preemptible:
  preemption is a handoff drain with a 10 s budget, then the checkpoint
  path.

### Phase 4: cut-over and rollback

**Cut-over:**
1. Deploy the roles with the flag off and verify nothing changed.
2. On a test port, run the distributed world in parallel with the
   production world for a day. Use `nm_api_robot_controller` and the real
   AARNN bindings of `nao_0` only; the shared SNN stays in production.
3. Turn the flag on during a quiet window:
   1. the single instance saves its world and clock;
   2. worker 0 starts from that save;
   3. the other workers start;
   4. the coordinator places the entities;
   5. the merger takes port 1234.
4. Check, as for every Webots deploy:
   - the ecology pace line;
   - `[nm_api_robot] sensory frame admitted` for every robot;
   - `GAIL_AUDIT_AARNN_MIRROR_RESPONSE ... accepted=true`;
   - the merged view in a browser.

**Rollback** is one flag and one restart:
1. Set `simulation_environment_webots_distributed_physics: false` and
   deploy.
2. The role stops the workers, coordinator and merger, and starts
   `nm-webots-shared-world` from the last save of worker 0.

If a worker fails while running, the checkpoint path covers it, and no
rollback is needed. The held-back slot list (`..._held_back_slots`) still
works in both modes.

