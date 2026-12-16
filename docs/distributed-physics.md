# Distributed physics for the shared Webots world

Status: design and prototype, December 2026. Nothing here is deployed. The
production world (`nm-webots-shared-world` on sm00) is unchanged. The R2027a
port, the balancer and restart safety (12 December) are described in
[R2027a, balancing and restart safety](#r2027a-balancing-and-restart-safety-12-december),
and the phase 2 deployment in [dphys-deployment.md](dphys-deployment.md).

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
- handoff protocol v1 paused the whole world for 0.1-2.6 s per handoff.
  Protocol v2 (no common hold, pre-built replicas, state swap) keeps the
  rest of the world stepping: none of the 14 handoffs in bench `hb5_swap`
  held the world, against 0.1-2.6 s each under v1, at the cost of a
  temporary clock skew of up to 0.5 s and about 20 % pace for the replicas.
  Teleporting the many-jointed worm could hang ODE's LCP solver; the worm
  is now handed over by export and import, 27 of 27 without a hang;
- a worker declared dead is fenced (killed, or it kills itself when its
  lease runs out) before its bodies are recreated, so no body runs twice;
- four workers on two hosts ran at 0.75x real time with the fleet
  assumptions (a) and (d), no slower than four workers on one host;
- Webots R2025a now builds and runs on the aarch64 qc pool, with two
  build-system patches. Four workers there ran at 0.65x, on one qc node
  or across two, against 0.68x on sm01;
- a real `nm_api_robot_controller` on a NAO restarts on its new owner after
  a handoff and keeps feeding the same AARNN network (tested against a
  private engine), and the ecology supervisor acts only on the bodies its
  worker owns;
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

This first protocol (`--handoff hold`) stops the whole world for the
import. Protocol v2, below, is the default since 10 December.

### Handoff protocol v2: swap into a pre-built replica

v2 removes the world-wide hold. It has four parts.

1. **No common hold time.** The source exports, or captures the body's
   state, at its own sim time and keeps stepping. Only the destination
   waits for the import or swap.
2. **Busy workers leave the clock window.** A worker that is about to block
   in a scene-tree operation (import, swap, park) sends `busy on`, and
   `busy off` after the step that completes it. While it is busy, the
   coordinator computes everyone else's gate without it, so the rest of the
   world keeps stepping. Afterwards it runs free until it is back within
   one window (64 ms). If it falls more than `--max-lag-ms` (500 ms)
   behind, it rejoins the window and the others wait for it. A busy worker
   may take the one step that completes its operation even when it is at
   its gate.
3. **Pre-built replicas.** The coordinator asks a worker to import a
   replica of a body from the latest checkpoint when the body is likely to
   move there:
   - it is within 0.75 m of a cell that worker owns, moving towards it;
   - it will reach such a cell within 3 s at its current velocity; or
   - it is within 1.6 times the merge radius of a body that worker owns.

   The replica has no controller and is parked in a garage 60 m below the
   floor. Only one prebuild runs at a time, and only while another worker
   is free, so prebuilds never stop the world. A replica that nobody is
   likely to need for 120 s is dropped.
4. **Swap instead of import.** If the destination holds a replica, the
   source captures the body's state and parks its own copy as a replica
   for the way back. The state is the root pose and velocity, every joint
   position (`setJointPosition`, because joint `position` fields inside
   PROTO instances are read-only to `setSFFloat`) and every Solid's pose and
   velocity. The destination applies it to its replica. Controller changes
   never share a step with a teleport:
   - the source stops the controller in one step and parks the body in
     the next;
   - the destination moves the replica in one step and starts the
     controller in the next.

   With no replica, the handoff falls back to the v1 export and import,
   still without a world hold.

A world-wide hold is now any period in which every live worker is busy or
at its gate. The coordinator records each one (`world_hold`) and reports
the maximum and total.

Measured swap fidelity on sm01, with the replica imported 3 m away from the
original and compared after one basic step:

| Body | Joints | Solids | Swap calls | Maximum deviation |
|---|---:|---:|---:|---:|
| NAO | 37 | 38 | 3-7 ms | 3.96 mm (mean 1.61 mm) |
| Fly | 74 | 139 | 9-12 ms | 1.75 mm |
| Worm | 120 | 286 | about 12 ms | 15.5 mm (mean 5.4 mm) |

The worm deviates most because it has many small segments touching the
ground; the deviation is still below one segment length. A swap would
carry contact over exactly only if the solver's warm start carried over
too, and the supervisor API cannot set that.

### Ghosts

A worker shows every robot it does not own as a ghost avatar:
- a static capsule Solid with a bounding object, at the owner's last
  reported pose;
- updated every 64 ms of wall time.

Sonars, distance sensors and cameras therefore still see the other robots.
Ghosts never take part in contact that matters, because any two bodies that
could touch are in one group and therefore in one worker. Avatars are named
`NM_GHOST_*`, and the merger drops them from the merged view.

On R2025a ghosts are never removed. When a worker adopts an entity, or
the entity leaves its view, the worker parks the ghost 100 m below the
floor and reuses it later. On R2027a it removes them instead (see
[Ghost removal on R2027a](#ghost-removal-on-r2027a)). Removing a
runtime-imported ghost Solid crashed stock R2025a on the next step every
time; see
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
silent for 3 s drops out of the window. A worker waiting at its gate is not
silent: its agent sends `gate_wait` from the gate loop whenever it has sent
nothing for 0.25 s, so one stalled worker never takes the workers waiting
for it along (see docs/dphys-deployment.md, Balancing).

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

`nm_api_robot_controller` and the keepalive need no change to run inside a
worker. Two details matter:
- **A robot's controller starts on its owner only.** Every worker loads the
  same world. A robot with a real controller would therefore start it on
  every worker, and each copy would talk to the AARNN engine until the agent
  removed the robot. `make_worker_world.py --keep-controller NAME` writes
  the robot with no controller and passes `--start=NAME:CONTROLLER` to the
  agent. The agent starts the controller on the owning worker only.
- **A handoff restarts the controller.** On a swap, the new owner starts the
  controller one step after the body arrives, and the old owner stops its
  copy. The new process takes a fresh `session_id`, with the same
  `network_id`, binding and channel map. See
  [Real controllers through handoffs](#real-controllers-through-handoffs).

**The ecology supervisor is ownership-aware.** Each worker runs its own copy.
`make_worker_world.py --ecology` keeps the supervisor and puts the agent on
a separate supervisor node. Every 0.25 s, the agent writes the coordinator's
ownership map to `NM_DPHYS_OWNERSHIP_FILE`:
- the owner, position and yaw of every entity;
- its own worker id and an epoch;
- whether it is the world host.

The supervisor reads the file through `dphys_view.hpp`, and then:
- applies habitat limits only to the robots its worker owns, and rebuilds
  that list whenever ownership changes;
- moves, nudges, rearranges and drives only the play objects its worker
  owns, the rover NPC included, and re-binds node handles after a handoff;
- takes the positions of robots and play objects owned elsewhere from the
  map, so play-area rules still see the whole world (occupancy, reach, the
  rover's target);
- runs the button and the dock on the world host only;
- never removes unbound slots, because the coordinator places every slot.
  An unbound slot gets the mobility of its own profile.
- never saves the world file, because a worker holds only part of the
  world. The coordinator's checkpoints cover distributed runs.

The wildlife NPCs follow a fixed function of the shared world clock. Every
worker therefore draws them in the same place without coordination.

One part still needs work for production:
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
| A worker dies or hangs | Its entities stop updating | The coordinator marks it dead after 3 s and drops it from the clock window. It fences the worker first (SIGKILL of its process group and Webots, locally or over ssh, confirmed through `/proc`), then re-adopts its entities from the last checkpoint (every 1 s), spread over the live workers by the balancer (the least-loaded worker with `--placement static`) |
| A worker is cut off but keeps running (stall that resumes, partition) | Its bodies could exist twice | Lease: a worker that hears nothing from the coordinator for 2.5 s (29.5 s while busy) kills its own Webots and exits, before the coordinator's 3 s limit; the coordinator refuses its re-hello and logs any state it still sends (`zombie_state`, `duplicate_body`). See [Fencing dead workers](#fencing-dead-workers) |
| The coordinator dies | No handoffs, no gates | With fencing on (the default), every worker's lease expires after 2.5 s and the workers stop, so no worker runs on without the coordinator's ownership (by design; not yet tested by killing a coordinator). systemd restarts the coordinator and the workers; with `--state-file` the restarted coordinator reloads ownership and checkpoints, and fresh workers import their bodies from them. With `--no-fence`, workers release their gates after 2 s and run free, and the coordinator rebuilds ownership from their reports on restart |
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
4. **aarch64 Linux build (done, two patches).** `dependencies/Makefile.linux`
   downloads x86-only prebuilt Qt, OIS, assimp and pico. On other
   architectures, the two patches in `scripts/dphys/aarch64/patches/` use
   the distribution's packages instead. No source change is needed. See
   the aarch64 section below.
5. **Thread count from the command line.** The
   `General/numberOfThreads` preference is only reachable through the
   preferences file. It is not needed by this design.
6. **Removing a runtime-imported Solid crashes.** This was the
   ghost-removal segfault on R2025a (see
   [Handoffs, contact and failure](#handoffs-contact-and-failure)).
   Upstream #7080 and #7023, both in R2027a, fix the likely cause. The
   R2027a worker removes ghosts by default, and
   `scripts/dphys/ghost_repro/` checks the fix (see
   [Ghost removal on R2027a](#ghost-removal-on-r2027a)).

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
| `scripts/dphys/launch_worker.sh`, `run_trial.sh` | Start one worker, or a whole trial on one host. `NM_DPHYS_STATE_DIR` sets each worker's ownership file and the ecology's config paths; `NM_DPHYS_FLEET_CONFIG` the controllers' fleet file |
| `webots_world/controllers/nm_ecology_supervisor/dphys_view.hpp` | The ecology supervisor's view of the ownership file |
| `scripts/dphys/controller_trial.sh` | A trial with the real NAO controller, against the private test engine, and the ecology supervisor |
| `scripts/dphys/test_engine/` | Private AARNN engine for controller tests: orchestrator, node and web UI on 127.0.0.1, a test session stand-in, and the UDP 50050 guard |
| `scripts/dphys/aarch64/` | aarch64 Webots: Webots patches, build and runtime images, the low-priority Slurm build job (yields to `mn-*` experiments), smoke tests; see its `README.md` |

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
pointing at the coordinator. The coordinator's `--handoff` selects the
protocol: `swap` (default), `async` or `hold`.

For a trial with the ecology supervisor and the real NAO controller, build
both controllers on the host, then generate the world with
`--ecology --keep-controller AARNN_NETWORK_NAO_0` as `dphys_w8e.wbt` and run
`controller_trial.sh` (it starts and stops the private engine; set
`AARNN_NAO_CONFIG` the first time).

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

#### Handoff protocols compared (10 December)

Bench `hb`: the same 230 s scenario under each protocol, on two workers on
sm01 (Slurm, `-c 10`), with the Gail trainer and a CI build sharing the
host. Test drives move the worm, NAO 0, one fly and a ball across the
`room_w`/`room_e` and orchard boundaries and back; toys follow the robots in
and out of interaction groups. Every robot runs `nm_dphys_load`. Runs:
`hb_hold`, `hb_async` and, for v2 swap, `hb5_swap`, the final protocol.

"World hold" is the time during which no worker could step, attributed to
the handoff in flight. "Destination busy" is how long the receiving worker
blocked itself.

| Body | v1 hold: world hold | async: world hold | async: destination busy | v2 swap: world hold | v2 swap: destination busy |
|---|---:|---:|---:|---:|---:|
| Toy | 122-473 ms (10) | 0 (8) | 120-435 ms | 0 (10) | 213 ms mean, 250 ms max |
| NAO | 1.88 s (`val6`) | not crossed | import alone 465-494 ms | see `ctl5` below | 222-305 ms (`hb3`, 2) |
| Fly | 1.78-1.92 s (2) | 0 (2) | 1.49-1.58 s | 0 (2) | 530-620 ms |
| Worm | 2.08-2.55 s (2) | 0 (2) | 2.01-2.21 s | 0 (2) | 595-620 ms |
| Run: longest world hold | 2.55 s | 0 | | 0 during handoffs | |
| Run: total world hold | 11.6 s | 0 | | 0 during handoffs | |
| Run: average pace | 0.156x | 0.160x | | 0.125x | |

Handoff counts are in brackets. In `hb5_swap`, worker w1 hung 214 s into
the run (see below). w0 then recovered w1's seven bodies alone; that
recovery held the world for 3.4 s in total, the only holds in the run.

What the bench shows:
- **The world-wide hold is gone.** In both v2 modes, the rest of the world
  keeps stepping while the destination imports or swaps. In `hb5_swap`,
  none of the 14 handoffs held the world at all.
- **Async alone already meets the target, at a price.** The destination
  still freezes its own region for the whole import: 1.5-2.2 s for a fly
  or the worm.
- **Swap shortens the destination's own freeze** to one agent step for a
  toy (about 210 ms) and two for a body with a controller (about 600 ms:
  the swap, then the controller start). The swap calls themselves take
  0.3-1 ms for a toy and 14-80 ms for a NAO, fly or worm. The rest is
  agent steps, which take about 230 ms of wall time each at this host's
  pace.
- **The clock skews during a handoff.** In both v2 modes, the other
  workers run on while the destination is busy, by up to the 500 ms lag
  cap in sim time (0-512 ms measured between export and adoption). Inside
  that time, a body near the boundary sees the other side's ghosts that
  much out of date. The 64 ms window holds again once the destination has
  caught up.
- **Replicas are not free.** Swap mode ran at 0.125-0.128x against
  0.156-0.160x for the other modes. Prebuilds block a worker for
  0.4-3.4 s each (one at a time, never all workers), and each parked
  replica is still a physics body. Physics-off replicas, or exact
  kinematic ghosts (Webots change 1), would remove that cost.
- Fixes found in the intermediate runs (`hb2`-`hb4`, `ctl`-`ctl4`):
  - a busy worker must take its completing step even when it is at its
    gate, or two busy workers wait for each other;
  - prebuilds must run one at a time, and only while another worker is
    free;
  - the source must finish its own busy steps (controller stop, park)
    before the destination starts its swap. Overlapping them stopped the
    world for one agent step (80-310 ms) on most handoffs in `hb3` and
    `hb4`;
  - a controller change never shares a step with a teleport (one segfault
    in `hb2`, in the step that moved a fly replica in and started its
    controller);
  - a busy or starting worker gets 30 s, not 3 s, before it is declared
    dead (`ctl2`: a worker importing ghosts and a prebuild at start-up was
    declared dead and its bodies duplicated);
  - replicas are kept rather than removed. In `hb5_swap`, w1 hung a few
    seconds after it removed a fly replica, as stock R2025a crashed after
    ghost removal before.
- The repeat bench with replicas kept (`hb6_swap`) did not get far. Its
  first two handoffs held nothing (a fly, destination busy 536 ms, and a
  toy, 194 ms, with 96-128 ms of skew). Then w0 hung in the step after it
  stopped the worm's controller for the third handoff, 8.5 s into the run.
  w1 recovered all eleven bodies alone, which held the world for 7.3 s in
  total (four holds, the longest 3.05 s), and ran on at 0.124x. The merged
  view stayed clean: 0 unknown IDs in 454 k updates, every robot once, no
  ghost leaked.

### Real controllers through handoffs

Trials `ctl` to `ctl5` ran the real `nm_api_robot_controller` on NAO 0
against a private AARNN engine started for the test
(`scripts/dphys/test_engine/`). Nothing in it is production:
- an orchestrator, one node and the web UI, all on 127.0.0.1 of sm01, run
  as the user with the installed binaries (0.1.65);
- brain `dphys-test-nao`: the NAO Webots network config with the shared
  world's NAO contract, 32 sensory channels and 16 outputs (259 neurons at
  start);
- a test-only stand-in for the Customers session API that answers one
  random test token as the service account `dphys-sim`, so the web UI
  applies the production ingress rules: role `service_account`, the
  `NM_SIMULATION_INGRESS_PRINCIPALS` allow-list and an exact
  `NM_PERIPHERAL_INPUT_GRANTS_JSON` grant. A request without the token got
  401;
- no management endpoint (`NM_MANAGEMENT_ENABLED=0`, because management_v1
  requires mTLS) and no discovery beacons (they go to an unused loopback
  port).

The node's discovery fallback needs a guard. An AARNN node that cannot
reach its configured orchestrator starts listening on UDP 50050 and joins
the first orchestrator that sends a beacon. The production orchestrator at
192.168.1.65 broadcasts beacons on the LAN, and the test engine received
them. A test node that failed to reach its own orchestrator would
therefore have joined production. The test engine holds UDP 50050
(`udp_guard.py`) for its whole lifetime, so that fallback fails, and stops
the node before it releases the port. A follow-up for `aarnn_rust`: do not
fall back to beacons when `--orchestrator-addr` is given, and authenticate
beacons.

Trial `ctl5` (230 s, two workers on sm01, the ecology supervisor in both,
v2 swap) drove NAO 0 east from `room_w` (w1) into `room_e` (w0) and back:

| Handoff | Sim time (export → adoption) | World hold | Destination busy | Swap calls |
|---|---|---:|---:|---:|
| NAO 0, w1 → w0 | 12.832 → 12.960 s | 0 | 636 ms | 23 ms |
| NAO 0, w0 → w1 | 14.464 → 14.592 s | 0 | 530 ms | 13 ms |

The controller's own log shows each restart:

| Owner | What the controller logged |
|---|---|
| w1, at start | started by the agent on w1 only; `connected robot=AARNN_NETWORK_NAO_0 network=dphys-test-nao sensors=32 actuators=16`; 299 frames admitted up to world step 319 |
| w0, after the first swap | `connected` again, same network, same 32/16 binding, a new session (`new_connections=1`); first frame admitted at world step 407 |
| w1, after the swap back | `connected` again; frames admitted from world step 458 to 670 and on |

What this shows:
- **The binding survives.** All three `nao channel map` lines, one per
  controller start, are identical: the same 32 sensor and 16 actuator
  device names in the same order. The network id and the encoder and
  decoder are the same.
- **Input continues.** Every frame was admitted with
  `activity_snapshot=available`, so the controller kept receiving
  activity from the brain. Step indices come from the shared world clock,
  so they rise across owners without a reset.
- **Motor outputs were not exercised here.** The 259-neuron test brain
  emitted no output spikes in this run, so no `motor outputs applied` line
  could appear on either owner. Step 3 shows them with a driven test brain;
  see [Motor output after a hand-over](#motor-output-after-a-hand-over).
- **No double producer.** The robot's controller starts only on its owner,
  at start-up and after every handoff.
- The NAO fell twice under the scripted drive; its controller reset it
  where it lay, as it does today.
- The only world hold in the run was 63 ms, for a toy, inside one clock
  window.

The ecology supervisor ran in both workers in `ctl2` to `ctl5`:
- at start-up each copy kept all six slots, each with its own profile's
  mobility (for example `AARNN_SLOT_07 profile=zebrafish
  mobility=swim_only`), and removed none;
- after each ownership change it logged the new epoch, for example
  `[nm_ecology] ownership epoch=14 worker=w1 owned=8 habitat_tracked=3`
  and `[nm_play] ownership worker=w0 epoch=14 objects_owned=5/9
  world_host=true`;
- habitat limits, toy upkeep, the rover, the button and the dock ran on
  owned bodies only, and the button and dock on w0 only.

Earlier runs found the problems fixed since:
- `ctl`: the NAO controller started on both workers at world load (fixed
  with the deferred start), and the ecology supervisor crashed on unbound
  slots;
- `ctl2`: a worker still importing at start-up was declared dead (fixed
  with the 30 s limit for busy workers);
- `ctl`: a recovered NAO was imported next to its parked replica, so Webots
  renamed it `AARNN_NETWORK_NAO_0(1)` and the controller found no binding.
  An adopt now removes the replica first.

### Step 3 (10 December): worm hang, fencing, motor output, pace across hosts

All runs were on sm01 through Slurm (plus one capped laptop worker for the
cross-host pace run), two Webots R2025a workers unless stated, against the
test world and nothing in production.

#### Worm hand-over hang: cause and fix

**Clean controller exit.** A body's controller is now stopped from inside
before the hand-over changes anything:
- the agent writes a token to `NM_DPHYS_CTL_DIR/<robot name>.exit`
  (atomically). `launch_worker.sh` gives each worker its own directory;
- the controller polls that file at the top of its loop, writes the token
  back to `<robot name>.exit_ack` and returns from `main`. Both
  `nm_api_robot_controller` (C++) and the load stand-in (`nm_dphys_load`)
  do this;
- the agent waits for the acknowledgement, steps once more and only then
  parks, swaps or exports the body. Without an acknowledgement within
  `NM_DPHYS_EXIT_TIMEOUT_S` (5 s) it falls back to setting the controller
  field to `<none>`;
- the first attempt used the robot's `customData` as the channel; the worm
  PROTO keeps `customData` internal, so the request never arrived.

In trial `wp3` all 7 worm releases were acknowledged, after 1-2 steps,
208-460 ms of wall time.

**The hang was not the controller stop.** With the clean exit in place the
worm still hung a worker. The trials patrolled the worm across the
`centre`/`orchard_s` boundary (two workers, swap hand-over, realtime):

| Trial | Change under test | Worm hand-overs completed | Hangs |
|---|---|---:|---:|
| `wp` | clean exit | 0 | 1 (destination, swap into place) |
| `wp2` | + state taken after the exit, velocities capped (5 m/s, 60 rad/s), non-finite joints skipped | 0 | 1 (source, parking) |
| `wp3` | + park at the body's own height (no drop into the garage) | 6 | 1 (source, parking) |
| `wp1` | control: one worker, same patrol, no hand-overs, 390 s | - | 0 |

A backtrace of each hung Webots (gdb attached by the agent before it fenced
itself, see below) shows the same main thread every time:

```
#0 _dSolveL1T            libode.so
#1 dLCP::solve1           libode.so
#2 dSolveLCP              libode.so
#4 dxProcessIslands       libode.so
#5 dWorldStep             libode.so
#7 WbSimulationCluster::step()
#8 WbSimulationWorld::step()
```

The step never returned: ODE's LCP solver was working on an island in the
step after the worm was teleported (into the garage or out of it). The LCP
is also where Webots spends most of its time, so a single sample is not a
proof of an endless loop; what is certain is that the step did not finish
within the 30 s busy limit and that only teleported worms did this. The
worm PROTO is a long chain of small bodies with many joints; moving it as a
rigid whole between steps evidently leaves it in a state the LCP cannot
solve. Removing the node and importing it again (hold and async hand-over)
never hung, 0 of 6.

**Fix.** The worm is no longer swapped. The coordinator option
`--import-handoff` (a regular expression, default `CELEGANS`) marks bodies
that are always handed over by export and import, whatever the hand-over
mode: the source stops the controller cleanly, exports and removes the
node, and the destination imports it at the same sim time. No replica is
pre-built for such a body. Other bodies keep the swap.

Trial `wp4` repeated the `wp3` patrol for 520 s (two workers, swap mode for
everything else, realtime, gdb armed):

| | `wp4` |
|---|---|
| Worm hand-overs (export and import) | 27, from 56 s to 495 s of wall time |
| Hangs, workers declared dead, aborted hand-overs | 0, 0, 0 |
| Clean controller exits acknowledged | 27 of 27, each after 2 steps, at most 485 ms |
| World holds | 0 |
| Wall time per hand-over (median, max) | 3.6 s, 4.1 s; the import itself 1.9 s, 2.2 s |
| Sim time the worm is absent (export to import) | 128-576 ms |
| Position change across a hand-over | at most 0.7 mm |

The cost of the fix is that the worm is out of the world for up to about
half a second of sim time per hand-over (it resumes where it was exported)
and that the destination is busy for about 2.3 s importing it, against a
few milliseconds for a swap. With one hand-over every 16 s in this patrol
that is acceptable; a worm that sat on a boundary would need wider
hysteresis.

#### Fencing dead workers

A worker declared dead could keep running (a stalled process that resumes,
a network partition) and then simulate the same bodies as their
re-adopted copies. It is now stopped before any of its bodies are
recreated, by two independent mechanisms:

- **Lease (the worker fences itself).** The coordinator sends each worker
  a lease every 0.5 s with the dead limits. The agent's watchdog thread
  measures the time since the last coordinator message; when it exceeds
  the limit minus a 0.5 s margin (2.5 s, or 29.5 s while the worker reports
  itself busy importing), the agent tells the coordinator it is fencing,
  optionally dumps a gdb backtrace of Webots (`NM_DPHYS_GDB`), SIGKILLs
  its Webots process and exits. So a worker cut off from the coordinator
  stops before the coordinator's 3 s dead limit.
- **Kill (the coordinator fences it).** Before recovering a dead worker's
  bodies the coordinator kills it: the worker's process group and Webots
  PID (sent in its hello) locally, or over ssh on another host, then checks
  `/proc` until the process is gone or a zombie. If it cannot confirm the
  kill, it waits out the lease plus 1 s, by which time the worker has
  fenced itself. When the worker said it is fencing itself (gdb can take
  a while), the coordinator waits for that, up to 130 s.
- A dead worker that reconnects is refused (`fenced`). Any state report
  for a body from a worker that no longer owns it is logged as
  `zombie_state`, and a body reported by two workers as `duplicate_body`.
- `--no-fence` turns both off, for the control trial.

Kill test: the whole session of worker w1 (Xvfb, Webots, controllers) was
SIGSTOPped at 60 s and SIGCONTed 20 s later, with NAO 0, a fly, the rover,
the gate and a toy on w1:

| Trial | Declared dead | Fence | Recovery on w0 | After SIGCONT | `zombie_state` / `duplicate_body` |
|---|---|---|---|---|---:|
| `fk` (fencing on) | 2.8 s after the stop | SIGKILL, confirmed in 3.7 ms | 18 ms after the fence | nothing left to resume | 0 / 0 |
| `fk_nofence` (control) | 2.8 s after the stop | none | at once | old w1 ran on for 50 s (sim 5.57 → 16.70 s) | 349 / 349 |
| `fw` (fencing on, only `webots-bin` stopped) | 2.6 s, by the worker itself | lease expired after 2.6 s: gdb backtrace, then SIGKILL, confirmed in 807 ms | 1 ms after | nothing left to resume | 0 / 0 |

In the control, NAO 0, the fly, the gate, the rover and a toy existed twice
for 50 s, each simulated by both workers. With fencing on, no body ever
existed twice. A worker whose link drops is fenced the same way (the
`disconnected` fences at the end of every run).

One risk remains: in `wp3` the second worker fenced itself after 3.7 s
without a coordinator message while it was importing recovered bodies,
which it did not report as busy. The busy flag must cover recovery imports
as well, or the lease margin must grow with the work queued.

#### Motor output after a hand-over

Two things stood in the way after step 2, and both are fixed:

- **NAO 0 never changed worker.** In `ctl6` and `ctl7` it crossed the
  `room_w`/`room_e` boundary many times but stayed on w1: the toys and the
  rover near it formed an interaction group with it, and a group stayed on
  the worker that already held most of it, whatever cell it stood in. A
  group now follows its robots: when every robot in the group stands inside
  cells of one live worker (past the 0.25 m margin), the whole group moves
  there; otherwise the majority rule applies as before.
- **The test brain emitted no output spikes.** The untrained test network
  fires in its hidden layers but not in its output layer, also when wired
  as a reflex arc. `start_engine.sh` now has two test-only options:
  `DPHYS_TEST_TONIC=<current>` adds a tonic current to every cell type (a
  pacemaker that makes the network fire, output cells included), and
  `DPHYS_TEST_NO_GROWTH=1` turns neurogenesis and layer splitting off. With
  growth on (`ctl9`) the driven network grew, split its layers, its output
  source moved from layer 1 to layer 3, and `/api/activity` then answered
  503 "no available active worker owns output-source layer 3" for the rest
  of the run. That is an `aarnn_rust` finding (the output stage is not
  re-assigned after a layer split in distributed mode), not a physics one.

Trials, two workers on sm01, realtime (about 0.13x because the worm trial
ran on the same host), NAO 0 patrolling across the boundary from 75 s to
320 s of wall time with the toys around it:

| Trial | Brain | NAO 0 hand-overs (all in a group with toys) | Clean exits acknowledged | Output spikes reaching the motors |
|---|---|---:|---|---|
| `ctl8` | reflex wiring, growth on | 4 (w1 → w0 → w1 → w0 → w1) | 4 of 4, 175-254 ms | none: no output spikes |
| `ctl9` | + tonic 12 | 4 | 4 of 4, 202-304 ms | none: output stage lost after a layer split (503) |
| `ctl10` | + tonic 12, growth off | 3 (w1 → w0 → w1 → w0) | 3 of 3, 177-256 ms | yes, on every owner after every hand-over |

In `ctl10`, after each of the four controller starts (w1 at start, then w0,
w1 and w0 after the hand-overs), the controller:
- connected again to the same network with the same 32/16 binding;
- received output spikes from the brain in its first admitted frame and
  on, up to 27 per frame (`output_spikes=16 mapped_actuators=16` in the
  first frame on w1);
- logged `motor outputs applied ... active_commands=16` with 2-3 joints
  under brain command within a second of starting, and every 2 s after
  that until the next hand-over (70 such lines on w0, 72 on w1).

So decoded motor commands follow the NAO from worker to worker, and the
first ones arrive within about a second of each hand-over. Joint angles
were not logged, so the evidence for motion is the commanded motor set,
not measured joint motion. The NAO's own body layer also ran on each owner:
it detected falls and righted the robot where it lay, as before.

#### Pace across hosts

The qc pool could not be used for these runs: the proof agent's `mn-*`
timing runs held qc00 and qc04 for the whole window, and there was no
aarch64 Webots yet. The qc-pool runs came later; see
[Pace on the aarch64 qc pool](#pace-on-the-aarch64-qc-pool-10-december).
The second host was
therefore the x86 laptop `cortex`, with one worker capped at 8 GB
(`systemd-run --user --scope -p MemoryMax=8G`), on the same LAN as sm01.

All runs used fleet assumptions (a) and (d): the fly PROTOs from the
fleet-pace prototype (output channels without mass or collision; fly
physics 17.7 → 1.3 ms per step) in a trial copy of the tree, and range
sensors every 32 ms (`NM_DPHYS_LOAD_RANGE_MS=32`). Fast mode, the six-robot
fleet plus ten props, the 8 ms step, no hand-overs during the measurement,
world pace averaged over 5 s reports after a 35 s warm-up:

| Run | Workers | Bodies per worker | World pace (mean ± sd, n) |
|---|---|---|---|
| `s1ad` | 1 on sm01 | 16 | 0.338 ± 0.023 (19) |
| `s3ad` | 3 on sm01 | both NAOs, worm, fish and props / fly / fly | 0.465 ± 0.017 (19) |
| `s4ad` | 4 on sm01 | shared NAO, worm, 7 props / NAO 0, fish, 3 props / fly / fly | 0.686 ± 0.034 (19) |
| `x4ad` | 3 on sm01 + 1 on `cortex` | as `s4ad`, one fly on `cortex` | 0.752 ± 0.030 (21, after the remote worker caught up) |

For comparison, without (a) and (d) the same fleet ran at 0.142x on one
worker, 0.251x on two and 0.387x on three (see
[Pace against the number of workers](#pace-against-the-number-of-workers-six-robot-fleet)).

What this shows:
- **Crossing hosts costs nothing measurable.** Moving one of four workers
  to another host did not slow the world; it ran 10 % faster than four
  workers on sm01 (0.752 against 0.686), presumably from less contention
  on sm01. The clock window held: no worker was reported lagging after the
  catch-up.
- **A late worker joins cleanly.** The remote worker started 18 s after the
  others. The world clock (the slowest worker) fell back to its time, it
  ran at 2.1-2.2x to catch up, and the world was at the common pace 10-15 s
  later.
- **With (a) and (d), four workers reach 0.69-0.75x of real time.** Going
  from three workers to four is the step that splits the two NAOs, and it
  gives the largest gain (0.465 → 0.686).
- At the end of `x4ad` the sm01 workers were stopped first; the
  coordinator fenced them and recovered all their bodies on the remote
  worker within 70 ms of the disconnect. That is an end-of-run artefact,
  but it is also an unplanned cross-host recovery of 15 bodies.

#### Pace on the aarch64 qc pool (10 December)

These runs repeat the trials above on the qc pool, once the aarch64 build
passed (see [aarch64](#aarch64-qc00-qc05)). The setup was the same, with
the following differences:
- **Code and commands.** The trial copy (`S_ad`) was copied from sm01 and
  run with the commands of `pace_ad.sh`; only the run names changed.
- **Container.** Everything ran inside the runtime image
  `localhost/webots-aarch64:r2025a`, with `--network host`.
- **Hosts.** The single-host runs used qc05, with Slurm `-c 12 --mem=14G
  --nice` and the container capped at 12 CPUs and 14 GB. In the cross-host
  run, worker w3 (one fly) ran on qc00, with 2 CPUs and 4 GB.
- **Other load.** qc05 also ran its usual llama-server (about 3 cores busy)
  and the AARNN web UI. No `mn-*` job ran on qc05 or qc00 during the runs.

The pace is the mean ± sd of the 5 s reports with all workers present,
skipping the first three (`scripts/dphys/aarch64/pace/pace_stats.py`). The
same script gives 0.338, 0.463, 0.683 and 0.752 on the sm01 runs above,
within 0.005 of the table. The runs used the scripts in
`scripts/dphys/aarch64/pace/`.

| Run | Workers | aarch64 world pace (mean ± sd, n) | x86, same script | aarch64 / x86 |
|---|---|---|---|---|
| `q1ad` | 1 on qc05 | 0.297 ± 0.012 (16) | `s1ad` 0.338 ± 0.024 (18) | 0.88 |
| `q3ad` | 3 on qc05 | 0.424 ± 0.020 (16) | `s3ad` 0.463 ± 0.016 (18) | 0.92 |
| `q4ad` | 4 on qc05 | 0.646 ± 0.025 (15) | `s4ad` 0.683 ± 0.028 (17) | 0.95 |
| `qx4ad` | 3 on qc05 + 1 on qc00 | 0.646 ± 0.019 (13, after w3 caught up) | `x4ad` 0.752 ± 0.030 (21) | 0.86 |

What this shows:
- **A Falkor core is close to an sm01 core.** With one worker, a qc05 core
  runs the fleet at 0.88x the pace of an sm01 core (Xeon E5-2620 v4). With
  four workers the ratio is 0.95x, where one fly or the NAO group is the
  bound.
- **Crossing qc hosts costs nothing.** `qx4ad` ran at the pace of `q4ad`
  (0.646). Unlike `x4ad`, moving one worker off the host gave no gain: four
  workers did not contend on qc05.
- **A late worker joins cleanly on aarch64 too.** w3 joined 34 s after the
  others: its Slurm start plus about 30 s of world load. The other workers
  held in the clock window while w3 caught up at 1.1-1.2x. The world was at
  the common pace about 30 s after w3 joined.
- **World load is slower.** The first worker reported 27-30 s after start,
  against 18-21 s on sm01.
- **No failures.** In the measured windows there was no dead worker, no
  recovery and no aborted migration. At the end of `qx4ad`, the qc05
  workers stopped first and the coordinator recovered their 15 bodies on
  the qc00 worker. This is the same end-of-run artefact as in `x4ad`.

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

- **No world-wide handoff hold.** Protocol v2 keeps the rest of the world
  stepping during a handoff; see
  [Handoff protocols compared](#handoff-protocols-compared-10-december).
- **Real controllers and the ecology.** See
  [Real controllers through handoffs](#real-controllers-through-handoffs).
- **Clean controller exit.** Controllers stop on request before a
  hand-over, acknowledged within 1-2 steps (27 of 27 worm exits, 11 of 11
  NAO exits).
- **Fencing.** A dead worker is killed or kills itself before its bodies
  are recreated; in the kill test no body existed twice, against 349
  duplicate reports without fencing. See
  [Fencing dead workers](#fencing-dead-workers).
- **Pace across hosts.** Four workers over two hosts ran as fast as four on
  one host (0.752x against 0.686x with (a) and (d)).
- **The aarch64 qc pool.** Webots R2025a builds for aarch64 with two
  build-system patches and runs the prototype unchanged. Four workers ran
  at 0.646x on one qc node and at 0.646x over two (qc05 and qc00). A
  Falkor core gives 0.88-0.95x the pace of an sm01 core; see
  [Pace on the aarch64 qc pool](#pace-on-the-aarch64-qc-pool-10-december).

**Does not work yet, or is untested:**
- **The worm cannot be teleported.** Parking or swapping the worm hung ODE's
  LCP solver in 3 of 13 swap releases before step 3, and in 3 of 3 patrol
  trials after the controller-stop fix. It is now handed over by export
  and import only (27 of 27 without a hang), which takes it out of the world
  for up to about 0.6 s of sim time per hand-over. Other articulated bodies
  with many small links may need the same treatment; the swap is proven
  only for the NAOs, the flies, the fish and the props.
- **A recovering worker can fence itself by mistake.** A worker busy
  importing recovered bodies does not yet report itself busy, and once
  went 3.7 s without a coordinator message and fenced itself (`wp3`).
- **One segfault in a swap.** In `hb2`, a worker crashed in the step that
  moved a fly replica into place and started its controller. Since then
  the controller starts one step later. No crash has followed.
- **Replicas cost pace**, about 20 % in the bench above.
- **Ghosts are capsules.** Other robots' sensors see a capsule, not the
  body.
- **Bound by the heaviest island.** No layout beats it. Cheaper bodies, (a)
  above, are the remedy.
- **Only qc00 and qc05 can run the aarch64 worker image today.** qc02 and
  qc03 have neither podman nor a k3s agent, and packages are not installed
  on the hosts. Cross-host pace was measured on two hosts at a time only:
  sm01 with the laptop, and qc05 with qc00. Hand-overs, contact and fencing
  were not re-run on aarch64.
- **Ghost-removal crash.** On R2025a it is worked around by parking
  ghosts. R2027a fixes it upstream. The repro passed on the fork's arm64
  build (see [Ghost removal on R2027a](#ghost-removal-on-r2027a)); amd64 is
  not yet tested.


### aarch64 (qc00-qc05)

Cyberbotics publishes no Linux aarch64 build of Webots.
`scripts/dphys/aarch64/` builds the `R2025a` tag from source in a rootless
podman container (Ubuntu 24.04) and packages it. Its `README.md` has the
commands.

**Approach.** The build uses two build-system patches
(`scripts/dphys/aarch64/patches/`) and no source change:
1. A new `scripts/install/linux_system_dependencies.sh` lays out the Ubuntu
   packages where the Webots makefiles expect them, in the upstream layout
   (`include/qt/<Module>/<Module>`, `bin/qt/moc`, `include/libOIS/OIS`,
   and so on). It copies the SVOX pico headers with `this` renamed, which
   C++ rejects. It also points `lib/webots/qt/plugins` at the system Qt,
   because `bin/qt.conf` moves the Qt prefix there.
2. `dependencies/Makefile.linux` runs that script, instead of downloading
   the x86_64 archives, on any other architecture.

Everything else comes from Ubuntu 24.04: Qt 6.4.2 (upstream bundles
6.5.3), OIS 1.3 (1.4), SVOX pico, assimp 5.3 (5.2.3) and OpenAL. The clone
includes the `glm` and `stb` submodules.

This replaces the first attempt, on qc00 on 9-10 December (jobs
5040-5111). That attempt used:
- locally built OIS 1.5 and pico;
- edits to `src/webots/Makefile` (the Qt include root);
- `stb` from `libstb-dev`.

It reached a running Webots, but `resources/` did not build. It also
yielded to the `mn-*` experiments as designed: job 5040 resubmitted itself
as 5064 behind `mn-orch` (5062) and `mn-w1` (5063). The new
`slurm_job.sh` keeps that yield.

**Results** (qc05, 9-10 December):

| Item | Result |
|---|---|
| Build | Passes. A clean rebuild from the tag (Slurm job 5261, 14 cores, 12 GB) takes 6 min: 2 min to clone, 3 min 20 s to compile and 55 s to package. It builds the core, ODE, glad, wren, `libController`, `libCppController`, the Python API, `webots-controller`, `resources/` (robot windows, `qt_utils`, physics plugin, translations) and `projects/default` |
| Tarball | `qc05:~/webots-aarch64/webots-R2025a-aarch64.tar.xz`, 762 MB, sha256 `d396b454…58558`. It extracts to `webots/`, to be installed as `/usr/local/webots`. The runtime image `localhost/webots-aarch64:r2025a` (1.6 GB) is built from it |
| Headless run | Passes. A world with one NAO on a RectangleArena runs under `xvfb-run` with Mesa llvmpipe, `--batch --no-rendering --mode=fast --minimize`. It loads, steps and prints sim time. All tests ran from the tarball, in the runtime image |
| C controllers | Pass, compiled against the aarch64 `libController`. A normal controller (NAO, supervisor) runs 250 steps and quits the simulation. An `<extern>` controller attaches with `webots-controller --protocol=tcp --ip-address=127.0.0.1 --port=1234 --robot-name=NAO` to Webots started with `--port=1234 --stream=w3d`, runs 250 steps and exits cleanly |
| W3D stream | Passes. A WebSocket client sends `w3d` and receives `world:…`, then `model:<?xml…` (268 kB of X3D) |
| Distributed physics | Passes. The prototype (Python agents, coordinator, `nm_dphys_load`) runs unchanged; see [Pace on the aarch64 qc pool](#pace-on-the-aarch64-qc-pool-10-december) |

**Per-core speed, NAO world.** One NAO on a RectangleArena, 8 ms basic
step, 60 s of sim time in `--mode=fast`. The same world file and command
ran on both hosts, with 2 CPUs, 4 GB and `nice -n 10` under Slurm. The
speed factor is 60 s over the wall time from the first controller step
(`test/controllers/timer`). The resting NAO (`nao_fast`) has controller
`<none>`. After about 1 s, Webots' auto-disable puts it to sleep, so that
world mostly measures per-step overhead. In `nao_active`, a C controller
moves the head and arms every 32 ms, which keeps the NAO's island awake:

| World | qc05, Falkor, aarch64 | sm01, Xeon E5-2620 v4, x86 (stock R2025a) | aarch64 / x86 |
|---|---|---|---|
| `nao_fast`, resting NAO | 44.0, 43.9, 44.7x; 35.5x from the tarball image | 51.9, 50.3, 52.0x | 0.86 |
| `nao_active`, waving NAO | 2.16, 2.22, 2.23x; 2.22x from the tarball image | 2.15, 2.15x (a third run lost its last line: 2.16x at 30 s) | 1.02 |

With a NAO that is moving, a Falkor core matches an sm01 core. On the
fleet world it gives 0.88-0.95x. On both hosts the NAO ended at the same
position to five decimals (z 0.33357 m).

**64k pages and llvmpipe.**
- **64k pages.** No problem was seen. Webots, Qt 6.4, Mesa llvmpipe, ODE
  and the Python and C controllers ran in every test.
- **llvmpipe.** Webots warns that the GPU is Mesa and below its
  requirements, and turns off shadows, anti-aliasing and ambient
  occlusion. Workers do not render, so this costs only start-up.
- **Start-up is slower.** The 60 s NAO run took 12.6-14.3 s in total on
  qc05, against 5.9-9.8 s on sm01; this includes Xvfb and the world load.
  The fleet world took 27-30 s to its first report, against 18-21 s on
  sm01. Mounting a cache directory at `~/.cache` keeps Mesa's shader
  cache between runs.

**Runtime caveats.**
- **Hosts.** The qc hosts lack the runtime packages (Qt 6, Xvfb, Mesa),
  and packages are not installed on the hosts, so the tarball runs in the
  runtime image. Only qc00 and qc05 have podman (qc05 also has a k3s
  agent). qc02 and qc03 have neither.
- **System paths.** The tarball keeps links to system paths
  (`lib/webots/qt/plugins`, `resources/pico/lang`, `lib/webots/libpico.so`
  and `include/qt`). It needs the Ubuntu 24.04 packages listed in
  `Containerfile.runtime`.
- **Internet.** Worlds that name R2025a PROTOs by their
  `raw.githubusercontent.com/cyberbotics/webots/R2025a` URL load them from
  the local `projects/` tree, which the tarball includes. The trials
  downloaded nothing.
- **Image build.** Podman's `ADD` decompresses the xz tarball on one
  thread, which took over 10 minutes. `Containerfile.runtime` extracts it
  with `xz -T4` instead.
- **Harmless warnings.** There is no sound device in the container
  ("Cannot initialize the sound engine"), and Webots warns when it runs as
  the container's root user.

The qc pool can now host physics workers, on nodes that can run the image.

## R2027a, balancing and restart safety (12 December)

Branch `feat/webots-r2027a-dphys` is phase 1 of the R2027a rollout. It
ports the prototype to the neuralmimicry Webots fork, R2027a with engine
acoustics, build `r2027a-acoustics-1`. It also replaces the static cell map
with a balancer. The phase 2 deployment design is in
[dphys-deployment.md](dphys-deployment.md).

### R2027a worlds

- **Conversion.** The fleet world, the dphys worlds and the PROTOs were
  converted with `scripts/webots_content_upgrade.py`, the #10 tool:
  - `Transform` becomes `Pose`;
  - light intensities are squared;
  - headers and URLs are R2027a.

  `make_worker_world.py` worker worlds also import the NAO+ bodies, which
  the fleet's NAOs use.
- **CI.** CI generates the 8- and 16-worker worlds and loads them, with the
  ghost-repro and calibration worlds, in the R2027a world-load check. The
  dphys unit tests run in CI too.
- **One build for all workers.** Every worker must run the same fork build.
  R2027a changed the controller wire format, so one world cannot mix R2025a
  and R2027a workers.

### Ghost removal on R2027a

R2025a crashed on the step after a runtime-imported ghost Solid was
removed, so the worker parks ghosts. Two upstream fixes are first in the
R2027a tag:
- #7080 fixes crashes on supervisor field requests for deleted nodes;
- #7023 purges the controller's pose cache when a node is deleted.

The worker now chooses with `NM_DPHYS_GHOST_REMOVAL`:
- `auto`, the default, removes unused ghosts on R2027a or later and parks
  them on older releases. It reads the release from `WEBOTS_VERSION`, which
  Webots exports to controllers;
- `remove` and `park` force either behaviour.

A removal is queued as a scene change of its own (`unghost`), and it waits
for a step in which the agent did not touch the ghost. On a worker that
removes nodes, the coordinator drops replicas unused for 120 s
(`--replica-ttl-s`, auto). Elsewhere it keeps them, as before.

`scripts/dphys/ghost_repro/` is a minimal repro with one control and four
removal patterns, 60 cycles each:
- `park`, the control;
- `remove_after_step`;
- `set_then_remove`;
- `cross_supervisor`, in which a second supervisor keeps setting fields of
  a removed ghost;
- `replica_remove`, a NAO replica.

`run_repro.sh` prints a verdict: SAFE, CRASH, HANG or ERROR.
`slurm_repro.sh` runs it on a qc node at low priority, and it yields to
`mn-*` and `gail-*` jobs.

**Result on 12 December.** The repro ran the fork build on qc04 (arm64),
in the worker image, under Slurm. It was SAFE twice:
- 60 cycles per variant: 300 cycles in 57 s;
- 200 cycles per variant: 1,000 cycles in 200 s.

Webots exited with status 0 both times. In the longer run, the second
supervisor set 48,324 fields through 536 handles, including handles of
ghosts already removed. 34 times, a node it had found by DEF was deleted
before it read the node's field. Each time R2027a returned no field instead
of crashing, which is the #7080 behaviour. The amd64 build was SAFE on
13 December, on the CI runtime image from the release tarball (1,000
cycles; see "Status" in [dphys-deployment.md](dphys-deployment.md)).

The runs also showed three pitfalls:
- **PROTO downloads.** R2027a fetches the official PROTOs a world names by
  R2027a URL from GitHub into its asset cache. The fork does not map them
  to its own `projects/` tree, so containers need the network once, or a
  seeded cache.
- **`xvfb-run` as PID 1.** In a container, `xvfb-run` hangs as PID 1, so
  containers run with `--init` or `--pid=host`.
- **No `WEBOTS_VERSION`.** Webots exports `WEBOTS_VERSION` to MATLAB
  controllers only, so the agent reads `resources/version.txt`.

### Balanced placement

`--placement balanced`, the default, places islands with
`scripts/dphys/balancer.py`. An island is an interaction group or a single
body. `--placement static` keeps the cell map for the earlier trials.

- **Registration.** A worker's hello carries:
  - its architecture and CPUs, from cgroup limits, so a container's
    `--cpus` counts;
  - its memory;
  - its Webots release and whether it removes nodes;
  - its calibrated step rate.

  `launch_worker.sh` calibrates the host first, unless
  `NM_DPHYS_STEP_RATE` is set or `NM_DPHYS_CALIBRATE=0`. The calibration
  runs `calibration/calibrate_worker.sh`: one waving NAO, 20 s of sim at an
  8 ms step, headless, cached per host, architecture and build for a week.
  It skips releases before R2027a.
- **Cost model.** A body costs its reference wall ms per physics step on
  an sm01 core (NAO 4.4, fly 20, worm 4, fish 1.5, prop 0.05). Costs can
  be overridden per kind or per body in the config. A worker's speed is its
  step rate over the reference rate (2.2), times a correction learnt from
  the step times it reports (wall ms inside Webots' step, sampled once its
  bodies have been unchanged for 10 s). Its load is
  `(overhead + sum of costs) / (step * speed)`, in wall seconds per sim
  second. The world runs at about 1 / max load. The overhead includes the
  replicas the worker holds (`--replica-cost` times their cost): a parked
  replica still runs physics, about as much as the live body for a fly
  (14 December soak).
- **Rule.** Each round (every 2 s, never during a handoff), the balancer
  does three things:
  1. it places islands that have no usable worker (dead, disabled,
     drained, too little memory, or a step the island cannot use),
     heaviest first;
  2. it sheds islands from hosts past their `max_share` by more than the
     shed band, back down to the share;
  3. it makes at most one improvement move off the most loaded worker, if
     the move lowers the maximum by more than 15 % and by at least 0.5 ms.

  An island that moved within the last 30 s stays put. Rounds are
  deterministic.
- **Sticky regions.** Cells keep owners, which change only past the same
  hysteresis. They seed placement and break ties (0.25 ms affinity), but
  crossing a cell edge alone hands nothing over.
- **Handoffs.** A planned move waits up to 10 s for its replica to be
  pre-built on the destination, so the handoff is a state swap. Contact
  merges never wait.
- **Recovery.** A fenced worker's bodies go where the balancer places them,
  spread over the live workers, instead of all onto the least loaded one.
- **Hosts.** sm01 (Gail) is disabled unless the config's `hosts` enables
  it. A host's `max_share` caps its share of the world's physics cost: an
  island joins only within it (plus `share_tolerance`, 0.02), and the host
  sheds only past `shed_band` (0.02) more, so props merging with an island
  near the cap do not shed it.
  `pins` keep a body on a worker.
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
  scales the carried-over speed down too. After the restart onto #31 (16 December 20:00) the
  male fly stayed on qc03 beside an empty sm01 worker reading 1.03 while
  the other sm01 worker ran a fly at 1.15.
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

### Status endpoint and restart safety

- **Endpoint.** `--status-listen`, default `127.0.0.1:47393`, serves three
  GET paths:
  - `GET /status`, JSON: per-worker registration, load, predicted ms,
    speed, correction and bodies; islands with costs and planned targets;
    region owners; host and architecture shares; handoffs in flight;
    pending adoptions; checkpoints; counters;
  - `GET /metrics`, the Prometheus text format;
  - `GET /healthz`, 200 while the control loop ticks.

  `POST /drain?worker=ID` and `POST /undrain?worker=ID`, from the
  coordinator's host only, move a worker's islands off or let them back,
  for quiet host maintenance. The endpoint has no authentication; bind it
  to loopback.
- **State file.** With `--state-file`, the coordinator saves the owner map,
  every body's latest checkpoint, the sticky regions and the speed
  corrections. Each save is atomic (temporary file, fsync, rename,
  directory fsync). It saves every 2 s and on SIGTERM.
- **Restart.** After a restart, fresh workers drop the saved bodies from
  their world file and import them from the checkpoints. A worker that kept
  running (`--no-fence`) claims what it holds.
- **Seeded checkpoints.** A fresh worker first exports every body in its
  world file. Any body can then be imported elsewhere, even one whose
  worker never connects. Such a body is adopted from its checkpoint after
  `--startup-grace-s`, 120 s by default. A seed never overwrites the
  owner's checkpoint.
- **Restarted workers.** A worker restarted by its unit is accepted once
  its old instance is fenced. It starts empty, and the balancer refills it.

The unit tests are in `scripts/dphys/tests/`: the balancer, the runtime
helpers and the coordinator. The coordinator tests cover placement,
recovery, drains, replica TTL, state round trip, restore, seeds, resume
and HTTP. They need no Webots.

### Worker images

`scripts/dphys/images/Containerfile.runtime` builds the fork tarball into
one image per architecture:
- the `runtime` target, tagged
  `localhost/webots-nm-runtime:r2027a-acoustics-1-{amd64,arm64}`;
- the `devel` target, which adds a C++ toolchain to build the controllers
  against the image's libController.

It uses the fork runtime's package list. `build_runtime.sh` checks the
tarball's checksum, builds natively and runs a library smoke test.
`slurm_build.sh` builds on a qc node.

The arm64 image was built on qc04 by a Slurm job (4 CPUs, 6 GB, about
6 minutes):
- tag `localhost/webots-nm-runtime:r2027a-acoustics-1-arm64`, image
  `5963c45b5ae9`, 1.86 GB;
- every library resolves.

A calibration in that image on qc04 (2 CPUs) gave a step rate of 1.63 sim
seconds per wall second. The reference is 2.2: sm01, native R2025a. The
amd64 image waits for the fork's x86_64 tarball.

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
     a config file (done on `feat/webots-r2027a-dphys`, with `/healthz`
     and drains). The trial drives are removed.
   - Rewrite the merger and the coordinator in Rust, the estate default. The
     agent stays a Webots supervisor; a C++ version is preferred over Python,
     because it runs inside every worker's step.
2. **World build.** `build_webots_multi_world.py` emits:
   - the shared world with robot PROTOs declared `IMPORTABLE EXTERNPROTO`;
   - an `NM_DPHYS_AGENT` supervisor Robot node at the end of the file (after
     every robot, so scenery IDs never shift);
   - per-step variants (8 ms and 16 ms).
3. **Ecology supervisor.** The prototype makes it ownership-aware in every
   worker (see [Controllers and the AARNN path](#controllers-and-the-aarnn-path)).
   Still to do:
   - actions on a body that another worker owns, such as righting a fallen
     NAO or returning a lost toy, go to the owner through the coordinator;
   - the pad effects (button, dock) read contacts on bodies owned
     elsewhere from the coordinator;
   - the controller-stop hang is resolved: controllers exit on request, and
     the worm, whose teleport hung ODE, is handed over by export and import
     (see [Worm hand-over hang](#worm-hand-over-hang-cause-and-fix)).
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
5. **Handoff pause.** Done in the prototype as protocol v2: no common
   hold, pre-built replicas and a state swap. What remains:
   - make replicas cheap: physics off while parked, or exact kinematic
     ghosts (Webots change 1), so that a handoff is a flag flip with no
     replica at all;
   - fencing a worker declared dead is done (lease plus kill, see
     [Fencing dead workers](#fencing-dead-workers)); the busy flag must also
     cover recovery imports, so a worker importing recovered bodies is not
     fenced by mistake.

   Recovery after a worker loss spreads its imports over the live workers
   (done with the balancer).
6. **Contract check.** `check_shared_world_contract.py` must also check:
   - the cell layout covers the ground;
   - every bound robot has a cost and a merge radius;
   - the merger's entity list matches the bindings.

### Phase 2: swarmhpc (H) changes and hosts

- **Inventory.** Add a group `webots_physics_workers`. The coordinator and
  merger run on the world host (sm00), next to today's service.
- **Workers.** All bodies run on x86 until the aarch64 image is deployed:
  - while the fleet is held back, worker 0 runs on sm00 (scenery, the world
    supervisor and the shared NAO);
  - with today's costs, the six-robot fleet needs 3-4 workers: each fly
    alone, and the NAOs (together or apart) with the worm and fish;
  - sm01 hosts workers 1-3, each pinned to one core and kept off the Gail
    trainer's cores, at a Slurm priority below `gailtrain`.
- **aarch64.** The aarch64 build passes (the aarch64 section). The
  worker image can run on qc00-qc05 (46 cores each), the large pool:
  - publish it as a GHCR image, built by CI from the fork branch with the
    two build patches (`scripts/dphys/aarch64/Containerfile.runtime` with
    the tarball from `build.sh`);
  - give qc02 and qc03 a container runtime (podman or a k3s agent) through
    swarmhpc first. Today only qc00 and qc05 can run the image;
  - run one worker per body there, and keep sm00 for the world host and the
    merger.

  A Falkor core runs a moving NAO at the pace of an sm01 core, and the
  fleet at 0.88-0.95x, so per-body pace on the qc pool is close to sm01.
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
  moves islands from the slowest to the least-loaded worker. It uses the
  per-entity costs and the workers' calibrated speeds, with hysteresis and
  a 30 s cooldown per island. This is done:
  [Balanced placement](#balanced-placement).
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

