# Shared Webots fleet: where the physics time goes

Status: measurements and prototypes on the `feat/webots-fleet-pace` branch.
This branch is not for merging as it stands. Another workstream now owns
physics pace and distributed physics, and these numbers are handed over to it.
No robot's neuron I/O (channel names or counts) changes on this branch.

## Summary

- The world runs on one physics thread at an 8 ms step. Real time needs each
  step, including physics, sensors and controllers, to finish within 8 ms of
  wall time.
- The two flies take most of the time. One fly alone costs 17.7 ms of physics
  per 8 ms step, five times one NAO. The cause is its 48 neural output
  channels. Each one is a hinge joint on an invisible 0.1 g sphere that has a
  collision shape. That adds 48 dynamic joints to the 26 of the body itself,
  in one ODE island, and 4.8 g of the fly's 14.2 g.
- The fly is also the only body that forces the 8 ms step. The fly's own world
  uses 8 ms. The worm, fish and hexapod worlds use 32 ms, and the Webots NAO
  demonstration worlds use 20 ms.
- Contacts are not the cost:
  - NAO: 4-8 contact points (soles);
  - worm: 8;
  - fly: 0, because it hovers;
  - fish: 0, because it swims.
- Three cheap changes leave every neuron channel in place. Together they took
  the whole fleet from 0.075-0.095x to 0.61x in fast mode:
  1. The fly's output channels become channel-only joints, as the worm's
     already are. This gives 2.6x on its own.
  2. A 16 ms step gives 2.9x.
  3. Sampling distance and light sensors every 32 ms gives 1.8x.
- Even with all three, the whole fleet ran below real time on this machine.

## How it was measured

- Machine: i9-9880H laptop, 8 cores and 16 threads. Other jobs loaded it
  throughout: three virus scans, Rust builds and a browser, with a load
  average of 11-19.
- Webots: R2025a, `--batch --mode=fast --no-rendering` under Xvfb, one Webots
  at a time, in a 16 GB memory-capped user scope.
- Cameras: effectively off. DeviceMapper cameras were set to 10 s, and the NAO
  camera was set to 10 s by a local patch to `nao_body.hpp`. Rendering here is
  on the CPU, and camera renders would swamp the physics. Production renders
  on sm00's GPU with cameras at 64 ms, so camera cost is not represented here.
- Brains: a local stand-in for the AARNN API (`scripts/pace/standin.py`). It
  admits every frame and returns seeded random outputs on a quarter of each
  network's output channels, so every body is driven.
- Speed: Webots' average speed factor from `--log-performance`, which is
  simulated time over wall time with no real-time cap. In real-time mode the
  pace is about `min(1, speed)`.
- Per-step times come from the same log, as totals divided by steps. They are
  shown in ms per physics step:
  - `phys`: the ODE step, including distance-sensor rays;
  - `pre` and `post`: Webots' pre-physics and post-physics work;
  - `super`: the ecology supervisor;
  - `ctrls`: all robot controllers;
  - `rend`: main-view renders.
  Controllers run in parallel with each other, so the columns overlap and do
  not add up exactly.
- Each run lasted 100 s of wall time. That is 8-40 s of simulated time for
  slow scenes and up to 9 minutes for fast ones.
- Noise: two runs of the same two-NAO world gave 0.56x and 0.85x, and three
  runs of the base fleet gave 0.075-0.095x. Treat differences under about
  1.5x as noise.
- Main-view renders: every 30 s the supervisor saves the world, and each save
  costs a main-view render of 3-4 s on the CPU. This is a local artefact, so
  the `rend` column should be read with that in mind. The save itself took
  10-37 ms.

The harness is in `scripts/pace/`:
- `run_pace.sh` runs one scene;
- `summarise.py` prints the tables;
- `vrml_stats.py` counts the physics load of a PROTO;
- `scenes/*.json` holds the bindings for each scene.

The supervisor's profiler and its clean quit are enabled by
`NM_PACE_PROFILE=1` and `NM_PACE_QUIT_AFTER_WALL_S`.

## Per body, base world (8 ms step)

| Scene | Robots | Speed | phys | pre | post | super | ctrls | rend | Contacts |
|---|---|---|---|---|---|---|---|---|---|
| empty | play area only | 6.79x | 0.2 | 0.2 | 0.1 | 0.7 | 0.0 | 0.2 | - |
| fish1 | zebrafish | 4.44x | 0.6 | 0.2 | 0.2 | 0.8 | 0.3 | 0.2 | 0 |
| nao1 | shared-SNN NAO | 1.43x | 3.4 | 0.3 | 0.8 | 1.0 | 0.6 | 0.8 | 6 |
| worm1 | C. elegans | 0.71x | 2.6 | 0.7 | 2.9 | 5.1 | 1.3 | 1.7 | 8 |
| nao2 | both NAOs | 0.56x, 0.85x | 9.2, 6.3 | 0.3-0.5 | 1.4-1.9 | 1.3-2.6 | 0.8-1.8 | 1.1-1.9 | 6-7 each |
| fly1 | BANC fly | 0.28x | 17.7 | 0.4 | 1.4 | 6.5 | 4.7 | 7.5 | 0 |
| fleet | all six | 0.075-0.095x | 52-67 | 1.6-1.8 | 8.1-9.7 | 21-28 | 16-21 | 12-23 | as above |

Each robot's static load, from `vrml_stats.py`:

| Body | Dynamic solids | Dynamic joints | Collision primitives | Devices | Mass |
|---|---|---|---|---|---|
| Fly (base) | 75 | 74 | 80 (50 spheres) | 74 motors, 26 position, 24 infra-red distance, 4 touch, 2 cameras, accelerometer, gyro | 14.2 g; lightest part 70 mg |
| Fly (channel-only outputs) | 27 | 26 | 32 | unchanged | 14.2 g (output mass folded into the thorax) |
| C. elegans | 25 | 24 | 25 boxes | 120 motors (96 output channels already channel-only), 12 infra-red distance, 4 light, 2 touch | |
| Zebrafish | 10 | 9 | 12 | 33 motors, 24 distance (16 with 3 rays), 2 cameras, 10 immersion | lightest part 0.01 g |
| NAO V5 | not counted (template PROTO) | 24 motorised | not counted | Webots NAO, 25 DOF; the 16 finger joints have no physics | Webots NAO |

## Prototypes

Each prototype was measured on the two-NAO scene and on the whole fleet. Speed
is shown with physics ms per step in brackets.

| Change | nao2 | fleet | fly1 |
|---|---|---|---|
| Base, 8 ms | 0.56-0.85x (6.3-9.2) | 0.075-0.095x (52-67) | 0.28x (17.7) |
| (a) Fly outputs channel-only | same as base (no fly in the scene) | 0.23x (12.1) | 0.70x (1.3) |
| (b) 16 ms step | 1.63x (6.6) | 0.26x (40.1) | 0.75x (14.1) |
| (d) Distance and light sensors every 32 ms | same as base (the NAO path does not use it) | 0.16x (36.2) | not run |
| (a)+(b)+(d) | 1.58x (6.7) | 0.61x (10.6) | 1.60x (1.4) |
| (c) NAO self-collision on, for reference | 0.45x (11.5) | not run | - |

The step-time columns for (b) and the combination are per 16 ms step.

### (a) Coarse fly body: channel-only output joints

The change is in `protos/Drosophila*Robot.proto`. Each of the 48 `dros_o_*`
hinge joints keeps its RotationalMotor, with the same name, range and speed.
Its end point loses the invisible collision sphere and the 0.1 g mass. The
worm's 96 output channels were already built this way. The 4.8 g moves into
the thorax, so the total stays 14.2 g. The controller's hover lift assumes
14 g, so lift and altitude are unchanged.

What it costs in body realism:
- The outputs no longer swing 48 phantom masses or push reaction torques into
  the thorax. Those masses are not fly anatomy, so this is arguably more
  faithful, not less.
- The thorax's inertia now comes from a distributed mass rather than point
  masses about 3 mm out. This is a small change.
- The fly's own mass ratio rises from 26 to 94, still inside what ODE
  handles.
- Device counts and neuron I/O are unchanged.
- I did not change the fly's real collision shapes (legs, wings and body;
  32 primitives). They are already coarse.

### (b) 16 ms basic step

The change is one line in `worlds/shared_fleet_neuroworld.wbt`.

The fly's flight model needs no sub-stepping, because it already scales with
the step length:
- the wing phase;
- the wing and leg response filters;
- the lift controller's vertical speed.

The wing beat is a stylised 7 Hz at either step. Real flies beat at about
200 Hz, which neither step can show.

In these runs every body held at 16 ms:
- the flies hovered at 0.314-0.316 m, with peak root speeds under 0.17 m/s;
- the NAOs stood at about 0.306 m and none fell;
- the worm and fish stayed in place, with no instabilities logged.

What it costs in body realism:
- Joints, contacts and sensors are resolved half as often. Foot strikes,
  bumps and falls are coarser, with more contact softness and penetration.
  Small, fast parts such as fly legs carry a higher risk of passing through
  thin objects.
- The fastest sensor sample becomes 16 ms.
- Not exercised here, and needed before adopting it:
  - the NAO StandUpFromFront and walking primitives (its friction tuning was
    QA'd at 8 ms);
  - NAO-NAO pushing;
  - fly landing and walking contacts (the fly hovered throughout).

### (c) NAO self-collision and contact materials

There is nothing cheaper to take here:
- Self-collision is already off, which is the PROTO default.
- The V5 hand's phalanges have no physics. `degreeOfFreedom 21` is ignored
  for V5 in the R2025a PROTO.
- Soles make at most 4 contact points each, below the default
  `maxContactJoints` of 10, so a lower cap would remove real support points
  and save nothing.

Turning self-collision on, the realistic setting, halves the two-NAO pace
(0.85x to 0.45x). The world does not pay for that realism today. The owner
should know it is a gap: a NAO's arm can pass through its own body.

### (d) Range sensors every 32 ms

`NM_WEBOTS_RANGE_SENSOR_PERIOD_MS` is a controller environment knob. It
re-enables DistanceSensor and LightSensor devices at that period (24 on each
fly, 16 on the worm, 24 on the fish), the same way the existing camera knob
does. Touch, position, accelerometer and gyro sensors stay at the physics
step.

What it costs: a range value is at most 32 ms old when a frame is built. The
brains read one frame per 250 ms (`inference_interval_ms`), so no channel or
count changes, and nothing at the brain's own rate is lost. Changes faster
than 32 ms between frames are lost; changes faster than 250 ms were already
lost.

### Not tried, or inconclusive

- `optimalThreadCount 4`: earlier runs of the base fleet gave 0.15-0.16x
  against 0.10-0.16x on one thread, which is inside the noise. Retry it once
  the flies no longer dominate one island.
- Fewer worm segments: the worm's physics is cheap (2.6 ms). Its supervisor
  and post-physics time is larger, and that needs a profile of its own.
- Cameras on the GPU: this cannot be measured on this laptop.

## Recommendation

1. Take (a). It is the largest single gain, it changes no neuron channel, and
   it removes mass that is not fly anatomy.
2. Take (d) at 32 ms for the bodies driven through DeviceMapper. The brains
   sample every 250 ms.
3. Take (b) only after QA of NAO stand-up and walking, NAO-NAO contact, and
   fly landing and walking at 16 ms. The gain is real, but contact-rich
   behaviour is untested.
4. Keep NAO self-collision off for now, and record it as a realism gap.
5. All six bodies at once still ran at 0.61x here with (a)+(b)+(d). A
   real-time whole fleet on one physics thread on sm00 likely needs the
   distributed-physics work, or holding back bodies. Keep the rollout order
   (second NAO first, flies last) and the pace check after each stage.

These numbers come from a loaded laptop with CPU rendering and short runs.
Ratios between variants transfer better than the absolute speeds. Re-measure
on sm00 before deciding.
