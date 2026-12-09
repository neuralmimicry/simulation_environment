# Shared SNN embodiment: NAO humanoid in an interactive play area

The AARNN shared brain, network `neuralmimicry-shared-snn`, is embodied in the
persistent shared Webots world by a NAO humanoid. The robot slot is
`AARNN_NETWORK_SHARED_SNN`. It lives in a walled play area in the open south
half of the room habitat, which is the habitat that `sim/content/catalog.json`
assigns to the `nao` profile. The network keeps its trained I/O contract of
32 sensory and 16 output channels. The robot explores whenever AARNN admits
its sensory frames. While the brain answers a stimulus mirrored from Gail,
AARNN defers frames, and the NAO stops starting new actions and stands.

A second NAO, slot `AARNN_NETWORK_NAO_0`, embodies the network `nao_0` on the
same 32/16 contract and shares the play area, so the two can meet, push each
other and sense each other (see [Two NAOs](#two-naos)). The site profile holds
it back from the scene until the rollout releases it
(`simulation_environment_webots_held_back_slots`).

This replaces the earlier embodiment, which reused a Hexapod and drove 32 of
its raw sensors and 16 of its 18 motors directly. The channel semantics change
with the body, but the dimensions do not, so the trained network state still
loads. The network now has to learn what the new channels mean.

## Body control

The controller is `webots_world/controllers/nm_api_robot_controller`. It
recognises a NAO by its devices and handles it without `DeviceMapper`. This
avoids enabling both 160x120 cameras at the 8 ms physics rate. It also avoids
mapping silent, mid-range (0.5) outputs onto joints, which would fold the
biped.

| Piece | File | Role |
|---|---|---|
| `NaoSenses` | `nao_senses.hpp` | 32 encoded channels (table below) |
| `NaoEffectors` | `nao_effectors.hpp` | 16 descending commands, votes, hysteresis, stand pose |
| `NaoSafety` | `nao_safety.hpp` | fall detection, self-righting and reset policy |
| `NaoBody` | `nao_body.hpp` | Webots glue: devices, motion playback, posture slewing, resets, eye LEDs |
| `ExplorationGate` | `exploration_gate.hpp` | AARNN deferral (HTTP 202) parsing and pause/resume logging |

The binding selects these contracts with
`sensory_encoder: nao_senses_v1` and `motor_decoder: nao_descending_v1`.
`auto` resolves to them for a NAO body. A NAO bound with `devices` is
refused.

### 32 sensory channels (`nao_senses_v1`)

`input_spike_threshold` (0.5) turns a channel into an AER input spike. Every
channel is a graded [0, 1] value whose 0.5 crossing is the documented event.
Transient events are peak-held so that a frame sampled every ~100 ms still
sees them: bumpers for 250 ms, rotation rates and retinal events for 200 ms.

| # | Name | Spike when | Source and encoding |
|---|---|---|---|
| 0 | `sonar_left_near` | left echo < 0.50 m | `Sonar/Left`, (0.75 − d)/0.5 |
| 1 | `sonar_left_mid` | left echo 0.50–1.50 m | triangle band centred at 1.0 m |
| 2 | `sonar_right_near` | right echo < 0.50 m | `Sonar/Right` |
| 3 | `sonar_right_mid` | right echo 0.50–1.50 m | triangle band |
| 4 | `bumper_lfoot_left` | pressed | `LFoot/Bumper/Left`, 250 ms hold |
| 5 | `bumper_lfoot_right` | pressed | `LFoot/Bumper/Right` |
| 6 | `bumper_rfoot_left` | pressed | `RFoot/Bumper/Left` |
| 7 | `bumper_rfoot_right` | pressed | `RFoot/Bumper/Right` |
| 8 | `load_lfoot` | left sole ≥ 25 % body weight | `LFsr` z force / 50.5 N |
| 9 | `load_rfoot` | right sole ≥ 25 % body weight | `RFsr` z force |
| 10 | `load_shift_left` | ≥ 65 % of sole load on the left | only with ≥ 30 % body weight on the soles |
| 11 | `load_shift_right` | ≥ 65 % of sole load on the right | |
| 12 | `tilt_forward` | torso pitched forward ≥ 0.12 rad | low-passed accelerometer gravity (otolith) |
| 13 | `tilt_backward` | pitched backward ≥ 0.12 rad | |
| 14 | `tilt_left` | rolled left ≥ 0.12 rad | |
| 15 | `tilt_right` | rolled right ≥ 0.12 rad | |
| 16 | `yaw_rate_left` | turning left > 0.20 rad/s | torso heading rate, 200 ms hold |
| 17 | `yaw_rate_right` | turning right > 0.20 rad/s | |
| 18 | `pitch_rate_forward` | gyro pitch forward > 0.5 rad/s | `gyro` y, 200 ms hold |
| 19 | `pitch_rate_backward` | gyro pitch backward > 0.5 rad/s | |
| 20 | `head_yaw_left` | head turned left ≥ 0.25 rad | `HeadYawS` |
| 21 | `head_yaw_right` | head turned right ≥ 0.25 rad | |
| 22 | `head_pitch_down` | head down ≥ 0.12 rad | `HeadPitchS` (positive is down) |
| 23 | `head_pitch_up` | head up ≥ 0.12 rad | |
| 24 | `vision_on_left` | ≥ 4 % of the left third's retina cells brightened | `CameraTop` (80x60 at 64 ms) pooled into 16x12 cells; a cell fires when its log luminance moves ≥ 0.12 from its own 400 ms adapting baseline |
| 25 | `vision_on_centre` | ≥ 4 % of the centre third's cells brightened | |
| 26 | `vision_on_right` | ≥ 4 % of the right third's cells brightened | |
| 27 | `vision_off_left` | ≥ 4 % of the left third's cells darkened | |
| 28 | `vision_off_centre` | ≥ 4 % of the centre third's cells darkened | |
| 29 | `vision_off_right` | ≥ 4 % of the right third's cells darkened | |
| 30 | `gait_efference` | a locomotor primitive is executing | efference copy |
| 31 | `posture_alarm` | torso > 45° from upright, or self-righting | vestibular alarm |

The retina behaves like a sheet of ON/OFF ganglion cells. A small object
moving across the view brightens cells at its leading edge and darkens them
at its trailing edge. Slow day-night light drift adapts away, and black
start-up frames are ignored. An earlier mean-luminance-per-third encoding was
rejected in QA: it averaged away the rover and the balls, and produced about
50 events in about 5,000 frames, none of them OFF.

Device facts were measured in Webots R2025a, not assumed:

- The `Nao.proto` gyro has no z axis (it reads NaN).
- Its inertial unit is mounted with `yAxis FALSE`, which drops the vertical axis.
- The yaw rate therefore uses the torso heading from the supervisor API, as a
  stand-in for the semicircular canals.
- The accelerometer is mounted rotated by π about x. The torso frame reads
  (ax, −ay, −az); upright gives (0, 0, +g).
- The model has no head or hand touch sensors.

### 16 descending commands (`nao_descending_v1`)

The brain issues descending commands. Pattern generators (the Webots R2025a
NAO motion files) and postural control execute them. Each output spike adds
one unit to a leaky trace for its channel. Traces saturate at 3 units, so a
long burst stops driving the body within a few seconds of the network
falling silent.

| # | Name | Effect |
|---|---|---|
| 0 | `gaze_left` | head yaw left, 0.35 rad per unit, at most 0.9 rad (agonist of 1) |
| 1 | `gaze_right` | head yaw right (agonist of 0) |
| 2 | `gaze_up` | head pitch up, at most 0.35 rad (agonist of 3) |
| 3 | `gaze_down` | head pitch down, at most 0.30 rad |
| 4 | `walk_forward` | vote for `Forwards.motion` |
| 5 | `walk_backward` | vote for `Backwards.motion` |
| 6 | `turn_left` | vote for `TurnLeft40.motion` |
| 7 | `turn_right` | vote for `TurnRight40.motion` |
| 8 | `sidestep_left` | vote for `SideStepLeft.motion` |
| 9 | `sidestep_right` | vote for `SideStepRight.motion` |
| 10 | `left_arm_raise` | lift the left arm forward from the stand pose, at most 1.2 rad |
| 11 | `left_arm_lower` | swing the left arm back, at most 0.3 rad |
| 12 | `right_arm_raise` | lift the right arm, at most 1.2 rad |
| 13 | `right_arm_lower` | swing the right arm back, at most 0.3 rad |
| 14 | `hold_still` | inhibits the start of any new primitive (it never aborts one) |
| 15 | `hand_wave` | vote for `HandWave.motion` |

How primitives are chosen and run:

- **Vote.** Votes decay with a 2.5 s time constant. The leading vote starts
  its primitive once none is running and a 300 ms standing settle has passed.
  One fresh spike is enough.
- **Conflict.** Near-equal opposing votes cancel, for example forward against
  backward. A dominant `hold_still` blocks the start.
- **Completion.** A primitive always runs to completion, because stopping
  mid-stride drops the NAO.
- **Hysteresis.** The previous primitive gets a 1.25× continuation bonus. A
  sustained command therefore chains steps without dithering.
- **Joint ownership.** Joints that the playing motion file controls are left
  to it. Gaze and arm offsets apply to the joints the motion does not use.

With no active command, the NAO holds the walk-ready stand pose shared by the
motion files' first and last frames: bent knees with hip = ankle = −knee/2,
and arms at the sides. Leg joints slew together along a straight line in
joint space, so the torso stays upright while the robot crouches. No joint is
ever sent a mid-range target.

### Exploration gating (AARNN deferral)

`POST /api/simulation/aer/inject` may answer 2xx (normally 202) with
`{"status":"deferred","reason":...,"retry_after_ms":...,"llm_mirror":{...}}`.
The frame was not injected. On a deferral the controller:

- does not read `/api/activity`;
- starts no new primitive and drops stale votes and gaze/arm offsets;
- lets a running primitive finish, then stands;
- sends its next, newest frame no sooner than `retry_after_ms`, clamped to
  250–30000 ms (2000 ms when the hint is missing).

A 2xx reply without `status`, which is what today's server sends, is an
admitted frame. The 4xx and 5xx retry classes are unchanged. Transitions are
logged once each:

```
[nm_api_robot] exploration paused robot=... network=... reason=llm_mirror_active retry_after_ms=1800 deferred_frames=1 ...
[nm_api_robot] exploration resumed robot=... network=... paused_ms=... deferred_frames=...
```

An `llm_mirror` object in either reply is logged when its `active` state
changes; it is used for logging and state only. The eye LEDs show the state:
blue while exploring, amber while paused for Gail, red when fallen or
self-righting.

### Safety and resilience

- **Fall detection.** A fall is a torso tilt above 50° sustained for 2 s,
  using the low-passed accelerometer.
- **Face-down falls.** The controller plays `StandUpFromFront`, up to 2
  attempts. Before each attempt it eases the limbs into the motion's prone
  first frame over 1 s, because `Motion::play()` would snap every joint there
  at once.
- **Back falls, side falls and failed stand-ups.** The supervisor API rights
  the NAO where it lies: same x and y, pad height, current heading. It places
  each hinge in the stand pose (`setJointPosition`), sets translation and
  rotation, and calls `resetPhysics()`. A NAO that has walked out of the pen
  into another habitat therefore stays there.
- **Leaving the world.** A NAO that leaves its region, or drops 0.6 m below
  its pad, is reset the same way but on its home pad. The region is the whole
  shared ground (x −9.8…9.8, y −8.8…8.8), so this only catches a body that
  falls off the world, not one that explores.
- **Home pad.** The pad and region come from the robot's `customData`
  (`nm_home`), so they survive world snapshots.
- **Reset rate limit.** Resets are at least 15 s apart. The interval doubles
  while resets keep failing, up to 120 s, and 30 s of stable standing clears
  the back-off.
- **Non-blocking.** Every decision runs on simulation time inside the step
  loop, and HTTP stays on the worker thread.

Two physics settings were needed. The world adds `NAO foot material`
(friction 7, as in the Webots NAO demonstration worlds) and `NAO material`
for the shell (friction 0.5). In local QA, `StandUpFromFront` succeeded on the
first attempt with shell friction 0.5, but stalled with friction 1.0 to 3.0.

## The play area

The play area is a 2.90 m x 2.55 m pen with walls 0.40 m tall, inside the
room habitat (world x −2.05…0.85, y −6.90…−4.35). Two 0.8 m doorways, in the
north wall (world x −0.25…0.55) and the east wall (y −6.025…−5.225), let the
NAOs walk out into the rest of the room and on to the other land habitats,
and let other robots in. Its static structure is
`webots_world/protos/NmNaoPlayArea.proto`:

- walls with dark vertical stripes for optic flow and retinal events, and the
  two doorways;
- a dark play mat;
- a 5 cm step with a 4.8° ramp;
- the wall stub that carries the gate.

Everything else is a top-level `DEF NM_PLAY_*` node in
`shared_fleet_neuroworld.wbt`. That lets the ecology supervisor drive these
objects, and its 30 s world snapshot persists their poses and states. Layout,
schedules and limits are in `webots_world/configs/nao_play_area.json`.

| Element | What it is | How it reacts |
|---|---|---|
| Balls | red r 0.09 m 0.25 kg, yellow r 0.065 m 0.1 kg, blue r 0.13 m 0.3 kg | roll when walked into or kicked; damped to stop |
| Blocks | white 0.16 m cube 0.3 kg; black 0.14x0.14x0.28 m 0.35 kg (topples); orange crate 0.30x0.20x0.20 m 0.8 kg | slide or topple; change colour when bumped |
| Skittle | 0.40 m cylinder, 0.2 kg | topples when hit; changes colour |
| Roller | green 0.30 m cylinder lying down, 0.4 kg | rolls when pushed |
| Gate | 0.5 m leaf on a spring hinge, 0.5 kg | swings when pushed; springs back closed |
| Button | 0.30 m pad and lamp | each new contact toggles the lamp (light and bulb) and the pad colour |
| Dock | 0.22 m pad, beacon bar and light | while either NAO rests on it, charge rises (full in 20 s), drains over 10 min, and the pad glow, bar height and light scale with it |
| Rover | magenta rolling robot, r 0.10 m, 0.8 kg | wanders between waypoints; every fourth one stops 0.6 m in front of a NAO that is inside the pen, taking the two NAOs in turn |
| Ramp and step | 4.8° ramp onto a 5 cm platform | balls roll off it; a tilt challenge |

### Supervisor behaviour

The ecology supervisor (`play_area.hpp`, `play_area_runtime.hpp`) does the
following each step. All of it is non-blocking field I/O.

- **Rover.** It drives the rover with a bounded force of at most 3 N towards
  the current waypoint, at 0.22 m/s cruise. It picks a new waypoint every 10
  world seconds, or sooner when the rover is blocked for 4 s.
- **Button and dock.** It reads the two 8 mm contact pads, which are
  `TouchSensor` children of the supervisor robot. The button toggles on each
  new contact from any body, with a 1 s debounce. The dock only charges for
  a NAO, as an innate contact effect. Nothing pulls a NAO towards the dock,
  and the controller never steers to a target: whether a NAO comes back is
  for its network to learn.
- **Bumps.** It changes a block's colour when it starts moving after resting
  for at least 1 s. Its own moves never count as bumps.
- **Nudges.** Every 45–75 world seconds it nudges one resting ball at
  0.35–0.6 m/s roughly towards the pen centre. A ball within 0.6 m of any
  robot is never nudged.
- **Rearrangement.** Every 8 world minutes it moves one resting object to a
  clear spot at least 1 m from every robot, for novelty.
- **Upkeep.** After a 2 s grace it returns an object to its home if the
  object has left the pen, fallen below the floor, or come to rest on a wall
  top. Returns are rate-limited to one per object per 30 s and one overall
  per 3 s, and never happen while a robot stands on the object's home. A tall
  object left lying for 3 minutes, with every robot away, is stood back up in
  place.
- **Who counts.** The two NAOs (`occupants` in `nao_play_area.json`) are the
  residents: the rover visits them and the dock charges them. Every robot
  whose name starts with `AARNN_` (`keep_clear_robot_prefix`) is kept clear
  of nudges, rearrangements and returns, so a visiting worm or fly is never
  hit by a moved object. The supervisor resolves both lists once, after it
  has removed the unbound robot slots.
- **Logging and persistence.** It logs each return, the first toggles and
  contacts, and a 10-minute summary. Schedules are derived from the shared
  world clock, so a restart needs no extra persisted state. The lamp state,
  dock charge, colours and poses all persist in the world snapshot.

### What the NAO senses in the play area

| Interaction | Channels it excites |
|---|---|
| Walls, skittle, tall block, crate and the rover in front | sonar near/mid (0–3) |
| Rover, rolling balls, toppling skittle, lamp toggle, dock glow, colour changes | vision ON/OFF (24–29) |
| Kicking a ball or walking into a block | foot bumpers (4–7), load shift (10–11) |
| Ramp, step, pushes and stumbles | tilt (12–15), pitch rate (18–19) |
| Turning towards something | yaw rate (16–17), retinal events |
| Gazing | head proprioception (20–23) and the retinal events that the head movement causes |

The button and dock pads are 8 mm high and are not separately sensed. Their
effects (lamp light, dock glow) reach the NAO through vision.

## Two NAOs

`AARNN_NETWORK_NAO_0` starts on its own pad at (−1.65, −5.3), facing east
towards the shared SNN's NAO, about 2 m away. Both use the same body model,
channel tables and safety rules. They can walk into each other, push each
other and the play objects, and leave through either doorway.

What each NAO can sense of the other is limited, and this should be read
before drawing conclusions from their encounters:

- **Sonar.** The other NAO excites sonar near/mid like any obstacle in front
  of the chest sonars.
- **Vision.** It moves and so produces ON/OFF retinal events, as the rover
  does. The retina is three coarse strips of `CameraTop`; it does not
  recognise a body.
- **Touch.** The R2025a Webots `Nao` has no head or hand touch sensors. A
  push is felt only through the foot bumpers, the sole load and load shift,
  and the tilt and rate channels.

AARNN's MuJoCo perception check (aarnn_rust `docs/lec-crow-delivery.md`, NPC
teacher experiments) found the same: the sonars detect another NAO-sized
body, the cameras barely register it, and so a NAO cannot yet tell a
conspecific from a wall. Conspecific recognition is the missing sense for
imitation between the two.

## Deployment notes

- **Fresh scene.** The world source, the PROTO graph and the binding all
  change. `start-world.sh` therefore computes a new source revision, keeps
  the previous runtime snapshot as `shared_fleet_neuroworld.wbt.pre-<rev12>`,
  and starts from the source world. The ecology supervisor preserves the
  shared world clock separately, and each NAO starts on its home pad.
- **Restart.** The Ansible sync marks the world, PROTOs, controllers and
  configs as changed, so a normal `playbooks/shared_world.yml` run rebuilds
  both controllers and restarts `nm-webots-shared-world.service`.
- **Unit and template changes.** The unit gains `NM_WEBOTS_PLAY_AREA_FILE`.
  `fleet.json` gains `nao_motions_dir` and per-robot
  `sensory_encoder`/`motor_decoder`.
- **Role checks.** The role asserts the NAO motion files exist under
  `simulation_environment_webots_nao_motions_dir` before it builds. It also
  validates that a NAO binding keeps 32/16 and the NAO contracts.
- **First-start fetch.** The NAO model is an R2025a `EXTERNPROTO` URL. The
  first start on a host fetches it into the Webots asset cache under the
  service's `HOME`.
- **Link order.** The API controller now links `libController` ahead of
  libcurl. `libController` exports an unversioned `SHA1` that
  `wb_robot_init` calls. When OpenSSL's `libcrypto`, pulled in by libcurl, is
  searched first, the controller crashes inside `wb_robot_init` before
  `main` runs. This was reproduced on Ubuntu 26.04.

## Verification

`scripts/qa/probe_shared_nao_body.py --scenario flat|shared|fall|speed`
runs Webots headless (`--batch --mode=fast --no-rendering`) against a scripted
local AARNN stub, one scenario per process. The stub returns plain 2xx for
admitted frames, 202 deferrals, and chosen output indices. That proves
plumbing, body control and world interaction, not trained-network behaviour.

Local results from 2026-12-01:

- **Environment.** Ubuntu 26.04 laptop, Webots R2025a, Mesa llvmpipe under
  Xvfb, 12 GB memory cap. The host was heavily loaded by other work (load
  average 15–34).
- **Alignment.** 32 senses / 16 commands connected with the NAO contracts.
  24 of 24 joints and 8 of 8 motion primitives loaded. Frames used spike
  indices 0–31 only.
- **Flat floor.**
  - Silent: 0.000 m displacement.
  - `walk_forward` for 22 s: 0.70 m.
  - `turn_left` for 16 s: +3.17 rad.
  - Upright 100 % throughout.
  - Gaze-left commands turned the head: `head_yaw_left` appeared in 69 of
    72 frames.
- **Deferral.**
  - 4 deferred POSTs, never closer than 1.8 s apart.
  - 0 activity reads while deferred.
  - The running step finished; the NAO then stood still for 23 s (0.000 m).
- **Falls.**
  - Pushed face down three times: upright again (≥ 5 s) after 6.9 s by
    `StandUpFromFront`, and after 9.6 s and 15.7 s by a reset when the
    stand-up tipped backwards or failed twice.
  - Laid on its back: reset once the 15 s rate limit allowed; upright 9.8 s
    after being laid down.
- **Play area, NAO walking into it.** It pushed the red ball 0.38 m ahead of
  it, knocked the skittle over (displaced 0.49 m; its colour changed), and
  caught the gate, which swung 0.33 rad and sprang back to 0.
- **Rover.** It covered 14.7 m in 148 s and was moving 72 % of the time.
- **Upkeep.** A ball thrown over the wall was returned home after 2.06 s.
- **Button.** Each new contact toggled the lamp: on for a ball, off for the
  NAO stepping on it (plus two toggles by rolling bodies).
- **Dock.** 25 s with the NAO on it raised the charge to 1.0 and the light
  from 0.05 to 0.65.
- **Senses, mean input spikes per frame, without objects (flat floor) → with
  objects (play area):**
  - Standing: vision 0 → 0.07–0.23 ON and 0.04–0.23 OFF (the rover moving
    in view).
  - Walking: sonar 0 → 1.16, bumpers 0 → 0.04.
  - Turning: sonar 0 → 1.79, vision ON/OFF 0.9/0.6 → 1.7/1.8 (wall stripes).
- **Simulation cost, 40 s fast-mode runs with silent output.** CPU seconds of
  the whole Webots process tree per simulated second:

  | World | CPU-s per sim-s | Speed |
  |---|---|---|
  | Before: Hexapod body | 22.1 | 0.06x |
  | NAO, no play area | 4.8 | 0.34x |
  | NAO and play area | 6.3 | 0.23x |

  The old body's camera was enabled at the 8 ms physics step through
  `DeviceMapper`, so the scene was rendered every step. Here, llvmpipe renders
  in software; on sm00's GPU the absolute numbers will be lower. The play
  area's own cost is about +1.5 CPU-s per sim-s over the bare NAO.
