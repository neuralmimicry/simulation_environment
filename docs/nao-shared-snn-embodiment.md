# Shared SNN embodiment: NAO humanoid in an interactive play area

The AARNN shared brain, network `neuralmimicry-shared-snn`, is embodied in the
persistent shared Webots world by a NAO humanoid. The robot slot is
`AARNN_NETWORK_SHARED_SNN`. It lives in a walled play area in the open south
half of the room habitat, which is the habitat that `sim/content/catalog.json`
assigns to the `nao` profile. The network keeps its trained I/O contract of
32 sensory and 16 output channels. The robot explores whenever AARNN admits
its sensory frames. While the brain answers a stimulus mirrored from Gail,
AARNN defers frames, and the NAO stops starting new actions and stands.

A second NAO, slot `AARNN_NETWORK_NAO_0`, shares the play area. Its brain is
the `nao_0` network: the NAO+ body network (aarnn_rust
`configs/networks/nao_plus_body.network.json`) registered in the same
distributed AARNN engine and reached through the same AARNN API path. That
network has a neuron for every sensor and actuator channel of the body
(403 in, 65 out), and the body drives it through those labelled channels.
See [The second NAO](#the-second-nao).

Both NAOs are NAO+ bodies (`webots_world/protos/NaoPlus.proto`): the Webots
NAO plus head microphones, ear loudspeakers, head and hand touch pads and the
chest button. See [NAO+](#nao-neuralmimicrys-nao).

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

The brain issues descending commands. Pattern generators (the Webots NAO
motion files) and postural control execute them. Each output spike adds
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
  rotation, and calls `resetPhysics()`. With two NAOs in the pen, righting in
  place never puts one back on a pad the other may be standing on, and a NAO
  that has walked out of the pen into another habitat stays there.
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

## The second NAO

| | Shared SNN's NAO | Second NAO |
|---|---|---|
| Slot | `AARNN_NETWORK_SHARED_SNN` | `AARNN_NETWORK_NAO_0` |
| Network | `neuralmimicry-shared-snn` | `nao_0` |
| Home pad | (0.35, −5.62), facing west | (−1.65, −5.30), facing east |
| Sampling | fleet-wide 100 ms | 250 ms (`inference_interval_ms`) |
| Body | NAO+ (its NAO+ devices unconnected) | NAO+ |
| Contract | `nao_senses_v1` / `nao_descending_v1` (32 / 16) | `nao_proto_labels_v1` / `nao_proto_joints_v1` (403 / 65) |
| Cameras | CameraTop, 16x12 retina pooled to 6 channels, 64 ms | both, 8x6 ON/OFF cells each, `camera_interval_ms` |
| Reset region | the pen | the pen |

- **Meeting.** The two home pads are about 2 m apart and face each other, so
  each NAO starts inside the other's sonar and camera range. They can push,
  bump and see each other, and nao_0 can hear the other's footsteps and
  contacts once the world runs with simulated acoustics. Neither has a
  conspecific sense: the other NAO is sonar echoes, retinal events, sound and
  contact, like any moving object.
- **Play area.** Both NAOs are play-area `occupants`. The rover takes turns
  visiting whichever NAO is inside the pen; either NAO's own contact charges
  the dock; nudges, rearrangement and upkeep keep clear of every robot whose
  name starts with `AARNN_`.
- **Brain.** `nao_0` must be granted to the `webots` principal
  (`simulation_environment_webots_peripheral_input_grants` here and the web
  UI's `NM_PERIPHERAL_INPUT_GRANTS_JSON` in swarmhpc) and registered in the
  engine (swarmhpc `continuum_tenant_aarnn` fleet network `nao_0`). The
  shared SNN's mirror hold is unchanged: Gail's mirror defers only the
  shared SNN's frames.
- **I/O.** See [nao_0's channels](#nao_0s-channels-one-neuron-per-device).
- **Before the brain is there.** The body stands. A missing grant (HTTP 403)
  parks the input session for 30 s, doubling to 10 min (`input session
  parked`); a granted but unregistered network (HTTP 503) retries the same
  frame with backoff (`retrying same sensory frame`). When the grant or the
  network appears the robot picks it up without a world restart (`input
  session resumed`).
- **Cost.** The NAO shares the world's one physics thread. Measured locally
  in real-time mode (i9-9880H, software rendering, load average 30–35 from
  other work, so only the ratios carry over):

  | World | CPU-s per sim-s | Pace |
  |---|---|---|
  | Shared NAO alone | 8.1 | 0.21x |
  | Both NAOs, nao_0 cameras every 64 ms | 17.1 | 0.07x |
  | Both NAOs, cameras every 256 ms (site binding) | 12.1 | 0.12x |
  | Both NAOs, cameras every 1024 ms | 11.0 | 0.14x |

  The second body and its controller cost about 3 CPU-s per sim-s. Its
  cameras cost about 1 at 256 ms and 6 at 64 ms. nao_0 samples every 250 ms,
  so faster cameras add cost without more vision input: mean vision spikes
  per frame were 1.15 at 64 ms and 1.31 at 256 ms. Check `world clock pace`
  on sm00 after the deploy.

  NAO+ against the stock NAO (11 Dec). Setup:
  - Both NAOs used the same body.
  - nao_0 was bound at 403 / 65, babbling (random vocal-muscle spikes every
    0.5 s) and hearing itself through `NM_NAO_STUB_ACOUSTICS=1`.
  - Each run was 20 sim-s.
  - The runs went in the order NAO+, stock NAO, NAO+, at load average 23–28.

  | Body (both NAOs) | CPU-s per sim-s | Pace |
  |---|---|---|
  | NAO+, first run | 25.6 | 0.055x |
  | Stock NAO | 16.9 | 0.106x |
  | NAO+, second run | 12.5 | 0.125x |

  The two NAO+ runs differ by a factor of two, more than NAO+ and the stock
  NAO differ. The host load sets these numbers, and NAO+ adds no cost this
  measurement can resolve.

  I sampled each process during the second NAO+ run:
  - The simulator used about 0.96 cores.
  - Each robot controller used at most 2 CPU-s in the whole run, under
    0.1 CPU-s per sim-s. For nao_0 that includes the cochlea, the voice and
    the stub acoustics.

  The ten touch pads per robot are small bumper boxes without physics.

### nao_0's channels: one neuron per device

Owner rule (11 Dec): a NAO network has at least one sensory or motor neuron
for every physical sensor and actuator of the robot. No device is dropped or
merged to fit, and channels are never aligned by position. `nao_0`'s network
is generated from the Webots R2027a `Nao.proto` and `NaoPlus.proto` by
aarnn_rust `scripts/build_nao_network_json.py --body-io naoplus`. Its first
253 inputs and 57 outputs are the stock NAO's (bit-identical to the earlier
`--body-io webots_body` network); the NAO+ channels follow. It names each
neuron after its device channel, and
`webots_world/configs/nao_connectome_labels.json` carries those names in
network order (`scripts/export_nao_channel_labels.py` writes and checks it).
The controller matches channels by name (`nao_label_contract.hpp`): frame
index *i* is label *i*, and output *j* drives the motor or LED channel named by
label *j*. A label with no device on the body stays silent and is reported in
the startup log, as is any device channel without a label
(`uncovered_devices`). `scripts/check_shared_world_contract.py` fails if any
device channel of the simulated NAO+ lacks a neuron, if the label file was not
generated from this repository's `NaoPlus.proto`, or if it has fewer than 8
cochlear bands per microphone.

| Webots device (104 enumerated) | Neurons | Encoding |
|---|---|---|
| CameraTop, CameraBottom (80x60) | 192 in | DeviceMapper camera event encoder, 8x6 ON/OFF cells per camera; events held for the frame |
| 40 joint PositionSensors (`<joint>S`, incl. L/RPhalanx1-8S) | 40 in | DeviceMapper angle scale (−π..π → 0..1) |
| 4 foot bumpers | 4 in | 0/1, events held for the frame |
| LFsr, RFsr (3-axis force) | 6 in | ±100 N → 0..1 |
| Sonar/Left, Sonar/Right | 2 in | range, nearer is higher |
| accelerometer, gyro | 6 in | ±20 m/s², ±10 rad/s; `gyro.z` reads NaN (disabled in the proto) and stays silent |
| inertial unit | 3 in | roll, pitch, yaw on the angle scale; roll reads +π/2 when upright (the unit is mounted rotated) |
| 40 RotationalMotors (incl. phalanges) | 40 out | joint drive below |
| 7 LEDs (chest, eyes, feet RGB; ears single colour) | 17 out | one channel per colour component; brightness follows a decaying spike trace (600 ms) |
| NAO+: 3 head pads, 3 pads per hand, chest button | 10 in | 0/1 contact, events held for the frame |
| NAO+: 4 head microphones | 128 in | per microphone 16 cochlear bands (100–7000 Hz, ERB-rate spaced), each a sustained level and an onset (event) |
| NAO+: binaural (from the 4 microphones) | 12 in | ITD low and mid bands, ILD high bands; left/right/front/rear, two-channel code |
| NAO+: 2 ear speakers | 8 out | vocal muscles of one vocal tract that sounds through both speakers |

GPS and the radio emitter/receiver have no NAO V6 counterpart and get no
neurons. The only NAO V6 detail still missing is the foot FSR cells: Nao.proto
models one 3-axis force sensor per foot (read as `<foot>Fsr.x/y/z`), not
four cells.

**Joint drive (`nao_joint_drive.hpp`).** Each joint output is a muscle that
moves its joint away from rest, towards the side with more room. A spike adds
to a decaying trace (600 ms, capped at 3 spikes). The target is the rest pose
plus the joint's excursion times trace/3. Excursion caps keep the biped
upright: legs ±0.10 rad, head and arms 0.6, wrists 0.8, and the fingers their
full range. The safety layer is unchanged: fall detection, self-righting,
resets and bounds. A silent network stands. While AARNN holds `nao_0`, the
traces clear and the body rests at the stand pose.

**LED drive (`nao_led_drive.hpp`).** The network lights the chest, ear and
foot LEDs. It lights the eyes while it explores. The status colours take the
eyes back while the robot is fallen or self-righting (red), held (amber) or
unbound (grey).

**Sampling.** Contact and range sensors are read every 32 ms, the IMU every
control step and the cameras every `camera_interval_ms` (site binding). The
camera cost is in [Cost](#the-second-nao).

## NAO+: NeuralMimicry's NAO

`webots_world/protos/NaoPlus.proto` is our own NAO body template. It derives
from the Webots R2027a `Nao` PROTO through `EXTERNPROTO` and Nao's extension
slots and copies nothing from it (Nao.proto is "Licensed for use only with
Webots"; NaoPlus.proto itself is MIT). NAO is a trademark of its owner; NAO+
is a simulation model, not a SoftBank or Aldebaran product. Every device of
the stock NAO is kept. NAO+ adds the NAO V6 devices the Webots model lacks:

| Device | Name | Where (slot frame, m) |
|---|---|---|
| 4 Microphones | `Microphone/FrontLeft`, `FrontRight`, `RearLeft`, `RearRight` | Aldebaran's NAO V5/V6 positions (V6 lists the same four, front/rear by left/right), +x pointing away from the head |
| 2 Speakers | `Speaker/Left`, `Speaker/Right` | in the ears, ±0.07 m, +x outward |
| 3 head TouchSensors | `Head/Touch/Front`, `Middle`, `Rear` | along the crown, 35° apart |
| 3 TouchSensors per hand | `LHand/Touch/Back`, `Left`, `Right`; `RHand/...` | back and sides of the hand |
| chest button | `ChestBoard/Button` | over the chest LED |

Nao (R2025a and R2027a alike) puts its hand slot on the first finger phalanx, so the hand pads
sit on the back of the open hand and move with that finger as it closes. The
pad and speaker positions are placed on the model's surfaces where the V6 has
them, so they are approximate. `extraBodySlot`, `extraHeadSlot`,
`extraLeftHandSlot` and `extraRightHandSlot` keep the slots usable.

**Sound in the world.** Hearing and voice use the standard Microphone and
Speaker devices. Stock Webots R2027a returns no microphone audio and plays
only files or text through a Speaker. NeuralMimicry's Webots build
(neuralmimicry/webots, `feat/simulated-acoustics`) propagates sound to
microphones as PCM, with delay, attenuation, directivity, occlusion and
reverb, and streams controller PCM through speakers. The controller is
written against its interface:

- Microphones (C API; R2027a's C++ API has no Microphone class, so
  `getDeviceByIndex` returns null for them and every device loop skips
  nulls). Enabled every 32 ms, each delivers all samples since the previous
  delivery: mono, 16 kHz int16 by default (`wb_microphone_get_sample_size` is
  in bytes). The four share one sample clock, so interaural delays are
  physical. `NM_NAO_MIC_SAMPLE_RATE_HZ` and `NM_NAO_MIC_SAMPLE_FORMAT`
  (`int16`/`float32`) follow a world that changes the fork's `sampleRate` or
  `sampleFormat`; a rate that is a multiple of 16 kHz is decimated
  (Butterworth low-pass), any other is heard at its own rate.
- Speakers: `wb_speaker_stream_samples` takes one control step (8 ms, 128
  samples) of mono float PCM per step, gapless, with
  `wb_speaker_get_stream_queue` for flow control (a queue above four steps
  drops the block). Both are weak symbols: on stock Webots the controller
  still links and runs, and the voice is synthesised but not played.
- A robot hears its own speakers. Without simulated acoustics the hearing
  channels read zero, and the controller says so once
  (`nao+ audio ... microphone_source=none`). `NM_NAO_STUB_ACOUSTICS=1` feeds
  the robot its own voice at its microphones instead (delay and 1/r level
  from each speaker to each microphone, -70 dBFS noise floor), for tests and
  cost measurements only.

**Hearing (`nao_hearing.hpp`).** A cochlea-like encoding in the controller:

- Per microphone, 16 fourth-order gammatone filters (bandwidth 1.019 ERB),
  centres equally spaced on the ERB-rate scale from 100 Hz to 7 kHz, run as
  complex baseband filters so each band gives its envelope and phase.
- Per band, a tonic and a phasic fibre: `<mic>/erbNN.sustained` is the band
  level over 20 ms, −70..−10 dBFS mapped to 0..1; `<mic>/erbNN.onset` is the
  rise over a 60 ms adapted level (12 dB for 1), an event held for the frame.
- Binaural brainstem stages, since a frame every 250 ms cannot carry
  sub-millisecond timing: `Hearing/ITD/<low|mid>.<left|right|front|rear>_leads`
  is the interaural time difference from each band's interaural phase
  (below 500 Hz, and 500–1400 Hz) as the medial superior olive's two-channel
  hemifield code, 1 at the largest delay the microphone pair allows;
  `Hearing/ILD/high.<dir>_louder` is the level difference above 1400 Hz
  (lateral superior olive), each band weighted by its level, 1 at 10 dB.
- Cost: about 50–65 CPU-ms per simulated second for one hearing NAO on this
  laptop under load (i9-9880H, load average about 30), measured in isolation.
  In the shared world the whole nao_0 controller stayed under 0.1 CPU-s per
  sim-s ([cost](#the-second-nao)).

**Voice (`nao_voice.hpp`).** No text to speech: what the robot says is what
its motor neurons learn to make, and it hears itself. Gail stays the shared
brain's text channel and never goes through this voice. Eight outputs are
vocal muscles; each spike adds to a decaying trace (250 ms, capped at 3), and
the activation is trace/3:

| Output | Acts on |
|---|---|
| `Voice/Respiration/Expiration` | subglottal pressure: loudness, and breath that whispers without phonation |
| `Voice/Larynx/Adduction` | voicing (phonation from about 0.25 to 0.6 activation) |
| `Voice/Larynx/Cricothyroid` | fold tension: pitch up (f0 = 300 Hz × 2^(CT − TA), ±1.2 octaves) |
| `Voice/Larynx/Thyroarytenoid` | fold slackening: pitch down |
| `Voice/Jaw/Opening` | first formant up (250–1100 Hz) |
| `Voice/Tongue/Front`, `Voice/Tongue/Back` | second formant up/down (700–3000 Hz) |
| `Voice/Lips/Rounding` | second and third formants down |

Synthesis is source-filter: a Rosenberg glottal pulse train plus aspiration
noise, three Klatt formant resonators and lip radiation, a child-sized tract
(f0 around 300 Hz). Random spikes babble. A full-breath open vowel is about
0.15 RMS of full scale, about 70 dB SPL at 1 m with the fork's 85 dB
full-scale speaker. One tract sounds through both ear speakers, so the
speakers are covered by the vocal muscles rather than by per-speaker neurons.
While AARNN holds the network for an LLM mirror, or after a reset, the
muscles clear and the voice is silent.

**The shared SNN's NAO.** Its network keeps the trained 32-sense /
16-command contract (`nao_senses_v1` / `nao_descending_v1`). Its body is a
NAO+ too, but the controller never reads or drives the NAO+ devices for a
32/16 binding: the encoder reads only its 32 fixed senses and the descending
commands drive only joints and eyes. At start it logs the unconnected devices
(`nao+ devices unconnected ... pending owner approval`), and
`check_shared_world_contract.py` prints them as pending. Connecting them needs
the owner's approval of an expanded contract that keeps indices 0..31 and
0..15 and appends the NAO+ channels.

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
  validates that the shared SNN's NAO binding keeps 32/16 and the
  `nao_senses_v1` / `nao_descending_v1` contracts. A label-contract binding
  (`nao_0`) must have counts equal to its label file's.
- **First-start fetch.** The NAO model is an R2027a `EXTERNPROTO` URL (inside
  `NaoPlus.proto`). The first start on a host fetches it into the Webots
  asset cache under the service's `HOME`.
- **NAO+ needs the DeviceMapper null guard.** R2027a's C++ API returns null
  for a Microphone. aarnn_rust `include/device_mapper.hpp` must skip null
  devices (neuralmimicry/aarnn_rust#129) before a NAO+ world runs, or
  the controller crashes in `DeviceMapper::discover`. The role copies that
  header from the operator's aarnn_rust checkout, so deploy from a checkout
  that has it. The controller also needs `include/controller/c` (added to
  its Makefile).
- **Sound.** On stock Webots the NAO+ worlds run with silent microphones and
  an unplayed voice. Hearing and voice need the simulated-acoustics build.
- **Link order.** The API controller now links `libController` ahead of
  libcurl. `libController` exports an unversioned `SHA1` that
  `wb_robot_init` calls. When OpenSSL's `libcrypto`, pulled in by libcurl, is
  searched first, the controller crashes inside `wb_robot_init` before
  `main` runs. This was reproduced on Ubuntu 26.04.

## Verification

`scripts/qa/probe_shared_nao_body.py --scenario flat|shared|fall|speed`
runs Webots headless (`--batch --mode=fast --no-rendering`) against a scripted
local AARNN stub, one scenario per process. `--scenario pace --variant
shared_only|both_naos [--nao0-camera-ms N]` runs the shared world in real-time
mode instead and reports the world clock pace, CPU seconds per simulated
second, and nao_0's input spikes per modality (results in
[the second NAO's cost](#the-second-nao)). The stub returns plain 2xx for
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

Local results for NAO+ from 2026-12-11. These are shared-world real-time
runs, both NAOs as NAO+, on stock Webots R2025a without simulated acoustics,
at load average 23–28 (`--scenario pace --variant both_naos --babble
--stub-acoustics --body naoplus|nao`):

- **Coverage.** nao_0 mapped 403 of 403 sensory labels and 65 of 65 outputs,
  with `uncovered_devices=[]`. The one unreadable channel is `gyro.z`, an axis
  the proto disables.
- **The shared NAO.** It connected at 32 / 16. It logged its 10 touch pads,
  4 microphones and 2 speakers as unconnected, pending owner approval.
- **Voice.** Random vocal-muscle spikes voiced 254 of 256 steps at 0.087–0.110
  RMS, mean f0 349–353 Hz. On stock Webots nothing is streamed
  (`streamed_samples=0`): the weak stream symbols are null.
- **Hearing, the robot hearing its own voice through the stub.**
  - 88–98 of the 128 cochlear channels spiked across the run, evenly over the
    four microphones and in bands erb01–erb15.
  - Of the binaural channels, `Hearing/ITD/low.rear_leads`,
    `Hearing/ITD/mid.rear_leads` and `Hearing/ILD/high.rear_louder` spiked.
    The ear speakers are nearer the rear microphones, and both speakers carry
    the same voice, so there was no left or right cue.
  - Mean hearing spikes per frame: 8.4–8.6.
- **Touch pads.** 0 spikes: nothing touched them in these runs. Contact sensing
  is the same TouchSensor path as the bumpers.
- **Cost.** NAO+ adds no cost the runs can resolve. See
  [the second NAO](#the-second-nao).
