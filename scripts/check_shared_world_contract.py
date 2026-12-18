#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License. See LICENSE in the project root.
"""Static consistency checks for the shared world's robots, NAOs and play area.

Needs no simulator. Verifies that the world file, robot_capabilities.json, the
site bindings and peripheral grants, the controller's channel tables, the
play-area configuration, the paths between habitats and the rendered
fleet.json template all agree.
"""

from __future__ import annotations

import hashlib
import json
import math
import re
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
WORLD = ROOT / "webots_world/worlds/shared_fleet_neuroworld.wbt"
CAPABILITIES = ROOT / "webots_world/configs/robot_capabilities.json"
PLAY_AREA = ROOT / "webots_world/configs/nao_play_area.json"
SITE = ROOT / "ansible/vars/neuralmimicry-site.yml"
DEFAULTS = ROOT / "ansible/roles/webots_shared_world/defaults/main.yml"
FLEET_TEMPLATE = ROOT / "ansible/roles/webots_shared_world/templates/fleet.json.j2"
CONTROLLER = ROOT / "webots_world/controllers/nm_api_robot_controller"
SLOT = "AARNN_NETWORK_SHARED_SNN"
NAO_0_SLOT = "AARNN_NETWORK_NAO_0"
# Both NAOs share the room habitat's play area, so they can meet and interact.
NAO_SLOTS = (SLOT, NAO_0_SLOT)
# The contract each NAO's network is built for: the shared SNN's trained
# 32 senses / 16 descending commands, and nao_0's own Nao.proto device labels.
NAO_CONTRACTS = {SLOT: "v1", NAO_0_SLOT: "labels"}
LABELS_DIR = ROOT / "webots_world/configs"
PEN = ROOT / "webots_world/protos/NmNaoPlayArea.proto"
# Robot node type and network contract (inputs, outputs) for each profile. The
# NAOs' contracts are checked per slot in check_nao.
PROFILE_NODES = {"nao": "NaoPlus", "celegans": "CelegansRobot", "hexapod": "HexapodRobot",
                 "drosophila_banc": "DrosophilaBancRobot",
                 "drosophila_fafb": "DrosophilaFafbRobot", "zebrafish": "ZebrafishRobot",
                 "drosophila_melanogaster_female": "DrosophilaMelanogaster",
                 "drosophila_melanogaster_male": "DrosophilaMelanogasterMale"}
PROFILE_IO = {"celegans": (24, 96), "drosophila_banc": (418, 48),
              "drosophila_fafb": (418, 48), "zebrafish": (32, 32)}
# The connectome flies (M7): their I/O is their network's own labels, so the
# contract is checked against the label file (check_fly_bio_binding).
# Each body takes a connectome of its own sex: BANC is a female's brain and
# nerve cord, the male CNS a male's.
FLY_BIO_DATASETS = {"drosophila_melanogaster_female": "BANC ",
                    "drosophila_melanogaster_male": "male CNS "}
FLY_BIO_PROFILES = tuple(FLY_BIO_DATASETS)
FLY_BIO_SCHEMA = "aarnn-fly-bio-labels-v1"
FLY_MN_LABEL = re.compile(r"MN:([^:]+)(?::([^:]+))?:([LRU]):(\d+)")
# A NAO is about 0.31 m across the shoulders; openings leave it room to turn.
MIN_OPENING_M = 0.6
# Webots Nao.proto (degreeOfFreedom 25; R2027a, unchanged since R2025a): the
# channel names of every physical sensor and actuator of the simulated NAO (104
# devices enumerated in Webots; GPS and the radio emitter/receiver have no NAO
# V6 counterpart). The gyro's z axis is disabled in the proto (zAxis FALSE);
# its label exists but reads NaN. Owner rule (11 Dec): a NAO network has a neuron for every one of
# them; none is dropped, merged or aligned by position.
NAO_JOINTS = ["HeadPitch", "HeadYaw"] + [
    f"{side}{joint}" for side in "LR" for joint in (
        "AnklePitch", "AnkleRoll", "ElbowRoll", "ElbowYaw", "HipPitch", "HipRoll",
        "HipYawPitch", "KneePitch", *[f"Phalanx{i}" for i in range(1, 9)],
        "ShoulderPitch", "ShoulderRoll", "WristYaw")]
NAO_SENSE_DEVICES = (
    [f"{camera}.{polarity}.r{row:02d}c{col:02d}" for camera in ("CameraBottom", "CameraTop")
     for row in range(6) for col in range(8) for polarity in ("on", "off")]
    + [f"{joint}S" for joint in NAO_JOINTS]
    + [f"{side}Foot/Bumper/{edge}" for side in "LR" for edge in ("Left", "Right")]
    + [f"{side}Fsr.{axis}" for side in "LR" for axis in "xyz"]
    + ["Sonar/Left", "Sonar/Right"]
    + [f"{device}.{axis}" for device in ("accelerometer", "gyro") for axis in "xyz"]
    + [f"inertial unit.{axis}" for axis in ("roll", "pitch", "yaw")])
# LEDs and how Webots LED::set takes them (gradual, empty colour list: RGB;
# gradual, one colour: intensity).
NAO_LEDS = {"ChestBoard/Led": "rgb", "Ears/Led/Left": "intensity", "Ears/Led/Right": "intensity",
            "Face/Led/Left": "rgb", "Face/Led/Right": "rgb", "LFoot/Led": "rgb", "RFoot/Led": "rgb"}
NAO_LED_CHANNELS = [channel for led, kind in NAO_LEDS.items()
                    for channel in ([f"{led}.{c}" for c in "rgb"] if kind == "rgb" else [led])]
NAO_OUTPUT_DEVICES = NAO_JOINTS + NAO_LED_CHANNELS
NAO_PROTO = ("https://raw.githubusercontent.com/cyberbotics/webots/R2027a/projects/robots/"
             "softbank/nao/protos/Nao.proto")
# Both NAOs are NAO+ bodies: the Webots NAO plus four head microphones, two ear
# loudspeakers, three head and six hand touch pads and the chest button.
NAOPLUS_PROTO = ROOT / "webots_world/protos/NaoPlus.proto"
NAOPLUS_EXTERN = 'EXTERNPROTO "../protos/NaoPlus.proto"'
HEARING_BINAURAL = ([f"Hearing/ITD/{g}.{d}_leads" for g in ("low", "mid")
                     for d in ("left", "right", "front", "rear")]
                    + [f"Hearing/ILD/high.{d}_louder" for d in ("left", "right", "front", "rear")])
VOICE_MUSCLES = ["Voice/Respiration/Expiration", "Voice/Larynx/Adduction", "Voice/Larynx/Cricothyroid",
                 "Voice/Larynx/Thyroarytenoid", "Voice/Jaw/Opening", "Voice/Tongue/Front",
                 "Voice/Tongue/Back", "Voice/Lips/Rounding"]
MIN_HEARING_BANDS = 8

errors: list[str] = []


def check(condition: bool, message: str) -> None:
    if not condition:
        errors.append(message)


HEXAPOD_PROTO = ROOT / "webots_world/protos/HexapodRobot.proto"


def facing(rotation: list[float]) -> list[float]:
    """The +x axis (a Webots camera's and distance sensor's view direction) after an axis-angle rotation."""
    x, y, z, angle = rotation
    norm = math.sqrt(x * x + y * y + z * z) or 1.0
    x, y, z = x / norm, y / norm, z / norm
    c, s = math.cos(angle), math.sin(angle)
    return [c + x * x * (1 - c), y * x * (1 - c) + z * s, z * x * (1 - c) - y * s]


def check_hexapod_sonar() -> None:
    """The hexapod's ultrasonic pair looks where its head camera looks: forward."""
    text = HEXAPOD_PROTO.read_text()
    devices = re.findall(r'(Camera|DistanceSensor) \{\s*translation ([-\d. ]+)\s*rotation ([-\d. ]+)\s*name "([^"]+)"', text)
    views = {name: (kind, [float(v) for v in t.split()], facing([float(v) for v in r.split()]))
             for kind, t, r, name in devices}
    camera = views.get("hex_s_26_head_camera")
    sonars = {name: view for name, view in views.items() if "ultrasonic" in name}
    check(camera is not None and camera[0] == "Camera", "HexapodRobot.proto lacks hex_s_26_head_camera")
    check(len(sonars) == 2, f"HexapodRobot.proto must carry two ultrasonic sensors, found {sorted(sonars)}")
    if camera is None:
        return
    for name, (kind, translation, view) in sorted(sonars.items()):
        cos = sum(a * b for a, b in zip(view, camera[2]))
        check(kind == "DistanceSensor" and cos > math.cos(math.radians(20)),
              f"{name} looks {math.degrees(math.acos(max(-1.0, min(1.0, cos)))):.0f} deg away from the head camera")
        check(translation[0] > 0.1, f"{name} must sit on the front plate (x {translation[0]})")


def node_block(text: str, name: str) -> str | None:
    """Return the multi-line node whose name field is `name`."""
    for match in re.finditer(r'^(?:DEF \S+ )?\w+ \{\n(?:.*\n)*?^\}', text, re.M):
        if f'name "{name}"' in match.group(0):
            return match.group(0)
    return None


def def_translation(text: str, def_name: str) -> list[float] | None:
    match = re.search(rf"^DEF {def_name} \w+ \{{\n\s+translation ([-\d.]+) ([-\d.]+) ([-\d.]+)",
                      text, re.M)
    return [float(v) for v in match.groups()] if match else None


def node_type(text: str, name: str) -> str | None:
    """Return the type of the top-level node whose name field is `name`."""
    match = re.search(rf'name "{name}"', text)
    if not match:
        return None
    heads = list(re.finditer(r"^(?:DEF \S+ )?(\w+) \{", text[:match.start()], re.M))
    return heads[-1].group(1) if heads else None


def openings(walls: list[tuple[float, float]], low: float, high: float) -> list[float]:
    """Widths of the gaps left along [low, high] by wall segments (start, end)."""
    gaps, edge = [], low
    for start, end in sorted(walls):
        if start > edge:
            gaps.append(start - edge)
        edge = max(edge, end)
    if high > edge:
        gaps.append(high - edge)
    return gaps


def pen_openings(proto: str) -> dict[str, list[float]]:
    """Gaps in the play-area pen's collision walls, keyed by side."""
    bounding = proto[proto.index("boundingObject Group"):]
    boxes = [tuple(float(v) for v in match.groups()) for match in re.finditer(
        r"Pose \{ translation (\S+) (\S+) \S+ children \[ Box \{ size (\S+) (\S+) \S+ \} \]",
        bounding)]
    north = [(x - sx / 2, x + sx / 2) for x, y, sx, sy in boxes if abs(y - 1.3) < 1e-6]
    east = [(y - sy / 2, y + sy / 2) for x, y, sx, sy in boxes if abs(x - 1.475) < 1e-6]
    return {"north": openings(north, -1.475, 1.475), "east": openings(east, -1.3, 1.3)}


def naoplus_devices() -> dict[str, list[str]]:
    """The devices NaoPlus.proto adds to the Webots NAO, by node type."""
    text = NAOPLUS_PROTO.read_text()
    found: dict[str, list[str]] = {}
    for node in ("TouchSensor", "Microphone", "Speaker"):
        found[node] = sorted(re.findall(rf'\b{node} \{{[^{{}}]*?name "([^"]+)"', text))
    return found


def hearing_labels(hearing: dict) -> list[str]:
    """The hearing channels a label file's hearing block implies, in order."""
    bands = len(hearing.get("centres_hz", []))
    width = max(2, len(str(bands - 1)))
    return [f"{mic['name']}/erb{b:0{width}d}.{kind}" for mic in hearing.get("microphones", [])
            for b in range(bands) for kind in ("sustained", "onset")] + HEARING_BINAURAL


def channel_names(header: str, prefix: str) -> list[str]:
    return re.findall(rf'"({prefix}_\d\d_[a-z_]+)"', (CONTROLLER / header).read_text())


def check_nao(world: str, slot: str, play: dict, binding: dict, senses: list[str],
              commands: list[str]) -> list[float]:
    """Check one NAO body and its binding; return its home position."""
    check(world.count(f'name "{slot}"') == 1, f"world must contain exactly one {slot}")
    nao = node_block(world, slot)
    check(nao is not None and nao.startswith("NaoPlus {"), f"{slot} must be a NaoPlus node")
    position: list[float] = []
    if nao:
        check("supervisor TRUE" in nao, f"{slot} needs supervisor TRUE to right itself")
        check('controller "nm_api_robot_controller"' in nao,
              f"{slot} must run nm_api_robot_controller")
        custom = re.search(r'customData "(.*)"', nao)
        home = json.loads(custom.group(1).replace('\\"', '"'))["nm_home"] if custom else {}
        position = [float(v) for v in re.search(r"translation (\S+) (\S+) (\S+)", nao).groups()]
        check(home.get("translation") == position, f"{slot} customData home must equal its translation")
        bounds = home.get("bounds", [])
        # The bounds are a fall-off-the-world guard, not a fence: they must reach
        # the edges of the shared ground so the NAO can walk to every land habitat.
        check(len(bounds) == 4 and bounds[0] <= -9.5 and bounds[1] >= 9.5
              and bounds[2] <= -8.5 and bounds[3] >= 8.5,
              f"{slot} reset bounds must span the shared ground, not fence the play area")
        interior = play["interior"]
        check(interior["min_x"] < position[0] < interior["max_x"]
              and interior["min_y"] < position[1] < interior["max_y"],
              f"{slot} home pad must be inside the play area")
    check(bool(binding.get("network_id")), f"{slot} binding needs a network_id")
    check(binding.get("robot_profile") == "nao", f"{slot} binding robot_profile must be nao")
    if NAO_CONTRACTS[slot] == "labels":
        check_label_binding(slot, binding)
        return position
    check(binding.get("sensory_encoder") == "nao_senses_v1", f"{slot} binding sensory_encoder")
    check(binding.get("motor_decoder") == "nao_descending_v1", f"{slot} binding motor_decoder")
    check(binding.get("expected_sensory") == 32 and binding.get("expected_outputs") == 16,
          f"{slot}: the NAO contract is 32 inputs / 16 outputs")
    check(sum(bool(re.fullmatch(binding.get("sensor_regex", "$^"), n)) for n in senses) == 32,
          f"{slot} sensor_regex must select all 32 NAO senses")
    check(sum(bool(re.fullmatch(binding.get("actuator_regex", "$^"), n)) for n in commands) == 16,
          f"{slot} actuator_regex must select all 16 NAO commands")
    return position


def check_label_binding(slot: str, binding: dict) -> None:
    """A NAO driven through its network's own Nao.proto device labels."""
    check(binding.get("sensory_encoder") == "nao_proto_labels_v1", f"{slot} binding sensory_encoder")
    check(binding.get("motor_decoder") == "nao_proto_joints_v1", f"{slot} binding motor_decoder")
    labels_file = LABELS_DIR / str(binding.get("channel_labels", ""))
    check(labels_file.is_file(), f"{slot} channel_labels file {labels_file.name} is missing")
    if not labels_file.is_file():
        return
    labels = json.loads(labels_file.read_text())
    sensory, outputs = labels.get("sensory_nodes", []), labels.get("output_nodes", [])
    check(labels.get("label_mode") == "proto_exact", f"{labels_file.name} must be proto_exact labels")
    check(len(set(sensory)) == len(sensory) and len(set(outputs)) == len(outputs),
          f"{labels_file.name} repeats a label")
    check(binding.get("expected_sensory") == len(sensory) and binding.get("expected_outputs") == len(outputs),
          f"{slot}: expected_sensory/outputs must equal the {len(sensory)}/{len(outputs)} labels")
    encoder = labels.get("camera_event_encoder", {})
    check(encoder.get("retina_width") == 8 and encoder.get("retina_height") == 6,
          f"{labels_file.name}: the camera event encoder is 8x6 per camera")
    # The NAO+ body: the Webots NAO's channels, a touch channel per pad, the
    # hearing channels of every microphone and the vocal muscles that sound
    # through the ear speakers.
    plus = naoplus_devices()
    hearing = labels.get("hearing") or {}
    voice = labels.get("voice") or {}
    check(labels.get("naoplus_proto_sha256") == hashlib.sha256(NAOPLUS_PROTO.read_bytes()).hexdigest(),
          f"{labels_file.name} was not generated from this NaoPlus.proto; regenerate the network")
    check(sorted(m.get("name") for m in hearing.get("microphones", [])) == plus["Microphone"],
          f"{labels_file.name} hearing microphones must be NaoPlus.proto's {plus['Microphone']}")
    check(len(hearing.get("centres_hz", [])) >= MIN_HEARING_BANDS,
          f"{labels_file.name} needs at least {MIN_HEARING_BANDS} cochlear bands per microphone")
    check(sorted(s.get("name") for s in voice.get("speakers", [])) == plus["Speaker"],
          f"{labels_file.name} voice speakers must be NaoPlus.proto's {plus['Speaker']}")
    sense_devices = NAO_SENSE_DEVICES + plus["TouchSensor"] + hearing_labels(hearing)
    output_devices = NAO_OUTPUT_DEVICES + (VOICE_MUSCLES if plus["Speaker"] else [])
    # Every label names a device channel of the simulated NAO: nothing is
    # remapped, and a label the body lacked would stay silent.
    absent = sorted(set(sensory) - set(sense_devices))
    check(not absent, f"{labels_file.name} sensory labels without a NAO+ device: {absent}")
    absent = sorted(set(outputs) - set(output_devices))
    check(not absent, f"{labels_file.name} output labels without a NAO+ actuator: {absent}")
    # ... and every device channel of the body has its neuron.
    uncovered = sorted(set(sense_devices) - set(sensory))
    check(not uncovered, f"{labels_file.name} lacks sensory neurons for NAO+ devices: {uncovered}")
    uncovered = sorted(set(output_devices) - set(outputs))
    check(not uncovered, f"{labels_file.name} lacks output neurons for NAO+ actuators: {uncovered}")
    check(labels.get("led_drive") == NAO_LEDS,
          f"{labels_file.name} led_drive must describe the NAO LEDs as {NAO_LEDS}")
    interval = int(binding.get("camera_interval_ms", 0))
    check(interval == 0 or interval >= 64,
          f"{slot} camera_interval_ms {interval} renders the cameras too often for the world pace")


def check_fly_bio_binding(slot: str, binding: dict, profile: str) -> None:
    """A connectome fly: its network's sensory and MN labels drive the body."""
    check(binding.get("sensory_encoder") == "drosophila_senses_v1", f"{slot} binding sensory_encoder")
    check(binding.get("motor_decoder") == "drosophila_mn_muscles_v1", f"{slot} binding motor_decoder")
    check(isinstance(binding.get("fly_eyes", True), bool), f"{slot} fly_eyes must be true or false")
    check(int(binding.get("inference_interval_ms", 0)) > 0, f"{slot} needs an inference_interval_ms")
    labels_file = LABELS_DIR / str(binding.get("channel_labels", ""))
    check(labels_file.is_file(), f"{slot} channel_labels file {labels_file.name} is missing")
    if not labels_file.is_file():
        return
    labels = json.loads(labels_file.read_text()).get("connectome_labels", {})
    sensory, outputs = labels.get("sensory_nodes", []), labels.get("output_nodes", [])
    check(labels.get("schema") == FLY_BIO_SCHEMA, f"{labels_file.name} schema must be {FLY_BIO_SCHEMA}")
    check(str(labels.get("dataset", "")).startswith(FLY_BIO_DATASETS[profile]),
          f"{slot}: {labels_file.name} is a {labels.get('dataset')} network, not one for {profile}")
    check(labels.get("motor_contract") == binding.get("motor_decoder"),
          f"{labels_file.name} motor_contract differs from {slot}'s motor_decoder")
    check(len(set(sensory)) == len(sensory) and len(set(outputs)) == len(outputs),
          f"{labels_file.name} repeats a label")
    check(binding.get("expected_sensory") == len(sensory) and binding.get("expected_outputs") == len(outputs),
          f"{slot}: expected_sensory/outputs must equal the {len(sensory)}/{len(outputs)} labels")
    # The controller matches each label whole (std::regex_match), as fullmatch does.
    missed = [n for n in sensory if not re.fullmatch(binding.get("sensor_regex", "$^"), n)]
    check(not missed, f"{slot} sensor_regex misses {len(missed)} sensory labels: {missed[:4]}")
    missed = [n for n in outputs if not re.fullmatch(binding.get("actuator_regex", "$^"), n)]
    check(not missed, f"{slot} actuator_regex misses {len(missed)} output labels: {missed[:4]}")
    malformed = [n for n in outputs if not FLY_MN_LABEL.fullmatch(n)]
    check(not malformed, f"{labels_file.name} output labels outside the MN grammar: {malformed[:4]}")


def main() -> int:
    world = WORLD.read_text()
    capabilities = json.loads(CAPABILITIES.read_text())
    play = json.loads(PLAY_AREA.read_text())
    site = yaml.safe_load(SITE.read_text())
    bindings = site["simulation_environment_webots_network_bindings"]
    bound = {slot: b for slot, b in bindings.items() if (b or {}).get("network_id")}

    # World: two NAOs with supervisor rights, sharing the play area.
    check(NAOPLUS_EXTERN in world, "world lacks the NaoPlus EXTERNPROTO")
    check(f'EXTERNPROTO "{NAO_PROTO}"' in NAOPLUS_PROTO.read_text(),
          "NaoPlus.proto must derive from the R2027a Nao EXTERNPROTO")
    plus = naoplus_devices()
    check(len(plus["Microphone"]) == 4 and len(plus["Speaker"]) == 2 and len(plus["TouchSensor"]) == 10,
          f"NaoPlus.proto must add 4 microphones, 2 speakers and 10 touch pads: {plus}")
    check("nao" in capabilities["profiles"], "robot_capabilities lacks the nao profile")
    senses = channel_names("nao_senses.hpp", "nao_s")
    commands = channel_names("nao_effectors.hpp", "nao_o")
    check(len(senses) == 32 == len(set(senses)), f"nao_senses.hpp lists {len(senses)} names")
    check(len(commands) == 16 == len(set(commands)), f"nao_effectors.hpp lists {len(commands)} names")
    homes = []
    for slot in NAO_SLOTS:
        check(capabilities["slots"].get(slot) == "nao", f"robot_capabilities slot {slot} must be nao")
        homes.append(check_nao(world, slot, play, bindings.get(slot) or {}, senses, commands))
    if all(len(home) == 3 for home in homes):
        gap = ((homes[0][0] - homes[1][0]) ** 2 + (homes[0][1] - homes[1][1]) ** 2) ** 0.5
        check(gap > 1.0, f"the NAO home pads are only {gap:.2f} m apart")
    for contact in ('"NAO foot material"', '"NAO material"'):
        check(f"material1 {contact}" in world, f"world lacks ContactProperties for {contact}")
    check((bindings.get(SLOT) or {}).get("network_id") == "neuralmimicry-shared-snn",
          "the shared SNN's NAO must stay bound to neuralmimicry-shared-snn")
    check(capabilities["slots"].get("AARNN_NETWORK_HEXAPOD_01") == "hexapod",
          "the separate hexapod slot must stay a hexapod")
    check_hexapod_sonar()

    # Every bound slot: one robot of the right body, a capability profile, the
    # network's I/O contract, its own network and exactly one peripheral input
    # grant for the webots principal.
    check(len(capabilities["slots"]) == len(set(capabilities["slots"])), "duplicate capability slots")
    for slot, binding in bound.items():
        profile = capabilities["slots"].get(slot)
        check(profile is not None, f"bound slot {slot} lacks a robot_capabilities entry")
        check(world.count(f'name "{slot}"') == 1, f"world must contain exactly one {slot}")
        check(node_type(world, slot) == PROFILE_NODES.get(profile),
              f"{slot} is a {node_type(world, slot)}, expected {PROFILE_NODES.get(profile)}")
        check(binding.get("robot_profile") == profile,
              f"{slot} binding robot_profile {binding.get('robot_profile')} differs from {profile}")
        if profile in PROFILE_IO:
            check((binding.get("expected_sensory"), binding.get("expected_outputs"))
                  == PROFILE_IO[profile],
                  f"{slot} must expect {PROFILE_IO[profile][0]}/{PROFILE_IO[profile][1]} channels")
        if profile in FLY_BIO_PROFILES:
            check_fly_bio_binding(slot, binding, profile)
        check(binding.get("fly_eyes") is None or profile in FLY_BIO_PROFILES,
              f"{slot}: fly_eyes applies only to the connectome fly bodies")
        check(re.search(rf'name "{slot}"\s+controller "nm_api_robot_controller"', world) is not None,
              f"{slot} must run nm_api_robot_controller")
    network_ids = [b["network_id"] for b in bound.values()]
    check(len(network_ids) == len(set(network_ids)), "each network may drive only one robot")
    grants = site.get("simulation_environment_webots_peripheral_input_grants", [])
    check(all(g.get("principal") == "webots" for g in grants), "grants must name principal webots")
    check(sorted(g.get("brain_id") for g in grants) == sorted(network_ids),
          "peripheral input grants must match the bound network IDs one for one")
    held_back = site.get("simulation_environment_webots_held_back_slots", [])
    check(isinstance(held_back, list) and set(held_back) <= set(bound) and SLOT not in held_back,
          f"held-back slots {held_back} must be bound slots other than {SLOT}")

    # Paths between habitats: the shared ground is flush with the habitat
    # floors (no step to climb) and the pen has doorways a NAO fits through.
    ground = re.search(r'name "nm_shared_ecology_ground"\n\s+translation \S+ \S+ (\S+)\n'
                       r'(?:.*\n)*?\s+boundingObject Box \{ size \S+ \S+ (\S+) \}', world)
    check(ground is not None, "world lacks the nm_shared_ecology_ground collision box")
    if ground:
        top = float(ground.group(1)) + float(ground.group(2)) / 2
        check(-0.005 <= top <= 0.0, f"shared ground top {top:.3f} m must sit within 5 mm below z=0")
    check(capabilities["world_regions"]["land"].get("connected") is True,
          "robot_capabilities must declare the land region connected")
    for side, gaps in pen_openings(PEN.read_text()).items():
        check(any(width >= MIN_OPENING_M for width in gaps),
              f"play-area pen {side} wall needs an opening of at least {MIN_OPENING_M} m")

    # Play area: every managed object exists with the configured home.
    interior = play["interior"]
    for obj in play["objects"]:
        translation = def_translation(world, obj["def"])
        check(translation is not None, f"world lacks DEF {obj['def']}")
        if translation:
            check(all(abs(a - b) < 1e-6 for a, b in zip(translation, obj["home"])),
                  f"{obj['def']} home {obj['home']} differs from world {translation}")
        x, y = obj["home"][:2]
        check(interior["min_x"] < x < interior["max_x"] and interior["min_y"] < y < interior["max_y"],
              f"{obj['def']} home is outside the play area")
    for section, key in (("button", "pad"), ("button", "bulb"), ("button", "light"),
                         ("dock", "pad"), ("dock", "bar"), ("dock", "light"), ("npc", "def")):
        check(f"DEF {play[section][key]} " in world, f"world lacks DEF {play[section][key]}")
    for section in ("button", "dock"):
        sensor = re.search(rf'TouchSensor \{{\n\s+translation \S+ \S+ (\S+)\n\s+name '
                           rf'"{play[section]["sensor"]}"\n\s+boundingObject \w+ \{{([^}}]*)\}}',
                           world)
        check(sensor is not None, f"supervisor lacks TouchSensor {play[section]['sensor']}")
        if sensor:
            # A pad resting exactly on the static floor reads as permanently touched.
            height = float((re.search(r"(?:size \S+ \S+|height) (\S+)", sensor.group(2))
                            or [None, "0"])[1])
            check(float(sensor.group(1)) - height / 2 > 1e-4,
                  f"TouchSensor {play[section]['sensor']} must sit above the floor")
    for spot in play["rearrange"]["spots"]:
        check(interior["min_x"] < spot[0] < interior["max_x"]
              and interior["min_y"] < spot[1] < interior["max_y"],
              f"rearrangement spot {spot} is outside the play area")
    check(play.get("occupants") == list(NAO_SLOTS), "play area occupants must be both NAO slots")
    check("occupant" not in play, "play area must use occupants, not the single occupant key")
    check(play.get("keep_clear_robot_prefix") == "AARNN_",
          "play area must keep supervisor moves clear of every AARNN robot")
    check('NmNaoPlayArea {' in world and 'EXTERNPROTO "../protos/NmNaoPlayArea.proto"' in world,
          "world must place the NmNaoPlayArea PROTO")

    # The fleet template renders valid JSON carrying every binding as configured.
    try:
        import jinja2
    except ImportError:
        errors.append("jinja2 is required to render fleet.json.j2")
    else:
        env = jinja2.Environment(undefined=jinja2.StrictUndefined)
        env.filters["to_json"] = json.dumps
        env.filters["dictsort"] = lambda value: sorted(value.items())
        # Ansible's bool filter, as the template uses it on optional switches.
        env.filters["bool"] = lambda value: value if isinstance(value, bool) else (
            str(value).strip().lower() in ("1", "on", "true", "y", "yes"))
        context = {key: value for key, value in yaml.safe_load(DEFAULTS.read_text()).items()
                   if not (isinstance(value, str) and "{{" in value)}
        context.update(site)
        context.update({
            "simulation_environment_webots_api_base": "https://example.invalid/api",
            "simulation_environment_webots_access_token_file": "/etc/token",
            "simulation_environment_webots_nao_motions_dir": "/usr/local/webots/motions",
            "simulation_environment_webots_repo_path": "/opt/neuralmimicry/simulation_environment"})
        fleet = json.loads(env.from_string(FLEET_TEMPLATE.read_text()).render(**context))
        for slot, binding in bound.items():
            rendered = fleet["robots"].get(slot, {})
            for key in ("network_id", "robot_profile", "sensor_regex", "actuator_regex",
                        "expected_sensory", "expected_outputs", "sensory_encoder",
                        "motor_decoder", "camera_interval_ms", "fly_eyes"):
                # Keys a binding leaves out take the template's defaults.
                if key not in binding:
                    continue
                check(rendered.get(key) == binding.get(key),
                      f"rendered fleet.json {slot} {key} differs")
            check(rendered.get("inference_interval_ms") == int(binding.get("inference_interval_ms", 0)),
                  f"rendered fleet.json {slot} inference_interval_ms differs")
            if binding.get("channel_labels"):
                check(str(rendered.get("channel_labels", "")).endswith(
                          "/webots_world/configs/" + binding["channel_labels"]),
                      f"rendered fleet.json {slot} channel_labels must point into webots_world/configs")
        check(fleet.get("nao_motions_dir"), "rendered fleet.json lacks nao_motions_dir")

    if errors:
        for message in errors:
            print(f"FAIL: {message}")
        return 1
    summary = ", ".join(f"{slot}={b['network_id']}" for slot, b in sorted(bound.items()))
    contracts = "; ".join(
        f"{slot} " + ("32 senses / 16 commands" if NAO_CONTRACTS[slot] == "v1" else
                      f"{(bindings.get(slot) or {}).get('expected_sensory')} / "
                      f"{(bindings.get(slot) or {}).get('expected_outputs')} NAO+ labels")
        for slot in NAO_SLOTS)
    held = ", ".join(held_back) or "none"
    print(f"shared world contract OK: two NAO+ bodies share the play area ({contracts}); "
          f"bound {summary}; held back from the scene: {held}; "
          f"{len(play['objects'])} play objects match the world")
    # A NAO on the shared SNN's 32/16 contract has no channel for the NAO+
    # devices; they stay unconnected until the owner approves an expansion.
    plus = naoplus_devices()
    for slot in NAO_SLOTS:
        if NAO_CONTRACTS[slot] == "v1":
            print(f"pending owner approval: {slot} leaves its NAO+ devices unconnected "
                  f"({len(plus['TouchSensor'])} touch pads, {len(plus['Microphone'])} microphones, "
                  f"{len(plus['Speaker'])} speakers; the other NAO devices keep the 32/16 contract)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
