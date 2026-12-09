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

import json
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
# Both NAOs share the room habitat's play area, so they can meet and interact.
NAO_SLOTS = (SLOT, "AARNN_NETWORK_NAO_0")
PEN = ROOT / "webots_world/protos/NmNaoPlayArea.proto"
# Robot node type and network contract (inputs, outputs) for each profile.
PROFILE_NODES = {"nao": "Nao", "celegans": "CelegansRobot", "hexapod": "HexapodRobot",
                 "drosophila_banc": "DrosophilaBancRobot",
                 "drosophila_fafb": "DrosophilaFafbRobot", "zebrafish": "ZebrafishRobot"}
PROFILE_IO = {"nao": (32, 16), "celegans": (24, 96), "drosophila_banc": (418, 48),
              "drosophila_fafb": (418, 48), "zebrafish": (32, 32)}
# A NAO is about 0.31 m across the shoulders; openings leave it room to turn.
MIN_OPENING_M = 0.6
NAO_PROTO = ("https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/"
             "softbank/nao/protos/Nao.proto")

errors: list[str] = []


def check(condition: bool, message: str) -> None:
    if not condition:
        errors.append(message)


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


def channel_names(header: str, prefix: str) -> list[str]:
    return re.findall(rf'"({prefix}_\d\d_[a-z_]+)"', (CONTROLLER / header).read_text())


def check_nao(world: str, slot: str, play: dict, binding: dict, senses: list[str],
              commands: list[str]) -> list[float]:
    """Check one NAO body and binding; return its home position."""
    nao = node_block(world, slot)
    check(nao is not None and nao.startswith("Nao {"), f"{slot} must be a Nao node")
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
    check(binding.get("robot_profile") == "nao", f"{slot} binding robot_profile must be nao")
    check(binding.get("sensory_encoder") == "nao_senses_v1", f"{slot} binding sensory_encoder")
    check(binding.get("motor_decoder") == "nao_descending_v1", f"{slot} binding motor_decoder")
    check(sum(bool(re.fullmatch(binding.get("sensor_regex", "$^"), n)) for n in senses) == 32,
          f"{slot} sensor_regex must select all 32 NAO senses")
    check(sum(bool(re.fullmatch(binding.get("actuator_regex", "$^"), n)) for n in commands) == 16,
          f"{slot} actuator_regex must select all 16 NAO commands")
    return position


def main() -> int:
    world = WORLD.read_text()
    capabilities = json.loads(CAPABILITIES.read_text())
    play = json.loads(PLAY_AREA.read_text())
    site = yaml.safe_load(SITE.read_text())
    bindings = site["simulation_environment_webots_network_bindings"]
    bound = {slot: b for slot, b in bindings.items() if (b or {}).get("network_id")}

    # World: two NAOs with supervisor rights, sharing the play area.
    check(f'EXTERNPROTO "{NAO_PROTO}"' in world, "world lacks the R2025a Nao EXTERNPROTO")
    senses = channel_names("nao_senses.hpp", "nao_s")
    commands = channel_names("nao_effectors.hpp", "nao_o")
    check(len(senses) == 32 == len(set(senses)), f"nao_senses.hpp lists {len(senses)} names")
    check(len(commands) == 16 == len(set(commands)), f"nao_effectors.hpp lists {len(commands)} names")
    homes = [check_nao(world, slot, play, bindings.get(slot) or {}, senses, commands)
             for slot in NAO_SLOTS]
    if all(len(home) == 3 for home in homes):
        gap = ((homes[0][0] - homes[1][0]) ** 2 + (homes[0][1] - homes[1][1]) ** 2) ** 0.5
        check(gap > 1.0, f"the NAO home pads are only {gap:.2f} m apart")
    for contact in ('"NAO foot material"', '"NAO material"'):
        check(f"material1 {contact}" in world, f"world lacks ContactProperties for {contact}")
    check(bindings[SLOT].get("expected_sensory") == 32 and bindings[SLOT].get("expected_outputs") == 16,
          "the trained shared SNN contract is 32 inputs / 16 outputs")
    check(capabilities["slots"].get("AARNN_NETWORK_HEXAPOD_01") == "hexapod",
          "the separate hexapod slot must stay a hexapod")

    # Every bound slot: one robot of the right body, a capability profile, the
    # network's I/O contract, its own network and a peripheral input grant.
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
        context = {key: value for key, value in yaml.safe_load(DEFAULTS.read_text()).items()
                   if not (isinstance(value, str) and "{{" in value)}
        context.update(site)
        context.update({
            "simulation_environment_webots_api_base": "https://example.invalid/api",
            "simulation_environment_webots_access_token_file": "/etc/token",
            "simulation_environment_webots_nao_motions_dir": "/usr/local/webots/motions"})
        fleet = json.loads(env.from_string(FLEET_TEMPLATE.read_text()).render(**context))
        for slot, binding in bound.items():
            rendered = fleet["robots"].get(slot, {})
            for key in ("network_id", "robot_profile", "sensor_regex", "actuator_regex",
                        "expected_sensory", "expected_outputs", "sensory_encoder",
                        "motor_decoder"):
                # Keys a binding leaves out take the template's defaults.
                if key not in binding:
                    continue
                check(rendered.get(key) == binding.get(key),
                      f"rendered fleet.json {slot} {key} differs")
            check(rendered.get("inference_interval_ms") == int(binding.get("inference_interval_ms", 0)),
                  f"rendered fleet.json {slot} inference_interval_ms differs")
        check(fleet.get("nao_motions_dir"), "rendered fleet.json lacks nao_motions_dir")

    if errors:
        for message in errors:
            print(f"FAIL: {message}")
        return 1
    summary = ", ".join(f"{slot}={b['network_id']}" for slot, b in sorted(bound.items()))
    held = ", ".join(held_back) or "none"
    print(f"shared world contract OK: {len(bound)} bound robots ({summary}); "
          f"held back from the scene: {held}; "
          f"two NAOs with 32 senses / 16 commands share the play area; "
          f"{len(play['objects'])} play objects match the world")
    return 0


if __name__ == "__main__":
    sys.exit(main())
