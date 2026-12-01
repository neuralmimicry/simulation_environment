#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License. See LICENSE in the project root.
"""Static consistency checks for the shared world's NAO embodiment and play area.

Needs no simulator. Verifies that the world file, robot_capabilities.json, the
site binding, the controller's channel tables, the play-area configuration and
the rendered fleet.json template all agree.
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


def channel_names(header: str, prefix: str) -> list[str]:
    return re.findall(rf'"({prefix}_\d\d_[a-z_]+)"', (CONTROLLER / header).read_text())


def main() -> int:
    world = WORLD.read_text()
    capabilities = json.loads(CAPABILITIES.read_text())
    play = json.loads(PLAY_AREA.read_text())
    site = yaml.safe_load(SITE.read_text())
    binding = site["simulation_environment_webots_network_bindings"][SLOT]

    # World: one NAO in the shared-SNN slot, with supervisor rights.
    check(f'EXTERNPROTO "{NAO_PROTO}"' in world, "world lacks the R2025a Nao EXTERNPROTO")
    check(world.count(f'name "{SLOT}"') == 1, f"world must contain exactly one {SLOT}")
    nao = node_block(world, SLOT)
    check(nao is not None and nao.startswith("Nao {"), f"{SLOT} must be a Nao node")
    if nao:
        check("supervisor TRUE" in nao, "the NAO controller needs supervisor TRUE")
        check('controller "nm_api_robot_controller"' in nao, "the NAO must run nm_api_robot_controller")
        custom = re.search(r'customData "(.*)"', nao)
        home = json.loads(custom.group(1).replace('\\"', '"'))["nm_home"] if custom else {}
        position = [float(v) for v in re.search(r"translation (\S+) (\S+) (\S+)", nao).groups()]
        check(home.get("translation") == position, "NAO customData home must equal its translation")
        bounds = home.get("bounds", [])
        interior = play["interior"]
        check(len(bounds) == 4 and bounds[0] < interior["min_x"] and bounds[1] > interior["max_x"]
              and bounds[2] < interior["min_y"] and bounds[3] > interior["max_y"],
              "NAO reset bounds must enclose the play-area interior")
        check(interior["min_x"] < position[0] < interior["max_x"]
              and interior["min_y"] < position[1] < interior["max_y"],
              "NAO home pad must be inside the play area")
    for contact in ('"NAO foot material"', '"NAO material"'):
        check(f"material1 {contact}" in world, f"world lacks ContactProperties for {contact}")

    # Capability contract and binding.
    check(capabilities["slots"].get(SLOT) == "nao", f"robot_capabilities slot {SLOT} must be nao")
    check("nao" in capabilities["profiles"], "robot_capabilities lacks the nao profile")
    check(binding.get("robot_profile") == "nao", "site binding robot_profile must be nao")
    check(binding.get("sensory_encoder") == "nao_senses_v1", "site binding sensory_encoder")
    check(binding.get("motor_decoder") == "nao_descending_v1", "site binding motor_decoder")
    check(binding.get("expected_sensory") == 32 and binding.get("expected_outputs") == 16,
          "the trained shared SNN contract is 32 inputs / 16 outputs")
    senses = channel_names("nao_senses.hpp", "nao_s")
    commands = channel_names("nao_effectors.hpp", "nao_o")
    check(len(senses) == 32 == len(set(senses)), f"nao_senses.hpp lists {len(senses)} names")
    check(len(commands) == 16 == len(set(commands)), f"nao_effectors.hpp lists {len(commands)} names")
    check(sum(bool(re.fullmatch(binding["sensor_regex"], n)) for n in senses) == 32,
          "sensor_regex must select all 32 NAO senses")
    check(sum(bool(re.fullmatch(binding["actuator_regex"], n)) for n in commands) == 16,
          "actuator_regex must select all 16 NAO commands")
    check(capabilities["slots"].get("AARNN_NETWORK_HEXAPOD_01") == "hexapod",
          "the separate hexapod slot must stay a hexapod")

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
    check(play.get("occupant") == SLOT, "play area occupant must be the shared-SNN slot")
    check('NmNaoPlayArea {' in world and 'EXTERNPROTO "../protos/NmNaoPlayArea.proto"' in world,
          "world must place the NmNaoPlayArea PROTO")

    # The fleet template renders valid JSON carrying the binding as configured.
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
        rendered = fleet["robots"][SLOT]
        for key in ("robot_profile", "sensor_regex", "actuator_regex", "expected_sensory",
                    "expected_outputs", "sensory_encoder", "motor_decoder"):
            check(rendered.get(key) == binding.get(key), f"rendered fleet.json {key} differs")
        check(fleet.get("nao_motions_dir"), "rendered fleet.json lacks nao_motions_dir")

    if errors:
        for message in errors:
            print(f"FAIL: {message}")
        return 1
    print(f"shared world contract OK: {SLOT} is a NAO with 32 senses / 16 commands; "
          f"{len(play['objects'])} play objects match the world")
    return 0


if __name__ == "__main__":
    sys.exit(main())
