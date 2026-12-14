# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Unit tests for scripts/dphys/merge_checkpoints.py (rollback keeps poses)."""

from __future__ import annotations

import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import merge_checkpoints as mc  # noqa: E402
import rollback_fixture as rf  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]

BASE = """#VRML_SIM R2027a utf8
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2027a/projects/robots/softbank/nao/protos/Nao.proto"
EXTERNPROTO "../protos/NaoPlus.proto"

WorldInfo {
  info [ "a { brace in a string" ]  # and } one in a comment
  basicTimeStep 8
}
DEF FLOOR Solid {
  name "floor"
  boundingObject Plane { size 20 20 }
}
NaoPlus {
  translation 0.35 -5.62 0.33
  name "AARNN_NETWORK_SHARED_SNN"
  controller "nm_api_robot_controller"
  bodySlot [ Solid { name "inner" } ]
}
DEF NM_PLAY_BALL_RED Solid {
  translation 3 -4 0.1
  name "ball red"
  physics Physics { density -1 mass 0.2 }
}
"""


def checkpoint_nao(x: float, controller: str = "nm_api_robot_controller") -> str:
    return (f'NaoPlus {{\n  translation {x} -5.0 0.33\n  name "AARNN_NETWORK_SHARED_SNN"\n'
            f'  controller "{controller}"\n  hidden position_0_0 0.12\n}}')


class ParseTest(unittest.TestCase):
    def test_nodes_entities_and_declarations(self) -> None:
        world = mc.parse_world(BASE)
        self.assertEqual([n.type for n in world.nodes], ["WorldInfo", "Solid", "NaoPlus", "Solid"])
        self.assertEqual([n.entity() for n in world.nodes],
                         [None, "FLOOR", "AARNN_NETWORK_SHARED_SNN", "NM_PLAY_BALL_RED"])
        self.assertEqual([mc.proto_name(u) for _s, _e, u in world.externprotos], ["Nao", "NaoPlus"])
        nao = world.nodes[2]
        self.assertEqual(nao.fields["controller"][2], "nm_api_robot_controller")
        self.assertEqual(nao.fields["name"][2], "AARNN_NETWORK_SHARED_SNN")  # not the nested "inner"

    def test_the_shared_fleet_world_parses(self) -> None:
        text = (ROOT / "webots_world/worlds/shared_fleet_neuroworld.wbt").read_text()
        world = mc.parse_world(text)
        entities = {n.entity() for n in world.nodes}
        self.assertIn("AARNN_NETWORK_SHARED_SNN", entities)
        self.assertIn("AARNN_NETWORK_NAO_0", entities)
        self.assertIn("NM_PLAY_BALL_RED", entities)

    def test_unbalanced_world_is_an_error(self) -> None:
        with self.assertRaises(mc.ParseError):
            mc.parse_world('Solid { name "x" ')


class MergeTest(unittest.TestCase):
    def test_replaces_bodies_and_keeps_everything_else(self) -> None:
        ball = 'Solid {\n  translation 7 7 0.1\n  name "ball red"\n}'
        out, summary = mc.merge(BASE, {"AARNN_NETWORK_SHARED_SNN": checkpoint_nao(1.5),
                                       "NM_PLAY_BALL_RED": ball})
        self.assertEqual(summary["replaced"], ["AARNN_NETWORK_SHARED_SNN", "NM_PLAY_BALL_RED"])
        self.assertIn("translation 1.5 -5.0 0.33", out)
        self.assertIn("hidden position_0_0 0.12", out)
        self.assertIn("DEF NM_PLAY_BALL_RED Solid {\n  translation 7 7 0.1", out)  # DEF kept
        self.assertNotIn("translation 3 -4 0.1", out)
        self.assertTrue(out.startswith(BASE[:BASE.index("NaoPlus {\n  translation")]))  # head untouched
        self.assertEqual([n.entity() for n in mc.parse_world(out).nodes],
                         [None, "FLOOR", "AARNN_NETWORK_SHARED_SNN", "NM_PLAY_BALL_RED"])  # order kept

    def test_seed_gets_the_base_controller_back(self) -> None:
        out, _ = mc.merge(BASE, {"AARNN_NETWORK_SHARED_SNN": checkpoint_nao(2.0, "<none>")})
        nao = [n for n in mc.parse_world(out).nodes if n.type == "NaoPlus"][0]
        self.assertEqual(nao.fields["controller"][2], "nm_api_robot_controller")

    def test_unknown_body_is_appended_with_its_proto_declaration(self) -> None:
        fly = 'DrosophilaFafbRobot {\n  translation -5 5 0.1\n  name "AARNN_SLOT_09"\n}'
        _, summary = mc.merge(BASE, {"AARNN_SLOT_09": fly})
        self.assertEqual(summary["missing_protos"], ["DrosophilaFafbRobot"])
        worker = 'IMPORTABLE EXTERNPROTO "../protos/DrosophilaFafbRobot.proto"\nWorldInfo { }\n'
        out, summary = mc.merge(BASE, {"AARNN_SLOT_09": fly}, protos_from=worker)
        self.assertEqual(summary["appended"], ["AARNN_SLOT_09"])
        self.assertEqual(summary["added_protos"], ["DrosophilaFafbRobot"])
        world = mc.parse_world(out)
        self.assertIn("DrosophilaFafbRobot", [mc.proto_name(u) for _s, _e, u in world.externprotos])
        self.assertEqual(world.nodes[-1].entity(), "AARNN_SLOT_09")

    def test_cli_writes_the_merged_world(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            state = Path(d) / "state.json"
            state.write_text(json.dumps({"version": 1, "checkpoints": {
                "AARNN_NETWORK_SHARED_SNN": [12000.0, checkpoint_nao(4.25)]}}))
            base = Path(d) / "base.wbt"
            base.write_text(BASE)
            out = Path(d) / "merged.wbt"
            with contextlib.redirect_stdout(io.StringIO()) as buf:
                rc = mc.main(["--state", str(state), "--world", str(base), "--out", str(out)])
            self.assertEqual(rc, 0)
            self.assertEqual(json.loads(buf.getvalue())["replaced"], ["AARNN_NETWORK_SHARED_SNN"])
            self.assertIn("translation 4.25 -5.0 0.33", out.read_text())
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(mc.main(["--state", str(base), "--world", str(base), "--check"]), 1)

    def test_real_world_round_trip_changes_one_body_only(self) -> None:
        text = (ROOT / "webots_world/worlds/shared_fleet_neuroworld.wbt").read_text()
        world = mc.parse_world(text)
        nao = next(n for n in world.nodes if n.entity() == "AARNN_NETWORK_NAO_0")
        moved = text[nao.start:nao.end].replace("translation", "translation 0.5 0.5 0.33 #", 1)
        out, summary = mc.merge(text, {"AARNN_NETWORK_NAO_0": moved})
        self.assertEqual(summary["replaced"], ["AARNN_NETWORK_NAO_0"])
        self.assertEqual(out[:nao.start], text[:nao.start])
        self.assertEqual(out[nao.start + len(moved):], text[nao.end:])

    def test_ci_rollback_fixture_merges_cleanly(self) -> None:
        # The state CI merges and loads in Webots (rollback_fixture.py).
        text = (ROOT / "webots_world/worlds/shared_fleet_neuroworld.wbt").read_text()
        state = rf.build_state(text)
        checkpoints = {n: v[1] for n, v in state["checkpoints"].items()}
        out, summary = mc.merge(text, checkpoints)
        self.assertEqual(sorted(summary["replaced"]), sorted([rf.MOVED, rf.SEED]))
        self.assertEqual(summary["appended"], [rf.PROBE])
        self.assertEqual(summary["missing_protos"], [])
        merged = {n.entity(): out[n.start:n.end] for n in mc.parse_world(out).nodes}
        base = {n.entity(): text[n.start:n.end] for n in mc.parse_world(text).nodes}
        self.assertNotEqual(merged[rf.MOVED], base[rf.MOVED])
        self.assertEqual(merged[rf.SEED], base[rf.SEED])  # DEF and controller restored
        self.assertIn(rf.PROBE, merged)


if __name__ == "__main__":
    unittest.main()
