# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Unit tests for make_trial_config.py: layout files, excluded bodies, extras
(what the swarmhpc role renders for a deployment or a soak)."""

from __future__ import annotations

import contextlib
import io
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import make_trial_config as mtc  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
BASE_WORLD = ROOT / "webots_world/worlds/shared_fleet_neuroworld.wbt"
SOAK_DROP = "AARNN_NETWORK_SHARED_SNN,AARNN_NETWORK_CELEGANS_02,AARNN_NETWORK_HEXAPOD_01,AARNN_SLOT_08"


class MakeTrialConfigTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def write(self, name: str, obj) -> str:
        path = self.dir / name
        path.write_text(json.dumps(obj))
        return str(path)

    def run_main(self, *argv: str) -> dict:
        out = self.dir / "coordinator.json"
        with contextlib.redirect_stdout(io.StringIO()):
            mtc.main([*argv, "--out", str(out)])
        return json.loads(out.read_text())

    def soak_world(self) -> str:
        out = self.dir / "dphys_soak.wbt"
        subprocess.run([sys.executable, str(ROOT / "scripts/dphys/make_worker_world.py"),
                        "--base", str(BASE_WORLD), "--out", str(out), "--ecology", "--basic-step", "8",
                        "--drop", SOAK_DROP, "--robot-controller", "nm_dphys_load"],
                       check=True, stdout=subprocess.DEVNULL)
        return str(out)

    def test_layout_file_and_extra(self) -> None:
        layout = {c["name"]: f"w{i % 3}" for i, c in enumerate(mtc.CELLS)}
        extra = {"hosts": {"sm01": {"enabled": False}, "qc03": {"max_share": 0.6}},
                 "balancer": {"hysteresis": 0.15}, "pins": {}}
        cfg = self.run_main("--world", str(BASE_WORLD), "--layout", self.write("layout.json", layout),
                            "--extra", self.write("extra.json", extra))
        self.assertEqual(cfg["cell_worker"], layout)
        self.assertEqual(cfg["hosts"], extra["hosts"])
        self.assertEqual(cfg["balancer"], {"hysteresis": 0.15})
        self.assertEqual(set(cfg["initial_owner"].values()) - {"w0", "w1", "w2"}, set())
        self.assertIn("AARNN_NETWORK_SHARED_SNN", cfg["initial_owner"])

    def test_soak_world_excludes_the_shared_nao(self) -> None:
        world = self.soak_world()
        with self.assertRaises(SystemExit):  # the shared NAO is gone from the soak world
            self.run_main("--world", world, "--layout", "3")
        cfg = self.run_main("--world", world, "--layout", "3", "--exclude", "AARNN_NETWORK_SHARED_SNN")
        self.assertNotIn("AARNN_NETWORK_SHARED_SNN", cfg["initial_owner"])
        self.assertNotIn("AARNN_NETWORK_SHARED_SNN", cfg["start_pos"])
        self.assertIn("AARNN_NETWORK_NAO_0", cfg["initial_owner"])

    def test_bad_layout_and_clashing_extra_are_refused(self) -> None:
        cells = [c["name"] for c in mtc.CELLS]
        bad = [{cells[0]: "w0"}, {c: "worker0" for c in cells}, ["w0"]]
        for layout in bad:
            with self.assertRaises(SystemExit):
                self.run_main("--world", str(BASE_WORLD), "--layout", self.write("bad.json", layout))
        with self.assertRaises(SystemExit):
            self.run_main("--world", str(BASE_WORLD), "--layout", "missing-layout.json")
        with self.assertRaises(SystemExit):
            self.run_main("--world", str(BASE_WORLD), "--layout", "3",
                          "--extra", self.write("clash.json", {"initial_owner": {}}))


if __name__ == "__main__":
    unittest.main()
