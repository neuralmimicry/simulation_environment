# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""soak_driver.sh against fake curl/sudo/sleep: transient failures are
logged and never stop the driver; --note logs one perturbation."""

from __future__ import annotations

import json
import os
import subprocess
import tempfile
import unittest
from pathlib import Path

DRIVER = Path(__file__).resolve().parents[1] / "soak_driver.sh"


def fake(bin_dir: Path, name: str, body: str) -> None:
    path = bin_dir / name
    path.write_text("#!/bin/sh\n" + body + "\n")
    path.chmod(0o755)


class SoakDriverTest(unittest.TestCase):
    def run_driver(self, *args: str, fakes: dict[str, str]) -> tuple[int, list[dict], str]:
        with tempfile.TemporaryDirectory() as d:
            bin_dir = Path(d, "bin")
            bin_dir.mkdir()
            for name, body in fakes.items():
                fake(bin_dir, name, body)
            log = Path(d, "perturbations.jsonl")
            env = dict(os.environ, PATH=f"{bin_dir}:{os.environ['PATH']}", HOME=d)
            proc = subprocess.run(["bash", str(DRIVER), "--log", str(log), *args], env=env,
                                  capture_output=True, text=True, timeout=30)
            rows = [json.loads(x) for x in log.read_text().splitlines()] if log.exists() else []
            return proc.returncode, rows, proc.stderr

    def test_failed_curl_is_logged_and_the_driver_goes_on(self) -> None:
        # curl always fails (coordinator restarting); the first pass drains
        # w3, then the fake sleep stops the driver.
        rc, rows, err = self.run_driver(
            "--hours", "1",
            fakes={"curl": "exit 7", "sleep": 'kill -TERM "$PPID"; exit 0'})
        kinds = [r["kind"] for r in rows]
        self.assertEqual(kinds[:2], ["start", "drain"])
        self.assertIn("driver_error", kinds)
        self.assertEqual(kinds[-1], "undrain")  # the trap still undrains on exit
        self.assertIn("failed (rc 7)", err)
        errors = [r for r in rows if r["kind"] == "driver_error"]
        self.assertTrue(all(r["rc"] == 7 and "curl" in r["what"] for r in errors))

    def test_note_logs_one_perturbation(self) -> None:
        rc, rows, _err = self.run_driver("--note", "worker_restart", "w5", fakes={})
        self.assertEqual(rc, 0)
        self.assertEqual([(r["kind"], r["worker"]) for r in rows], [("worker_restart", "w5")])

    def test_dry_run_runs_nothing(self) -> None:
        rc, rows, err = self.run_driver("--dry-run", fakes={"curl": "exit 99"})
        self.assertEqual(rc, 0)
        self.assertNotIn("start", [r["kind"] for r in rows])  # no soak window from a dry run
        self.assertNotIn("driver_error", [r["kind"] for r in rows])
        self.assertNotIn("failed", err)


if __name__ == "__main__":
    unittest.main()
