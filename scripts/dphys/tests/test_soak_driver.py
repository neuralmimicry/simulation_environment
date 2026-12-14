# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""soak_driver.sh against fake curl/sudo/sleep/date: transient failures are
logged and never stop the driver; an undrain is retried; --note logs one
perturbation."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

DRIVER = Path(__file__).resolve().parents[1] / "soak_driver.sh"
DATE = shutil.which("date")
# The main loop's "sleep 20" stops the driver on its Nth call (default 1);
# the undrain backoff's sleeps return at once. Every sleep is recorded.
SLEEP = ('echo "$1" >> "$HOME/sleeps"\n'
         'if [ "$1" = 20 ]; then\n'
         '  n=$(grep -cx 20 "$HOME/sleeps")\n'
         '  [ -f "$HOME/now" ] && echo $(( $(cat "$HOME/now") + 330 )) > "$HOME/now"\n'
         '  [ "$n" -ge "$(cat "$HOME/stop_after" 2>/dev/null || echo 1)" ] && kill -TERM "$PPID"\n'
         'fi\n'
         'exit 0')
# A clock that moves only when the main loop sleeps (5.5 min a pass).
FAKE_DATE = ('case "$1" in\n'
             '  +%s) cat "$HOME/now" ;;\n'
             '  +%s.%N) echo "$(cat "$HOME/now").000000000" ;;\n'
             f'  *) exec {DATE} "$@" ;;\n'
             'esac')


def fake(bin_dir: Path, name: str, body: str) -> None:
    path = bin_dir / name
    path.write_text("#!/bin/sh\n" + body + "\n")
    path.chmod(0o755)


class SoakDriverTest(unittest.TestCase):
    def run_driver(self, *args: str, fakes: dict[str, str], files: dict[str, str] | None = None,
                   read: tuple[str, ...] = ()) -> tuple[int, list[dict], str]:
        with tempfile.TemporaryDirectory() as d:
            bin_dir = Path(d, "bin")
            bin_dir.mkdir()
            for name, body in fakes.items():
                fake(bin_dir, name, body)
            for name, text in (files or {}).items():
                Path(d, name).write_text(text)
            log = Path(d, "perturbations.jsonl")
            env = dict(os.environ, PATH=f"{bin_dir}:{os.environ['PATH']}", HOME=d)
            proc = subprocess.run(["bash", str(DRIVER), "--log", str(log), *args], env=env,
                                  capture_output=True, text=True, timeout=30)
            rows = [json.loads(x) for x in log.read_text().splitlines()] if log.exists() else []
            self.got = {name: Path(d, name).read_text() if Path(d, name).exists() else ""
                        for name in read}
            return proc.returncode, rows, proc.stderr

    def test_failed_curl_is_logged_and_the_driver_goes_on(self) -> None:
        # curl always fails (coordinator restarting); the first pass drains
        # w3, then the fake sleep stops the driver.
        rc, rows, err = self.run_driver(
            "--hours", "1",
            fakes={"curl": "exit 7", "sleep": SLEEP}, read=("sleeps",))
        kinds = [r["kind"] for r in rows]
        self.assertEqual(kinds[:2], ["start", "drain"])
        self.assertIn("failed (rc 7)", err)
        self.assertEqual([r["what"] for r in rows if r["kind"] == "driver_error"][0][:4], "curl")
        # The trap tries to undrain on exit, 5 times with a backoff, then
        # logs that it gave up instead of an undrain that never happened.
        self.assertNotIn("undrain", kinds)
        self.assertEqual(rows[-1]["kind"], "driver_error")
        self.assertEqual((rows[-1]["rc"], rows[-1]["what"]), (7, "undrain w3 after 5 tries"))
        self.assertEqual(self.got["sleeps"].split(), ["20", "2", "4", "8", "16"])

    def test_a_failed_undrain_is_retried_until_it_succeeds(self) -> None:
        # The undrain fails for one whole pass (5 tries), so the worker stays
        # drained, nothing restarts the coordinator, and the next pass
        # undrains it.
        curl = ('case "$*" in\n'
                '  *undrain*) n=$(( $(cat "$HOME/undrains" 2>/dev/null || echo 0) + 1 ))\n'
                '    echo $n > "$HOME/undrains"; [ $n -gt 5 ] || exit 22 ;;\n'
                '  */status*) echo \'{"workers": {"w3": {"owns": []}}}\' ;;\n'
                'esac\n'
                'exit 0')
        rc, rows, err = self.run_driver(
            "--hours", "1",
            fakes={"curl": curl, "sleep": SLEEP, "date": FAKE_DATE, "sudo": "exit 0"},
            files={"now": "1700000000", "stop_after": "4"}, read=("undrains", "sleeps"))
        kinds = [(r["kind"], r.get("worker")) for r in rows]
        # Passes at min 0, 5, 11 (undrain fails), 16 (undrain succeeds).
        self.assertEqual(kinds, [("start", ""), ("drain", "w3"), ("drained_empty", "w3"),
                                 ("driver_error", None), ("undrain", "w3")], err)
        self.assertEqual(rows[3]["what"], "undrain w3 after 5 tries")
        self.assertEqual(self.got["undrains"].strip(), "6")
        self.assertEqual(self.got["sleeps"].split(), ["20", "20", "2", "4", "8", "16", "20", "20"])
        self.assertIn("try 5 of 5", err)

    def test_service_commands_run_from_root(self) -> None:
        # 14 Dec soak: rootless podman, run by sudo from the operator's
        # directory, failed "cannot chdir" and the coordinator kill never
        # happened. The fake sudo records its working directory.
        curl = ('case "$*" in\n'
                '  */status*) echo \'{"workers": {"w3": {"owns": []}}}\' ;;\n'
                'esac\n'
                'exit 0')
        rc, rows, err = self.run_driver(
            "--hours", "1",
            fakes={"curl": curl, "sleep": SLEEP, "date": FAKE_DATE,
                   "sudo": 'pwd >> "$HOME/sudo_cwd"; echo "$*" >> "$HOME/sudo_args"'},
            files={"now": "1700000000", "stop_after": "5"}, read=("sudo_cwd", "sudo_args"))
        kinds = [r["kind"] for r in rows]
        self.assertIn("coordinator_restart", kinds, err)
        self.assertEqual(set(self.got["sudo_cwd"].split()), {"/"})
        self.assertIn("systemctl --user restart nm-dphys-coordinator.service", self.got["sudo_args"])
        self.assertNotIn("driver_error", kinds)

    def test_a_stall_without_a_webots_pid_is_logged(self) -> None:
        curl = ('case "$*" in\n'
                '  */status*) echo \'{"workers": {"w3": {"owns": [], "host": "elsewhere"}}}\' ;;\n'
                'esac\n'
                'exit 0')
        rc, rows, err = self.run_driver(
            "--hours", "1", "--stall-at", "0",
            fakes={"curl": curl, "sleep": SLEEP, "date": FAKE_DATE, "sudo": "exit 0", "ssh": "exit 0"},
            files={"now": "1700000000"})
        errors = [r for r in rows if r["kind"] == "driver_error"]
        self.assertNotIn("stall", [r["kind"] for r in rows])
        self.assertEqual(len(errors), 1, rows)
        self.assertIn("stall w3: no webots_pid", errors[0]["what"])

    def test_a_stall_stops_and_continues_the_webots_pid(self) -> None:
        curl = ('case "$*" in\n'
                '  */status*) echo \'{"workers": {"w3": {"owns": [], "host": "elsewhere", "webots_pid": 4321}}}\' ;;\n'
                'esac\n'
                'exit 0')
        rc, rows, err = self.run_driver(
            "--hours", "1", "--stall-at", "0",
            fakes={"curl": curl, "sleep": SLEEP, "date": FAKE_DATE, "sudo": "exit 0",
                   "ssh": 'echo "$*" >> "$HOME/ssh_args"'},
            files={"now": "1700000000"}, read=("ssh_args",))
        self.assertIn(("stall", "w3"), [(r["kind"], r.get("worker")) for r in rows])
        self.assertNotIn("driver_error", [r["kind"] for r in rows])
        self.assertIn("elsewhere cd / && sudo -u nm-dphys sh -c 'kill -STOP 4321; sleep 2; kill -CONT 4321'",
                      self.got["ssh_args"])

    def test_note_logs_one_perturbation(self) -> None:
        rc, rows, _err = self.run_driver("--note", "worker_restart", "w5", fakes={})
        self.assertEqual(rc, 0)
        self.assertEqual([(r["kind"], r["worker"]) for r in rows], [("worker_restart", "w5")])
        self.assertNotIn("window_s", rows[0])

    def test_note_carries_its_own_window(self) -> None:
        rc, rows, _err = self.run_driver("--note", "worker_restart", "w6", "--window-s", "3600", fakes={})
        self.assertEqual(rc, 0)
        self.assertEqual([(r["kind"], r["worker"], r["window_s"]) for r in rows],
                         [("worker_restart", "w6", 3600)])
        for bad in (("--note", "worker_restart", "--window-s", "1h"), ("--window-s", "60")):
            rc, rows, err = self.run_driver(*bad, fakes={})
            self.assertEqual((rc, rows), (2, []), bad)

    def test_dry_run_runs_nothing(self) -> None:
        rc, rows, err = self.run_driver("--dry-run", fakes={"curl": "exit 99"})
        self.assertEqual(rc, 0)
        self.assertNotIn("start", [r["kind"] for r in rows])  # no soak window from a dry run
        self.assertNotIn("driver_error", [r["kind"] for r in rows])
        self.assertNotIn("failed", err)


if __name__ == "__main__":
    unittest.main()
