# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""launch_worker.sh's GPU rendering path (NM_DPHYS_GPU=auto), with a fake
Webots, xvfb-run and nm-gpu arbiter. Without NM_DPHYS_GPU=auto the worker
must start exactly as before: no vendor variable, no preferences file, no
arbiter call."""

from __future__ import annotations

import os
import stat
import subprocess
import tempfile
import unittest
from pathlib import Path

DPHYS = Path(__file__).resolve().parents[1]
LAUNCHER = DPHYS / "launch_worker.sh"


def write_exe(path: Path, body: str) -> None:
    path.write_text("#!/bin/sh\n" + body)
    path.chmod(path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


class LaunchWorkerGpuTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        root = Path(self.tmp.name)
        self.root = root
        self.home = root / "home"
        self.home.mkdir()
        webots_home = root / "webots"
        (webots_home / "resources").mkdir(parents=True)
        (webots_home / "resources" / "version.txt").write_text("R2027a\n")
        # The fake Webots: --sysinfo reports the renderer the vendor would
        # give; a world run prints what the worker would render with.
        write_exe(webots_home / "webots",
                  'case " $* " in *" --sysinfo "*)\n'
                  '  if [ "${__GLX_VENDOR_LIBRARY_NAME:-}" = nvidia ]; then echo "OpenGL renderer: $FAKE_NVIDIA_RENDERER";\n'
                  '  else echo "OpenGL renderer: llvmpipe (LLVM 21.1.8, 256 bits)"; fi; exit 0;;\nesac\n'
                  'echo "RUN vendor=${__GLX_VENDOR_LIBRARY_NAME-unset} renderer=${NM_DPHYS_GL_RENDERER-unset}'
                  ' prefs=${NM_DPHYS_GL_PREFS_SIGNATURE-unset} args=$*"\n')
        bindir = root / "bin"
        bindir.mkdir()
        # xvfb-run: drop its options, run the command.
        write_exe(bindir / "xvfb-run",
                  'while [ $# -gt 0 ]; do case "$1" in -a) shift;; -s) shift 2;; *) break;; esac; done\nexec "$@"\n')
        self.calls = root / "arbiter-calls"
        self.arbiter = bindir / "nm-gpu"
        self.env = {
            "PATH": f"{bindir}:/usr/bin:/bin",
            "HOME": str(self.home),
            "XDG_CONFIG_HOME": str(self.home / ".config"),
            "TMPDIR": str(root),
            "WEBOTS_HOME": str(webots_home),
            "NM_DPHYS_CALIBRATE": "0",
            "NM_GL_GLXINFO": str(root / "no-glxinfo"),
            "FAKE_NVIDIA_RENDERER": "NVIDIA GeForce RTX 3060/PCIe/SSE2",
        }

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def set_arbiter(self, decision_rc: int, line: str) -> None:
        write_exe(self.arbiter,
                  'if [ "$1" = --version ]; then echo nm-gpu 0.1.0; exit 0; fi\n'
                  f'echo "$@" >> {self.calls}\n'
                  'if [ "$1" = unlease ]; then echo removed=1; exit 0; fi\n'
                  f"echo '{line}'; exit {decision_rc}\n")
        self.env["NM_GPU_BIN"] = str(self.arbiter)

    def launch(self, **extra: str) -> tuple[str, str]:
        env = {**self.env, **extra}
        proc = subprocess.run(["bash", str(LAUNCHER), "w5", "43106", "dphys_fixture.wbt", "fast"],
                              capture_output=True, text=True, env=env, timeout=120, check=True)
        run = [line for line in proc.stdout.splitlines() if line.startswith("RUN ")]
        self.assertEqual(len(run), 1, proc.stdout + proc.stderr)
        return run[0], proc.stderr

    def arbiter_calls(self) -> list[str]:
        return self.calls.read_text().splitlines() if self.calls.exists() else []

    def prefs_file(self) -> Path:
        return self.home / ".config" / "Cyberbotics" / "Webots-R2027a.conf"

    def test_gpu_off_starts_as_before(self) -> None:
        self.set_arbiter(0, "vendor=nvidia device=0 uuid=GPU-aaaa")
        run, err = self.launch()
        self.assertIn("vendor=unset renderer=unset prefs=unset", run)
        self.assertIn("--mode=fast", run)
        self.assertEqual(self.arbiter_calls(), [])
        self.assertFalse(self.prefs_file().exists())
        self.assertNotIn("OpenGL", err)

    def test_spare_gpu_with_an_nvidia_renderer(self) -> None:
        self.set_arbiter(0, "vendor=nvidia device=0 uuid=GPU-aaaa")
        run, err = self.launch(NM_DPHYS_GPU="auto", NM_DPHYS_GPU_NEED_MIB="300")
        self.assertIn("vendor=nvidia renderer=NVIDIA GeForce RTX 3060/PCIe/SSE2 prefs=mesa-", run)
        calls = self.arbiter_calls()
        self.assertEqual(len(calls), 1)
        self.assertRegex(calls[0], r"^lease --purpose webots-dphys-w5 --need-mib 300 --pid [0-9]+$")
        self.assertIn("firstLaunch=false", self.prefs_file().read_text())
        self.assertIn("disableShadows=true", self.prefs_file().read_text())
        self.assertIn("worker w5: OpenGL nvidia", err)

    def test_spare_gpu_without_an_nvidia_renderer_falls_back_and_unleases(self) -> None:
        self.set_arbiter(0, "vendor=nvidia device=0 uuid=GPU-aaaa")
        run, err = self.launch(NM_DPHYS_GPU="auto", FAKE_NVIDIA_RENDERER="llvmpipe (LLVM 21.1.8, 256 bits)")
        self.assertIn("vendor=mesa renderer=llvmpipe (LLVM 21.1.8, 256 bits)", run)
        calls = self.arbiter_calls()
        self.assertEqual(len(calls), 2, calls)
        pid = calls[0].rsplit(" ", 1)[1]
        self.assertEqual(calls[1], f"unlease --purpose webots-dphys-w5 --pid {pid}")
        self.assertIn("using Mesa", err)

    def test_busy_gpu_renders_with_mesa(self) -> None:
        self.set_arbiter(3, "reason=gail-reserved")
        run, err = self.launch(NM_DPHYS_GPU="auto")
        self.assertIn("vendor=mesa renderer=llvmpipe", run)
        self.assertEqual(len(self.arbiter_calls()), 1)
        self.assertIn("not spare (gail-reserved)", err)
        self.assertTrue(self.prefs_file().exists())

    def test_profile_none_leaves_the_preferences_alone(self) -> None:
        self.set_arbiter(3, "reason=busy")
        run, _ = self.launch(NM_DPHYS_GPU="auto", NM_DPHYS_GL_PREFS="none")
        self.assertIn("prefs=none", run)
        self.assertFalse(self.prefs_file().exists())


if __name__ == "__main__":
    unittest.main()


class CalibrationKeyTest(unittest.TestCase):
    """calibrate_worker.sh: the cache key is unchanged without GPU rendering
    (existing caches stay valid) and includes the renderer and the pinned
    preferences with it."""

    def setUp(self) -> None:
        import hashlib
        import json
        import time
        self.tmp = tempfile.TemporaryDirectory()
        root = Path(self.tmp.name)
        webots_home = root / "webots"
        (webots_home / "resources").mkdir(parents=True)
        (webots_home / "resources" / "version.txt").write_text("R2027a\n")
        write_exe(webots_home / "webots", "exit 0\n")  # a measurement that never reports
        bindir = root / "bin"
        bindir.mkdir()
        write_exe(bindir / "xvfb-run",
                  'while [ $# -gt 0 ]; do case "$1" in -a) shift;; -s) shift 2;; *) break;; esac; done\nexec "$@"\n')
        cal = DPHYS / "calibration"
        content = hashlib.sha256((cal / "worlds" / "nm_dphys_calibration.wbt").read_bytes()
                                 + (cal / "controllers" / "nm_dphys_calibrate" / "nm_dphys_calibrate.py").read_bytes()
                                 ).hexdigest()[:16]
        self.base_key = f"testhost|{os.uname().machine}|R2027a|{content}"
        self.cache = root / "calibration.json"
        self.write_cache = lambda key: self.cache.write_text(
            json.dumps({"key": key, "step_rate": 2.5, "measured_at": time.time()}))
        self.env = {"PATH": f"{bindir}:/usr/bin:/bin", "WEBOTS_HOME": str(webots_home), "NM_DPHYS_HOST": "testhost",
                    "TMPDIR": str(root), "NM_DPHYS_CALIBRATION_TIMEOUT_S": "20"}

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def calibrate(self, **extra: str) -> subprocess.CompletedProcess:
        return subprocess.run(["bash", str(DPHYS / "calibration" / "calibrate_worker.sh"), str(self.cache)],
                              capture_output=True, text=True, env={**self.env, **extra}, timeout=120, check=False)

    def test_key_without_gpu_rendering_is_unchanged(self) -> None:
        self.write_cache(self.base_key)
        proc = self.calibrate()
        self.assertEqual((proc.returncode, proc.stdout.strip()), (0, "2.5"), proc.stderr)

    def test_key_with_gpu_rendering_includes_renderer_and_prefs(self) -> None:
        gl = {"NM_DPHYS_GL_RENDERER": "NVIDIA GeForce RTX 3060|PCIe", "NM_DPHYS_GL_PREFS_SIGNATURE": "mesa-0123456789"}
        self.write_cache(self.base_key)
        self.assertEqual(self.calibrate(**gl).returncode, 1)  # another renderer: measured again
        self.write_cache(self.base_key + "|NVIDIA GeForce RTX 3060/PCIe|mesa-0123456789")
        proc = self.calibrate(**gl)
        self.assertEqual((proc.returncode, proc.stdout.strip()), (0, "2.5"), proc.stderr)
        # The release stays field 3 of the key.
        self.assertEqual((self.base_key + "|x/y|z").split("|")[2], "R2027a")
