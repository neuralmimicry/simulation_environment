# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Tests for scripts/dphys/retina_check/run_check.sh with a fake Webots.

xvfb-run, glxinfo and webots are stubs: glxinfo reports NVIDIA only when the
render asked for it and FAKE_NVIDIA_LOADS=1; webots writes one BGRA frame
per camera (or nothing, with FAKE_WEBOTS_FAIL=1).
"""

from __future__ import annotations

import json
import os
import subprocess
import tempfile
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / "retina_check" / "run_check.sh"

XVFB_RUN = """\
#!/usr/bin/env bash
while [[ $# -gt 0 ]]; do
  case "$1" in -a) shift ;; -s) shift 2 ;; *) break ;; esac
done
exec "$@"
"""

GLXINFO = """\
#!/usr/bin/env bash
if [[ "${__GLX_VENDOR_LIBRARY_NAME:-}" == nvidia && "${FAKE_NVIDIA_LOADS:-0}" == 1 ]]; then
  echo "OpenGL renderer string: NVIDIA GeForce RTX 3060/PCIe/SSE2"
else
  echo "OpenGL renderer string: llvmpipe (LLVM 22.1.2, 256 bits)"
fi
"""

WEBOTS = """\
#!/usr/bin/env python3
import json, os, sys
if os.environ.get("FAKE_WEBOTS_FAIL") == "1":
    sys.exit(1)
out = os.environ["NM_RETINA_OUT"]
level = int(os.environ.get("FAKE_LEVEL", "100"))
for robot, cams in (("rc_fly", ("l_eye_cam", "r_eye_cam")), ("rc_nao", ("CameraTop",))):
    meta = {}
    for cam in cams:
        os.makedirs(f"{out}/{robot}/{cam}", exist_ok=True)
        with open(f"{out}/{robot}/{cam}/000.bgra", "wb") as f:
            f.write(bytes((level, level, level, 255)) * (24 * 16))
        meta[cam] = {"width": 24, "height": 16, "frames": 1, "times_ms": [512]}
    with open(f"{out}/{robot}/meta.json", "w") as f:
        json.dump(meta, f)
    open(f"{out}/{robot}/done", "w").close()
"""


class RunCheckTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        root = Path(self.tmp.name)
        self.bin = root / "bin"
        self.home = root / "webots"
        self.scratch = root / "tmp"
        self.out = root / "out"
        for d in (self.bin, self.home / "resources", self.scratch):
            d.mkdir(parents=True)
        (self.home / "resources" / "version.txt").write_text("R2027a\n")
        for path, body in ((self.bin / "xvfb-run", XVFB_RUN), (self.bin / "glxinfo", GLXINFO),
                           (self.home / "webots", WEBOTS)):
            path.write_text(body)
            path.chmod(0o755)

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def run_check(self, *args: str, **env: str) -> subprocess.CompletedProcess:
        environ = {k: v for k, v in os.environ.items() if not k.startswith(("NM_", "FAKE_", "__GLX"))}
        environ.update(PATH=f"{self.bin}:{environ.get('PATH', '/usr/bin:/bin')}", WEBOTS_HOME=str(self.home),
                       TMPDIR=str(self.scratch), NM_GL_GLXINFO="glxinfo", **env)
        return subprocess.run(["bash", str(SCRIPT), str(self.out), *args], capture_output=True, text=True,
                              env=environ, timeout=120, check=False)

    def assert_no_leftovers(self) -> None:
        self.assertEqual(sorted(p.name for p in self.scratch.iterdir()), [])

    def test_mesa_against_mesa_passes(self) -> None:
        proc = self.run_check("--max-retina-delta", "0.02", "--a", "mesa", "--b", "mesa", "--frames", "1")
        self.assertEqual(proc.returncode, 0, proc.stderr)
        result = json.loads((self.out / "compare.json").read_text())
        self.assertTrue(result["pass"])
        self.assertEqual(set(result["cameras"]), {"rc_fly/l_eye_cam", "rc_fly/r_eye_cam", "rc_nao/CameraTop"})
        self.assertIn("llvmpipe", (self.out / "a" / "renderer.txt").read_text())
        self.assertTrue((self.out / "b" / "prefs.txt").read_text().startswith("mesa-"))
        self.assert_no_leftovers()

    def test_nvidia_that_did_not_load_is_not_comparable(self) -> None:
        proc = self.run_check("--max-retina-delta", "0.02", "--frames", "1")  # A nvidia, B mesa
        self.assertEqual(proc.returncode, 2, proc.stderr)
        self.assertIn("not a GPU comparison", proc.stderr)
        self.assertFalse((self.out / "compare.json").exists())
        self.assert_no_leftovers()

    def test_nvidia_that_loaded_is_compared(self) -> None:
        proc = self.run_check("--max-retina-delta", "0.02", "--frames", "1", FAKE_NVIDIA_LOADS="1")
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("NVIDIA", (self.out / "a" / "renderer.txt").read_text())
        self.assertIn("llvmpipe", (self.out / "b" / "renderer.txt").read_text())

    def test_different_images_fail_the_threshold(self) -> None:
        proc = self.run_check("--max-retina-delta", "0.02", "--a", "mesa", "--b", "mesa", "--frames", "1",
                              "--a-env", "FAKE_LEVEL=100", "--b-env", "FAKE_LEVEL=140")
        self.assertEqual(proc.returncode, 1, proc.stderr)
        self.assertFalse(json.loads((self.out / "compare.json").read_text())["pass"])

    def test_failed_render(self) -> None:
        proc = self.run_check("--max-retina-delta", "0.02", "--a", "mesa", "--b", "mesa", FAKE_WEBOTS_FAIL="1")
        self.assertEqual(proc.returncode, 3, proc.stderr)
        self.assertIn("render a failed", proc.stderr)
        self.assert_no_leftovers()

    def test_threshold_and_vendors_are_checked(self) -> None:
        self.assertEqual(self.run_check("--a", "mesa").returncode, 2)
        proc = self.run_check("--max-retina-delta", "0.02", "--a", "amd")
        self.assertEqual(proc.returncode, 2)
        self.assertIn("vendor must be nvidia or mesa", proc.stderr)


if __name__ == "__main__":
    unittest.main()
