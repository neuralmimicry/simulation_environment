# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""The shared world's start script (ansible/roles/webots_shared_world/files/
start-world.sh): OpenGL vendor choice, with a fake Webots, xvfb-run and
nm-gpu arbiter."""

from __future__ import annotations

import stat
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
START = REPO / "ansible" / "roles" / "webots_shared_world" / "files" / "start-world.sh"
TOOLS = REPO / "scripts" / "dphys"


def write_exe(path: Path, body: str) -> None:
    path.write_text("#!/bin/sh\n" + body)
    path.chmod(path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


class SharedWorldGlTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        root = Path(self.tmp.name)
        self.home = root / "home"
        self.home.mkdir()
        webots_home = root / "webots"
        (webots_home / "resources").mkdir(parents=True)
        (webots_home / "resources" / "version.txt").write_text("R2027a\n")
        write_exe(webots_home / "webots",
                  'case " $* " in *" --sysinfo "*)\n'
                  '  if [ "${__GLX_VENDOR_LIBRARY_NAME:-}" = nvidia ]; then echo "OpenGL renderer: $FAKE_NVIDIA_RENDERER";\n'
                  '  else echo "OpenGL renderer: llvmpipe (LLVM 21.1.8, 256 bits)"; fi; exit 0;;\nesac\n'
                  'echo "RUN vendor=${__GLX_VENDOR_LIBRARY_NAME-unset} args=$*"\n')
        bindir = root / "bin"
        bindir.mkdir()
        write_exe(bindir / "xvfb-run",
                  'while [ $# -gt 0 ]; do case "$1" in -a) shift;; -s) shift 2;; *) break;; esac; done\nexec "$@"\n')
        world_dir = root / "src" / "webots_world"
        (world_dir / "worlds").mkdir(parents=True)
        (world_dir / "protos").mkdir()
        (world_dir / "worlds" / "shared_fleet_neuroworld.wbt").write_text("#VRML_SIM R2027a utf8\n")
        dev = root / "dev"
        dev.mkdir()
        (dev / "nvidia0").write_text("")
        self.calls = root / "arbiter-calls"
        self.env = {
            "PATH": f"{bindir}:/usr/bin:/bin",
            "HOME": str(self.home),
            "XDG_CONFIG_HOME": str(self.home / ".config"),
            "WEBOTS_HOME": str(webots_home),
            "NM_WEBOTS_XVFB_RUN": str(bindir / "xvfb-run"),
            "NM_WEBOTS_SOURCE_WORLD_FILE": str(world_dir / "worlds" / "shared_fleet_neuroworld.wbt"),
            "NM_WEBOTS_RUNTIME_WORLD_FILE": str(root / "state" / "runtime.wbt"),
            "NM_WEBOTS_TOOLS_DIR": str(TOOLS),
            "NM_GL_GLXINFO": str(root / "no-glxinfo"),
            "NM_GL_DEV_DIR": str(dev),
            "FAKE_NVIDIA_RENDERER": "NVIDIA GeForce RTX 3060/PCIe/SSE2",
        }
        self.bindir = bindir

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def set_arbiter(self, rc: int, line: str) -> None:
        write_exe(self.bindir / "nm-gpu",
                  'if [ "$1" = --version ]; then echo nm-gpu 0.1.0; exit 0; fi\n'
                  f'echo "$@" >> {self.calls}\n'
                  f"echo '{line}'; exit {rc}\n")
        self.env["NM_GPU_BIN"] = str(self.bindir / "nm-gpu")

    def start(self, **extra: str) -> tuple[str, str]:
        env = {k: v for k, v in {**self.env, **extra}.items() if v is not None}
        proc = subprocess.run(["bash", str(START)], capture_output=True, text=True, env=env, timeout=120, check=True)
        run = [line for line in proc.stdout.splitlines() if line.startswith("RUN ")]
        self.assertEqual(len(run), 1, proc.stdout + proc.stderr)
        self.assertIn("--stream=w3d --port=1234", run[0])
        return run[0], proc.stderr

    def calls_made(self) -> list[str]:
        return self.calls.read_text().splitlines() if self.calls.exists() else []

    def prefs_file(self) -> Path:
        return self.home / ".config" / "Cyberbotics" / "Webots-R2027a.conf"

    def test_legacy_unit_environment_is_kept(self) -> None:
        self.set_arbiter(3, "reason=busy")
        run, err = self.start(__GLX_VENDOR_LIBRARY_NAME="nvidia")
        self.assertIn("vendor=nvidia", run)
        self.assertEqual(self.calls_made(), [])
        self.assertNotIn("OpenGL", err)

    def test_auto_spare_gpu(self) -> None:
        self.set_arbiter(0, "vendor=nvidia device=0 uuid=GPU-aaaa")
        run, err = self.start(NM_WEBOTS_GL_VENDOR="auto", NM_WEBOTS_GPU_NEED_MIB="256", NM_WEBOTS_GL_PROBE="1")
        self.assertIn("vendor=nvidia", run)
        self.assertRegex(self.calls_made()[0], r"^lease --purpose webots-shared-world --need-mib 256 --pid [0-9]+$")
        self.assertIn("renderer NVIDIA GeForce RTX 3060", err)
        self.assertFalse(self.prefs_file().exists())  # NM_WEBOTS_GL_PREFS defaults to none

    def test_probe_is_off_by_default(self) -> None:
        self.set_arbiter(0, "vendor=nvidia device=0 uuid=GPU-aaaa")
        run, err = self.start(NM_WEBOTS_GL_VENDOR="auto")
        self.assertIn("vendor=nvidia", run)
        self.assertIn("renderer unprobed", err)

    def test_auto_without_the_probe_never_falls_back(self) -> None:
        self.set_arbiter(0, "vendor=nvidia device=0 uuid=GPU-aaaa")
        run, _ = self.start(NM_WEBOTS_GL_VENDOR="auto", FAKE_NVIDIA_RENDERER="llvmpipe (LLVM 21)")
        self.assertIn("vendor=nvidia", run)
        self.assertEqual(len(self.calls_made()), 1)  # the lease, no unlease

    def test_auto_busy_gpu_uses_mesa(self) -> None:
        self.set_arbiter(3, "reason=gail-fit")
        run, err = self.start(NM_WEBOTS_GL_VENDOR="auto")
        self.assertIn("vendor=mesa", run)
        self.assertIn("not spare (gail-fit)", err)

    def test_auto_without_nvidia_renderer_falls_back(self) -> None:
        self.set_arbiter(0, "vendor=nvidia device=0 uuid=GPU-aaaa")
        run, err = self.start(NM_WEBOTS_GL_VENDOR="auto", FAKE_NVIDIA_RENDERER="llvmpipe (LLVM 21)",
                              NM_WEBOTS_GL_PROBE="1")
        self.assertIn("vendor=mesa", run)
        self.assertEqual(len(self.calls_made()), 2)
        self.assertTrue(self.calls_made()[1].startswith("unlease --purpose webots-shared-world --pid "))

    def test_forced_nvidia_skips_the_arbiter(self) -> None:
        self.set_arbiter(3, "reason=busy")
        run, err = self.start(NM_WEBOTS_GL_VENDOR="nvidia")
        self.assertIn("vendor=nvidia", run)
        self.assertEqual(self.calls_made(), [])
        self.assertIn("OpenGL nvidia (forced); renderer unprobed; prefs none", err)

    def test_forced_vendor_runs_no_tool(self) -> None:
        # The role default (nvidia, prefs none, probe off) must start the world
        # as the unit did before auto existed: no chooser, preference or probe.
        tools = Path(self.tmp.name) / "tools"
        tools.mkdir()
        tool_calls = Path(self.tmp.name) / "tool-calls"
        for name in ("gl_vendor.py", "webots_gl_prefs.py"):
            (tools / name).write_text(f"import sys\nopen({str(tool_calls)!r}, 'a').write(' '.join(sys.argv) + '\\n')\n")
        for vendor in ("nvidia", "mesa"):
            run, _ = self.start(NM_WEBOTS_GL_VENDOR=vendor, NM_WEBOTS_TOOLS_DIR=str(tools))
            self.assertIn(f"vendor={vendor}", run)
        self.assertFalse(tool_calls.exists(), tool_calls.read_text() if tool_calls.exists() else "")

    def test_forced_nvidia_never_falls_back(self) -> None:
        self.set_arbiter(3, "reason=busy")
        run, _ = self.start(NM_WEBOTS_GL_VENDOR="nvidia", FAKE_NVIDIA_RENDERER="llvmpipe (LLVM 21)")
        self.assertIn("vendor=nvidia", run)
        run, err = self.start(NM_WEBOTS_GL_VENDOR="nvidia", FAKE_NVIDIA_RENDERER="llvmpipe (LLVM 21)",
                              NM_WEBOTS_GL_PROBE="1")
        self.assertIn("vendor=nvidia", run)
        self.assertIn("keeping NVIDIA (forced)", err)
        self.assertEqual(self.calls_made(), [])

    def test_auto_without_the_tools_uses_mesa(self) -> None:
        self.set_arbiter(0, "vendor=nvidia device=0 uuid=GPU-aaaa")
        run, err = self.start(NM_WEBOTS_GL_VENDOR="auto", NM_WEBOTS_TOOLS_DIR="/nonexistent")
        self.assertIn("vendor=mesa", run)
        self.assertIn("gl_vendor.py unavailable", err)
        run, _ = self.start(NM_WEBOTS_GL_VENDOR="nvidia", NM_WEBOTS_TOOLS_DIR="/nonexistent")
        self.assertIn("vendor=nvidia", run)

    def test_mesa_prefs_profile_is_pinned(self) -> None:
        self.set_arbiter(3, "reason=busy")
        _, err = self.start(NM_WEBOTS_GL_VENDOR="auto", NM_WEBOTS_GL_PREFS="mesa")
        self.assertIn("disableShadows=true", self.prefs_file().read_text())
        self.assertIn("prefs mesa-", err)

    def test_print_source_revision_is_unaffected(self) -> None:
        env = {**self.env, "NM_WEBOTS_GL_VENDOR": "auto"}
        out = subprocess.run(["bash", str(START), "--print-source-revision"], capture_output=True, text=True,
                             env=env, timeout=60, check=True).stdout.strip()
        self.assertRegex(out, r"^[0-9a-f]{64}$")


if __name__ == "__main__":
    unittest.main()
