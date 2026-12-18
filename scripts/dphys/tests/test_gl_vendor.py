# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Unit tests for scripts/dphys/gl_vendor.py (OpenGL vendor choice)."""

from __future__ import annotations

import os
import shlex
import stat
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import gl_vendor  # noqa: E402

SCRIPT = Path(__file__).resolve().parents[1] / "gl_vendor.py"


def write_exe(path: Path, body: str) -> Path:
    path.write_text("#!/bin/sh\n" + body)
    path.chmod(path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
    return path


class Host:
    """A fake GPU host: /dev, /proc, lib dirs, nvidia-smi, ldconfig, nm-gpu."""

    def __init__(self, root: Path) -> None:
        self.root = root
        self.dev = root / "dev"
        self.proc = root / "proc"
        self.lib = root / "lib"
        self.bin = root / "bin"
        for d in (self.dev, self.proc, self.lib, self.bin):
            d.mkdir()
        write_exe(self.bin / "ldconfig", "echo 'libc.so.6 (libc6,x86-64) => /lib/libc.so.6'\n")
        self.env = {
            "NM_GL_DEV_DIR": str(self.dev),
            "NM_GL_PROC_ROOT": str(self.proc),
            "NM_GL_LIB_DIRS": str(self.lib),
            "NM_GL_LDCONFIG": str(self.bin / "ldconfig"),
            "NM_GL_NVIDIA_SMI": str(self.bin / "nvidia-smi"),
            "NM_GPU_BIN": "",
            "PATH": str(self.bin) + ":/usr/bin:/bin",
        }

    def gpu(self, free_mib: int = 6000) -> "Host":
        (self.dev / "nvidia0").write_text("")
        (self.lib / "libGLX_nvidia.so.0").write_text("")
        self.smi(f"echo '0, GPU-aaaa, {free_mib}'\n")
        return self

    def smi(self, body: str) -> None:
        write_exe(self.bin / "nvidia-smi", body)

    def process(self, pid: int, *argv: str) -> None:
        d = self.proc / str(pid)
        d.mkdir()
        (d / "cmdline").write_bytes(b"\0".join(a.encode() for a in argv) + b"\0")

    def arbiter(self, body: str, version_rc: int = 0) -> Path:
        path = write_exe(self.bin / "nm-gpu",
                         f'if [ "$1" = --version ]; then echo "nm-gpu 0.1.0"; exit {version_rc}; fi\n'
                         'echo "$@" >> "$(dirname "$0")/calls"\n' + body)
        self.env["NM_GPU_BIN"] = str(path)
        return path

    def calls(self) -> list[str]:
        try:
            return (self.bin / "calls").read_text().splitlines()
        except FileNotFoundError:
            return []


class GlVendorTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.host = Host(Path(self.tmp.name))

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def select(self, need: int = 512, lease_pid: int | None = None, mode: str = "auto") -> gl_vendor.Choice:
        with mock.patch.dict(os.environ, self.host.env):
            return gl_vendor.select("webots-dphys-w5", need, lease_pid, mode)

    # -- without an arbiter ---------------------------------------------------
    def test_spare_gpu_is_chosen(self) -> None:
        c = self.host.gpu(6000) and self.select()
        self.assertEqual((c.vendor, c.source, c.device, c.uuid), ("nvidia", "probe", "0", "GPU-aaaa"))
        self.assertFalse(c.leased)

    def test_no_device_means_mesa(self) -> None:
        self.host.gpu()
        (self.host.dev / "nvidia0").unlink()
        c = self.select()
        self.assertEqual(c.vendor, "mesa")
        self.assertIn("/dev/nvidia0", c.reason)

    def test_no_nvidia_glx_means_mesa(self) -> None:
        self.host.gpu()
        (self.host.lib / "libGLX_nvidia.so.0").unlink()
        self.assertEqual(self.select().vendor, "mesa")

    def test_glx_found_through_ldconfig(self) -> None:
        self.host.gpu()
        (self.host.lib / "libGLX_nvidia.so.0").unlink()
        write_exe(self.host.bin / "ldconfig", "echo 'libGLX_nvidia.so.0 (libc6,x86-64) => /x/libGLX_nvidia.so.0'\n")
        self.assertEqual(self.select().vendor, "nvidia")

    def test_too_little_free_vram_means_mesa(self) -> None:
        # The request plus the 1024 MiB margin must fit.
        self.host.gpu(512 + 1023)
        c = self.select(512)
        self.assertEqual(c.vendor, "mesa")
        self.assertIn("need 1536", c.reason)
        self.host.smi("echo '0, GPU-aaaa, 1536'\n")
        self.assertEqual(self.select(512).vendor, "nvidia")

    def test_roomiest_gpu_is_chosen(self) -> None:
        self.host.gpu()
        self.host.smi("printf '0, GPU-aaaa, 2000\\n1, GPU-bbbb, 9000\\n'\n")
        c = self.select()
        self.assertEqual((c.device, c.uuid), ("1", "GPU-bbbb"))

    def test_llama_server_with_fit_keeps_the_gpu(self) -> None:
        self.host.gpu(10000)
        self.host.process(4242, "/opt/llama/llama-server", "-m", "q.gguf", "--fit", "on")
        c = self.select()
        self.assertEqual(c.vendor, "mesa")
        self.assertIn("4242", c.reason)

    def test_llama_server_fit_forms(self) -> None:
        cases = [
            (["llama-server", "--fit"], True),
            (["llama-server", "--fit=on"], True),
            (["llama-server", "-fit", "on"], True),
            (["llama-server", "--fit", "off"], False),
            (["llama-server", "--fit=off"], False),
            (["llama-server", "--ctx-size", "4096"], False),
            (["/usr/bin/python3", "--fit"], False),
        ]
        for i, (argv, fits) in enumerate(cases):
            with self.subTest(argv=argv):
                self.host.process(100 + i, *argv)
                found = gl_vendor.fit_llama_servers(self.host.proc)
                self.assertEqual(100 + i in found, fits)

    def test_nvidia_smi_failure_means_mesa(self) -> None:
        self.host.gpu()
        self.host.smi("echo 'NVIDIA-SMI has failed' >&2; exit 9\n")
        c = self.select()
        self.assertEqual(c.vendor, "mesa")
        self.assertIn("exit 9", c.reason)

    def test_hung_nvidia_smi_means_mesa(self) -> None:
        self.host.gpu()
        self.host.smi("exec sleep 30\n")
        with mock.patch.object(gl_vendor, "SMI_TIMEOUT_S", 0.5):
            c = self.select()
        self.assertEqual(c.vendor, "mesa")
        self.assertIn("exit 124", c.reason)

    # -- with an arbiter ------------------------------------------------------
    def test_arbiter_spare_with_lease(self) -> None:
        self.host.gpu(100)  # the probe would say no: the arbiter decides
        self.host.arbiter("echo 'vendor=nvidia device=0 uuid=GPU-aaaa'; exit 0\n")
        c = self.select(512, lease_pid=777)
        self.assertEqual((c.vendor, c.source, c.uuid, c.leased), ("nvidia", "arbiter", "GPU-aaaa", True))
        self.assertEqual(self.host.calls(), ["lease --purpose webots-dphys-w5 --need-mib 512 --pid 777"])

    def test_arbiter_decide_without_lease_pid(self) -> None:
        self.host.arbiter("echo 'vendor=nvidia device=0 uuid=GPU-aaaa'; exit 0\n")
        c = self.select(256)
        self.assertFalse(c.leased)
        self.assertEqual(self.host.calls(), ["decide --purpose webots-dphys-w5 --need-mib 256"])

    def test_arbiter_refusals_mean_mesa(self) -> None:
        self.host.gpu(20000)  # the probe would say yes: the arbiter decides
        for rc, body, why in [(3, "echo 'reason=gail-fit'", "gail-fit"), (4, "", "no GPU"),
                              (1, "echo boom >&2", "exit 1"), (2, "", "exit 2")]:
            with self.subTest(rc=rc):
                self.host.arbiter(f"{body}\nexit {rc}\n")
                c = self.select(lease_pid=5)
                self.assertEqual((c.vendor, c.source, c.leased), ("mesa", "arbiter", False))
                self.assertIn(why, c.reason)

    def test_unrunnable_arbiter_falls_back_to_the_probe(self) -> None:
        self.host.gpu(6000)
        self.host.arbiter("exit 0\n", version_rc=1)
        c = self.select(lease_pid=5)
        self.assertEqual((c.vendor, c.source), ("nvidia", "probe"))
        self.assertIn("does not run here", c.reason)
        self.assertEqual(self.host.calls(), [])

    def test_non_executable_arbiter_path_is_absent(self) -> None:
        self.host.gpu(100)
        self.host.env["NM_GPU_BIN"] = str(self.host.root / "missing-nm-gpu")
        c = self.select()
        self.assertEqual((c.vendor, c.source), ("mesa", "probe"))

    # -- modes ----------------------------------------------------------------
    def test_modes(self) -> None:
        self.host.gpu()
        self.assertEqual((self.select(mode="off").vendor, self.select(mode="off").source), ("mesa", "off"))
        self.assertEqual(self.select(mode="mesa").source, "forced")
        self.assertEqual(self.select(mode="nvidia").vendor, "nvidia")
        (self.host.dev / "nvidia0").unlink()
        self.assertEqual(self.select(mode="nvidia").vendor, "mesa")

    # -- output ---------------------------------------------------------------
    def test_shell_output_evaluates(self) -> None:
        c = gl_vendor.Choice("mesa", "probe: it's \"odd\" $(x)", "probe")
        out = subprocess.run(["sh", "-c", c.shell() + 'printf "%s|%s|%s" "$NM_GL_VENDOR" "$NM_GL_REASON" "$NM_GL_LEASED"'],
                             capture_output=True, text=True, check=True).stdout
        self.assertEqual(out, "mesa|probe: it's \"odd\" $(x)|0")

    def test_cli_select_and_unlease(self) -> None:
        self.host.gpu()
        self.host.arbiter('case "$1" in unlease) echo removed=1; exit 0;; '
                          "*) echo 'vendor=nvidia device=0 uuid=GPU-aaaa'; exit 0;; esac\n")
        env = {**os.environ, **self.host.env}
        out = subprocess.run([sys.executable, str(SCRIPT), "select", "--purpose", "p", "--need-mib", "64",
                              "--lease-pid", "9"], capture_output=True, text=True, env=env, check=True).stdout
        assigned = dict(line.split("=", 1) for line in out.splitlines())
        self.assertEqual(shlex.split(assigned["NM_GL_VENDOR"]), ["nvidia"])
        self.assertEqual(assigned["NM_GL_LEASED"], "1")
        rc = subprocess.run([sys.executable, str(SCRIPT), "unlease", "--purpose", "p", "--pid", "9"],
                            env=env, check=False).returncode
        self.assertEqual(rc, 0)
        self.assertIn("unlease --purpose p --pid 9", self.host.calls())

    def test_parse_renderer(self) -> None:
        self.assertEqual(gl_vendor.parse_renderer("OpenGL vendor: Mesa\nOpenGL renderer: llvmpipe (LLVM 21.1.8, 256 bits)\n"),
                         "llvmpipe (LLVM 21.1.8, 256 bits)")
        self.assertEqual(gl_vendor.parse_renderer("OpenGL renderer string: NVIDIA GeForce RTX 3060/PCIe/SSE2"),
                         "NVIDIA GeForce RTX 3060/PCIe/SSE2")
        self.assertIsNone(gl_vendor.parse_renderer("no GL here"))


if __name__ == "__main__":
    unittest.main()
