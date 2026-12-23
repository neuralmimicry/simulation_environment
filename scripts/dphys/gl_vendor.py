#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Choose the OpenGL vendor for a Webots process: the NVIDIA GPU when it has
room to spare beside Gail, else Mesa (llvmpipe).

Webots renders its cameras (the fly eyes, the NAO cameras) with OpenGL; its
physics (ODE) is CPU-only either way. A GPU is used only when spare:

- With the nm-gpu arbiter (NM_GPU_BIN, else nm-gpu on PATH), the arbiter
  decides. ``lease`` (with --lease-pid) or ``decide`` exit 0 means spare,
  3 means not spare and 4 means no GPU. Any other exit code also means Mesa.
  An arbiter that does not run at all (``nm-gpu --version`` fails: a binary
  built for a newer glibc than the container's, say) counts as absent.
- Without a usable arbiter, the GPU is used only if all of these hold:
  /dev/nvidia0 exists; NVIDIA's GLX library (libGLX_nvidia.so.0) is
  visible; no llama-server started with --fit runs anywhere in /proc (it
  sizes itself to the free VRAM, and Gail keeps priority); and nvidia-smi
  shows at least NEED + 1024 MiB free on some GPU.

Usage::

    gl_vendor.py select --purpose P --need-mib N [--lease-pid PID] [--mode auto|off|mesa|nvidia]
    gl_vendor.py unlease --purpose P --pid PID
    gl_vendor.py renderer [--port PORT] [--timeout S]

``select`` prints shell assignments for ``eval``: NM_GL_VENDOR (nvidia or
mesa), NM_GL_REASON, NM_GL_DEVICE, NM_GL_UUID, NM_GL_SOURCE (arbiter, probe,
forced or off) and NM_GL_LEASED (1 or 0). It exits 0 whatever it chose.
``renderer`` prints the OpenGL renderer string that Webots would get on a
fresh Xvfb display (glxinfo -B if installed, else ``webots --sysinfo`` on
--port, which must not be a live world's port), and exits 1 if it cannot
tell. ``unlease`` drops a lease taken by ``select --lease-pid``.

Environment: NM_GPU_BIN, NM_GL_PROC_ROOT (default /proc), NM_GL_DEV_DIR
(default /dev), NM_GL_NVIDIA_SMI (default nvidia-smi), NM_GL_LDCONFIG
(default ldconfig), NM_GL_GLXINFO (default glxinfo), NM_GL_LIB_DIRS
(colon-separated directories searched for libGLX_nvidia.so.0 after
``ldconfig -p``), WEBOTS_HOME.
"""

from __future__ import annotations

import argparse
import os
import re
import shlex
import shutil
import socket
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

# MiB kept free beyond the request when there is no arbiter to account for
# other users' leases.
PROBE_MARGIN_MIB = 1024
ARBITER_TIMEOUT_S = 15.0
SMI_TIMEOUT_S = 10.0
DEFAULT_LIB_DIRS = (
    "/usr/lib/x86_64-linux-gnu",
    "/usr/lib/aarch64-linux-gnu",
    "/usr/lib64",
    "/usr/lib",
)
FIT_OFF = {"off", "0", "false", "no"}


@dataclass
class Choice:
    vendor: str  # "nvidia" or "mesa"
    reason: str
    source: str  # "arbiter", "probe", "forced" or "off"
    device: str = ""
    uuid: str = ""
    leased: bool = False

    def shell(self) -> str:
        pairs = [
            ("NM_GL_VENDOR", self.vendor),
            ("NM_GL_REASON", self.reason),
            ("NM_GL_DEVICE", self.device),
            ("NM_GL_UUID", self.uuid),
            ("NM_GL_SOURCE", self.source),
            ("NM_GL_LEASED", "1" if self.leased else "0"),
        ]
        return "".join(f"{k}={shlex.quote(v)}\n" for k, v in pairs)


def run(argv: list[str], timeout: float) -> tuple[int, str, str]:
    """Run a command; (returncode, stdout, stderr). 127 if it cannot start,
    124 on timeout."""
    try:
        proc = subprocess.run(argv, capture_output=True, text=True, timeout=timeout, check=False)
    except FileNotFoundError as error:
        return 127, "", str(error)
    except PermissionError as error:
        return 126, "", str(error)
    except OSError as error:
        return 127, "", str(error)
    except subprocess.TimeoutExpired:
        return 124, "", f"timed out after {timeout:.0f} s"
    return proc.returncode, proc.stdout, proc.stderr


def arbiter_path() -> str | None:
    explicit = os.environ.get("NM_GPU_BIN", "")
    if explicit:
        return explicit if os.access(explicit, os.X_OK) else None
    return shutil.which("nm-gpu")


def arbiter_usable(path: str) -> tuple[bool, str]:
    rc, out, err = run([path, "--version"], ARBITER_TIMEOUT_S)
    if rc == 0:
        return True, out.strip()
    first = (err.strip().splitlines() or [""])[0]
    return False, f"nm-gpu does not run here (exit {rc}: {first[:160]})"


def parse_decision(text: str) -> dict[str, str]:
    out: dict[str, str] = {}
    for token in text.split():
        if "=" in token:
            key, _, value = token.partition("=")
            out[key] = value
    return out


def ask_arbiter(path: str, purpose: str, need_mib: int, lease_pid: int | None) -> Choice:
    if lease_pid is not None:
        argv = [path, "lease", "--purpose", purpose, "--need-mib", str(need_mib), "--pid", str(lease_pid)]
    else:
        argv = [path, "decide", "--purpose", purpose, "--need-mib", str(need_mib)]
    rc, out, err = run(argv, ARBITER_TIMEOUT_S)
    fields = parse_decision(out)
    if rc == 0 and fields.get("vendor") == "nvidia":
        return Choice("nvidia", "arbiter: spare", "arbiter", fields.get("device", ""),
                      fields.get("uuid", ""), leased=lease_pid is not None)
    if rc == 0:
        # Spare, but not an NVIDIA GPU: Webots' GLX path here is NVIDIA's.
        return Choice("mesa", f"arbiter: spare GPU is {fields.get('vendor', 'unknown')}, not nvidia", "arbiter")
    if rc == 3:
        return Choice("mesa", "arbiter: not spare (" + fields.get("reason", "no reason") + ")", "arbiter")
    if rc == 4:
        return Choice("mesa", "arbiter: no GPU", "arbiter")
    first = (err.strip().splitlines() or [""])[0]
    return Choice("mesa", f"arbiter: exit {rc} ({first[:160]})", "arbiter")


def fit_llama_servers(proc_root: Path) -> list[int]:
    """PIDs of llama-server processes started with --fit (not --fit off)."""
    found = []
    try:
        entries = list(proc_root.iterdir())
    except OSError:
        return found
    for entry in entries:
        if not entry.name.isdigit():
            continue
        try:
            raw = (entry / "cmdline").read_bytes()
        except OSError:
            continue
        args = [a.decode("utf-8", "replace") for a in raw.split(b"\0") if a]
        if not args or "llama-server" not in os.path.basename(args[0]):
            continue
        for i, arg in enumerate(args[1:], start=1):
            if arg in ("--fit", "-fit"):
                nxt = args[i + 1].lower() if i + 1 < len(args) else ""
                if nxt not in FIT_OFF:
                    found.append(int(entry.name))
                break
            if arg.startswith("--fit=") or arg.startswith("-fit="):
                if arg.split("=", 1)[1].lower() not in FIT_OFF:
                    found.append(int(entry.name))
                break
    return sorted(found)


def nvidia_glx_visible() -> bool:
    rc, out, _ = run([os.environ.get("NM_GL_LDCONFIG", "ldconfig"), "-p"], 10.0)
    if rc == 0 and "libGLX_nvidia.so.0" in out:
        return True
    dirs = os.environ.get("NM_GL_LIB_DIRS")
    for d in (dirs.split(":") if dirs else DEFAULT_LIB_DIRS):
        if d and os.path.exists(os.path.join(d, "libGLX_nvidia.so.0")):
            return True
    return False


def free_vram(smi: str) -> tuple[list[tuple[str, str, int]], str]:
    rc, out, err = run([smi, "--query-gpu=index,uuid,memory.free", "--format=csv,noheader,nounits"], SMI_TIMEOUT_S)
    if rc != 0:
        first = (err.strip().splitlines() or [""])[0]
        return [], f"nvidia-smi exit {rc} ({first[:120]})"
    gpus = []
    for line in out.splitlines():
        parts = [p.strip() for p in line.split(",")]
        if len(parts) != 3:
            continue
        try:
            gpus.append((parts[0], parts[1], int(float(parts[2]))))
        except ValueError:
            continue
    return gpus, ""


def probe(need_mib: int) -> Choice:
    dev = Path(os.environ.get("NM_GL_DEV_DIR", "/dev"))
    if not (dev / "nvidia0").exists():
        return Choice("mesa", "probe: no /dev/nvidia0", "probe")
    if not nvidia_glx_visible():
        return Choice("mesa", "probe: libGLX_nvidia.so.0 not visible", "probe")
    fits = fit_llama_servers(Path(os.environ.get("NM_GL_PROC_ROOT", "/proc")))
    if fits:
        return Choice("mesa", f"probe: llama-server --fit running (pid {fits[0]}): Gail keeps the GPU", "probe")
    gpus, why = free_vram(os.environ.get("NM_GL_NVIDIA_SMI", "nvidia-smi"))
    if not gpus:
        return Choice("mesa", f"probe: {why or 'no GPU listed by nvidia-smi'}", "probe")
    want = need_mib + PROBE_MARGIN_MIB
    roomy = sorted((g for g in gpus if g[2] >= want), key=lambda g: (-g[2], g[0]))
    if not roomy:
        best = max(g[2] for g in gpus)
        return Choice("mesa", f"probe: {best} MiB free, need {want}", "probe")
    index, uuid, free = roomy[0]
    return Choice("nvidia", f"probe: {free} MiB free on GPU {index}", "probe", index, uuid)


def select(purpose: str, need_mib: int, lease_pid: int | None, mode: str) -> Choice:
    if mode == "off":
        return Choice("mesa", "GPU rendering off", "off")
    if mode == "mesa":
        return Choice("mesa", "forced mesa", "forced")
    if mode == "nvidia":
        if not Path(os.environ.get("NM_GL_DEV_DIR", "/dev"), "nvidia0").exists():
            return Choice("mesa", "forced nvidia, but no /dev/nvidia0", "forced")
        return Choice("nvidia", "forced nvidia", "forced")
    path = arbiter_path()
    if path:
        ok, detail = arbiter_usable(path)
        if ok:
            return ask_arbiter(path, purpose, need_mib, lease_pid)
        choice = probe(need_mib)
        choice.reason = f"{detail}; {choice.reason}"
        return choice
    return probe(need_mib)


def unlease(purpose: str, pid: int) -> int:
    path = arbiter_path()
    if not path:
        return 0
    rc, _, err = run([path, "unlease", "--purpose", purpose, "--pid", str(pid)], ARBITER_TIMEOUT_S)
    if rc != 0:
        print(f"gl_vendor: unlease exit {rc}: {err.strip()[:200]}", file=sys.stderr)
    return 0 if rc in (0, 126, 127) else rc


RENDERER_RE = re.compile(r"OpenGL renderer(?: string)?\s*:\s*(.+)")


def parse_renderer(text: str) -> str | None:
    for line in text.splitlines():
        m = RENDERER_RE.search(line)
        if m:
            return m.group(1).strip()
    return None


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def renderer(port: int | None, timeout: float) -> int:
    xvfb = ["xvfb-run", "-a", "-s", "-screen 0 640x480x24 +extension GLX +render -noreset"]
    out = ""
    glxinfo = shutil.which(os.environ.get("NM_GL_GLXINFO", "glxinfo"))
    if glxinfo:
        rc, out, _ = run(xvfb + [glxinfo, "-B"], timeout)
        name = parse_renderer(out) if rc == 0 else None
        if name:
            print(name)
            return 0
    webots = os.path.join(os.environ.get("WEBOTS_HOME", "/usr/local/webots"), "webots")
    if not os.access(webots, os.X_OK):
        print("gl_vendor: neither glxinfo nor webots to ask", file=sys.stderr)
        return 1
    rc, out, err = run(xvfb + [webots, "--sysinfo", "--batch", f"--port={port or free_port()}"], timeout)
    name = parse_renderer(out + "\n" + err)
    if not name:
        print(f"gl_vendor: no OpenGL renderer in webots --sysinfo (exit {rc})", file=sys.stderr)
        return 1
    print(name)
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("select")
    s.add_argument("--purpose", required=True)
    s.add_argument("--need-mib", type=int, required=True)
    s.add_argument("--lease-pid", type=int)
    s.add_argument("--mode", choices=["auto", "off", "mesa", "nvidia"], default="auto")
    u = sub.add_parser("unlease")
    u.add_argument("--purpose", required=True)
    u.add_argument("--pid", type=int, required=True)
    r = sub.add_parser("renderer")
    r.add_argument("--port", type=int)
    r.add_argument("--timeout", type=float, default=90.0)
    args = ap.parse_args(argv)
    if args.cmd == "select":
        if args.need_mib <= 0:
            ap.error("--need-mib must be positive")
        sys.stdout.write(select(args.purpose, args.need_mib, args.lease_pid, args.mode).shell())
        return 0
    if args.cmd == "unlease":
        return unlease(args.purpose, args.pid)
    return renderer(args.port, args.timeout)


if __name__ == "__main__":
    sys.exit(main())
