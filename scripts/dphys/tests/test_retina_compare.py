# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Unit tests for scripts/dphys/retina_check/compare.py."""

from __future__ import annotations

import json
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "retina_check"))

import compare  # noqa: E402

SCRIPT = Path(__file__).resolve().parents[1] / "retina_check" / "compare.py"


def frame(width: int, height: int, pixel) -> bytes:
    """BGRA bytes; pixel(x, y) -> (r, g, b)."""
    out = bytearray()
    for y in range(height):
        for x in range(width):
            r, g, b = pixel(x, y)
            out += bytes((b, g, r, 255))
    return bytes(out)


def write_render(root: Path, cams: dict[str, tuple[int, int, list[bytes]]], robot: str = "rc_fly") -> Path:
    meta = {}
    for cam, (w, h, frames) in cams.items():
        (root / robot / cam).mkdir(parents=True, exist_ok=True)
        for n, data in enumerate(frames):
            (root / robot / cam / f"{n:03d}.bgra").write_bytes(data)
        meta[cam] = {"width": w, "height": h, "frames": len(frames), "times_ms": []}
    (root / robot / "meta.json").write_text(json.dumps(meta))
    return root


class RetinaEncodingTest(unittest.TestCase):
    def test_matches_device_mapper(self) -> None:
        # A 4x2 image, 2x1 grid: left cell gray 30 (r=g=b=30... and 90,0,0 -> 30),
        # right cell 255.
        img = frame(4, 2, lambda x, y: (30, 30, 30) if x < 2 else (255, 255, 255))
        g = compare.gray_rows(img, 4, 2)
        self.assertEqual(g, [[30, 30, 255, 255], [30, 30, 255, 255]])
        cells = compare.retina(g, 4, 2, 2, 1)
        self.assertAlmostEqual(cells[0], math.log1p(9 * 30 / 255) / math.log1p(9), places=12)
        self.assertAlmostEqual(cells[1], 1.0, places=12)

    def test_integer_gray(self) -> None:
        img = frame(1, 1, lambda x, y: (1, 1, 2))
        self.assertEqual(compare.gray_rows(img, 1, 1), [[1]])  # (1+1+2)//3

    def test_more_cells_than_pixels(self) -> None:
        img = frame(2, 2, lambda x, y: (x * 200, x * 200, x * 200))
        cells = compare.retina(compare.gray_rows(img, 2, 2), 2, 2, 4, 3)
        self.assertEqual(len(cells), 12)
        self.assertTrue(all(0.0 <= c <= 1.0 for c in cells))


class CompareTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def scene(self, shift: int = 0, n: int = 3) -> list[bytes]:
        return [frame(24, 16, lambda x, y, k=k: (min(255, (x * 10 + k) + shift), (y * 15) % 256, 128))
                for k in range(n)]

    def test_identical_renders_pass(self) -> None:
        a = write_render(self.root / "a", {"l_eye_cam": (24, 16, self.scene())})
        b = write_render(self.root / "b", {"l_eye_cam": (24, 16, self.scene())})
        r = compare.compare(a, b, 0.02, compare.DEFAULT_GRIDS)
        cam = r["cameras"]["rc_fly/l_eye_cam"]
        self.assertTrue(r["pass"])
        self.assertEqual((cam["image_mae"], cam["image_max_abs"], cam["image_psnr_db_min"]), (0.0, 0, None))
        self.assertEqual(cam["retina_delta"], {"12x8": 0.0})

    def test_threshold_decides(self) -> None:
        a = write_render(self.root / "a", {"l_eye_cam": (24, 16, self.scene())})
        b = write_render(self.root / "b", {"l_eye_cam": (24, 16, self.scene(shift=12))})
        r = compare.compare(a, b, 0.02, compare.DEFAULT_GRIDS)
        delta = r["worst_retina_delta"]
        self.assertGreater(delta, 0.0)
        self.assertEqual(r["pass"], delta <= 0.02)
        # The reported delta is rounded to 5 places.
        self.assertTrue(compare.compare(a, b, delta + 1e-5, compare.DEFAULT_GRIDS)["pass"])
        self.assertFalse(compare.compare(a, b, delta * 0.99, compare.DEFAULT_GRIDS)["pass"])
        self.assertGreater(r["cameras"]["rc_fly/l_eye_cam"]["image_max_abs"], 0)

    def test_not_comparable(self) -> None:
        a = write_render(self.root / "a", {"l_eye_cam": (24, 16, self.scene())})
        b = write_render(self.root / "b", {"l_eye_cam": (24, 16, self.scene(n=2))})
        with self.assertRaises(compare.NotComparable):
            compare.compare(a, b, 0.02, compare.DEFAULT_GRIDS)
        c = write_render(self.root / "c", {"r_eye_cam": (24, 16, self.scene())})
        with self.assertRaises(compare.NotComparable):
            compare.compare(a, c, 0.02, compare.DEFAULT_GRIDS)
        with self.assertRaises(compare.NotComparable):
            compare.compare(a, self.root / "empty", 0.02, compare.DEFAULT_GRIDS)

    def test_cli(self) -> None:
        a = write_render(self.root / "a", {"CameraTop": (16, 12, self.scene()[:1] and [frame(16, 12, lambda x, y: (x, y, 0))])},
                         robot="rc_nao")
        b = write_render(self.root / "b", {"CameraTop": (16, 12, [frame(16, 12, lambda x, y: (x, y, 0))])}, robot="rc_nao")
        proc = subprocess.run([sys.executable, str(SCRIPT), str(a), str(b), "--max-retina-delta", "0.02",
                               "--grid", "CameraTop=4x3"], capture_output=True, text=True, check=False)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertEqual(json.loads(proc.stdout)["cameras"]["rc_nao/CameraTop"]["retina_delta"], {"4x3": 0.0})
        proc = subprocess.run([sys.executable, str(SCRIPT), str(a), str(self.root / "none"), "--max-retina-delta", "0.02"],
                              capture_output=True, text=True, check=False)
        self.assertEqual(proc.returncode, 2)
        proc = subprocess.run([sys.executable, str(SCRIPT), str(a), str(b)], capture_output=True, text=True, check=False)
        self.assertEqual(proc.returncode, 2)  # the threshold is required


if __name__ == "__main__":
    unittest.main()
