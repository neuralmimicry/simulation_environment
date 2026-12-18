#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Compare two retina-check renders (run_check.sh): what the robots' networks
would see, renderer against renderer.

For every robot camera in both renders, frame by frame:
- full image (RGB, alpha ignored): mean absolute error, largest difference
  (0-255) and PSNR;
- retina: the image encoded as AARNN's DeviceMapper does it
  (aarnn_rust include/device_mapper.hpp): each cell of a COLSxROWS grid is
  the mean of Webots' integer gray (r+g+b)/3 over its pixels, divided by
  255, and encoded as log1p(9 g) / log1p(9). The largest |a - b| over all
  cells and frames is the camera's retina delta.

Default grids: the fly eyes (l_eye_cam, r_eye_cam) 12x8, the fly profile's
retina (NM_DROS_CAMERA_RETINA_WIDTH/HEIGHT); the NAO's CameraTop and
CameraBottom 16x12 and 8x6. --grid CAMERA=COLSxROWS replaces a camera's
grids (repeat it for several).

The renders pass if every camera's retina delta is at most
--max-retina-delta (required: the owner sets the threshold; 0.02, a quarter
of DeviceMapper's 0.08 event threshold, is the proposal). Prints a JSON
summary. Exit status: 0 pass, 1 fail, 2 renders missing, empty or not
comparable (different cameras, sizes or frame counts).

    compare.py A_DIR B_DIR --max-retina-delta 0.02 [--grid l_eye_cam=12x8]
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

LOG_GAIN = 9.0
DEFAULT_GRIDS: dict[str, list[tuple[int, int]]] = {
    "l_eye_cam": [(12, 8)],
    "r_eye_cam": [(12, 8)],
    "CameraTop": [(16, 12), (8, 6)],
    "CameraBottom": [(16, 12), (8, 6)],
}


def gray_rows(image: bytes, width: int, height: int) -> list[list[int]]:
    """Webots' Camera::imageGetGray for every pixel: (r + g + b) / 3, integer."""
    rows = []
    stride = width * 4
    for y in range(height):
        row = image[y * stride:(y + 1) * stride]
        rows.append([(row[i] + row[i + 1] + row[i + 2]) // 3 for i in range(0, stride, 4)])
    return rows


def retina(gray: list[list[int]], width: int, height: int, cols: int, rows: int) -> list[float]:
    """DeviceMapper's encoded retina, row-major (cell bounds as there)."""
    norm = math.log1p(LOG_GAIN)
    out = []
    for ry in range(rows):
        y0 = (ry * height) // rows
        y1 = ((ry + 1) * height) // rows
        if y1 <= y0:
            y1 = min(height, y0 + 1)
        for rx in range(cols):
            x0 = (rx * width) // cols
            x1 = ((rx + 1) * width) // cols
            if x1 <= x0:
                x1 = min(width, x0 + 1)
            total = 0
            count = 0
            for y in range(y0, y1):
                line = gray[y]
                total += sum(line[x0:x1])
                count += x1 - x0
            mean = min(1.0, max(0.0, total / (255.0 * count))) if count else 0.0
            out.append(min(1.0, max(0.0, math.log1p(LOG_GAIN * mean) / norm)))
    return out


def image_stats(a: bytes, b: bytes) -> tuple[float, int, float]:
    """(MAE, max abs difference, PSNR in dB; inf when identical) over RGB."""
    total = 0
    sq = 0
    peak = 0
    n = 0
    for i in range(0, len(a), 4):
        for k in range(3):
            d = abs(a[i + k] - b[i + k])
            total += d
            sq += d * d
            if d > peak:
                peak = d
        n += 3
    mae = total / n if n else 0.0
    mse = sq / n if n else 0.0
    psnr = math.inf if mse == 0 else 10.0 * math.log10(255.0 ** 2 / mse)
    return mae, peak, psnr


def cameras(render: Path) -> dict[str, dict]:
    """robot/camera -> meta, from every robot's meta.json."""
    out = {}
    for meta_file in sorted(render.glob("*/meta.json")):
        robot = meta_file.parent.name
        for cam, meta in json.loads(meta_file.read_text()).items():
            out[f"{robot}/{cam}"] = meta
    return out


class NotComparable(Exception):
    pass


def compare(a_dir: Path, b_dir: Path, max_delta: float,
            grids: dict[str, list[tuple[int, int]]]) -> dict:
    a_cams, b_cams = cameras(a_dir), cameras(b_dir)
    if not a_cams or not b_cams:
        raise NotComparable(f"no camera frames in {a_dir if not a_cams else b_dir}")
    if set(a_cams) != set(b_cams):
        raise NotComparable(f"different cameras: {sorted(a_cams)} vs {sorted(b_cams)}")
    result: dict = {"max_retina_delta": max_delta, "cameras": {}}
    worst = 0.0
    for key in sorted(a_cams):
        ma, mb = a_cams[key], b_cams[key]
        w, h = ma["width"], ma["height"]
        if (w, h) != (mb["width"], mb["height"]) or ma["frames"] != mb["frames"] or ma["frames"] == 0:
            raise NotComparable(f"{key}: {w}x{h}x{ma['frames']} vs {mb['width']}x{mb['height']}x{mb['frames']}")
        cam = key.split("/", 1)[1]
        cam_grids = grids.get(cam, [])
        maes, peaks, psnrs = [], [], []
        deltas = {f"{c}x{r}": 0.0 for c, r in cam_grids}
        for n in range(ma["frames"]):
            fa = (a_dir / key / f"{n:03d}.bgra").read_bytes()
            fb = (b_dir / key / f"{n:03d}.bgra").read_bytes()
            if len(fa) != w * h * 4 or len(fb) != w * h * 4:
                raise NotComparable(f"{key} frame {n}: {len(fa)} / {len(fb)} bytes, expected {w * h * 4}")
            mae, peak, psnr = image_stats(fa, fb)
            maes.append(mae)
            peaks.append(peak)
            psnrs.append(psnr)
            if cam_grids:
                ga, gb = gray_rows(fa, w, h), gray_rows(fb, w, h)
                for c, r in cam_grids:
                    ra, rb = retina(ga, w, h, c, r), retina(gb, w, h, c, r)
                    d = max(abs(x - y) for x, y in zip(ra, rb))
                    deltas[f"{c}x{r}"] = max(deltas[f"{c}x{r}"], d)
        cam_worst = max(deltas.values(), default=0.0)
        worst = max(worst, cam_worst)
        finite = [p for p in psnrs if math.isfinite(p)]
        result["cameras"][key] = {
            "size": f"{w}x{h}", "frames": ma["frames"],
            "image_mae": round(sum(maes) / len(maes), 4), "image_max_abs": max(peaks),
            "image_psnr_db_min": round(min(finite), 2) if finite else None,
            "retina_delta": {g: round(v, 5) for g, v in deltas.items()},
            "pass": cam_worst <= max_delta,
        }
    result["worst_retina_delta"] = round(worst, 5)
    result["pass"] = worst <= max_delta
    return result


def parse_grid(text: str) -> tuple[str, tuple[int, int]]:
    cam, _, size = text.partition("=")
    cols, _, rows = size.lower().partition("x")
    if not cam or not cols.isdigit() or not rows.isdigit() or int(cols) < 1 or int(rows) < 1:
        raise argparse.ArgumentTypeError(f"--grid wants CAMERA=COLSxROWS, not {text!r}")
    return cam, (int(cols), int(rows))


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("a", type=Path)
    ap.add_argument("b", type=Path)
    ap.add_argument("--max-retina-delta", type=float, required=True)
    ap.add_argument("--grid", type=parse_grid, action="append", default=[])
    args = ap.parse_args(argv)
    grids = dict(DEFAULT_GRIDS)
    replaced: dict[str, list[tuple[int, int]]] = {}
    for cam, size in args.grid:
        replaced.setdefault(cam, []).append(size)
    grids.update(replaced)
    try:
        result = compare(args.a, args.b, args.max_retina_delta, grids)
    except (NotComparable, OSError, ValueError, KeyError) as error:
        print(json.dumps({"pass": False, "error": str(error)}))
        return 2
    print(json.dumps(result, indent=1, sort_keys=True, default=str))
    return 0 if result["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
