#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License. See LICENSE in the project root.
"""Check Webots assets copied from the adjacent authoritative AARNN source."""

import argparse
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
COPIED_FILES = (
    "scripts/robot_profiles.py",
    "sim/content/catalog.json",
    "webots_world/configs/config_celegans_webots.json",
    "webots_world/configs/config_celegans_webots.io_alignment.json",
    "webots_world/configs/config_drosophila_webots.json",
    "webots_world/configs/config_drosophila_webots.io_alignment.json",
    "webots_world/configs/config_drosophila_banc_webots.json",
    "webots_world/configs/config_drosophila_banc_webots.io_alignment.json",
    "webots_world/configs/config_drosophila_fafb_webots.json",
    "webots_world/configs/config_drosophila_fafb_webots.io_alignment.json",
    "webots_world/configs/config_hexapod_webots.json",
    "webots_world/configs/config_hexapod_webots.io_alignment.json",
    "webots_world/configs/config_nao_webots.json",
    "webots_world/configs/config_zebrafish_webots.json",
    "webots_world/configs/config_zebrafish_webots.io_alignment.json",
    "webots_world/controllers/nao_nn_controller_uds/nao_nn_controller_uds.cpp",
    "webots_world/protos/CelegansRobot.proto",
    "webots_world/protos/DrosophilaRobot.proto",
    "webots_world/protos/DrosophilaBancRobot.proto",
    "webots_world/protos/DrosophilaFafbRobot.proto",
    "webots_world/protos/DrosophilaMelanogaster.proto",
    "webots_world/protos/DrosophilaMelanogaster.proto.license",
    "webots_world/protos/DrosophilaMelanogasterMale.proto",
    "webots_world/protos/DrosophilaMelanogasterMale.proto.license",
    "webots_world/protos/HexapodRobot.proto",
    "webots_world/protos/ZebrafishRobot.proto",
    "webots_world/worlds/celegans_neuroworld.wbt",
    "webots_world/worlds/drosophila_neuroworld.wbt",
    "webots_world/worlds/hexapod_neuroworld.wbt",
    "webots_world/worlds/neuroworld.wbt",
    "webots_world/worlds/zebrafish_neuroworld.wbt",
)
# Generated directories copied whole (every file, including LICENSE, NOTICE and the
# REUSE .license sidecars, must match and nothing may be missing or extra).
COPIED_TREES = (
    "webots_world/protos/meshes/drosophila_melanogaster",
)
# Files kept under a different path here: (AARNN source, this repository).
COPIED_PAIRS = (
    ("docs/research/drosophila-io-map-2026-12-14/mn_joint_map.csv",
     "webots_world/controllers/nm_api_robot_controller/fly_data/mn_joint_map.csv"),
    ("docs/research/drosophila-io-map-2026-12-14/sensory_channels.csv",
     "webots_world/controllers/nm_api_robot_controller/fly_data/sensory_channels.csv"),
    # The M4 connectome networks' output MNs and channel labels (the motor
    # decoder drosophila_mn_muscles_v1 and the slot 06/09 bindings).
    ("docs/research/drosophila-network-m4-2026-12-14/banc/mn_outputs.csv",
     "webots_world/controllers/nm_api_robot_controller/fly_data/mn_outputs_banc.csv"),
    ("docs/research/drosophila-network-m4-2026-12-14/malecns/mn_outputs.csv",
     "webots_world/controllers/nm_api_robot_controller/fly_data/mn_outputs_malecns.csv"),
    ("docs/research/drosophila-network-m4-2026-12-14/banc/channel_labels.json",
     "webots_world/configs/drosophila_banc_bio_channel_labels.json"),
    ("docs/research/drosophila-network-m4-2026-12-14/malecns/channel_labels.json",
     "webots_world/configs/drosophila_malecns_bio_channel_labels.json"),
)


def tree_files(root: Path) -> set:
    return {path.relative_to(root).as_posix() for path in root.rglob("*") if path.is_file()}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--aarnn-root", type=Path, default=ROOT.parent / "aarnn_rust",
        help="Path to the authoritative AARNN checkout",
    )
    args = parser.parse_args()
    source_root = args.aarnn_root.resolve()
    if not (source_root / "scripts/regenerate_simulator_assets.py").is_file():
        parser.error(f"AARNN source checkout not found at {source_root}")

    stale = []
    for relative in COPIED_FILES:
        source = source_root / relative
        target = ROOT / relative
        if not source.is_file() or not target.is_file():
            stale.append(relative)
        elif relative.endswith(".cpp"):
            # The upstream controller contains a few trailing spaces that
            # should not be copied into this repository's review diff.
            normalized = lambda path: [line.rstrip() for line in path.read_text().splitlines()]
            if normalized(source) != normalized(target):
                stale.append(relative)
        elif source.read_bytes() != target.read_bytes():
            stale.append(relative)
    for relative in COPIED_TREES:
        source, target = source_root / relative, ROOT / relative
        source_files = tree_files(source) if source.is_dir() else set()
        target_files = tree_files(target) if target.is_dir() else set()
        if not source_files:
            stale.append(relative + "/")
        for name in sorted(source_files ^ target_files):
            stale.append(f"{relative}/{name}")
        for name in sorted(source_files & target_files):
            if (source / name).read_bytes() != (target / name).read_bytes():
                stale.append(f"{relative}/{name}")
    for source_relative, target_relative in COPIED_PAIRS:
        source, target = source_root / source_relative, ROOT / target_relative
        if not source.is_file() or not target.is_file() or source.read_bytes() != target.read_bytes():
            stale.append(f"{target_relative} (from {source_relative})")
    if stale:
        raise SystemExit("AARNN Webots asset parity mismatch:\n  " + "\n  ".join(stale))
    trees = sum(len(tree_files(ROOT / relative)) for relative in COPIED_TREES)
    print(f"AARNN Webots source parity verified ({len(COPIED_FILES)} files, "
          f"{trees} files in {len(COPIED_TREES)} trees, {len(COPIED_PAIRS)} renamed copies)")


if __name__ == "__main__":
    main()
