# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Unit tests for scripts/dphys/webots_gl_prefs.py (pinned OpenGL preferences)."""

from __future__ import annotations

import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import webots_gl_prefs as prefs  # noqa: E402

# A preferences file as Webots writes it (Qt INI, with the [%General] escape).
EXISTING = """[Directories]
projects=/home/u/webots

[%General]
startupMode=Real-time
theme=webots_classic.qss

[Internal]
firstLaunch=true
lastUpdate=1

[OpenGL]
GTAO=2
disableAntiAliasing=false
disableShadows=false
textureFiltering=4
textureQuality=4

[View3d]
hideAllCameraOverlays=false
"""


def parse(text: str) -> dict[str, dict[str, str]]:
    out: dict[str, dict[str, str]] = {}
    section = ""
    for line in text.splitlines():
        s = line.strip()
        if s.startswith("[") and s.endswith("]"):
            section = s[1:-1]
            out.setdefault(section, {})
        elif "=" in s:
            k, v = s.split("=", 1)
            out.setdefault(section, {})[k] = v
    return out


class PrefsTest(unittest.TestCase):
    def test_existing_file_keeps_everything_else(self) -> None:
        new = prefs.apply(EXISTING, prefs.PROFILES["mesa"])
        got = parse(new)
        self.assertEqual(got["OpenGL"], {"GTAO": "0", "disableAntiAliasing": "true", "disableShadows": "true",
                                         "textureFiltering": "4", "textureQuality": "3"})
        self.assertEqual(got["Internal"], {"firstLaunch": "false", "lastUpdate": "1"})
        self.assertEqual(got["%General"], {"startupMode": "Real-time", "theme": "webots_classic.qss"})
        self.assertEqual(got["View3d"], {"hideAllCameraOverlays": "false"})
        # Only the pinned values' lines changed, in place.
        changed = [(a, b) for a, b in zip(EXISTING.splitlines(), new.splitlines()) if a != b]
        self.assertEqual(len(EXISTING.splitlines()), len(new.splitlines()))
        self.assertEqual(len(changed), 5)

    def test_idempotent(self) -> None:
        once = prefs.apply(EXISTING, prefs.PROFILES["mesa"])
        self.assertEqual(prefs.apply(once, prefs.PROFILES["mesa"]), once)

    def test_missing_keys_and_sections_are_added(self) -> None:
        text = "[%General]\nx=1\n\n[OpenGL]\nGTAO=2\n\n[View3d]\ny=2\n"
        got = parse(prefs.apply(text, prefs.PROFILES["mesa"]))
        self.assertEqual(got["OpenGL"]["disableShadows"], "true")
        self.assertEqual(got["OpenGL"]["GTAO"], "0")
        self.assertEqual(got["Internal"], {"firstLaunch": "false"})
        self.assertEqual(got["View3d"], {"y": "2"})
        self.assertEqual(got["%General"], {"x": "1"})

    def test_new_file(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp, "Cyberbotics", "Webots-R2027a.conf")
            sig = prefs.pin(path, "mesa")
            self.assertEqual(sig, prefs.signature("mesa"))
            self.assertEqual(parse(path.read_text()), {s: dict(kv) for s, kv in prefs.PROFILES["mesa"].items()})

    def test_profile_none_touches_nothing(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp, "Webots-R2027a.conf")
            self.assertEqual(prefs.pin(path, "none"), "none")
            self.assertFalse(path.exists())

    def test_signature_is_stable_and_distinct(self) -> None:
        self.assertEqual(prefs.signature("mesa"), prefs.signature("mesa"))
        self.assertRegex(prefs.signature("mesa"), r"^mesa-[0-9a-f]{10}$")
        self.assertNotIn("|", prefs.signature("mesa"))
        self.assertEqual(prefs.signature("none"), "none")

    def test_conf_path_and_release(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            Path(tmp, "resources").mkdir()
            Path(tmp, "resources", "version.txt").write_text("R2027a revision 1\n")
            self.assertEqual(prefs.release_name(tmp), "R2027a")
            with mock.patch.dict(os.environ, {"XDG_CONFIG_HOME": "/x/cfg"}):
                self.assertEqual(str(prefs.conf_path("R2027a")), "/x/cfg/Cyberbotics/Webots-R2027a.conf")


if __name__ == "__main__":
    unittest.main()
