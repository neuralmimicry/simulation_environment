// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// Light intensities the supervisor writes at run time (the day-night cycle,
// the dock beacon) are tuned for Webots R2025a. In R2025a, PBR diffuse
// lighting grew with intensity squared. From R2025b it grows linearly
// (cyberbotics/webots#7036). Writing the R2025a value squared keeps the
// diffuse lighting the same. The world files use the same mapping, applied by
// scripts/webots_content_upgrade.py; docs/webots-r2027a.md lists the values.
// This header has no Webots dependency, so the policy tests can cover it.

#include <cctype>
#include <cstdlib>

namespace nm_webots {

// True when the Webots release named by `version` (as exported to
// controllers in WEBOTS_VERSION, for example "R2027a") lights PBR materials
// linearly in intensity. A missing or unreadable value means the release
// this repository targets, R2027a, which is linear.
inline bool linear_pbr_lighting(const char *version) {
  if (version == nullptr || version[0] != 'R')
    return true;
  int year = 0;
  for (int i = 1; i <= 4; ++i) {
    if (!std::isdigit(static_cast<unsigned char>(version[i])))
      return true;
    year = year * 10 + (version[i] - '0');
  }
  const char revision = version[5];
  if (revision < 'a' || revision > 'z')
    return true;
  return year > 2025 || (year == 2025 && revision >= 'b');
}

// Reads WEBOTS_VERSION from the controller's environment.
inline bool linear_pbr_lighting() { return linear_pbr_lighting(std::getenv("WEBOTS_VERSION")); }

// The intensity to write so the lighting matches `r2025a_intensity` as seen
// in Webots R2025a.
inline double pbr_light_intensity(double r2025a_intensity, bool linear) {
  return linear ? r2025a_intensity * r2025a_intensity : r2025a_intensity;
}

}  // namespace nm_webots
