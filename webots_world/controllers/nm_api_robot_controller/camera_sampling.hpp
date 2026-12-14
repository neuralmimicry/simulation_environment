// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cstdlib>

namespace nm_webots {

// DeviceMapper enables every camera at the physics step (8 ms in the shared
// world). Each camera sample renders the whole shared scene, and Webots waits
// for those renders before it steps again, so a fleet of camera-eyed bodies
// sampled at 8 ms spends most of the world's time rendering. A longer period
// (NM_WEBOTS_CAMERA_PERIOD_MS) is rounded up to whole physics steps; zero,
// negative or unparsable values keep the physics step.
inline int camera_sample_period_ms(int timestep_ms, int requested_ms) {
  timestep_ms = std::max(1, timestep_ms);
  if (requested_ms <= timestep_ms)
    return timestep_ms;
  return ((requested_ms + timestep_ms - 1) / timestep_ms) * timestep_ms;
}

inline int parse_camera_period_ms(const char *raw) {
  if (!raw || !*raw)
    return 0;
  errno = 0;
  char *end = nullptr;
  const long value = std::strtol(raw, &end, 10);
  if (errno != 0 || end == raw || *end != '\0' || value <= 0 || value > 10000)
    return 0;
  return static_cast<int>(value);
}

}  // namespace nm_webots
