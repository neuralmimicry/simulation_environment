// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>

namespace nm_webots {

inline constexpr std::chrono::seconds kSameFrameRetryWindow{120};

enum class InjectionResult {
  admitted,
  // 2xx with status "deferred": the brain is busy with a Gail-mirrored
  // stimulus, so this frame was not injected and must not be retried as-is.
  deferred,
  retryable_failure,
  permanent_failure,
};

inline InjectionResult classify_injection_failure(bool transport_failure,
                                                   long http_status) {
  if (transport_failure || http_status == 408 || http_status == 425 ||
      http_status == 429 || (http_status >= 500 && http_status <= 599))
    return InjectionResult::retryable_failure;
  return InjectionResult::permanent_failure;
}

inline bool is_retryable_injection_failure(bool transport_failure, long http_status) {
  return classify_injection_failure(transport_failure, http_status) ==
         InjectionResult::retryable_failure;
}

inline std::chrono::milliseconds same_frame_retry_delay(std::uint32_t retry_index) {
  constexpr std::array<long, 7> delays_ms{250, 500, 1000, 2000, 4000, 8000, 16000};
  const auto index = std::min<std::size_t>(retry_index, delays_ms.size() - 1);
  return std::chrono::milliseconds(delays_ms[index]);
}

// A permanent rejection (HTTP 4xx: no peripheral grant yet, a frame the
// network cannot take) parks the robot's input session instead of ending it:
// the grant or the network can appear later, and the robot must pick it up
// without a world restart. The worker thread sleeps, so the world keeps
// stepping; it then retries with the newest frame. The first retry comes
// after 30 s and the delay doubles to a 10 min ceiling. AARNN reports a
// granted but unregistered network as 503, which takes the same-frame retry
// path above instead.
inline std::chrono::seconds parked_session_delay(std::uint32_t consecutive_rejections) {
  constexpr std::array<long, 6> delays_s{30, 60, 120, 240, 480, 600};
  const auto index = std::min<std::size_t>(
      consecutive_rejections == 0 ? 0 : consecutive_rejections - 1, delays_s.size() - 1);
  return std::chrono::seconds(delays_s[index]);
}

}  // namespace nm_webots
