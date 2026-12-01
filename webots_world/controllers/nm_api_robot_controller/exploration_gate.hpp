// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

namespace nm_webots {

// AARNN may defer a sensory frame while the shared brain answers a stimulus
// mirrored from Gail. The orchestrator then replies 2xx (normally 202) with
// {"status":"deferred","reason":...,"retry_after_ms":...}. The frame was not
// injected, so the robot must not read activity or act on stale output.
// Servers that predate deferral reply 2xx without a status; that is admission.
inline constexpr long kDefaultDeferralRetryMs = 2000;
inline constexpr long kMinDeferralRetryMs = 250;
inline constexpr long kMaxDeferralRetryMs = 30000;

struct LlmMirrorState {
  bool present = false;
  bool active = false;
  bool idle_known = false;
  std::uint64_t idle_ms = 0;
  std::uint64_t hold_ms = 0;
};

struct InjectReply {
  bool deferred = false;
  long retry_after_ms = 0;
  std::string reason;
  LlmMirrorState llm_mirror;
};

// Bound the server's back-off hint: a missing or malformed hint must not stall
// the robot indefinitely, and a zero hint must not hammer a busy orchestrator.
inline long clamp_retry_after_ms(const nlohmann::json &value) {
  double requested = static_cast<double>(kDefaultDeferralRetryMs);
  if (value.is_number())
    requested = value.get<double>();
  if (!std::isfinite(requested))
    requested = static_cast<double>(kDefaultDeferralRetryMs);
  return static_cast<long>(std::clamp(requested, static_cast<double>(kMinDeferralRetryMs),
                                      static_cast<double>(kMaxDeferralRetryMs)));
}

inline LlmMirrorState parse_llm_mirror(const nlohmann::json &document) {
  LlmMirrorState state;
  if (!document.is_object())
    return state;
  const auto found = document.find("llm_mirror");
  if (found == document.end() || !found->is_object())
    return state;
  state.present = true;
  const auto active = found->find("active");
  state.active = active != found->end() && active->is_boolean() && active->get<bool>();
  const auto idle = found->find("idle_ms");
  if (idle != found->end() && idle->is_number_unsigned()) {
    state.idle_known = true;
    state.idle_ms = idle->get<std::uint64_t>();
  } else if (idle != found->end() && idle->is_number_integer() && idle->get<long long>() >= 0) {
    state.idle_known = true;
    state.idle_ms = static_cast<std::uint64_t>(idle->get<long long>());
  }
  const auto hold = found->find("hold_ms");
  if (hold != found->end() && hold->is_number() && hold->get<double>() >= 0.0)
    state.hold_ms = static_cast<std::uint64_t>(hold->get<double>());
  return state;
}

// Classify a 2xx /simulation/aer/inject reply. Only an explicit
// status=="deferred" is a deferral; any other 2xx body, including an empty or
// unparsable one, keeps today's meaning of an admitted frame.
inline InjectReply classify_inject_reply(long http_status, const std::string &body) {
  InjectReply reply;
  if (http_status < 200 || http_status >= 300 || body.empty())
    return reply;
  const auto document = nlohmann::json::parse(body, nullptr, false);
  if (document.is_discarded() || !document.is_object())
    return reply;
  reply.llm_mirror = parse_llm_mirror(document);
  const auto status = document.find("status");
  if (status == document.end() || !status->is_string() || status->get<std::string>() != "deferred")
    return reply;
  reply.deferred = true;
  const auto retry = document.find("retry_after_ms");
  reply.retry_after_ms = clamp_retry_after_ms(retry == document.end() ? nlohmann::json() : *retry);
  const auto reason = document.find("reason");
  reply.reason = reason != document.end() && reason->is_string() ? reason->get<std::string>()
                                                                   : std::string("unspecified");
  return reply;
}

// Tracks exploration pauses so the controller logs one line per transition
// rather than one per deferred frame.
class ExplorationGate {
 public:
  struct Transition {
    bool changed = false;
    double paused_ms = 0.0;
    std::uint64_t deferred_frames = 0;
  };

  Transition on_deferred(double now_ms) {
    ++deferred_frames_;
    Transition transition;
    if (!paused_) {
      paused_ = true;
      paused_since_ms_ = now_ms;
      transition.changed = true;
    }
    transition.deferred_frames = deferred_frames_;
    return transition;
  }

  Transition on_admitted(double now_ms) {
    Transition transition;
    if (paused_) {
      transition.changed = true;
      transition.paused_ms = std::max(0.0, now_ms - paused_since_ms_);
      transition.deferred_frames = deferred_frames_;
      paused_ = false;
      deferred_frames_ = 0;
    }
    return transition;
  }

  bool paused() const { return paused_; }

 private:
  bool paused_ = false;
  double paused_since_ms_ = 0.0;
  std::uint64_t deferred_frames_ = 0;
};

}  // namespace nm_webots
