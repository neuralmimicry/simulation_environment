// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

#include "nao_senses.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace nm_webots {

enum class NaoFallKind { upright, face_down, face_up, side_left, side_right };

inline const char *nao_fall_kind_name(NaoFallKind kind) {
  switch (kind) {
    case NaoFallKind::face_down: return "face_down";
    case NaoFallKind::face_up: return "face_up";
    case NaoFallKind::side_left: return "side_left";
    case NaoFallKind::side_right: return "side_right";
    default: return "upright";
  }
}

// Classify a lying torso from world-up expressed in the torso frame
// (x forward, y left, z up). Face down: the chest faces the ground, so up is
// along -x. On the back: +x. Lying on the left side: up is along -y.
inline NaoFallKind classify_nao_fall(const std::array<double, 3> &up_body, double fallen_tilt_rad) {
  const NaoTilt tilt = nao_tilt_from_up(up_body);
  if (tilt.total < fallen_tilt_rad)
    return NaoFallKind::upright;
  if (std::fabs(up_body[0]) >= std::fabs(up_body[1]))
    return up_body[0] < 0.0 ? NaoFallKind::face_down : NaoFallKind::face_up;
  return up_body[1] < 0.0 ? NaoFallKind::side_left : NaoFallKind::side_right;
}

enum class NaoRecoveryAction { none, stand_up_from_front, reset_to_home };

// Where a reset puts the body. A NAO that fell is set upright where it lies, so
// one that walked into another habitat stays there; only a body that dropped
// through the floor or left the world's ground returns to its home pad.
enum class NaoResetPlace { where_it_lies, home_pad };

inline NaoResetPlace nao_reset_place(bool left_world_or_dropped) {
  return left_world_or_dropped ? NaoResetPlace::home_pad : NaoResetPlace::where_it_lies;
}

// Yaw (rotation about world +Z) of a Webots 3x3 row-major orientation matrix.
inline double nao_yaw_from_orientation(const double *orientation) {
  return std::atan2(orientation[3], orientation[0]);
}

struct NaoSafetyConfig {
  double fallen_tilt_rad = 0.87;     // 50 deg: walking never leans this far.
  double alarm_tilt_rad = 0.785;     // 45 deg: report a vestibular alarm.
  double fallen_hold_ms = 2000.0;    // Sustained lying before any recovery.
  double upright_tilt_rad = 0.35;    // 20 deg counts as upright again.
  double recovered_hold_ms = 1000.0;
  double stand_up_settle_ms = 1500.0;
  int max_stand_up_attempts = 2;
  double min_reset_interval_ms = 15000.0;
  double max_reset_interval_ms = 120000.0;
  double post_reset_grace_ms = 3000.0;
  double stable_upright_ms = 30000.0;  // Clears reset back-off after a good spell.
};

// Fall detection and self-righting policy. Pure logic on simulation time so
// the Webots step loop never blocks; the glue executes the returned action.
class NaoSafety {
 public:
  explicit NaoSafety(NaoSafetyConfig config = {}) : config_(config) {}

  void update(const std::array<double, 3> &up_body, double now_ms) {
    now_ms_ = now_ms;
    const NaoTilt tilt = nao_tilt_from_up(up_body);
    tilt_rad_ = tilt.total;
    kind_ = classify_nao_fall(up_body, config_.fallen_tilt_rad);
    if (kind_ != NaoFallKind::upright) {
      if (lying_since_ms_ < 0.0)
        lying_since_ms_ = now_ms;
      upright_since_ms_ = -1.0;
    } else {
      lying_since_ms_ = -1.0;
      if (tilt_rad_ <= config_.upright_tilt_rad) {
        if (upright_since_ms_ < 0.0)
          upright_since_ms_ = now_ms;
      } else {
        upright_since_ms_ = -1.0;
      }
    }
    if (fallen())
      episode_active_ = true;
    if (episode_active_ && upright_for(config_.recovered_hold_ms)) {
      episode_active_ = false;
      recovered_event_ = true;
      ++recoveries_;
    }
    if (upright_for(config_.stable_upright_ms)) {
      consecutive_resets_ = 0;
      stand_up_attempts_ = 0;
    }
  }

  bool fallen() const {
    return lying_since_ms_ >= 0.0 && now_ms_ - lying_since_ms_ >= config_.fallen_hold_ms;
  }
  bool lying() const { return lying_since_ms_ >= 0.0; }
  bool alarm() const { return tilt_rad_ > config_.alarm_tilt_rad || recovering_; }
  bool recovering() const { return recovering_; }
  NaoFallKind kind() const { return kind_; }
  double tilt_rad() const { return tilt_rad_; }

  // The body may take brain commands only while upright and not self-righting.
  bool body_ready() const { return !recovering_ && !lying() && now_ms_ >= grace_until_ms_; }

  // Ask for an out-of-bounds or dropped-body reset. It is still rate-limited.
  void request_reset() { reset_requested_ = true; }

  NaoRecoveryAction next_action(bool stand_up_available) {
    if (recovering_ || now_ms_ < grace_until_ms_)
      return NaoRecoveryAction::none;
    const bool want_reset = reset_requested_ ||
        (fallen() && !(kind_ == NaoFallKind::face_down && stand_up_available &&
                       stand_up_attempts_ < config_.max_stand_up_attempts));
    if (fallen() && !want_reset) {
      ++stand_up_attempts_;
      recovering_ = true;
      return NaoRecoveryAction::stand_up_from_front;
    }
    if (!want_reset)
      return NaoRecoveryAction::none;
    if (now_ms_ < next_reset_allowed_ms_) {
      reset_deferred_ = true;
      return NaoRecoveryAction::none;
    }
    return NaoRecoveryAction::reset_to_home;
  }

  void on_stand_up_finished() {
    recovering_ = false;
    grace_until_ms_ = now_ms_ + config_.stand_up_settle_ms;
    // Measure the post-manoeuvre posture afresh after it has settled.
    lying_since_ms_ = -1.0;
  }

  void on_reset() {
    ++resets_;
    ++consecutive_resets_;
    stand_up_attempts_ = 0;
    reset_requested_ = false;
    reset_deferred_ = false;
    recovering_ = false;
    lying_since_ms_ = -1.0;
    upright_since_ms_ = -1.0;
    grace_until_ms_ = now_ms_ + config_.post_reset_grace_ms;
    // Back off exponentially while resets keep failing, so a body stuck in a
    // bad spot cannot thrash the physics engine.
    const double factor = std::pow(2.0, std::max(0, consecutive_resets_ - 1));
    next_reset_allowed_ms_ = now_ms_ + std::min(config_.max_reset_interval_ms,
                                                config_.min_reset_interval_ms * factor);
  }

  bool take_recovered_event() {
    const bool event = recovered_event_;
    recovered_event_ = false;
    return event;
  }

  bool take_reset_deferred() {
    const bool deferred = reset_deferred_;
    reset_deferred_ = false;
    return deferred;
  }

  std::uint64_t resets() const { return resets_; }
  std::uint64_t recoveries() const { return recoveries_; }
  int stand_up_attempts() const { return stand_up_attempts_; }
  double next_reset_allowed_ms() const { return next_reset_allowed_ms_; }

 private:
  bool upright_for(double duration_ms) const {
    return upright_since_ms_ >= 0.0 && now_ms_ - upright_since_ms_ >= duration_ms;
  }

  NaoSafetyConfig config_;
  double now_ms_ = 0.0;
  double tilt_rad_ = 0.0;
  NaoFallKind kind_ = NaoFallKind::upright;
  double lying_since_ms_ = -1.0;
  double upright_since_ms_ = -1.0;
  double grace_until_ms_ = 0.0;
  double next_reset_allowed_ms_ = 0.0;
  bool recovering_ = false;
  bool episode_active_ = false;
  bool recovered_event_ = false;
  bool reset_requested_ = false;
  bool reset_deferred_ = false;
  int stand_up_attempts_ = 0;
  int consecutive_resets_ = 0;
  std::uint64_t resets_ = 0;
  std::uint64_t recoveries_ = 0;
};

}  // namespace nm_webots
