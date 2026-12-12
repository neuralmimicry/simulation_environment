// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace nm_webots {

// Sensory contract nao_senses_v1: 32 virtual channels for the shared SNN.
//
// The API bridge turns a channel into an input spike when its value is at or
// above input_spike_threshold (0.5). Raw sonar ranges or joint angles would
// cross 0.5 at arbitrary physical points, so every channel here is a graded
// [0, 1] value whose 0.5 crossing is the documented event. Transient events
// (bumper taps, fast rotations, retinal changes) are peak-held with a short
// decay so a frame sampled every ~100 ms still sees them.
//
// Index  Name                       Spike (value >= 0.5) when
//  0     sonar_left_near            left sonar echo nearer than 0.50 m
//  1     sonar_left_mid             left sonar echo between 0.50 and 1.50 m
//  2     sonar_right_near           right sonar echo nearer than 0.50 m
//  3     sonar_right_mid            right sonar echo between 0.50 and 1.50 m
//  4     bumper_lfoot_left          LFoot/Bumper/Left pressed (held 250 ms)
//  5     bumper_lfoot_right         LFoot/Bumper/Right pressed (held 250 ms)
//  6     bumper_rfoot_left          RFoot/Bumper/Left pressed (held 250 ms)
//  7     bumper_rfoot_right         RFoot/Bumper/Right pressed (held 250 ms)
//  8     load_lfoot                 left sole (LFsr) carries >= 25 % body weight
//  9     load_rfoot                 right sole (RFsr) carries >= 25 % body weight
// 10     load_shift_left            >= 65 % of the sole load is on the left foot
// 11     load_shift_right           >= 65 % of the sole load is on the right foot
// 12     tilt_forward               torso pitched forward >= 0.12 rad (otolith)
// 13     tilt_backward              torso pitched backward >= 0.12 rad
// 14     tilt_left                  torso rolled left >= 0.12 rad
// 15     tilt_right                 torso rolled right >= 0.12 rad
// 16     yaw_rate_left              turning left (CCW) faster than 0.20 rad/s
// 17     yaw_rate_right             turning right (CW) faster than 0.20 rad/s
// 18     pitch_rate_forward         gyro pitching forward faster than 0.50 rad/s
// 19     pitch_rate_backward        gyro pitching backward faster than 0.50 rad/s
// 20     head_yaw_left              head turned left >= 0.25 rad (HeadYawS)
// 21     head_yaw_right             head turned right >= 0.25 rad
// 22     head_pitch_down            head pitched down >= 0.12 rad (HeadPitchS)
// 23     head_pitch_up              head pitched up >= 0.12 rad
// 24     vision_on_left             >= 4 % of the left third's retina cells brightened
// 25     vision_on_centre           ... of the centre third's cells brightened
// 26     vision_on_right            ... of the right third's cells brightened
// 27     vision_off_left            >= 4 % of the left third's cells darkened
// 28     vision_off_centre          ... of the centre third's cells darkened
// 29     vision_off_right           ... of the right third's cells darkened
//
// The retina is a grid of cells over CameraTop (16x12 by default). Each cell
// compares its log luminance with its own adapting baseline, like an ON/OFF
// ganglion cell: a small object moving in view brightens cells at one edge
// and darkens them at the other, while slow day-night drift adapts away.
// 30     gait_efference             a locomotor primitive is executing
// 31     posture_alarm              torso > 45 deg from upright, or self-righting
//
// The Webots Nao.proto has no head or hand touch sensors and its gyro has no z
// axis, so yaw rate comes from the torso heading supplied by the controller.
inline constexpr std::size_t kNaoSenseChannels = 32;
inline constexpr double kPi = 3.14159265358979323846;

inline const std::array<const char *, kNaoSenseChannels> &nao_sense_channel_names() {
  static const std::array<const char *, kNaoSenseChannels> names{{
      "nao_s_00_sonar_left_near",   "nao_s_01_sonar_left_mid",
      "nao_s_02_sonar_right_near",  "nao_s_03_sonar_right_mid",
      "nao_s_04_bumper_lfoot_left", "nao_s_05_bumper_lfoot_right",
      "nao_s_06_bumper_rfoot_left", "nao_s_07_bumper_rfoot_right",
      "nao_s_08_load_lfoot",        "nao_s_09_load_rfoot",
      "nao_s_10_load_shift_left",   "nao_s_11_load_shift_right",
      "nao_s_12_tilt_forward",      "nao_s_13_tilt_backward",
      "nao_s_14_tilt_left",         "nao_s_15_tilt_right",
      "nao_s_16_yaw_rate_left",     "nao_s_17_yaw_rate_right",
      "nao_s_18_pitch_rate_forward", "nao_s_19_pitch_rate_backward",
      "nao_s_20_head_yaw_left",     "nao_s_21_head_yaw_right",
      "nao_s_22_head_pitch_down",   "nao_s_23_head_pitch_up",
      "nao_s_24_vision_on_left",    "nao_s_25_vision_on_centre",
      "nao_s_26_vision_on_right",   "nao_s_27_vision_off_left",
      "nao_s_28_vision_off_centre", "nao_s_29_vision_off_right",
      "nao_s_30_gait_efference",    "nao_s_31_posture_alarm",
  }};
  return names;
}

// Physical readings gathered by the Webots glue once per control step.
struct NaoRawSenses {
  // Sonar/Left and Sonar/Right in metres; 2.55 is the no-echo value.
  double sonar_left_m = 2.55;
  double sonar_right_m = 2.55;
  // LFoot/Bumper/Left, LFoot/Bumper/Right, RFoot/Bumper/Left, RFoot/Bumper/Right.
  std::array<bool, 4> bumpers{};
  // Vertical sole force from the LFsr/RFsr force-3D touch sensors, newtons.
  double sole_force_left_n = 0.0;
  double sole_force_right_n = 0.0;
  // World "up" in the torso frame (x forward, y left, z up), unit length,
  // from the accelerometer's gravity reaction.
  std::array<double, 3> up_body{0.0, 0.0, 1.0};
  // Gyro x/y in the torso frame, rad/s: positive pitch_rate pitches forward.
  double roll_rate = 0.0;
  double pitch_rate = 0.0;
  // Torso heading in the ground plane (rad, CCW positive); used for yaw rate.
  bool heading_valid = false;
  double heading_rad = 0.0;
  // HeadYawS (left positive) and HeadPitchS (down positive), radians.
  double head_yaw = 0.0;
  double head_pitch = 0.0;
  // Mean luminance [0, 1] of each retina cell (row-major), when a new
  // CameraTop image arrived this step.
  bool retina_fresh = false;
  int retina_cols = 0;
  int retina_rows = 0;
  std::vector<float> retina_cells;
  bool gait_active = false;
  bool posture_alarm = false;
};

struct NaoSenseConfig {
  double body_weight_n = 50.5;  // Measured: each LFsr/RFsr reads ~25.2 N standing.
  double sonar_near_m = 0.50;
  double sonar_mid_far_m = 1.50;
  double tilt_rad = 0.12;
  double yaw_rate_rad_s = 0.20;
  double pitch_rate_rad_s = 0.50;
  double head_yaw_rad = 0.25;
  double head_pitch_rad = 0.12;
  double vision_cell_log_change = 0.12;  // ~13 % luminance change fires a cell.
  double vision_strip_fraction = 0.04;   // Fraction of a third's cells for 0.5.
  double vision_adapt_tau_ms = 400.0;    // Retinal adaptation to slow light changes.
  double vision_dark_frame = 0.01;       // Ignore black start-up frames.
  double touch_hold_ms = 250.0;
  double rate_hold_ms = 200.0;
  double vision_hold_ms = 200.0;
  double yaw_filter_tau_ms = 100.0;
};

// Value reaches 0.5 exactly at `at_half` and saturates at twice that.
inline float nao_ramp(double x, double at_half) {
  if (!std::isfinite(x) || at_half <= 0.0)
    return 0.0f;
  return static_cast<float>(std::clamp(x / (2.0 * at_half), 0.0, 1.0));
}

// Tilt components (radians) of the torso from the up vector in its frame.
struct NaoTilt {
  double forward = 0.0;
  double left = 0.0;
  double total = 0.0;
};

inline NaoTilt nao_tilt_from_up(const std::array<double, 3> &up) {
  NaoTilt tilt;
  const double norm = std::sqrt(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
  if (!std::isfinite(norm) || norm < 1e-6)
    return tilt;
  const double ux = up[0] / norm;
  const double uy = up[1] / norm;
  const double uz = up[2] / norm;
  // Leaning forward rotates world-up towards the torso's -x axis; leaning to
  // the left side rotates it towards -y (verified against Webots in QA).
  tilt.forward = std::atan2(-ux, uz);
  tilt.left = std::atan2(-uy, uz);
  tilt.total = std::acos(std::clamp(uz, -1.0, 1.0));
  return tilt;
}

class NaoSenses {
 public:
  explicit NaoSenses(NaoSenseConfig config = {}) : config_(config) {
    values_.fill(0.0f);
  }

  // Encode one control step. dt_ms is the simulation step; it drives the peak
  // holds and the retinal adaptation independently of the HTTP frame rate.
  const std::array<float, kNaoSenseChannels> &update(const NaoRawSenses &raw, double dt_ms) {
    const double dt = std::max(0.0, dt_ms);
    since_retina_ms_ += dt;
    std::array<float, kNaoSenseChannels> fresh{};

    fresh[0] = near_band(raw.sonar_left_m);
    fresh[1] = mid_band(raw.sonar_left_m);
    fresh[2] = near_band(raw.sonar_right_m);
    fresh[3] = mid_band(raw.sonar_right_m);
    for (std::size_t i = 0; i < 4; ++i)
      fresh[4 + i] = raw.bumpers[i] ? 1.0f : 0.0f;

    const double weight = std::max(1.0, config_.body_weight_n);
    const double left_load = std::max(0.0, finite_or(raw.sole_force_left_n, 0.0));
    const double right_load = std::max(0.0, finite_or(raw.sole_force_right_n, 0.0));
    fresh[8] = nao_ramp(left_load / weight, 0.25);
    fresh[9] = nao_ramp(right_load / weight, 0.25);
    const double total_load = left_load + right_load;
    // Load share is meaningless while the soles are (nearly) unloaded.
    if (total_load >= 0.3 * weight) {
      const double left_share = left_load / total_load;
      fresh[10] = nao_ramp(left_share - 0.5, 0.15);
      fresh[11] = nao_ramp(0.5 - left_share, 0.15);
    }

    const NaoTilt tilt = nao_tilt_from_up(raw.up_body);
    fresh[12] = nao_ramp(tilt.forward, config_.tilt_rad);
    fresh[13] = nao_ramp(-tilt.forward, config_.tilt_rad);
    fresh[14] = nao_ramp(tilt.left, config_.tilt_rad);
    fresh[15] = nao_ramp(-tilt.left, config_.tilt_rad);

    update_yaw_rate(raw, dt);
    fresh[16] = nao_ramp(yaw_rate_, config_.yaw_rate_rad_s);
    fresh[17] = nao_ramp(-yaw_rate_, config_.yaw_rate_rad_s);
    const double pitch_rate = finite_or(raw.pitch_rate, 0.0);
    fresh[18] = nao_ramp(pitch_rate, config_.pitch_rate_rad_s);
    fresh[19] = nao_ramp(-pitch_rate, config_.pitch_rate_rad_s);

    fresh[20] = nao_ramp(finite_or(raw.head_yaw, 0.0), config_.head_yaw_rad);
    fresh[21] = nao_ramp(-finite_or(raw.head_yaw, 0.0), config_.head_yaw_rad);
    fresh[22] = nao_ramp(finite_or(raw.head_pitch, 0.0), config_.head_pitch_rad);
    fresh[23] = nao_ramp(-finite_or(raw.head_pitch, 0.0), config_.head_pitch_rad);

    update_retina(raw, fresh);

    fresh[30] = raw.gait_active ? 1.0f : 0.0f;
    fresh[31] = raw.posture_alarm ? 1.0f : 0.0f;

    for (std::size_t i = 0; i < kNaoSenseChannels; ++i) {
      const double hold_ms = hold_for(i);
      if (hold_ms > 0.0) {
        // Leaky peak hold: a brief event survives until the next sampled frame.
        const float decayed = static_cast<float>(values_[i] * std::exp(-dt / hold_ms));
        values_[i] = std::max(fresh[i], decayed);
      } else {
        values_[i] = fresh[i];
      }
    }
    return values_;
  }

  const std::array<float, kNaoSenseChannels> &values() const { return values_; }
  double yaw_rate() const { return yaw_rate_; }

 private:
  static double finite_or(double value, double fallback) {
    return std::isfinite(value) ? value : fallback;
  }

  float near_band(double distance_m) const {
    if (!std::isfinite(distance_m))
      return 0.0f;
    // 0.25 m (sonar minimum) -> 1.0, sonar_near_m -> 0.5, +0.25 m -> 0.
    return static_cast<float>(
        std::clamp((config_.sonar_near_m + 0.25 - distance_m) / 0.5, 0.0, 1.0));
  }

  float mid_band(double distance_m) const {
    if (!std::isfinite(distance_m))
      return 0.0f;
    const double centre = 0.5 * (config_.sonar_near_m + config_.sonar_mid_far_m);
    const double half_width = 0.5 * (config_.sonar_mid_far_m - config_.sonar_near_m);
    if (half_width <= 0.0)
      return 0.0f;
    // Triangle peaking mid-band; it crosses 0.5 exactly at both band edges.
    return static_cast<float>(
        std::clamp(1.0 - 0.5 * std::fabs(distance_m - centre) / half_width, 0.0, 1.0));
  }

  double hold_for(std::size_t channel) const {
    if (channel >= 4 && channel <= 7)
      return config_.touch_hold_ms;
    if (channel >= 16 && channel <= 19)
      return config_.rate_hold_ms;
    if (channel >= 24 && channel <= 29)
      return config_.vision_hold_ms;
    return 0.0;
  }

  void update_yaw_rate(const NaoRawSenses &raw, double dt_ms) {
    if (!raw.heading_valid || !std::isfinite(raw.heading_rad) || dt_ms <= 0.0) {
      heading_initialized_ = false;
      yaw_rate_ = 0.0;
      return;
    }
    if (heading_initialized_) {
      double delta = raw.heading_rad - last_heading_;
      // Unwrap across +/-pi so a turn through south is not a 2*pi jump.
      while (delta > kPi)
        delta -= 2.0 * kPi;
      while (delta < -kPi)
        delta += 2.0 * kPi;
      const double instantaneous = delta / (dt_ms * 0.001);
      const double alpha = 1.0 - std::exp(-dt_ms / std::max(1.0, config_.yaw_filter_tau_ms));
      yaw_rate_ += alpha * (instantaneous - yaw_rate_);
    }
    last_heading_ = raw.heading_rad;
    heading_initialized_ = true;
  }

  void update_retina(const NaoRawSenses &raw, std::array<float, kNaoSenseChannels> &fresh) {
    if (!raw.retina_fresh || raw.retina_cols < 3 || raw.retina_rows < 1 ||
        raw.retina_cells.size() !=
            static_cast<std::size_t>(raw.retina_cols) * static_cast<std::size_t>(raw.retina_rows))
      return;
    double mean = 0.0;
    for (float cell : raw.retina_cells)
      mean += std::isfinite(cell) ? cell : 0.0;
    mean /= static_cast<double>(raw.retina_cells.size());
    // The camera's first images can be black before rendering starts; a
    // baseline taken from them would make the whole view "brighten".
    if (mean < config_.vision_dark_frame)
      return;
    if (!retina_initialized_ || baseline_.size() != raw.retina_cells.size()) {
      baseline_.assign(raw.retina_cells.size(), 0.0);
      for (std::size_t i = 0; i < raw.retina_cells.size(); ++i)
        baseline_[i] = log_luminance(raw.retina_cells[i]);
      retina_initialized_ = true;
      since_retina_ms_ = 0.0;
      return;
    }
    // Adapt over the time since the previous camera image, which is slower
    // than the control step.
    const double alpha =
        1.0 - std::exp(-since_retina_ms_ / std::max(1.0, config_.vision_adapt_tau_ms));
    std::array<int, 3> on{};
    std::array<int, 3> off{};
    std::array<int, 3> cells{};
    for (int row = 0; row < raw.retina_rows; ++row) {
      for (int col = 0; col < raw.retina_cols; ++col) {
        const std::size_t i = static_cast<std::size_t>(row * raw.retina_cols + col);
        const std::size_t strip =
            static_cast<std::size_t>(std::min(2, (3 * col) / raw.retina_cols));
        const double delta = log_luminance(raw.retina_cells[i]) - baseline_[i];
        ++cells[strip];
        if (delta >= config_.vision_cell_log_change)
          ++on[strip];
        else if (delta <= -config_.vision_cell_log_change)
          ++off[strip];
        baseline_[i] += alpha * delta;
      }
    }
    for (std::size_t strip = 0; strip < 3; ++strip) {
      if (cells[strip] == 0)
        continue;
      fresh[24 + strip] = nao_ramp(static_cast<double>(on[strip]) / cells[strip],
                                   config_.vision_strip_fraction);
      fresh[27 + strip] = nao_ramp(static_cast<double>(off[strip]) / cells[strip],
                                   config_.vision_strip_fraction);
    }
    since_retina_ms_ = 0.0;
  }

  static double log_luminance(float value) {
    const double luminance = std::isfinite(value) ? std::clamp<double>(value, 0.0, 1.0) : 0.0;
    return std::log(luminance + 0.02);
  }

  NaoSenseConfig config_;
  std::array<float, kNaoSenseChannels> values_{};
  bool heading_initialized_ = false;
  double last_heading_ = 0.0;
  double yaw_rate_ = 0.0;
  bool retina_initialized_ = false;
  std::vector<double> baseline_;
  double since_retina_ms_ = 0.0;
};

}  // namespace nm_webots
