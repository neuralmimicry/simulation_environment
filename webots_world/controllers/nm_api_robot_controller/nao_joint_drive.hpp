// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// Motor contract nao_proto_joints_v1: one output neuron per NAO joint, named
// after the Webots motor it drives (HeadYaw, LKneePitch, RPhalanx3, ...).
//
// The API reports output spikes, not analogue values. Each joint's output
// neuron acts like the motor pool of one agonist muscle: a spike adds one unit
// to a leaky activation trace, and the joint moves from its resting posture in
// that muscle's direction in proportion to the trace, up to a bounded
// excursion. Without spikes the trace decays and the joint returns to rest, so
// a silent network leaves the NAO standing (mapping outputs straight onto
// joint ranges would fold the biped, see nao_effectors.hpp).
//
// Rest is the standing pose of nao_effectors.hpp (an open hand for the
// fingers). The muscle direction of a joint is towards the larger free range
// from rest (mirrored for right-side joints on symmetric ranges), which gives
// shoulder flexion, elbow extension, hip flexion, knee extension, finger
// closure and so on. Excursions are conservative for the legs so a naive
// network does not topple the robot at every step; the safety layer
// (nao_safety.hpp) still rights a fall.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace nm_webots {

enum class NaoJointGroup { head, arm, wrist, hand, leg, other };

inline NaoJointGroup nao_joint_group(const std::string &joint) {
  const auto has = [&](const char *part) { return joint.find(part) != std::string::npos; };
  if (has("Phalanx"))
    return NaoJointGroup::hand;
  if (has("Wrist"))
    return NaoJointGroup::wrist;
  if (has("Head"))
    return NaoJointGroup::head;
  if (has("Shoulder") || has("Elbow"))
    return NaoJointGroup::arm;
  if (has("Hip") || has("Knee") || has("Ankle"))
    return NaoJointGroup::leg;
  return NaoJointGroup::other;
}

struct NaoJointDriveConfig {
  double trace_tau_ms = 600.0;  // About 2.5 frames at a 250 ms sampling interval.
  double trace_cap = 3.0;       // Three recent spikes reach the full excursion.
  double limit_margin = 0.02;   // Stay clear of the motor limits (rad).
  double head_max = 0.6;
  double arm_max = 0.6;
  double wrist_max = 0.8;
  double leg_max = 0.10;
  double other_max = 0.2;
  double hand_fraction = 1.0;  // Fingers may close fully.
};

// What the body offers for one output label.
struct NaoJointSpec {
  std::string label;
  bool present = false;
  double rest = 0.0;
  double min_position = 0.0;
  double max_position = 0.0;
};

struct NaoJointChannel {
  std::string label;
  bool present = false;
  NaoJointGroup group = NaoJointGroup::other;
  double rest = 0.0;
  double direction = 1.0;
  double max_excursion = 0.0;
};

inline NaoJointChannel nao_joint_channel(const NaoJointSpec &spec,
                                         const NaoJointDriveConfig &config = {}) {
  NaoJointChannel channel;
  channel.label = spec.label;
  channel.group = nao_joint_group(spec.label);
  channel.present = spec.present && std::isfinite(spec.min_position) &&
                    std::isfinite(spec.max_position) && spec.max_position > spec.min_position;
  if (!channel.present)
    return channel;
  const double low = spec.min_position + config.limit_margin;
  const double high = spec.max_position - config.limit_margin;
  channel.rest = std::clamp(std::isfinite(spec.rest) ? spec.rest : 0.0, std::min(low, high),
                            std::max(low, high));
  const double room_up = std::max(0.0, high - channel.rest);
  const double room_down = std::max(0.0, channel.rest - low);
  if (room_up > room_down + 1e-6)
    channel.direction = 1.0;
  else if (room_down > room_up + 1e-6)
    channel.direction = -1.0;
  else
    channel.direction = !spec.label.empty() && spec.label[0] == 'R' ? -1.0 : 1.0;
  const double room = channel.direction > 0.0 ? room_up : room_down;
  double cap = config.other_max;
  switch (channel.group) {
    case NaoJointGroup::head: cap = config.head_max; break;
    case NaoJointGroup::arm: cap = config.arm_max; break;
    case NaoJointGroup::wrist: cap = config.wrist_max; break;
    case NaoJointGroup::leg: cap = config.leg_max; break;
    case NaoJointGroup::hand: cap = config.hand_fraction * room; break;
    case NaoJointGroup::other: break;
  }
  channel.max_excursion = std::clamp(cap, 0.0, room);
  return channel;
}

class NaoJointDrive {
 public:
  explicit NaoJointDrive(NaoJointDriveConfig config = {}) : config_(config) {}

  void configure(const std::vector<NaoJointSpec> &specs) {
    channels_.clear();
    for (const auto &spec : specs)
      channels_.push_back(nao_joint_channel(spec, config_));
    value_.assign(channels_.size(), 0.0);
    stamp_.assign(channels_.size(), 0.0);
  }

  std::size_t size() const { return channels_.size(); }
  const NaoJointChannel &channel(std::size_t i) const { return channels_.at(i); }

  // One output spike for output neuron `index` at simulation time now_ms.
  void observe(std::size_t index, double now_ms) {
    if (paused_ || index >= channels_.size() || !channels_[index].present)
      return;
    value_[index] = std::min(config_.trace_cap, trace(index, now_ms) + 1.0);
    stamp_[index] = now_ms;
  }

  double trace(std::size_t index, double now_ms) const {
    if (index >= value_.size() || value_[index] <= 0.0)
      return 0.0;
    const double elapsed = std::max(0.0, now_ms - stamp_[index]);
    return value_[index] * std::exp(-elapsed / std::max(1.0, config_.trace_tau_ms));
  }

  // Target position for output `index`: rest plus the muscle's excursion.
  double target(std::size_t index, double now_ms) const {
    if (index >= channels_.size())
      return 0.0;
    const auto &channel = channels_[index];
    const double activation =
        std::clamp(trace(index, now_ms) / std::max(1e-9, config_.trace_cap), 0.0, 1.0);
    return channel.rest + channel.direction * channel.max_excursion * activation;
  }

  // While AARNN holds this network for an LLM mirror the body settles at rest.
  void set_paused(bool paused) {
    if (paused && !paused_)
      clear();
    paused_ = paused;
  }
  bool paused() const { return paused_; }

  void clear() {
    std::fill(value_.begin(), value_.end(), 0.0);
    std::fill(stamp_.begin(), stamp_.end(), 0.0);
  }

  std::size_t active_channels(double now_ms, double min_trace = 0.25) const {
    std::size_t active = 0;
    for (std::size_t i = 0; i < channels_.size(); ++i)
      if (trace(i, now_ms) >= min_trace)
        ++active;
    return active;
  }

 private:
  NaoJointDriveConfig config_;
  std::vector<NaoJointChannel> channels_;
  std::vector<double> value_;
  std::vector<double> stamp_;
  bool paused_ = false;
};

}  // namespace nm_webots
