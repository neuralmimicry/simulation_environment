// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace nm_webots {

// Motor contract nao_descending_v1: 16 descending command channels.
//
// The shared SNN does not drive NAO joints directly. Like a brainstem, its
// output channels issue descending commands; pattern generators (the Webots
// NAO motion primitives) and postural reflexes execute them. Mapping raw
// channels to joint angles would put every joint at mid-range when output is
// silent, which crouches or collapses a biped.
//
// Index  Name                    Effect
//  0     gaze_left               head yaw towards the left  (agonist of 1)
//  1     gaze_right              head yaw towards the right (agonist of 0)
//  2     gaze_up                 head pitch up               (agonist of 3)
//  3     gaze_down               head pitch down             (agonist of 2)
//  4     walk_forward            vote for the Forwards walking primitive
//  5     walk_backward           vote for the Backwards primitive
//  6     turn_left               vote for TurnLeft40
//  7     turn_right              vote for TurnRight40
//  8     sidestep_left           vote for SideStepLeft
//  9     sidestep_right          vote for SideStepRight
// 10     left_arm_raise          raise the left arm from the standing pose
// 11     left_arm_lower          lower/extend the left arm behind the body
// 12     right_arm_raise         raise the right arm
// 13     right_arm_lower         lower/extend the right arm
// 14     hold_still              inhibits the start of any new primitive
// 15     hand_wave               vote for the HandWave gesture
//
// Every spike adds one unit to a leaky trace for its channel. Gaze and arm
// pairs set a bounded offset from the standing pose in proportion to the
// agonist-minus-antagonist trace; without spikes the traces decay and the
// robot returns to standing. Primitive channels vote over a short window: the
// leading vote starts its primitive once nothing else is running, the primitive
// always runs to completion, and the incumbent receives a small continuation
// bonus (hysteresis) so a sustained command chains steps without dithering.
inline constexpr std::size_t kNaoCommandChannels = 16;

namespace nao_cmd {
enum : std::size_t {
  gaze_left = 0,
  gaze_right,
  gaze_up,
  gaze_down,
  walk_forward,
  walk_backward,
  turn_left,
  turn_right,
  sidestep_left,
  sidestep_right,
  left_arm_raise,
  left_arm_lower,
  right_arm_raise,
  right_arm_lower,
  hold_still,
  hand_wave,
};
}  // namespace nao_cmd

inline const std::array<const char *, kNaoCommandChannels> &nao_command_channel_names() {
  static const std::array<const char *, kNaoCommandChannels> names{{
      "nao_o_00_gaze_left",       "nao_o_01_gaze_right",
      "nao_o_02_gaze_up",         "nao_o_03_gaze_down",
      "nao_o_04_walk_forward",    "nao_o_05_walk_backward",
      "nao_o_06_turn_left",       "nao_o_07_turn_right",
      "nao_o_08_sidestep_left",   "nao_o_09_sidestep_right",
      "nao_o_10_left_arm_raise",  "nao_o_11_left_arm_lower",
      "nao_o_12_right_arm_raise", "nao_o_13_right_arm_lower",
      "nao_o_14_hold_still",      "nao_o_15_hand_wave",
  }};
  return names;
}

// Brain-selectable primitives first; the self-righting primitive is reserved
// for the safety layer and never chosen by votes.
enum class NaoPrimitive : int {
  none = -1,
  walk_forward = 0,
  walk_backward,
  turn_left,
  turn_right,
  sidestep_left,
  sidestep_right,
  hand_wave,
  stand_up_from_front,
};
inline constexpr std::size_t kNaoPrimitiveCount = 8;
inline constexpr std::size_t kNaoVotedPrimitiveCount = 7;

inline std::size_t nao_primitive_index(NaoPrimitive primitive) {
  return static_cast<std::size_t>(static_cast<int>(primitive));
}

inline const char *nao_primitive_name(NaoPrimitive primitive) {
  switch (primitive) {
    case NaoPrimitive::walk_forward: return "walk_forward";
    case NaoPrimitive::walk_backward: return "walk_backward";
    case NaoPrimitive::turn_left: return "turn_left";
    case NaoPrimitive::turn_right: return "turn_right";
    case NaoPrimitive::sidestep_left: return "sidestep_left";
    case NaoPrimitive::sidestep_right: return "sidestep_right";
    case NaoPrimitive::hand_wave: return "hand_wave";
    case NaoPrimitive::stand_up_from_front: return "stand_up_from_front";
    default: return "stand";
  }
}

// Motion files shipped with Webots (R2025a and R2027a alike) in
// $WEBOTS_HOME/projects/robots/softbank/nao/motions. The short Forwards and
// 40-degree turns keep decision points a few seconds apart.
inline const char *nao_primitive_motion_file(NaoPrimitive primitive) {
  switch (primitive) {
    case NaoPrimitive::walk_forward: return "Forwards.motion";
    case NaoPrimitive::walk_backward: return "Backwards.motion";
    case NaoPrimitive::turn_left: return "TurnLeft40.motion";
    case NaoPrimitive::turn_right: return "TurnRight40.motion";
    case NaoPrimitive::sidestep_left: return "SideStepLeft.motion";
    case NaoPrimitive::sidestep_right: return "SideStepRight.motion";
    case NaoPrimitive::hand_wave: return "HandWave.motion";
    case NaoPrimitive::stand_up_from_front: return "StandUpFromFront.motion";
    default: return "";
  }
}

inline std::size_t nao_primitive_command_channel(NaoPrimitive primitive) {
  switch (primitive) {
    case NaoPrimitive::walk_forward: return nao_cmd::walk_forward;
    case NaoPrimitive::walk_backward: return nao_cmd::walk_backward;
    case NaoPrimitive::turn_left: return nao_cmd::turn_left;
    case NaoPrimitive::turn_right: return nao_cmd::turn_right;
    case NaoPrimitive::sidestep_left: return nao_cmd::sidestep_left;
    case NaoPrimitive::sidestep_right: return nao_cmd::sidestep_right;
    case NaoPrimitive::hand_wave: return nao_cmd::hand_wave;
    default: return kNaoCommandChannels;
  }
}

inline NaoPrimitive nao_primitive_antagonist(NaoPrimitive primitive) {
  switch (primitive) {
    case NaoPrimitive::walk_forward: return NaoPrimitive::walk_backward;
    case NaoPrimitive::walk_backward: return NaoPrimitive::walk_forward;
    case NaoPrimitive::turn_left: return NaoPrimitive::turn_right;
    case NaoPrimitive::turn_right: return NaoPrimitive::turn_left;
    case NaoPrimitive::sidestep_left: return NaoPrimitive::sidestep_right;
    case NaoPrimitive::sidestep_right: return NaoPrimitive::sidestep_left;
    default: return NaoPrimitive::none;
  }
}

inline bool nao_primitive_is_locomotion(NaoPrimitive primitive) {
  return primitive != NaoPrimitive::none && primitive != NaoPrimitive::hand_wave &&
         primitive != NaoPrimitive::stand_up_from_front;
}

struct NaoJointTarget {
  const char *joint;
  double position;
  double min_position;
  double max_position;
};

// Standing posture shared by the first and last frames of the Webots NAO
// walking motions (bent knees, arms relaxed at the sides). Holding it makes
// every primitive start from, and end near, the pose it was recorded from.
// Limits are the Nao.proto motor ranges discovered in Webots R2025a; the model
// is unchanged in R2027a.
inline constexpr std::size_t kNaoStandJoints = 24;
inline const std::array<NaoJointTarget, kNaoStandJoints> &nao_stand_pose() {
  static const std::array<NaoJointTarget, kNaoStandJoints> pose{{
      {"HeadYaw", 0.0, -2.08567, 2.08567},
      {"HeadPitch", 0.0, -0.671952, 0.514872},
      {"LShoulderPitch", 1.745, -2.08567, 2.08567},
      {"LShoulderRoll", 0.349, -0.314159, 1.32645},
      {"LElbowYaw", -1.396, -2.08567, 2.08567},
      {"LElbowRoll", -1.396, -1.54462, 0.0},
      {"LWristYaw", 0.0, -1.82387, 1.82387},
      {"RShoulderPitch", 1.745, -2.08567, 2.08567},
      {"RShoulderRoll", -0.349, -1.32645, 0.314159},
      {"RElbowYaw", 1.396, -2.08567, 2.08567},
      {"RElbowRoll", 1.396, 0.0, 1.54462},
      {"RWristYaw", 0.0, -1.82387, 1.82387},
      {"LHipYawPitch", 0.0, -1.14529, 0.740718},
      {"LHipRoll", 0.0, -0.379435, 0.79046},
      {"LHipPitch", -0.525, -1.77378, 0.48398},
      {"LKneePitch", 1.05, -0.0923279, 2.11255},
      {"LAnklePitch", -0.525, -1.18944, 0.922581},
      {"LAnkleRoll", 0.0, -0.39788, 0.769001},
      {"RHipYawPitch", 0.0, -1.14529, 0.740718},
      {"RHipRoll", 0.0, -0.738274, 0.449597},
      {"RHipPitch", -0.525, -1.77378, 0.48398},
      {"RKneePitch", 1.05, -0.0923279, 2.11255},
      {"RAnklePitch", -0.525, -1.1863, 0.932006},
      {"RAnkleRoll", 0.0, -0.768992, 0.397935},
  }};
  return pose;
}

namespace nao_joint {
enum : std::size_t {
  head_yaw = 0,
  head_pitch = 1,
  l_shoulder_pitch = 2,
  r_shoulder_pitch = 7,
};
}  // namespace nao_joint

// Joint names controlled by a Webots .motion file: its header line is
// "#WEBOTS_MOTION,V1.0,<joint>,<joint>,...".
inline std::vector<std::string> parse_motion_joint_names(const std::string &header_line) {
  std::vector<std::string> names;
  std::stringstream stream(header_line);
  std::string token;
  std::size_t index = 0;
  while (std::getline(stream, token, ',')) {
    while (!token.empty() && (token.back() == '\r' || token.back() == '\n' || token.back() == ' '))
      token.pop_back();
    if (index == 0 && token != "#WEBOTS_MOTION")
      return {};
    if (index >= 2 && !token.empty())
      names.push_back(token);
    ++index;
  }
  return names;
}

// First pose of a Webots .motion file: "<time>,<pose name>,<value>,..." with
// "*" for joints the pose leaves unchanged. Returns one entry per header joint
// (NaN for "*" or unparsable values).
inline std::vector<double> parse_motion_pose(const std::string &pose_line, std::size_t joints) {
  std::vector<double> values(joints, std::numeric_limits<double>::quiet_NaN());
  std::stringstream stream(pose_line);
  std::string token;
  std::size_t index = 0;
  while (std::getline(stream, token, ',')) {
    if (index >= 2 && index - 2 < joints && token != "*") {
      char *end = nullptr;
      const double value = std::strtod(token.c_str(), &end);
      if (end != token.c_str() && std::isfinite(value))
        values[index - 2] = value;
    }
    ++index;
  }
  return values;
}

// Move at most max_delta towards the target in one control step.
inline double slew_toward(double current, double target, double max_delta) {
  if (!std::isfinite(current))
    return target;
  if (!std::isfinite(target))
    return current;
  const double limit = std::max(0.0, max_delta);
  return current + std::clamp(target - current, -limit, limit);
}

// Move a joint group along a straight line in joint space, at most max_delta
// for the joint with the furthest to go. Slewing leg joints independently
// would let the hip and ankle arrive before the knee (which travels twice as
// far), pitching the torso while it crouches; moving them in proportion
// keeps hip + knee + ankle balanced and the torso upright.
template <std::size_t N>
inline void slew_group_toward(std::array<double, N> &current, const std::array<double, N> &target,
                              const std::array<bool, N> &member, double max_delta) {
  double furthest = 0.0;
  for (std::size_t i = 0; i < N; ++i)
    if (member[i] && std::isfinite(current[i]) && std::isfinite(target[i]))
      furthest = std::max(furthest, std::fabs(target[i] - current[i]));
  const double scale = furthest > max_delta && furthest > 0.0 ? max_delta / furthest : 1.0;
  for (std::size_t i = 0; i < N; ++i) {
    if (!member[i])
      continue;
    if (!std::isfinite(current[i]))
      current[i] = target[i];
    else if (std::isfinite(target[i]))
      current[i] += (target[i] - current[i]) * scale;
  }
}

inline bool nao_is_leg_joint(std::size_t stand_index) { return stand_index >= 12; }

struct NaoEffectorConfig {
  double vote_tau_ms = 2500.0;
  double vote_threshold = 0.75;   // One fresh spike suffices; stale ones fade out.
  double antagonist_margin = 0.8;  // Near-equal opposing votes cancel.
  double continuation_bonus = 1.25;
  double refractory_ms = 300.0;  // Settle in the standing pose between primitives.
  double posture_tau_ms = 2000.0;
  // Saturating traces: a long burst of one command must not keep the body
  // acting for many seconds after the network falls silent.
  double vote_trace_cap = 3.0;
  double posture_trace_cap = 3.0;
  double gaze_yaw_per_unit = 0.35;
  double gaze_yaw_max = 0.9;
  double gaze_up_per_unit = 0.15;
  double gaze_up_max = 0.35;
  double gaze_down_per_unit = 0.15;
  double gaze_down_max = 0.30;
  double arm_raise_per_unit = 0.6;
  double arm_raise_max = 1.2;
  double arm_lower_per_unit = 0.15;
  double arm_lower_max = 0.3;
};

struct NaoPostureTargets {
  double head_yaw = 0.0;
  double head_pitch = 0.0;
  double l_shoulder_pitch = 1.745;
  double r_shoulder_pitch = 1.745;
};

class NaoEffectors {
 public:
  explicit NaoEffectors(NaoEffectorConfig config = {}) : config_(config) {
    value_.fill(0.0);
    stamp_.fill(0.0);
  }

  static const std::array<const char *, kNaoCommandChannels> &channel_names() {
    return nao_command_channel_names();
  }

  // One output spike on a command channel at simulation time now_ms.
  void observe(std::size_t channel, double now_ms) {
    if (channel >= kNaoCommandChannels || paused_)
      return;
    value_[channel] = std::min(channel_cap(channel), trace(channel, now_ms) + 1.0);
    stamp_[channel] = now_ms;
  }

  // While AARNN is busy with a Gail-mirrored stimulus the robot explores no
  // further: stale votes and gaze/arm offsets are dropped so the body settles
  // into the standing pose and does not act on them when exploration resumes.
  void set_paused(bool paused) {
    if (paused && !paused_)
      clear();
    paused_ = paused;
  }
  bool paused() const { return paused_; }

  void clear() {
    value_.fill(0.0);
    stamp_.fill(0.0);
  }

  double trace(std::size_t channel, double now_ms) const {
    if (channel >= kNaoCommandChannels || value_[channel] <= 0.0)
      return 0.0;
    const double tau = channel_tau(channel);
    const double elapsed = std::max(0.0, now_ms - stamp_[channel]);
    return value_[channel] * std::exp(-elapsed / tau);
  }

  // Choose the primitive to start now, or none. `available` marks primitives
  // whose motion file loaded; `body_ready` is false while fallen/recovering.
  NaoPrimitive select(double now_ms, const std::array<bool, kNaoPrimitiveCount> &available,
                      bool body_ready = true) const {
    if (paused_ || !body_ready || running_ != NaoPrimitive::none || now_ms < refractory_until_ms_)
      return NaoPrimitive::none;
    NaoPrimitive best = NaoPrimitive::none;
    double best_score = 0.0;
    for (std::size_t i = 0; i < kNaoVotedPrimitiveCount; ++i) {
      const auto primitive = static_cast<NaoPrimitive>(static_cast<int>(i));
      if (!available[i])
        continue;
      double score = trace(nao_primitive_command_channel(primitive), now_ms);
      if (primitive == last_)
        score *= config_.continuation_bonus;
      if (score > best_score) {
        best_score = score;
        best = primitive;
      }
    }
    if (best == NaoPrimitive::none)
      return best;
    const double best_vote = trace(nao_primitive_command_channel(best), now_ms);
    if (best_vote < config_.vote_threshold)
      return NaoPrimitive::none;
    const NaoPrimitive antagonist = nao_primitive_antagonist(best);
    if (antagonist != NaoPrimitive::none &&
        trace(nao_primitive_command_channel(antagonist), now_ms) >=
            config_.antagonist_margin * best_vote)
      return NaoPrimitive::none;
    if (trace(nao_cmd::hold_still, now_ms) >= best_vote)
      return NaoPrimitive::none;
    return best;
  }

  void on_primitive_started(NaoPrimitive primitive, double now_ms) {
    running_ = primitive;
    last_ = primitive;
    const std::size_t channel = nao_primitive_command_channel(primitive);
    if (channel < kNaoCommandChannels) {
      // The votes that chose this primitive are spent; continuing needs fresh
      // evidence that arrives while the primitive executes.
      value_[channel] = 0.0;
      stamp_[channel] = now_ms;
    }
  }

  void on_primitive_finished(double now_ms) {
    running_ = NaoPrimitive::none;
    refractory_until_ms_ = now_ms + config_.refractory_ms;
  }

  NaoPrimitive running() const { return running_; }

  // Standing pose plus bounded, decaying gaze and arm offsets.
  NaoPostureTargets posture(double now_ms) const {
    const auto &stand = nao_stand_pose();
    NaoPostureTargets targets;
    targets.head_yaw =
        stand[nao_joint::head_yaw].position +
        std::clamp(config_.gaze_yaw_per_unit *
                       (trace(nao_cmd::gaze_left, now_ms) - trace(nao_cmd::gaze_right, now_ms)),
                   -config_.gaze_yaw_max, config_.gaze_yaw_max);
    // NAO head pitch is positive downwards.
    const double up = std::min(config_.gaze_up_max,
                               config_.gaze_up_per_unit * trace(nao_cmd::gaze_up, now_ms));
    const double down = std::min(config_.gaze_down_max,
                                 config_.gaze_down_per_unit * trace(nao_cmd::gaze_down, now_ms));
    targets.head_pitch = stand[nao_joint::head_pitch].position + down - up;
    targets.l_shoulder_pitch = arm_target(stand[nao_joint::l_shoulder_pitch].position,
                                          trace(nao_cmd::left_arm_raise, now_ms),
                                          trace(nao_cmd::left_arm_lower, now_ms));
    targets.r_shoulder_pitch = arm_target(stand[nao_joint::r_shoulder_pitch].position,
                                          trace(nao_cmd::right_arm_raise, now_ms),
                                          trace(nao_cmd::right_arm_lower, now_ms));
    clamp_to(targets.head_yaw, stand[nao_joint::head_yaw]);
    clamp_to(targets.head_pitch, stand[nao_joint::head_pitch]);
    clamp_to(targets.l_shoulder_pitch, stand[nao_joint::l_shoulder_pitch]);
    clamp_to(targets.r_shoulder_pitch, stand[nao_joint::r_shoulder_pitch]);
    return targets;
  }

  // Command channels whose trace is still meaningfully active.
  std::size_t active_channels(double now_ms, double min_trace = 0.25) const {
    std::size_t active = 0;
    for (std::size_t i = 0; i < kNaoCommandChannels; ++i)
      if (trace(i, now_ms) >= min_trace)
        ++active;
    return active;
  }

 private:
  static bool posture_channel(std::size_t channel) {
    return channel <= nao_cmd::gaze_down ||
           (channel >= nao_cmd::left_arm_raise && channel <= nao_cmd::right_arm_lower);
  }

  double channel_tau(std::size_t channel) const {
    return std::max(1.0, posture_channel(channel) ? config_.posture_tau_ms : config_.vote_tau_ms);
  }

  double channel_cap(std::size_t channel) const {
    return std::max(1.0, posture_channel(channel) ? config_.posture_trace_cap
                                                  : config_.vote_trace_cap);
  }

  double arm_target(double stand_position, double raise, double lower) const {
    // Shoulder pitch: pi/2 hangs the arm down, smaller values lift it forward.
    return stand_position - std::min(config_.arm_raise_max, config_.arm_raise_per_unit * raise) +
           std::min(config_.arm_lower_max, config_.arm_lower_per_unit * lower);
  }

  static void clamp_to(double &value, const NaoJointTarget &joint) {
    constexpr double kMargin = 0.02;
    value = std::clamp(value, joint.min_position + kMargin, joint.max_position - kMargin);
  }

  NaoEffectorConfig config_;
  std::array<double, kNaoCommandChannels> value_{};
  std::array<double, kNaoCommandChannels> stamp_{};
  NaoPrimitive running_ = NaoPrimitive::none;
  NaoPrimitive last_ = NaoPrimitive::none;
  double refractory_until_ms_ = 0.0;
  bool paused_ = false;
};

}  // namespace nm_webots
