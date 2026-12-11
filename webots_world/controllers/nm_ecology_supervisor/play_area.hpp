// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// Decision logic for the NAO play area, kept free of Webots so it can be
// unit-tested. The supervisor glue reads poses and contacts, asks these
// helpers what to do, and applies forces, poses or colours.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace nm_webots {

struct PlayBounds {
  double min_x = 0.0;
  double max_x = 0.0;
  double min_y = 0.0;
  double max_y = 0.0;

  bool contains(double x, double y, double margin = 0.0) const {
    return x >= min_x - margin && x <= max_x + margin && y >= min_y - margin &&
           y <= max_y + margin;
  }
};

// Deterministic hashing of the shared world clock's buckets: the schedule
// survives a restart without persisting a random state, and never consults
// a frame-time RNG.
inline std::uint64_t play_mix(std::uint64_t value) {
  value += 0x9e3779b97f4a7c15ULL;
  value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
  value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
  return value ^ (value >> 31);
}

inline double play_unit(std::uint64_t bucket, std::uint64_t salt) {
  return static_cast<double>(play_mix(bucket * 0x100000001b3ULL + salt) >> 11) /
         static_cast<double>(1ULL << 53);
}

struct PlayPoint {
  double x = 0.0;
  double y = 0.0;
};

struct NpcWaypoint {
  PlayPoint target;
  bool visit = false;
};

// Waypoint for one schedule bucket. Every visit_every-th bucket the rover goes
// to a spot in front of the occupant robot (a social, moving stimulus in its
// view); otherwise it wanders to a pseudo-random spot inside the pen.
inline NpcWaypoint npc_waypoint(std::uint64_t bucket, const PlayBounds &bounds, double margin,
                                bool robot_known, PlayPoint robot, double robot_heading,
                                int visit_every, double visit_distance) {
  NpcWaypoint waypoint;
  const double min_x = bounds.min_x + margin;
  const double max_x = std::max(min_x, bounds.max_x - margin);
  const double min_y = bounds.min_y + margin;
  const double max_y = std::max(min_y, bounds.max_y - margin);
  if (robot_known && visit_every > 0 &&
      bucket % static_cast<std::uint64_t>(visit_every) ==
          static_cast<std::uint64_t>(visit_every - 1)) {
    waypoint.visit = true;
    waypoint.target = {robot.x + visit_distance * std::cos(robot_heading),
                       robot.y + visit_distance * std::sin(robot_heading)};
  } else {
    waypoint.target = {min_x + play_unit(bucket, 1) * (max_x - min_x),
                       min_y + play_unit(bucket, 2) * (max_y - min_y)};
  }
  waypoint.target.x = std::clamp(waypoint.target.x, min_x, max_x);
  waypoint.target.y = std::clamp(waypoint.target.y, min_y, max_y);
  return waypoint;
}

// Which resident the rover visits in a visit bucket. With two NAOs sharing the
// room the rover takes turns between the residents that are inside the pen;
// a resident that has walked out of the pen is not chased. Returns
// `candidates` (no visit) when nobody is inside.
inline std::size_t npc_visit_choice(std::uint64_t bucket, int visit_every,
                                    const std::vector<bool> &inside_pen) {
  std::vector<std::size_t> present;
  for (std::size_t i = 0; i < inside_pen.size(); ++i)
    if (inside_pen[i])
      present.push_back(i);
  if (present.empty())
    return inside_pen.size();
  const auto turn = bucket / static_cast<std::uint64_t>(std::max(1, visit_every));
  return present[static_cast<std::size_t>(turn % present.size())];
}

// Distance from (x, y) to the nearest robot body. Upkeep, nudges, rearranging
// and righting keep this clear of every robot, not only the pen's residents:
// a worm or fly that crossed into the room must not have a block dropped on it.
inline double nearest_body_distance(const std::vector<PlayPoint> &bodies, double x, double y) {
  double nearest = std::numeric_limits<double>::infinity();
  for (const PlayPoint &body : bodies)
    nearest = std::min(nearest, std::hypot(body.x - x, body.y - y));
  return nearest;
}

// Horizontal force that steers a rolling body towards a waypoint at a gentle
// cruising speed, slowing on arrival; bounded so it can nudge but not bully
// the 5.5 kg NAO.
inline std::array<double, 2> npc_drive_force(PlayPoint position, PlayPoint velocity,
                                             PlayPoint target, double cruise_speed, double mass,
                                             double max_force, double response_s = 0.4) {
  const double dx = target.x - position.x;
  const double dy = target.y - position.y;
  const double distance = std::hypot(dx, dy);
  double want_x = 0.0;
  double want_y = 0.0;
  if (distance > 1e-6) {
    const double speed = std::min(cruise_speed, 0.8 * distance);
    want_x = dx / distance * speed;
    want_y = dy / distance * speed;
  }
  double fx = mass * (want_x - velocity.x) / std::max(0.05, response_s);
  double fy = mass * (want_y - velocity.y) / std::max(0.05, response_s);
  const double magnitude = std::hypot(fx, fy);
  if (magnitude > max_force && magnitude > 0.0) {
    fx *= max_force / magnitude;
    fy *= max_force / magnitude;
  }
  return {fx, fy};
}

enum class UpkeepReason { none, out_of_bounds, fell, stranded_high };

inline const char *upkeep_reason_name(UpkeepReason reason) {
  switch (reason) {
    case UpkeepReason::out_of_bounds: return "out_of_bounds";
    case UpkeepReason::fell: return "fell";
    case UpkeepReason::stranded_high: return "stranded_high";
    default: return "none";
  }
}

struct UpkeepLimits {
  double margin = 0.08;
  double min_z = -0.2;
  double max_z = 0.55;
  double outside_grace_s = 2.0;
  double object_cooldown_s = 30.0;
  double global_cooldown_s = 3.0;
  double min_robot_distance = 0.6;
};

inline UpkeepReason upkeep_reason(const PlayBounds &bounds, const UpkeepLimits &limits, double x,
                                  double y, double z) {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || z < limits.min_z)
    return UpkeepReason::fell;
  if (!bounds.contains(x, y, limits.margin))
    return UpkeepReason::out_of_bounds;
  if (z > limits.max_z)
    return UpkeepReason::stranded_high;  // e.g. resting on a wall top.
  return UpkeepReason::none;
}

// Returns objects that leave the pen, rate-limited per object and globally,
// and never onto a robot standing at the object's home spot.
class UpkeepTracker {
 public:
  explicit UpkeepTracker(UpkeepLimits limits = {}) : limits_(limits) {}

  // Call for one object with its current state. Returns true when the object
  // should be returned home now; the caller must then call on_returned().
  bool should_return(std::size_t object, UpkeepReason reason, double now_s,
                     double robot_distance_to_home) {
    if (object >= kMaxObjects)
      return false;
    if (reason == UpkeepReason::none) {
      outside_since_[object] = -1.0;
      return false;
    }
    if (outside_since_[object] < 0.0)
      outside_since_[object] = now_s;
    if (now_s - outside_since_[object] < limits_.outside_grace_s)
      return false;
    if (now_s - last_return_[object] < limits_.object_cooldown_s)
      return false;
    if (now_s - last_any_return_ < limits_.global_cooldown_s)
      return false;
    return robot_distance_to_home >= limits_.min_robot_distance;
  }

  void on_returned(std::size_t object, double now_s) {
    if (object >= kMaxObjects)
      return;
    last_return_[object] = now_s;
    last_any_return_ = now_s;
    outside_since_[object] = -1.0;
    ++returns_;
  }

  std::uint64_t returns() const { return returns_; }

  static constexpr std::size_t kMaxObjects = 32;

 private:
  UpkeepLimits limits_;
  std::array<double, kMaxObjects> outside_since_ = filled(-1.0);
  std::array<double, kMaxObjects> last_return_ = filled(-std::numeric_limits<double>::infinity());
  double last_any_return_ = -std::numeric_limits<double>::infinity();
  std::uint64_t returns_ = 0;

  static std::array<double, kMaxObjects> filled(double value) {
    std::array<double, kMaxObjects> values{};
    values.fill(value);
    return values;
  }
};

// Detects the start of motion after rest: a bump. Supervisor-made moves are
// excluded by `suppressed`.
class BumpDetector {
 public:
  bool update(double linear_speed, double angular_speed, double now_s, bool suppressed) {
    const bool moving = linear_speed > kMovingSpeed || angular_speed > kMovingSpin;
    const bool resting = linear_speed < kRestSpeed && angular_speed < kRestSpin;
    // Slow drift between the two thresholds neither rests nor bumps.
    if (resting && rest_since_s_ < 0.0)
      rest_since_s_ = now_s;
    bool bump = false;
    if (moving) {
      bump = !suppressed && rest_since_s_ >= 0.0 && now_s - rest_since_s_ >= kRestBeforeBump;
      rest_since_s_ = -1.0;
    }
    return bump;
  }

  bool at_rest(double now_s, double for_s) const {
    return rest_since_s_ >= 0.0 && now_s - rest_since_s_ >= for_s;
  }

 private:
  static constexpr double kMovingSpeed = 0.12;
  static constexpr double kMovingSpin = 1.5;
  static constexpr double kRestSpeed = 0.03;
  static constexpr double kRestSpin = 0.3;
  static constexpr double kRestBeforeBump = 1.0;
  double rest_since_s_ = -1.0;
};

// A pad that toggles once per new contact, ignoring chatter.
class ContactToggle {
 public:
  explicit ContactToggle(bool initial = false, double debounce_s = 1.0)
      : state_(initial), debounce_s_(debounce_s) {}

  // Returns true when the state flipped on this call.
  bool update(bool touched, double now_s) {
    bool toggled = false;
    if (touched && !touched_ && now_s - last_toggle_s_ >= debounce_s_) {
      state_ = !state_;
      last_toggle_s_ = now_s;
      toggled = true;
    }
    touched_ = touched;
    return toggled;
  }

  bool state() const { return state_; }

 private:
  bool state_;
  double debounce_s_;
  bool touched_ = false;
  double last_toggle_s_ = -std::numeric_limits<double>::infinity();
};

// The dock's innate contact effect: charge rises while touched and drains
// slowly otherwise. It is world state only; nothing pulls the NAO towards it.
class DockCharge {
 public:
  DockCharge(double initial, double fill_s, double drain_s)
      : charge_(std::clamp(initial, 0.0, 1.0)), fill_s_(fill_s), drain_s_(drain_s) {}

  double update(bool touched, double dt_s) {
    const double dt = std::max(0.0, dt_s);
    if (touched)
      charge_ += dt / std::max(0.1, fill_s_);
    else
      charge_ -= dt / std::max(0.1, drain_s_);
    charge_ = std::clamp(charge_, 0.0, 1.0);
    return charge_;
  }

  double charge() const { return charge_; }

 private:
  double charge_;
  double fill_s_;
  double drain_s_;
};

// Next interval for a recurring event, deterministic in its bucket.
inline double play_interval(std::uint64_t bucket, std::uint64_t salt, double min_s,
                            double max_s) {
  return min_s + play_unit(bucket, salt) * std::max(0.0, max_s - min_s);
}

}  // namespace nm_webots
