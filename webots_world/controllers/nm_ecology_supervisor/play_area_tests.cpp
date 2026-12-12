// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#include "light_response.hpp"
#include "play_area.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <set>
#include <vector>

#ifdef NDEBUG
#error "play_area_tests.cpp relies on assert(); build it without NDEBUG"
#endif

int main() {
  using namespace nm_webots;
  const PlayBounds pen{-2.05, 0.85, -6.9, -4.35};

  // Rover waypoints: deterministic per bucket, inside the pen, and every
  // fourth bucket a visit in front of the occupant robot.
  std::set<long> distinct;
  int visits = 0;
  for (std::uint64_t bucket = 0; bucket < 40; ++bucket) {
    const NpcWaypoint a = npc_waypoint(bucket, pen, 0.2, true, {0.35, -5.62}, 3.14159, 4, 0.6);
    const NpcWaypoint b = npc_waypoint(bucket, pen, 0.2, true, {0.35, -5.62}, 3.14159, 4, 0.6);
    assert(a.target.x == b.target.x && a.target.y == b.target.y && a.visit == b.visit);
    assert(pen.contains(a.target.x, a.target.y, -0.2 + 1e-9));
    distinct.insert(std::lround(a.target.x * 100) * 1000 + std::lround(a.target.y * 100));
    if (a.visit) {
      ++visits;
      // 0.6 m ahead of a robot facing -x.
      assert(std::fabs(a.target.x - (0.35 - 0.6)) < 1e-3 && std::fabs(a.target.y + 5.62) < 1e-3);
    }
  }
  assert(visits == 10);
  assert(distinct.size() > 20);  // It wanders, it does not loop on one spot.
  // Without an occupant there are no visits.
  assert(!npc_waypoint(3, pen, 0.2, false, {}, 0.0, 4, 0.6).visit);

  // Drive force: bounded, towards the target, zero once there and stopped.
  const auto push = npc_drive_force({0.0, 0.0}, {0.0, 0.0}, {1.0, 0.0}, 0.22, 0.8, 3.0);
  assert(push[0] > 0.0 && std::fabs(push[1]) < 1e-9 && std::hypot(push[0], push[1]) <= 3.0 + 1e-9);
  const auto brake = npc_drive_force({0.0, 0.0}, {1.0, 0.0}, {0.0, 0.0}, 0.22, 0.8, 3.0);
  assert(brake[0] < 0.0 && std::hypot(brake[0], brake[1]) <= 3.0 + 1e-9);
  const auto rest = npc_drive_force({0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0}, 0.22, 0.8, 3.0);
  assert(rest[0] == 0.0 && rest[1] == 0.0);

  // Upkeep classification.
  const UpkeepLimits limits;
  assert(upkeep_reason(pen, limits, -0.5, -5.6, 0.09) == UpkeepReason::none);
  assert(upkeep_reason(pen, limits, 1.5, -5.6, 0.09) == UpkeepReason::out_of_bounds);
  assert(upkeep_reason(pen, limits, -0.5, -5.6, -1.0) == UpkeepReason::fell);
  assert(upkeep_reason(pen, limits, -0.5, -5.6, 0.7) == UpkeepReason::stranded_high);
  assert(upkeep_reason(pen, limits, NAN, -5.6, 0.1) == UpkeepReason::fell);
  assert(upkeep_reason(pen, limits, 0.85 + 0.05, -5.6, 0.1) == UpkeepReason::none);  // Margin.

  // Returns wait out a grace period, avoid the robot and are rate-limited.
  UpkeepTracker upkeep(limits);
  assert(!upkeep.should_return(0, UpkeepReason::out_of_bounds, 10.0, 5.0));
  assert(!upkeep.should_return(0, UpkeepReason::out_of_bounds, 11.0, 5.0));
  assert(upkeep.should_return(0, UpkeepReason::out_of_bounds, 12.1, 5.0));
  assert(!upkeep.should_return(0, UpkeepReason::out_of_bounds, 12.1, 0.3));  // Robot on home.
  upkeep.on_returned(0, 12.1);
  assert(upkeep.returns() == 1);
  // Another object inside the global cooldown waits.
  assert(!upkeep.should_return(1, UpkeepReason::fell, 12.5, 5.0));
  assert(!upkeep.should_return(1, UpkeepReason::fell, 14.6, 5.0));  // < 3 s since last return.
  assert(upkeep.should_return(1, UpkeepReason::fell, 15.2, 5.0));
  upkeep.on_returned(1, 15.2);
  // The same object again inside its own cooldown waits.
  assert(!upkeep.should_return(0, UpkeepReason::out_of_bounds, 20.0, 5.0));
  assert(!upkeep.should_return(0, UpkeepReason::out_of_bounds, 40.0, 5.0));
  assert(upkeep.should_return(0, UpkeepReason::out_of_bounds, 42.2, 5.0));
  // Coming back inside clears the grace timer.
  assert(!upkeep.should_return(2, UpkeepReason::out_of_bounds, 50.0, 5.0));
  assert(!upkeep.should_return(2, UpkeepReason::none, 51.0, 5.0));
  assert(!upkeep.should_return(2, UpkeepReason::out_of_bounds, 52.5, 5.0));

  // Bumps: motion after rest counts once; supervisor moves never count.
  BumpDetector bump;
  double t = 0.0;
  for (; t < 2.0; t += 0.032)
    assert(!bump.update(0.0, 0.0, t, false));
  assert(bump.at_rest(t, 1.5));
  assert(bump.update(0.4, 0.0, t, false));
  assert(!bump.update(0.4, 0.0, t + 0.032, false));  // Still moving: no repeat.
  for (t += 0.1; t < 4.0; t += 0.032)
    bump.update(0.0, 0.0, t, false);
  assert(!bump.update(0.5, 0.0, t, true));  // Nudged or returned by the supervisor.
  for (t += 0.1; t < 6.0; t += 0.032)
    bump.update(0.0, 0.0, t, false);
  assert(bump.update(0.0, 2.0, t, false));  // A spin (toppling) is a bump too.

  // Button: one toggle per new contact, with debounce.
  ContactToggle button(false, 1.0);
  assert(!button.update(false, 0.0));
  assert(button.update(true, 0.5) && button.state());
  assert(!button.update(true, 0.6));  // Standing on it does not flicker.
  assert(!button.update(false, 0.7));
  assert(!button.update(true, 0.8));  // Chatter inside the debounce window.
  assert(!button.update(false, 1.2));
  assert(button.update(true, 1.6) && !button.state());

  // Dock: charge rises only while touched, drains slowly, stays in [0, 1].
  DockCharge dock(0.0, 20.0, 600.0);
  for (int i = 0; i < 100; ++i)
    dock.update(true, 0.1);
  assert(std::fabs(dock.charge() - 0.5) < 1e-6);
  for (int i = 0; i < 200; ++i)
    dock.update(true, 0.1);
  assert(dock.charge() == 1.0);
  dock.update(false, 60.0);
  assert(std::fabs(dock.charge() - 0.9) < 1e-6);
  DockCharge restored(1.7, 20.0, 600.0);
  assert(restored.charge() == 1.0);

  // Event intervals stay within their configured range.
  for (std::uint64_t bucket = 0; bucket < 50; ++bucket) {
    const double interval = play_interval(bucket, 7, 45.0, 75.0);
    assert(interval >= 45.0 && interval <= 75.0);
  }
  // Two resident NAOs: the rover takes turns visiting those inside the pen,
  // and does not chase one that has walked out.
  {
    std::vector<std::size_t> chosen;
    for (std::uint64_t bucket = 3; bucket < 40; bucket += 4)
      chosen.push_back(npc_visit_choice(bucket, 4, {true, true}));
    assert(std::count(chosen.begin(), chosen.end(), 0u) > 0);
    assert(std::count(chosen.begin(), chosen.end(), 1u) > 0);
    for (std::size_t i = 1; i < chosen.size(); ++i)
      assert(chosen[i] != chosen[i - 1]);  // Alternates visit by visit.
    for (std::uint64_t bucket = 3; bucket < 40; bucket += 4)
      assert(npc_visit_choice(bucket, 4, {false, true}) == 1u);
    assert(npc_visit_choice(7, 4, {false, false}) == 2u);  // Nobody in: no visit.
    assert(npc_visit_choice(7, 4, {}) == 0u);
  }

  // Supervisor-made moves keep clear of the nearest robot, resident or not.
  {
    const std::vector<PlayPoint> bodies{{0.35, -5.62}, {-1.65, -5.3}, {4.6, -3.2}};
    assert(std::fabs(nearest_body_distance(bodies, -1.65, -5.0) - 0.3) < 1e-9);
    assert(std::fabs(nearest_body_distance(bodies, 0.35, -5.62)) < 1e-9);
    assert(std::isinf(nearest_body_distance({}, 0.0, 0.0)));
  }
  // Run-time light intensities: R2025a values are squared on engines that
  // light PBR materials linearly (R2025b on), and kept on R2025a and older.
  {
    assert(!linear_pbr_lighting("R2025a"));
    assert(!linear_pbr_lighting("R2023b"));
    assert(linear_pbr_lighting("R2025b"));
    assert(linear_pbr_lighting("R2027a"));
    assert(linear_pbr_lighting("R2030a revision 1"));
    assert(linear_pbr_lighting(nullptr));  // Unset: the targeted R2027a.
    assert(linear_pbr_lighting(""));
    assert(linear_pbr_lighting("R20"));
    assert(linear_pbr_lighting("nightly"));
    assert(std::fabs(pbr_light_intensity(0.6, true) - 0.36) < 1e-12);
    assert(std::fabs(pbr_light_intensity(0.6, false) - 0.6) < 1e-12);
    assert(pbr_light_intensity(1.0, true) == 1.0);
    assert(pbr_light_intensity(0.0, true) == 0.0);
  }
  std::cout << "play area tests passed" << std::endl;
}
