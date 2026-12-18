// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#include "camera_sampling.hpp"
#include "coalesced_frame_metrics.hpp"
#include "exploration_gate.hpp"
#include "fly_label_contract.hpp"
#include "fly_muscles.hpp"
#include "fly_proboscis.hpp"
#include "fly_senses.hpp"
#include "fly_wings.hpp"
#include "inference_retry_policy.hpp"
#include "nao_audio_path.hpp"
#include "nao_effectors.hpp"
#include "nao_hearing.hpp"
#include "nao_joint_drive.hpp"
#include "nao_led_drive.hpp"
#include "nao_label_contract.hpp"
#include "nao_safety.hpp"
#include "nao_senses.hpp"
#include "nao_voice.hpp"
#include "neural_effectors.hpp"
#include "odour_field.hpp"
#include "sonar_rays.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#ifdef NDEBUG
#error "tests.cpp relies on assert(); build it without NDEBUG"
#endif

namespace {

bool near(double a, double b, double tolerance = 1e-6) { return std::fabs(a - b) <= tolerance; }

void test_deferral_contract() {
  using nm_webots::classify_inject_reply;
  // The parallel AARNN change answers 202 with a deferral while it mirrors Gail.
  const auto deferred = classify_inject_reply(
      202,
      R"({"status":"deferred","reason":"llm_mirror_active","retry_after_ms":1800,)"
      R"("llm_mirror":{"active":true,"idle_ms":1200,"hold_ms":3000}})");
  assert(deferred.deferred);
  assert(deferred.retry_after_ms == 1800);
  assert(deferred.reason == "llm_mirror_active");
  assert(deferred.llm_mirror.present && deferred.llm_mirror.active);
  assert(deferred.llm_mirror.idle_known && deferred.llm_mirror.idle_ms == 1200);
  assert(deferred.llm_mirror.hold_ms == 3000);

  // Today's server: 2xx without a status field is an admitted frame.
  for (const char *legacy : {"", "{}", R"({"ok":true})", R"({"status":"accepted"})", "not json",
                             "[1,2]"}) {
    assert(!classify_inject_reply(200, legacy).deferred);
    assert(!classify_inject_reply(202, legacy).deferred);
  }
  assert(!classify_inject_reply(204, "").deferred);

  // Back-off hints are bounded; missing or malformed hints use the default.
  const auto hint = [](const std::string &value) {
    return classify_inject_reply(202, R"({"status":"deferred","retry_after_ms":)" + value + "}")
        .retry_after_ms;
  };
  assert(hint("5") == nm_webots::kMinDeferralRetryMs);
  assert(hint("-40") == nm_webots::kMinDeferralRetryMs);
  assert(hint("1e9") == nm_webots::kMaxDeferralRetryMs);
  assert(hint(R"("soon")") == nm_webots::kDefaultDeferralRetryMs);
  assert(hint("null") == nm_webots::kDefaultDeferralRetryMs);
  const auto no_hint = classify_inject_reply(202, R"({"status":"deferred"})");
  assert(no_hint.deferred && no_hint.retry_after_ms == nm_webots::kDefaultDeferralRetryMs);
  assert(no_hint.reason == "unspecified" && !no_hint.llm_mirror.present);

  // Activity may carry llm_mirror with a null idle time.
  const auto activity = nlohmann::json::parse(
      R"({"sim_step":4,"llm_mirror":{"active":false,"idle_ms":null,"hold_ms":3000}})");
  const auto mirror = nm_webots::parse_llm_mirror(activity);
  assert(mirror.present && !mirror.active && !mirror.idle_known && mirror.hold_ms == 3000);
  assert(!nm_webots::parse_llm_mirror(nlohmann::json::parse(R"({"sim_step":4})")).present);

  // Deferral is not a failure class: retry policy for 4xx/5xx is unchanged.
  assert(nm_webots::classify_injection_failure(false, 503) ==
         nm_webots::InjectionResult::retryable_failure);

  nm_webots::ExplorationGate gate;
  assert(!gate.on_admitted(0.0).changed);
  const auto paused = gate.on_deferred(100.0);
  assert(paused.changed && gate.paused() && paused.deferred_frames == 1);
  const auto still = gate.on_deferred(2000.0);
  assert(!still.changed && still.deferred_frames == 2);
  const auto resumed = gate.on_admitted(4100.0);
  assert(resumed.changed && !gate.paused());
  assert(near(resumed.paused_ms, 4000.0) && resumed.deferred_frames == 2);
  assert(!gate.on_admitted(4200.0).changed);
}

void test_nao_channel_names() {
  const std::regex sensor_regex("^nao_s_[0-9]{2}_.*$");
  const std::regex actuator_regex("^nao_o_[0-9]{2}_.*$");
  std::set<std::string> unique;
  for (std::size_t i = 0; i < nm_webots::kNaoSenseChannels; ++i) {
    const std::string name = nm_webots::nao_sense_channel_names()[i];
    assert(std::regex_match(name, sensor_regex));
    std::ostringstream prefix;
    prefix << "nao_s_" << std::setw(2) << std::setfill('0') << i << "_";
    assert(name.rfind(prefix.str(), 0) == 0);  // The index is in the name.
    unique.insert(name);
  }
  assert(unique.size() == 32);
  unique.clear();
  for (std::size_t i = 0; i < nm_webots::kNaoCommandChannels; ++i) {
    const std::string name = nm_webots::nao_command_channel_names()[i];
    assert(std::regex_match(name, actuator_regex));
    std::ostringstream prefix;
    prefix << "nao_o_" << std::setw(2) << std::setfill('0') << i << "_";
    assert(name.rfind(prefix.str(), 0) == 0);
    unique.insert(name);
  }
  assert(unique.size() == 16);
}

void test_nao_standing_default() {
  using namespace nm_webots;
  NaoEffectors effectors;
  std::array<bool, kNaoPrimitiveCount> all{};
  all.fill(true);
  // No output spikes: no primitive and exactly the standing posture.
  assert(effectors.select(0.0, all) == NaoPrimitive::none);
  assert(effectors.select(60000.0, all) == NaoPrimitive::none);
  const auto posture = effectors.posture(1000.0);
  const auto &stand = nao_stand_pose();
  assert(near(posture.head_yaw, stand[nao_joint::head_yaw].position));
  assert(near(posture.head_pitch, stand[nao_joint::head_pitch].position));
  assert(near(posture.l_shoulder_pitch, stand[nao_joint::l_shoulder_pitch].position));
  assert(near(posture.r_shoulder_pitch, stand[nao_joint::r_shoulder_pitch].position));
  // The stand pose is the walk-ready crouch with arms down, not the joint
  // mid-range a 0.5 command would give (shoulders mid-range is arms forward).
  for (const auto &joint : stand) {
    assert(joint.position >= joint.min_position && joint.position <= joint.max_position);
  }
  assert(stand[nao_joint::l_shoulder_pitch].position > 1.5);
  assert(near(stand[14].position + stand[15].position + stand[16].position, 0.0));
  assert(std::string(stand[15].joint) == "LKneePitch" && stand[15].position > 0.9);
  assert(effectors.active_channels(0.0) == 0);
}

void test_nao_vote_and_hysteresis() {
  using namespace nm_webots;
  std::array<bool, kNaoPrimitiveCount> all{};
  all.fill(true);
  NaoEffectors effectors;
  effectors.observe(nao_cmd::walk_forward, 1000.0);
  assert(effectors.select(1008.0, all) == NaoPrimitive::walk_forward);
  effectors.on_primitive_started(NaoPrimitive::walk_forward, 1008.0);
  // A primitive always runs to completion: nothing else may start meanwhile.
  effectors.observe(nao_cmd::turn_left, 1500.0);
  effectors.observe(nao_cmd::turn_left, 1600.0);
  assert(effectors.running() == NaoPrimitive::walk_forward);
  assert(effectors.select(1700.0, all) == NaoPrimitive::none);
  effectors.on_primitive_finished(3600.0);
  // A short refractory settle, then the pending turn command wins.
  assert(effectors.select(3700.0, all) == NaoPrimitive::none);
  assert(effectors.select(3950.0, all) == NaoPrimitive::turn_left);
  effectors.on_primitive_started(NaoPrimitive::turn_left, 3950.0);
  effectors.on_primitive_finished(6800.0);
  // Votes were spent and old evidence decayed: the robot stands.
  assert(effectors.select(7200.0, all) == NaoPrimitive::none);

  // Traces saturate: a long burst stops driving the body soon after it ends.
  NaoEffectors burst;
  for (int i = 0; i < 40; ++i)
    burst.observe(nao_cmd::walk_forward, i * 100.0);
  assert(burst.trace(nao_cmd::walk_forward, 3900.0) <= 3.0 + 1e-9);
  assert(burst.select(3900.0 + 3000.0, all) == NaoPrimitive::walk_forward);
  assert(burst.select(3900.0 + 3500.0, all) == NaoPrimitive::none);

  // Old single spikes fade below the vote threshold.
  NaoEffectors stale;
  stale.observe(nao_cmd::walk_forward, 0.0);
  assert(stale.select(5000.0, all) == NaoPrimitive::none);

  // Hysteresis: the incumbent keeps going against a slightly stronger rival.
  NaoEffectors incumbent;
  incumbent.observe(nao_cmd::walk_forward, 0.0);
  incumbent.on_primitive_started(NaoPrimitive::walk_forward, 0.0);
  incumbent.on_primitive_finished(2600.0);
  incumbent.observe(nao_cmd::walk_forward, 2700.0);
  incumbent.observe(nao_cmd::turn_right, 2700.0);
  incumbent.observe(nao_cmd::turn_right, 2700.0);
  incumbent.observe(nao_cmd::walk_forward, 2800.0);
  // forward ~1.96, turn ~1.92 decayed; bonus keeps forward ahead.
  assert(incumbent.select(2950.0, all) == NaoPrimitive::walk_forward);

  // Antagonists cancel; hold_still inhibits; missing motions are skipped.
  NaoEffectors conflict;
  conflict.observe(nao_cmd::walk_forward, 0.0);
  conflict.observe(nao_cmd::walk_backward, 0.0);
  assert(conflict.select(10.0, all) == NaoPrimitive::none);
  NaoEffectors held;
  held.observe(nao_cmd::sidestep_left, 0.0);
  held.observe(nao_cmd::hold_still, 0.0);
  assert(held.select(10.0, all) == NaoPrimitive::none);
  NaoEffectors partial;
  partial.observe(nao_cmd::hand_wave, 0.0);
  auto no_wave = all;
  no_wave[nao_primitive_index(NaoPrimitive::hand_wave)] = false;
  assert(partial.select(10.0, no_wave) == NaoPrimitive::none);
  assert(partial.select(10.0, all) == NaoPrimitive::hand_wave);
  // The safety layer can veto brain commands while the body is not ready.
  assert(partial.select(10.0, all, false) == NaoPrimitive::none);
  // The reserved self-righting channel cannot be voted for.
  for (std::size_t channel = 0; channel < kNaoCommandChannels; ++channel)
    partial.observe(channel, 20.0);
  assert(partial.select(30.0, all) != NaoPrimitive::stand_up_from_front);
}

void test_nao_pause_and_posture() {
  using namespace nm_webots;
  std::array<bool, kNaoPrimitiveCount> all{};
  all.fill(true);
  NaoEffectors effectors;
  for (int i = 0; i < 10; ++i)
    effectors.observe(nao_cmd::gaze_left, 0.0);
  const auto turned = effectors.posture(0.0);
  assert(turned.head_yaw > 0.85 && turned.head_yaw <= 0.9 + 1e-9);  // Bounded.
  effectors.observe(nao_cmd::gaze_up, 0.0);
  assert(effectors.posture(0.0).head_pitch < -0.1);  // NAO pitch up is negative.
  for (int i = 0; i < 5; ++i)
    effectors.observe(nao_cmd::left_arm_raise, 0.0);
  const auto raised = effectors.posture(0.0);
  assert(raised.l_shoulder_pitch < 1.745 - 1.1 && raised.l_shoulder_pitch >= 1.745 - 1.2 - 1e-9);
  assert(near(raised.r_shoulder_pitch, 1.745));
  // Offsets decay back to the stand pose without further spikes.
  const auto later = effectors.posture(20000.0);
  assert(std::fabs(later.head_yaw) < 0.01 && std::fabs(later.l_shoulder_pitch - 1.745) < 0.01);

  // Deferral: running primitive keeps going, nothing new starts, posture
  // returns to standing and stale votes are dropped for the resume.
  effectors.observe(nao_cmd::walk_forward, 100.0);
  effectors.on_primitive_started(effectors.select(100.0, all), 100.0);
  assert(effectors.running() == NaoPrimitive::walk_forward);
  effectors.observe(nao_cmd::turn_right, 200.0);
  effectors.set_paused(true);
  assert(effectors.running() == NaoPrimitive::walk_forward);
  effectors.observe(nao_cmd::turn_right, 300.0);  // Ignored while paused.
  effectors.on_primitive_finished(2700.0);
  assert(effectors.select(3500.0, all) == NaoPrimitive::none);
  assert(near(effectors.posture(3500.0).head_yaw, 0.0));
  effectors.set_paused(false);
  assert(effectors.select(3600.0, all) == NaoPrimitive::none);
  effectors.observe(nao_cmd::turn_right, 3700.0);
  assert(effectors.select(3710.0, all) == NaoPrimitive::turn_right);
}

void test_nao_motion_helpers() {
  using namespace nm_webots;
  const auto joints = parse_motion_joint_names(
      "#WEBOTS_MOTION,V1.0,LHipYawPitch,LHipRoll,LHipPitch,LKneePitch\r");
  assert(joints.size() == 4 && joints.front() == "LHipYawPitch");
  assert(parse_motion_joint_names("garbage,V1.0,HeadYaw").empty());
  const auto pose = parse_motion_pose("00:00:000,Pose1,1.56552,-0.33,*,0,bad", 5);
  assert(near(pose[0], 1.56552) && near(pose[1], -0.33) && std::isnan(pose[2]));
  assert(near(pose[3], 0.0) && std::isnan(pose[4]));
  assert(near(slew_toward(0.0, 1.0, 0.1), 0.1));
  assert(near(slew_toward(0.0, -0.05, 0.1), -0.05));
  // Leg chain from straight to crouch: hip and ankle stay at minus half the
  // knee throughout, so the torso remains upright while it lowers.
  std::array<double, 3> chain{0.0, 0.0, 0.0};
  const std::array<double, 3> crouch{-0.525, 1.05, -0.525};
  const std::array<bool, 3> member{true, true, true};
  for (int step = 0; step < 20; ++step) {
    slew_group_toward(chain, crouch, member, 0.012);
    assert(near(chain[0] + chain[1] + chain[2], 0.0, 1e-9));
    assert(std::fabs(chain[1]) <= 0.012 * (step + 1) + 1e-9);
  }
  for (int step = 0; step < 200; ++step)
    slew_group_toward(chain, crouch, member, 0.012);
  assert(near(chain[1], 1.05) && near(chain[0], -0.525));
}

// Air odour field (odour_field.hpp): the aarnn-embodiment OdourField model, bit-identical
// burst hash, nm_odours parsing shared with the fly bodies.
void test_air_odour_field() {
  using namespace nm_webots::air;
  // SplitMix64 hash = aarnn-embodiment olfaction::hash3 (reference values from the Rust code)
  assert(std::fabs(hash3(1, 12, 7) - 0.8569537628901187) < 1e-15);
  assert(std::fabs(hash3(5, 0, 123456789) - 0.4873459900189935) < 1e-15);
  assert(air_odorant_index("ethyl_acetate") == 0 && air_odorant_index("cva") == 5);
  assert(air_odorant_index("machine_oil") == 16 && air_odorant_index("nope") == -1);
  std::vector<std::string> unknown;
  const Mix q = parse_air_odours("ripe fruit; nm_odours: isoamyl_acetate = 300 co2=50 xyz=1",
                                 1e-3, &unknown);
  assert(std::fabs(q[8] - 0.3) < 1e-12 && std::fabs(q[4] - 0.05) < 1e-12);
  assert(unknown.size() == 1 && unknown[0] == "xyz");
  Field f;
  f.sources.push_back({{0.0, 0.0, 0.0}, q});
  // still air: 1/r
  const Mix a = f.mean_at({0.5, 0.0, 0.0});
  assert(std::fabs(a[8] - 0.3 / 0.5) < 1e-12);
  // wind +x 0.2 m/s: downwind on the axis keeps 1/r, upwind and crosswind fall off
  f.wind = {0.2, 0.0, 0.0};
  assert(std::fabs(f.mean_at({0.5, 0.0, 0.0})[8] - 0.6) < 1e-12);
  assert(f.mean_at({-0.5, 0.0, 0.0})[8] < 0.01 * f.mean_at({0.5, 0.0, 0.0})[8]);  // exp(-5)
  assert(f.mean_at({0.5, 0.4, 0.0})[8] < 0.5 * f.mean_at({0.5, 0.0, 0.0})[8]);
  // filaments preserve the mean: burst fraction ~ gamma, amplitude mean / gamma
  f.wind = {0.0, 0.0, 0.0};
  const std::array<double, 3> p{1.0, 0.0, 0.0};
  const double gamma = 1.0 / (1.0 + 4.0);
  double sum = 0.0;
  int bursts = 0;
  const int n = 4000;
  for (int k = 0; k < n; ++k) {
    const double c = f.sample(p, 0.1 * k + 0.05)[8];
    sum += c;
    bursts += c > 0.0;
  }
  assert(std::fabs(bursts / static_cast<double>(n) - gamma) < 0.03);
  assert(std::fabs(sum / n - 0.3) < 0.03);
  // mount point: body rotated 90 degrees about z, mount 0.1 m ahead -> +y in the world
  const double r[9]{0, -1, 0, 1, 0, 0, 0, 0, 1};
  const double pos[3]{1.0, 2.0, 0.5};
  const auto w = mount_point(r, pos, {0.1, 0.0, 0.0});
  assert(std::fabs(w[0] - 1.0) < 1e-12 && std::fabs(w[1] - 2.1) < 1e-12);
}

// Multi-ray sonar (sonar_rays.hpp): lidar directions and ray hits with surface normals.
void test_sonar_rays() {
  using namespace nm_webots::sonar;
  const std::size_t h = 8, l = 3;
  const double fov = 1.2, vfov = 0.6;
  const auto dirs = lidar_directions(h, l, fov, vfov);
  assert(dirs.size() == h * l);
  assert(dirs[0][1] > 0.0 && dirs[h - 1][1] < 0.0);  // column 0 is the leftmost ray
  assert(dirs[0][2] > 0.0 && dirs[(l - 1) * h][2] < 0.0);  // layer 0 is the top layer
  // a wall at x = 1 m facing the sensor
  std::vector<float> ranges(h * l);
  for (std::size_t i = 0; i < ranges.size(); ++i)
    ranges[i] = static_cast<float>(1.0 / dirs[i][0]);
  ranges[3] = 9.0f;  // one ray with no return (beyond max range)
  const auto hits = hits_from_range_image(ranges.data(), h, l, dirs, 4.0);
  assert(hits.size() == h * l - 1);
  for (const auto &hit : hits) {
    assert(std::fabs(hit.dir[0] * hit.range_m - 1.0) < 1e-5);
    assert(hit.normal[0] < -0.999);  // facing the sensor
  }
}

void test_nao_senses() {
  using namespace nm_webots;
  NaoSenses senses;
  NaoRawSenses raw;
  raw.sole_force_left_n = 25.2;  // Measured standing load per sole.
  raw.sole_force_right_n = 25.2;
  raw.heading_valid = true;
  auto values = senses.update(raw, 8.0);
  for (float value : values)
    assert(value >= 0.0f && value <= 1.0f);
  // Quiet standing: both soles loaded, nothing else crosses the threshold.
  for (std::size_t i = 0; i < kNaoSenseChannels; ++i)
    assert((values[i] >= 0.5f) == (i == 8 || i == 9));

  raw.sonar_left_m = 0.30;
  raw.sonar_right_m = 1.00;
  values = senses.update(raw, 8.0);
  assert(values[0] >= 0.5f && values[1] < 0.5f);
  assert(values[2] < 0.5f && values[3] >= 0.99f);
  raw.sonar_right_m = 1.45;
  assert(senses.update(raw, 8.0)[3] >= 0.5f);
  raw.sonar_right_m = 1.60;
  assert(senses.update(raw, 8.0)[3] < 0.5f);
  raw.sonar_left_m = raw.sonar_right_m = 2.55;  // No echo.
  values = senses.update(raw, 8.0);
  assert(values[0] == 0.0f && values[1] == 0.0f && values[2] == 0.0f && values[3] == 0.0f);

  // A brief bumper tap survives until the next ~100 ms frame.
  raw.bumpers[2] = true;
  senses.update(raw, 8.0);
  raw.bumpers[2] = false;
  for (int i = 0; i < 12; ++i)
    values = senses.update(raw, 8.0);
  assert(values[6] >= 0.5f);
  for (int i = 0; i < 60; ++i)
    values = senses.update(raw, 8.0);
  assert(values[6] < 0.5f);

  // Weight on the left foot.
  raw.sole_force_left_n = 40.0;
  raw.sole_force_right_n = 10.0;
  values = senses.update(raw, 8.0);
  assert(values[10] >= 0.5f && values[11] < 0.5f && values[9] < 0.5f);
  raw.sole_force_left_n = raw.sole_force_right_n = 0.0;  // Airborne or lying.
  values = senses.update(raw, 8.0);
  assert(values[8] < 0.5f && values[10] == 0.0f && values[11] == 0.0f);

  // Leaning forward 0.2 rad: world-up tips towards the torso's -x axis.
  raw.up_body = {-std::sin(0.2), 0.0, std::cos(0.2)};
  values = senses.update(raw, 8.0);
  assert(values[12] >= 0.5f && values[13] < 0.5f && values[14] < 0.5f && values[15] < 0.5f);
  raw.up_body = {0.0, std::sin(0.2), std::cos(0.2)};  // Up towards +y: rolled right.
  values = senses.update(raw, 8.0);
  assert(values[15] >= 0.5f && values[14] < 0.5f);
  raw.up_body = {0.0, 0.0, 1.0};

  // Turning left at 0.5 rad/s, including across the +/-pi seam.
  double heading = kPi - 0.2;
  for (int i = 0; i < 100; ++i) {
    heading += 0.5 * 0.008;
    if (heading > kPi)
      heading -= 2.0 * kPi;
    raw.heading_rad = heading;
    values = senses.update(raw, 8.0);
  }
  assert(values[16] >= 0.5f && values[17] < 0.5f);
  assert(std::fabs(senses.yaw_rate() - 0.5) < 0.05);

  raw.pitch_rate = -0.9;  // Falling backwards.
  values = senses.update(raw, 8.0);
  assert(values[19] >= 0.5f && values[18] < 0.5f);
  raw.pitch_rate = 0.0;

  raw.head_yaw = -0.4;
  raw.head_pitch = 0.2;
  values = senses.update(raw, 8.0);
  assert(values[21] >= 0.5f && values[20] < 0.5f && values[22] >= 0.5f && values[23] < 0.5f);

  // Retina: black start-up frames are ignored, the first real image sets the
  // baselines, and a small bright object moving right across a dark view
  // gives ON cells at its new position and OFF cells where it was.
  raw.retina_cols = 12;
  raw.retina_rows = 6;
  raw.retina_fresh = true;
  raw.retina_cells.assign(72, 0.0f);
  values = senses.update(raw, 64.0);  // Black frame: ignored.
  raw.retina_cells.assign(72, 0.2f);
  auto place_object = [&](int col) {
    raw.retina_cells.assign(72, 0.2f);
    for (int row = 2; row < 4; ++row)
      raw.retina_cells[static_cast<std::size_t>(row * 12 + col)] = 0.8f;
  };
  place_object(1);  // In the left third.
  values = senses.update(raw, 64.0);
  for (std::size_t i = 24; i < 30; ++i)
    assert(values[i] < 0.5f);  // First real image only sets baselines.
  place_object(5);  // Moved into the centre third.
  values = senses.update(raw, 64.0);
  assert(values[25] >= 0.5f && values[27] >= 0.5f);  // ON centre, OFF left.
  assert(values[24] < 0.5f && values[26] < 0.5f && values[28] < 0.5f && values[29] < 0.5f);
  for (int i = 0; i < 60; ++i)
    values = senses.update(raw, 64.0);
  for (std::size_t i = 24; i < 30; ++i)
    assert(values[i] < 0.5f);  // Adapted: a still scene is silent.
  // Slow global drift (day-night light) adapts without events.
  for (int i = 0; i < 100; ++i) {
    for (auto &cell : raw.retina_cells)
      cell *= 1.002f;
    values = senses.update(raw, 64.0);
    for (std::size_t c = 24; c < 30; ++c)
      assert(values[c] < 0.5f);
  }
  raw.retina_fresh = false;

  raw.gait_active = true;
  raw.posture_alarm = true;
  values = senses.update(raw, 8.0);
  assert(values[30] == 1.0f && values[31] == 1.0f);
}

void test_nao_fall_recovery() {
  using namespace nm_webots;
  // Up vectors derived from Webots R2025a accelerometer readings, (ax,-ay,-az);
  // the Nao model is unchanged in R2027a.
  const std::array<double, 3> upright{-0.001, 0.0, 9.625};
  const std::array<double, 3> face_down{-9.882, 0.0, -0.613};
  const std::array<double, 3> face_up{9.906, 0.0, -0.215};
  const std::array<double, 3> left_side{0.147, -9.298, 0.634};
  const std::array<double, 3> right_side{3.095, 9.289, 0.211};
  assert(classify_nao_fall(upright, 0.87) == NaoFallKind::upright);
  assert(classify_nao_fall(face_down, 0.87) == NaoFallKind::face_down);
  assert(classify_nao_fall(face_up, 0.87) == NaoFallKind::face_up);
  assert(classify_nao_fall(left_side, 0.87) == NaoFallKind::side_left);
  assert(classify_nao_fall(right_side, 0.87) == NaoFallKind::side_right);
  // Leaning 30 deg while walking is not a fall.
  assert(classify_nao_fall({-0.5, 0.0, 0.866}, 0.87) == NaoFallKind::upright);

  NaoSafety safety;
  double t = 0.0;
  auto run = [&](const std::array<double, 3> &up, double duration_ms) {
    for (double end = t + duration_ms; t < end; t += 8.0)
      safety.update(up, t);
  };
  run(upright, 1000.0);
  assert(!safety.fallen() && safety.body_ready());
  assert(safety.next_action(true) == NaoRecoveryAction::none);
  // A fall must be sustained for ~2 s before any recovery is attempted.
  run(face_down, 1900.0);
  assert(safety.lying() && !safety.fallen() && !safety.body_ready());
  assert(safety.next_action(true) == NaoRecoveryAction::none);
  run(face_down, 200.0);
  assert(safety.fallen());
  assert(safety.next_action(true) == NaoRecoveryAction::stand_up_from_front);
  assert(safety.recovering() && safety.alarm());
  assert(safety.next_action(true) == NaoRecoveryAction::none);  // One at a time.
  run(face_down, 3700.0);
  safety.on_stand_up_finished();
  run(upright, 2000.0);
  assert(safety.take_recovered_event());
  assert(!safety.take_recovered_event());
  assert(safety.recoveries() == 1 && safety.resets() == 0);

  // Repeated face-down failures escalate to a supervisor reset.
  run(face_down, 2100.0);
  assert(safety.next_action(true) == NaoRecoveryAction::stand_up_from_front);
  run(face_down, 3700.0);
  safety.on_stand_up_finished();
  run(face_down, 1500.0);  // Settling grace: no action yet.
  assert(safety.next_action(true) == NaoRecoveryAction::none);
  run(face_down, 2100.0);
  assert(safety.next_action(true) == NaoRecoveryAction::reset_to_home);
  safety.on_reset();
  assert(safety.resets() == 1 && !safety.body_ready());

  // Back falls go straight to a reset, which is rate-limited with back-off.
  run(face_up, 2100.0);
  assert(safety.fallen() && safety.kind() == NaoFallKind::face_up);
  assert(safety.next_action(true) == NaoRecoveryAction::none);  // 3 s post-reset grace.
  assert(!safety.take_reset_deferred());
  run(face_up, 1000.0);
  assert(safety.next_action(true) == NaoRecoveryAction::none);  // < 15 s since reset.
  assert(safety.take_reset_deferred());
  run(face_up, 15000.0);
  assert(safety.next_action(true) == NaoRecoveryAction::reset_to_home);
  safety.on_reset();
  assert(safety.next_reset_allowed_ms() - t >= 29900.0);  // Doubled interval.
  run(left_side, 2100.0);
  assert(safety.next_action(false) == NaoRecoveryAction::none);
  run(left_side, 30000.0);
  assert(safety.next_action(false) == NaoRecoveryAction::reset_to_home);
  safety.on_reset();
  // A long upright spell clears the back-off; out-of-bounds can ask for a reset.
  run(upright, 31000.0);
  safety.request_reset();
  assert(safety.next_action(true) == NaoRecoveryAction::none);  // Still rate-limited.
  run(upright, 40000.0);
  assert(safety.next_action(true) == NaoRecoveryAction::reset_to_home);
  safety.on_reset();
  assert(safety.next_reset_allowed_ms() - t <= 15000.0 + 1e-6);
}

void test_nao_reset_place() {
  using nm_webots::NaoResetPlace;
  // A fall is righted where the NAO lies, so two NAOs sharing the play area
  // are never put back on a pad the other may be standing on, and a NAO that
  // walked into another habitat stays there; leaving the reset bounds (the
  // world's ground) or dropping through the floor goes home.
  assert(nm_webots::nao_reset_place(false) == NaoResetPlace::where_it_lies);
  assert(nm_webots::nao_reset_place(true) == NaoResetPlace::home_pad);
  // Row-major 3x3 orientations: yaw about +Z.
  for (const double yaw : {0.0, 1.0, -2.5, 3.14159}) {
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double orientation[9]{c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0};
    assert(std::fabs(nm_webots::nao_yaw_from_orientation(orientation) - yaw) < 1e-9);
  }
}

}  // namespace

// nao_proto_labels_v1: the committed label file is the network's own
// connectome_labels (250 senses, 40 joints, two 8x6 ON/OFF retinas).
void test_nao_led_drive() {
  const std::vector<std::string> labels{"HeadYaw", "Face/Led/Left.r", "Face/Led/Left.g",
                                        "Face/Led/Left.b", "Ears/Led/Left", "Chest/Led",
                                        "Face/Led/Left.x"};
  const std::map<std::string, std::string> kinds{
      {"Face/Led/Left", "rgb"}, {"Ears/Led/Left", "intensity"}, {"Chest/Led", "on_off"}};
  nm_webots::NaoLedDrive drive;
  const auto claimed = drive.configure(labels, kinds);
  assert((claimed == std::vector<bool>{false, true, true, true, true, true, false}));
  assert(drive.size() == 3);
  assert(drive.led(0).name == "Face/Led/Left" && drive.led(0).kind == nm_webots::NaoLedKind::rgb);
  assert((drive.led(0).channel == std::array<int, 3>{1, 2, 3}));

  // Silent channels: dark.
  for (std::size_t i = 0; i < drive.size(); ++i)
    assert(drive.value(i, 0.0) == 0);
  // Spikes on red and blue light the eye magenta, in proportion to the trace.
  for (int k = 0; k < 3; ++k) {
    drive.observe(1, 0.0);
    drive.observe(3, 0.0);
  }
  drive.observe(0, 0.0);  // A motor channel does not touch the LEDs.
  assert(drive.value(0, 0.0) == 0xff00ff);
  const int faded = drive.value(0, 600.0);  // One time constant later.
  assert(((faded >> 16) & 0xff) == 94 && ((faded >> 8) & 0xff) == 0 && (faded & 0xff) == 94);
  // Intensity LED: one spike is a third of full brightness.
  drive.observe(4, 0.0);
  assert(drive.value(1, 0.0) == 85);
  // On/off LED lights only above half.
  drive.observe(5, 0.0);
  assert(drive.value(2, 0.0) == 0);
  drive.observe(5, 0.0);
  assert(drive.value(2, 0.0) == 1);
  // Paused (the brain answers Gail): dark and deaf until resumed.
  drive.set_paused(true);
  drive.observe(1, 10.0);
  for (std::size_t i = 0; i < drive.size(); ++i)
    assert(drive.value(i, 10.0) == 0);
  drive.set_paused(false);
  drive.observe(1, 20.0);
  assert(drive.value(0, 20.0) == 0x550000);
}

void test_nao_label_contract() {
  std::ifstream file("../../configs/nao_connectome_labels.json");
  assert(file);
  const auto set = nm_webots::parse_nao_label_set(nlohmann::json::parse(file));
  // The NAO+ network: 250 DeviceMapper channels plus the inertial unit, the
  // 10 touch pads and 140 hearing channels; 40 motors, 17 LED channels and 8
  // vocal muscles.
  assert(set.sensory.size() == 403);
  assert(set.outputs.size() == 65);
  assert(set.source_sha256.size() == 64);
  assert(set.cameras.size() == 2);
  for (const auto &camera : set.cameras) {
    assert(camera.camera == "CameraBottom" || camera.camera == "CameraTop");
    assert(camera.cols == 8 && camera.rows == 6);
  }
  std::size_t events = 0;
  for (const auto &label : set.sensory)
    events += nm_webots::nao_label_is_event(label) ? 1 : 0;
  // Retina ON/OFF cells, four foot bumpers, ten touch pads, 64 sound onsets.
  assert(events == 2 * 96 + 4 + 10 + 64);
  assert(set.sensory.front() == "CameraBottom.on.r00c00");
  assert(set.sensory[249] == "gyro.z");
  assert(set.sensory[252] == "inertial unit.yaw");
  assert(set.sensory[253] == "ChestBoard/Button");
  assert(set.sensory[263] == "Microphone/FrontLeft/erb00.sustained");
  assert(set.sensory.back() == "Hearing/ILD/high.rear_louder");
  assert(set.outputs.front() == "HeadPitch");
  assert(set.outputs[39] == "RWristYaw");
  assert(set.outputs[40] == "ChestBoard/Led.r");
  assert(set.outputs[56] == "RFoot/Led.b");
  assert(set.outputs[57] == "Voice/Respiration/Expiration");
  assert(set.outputs.back() == "Voice/Lips/Rounding");
  assert(set.hearing.present && set.hearing.centres_hz.size() == 16);
  assert(near(set.hearing.sample_rate_hz, 16000.0));
  assert(set.hearing.microphones.size() == 4);
  assert(set.hearing.microphones[0].name == "Microphone/FrontLeft");
  const auto centres = nm_webots::nao_hearing_band_centres(16, 100.0, 7000.0);
  for (std::size_t b = 0; b < centres.size(); ++b)
    assert(near(set.hearing.centres_hz[b], centres[b], 1e-3));  // Generator and encoder agree.
  assert(set.voice.present && set.voice.speakers.size() == 2);
  // Every hearing label is one the encoder recognises.
  nm_webots::NaoHearing hearing;
  nm_webots::NaoHearingConfig hearing_config;
  hearing_config.centres_hz = set.hearing.centres_hz;
  hearing.configure(hearing_config, set.hearing.microphones, set.sensory);
  assert(hearing.names().size() == 140);
  assert(nm_webots::nao_label_is_event("Head/Touch/Middle"));
  assert(nm_webots::nao_label_is_event("ChestBoard/Button"));
  assert(nm_webots::nao_label_is_event("Microphone/RearLeft/erb04.onset"));
  assert(!nm_webots::nao_label_is_event("Microphone/RearLeft/erb04.sustained"));
  assert(!nm_webots::nao_label_is_event("Hearing/ITD/low.left_leads"));
  assert(set.led_drive.size() == 7);
  assert(set.led_drive.at("Ears/Led/Left") == "intensity");
  assert(set.led_drive.at("Face/Led/Right") == "rgb");

  std::string unit;
  assert(nm_webots::nao_inertial_axis("inertial unit.pitch", &unit) == 1 && unit == "inertial unit");
  assert(nm_webots::nao_inertial_axis("gyro.x") == -1);
  assert(near(nm_webots::nao_angle_unit(0.0), 0.5f));
  assert(near(nm_webots::nao_angle_unit(1.5707963), 0.75f));  // Upright roll (mount offset).
  assert(nm_webots::nao_angle_unit(-10.0) == 0.0f);
  assert(std::isnan(nm_webots::nao_angle_unit(std::nan(""))));

  nm_webots::NaoCameraCell cell;
  assert(nm_webots::parse_nao_camera_cell("CameraTop.off.r05c07", cell));
  assert(cell.camera == "CameraTop" && !cell.on && cell.row == 5 && cell.col == 7);
  assert(!nm_webots::parse_nao_camera_cell("LFsr.x", cell));
  assert(!nm_webots::parse_nao_camera_cell("CameraTop.on.rxxc01", cell));
  assert(nm_webots::nao_label_is_event("RFoot/Bumper/Left"));
  assert(!nm_webots::nao_label_is_event("Sonar/Left"));

  // An incomplete retina, a repeated label or a missing list is refused.
  bool refused = false;
  try {
    nm_webots::parse_nao_label_set(nlohmann::json{
        {"sensory_nodes", {"CameraTop.on.r00c00", "CameraTop.on.r00c01"}},
        {"output_nodes", {"HeadYaw"}}});
  } catch (const std::runtime_error &) {
    refused = true;
  }
  assert(refused);
  refused = false;
  try {
    nm_webots::parse_nao_label_set(
        nlohmann::json{{"sensory_nodes", {"gyro.x", "gyro.x"}}, {"output_nodes", {"HeadYaw"}}});
  } catch (const std::runtime_error &) {
    refused = true;
  }
  assert(refused);
  // Hearing labels need the hearing block; vocal labels must name a muscle.
  for (const auto &document :
       {nlohmann::json{{"sensory_nodes", {"Microphone/FrontLeft/erb00.onset"}},
                       {"output_nodes", {"HeadYaw"}}},
        nlohmann::json{{"sensory_nodes", {"gyro.x"}}, {"output_nodes", {"Voice/Larynx/Adduction"}}},
        nlohmann::json{{"sensory_nodes", {"gyro.x"}},
                       {"output_nodes", {"Voice/Larynx/Whistle"}},
                       {"voice", {{"speakers", {{{"name", "Speaker/Left"}, {"position", {0, 0.07, 0}}}}}}}}}) {
    refused = false;
    try {
      nm_webots::parse_nao_label_set(document);
    } catch (const std::runtime_error &) {
      refused = true;
    }
    assert(refused);
  }

  // Labels map by name; a label the body lacks stays silent, never remapped.
  const std::vector<std::string> labels{"Sonar/Left", "HeadTouch/Front", "CameraTop.on.r00c00",
                                        "LFoot/Bumper/Left", "gyro.z"};
  const std::vector<std::string> provided{"gyro.z", "CameraTop.on.r00c00", "Sonar/Left",
                                          "LFoot/Bumper/Left"};
  const auto plan = nm_webots::plan_nao_labels(labels, provided);
  assert((plan.source_index == std::vector<int>{2, -1, 1, 3, 0}));
  assert((plan.missing == std::vector<std::string>{"HeadTouch/Front"}));

  nm_webots::NaoLabelFrame frame;
  frame.configure(labels, plan.source_index);
  assert(!frame.is_event(0) && !frame.is_event(1) && frame.is_event(2) && frame.is_event(3));
  // Step 1: a retinal ON event and a bumper tap; gyro.z reads NaN (disabled axis).
  const std::vector<bool> unreadable{false, false, false, false, true};
  frame.observe({1.0f, 1.0f, 0.8f, 1.0f}, &unreadable);
  // Step 2: the events are over, the sonar level changes.
  frame.observe({1.0f, 0.0f, 0.3f, 0.0f}, &unreadable);
  auto sample = frame.take();
  assert(near(sample[0], 0.3f));  // Level: latest value.
  assert(sample[1] == 0.0f);       // Missing device: silent.
  assert(sample[2] == 1.0f);       // Event held until the frame is taken.
  assert(sample[3] == 1.0f);
  assert(sample[4] == 0.0f);       // Unreadable axis: silent, not the encoder's NaN->1.
  frame.observe({std::nanf(""), 0.0f, 0.3f, 0.0f}, &unreadable);
  sample = frame.take();
  assert(sample[2] == 0.0f && sample[3] == 0.0f);  // Held events were cleared.
  assert(sample[4] == 0.0f);                        // A NaN reading never spikes.
}

// NAO+ microphones (head-slot frame, Aldebaran V5/V6 positions).
std::vector<nm_webots::NaoMicrophone> naoplus_microphones() {
  return {{"Microphone/FrontLeft", {0.0206, 0.0309, 0.04507}},
          {"Microphone/FrontRight", {0.0206, -0.0309, 0.04507}},
          {"Microphone/RearLeft", {-0.0215, 0.0558, 0.02387}},
          {"Microphone/RearRight", {-0.0215, -0.0558, 0.02387}}};
}

std::vector<std::string> naoplus_hearing_labels(std::size_t bands) {
  std::vector<std::string> labels;
  for (const auto &mic : naoplus_microphones())
    for (std::size_t b = 0; b < bands; ++b) {
      std::ostringstream band;
      band << std::setw(2) << std::setfill('0') << b;
      labels.push_back(mic.name + "/erb" + band.str() + ".sustained");
      labels.push_back(mic.name + "/erb" + band.str() + ".onset");
    }
  for (const char *group : {"low", "mid"})
    for (const char *dir : {"left", "right", "front", "rear"})
      labels.push_back(std::string("Hearing/ITD/") + group + "." + dir + "_leads");
  for (const char *dir : {"left", "right", "front", "rear"})
    labels.push_back(std::string("Hearing/ILD/high.") + dir + "_louder");
  return labels;
}

struct HearingRig {
  nm_webots::NaoHearing hearing;
  std::vector<std::string> labels = naoplus_hearing_labels(16);
  std::vector<float> values;
  double fs = 16000.0;
  std::size_t t = 0;  // samples fed so far

  HearingRig() {
    nm_webots::NaoHearingConfig config;
    config.centres_hz = nm_webots::nao_hearing_band_centres(16, 100.0, 7000.0);
    hearing.configure(config, naoplus_microphones(), labels);
    values.assign(hearing.names().size(), 0.0f);
  }

  // Feed `ms` of sound: signal(mic, t_seconds), one 8 ms block at a time.
  template <typename Signal>
  void feed(double ms, Signal signal) {
    const std::size_t blocks = static_cast<std::size_t>(ms / 8.0);
    std::vector<std::vector<float>> pcm(4, std::vector<float>(128));
    for (std::size_t block = 0; block < blocks; ++block) {
      for (std::size_t m = 0; m < 4; ++m)
        for (std::size_t s = 0; s < 128; ++s)
          pcm[m][s] = static_cast<float>(signal(m, static_cast<double>(t + s) / fs));
      t += 128;
      hearing.process({pcm[0].data(), pcm[1].data(), pcm[2].data(), pcm[3].data()}, 128);
      hearing.take_step_values(values.data());
    }
  }

  float value(const std::string &label) const {
    const auto &names = hearing.names();
    const auto found = std::find(names.begin(), names.end(), label);
    assert(found != names.end());
    return values[static_cast<std::size_t>(found - names.begin())];
  }
};

void test_nao_hearing() {
  const auto centres = nm_webots::nao_hearing_band_centres(16, 100.0, 7000.0);
  assert(centres.size() == 16 && near(centres.front(), 100.0, 1e-9) && near(centres.back(), 7000.0, 1e-6));
  for (std::size_t b = 1; b < centres.size(); ++b)  // Equal steps on the ERB-rate scale.
    assert(near(nm_webots::nao_erb_rate(centres[b]) - nm_webots::nao_erb_rate(centres[b - 1]),
                nm_webots::nao_erb_rate(centres[1]) - nm_webots::nao_erb_rate(centres[0]), 1e-9));

  // A tone at a band centre: that band reads the tone's level, distant bands
  // stay near the floor; the sustained channel maps dB FS onto [0, 1].
  constexpr double kPi = 3.14159265358979323846;
  HearingRig tone;
  const double fc = centres[7];
  tone.feed(400.0, [&](std::size_t, double t) { return 0.1 * std::sin(2.0 * kPi * fc * t); });
  const double expected_db = 20.0 * std::log10(0.1 / std::sqrt(2.0));
  assert(std::fabs(tone.hearing.level_db(0, 7) - expected_db) < 1.0);
  assert(tone.hearing.level_db(0, 0) < expected_db - 30.0);
  assert(tone.hearing.level_db(0, 15) < expected_db - 30.0);
  for (std::size_t b = 0; b < 16; ++b)
    assert(tone.hearing.level_db(0, b) <= tone.hearing.level_db(0, 7) + 1e-9);
  assert(near(tone.value("Microphone/FrontLeft/erb07.sustained"), (expected_db + 70.0) / 60.0, 0.02));
  assert(tone.value("Microphone/FrontLeft/erb07.onset") < 0.05);  // Steady: adapted.

  // Onset: silence, then a tone; the onset fires in the first block and fades.
  HearingRig onset;
  onset.feed(200.0, [](std::size_t, double) { return 0.0; });
  assert(onset.value("Microphone/RearRight/erb07.onset") == 0.0f);
  onset.feed(16.0, [&](std::size_t, double t) { return 0.1 * std::sin(2.0 * kPi * fc * t); });
  assert(onset.value("Microphone/RearRight/erb07.onset") > 0.9f);
  onset.feed(400.0, [&](std::size_t, double t) { return 0.1 * std::sin(2.0 * kPi * fc * t); });
  assert(onset.value("Microphone/RearRight/erb07.onset") < 0.05f);

  // ITD: a low sound reaching the left microphones two samples (125 us)
  // before the right ones reads as left-leading, not right; front and rear
  // microphones hear it at the same time.
  const auto low = [&](double t) {
    return 0.05 * (std::sin(2.0 * kPi * centres[1] * t) + std::sin(2.0 * kPi * centres[2] * t) +
                   std::sin(2.0 * kPi * centres[3] * t));
  };
  HearingRig itd;
  itd.feed(400.0, [&](std::size_t m, double t) {
    const bool right = m == 1 || m == 3;
    return low(right ? t - 2.0 / 16000.0 : t);
  });
  assert(itd.value("Hearing/ITD/low.left_leads") > 0.3f);
  assert(itd.value("Hearing/ITD/low.right_leads") == 0.0f);
  assert(itd.value("Hearing/ITD/low.front_leads") < 0.05f && itd.value("Hearing/ITD/low.rear_leads") < 0.05f);
  // The mid bands hear the 381 Hz component on their skirts: same side.
  assert(itd.value("Hearing/ITD/mid.right_leads") == 0.0f);
  // The same sound from the right flips the code.
  HearingRig itd_right;
  itd_right.feed(400.0, [&](std::size_t m, double t) {
    const bool left = m == 0 || m == 2;
    return low(left ? t - 2.0 / 16000.0 : t);
  });
  assert(itd_right.value("Hearing/ITD/low.right_leads") > 0.3f);
  assert(itd_right.value("Hearing/ITD/low.left_leads") == 0.0f);

  // ILD: a high tone 10 dB louder at the left microphones.
  HearingRig ild;
  ild.feed(400.0, [&](std::size_t m, double t) {
    const double gain = (m == 0 || m == 2) ? 1.0 : std::pow(10.0, -10.0 / 20.0);
    return 0.1 * gain * std::sin(2.0 * kPi * centres[12] * t);
  });
  assert(ild.value("Hearing/ILD/high.left_louder") > 0.8f);
  assert(ild.value("Hearing/ILD/high.right_louder") == 0.0f);
  assert(ild.value("Hearing/ILD/high.front_louder") < 0.05f);
  // Silence carries no direction.
  HearingRig quiet;
  quiet.feed(200.0, [](std::size_t, double) { return 0.0; });
  for (std::size_t c = 128; c < 140; ++c)
    assert(quiet.values[c] == 0.0f);
}

void test_nao_voice() {
  using nm_webots::NaoVoiceMuscle;
  std::array<double, nm_webots::kNaoVoiceMuscles> rest{};
  const auto quiet = nm_webots::nao_voice_params(rest);
  assert(quiet.pressure == 0.0 && quiet.voicing == 0.0);
  auto tense = rest;
  tense[nm_webots::kCricothyroid] = 1.0;
  auto slack = rest;
  slack[nm_webots::kThyroarytenoid] = 1.0;
  assert(nm_webots::nao_voice_params(tense).f0_hz > 1.9 * quiet.f0_hz);
  assert(nm_webots::nao_voice_params(slack).f0_hz < 0.55 * quiet.f0_hz);
  auto open = rest;
  open[nm_webots::kJawOpening] = 1.0;
  assert(nm_webots::nao_voice_params(open).formant_hz[0] > quiet.formant_hz[0] + 500.0);
  // Formants stay ordered and in range for any muscle state.
  std::uint64_t seed = 7;
  for (int trial = 0; trial < 2000; ++trial) {
    std::array<double, nm_webots::kNaoVoiceMuscles> a{};
    for (auto &value : a) {
      seed = seed * 6364136223846793005ULL + 1442695040888963407ULL;
      value = static_cast<double>(seed >> 11) * (1.0 / 9007199254740992.0);
    }
    const auto p = nm_webots::nao_voice_params(a);
    assert(p.formant_hz[0] >= 250.0 && p.formant_hz[0] <= 1100.0);
    assert(p.formant_hz[1] >= p.formant_hz[0] + 150.0 - 1e-9 && p.formant_hz[1] <= 3000.0);
    assert(p.formant_hz[2] >= p.formant_hz[1] + 200.0 - 1e-9 && p.formant_hz[2] <= 3600.0);
    assert(p.f0_hz >= 120.0 && p.f0_hz <= 720.0);
    assert(p.voicing >= 0.0 && p.voicing <= 1.0);
  }

  // The drive claims exactly the vocal muscle labels; spikes raise a muscle's
  // activation, which decays; a mirror hold silences and clears it.
  const std::vector<std::string> labels{"HeadYaw", "Voice/Larynx/Adduction", "Face/Led/Left.r",
                                        "Voice/Respiration/Expiration", "Voice/Lips/Rounding"};
  nm_webots::NaoVoiceDrive drive;
  const auto claimed = drive.configure(labels);
  assert((claimed == std::vector<bool>{false, true, false, true, true}));
  assert(drive.muscles() == 3 && drive.is_voice_channel(1) && !drive.is_voice_channel(0));
  drive.observe(0, 0.0);  // Not a vocal channel: ignored.
  drive.observe(1, 0.0);
  drive.observe(1, 0.0);
  auto a = drive.activation(0.0);
  assert(near(a[nm_webots::kAdduction], 2.0 / 3.0));
  assert(a[nm_webots::kExpiration] == 0.0);
  a = drive.activation(250.0);
  assert(near(a[nm_webots::kAdduction], 2.0 / 3.0 * std::exp(-1.0), 1e-9));
  for (int i = 0; i < 10; ++i)
    drive.observe(3, 300.0);
  assert(near(drive.activation(300.0)[nm_webots::kExpiration], 1.0));  // Capped.
  drive.set_paused(true);
  assert(drive.activation(300.0)[nm_webots::kExpiration] == 0.0);
  drive.observe(3, 310.0);
  assert(drive.activation(310.0)[nm_webots::kExpiration] == 0.0);
  drive.set_paused(false);

  // Babbling: random spikes on the vocal muscles make sound; no breath, none.
  const auto rms = [](const std::vector<float> &x) {
    double e = 0.0;
    for (float v : x)
      e += static_cast<double>(v) * v;
    return std::sqrt(e / static_cast<double>(x.size()));
  };
  nm_webots::NaoVoiceDrive babble_drive;
  std::vector<std::string> all;
  for (const char *muscle : nm_webots::nao_voice_muscle_labels())
    all.emplace_back(muscle);
  babble_drive.configure(all);
  nm_webots::NaoVoiceSynth synth(16000.0);
  std::vector<float> sound, block(128);
  for (int step = 0; step < 250; ++step) {  // 2 s of 8 ms steps
    const double now = step * 8.0;
    for (std::size_t m = 0; m < all.size(); ++m) {
      seed = seed * 6364136223846793005ULL + 1442695040888963407ULL;
      if ((seed >> 40) % 100 < (m < 2 ? 12u : 6u))
        babble_drive.observe(m, now);
    }
    synth.render(nm_webots::nao_voice_params(babble_drive.activation(now)), block.data(), block.size());
    sound.insert(sound.end(), block.begin(), block.end());
  }
  assert(rms(sound) > 0.02);
  assert(std::all_of(sound.begin(), sound.end(), [](float v) { return std::isfinite(v) && std::fabs(v) <= 1.0f; }));
  nm_webots::NaoVoiceSynth mute(16000.0);
  std::vector<float> silence(1600);
  mute.render(nm_webots::nao_voice_params(rest), silence.data(), silence.size());
  assert(rms(silence) < 1e-4);

  // The robot hears itself: a voiced vowel (f0 near 300 Hz) through the stub
  // room lifts the bands of its harmonics at every microphone, not the band
  // below f0 or the top band, and the onset fires.
  auto vowel = rest;
  vowel[nm_webots::kExpiration] = 0.8;
  vowel[nm_webots::kAdduction] = 1.0;
  vowel[nm_webots::kJawOpening] = 0.6;
  nm_webots::NaoSelfHearingStub room;
  room.configure(naoplus_microphones(), {{"Speaker/Left", {0.0, 0.07, 0.0015}}, {"Speaker/Right", {0.0, -0.07, 0.0015}}},
                 16000.0);
  HearingRig self;
  nm_webots::NaoVoiceSynth voice(16000.0);
  std::vector<std::vector<float>> mics;
  float onset_peak = 0.0f;
  for (int step = 0; step < 50; ++step) {
    voice.render(nm_webots::nao_voice_params(step < 10 ? rest : vowel), block.data(), block.size());
    room.render(block.data(), block.size(), mics);
    self.hearing.process({mics[0].data(), mics[1].data(), mics[2].data(), mics[3].data()}, block.size());
    self.hearing.take_step_values(self.values.data());
    onset_peak = std::max(onset_peak, self.value("Microphone/FrontLeft/erb04.onset"));
  }
  for (const char *mic : {"FrontLeft", "FrontRight", "RearLeft", "RearRight"}) {
    const std::string name = std::string("Microphone/") + mic;
    assert(self.value(name + "/erb04.sustained") > 0.25f);  // 381 Hz
    assert(self.value(name + "/erb06.sustained") > 0.25f);  // 692 Hz, near F1
    assert(self.value(name + "/erb00.sustained") == 0.0f);  // 100 Hz, below f0
    assert(self.value(name + "/erb15.sustained") == 0.0f);  // 7 kHz
  }
  assert(onset_peak > 0.9f);
}

// A filter ringing down in silence must never reach subnormal numbers (each
// read of one costs an x86 microcode assist; see kNaoAudioTiny); silence and
// subnormal input still read as zero, and sound still comes through.
void test_nao_hearing_no_subnormals() {
  constexpr double kPi = 3.14159265358979323846;
  HearingRig rig;
  rig.feed(200.0, [&](std::size_t m, double t) { return (0.3 + 0.1 * m) * std::sin(2.0 * kPi * 440.0 * t); });
  assert(*std::max_element(rig.values.begin(), rig.values.end()) > 0.5f);
  bool flushed_to_zero = false;
  // Six seconds of silence take every band's states through the range where
  // they would turn subnormal (the 100 Hz band's after about 3.3 s).
  for (int block = 0; block < 750; ++block) {
    rig.feed(8.0, [](std::size_t, double) { return 0.0; });
    assert(!rig.hearing.has_subnormal_state());
    // level_db() adds 1e-15 to the power: -150 dB is a power of exactly zero.
    flushed_to_zero = flushed_to_zero || rig.hearing.level_db(0, 0) < -149.999;
  }
  assert(flushed_to_zero);
  for (float v : rig.values)
    assert(v == 0.0f);
  // Subnormal input reads as silence.
  rig.feed(80.0, [](std::size_t, double) { return 1e-40; });
  assert(!rig.hearing.has_subnormal_state());
  for (float v : rig.values)
    assert(v == 0.0f);
  // Sound comes back through the flushed filters as before.
  rig.feed(200.0, [&](std::size_t, double t) { return 0.5 * std::sin(2.0 * kPi * 1000.0 * t); });
  float loudest = 0.0f;
  for (float v : rig.values)
    loudest = std::max(loudest, v);
  assert(loudest > 0.5f);
}

void test_nao_audio_path() {
  // int16 little-endian, full scale 32767; float32 as is.
  const unsigned char s16[] = {0xFF, 0x7F, 0x01, 0x80, 0x00, 0x00, 0x00, 0x40};
  std::vector<float> out;
  assert(nm_webots::nao_pcm_to_float(s16, sizeof(s16), nm_webots::NaoPcmFormat::int16, out) == 4);
  assert(near(out[0], 1.0) && near(out[1], -1.0) && out[2] == 0.0f && near(out[3], 16384.0 / 32767.0));
  const float f32[] = {0.25f, -0.5f};
  out.clear();
  assert(nm_webots::nao_pcm_to_float(f32, sizeof(f32), nm_webots::NaoPcmFormat::float32, out) == 2);
  assert(out[0] == 0.25f && out[1] == -0.5f);
  nm_webots::NaoPcmFormat format;
  assert(nm_webots::parse_nao_pcm_format("float32", format) && format == nm_webots::NaoPcmFormat::float32);
  assert(!nm_webots::parse_nao_pcm_format("mp3", format));

  // 48 kHz to 16 kHz: a 1 kHz tone passes, a 20 kHz tone (which would alias
  // to 4 kHz) is removed.
  constexpr double kPi = 3.14159265358979323846;
  const auto through = [&](double hz) {
    nm_webots::NaoDecimator decimator;
    decimator.configure(3, 48000.0);
    std::vector<float> in(48000), kept;
    for (std::size_t i = 0; i < in.size(); ++i)
      in[i] = static_cast<float>(std::sin(2.0 * kPi * hz * i / 48000.0));
    decimator.process(in.data(), in.size(), kept);
    assert(kept.size() == 16000);
    double e = 0.0;
    for (std::size_t i = 4000; i < kept.size(); ++i)
      e += static_cast<double>(kept[i]) * kept[i];
    return std::sqrt(e / static_cast<double>(kept.size() - 4000));
  };
  assert(std::fabs(through(1000.0) - std::sqrt(0.5)) < 0.02);
  assert(through(20000.0) < 0.01 * std::sqrt(0.5));

  // A subnormal float32 sample reads as zero; ringing down after a burst, the
  // decimator never hands on a subnormal sample (see kNaoAudioTiny).
  const float tiny[] = {1e-40f, -1e-41f, 1e-30f};
  out.clear();
  assert(nm_webots::nao_pcm_to_float(tiny, sizeof(tiny), nm_webots::NaoPcmFormat::float32, out) == 3);
  assert(out[0] == 0.0f && out[1] == 0.0f && out[2] == 1e-30f);
  {
    nm_webots::NaoDecimator decimator;
    decimator.configure(3, 48000.0);
    std::vector<float> in(48000 * 3, 0.0f), kept;
    for (std::size_t i = 0; i < 480; ++i)
      in[i] = static_cast<float>(std::sin(2.0 * kPi * 1000.0 * i / 48000.0));
    decimator.process(in.data(), in.size(), kept);
    for (float v : kept)
      assert(std::fpclassify(v) != FP_SUBNORMAL);
    assert(kept.back() == 0.0f);
  }

  // The stub room delays each path by distance / c and scales it by 1 / d.
  nm_webots::NaoSelfHearingStub room;
  room.configure({{"Microphone/Near", {0.0, 0.0, 0.0}}, {"Microphone/Far", {0.343, 0.0, 0.0}}},
                 {{"Speaker", {0.0, 0.0, 0.0}}}, 16000.0, -200.0);
  std::vector<float> click(32, 0.0f);
  click[0] = 1.0f;
  std::vector<std::vector<float>> mics;
  room.render(click.data(), click.size(), mics);
  assert(near(mics[0][0], 0.0178 / 0.02, 1e-4));  // Near field clamped at 2 cm.
  // 0.343 m is 1 ms, 16 samples, later.
  assert(near(mics[1][16], 0.0178 / 0.343, 1e-4));
  assert(std::fabs(mics[1][15]) < 1e-9 && std::fabs(mics[1][17]) < 1e-9);
}

// nao_proto_joints_v1: each joint's output is one agonist muscle.
void test_nao_joint_drive() {
  const auto &stand = nm_webots::nao_stand_pose();
  std::vector<nm_webots::NaoJointSpec> specs;
  for (const auto &joint : stand)
    specs.push_back({joint.joint, true, joint.position, joint.min_position, joint.max_position});
  specs.push_back({"LPhalanx1", true, 0.0, 0.0, 1.0});
  specs.push_back({"HeadTouchless", false, 0.0, 0.0, 0.0});
  nm_webots::NaoJointDrive drive;
  drive.configure(specs);
  const auto find = [&](const std::string &label) {
    for (std::size_t i = 0; i < drive.size(); ++i)
      if (drive.channel(i).label == label)
        return i;
    assert(false);
    return std::size_t{0};
  };
  // Direction: towards the larger free range from the standing pose.
  assert(drive.channel(find("LShoulderPitch")).direction < 0);  // Flex the arm forward.
  assert(drive.channel(find("LShoulderRoll")).direction > 0);
  assert(drive.channel(find("RShoulderRoll")).direction < 0);   // Mirrored.
  assert(drive.channel(find("LElbowRoll")).direction > 0);
  assert(drive.channel(find("RElbowRoll")).direction < 0);
  assert(drive.channel(find("LHipPitch")).direction < 0);       // Flex the hip.
  assert(drive.channel(find("LKneePitch")).direction < 0);      // Extend the knee.
  assert(drive.channel(find("HeadYaw")).direction > 0);
  assert(drive.channel(find("LWristYaw")).direction > 0);
  assert(drive.channel(find("RWristYaw")).direction < 0);       // Symmetric range: mirrored.
  // Conservative legs, a free hand.
  assert(near(drive.channel(find("LKneePitch")).max_excursion, 0.10));
  assert(near(drive.channel(find("LPhalanx1")).max_excursion, 0.96, 1e-9));
  assert(!drive.channel(find("HeadTouchless")).present);

  // A silent network leaves every joint at rest.
  for (std::size_t i = 0; i < drive.size(); ++i)
    assert(near(drive.target(i, 5000.0), drive.channel(i).rest));
  // Spikes move the joint in its muscle's direction, bounded, then it relaxes.
  const std::size_t shoulder = find("LShoulderPitch");
  for (int spike = 0; spike < 5; ++spike)
    drive.observe(shoulder, 1000.0);
  assert(near(drive.target(shoulder, 1000.0),
              drive.channel(shoulder).rest - drive.channel(shoulder).max_excursion));
  const double later = drive.target(shoulder, 2000.0);
  assert(later > drive.target(shoulder, 1000.0) && later < drive.channel(shoulder).rest);
  assert(near(drive.target(shoulder, 20000.0), drive.channel(shoulder).rest, 1e-6));
  // Absent joints ignore spikes; a pause drops the drive.
  drive.observe(find("HeadTouchless"), 3000.0);
  assert(drive.trace(find("HeadTouchless"), 3000.0) == 0.0);
  drive.observe(shoulder, 3000.0);
  drive.set_paused(true);
  assert(drive.trace(shoulder, 3000.0) == 0.0);
  drive.observe(shoulder, 3100.0);
  assert(drive.trace(shoulder, 3100.0) == 0.0);
  drive.set_paused(false);
  drive.observe(shoulder, 3200.0);
  assert(drive.active_channels(3200.0) == 1);
}

void test_camera_sampling() {
  using nm_webots::camera_sample_period_ms;
  using nm_webots::parse_camera_period_ms;
  // Unset or short periods keep the physics step.
  assert(camera_sample_period_ms(8, 0) == 8);
  assert(camera_sample_period_ms(8, 5) == 8);
  assert(camera_sample_period_ms(8, 8) == 8);
  // Longer periods round up to whole physics steps.
  assert(camera_sample_period_ms(8, 64) == 64);
  assert(camera_sample_period_ms(8, 60) == 64);
  assert(camera_sample_period_ms(8, 65) == 72);
  assert(camera_sample_period_ms(0, 10) == 10);
  assert(parse_camera_period_ms(nullptr) == 0);
  assert(parse_camera_period_ms("") == 0);
  assert(parse_camera_period_ms("64") == 64);
  assert(parse_camera_period_ms("-4") == 0);
  assert(parse_camera_period_ms("64ms") == 0);
  assert(parse_camera_period_ms("99999") == 0);
}

// ---------------------------------------------------------------------------------------
// DrosophilaMelanogaster muscle layer (M2): tables, label contract, muscles, wings.
namespace flyt = nm_webots::fly;

namespace {

int g_fly_checks = 0;
#define FLY_CHECK(cond) \
  do {                  \
    assert(cond);       \
    ++g_fly_checks;     \
  } while (0)

std::vector<std::vector<std::string>> read_csv(const std::string &path) {
  std::ifstream in(path);
  std::vector<std::vector<std::string>> rows;
  std::string line;
  while (std::getline(in, line)) {
    std::vector<std::string> row(1);
    bool quoted = false;
    for (std::size_t i = 0; i < line.size(); ++i) {
      const char c = line[i];
      if (c == '"') {
        if (quoted && i + 1 < line.size() && line[i + 1] == '"') {
          row.back().push_back('"');
          ++i;
        } else {
          quoted = !quoted;
        }
      } else if (c == ',' && !quoted) {
        row.emplace_back();
      } else if (c != '\r') {
        row.back().push_back(c);
      }
    }
    rows.push_back(row);
  }
  return rows;
}

int find_mn_row(const char *idx) {
  for (int r = 0; r < flyt::kMnCsvRows; ++r)
    if (std::string(flyt::kMnCsv[r].idx) == idx)
      return r;
  return -1;
}

std::vector<std::string> mn_labels(std::initializer_list<const char *> idxs) {
  std::vector<std::string> out;
  for (const char *idx : idxs) {
    const int r = find_mn_row(idx);
    assert(r >= 0);
    out.push_back(flyt::kMnCsv[r].actuator);
  }
  return out;
}

std::vector<double> neutral_q() {
  std::vector<double> q(flyt::kDofCount);
  for (int i = 0; i < flyt::kDofCount; ++i)
    q[static_cast<std::size_t>(i)] = flyt::kDofs[i].neutral_rad;
  return q;
}

std::size_t dof(const std::string &motor) {
  const int i = flyt::dof_index(motor);
  assert(i >= 0);
  return static_cast<std::size_t>(i);
}

// Runs `steps` basic steps of 8 ms at the neutral pose (no motion) and returns the torques.
std::vector<double> leg_torque(flyt::FlyLegMuscles &legs, const std::vector<double> &excite,
                               int steps) {
  const std::vector<double> q = neutral_q(), qdot(flyt::kDofCount, 0.0);
  std::vector<double> tau(flyt::kDofCount, 0.0);
  for (int s = 0; s < steps; ++s) {
    std::fill(tau.begin(), tau.end(), 0.0);
    legs.step(excite, q.data(), qdot.data(), 8.0, tau.data());
  }
  return tau;
}

std::vector<double> leg_torque(const flyt::FlyMotorMap &map, const std::vector<double> &excite,
                               int steps) {
  flyt::FlyLegMuscles legs(map);
  return leg_torque(legs, excite, steps);
}

void test_fly_tables_match_sources() {
  // the compiled MN table is the CSV, row for row
  const auto csv = read_csv("fly_data/mn_joint_map.csv");
  FLY_CHECK(csv.size() == static_cast<std::size_t>(flyt::kMnCsvRows) + 1);
  const auto &head = csv[0];
  auto col = [&](const char *name) {
    const auto it = std::find(head.begin(), head.end(), name);
    assert(it != head.end());
    return static_cast<std::size_t>(it - head.begin());
  };
  for (int r = 0; r < flyt::kMnCsvRows; ++r) {
    const auto &row = csv[static_cast<std::size_t>(r) + 1];
    const auto &mn = flyt::kMnCsv[r];
    FLY_CHECK(row[col("idx")] == mn.idx);
    FLY_CHECK(row[col("actuator")] == mn.actuator);
    FLY_CHECK(row[col("cell_type_banc")] == mn.cell_type_banc);
    FLY_CHECK(row[col("side")] == mn.side);
    FLY_CHECK(row[col("body_part_effector")] == mn.body_part_effector);
    FLY_CHECK(row[col("peripheral_target")] == mn.peripheral_target);
    FLY_CHECK(row[col("command_direction")] == mn.command_direction);
  }
  // the compiled body tables are body_spec.json (generator output)
  std::ifstream in("../../protos/meshes/drosophila_melanogaster/body_spec.json");
  FLY_CHECK(in.good());
  const auto spec = nlohmann::json::parse(in);
  FLY_CHECK(near(spec["scale"].get<double>(), flyt::kBodyScale));
  FLY_CHECK(flyt::kJointZeroIsNeutral ==
            (spec["joint_zero"].get<std::string>().rfind("neutral", 0) == 0));
  std::vector<nlohmann::json> dofs;  // motor DOFs (the passive tarsal joints have no motor)
  for (const auto &d : spec["dofs"])
    if (!d["motor"].is_null())
      dofs.push_back(d);
  FLY_CHECK(dofs.size() == static_cast<std::size_t>(flyt::kDofCount));
  for (int i = 0; i < flyt::kDofCount; ++i) {
    const auto &d = dofs[static_cast<std::size_t>(i)];
    FLY_CHECK(d["motor"].get<std::string>() == flyt::kDofs[i].motor);
    FLY_CHECK(near(d["neutral_rad"].get<double>(), flyt::kDofs[i].neutral_rad, 1e-9));
    FLY_CHECK(near(d["min_rad"].get<double>(), flyt::kDofs[i].min_rad, 1e-9));
    FLY_CHECK(near(d["max_rad"].get<double>(), flyt::kDofs[i].max_rad, 1e-9));
    FLY_CHECK(d["kinematic"].get<bool>() == flyt::kDofs[i].kinematic);
    FLY_CHECK(near(flyt::joint_zero(i), flyt::kDofs[i].neutral_rad));
  }
  const auto &items = spec["muscles"]["items"];
  FLY_CHECK(items.size() == static_cast<std::size_t>(flyt::kMuscleCount));
  for (int m = 0; m < flyt::kMuscleCount; ++m) {
    const auto &it = items[static_cast<std::size_t>(m)];
    FLY_CHECK(it["name"].get<std::string>() == flyt::kMuscles[m].name);
    FLY_CHECK(near(it["peak_force_uN"].get<double>(), flyt::kMuscles[m].peak_force_uN, 1e-9));
  }
  // every leg-muscle map entry names muscles that exist
  for (const auto &entry : flyt::kLegMuscleMap)
    for (const char *muscle : entry.muscles)
      FLY_CHECK(!muscle || flyt::muscle_index(muscle) >= 0);
}

void test_fly_label_contract() {
  // every CSV MN resolves by its BANC root id, whatever else the label says
  for (int r = 0; r < flyt::kMnCsvRows; ++r) {
    const auto spec = flyt::resolve_label(flyt::kMnCsv[r].actuator);
    FLY_CHECK(spec.csv_row == r);
    FLY_CHECK(spec.root_id.size() == 18);
    const std::string effector = flyt::kMnCsv[r].body_part_effector;
    FLY_CHECK((effector == "wing") == (spec.effector == flyt::Effector::wing));
    FLY_CHECK((effector.find("_leg") != std::string::npos) ==
              (spec.effector == flyt::Effector::leg_muscle));
    // a renamed label with the same root id still finds the same row (never by index)
    const auto renamed = flyt::resolve_label("x_" + spec.root_id + "_renamed");
    FLY_CHECK(renamed.csv_row == r);
  }
  // descending neurons and unknown ids drive no muscle (D1)
  FLY_CHECK(flyt::resolve_label("dros_o_099_720575940000000000_DNp01").effector ==
            flyt::Effector::none);
  FLY_CHECK(flyt::resolve_label("dros_o_007_motor").effector == flyt::Effector::none);
  // flight and proboscis classes resolve by type token when no CSV row has the root id
  // (labels MN:<type>:<side>:<root>; wired, silent until M1c/M4)
  const auto b2 = flyt::resolve_label("MN:b2:R:720575940000000004");
  FLY_CHECK(b2.effector == flyt::Effector::wing && b2.side == "right" &&
            b2.flight_class == flyt::flight_class_index("b2"));
  const auto mn9 = flyt::resolve_label("MN:MN9:L:720575940000000002");
  FLY_CHECK(mn9.effector == flyt::Effector::proboscis);
  FLY_CHECK(std::string(flyt::kProboscisMuscles[static_cast<std::size_t>(mn9.proboscis_class)]
                            .joint) == "rostrum");
  const auto mn7 = flyt::resolve_label("MN:MN7:L:720575940000000003");
  FLY_CHECK(mn7.flags.find("PROBOSCIS_SOURCE_CONFLICT") != std::string::npos);
  FLY_CHECK(!flyt::kProboscisMuscles[static_cast<std::size_t>(flyt::proboscis_class_of("MN12V"))]
                 .in_banc);

  // the map counts effectors in output order
  std::vector<std::string> labels;
  for (int r = 0; r < flyt::kMnCsvRows; ++r)
    labels.push_back(flyt::kMnCsv[r].actuator);
  labels.push_back("dros_o_099_720575940000000000_DNp01");
  const auto map = flyt::FlyMotorMap::from_labels(labels);
  FLY_CHECK(map.outputs.size() == labels.size());
  FLY_CHECK(map.leg == 16 && map.wing == 5 && map.none == 1);

  // io_alignment output channels give the labels in channel order
  const auto doc = nlohmann::json::parse(
      R"({"output_channels":[{"channel_index":1,"actuator_name":"b"},)"
      R"({"channel_index":0,"actuator_name":"a"}]})");
  const auto parsed = flyt::parse_fly_output_labels(doc);
  FLY_CHECK(parsed.size() == 2 && parsed[0] == "a" && parsed[1] == "b");

  // spikes -> excitation: leaky trace, capped, decays to zero with no spikes
  flyt::FlySpikeDrive drive(2);
  std::vector<double> e;
  drive.excitation(0.0, e);
  FLY_CHECK(e.size() == 2 && e[0] == 0.0 && e[1] == 0.0);
  for (int k = 0; k < 10; ++k)
    drive.spike(0, 1.0 * k);
  drive.excitation(10.0, e);
  FLY_CHECK(e[0] > 0.98 && e[0] <= 1.0 && e[1] == 0.0);
  drive.excitation(10.0 + 5.0 * 600.0, e);
  FLY_CHECK(e[0] < 0.01);
}

void test_fly_body_selection() {
  using flyt::bio_body_selected;
  FLY_CHECK(bio_body_selected("", true, "DrosophilaMelanogaster"));
  FLY_CHECK(!bio_body_selected("legacy", true, "DrosophilaMelanogaster"));
  FLY_CHECK(!bio_body_selected("", false, "DrosophilaMelanogaster"));
  FLY_CHECK(bio_body_selected("bio", true, "DrosophilaTest"));
  // either sex of the new body
  FLY_CHECK(bio_body_selected("", true, "DrosophilaMelanogasterMale"));
  FLY_CHECK(!bio_body_selected("", false, "DrosophilaMelanogasterMale"));
  FLY_CHECK(flyt::fly_body_is_male("DrosophilaMelanogasterMale") &&
            !flyt::fly_body_is_male("DrosophilaMelanogaster") && !flyt::fly_body_is_male(""));
  // legacy fly PROTOs keep FlyEffectors
  for (const char *legacy : {"Drosophila", "BancDrosophila", "FruitFly", ""})
    FLY_CHECK(!bio_body_selected("", false, legacy) && !bio_body_selected("", true, legacy));
  FLY_CHECK(!flyt::aero_switch_on("0") && !flyt::aero_switch_on("off") &&
            !flyt::aero_switch_on("false"));
  FLY_CHECK(flyt::aero_switch_on("") && flyt::aero_switch_on("1"));
}

void test_fly_activation_and_hill() {
  // first-order activation with the real time constants stretched by sqrt(8) (D3)
  const double stretch = std::sqrt(8.0);
  FLY_CHECK(near(flyt::time_stretch(), stretch, 1e-12));
  for (const auto kin : {flyt::MnKinetics::fast, flyt::MnKinetics::slow}) {
    const auto k = flyt::activation_kinetics(kin);
    const int n = 1000;
    double a = 0.0, b = 1.0;
    for (int i = 0; i < n; ++i) {
      a = flyt::activation_step(a, 1.0, k.tau_act_ms * stretch / n, k);
      b = flyt::activation_step(b, 0.0, k.tau_deact_ms * stretch / n, k);
    }
    FLY_CHECK(near(a, 1.0 - std::exp(-1.0), 1e-9));
    FLY_CHECK(near(b, std::exp(-1.0), 1e-9));
  }
  FLY_CHECK(near(flyt::activation_kinetics(flyt::MnKinetics::fast).tau_act_ms,
                 8.5 / std::log(2.0), 1e-9));
  // Hill curves: peak at the optimal length, zero force at the ends, isometric FV = 1
  FLY_CHECK(near(flyt::force_length(1.0, 0.0, 2.0), 1.0));
  FLY_CHECK(flyt::force_length(0.0, 0.0, 2.0) <= 1e-12);
  FLY_CHECK(flyt::force_length(2.0, 0.0, 2.0) <= 1e-12);
  FLY_CHECK(near(flyt::force_velocity(0.0, 1.4), 1.0));
  FLY_CHECK(flyt::force_velocity(-0.5, 1.4) < 1.0 && flyt::force_velocity(0.5, 1.4) > 1.0);
}

void test_fly_leg_muscles() {
  // passive: no excitation, no torque on any joint (D15: no controller tone)
  {
    const auto map = flyt::FlyMotorMap::from_labels(mn_labels({"012", "037", "042", "040"}));
    const auto tau = leg_torque(map, std::vector<double>(4, 0.0), 50);
    FLY_CHECK(std::all_of(tau.begin(), tau.end(), [](double v) { return v == 0.0; }));
  }
  // FETi extends the FTi joint (the fti angle falls: r < 0 in the musculoskeletal model)
  // and acts on no other joint
  {
    const auto map = flyt::FlyMotorMap::from_labels(mn_labels({"012"}));
    const auto tau = leg_torque(map, {1.0}, 100);
    FLY_CHECK(tau[dof("rf_fti")] < 0.0);
    for (std::size_t i = 0; i < tau.size(); ++i)
      if (i != dof("rf_fti"))
        FLY_CHECK(tau[i] == 0.0);
  }
  // decay after the excitation stops: torque falls with the deactivation constant
  {
    const auto map = flyt::FlyMotorMap::from_labels(mn_labels({"012"}));
    flyt::FlyLegMuscles legs(map);
    const auto on = leg_torque(legs, {1.0}, 100);
    const auto off1 = leg_torque(legs, {0.0}, 10);
    const auto off2 = leg_torque(legs, {0.0}, 200);
    FLY_CHECK(std::fabs(off1[dof("rf_fti")]) < std::fabs(on[dof("rf_fti")]));
    FLY_CHECK(std::fabs(off2[dof("rf_fti")]) < 1e-3 * std::fabs(on[dof("rf_fti")]));
  }
  // agonist/antagonist on the right ThC: torques add, and they oppose on thc_yaw
  {
    const auto map = flyt::FlyMotorMap::from_labels(mn_labels({"037", "042"}));
    const auto a = leg_torque(map, {1.0, 0.0}, 100);
    const auto b = leg_torque(map, {0.0, 1.0}, 100);
    const auto ab = leg_torque(map, {1.0, 1.0}, 100);
    for (std::size_t k = 0; k < ab.size(); ++k)
      FLY_CHECK(near(ab[k], a[k] + b[k], 1e-15 + 1e-9 * std::fabs(ab[k])));
    FLY_CHECK(a[dof("rf_thc_yaw")] * b[dof("rf_thc_yaw")] < 0.0);
  }
  // left/right mirror: the same MN class on lf and rf gives mirrored joint torques
  {
    const auto map = flyt::FlyMotorMap::from_labels(mn_labels({"040", "030"}));
    const auto left = leg_torque(map, {1.0, 0.0}, 100);
    const auto right = leg_torque(map, {0.0, 1.0}, 100);
    for (const char *j : {"_ctr_pitch", "_ctr_roll"}) {
      const double l = left[dof(std::string("lf") + j)];
      const double r = right[dof(std::string("rf") + j)];
      FLY_CHECK(l != 0.0);
      FLY_CHECK(near(r, flyt::mirror_sign(std::string("rf") + j) * l, 1e-9 * std::fabs(l)));
    }
  }
  // every right-leg DOF axis is the axial mirror of its left partner times mirror_sign
  int mirrored = 0;
  for (int i = 0; i < flyt::kDofCount; ++i) {
    const std::string m = flyt::kDofs[i].motor;
    if (m.size() < 4 || m[0] != 'r' || m[2] != '_' || m.rfind("rw_", 0) == 0)
      continue;
    const int l = flyt::dof_index("l" + m.substr(1));
    FLY_CHECK(l >= 0);
    const double sgn = flyt::mirror_sign(m);
    FLY_CHECK(sgn == 1.0 || sgn == -1.0);
    const auto &al = flyt::kDofs[l].axis;
    const auto &ar = flyt::kDofs[i].axis;
    FLY_CHECK(near(ar[0], -sgn * al[0], 1e-6) && near(ar[1], sgn * al[1], 1e-6) &&
              near(ar[2], -sgn * al[2], 1e-6));
    ++mirrored;
  }
  FLY_CHECK(mirrored == 21);  // 3 legs x (3 ThC + 2 CTr + FTi + TiTa)
}

void test_fly_wings() {
  // every flight MN class of the brief is in the table (wired, silent until M4)
  for (const char *c : {"DLM", "DVM", "b1", "b2", "b3", "i1", "i2", "iii1", "iii3", "iii4", "hg1",
                        "hg2", "hg3", "hg4", "ps1", "ps2", "tp1", "tp2"})
    FLY_CHECK(flyt::flight_class_index(c) >= 0);
  const double weight = flyt::kBodyMassRealG * 1e-3 * std::pow(flyt::kBodyScale, 3) * 9.81;
  const double span_m = flyt::kWingLengthRealMm * flyt::kBodyScale * 1e-3;
  const flyt::HoverKinematics hover;
  struct Total {
    flyt::Vec3 force{0, 0, 0}, moment{0, 0, 0};
  };
  auto total = [&](const flyt::FlyWingMuscles &wm) {
    Total out;
    const double s = flyt::kBodyScale * 1e-3;
    const flyt::Vec3 com{flyt::kComRealMm[0] * s, flyt::kComRealMm[1] * s,
                         flyt::kComRealMm[2] * s};
    for (int r = 0; r < 2; ++r) {
      const auto f = flyt::wing_force(wm.envelope(r == 1), r == 1, hover);
      const double *h = r ? flyt::kWingHingeRightRealMm : flyt::kWingHingeLeftRealMm;
      const flyt::Vec3 hinge{h[0] * s, h[1] * s, h[2] * s};
      out.force = flyt::v_add(out.force, f.force);
      out.moment = flyt::v_add(
          out.moment, flyt::v_add(f.moment, flyt::v_cross(flyt::v_sub(hinge, com), f.force)));
    }
    return out;
  };
  auto hover_muscles = [&]() {
    flyt::FlyWingMuscles wm(flyt::FlyMotorMap{}, hover);
    for (std::size_t c = 0; c < flyt::kFlightMuscles.size(); ++c)
      for (bool right : {false, true})
        wm.set_activation(right, static_cast<int>(c), flyt::kFlightMuscles[c].hover_activation);
    wm.set_power(hover.power_excitation);
    return wm;
  };
  // power off: no beat, no force
  {
    const flyt::FlyWingMuscles wm(flyt::FlyMotorMap{}, hover);
    FLY_CHECK(!wm.envelope(false).powered && flyt::v_norm(total(wm).force) == 0.0);
  }
  // hover kinematics (Fry et al. 2005) with Sane & Dickinson 2002 coefficients: lift within
  // 0.9-1.3 body weights in the world frame (stroke plane tilted 45 deg), pitch trimmed
  const auto h = total(hover_muscles());
  const double tilt = flyt::deg(hover.stroke_plane_deg);
  const double lift = h.force[0] * std::sin(tilt) + h.force[2] * std::cos(tilt);
  FLY_CHECK(lift / weight > 0.9 && lift / weight < 1.3);
  FLY_CHECK(std::fabs(h.moment[1]) / (weight * span_m) < 0.01);
  FLY_CHECK(std::fabs(h.force[1]) / weight < 1e-6);  // symmetric: no side force
  // right b2 at full activation: the larger right stroke rolls and yaws the fly left
  auto steer = hover_muscles();
  steer.set_activation(true, flyt::flight_class_index("b2"), 1.0);
  const auto s = total(steer);
  FLY_CHECK(s.moment[0] - h.moment[0] < 0.0);  // roll left
  FLY_CHECK(s.moment[2] - h.moment[2] > 0.0);  // yaw left
  // left b2 mirrors it (to 1 %: the centre of mass is 0.5 um off the midline)
  auto steer_l = hover_muscles();
  steer_l.set_activation(false, flyt::flight_class_index("b2"), 1.0);
  const auto sl = total(steer_l);
  FLY_CHECK(near(sl.moment[0] - h.moment[0], -(s.moment[0] - h.moment[0]),
                 1e-2 * std::fabs(s.moment[0] - h.moment[0])));
  FLY_CHECK(near(sl.moment[2] - h.moment[2], -(s.moment[2] - h.moment[2]),
                 1e-2 * std::fabs(s.moment[2] - h.moment[2])));
  // silent network: the flight motor never starts (no controller-side flight)
  flyt::FlyWingMuscles silent(flyt::FlyMotorMap{}, hover);
  for (int k = 0; k < 500; ++k)
    silent.step({}, 8.0);
  FLY_CHECK(!silent.flying() && !silent.envelope(true).powered);
}

}  // namespace


// Proboscis muscles (M1c): every positioning class moves its documented joints in the
// documented direction, one side's lobe only, nothing for the pump/salivary classes; the
// tables are the generator's body_spec.json.
void test_fly_proboscis() {
  std::ifstream in("../../protos/meshes/drosophila_melanogaster/body_spec.json");
  FLY_CHECK(in.good());
  const auto spec = nlohmann::json::parse(in);
  const auto &pd = spec["proboscis"]["dofs"];
  FLY_CHECK(pd.size() == static_cast<std::size_t>(flyt::kProboscisDofCount));
  for (int i = 0; i < flyt::kProboscisDofCount; ++i) {
    FLY_CHECK(pd[i]["motor"].get<std::string>() == flyt::kProboscisDofs[i].motor);
    FLY_CHECK(near(pd[i]["muscle_torque_unit_model"].get<double>(),
                   flyt::kProboscisDofs[i].muscle_torque_unit_model, 1e-15));
    const int dof = flyt::dof_index(flyt::kProboscisDofs[i].motor);
    FLY_CHECK(dof >= 0 && !flyt::kDofs[dof].kinematic);
    // a bilateral pair at full drive stays inside the motor rating
    FLY_CHECK(2.0 * flyt::kProboscisDofs[i].muscle_torque_unit_model <=
              flyt::kDofs[dof].max_torque_model);
  }
  FLY_CHECK(spec["touch_sensors"].size() == static_cast<std::size_t>(flyt::kTouchSensorCount));
  for (int i = 0; i < flyt::kTouchSensorCount; ++i)
    FLY_CHECK(spec["touch_sensors"][i]["name"].get<std::string>() == flyt::kTouchSensors[i]);
  FLY_CHECK(spec["gustatory_sites"].size() ==
            static_cast<std::size_t>(flyt::kGustatorySiteCount));
  // every effect names a real class, and every class with a joint has an effect
  for (const auto &e : flyt::kProboscisEffects)
    FLY_CHECK(flyt::proboscis_class_of(e.name) >= 0 && e.mns_per_side > 0);
  for (std::size_t c = 0; c < flyt::kProboscisMuscles.size(); ++c) {
    const std::string joint = flyt::kProboscisMuscles[c].joint;
    const bool positions = joint == "rostrum" || joint == "haustellum" || joint == "labellum";
    FLY_CHECK(positions == (flyt::proboscis_effect_of(static_cast<int>(c)) >= 0));
  }

  const auto torques = [](const std::string &label, double u) {
    const auto map = flyt::FlyMotorMap::from_labels({label});
    flyt::FlyProboscisMuscles muscles(map);
    std::vector<double> tau(flyt::kDofCount, 0.0);
    for (int k = 0; k < 400; ++k) {  // 2 s of model time: activation settles
      std::fill(tau.begin(), tau.end(), 0.0);
      muscles.step({u}, 5.0, tau.data());
    }
    return tau;
  };
  const auto at = [](const std::vector<double> &tau, const char *motor) {
    return tau[static_cast<std::size_t>(flyt::dof_index(motor))];
  };
  const auto unit = [](const char *motor) { return flyt::proboscis_unit(motor); };
  const auto others_zero = [&](const std::vector<double> &tau,
                               std::initializer_list<const char *> moved) {
    for (int i = 0; i < flyt::kDofCount; ++i) {
      bool listed = false;
      for (const char *m : moved)
        listed = listed || flyt::dof_index(m) == i;
      if (!listed && tau[static_cast<std::size_t>(i)] != 0.0)
        return false;
    }
    return true;
  };
  // MN9: rostrum protraction and haustellum extension (McKellar 2020)
  auto t = torques("MN:MN9:L", 1.0);
  FLY_CHECK(near(at(t, "rostrum_pitch"), unit("rostrum_pitch"), 1e-12));
  FLY_CHECK(near(at(t, "haustellum_pitch"), 0.3 * unit("haustellum_pitch"), 1e-12));
  FLY_CHECK(others_zero(t, {"rostrum_pitch", "haustellum_pitch"}));
  // silent MN: nothing
  t = torques("MN:MN9:L", 0.0);
  FLY_CHECK(others_zero(t, {}));
  // MN1: retraction of both (one of two MNs per side)
  t = torques("MN:MN1:R", 1.0);
  FLY_CHECK(at(t, "rostrum_pitch") < 0.0 && at(t, "haustellum_pitch") < 0.0);
  FLY_CHECK(near(at(t, "rostrum_pitch"), -0.5 * unit("rostrum_pitch"), 1e-12));
  // MN2V and MN2D: rostrum retraction only; MN3: haustellum flexion only
  t = torques("MN:MN2V:L", 1.0);
  FLY_CHECK(at(t, "rostrum_pitch") < 0.0 && others_zero(t, {"rostrum_pitch"}));
  t = torques("MN:MN2Da:L", 1.0);
  FLY_CHECK(at(t, "rostrum_pitch") < 0.0 && others_zero(t, {"rostrum_pitch"}));
  t = torques("MN:MN3L:L", 1.0);
  FLY_CHECK(at(t, "haustellum_pitch") < 0.0 && others_zero(t, {"haustellum_pitch"}));
  // MN4: haustellum extension, yaw toward the MN's own side
  t = torques("MN:MN4a:L", 1.0);
  FLY_CHECK(at(t, "haustellum_pitch") > 0.0 && at(t, "haustellum_yaw") > 0.0);
  t = torques("MN:MN4a:R", 1.0);
  FLY_CHECK(at(t, "haustellum_pitch") > 0.0 && at(t, "haustellum_yaw") < 0.0);
  FLY_CHECK(others_zero(t, {"haustellum_pitch", "haustellum_yaw"}));
  // MN6: labellar extension; MN7: its own lobe opens
  t = torques("MN:MN6:R", 1.0);
  FLY_CHECK(at(t, "labellum_pitch") > 0.0 && others_zero(t, {"labellum_pitch"}));
  t = torques("MN:MN7:L", 1.0);
  FLY_CHECK(at(t, "labellum_l_open") > 0.0 && others_zero(t, {"labellum_l_open"}));
  t = torques("MN:MN7:R", 1.0);
  FLY_CHECK(at(t, "labellum_r_open") > 0.0 && others_zero(t, {"labellum_r_open"}));
  // MN8 (not positioning) and the pump / salivary classes move no joint
  for (const char *label : {"MN:MN8:L", "MN:MN5:L", "MN:MN11D:R", "MN:MN12D:L", "MN:MN13:R",
                            "MN:MNx01:L", "MN:CEM:L"}) {
    const auto map = flyt::FlyMotorMap::from_labels({label});
    FLY_CHECK(map.proboscis == 1);
    t = torques(label, 1.0);
    FLY_CHECK(others_zero(t, {}));
  }
  // all positioning MNs of both sides at once stay within every motor rating
  std::vector<std::string> all;
  for (const auto &e : flyt::kProboscisEffects)
    for (int n = 0; n < e.mns_per_side; ++n)
      for (const char *side : {"L", "R"})
        all.push_back(std::string("MN:") + e.name + ":" + side);
  flyt::FlyProboscisMuscles every(flyt::FlyMotorMap::from_labels(all));
  std::vector<double> tau(flyt::kDofCount, 0.0);
  every.step(std::vector<double>(all.size(), 1.0), 5000.0, tau.data());
  for (int i = 0; i < flyt::kDofCount; ++i)
    FLY_CHECK(std::abs(tau[static_cast<std::size_t>(i)]) <= flyt::kDofs[i].max_torque_model);
}

// ---------------------------------------------------------------------------------------
// Sense organs (M3): the drosophila_senses_v1 table is the CSV; every label resolves to an
// organ; each stimulus moves only its own channels.
namespace {

// Runs `steps` basic steps of 8 ms (model) and returns the spike counts added.
std::vector<std::uint64_t> sense_run(flyt::FlySenses &senses, const flyt::FlySenseInput &in,
                                     int steps) {
  const auto before = senses.counts();
  for (int s = 0; s < steps; ++s)
    senses.update(in);
  auto after = senses.counts();
  for (std::size_t i = 0; i < after.size(); ++i)
    after[i] -= before[i];
  return after;
}

// Labels whose spike counts differ between two windows of equal length.
std::set<std::string> sense_changed(const flyt::FlySenses &senses,
                                    const std::vector<std::uint64_t> &base,
                                    const std::vector<std::uint64_t> &test) {
  std::set<std::string> out;
  for (std::size_t i = 0; i < base.size(); ++i) {
    const double b = static_cast<double>(base[i]), t = static_cast<double>(test[i]);
    if (std::abs(t - b) > std::max(3.0, 0.25 * b))
      out.insert(senses.channels()[i].label);
  }
  return out;
}

bool all_start_with(const std::set<std::string> &labels, std::initializer_list<const char *> prefixes) {
  for (const auto &l : labels) {
    bool ok = false;
    for (const char *p : prefixes)
      ok = ok || l.rfind(p, 0) == 0;
    if (!ok) {
      std::cerr << "unexpected channel " << l << "\n";
      return false;
    }
  }
  return true;
}

}  // namespace

void test_fly_sense_tables_match_csv() {
  const auto csv = read_csv("fly_data/sensory_channels.csv");
  FLY_CHECK(csv.size() == static_cast<std::size_t>(flyt::kSenseGroupCount) + 1);
  const auto &head = csv[0];
  auto col = [&](const char *name) {
    const auto it = std::find(head.begin(), head.end(), name);
    assert(it != head.end());
    return static_cast<std::size_t>(it - head.begin());
  };
  std::set<std::string> labels;
  const std::regex rule("^dros_s_[a-z][a-z0-9_]*$");
  int total = 0;
  for (int g = 0; g < flyt::kSenseGroupCount; ++g) {
    const auto &row = csv[static_cast<std::size_t>(g) + 1];
    const auto &sg = flyt::kSenseGroups[g];
    FLY_CHECK(row[col("group")] == sg.group);
    FLY_CHECK(row[col("label_pattern")] == sg.label_pattern);
    FLY_CHECK(std::stoi(row[col("n_channels")]) == sg.n_channels);
    FLY_CHECK(row[col("sex")] == sg.sex);
    FLY_CHECK(row[col("banc_value")] == sg.banc_value);
    const auto expanded = flyt::expand_pattern(sg.label_pattern);
    FLY_CHECK(static_cast<int>(expanded.size()) == sg.n_channels);
    for (const auto &l : expanded) {
      FLY_CHECK(std::regex_match(l, rule));
      FLY_CHECK(labels.insert(l).second);
    }
    total += sg.n_channels;
  }
  FLY_CHECK(total == flyt::kSenseChannelCount);
  FLY_CHECK(flyt::all_sense_labels(true).size() == static_cast<std::size_t>(total));
  FLY_CHECK(flyt::expand_pattern("x_{000..002}_y") ==
            (std::vector<std::string>{"x_000_y", "x_001_y", "x_002_y"}));
  // the eye and tarsal tables are body_spec.json
  std::ifstream in("../../protos/meshes/drosophila_melanogaster/body_spec.json");
  const auto spec = nlohmann::json::parse(in);
  const auto &om = spec["eyes"]["ommatidia"];
  FLY_CHECK(om.size() == static_cast<std::size_t>(flyt::kOmmatidiumCount));
  for (int i = 0; i < flyt::kOmmatidiumCount; i += 60)
    for (int c = 0; c < 3; ++c)
      FLY_CHECK(near(om[static_cast<std::size_t>(i)]["dir_cam"][static_cast<std::size_t>(c)].get<double>(),
                     flyt::kOmmatidia[i].dir[c], 1e-12));
  int tarsal = 0;
  for (const auto &d : spec["dofs"])
    if (d["motor"].is_null()) {
      FLY_CHECK(d["sensor"].get<std::string>() == flyt::kTarsalJoints[tarsal].sensor);
      ++tarsal;
    }
  FLY_CHECK(tarsal == flyt::kTarsalJointCount);
}

void test_fly_senses_resolve() {
  flyt::FlySenses female;
  female.configure(flyt::all_sense_labels(false), false);
  FLY_CHECK(female.unknown().empty() && female.absent().empty());
  FLY_CHECK(female.mapped() == static_cast<std::size_t>(flyt::kSenseChannelCount) - 4);
  for (const auto &ch : female.channels())
    FLY_CHECK(ch.organ != flyt::Organ::none && ch.organ != flyt::Organ::absent);
  // male-only organs on a female body stay silent; foreign labels too
  auto labels = flyt::all_sense_labels(true);
  labels.push_back("dros_s_none_x");
  labels.push_back("celegans_s_000");
  female.configure(labels, false);
  FLY_CHECK(female.absent().size() == 4 && female.unknown().size() == 2);
  flyt::FlySenses male;
  male.configure(flyt::all_sense_labels(true), true);
  FLY_CHECK(male.mapped() == static_cast<std::size_t>(flyt::kSenseChannelCount));
  // counts per modality (CSV): vision 4326, proprioception 224, taste 136 + 14
  const auto counts = male.modality_counts();
  FLY_CHECK(counts.at("vision") == 4326);
  FLY_CHECK(counts.at("proprioception") == 224);
  FLY_CHECK(counts.at("taste") == 136 && counts.at("taste (ingested)") == 14);
  // bilateral mirror: every left channel has a right twin of the same organ and tuning
  std::map<std::string, const flyt::SenseChannel *> by_label;
  for (const auto &ch : male.channels())
    by_label[ch.label] = &ch;
  const std::regex leg("_l([fmh])_"), site("^(dros_s_[a-z]+)_l");
  int mirrored = 0;
  for (const auto &ch : male.channels()) {
    if (ch.side != 0)
      continue;
    std::string twin = std::regex_replace(ch.label, leg, "_r$1_");
    if (twin == ch.label)
      twin = std::regex_replace(ch.label, site, "$1_r", std::regex_constants::format_first_only);
    if (twin == ch.label)
      continue;
    // "_l_" side tokens (hal, wingb, teg, eye) and glued ones ("lant") both handled above
    if (!by_label.count(twin)) {
      twin = std::regex_replace(ch.label, std::regex("^(dros_s_[a-z]+)_l"), "$1_r");
    }
    const auto it = by_label.find(twin);
    FLY_CHECK(it != by_label.end());
    const auto &r = *it->second;
    FLY_CHECK(r.organ == ch.organ && r.side == 1 && r.k == ch.k && near(r.lo, ch.lo) &&
              r.dof == (ch.dof < 0 ? -1 : r.dof) && r.receptor == ch.receptor);
    ++mirrored;
  }
  FLY_CHECK(mirrored > 2300);
}

void test_fly_senses_selectivity() {
  flyt::FlySenses senses;
  senses.configure(flyt::all_sense_labels(true), true);
  const auto q0 = neutral_q();
  std::vector<double> q = q0, qdot(flyt::kDofCount, 0.0), tau(flyt::kDofCount, 0.0);
  flyt::FlySenseInput in;
  in.q = q.data();
  in.qdot = qdot.data();
  in.torque = tau.data();
  const int steps = 250;  // 2 s model
  sense_run(senses, in, 400);
  const auto base = sense_run(senses, in, steps);
  // resting body: no proprioceptor, touch or taste channel fires beyond spontaneous rates
  // (eyes dark, still air, no odour): the only active classes are the ORN/hygro/GRN
  // spontaneous rates and the gravity-deflected Johnston's organ zones
  // 1. FTi flexion of the left front leg: only that leg's channels
  const std::size_t fti = dof("lf_fti");
  q[fti] = q0[fti] + 0.8;
  auto test = sense_run(senses, in, steps);
  auto changed = sense_changed(senses, base, test);
  FLY_CHECK(changed.count("dros_s_feco_lf_claw_flex_3") || changed.count("dros_s_feco_lf_claw_flex_2"));
  FLY_CHECK(all_start_with(changed, {"dros_s_feco_lf_", "dros_s_cs_lf_"}));
  FLY_CHECK(!changed.empty());
  q = q0;
  sense_run(senses, in, 400);
  // movement: a flexion velocity drives the hook and club neurons of that leg only
  const auto base20 = sense_run(senses, in, 20);
  qdot[fti] = 2.0 * 2.83;  // real rad/s
  test = sense_run(senses, in, 20);
  changed = sense_changed(senses, base20, test);
  FLY_CHECK(changed.count("dros_s_feco_lf_hook_flex_0") && !changed.count("dros_s_feco_lf_hook_ext_0"));
  FLY_CHECK(all_start_with(changed, {"dros_s_feco_lf_", "dros_s_cs_lf_", "dros_s_grn_", "dros_s_orn_",
                                     "dros_s_hrn_", "dros_s_jo_"}));
  qdot[fti] = 0.0;
  sense_run(senses, in, 400);
  // 2. load on the left middle leg: the muscles hold the femur against the ground
  const std::size_t ctr = dof("lm_ctr_pitch");
  tau[ctr] = 0.05 * flyt::kDofs[ctr].max_torque_model;
  test = sense_run(senses, in, steps);
  changed = sense_changed(senses, base, test);
  FLY_CHECK(changed.count("dros_s_cs_lm_trd_0") && !changed.count("dros_s_cs_lm_trv_0"));
  FLY_CHECK(all_start_with(changed, {"dros_s_cs_lm_"}));
  tau[ctr] = 0.0;
  sense_run(senses, in, 400);
  // 3. a foot on the ground: contact and tarsal bending of that leg only
  in.leg_contact[2][flyt::kTarsusDistal] = true;  // lh
  in.tata[2] = 0.08;
  test = sense_run(senses, in, steps);
  changed = sense_changed(senses, base, test);
  FLY_CHECK(changed.count("dros_s_brs_lh_ta_1") && changed.count("dros_s_cs_lh_ta_0"));
  FLY_CHECK(all_start_with(changed, {"dros_s_brs_lh_ta", "dros_s_tbt_lh_ta", "dros_s_cs_lh_ta"}));
  // 4. sucrose under that foot: the sugar GRN classes of that site, nothing else
  flyt::SubstanceTable sugar = flyt::parse_substances("nm_substances: sucrose=0.1 water=1");
  FLY_CHECK(sugar.any && near(sugar.c[flyt::kSucrose], 0.1));
  in.leg_contact[2][flyt::kTarsusDistal] = false;
  in.tata[2] = 0.0;
  sense_run(senses, in, 400);
  in.leg_contact[2][flyt::kTarsusDistal] = true;
  in.tata[2] = 0.08;
  const auto dry = sense_run(senses, in, steps);
  in.leg_contact[2][flyt::kTarsusDistal] = false;
  in.tata[2] = 0.0;
  sense_run(senses, in, 400);
  in.leg_contact[2][flyt::kTarsusDistal] = true;
  in.tata[2] = 0.08;
  in.leg_substance[2][1] = &sugar;
  test = sense_run(senses, in, steps);
  changed = sense_changed(senses, dry, test);
  FLY_CHECK(changed.count("dros_s_grn_lh_ta25_sugar_gr5a_0") &&
            changed.count("dros_s_grn_lh_ta25_sugar_gr64f_1"));
  FLY_CHECK(all_start_with(changed, {"dros_s_grn_lh_ta25_sugar_"}));
  // caffeine: the bitter class only
  flyt::SubstanceTable bitter = flyt::parse_substances("nm_substances: caffeine=0.01 water=1");
  in.leg_substance[2][1] = nullptr;
  in.leg_contact[2][flyt::kTarsusDistal] = false;
  in.tata[2] = 0.0;
  sense_run(senses, in, 400);
  in.leg_contact[2][flyt::kTarsusDistal] = true;
  in.tata[2] = 0.08;
  in.leg_substance[2][1] = &bitter;
  test = sense_run(senses, in, steps);
  changed = sense_changed(senses, dry, test);
  FLY_CHECK(changed.count("dros_s_grn_lh_ta25_bitter_gr33a_0"));
  FLY_CHECK(all_start_with(changed, {"dros_s_grn_lh_ta25_bitter_"}));
  in.leg_substance[2][1] = nullptr;
  in.leg_contact[2][flyt::kTarsusDistal] = false;
  in.tata[2] = 0.0;
  sense_run(senses, in, 400);
  // 5. labellum on sugar water, lobes closed: labellar sugar and water cells of that lobe;
  // the taste pegs need the lobes open; nothing is ingested without the pump
  in.lobe_contact[0] = true;
  const auto lab_dry = sense_run(senses, in, steps);
  in.lobe_contact[0] = false;
  sense_run(senses, in, 400);
  in.lobe_contact[0] = true;
  in.lobe_substance[0] = &sugar;
  test = sense_run(senses, in, steps);
  changed = sense_changed(senses, lab_dry, test);
  FLY_CHECK(changed.count("dros_s_grn_llab_l_sugar") && changed.count("dros_s_grn_llab_s_water"));
  FLY_CHECK(!changed.count("dros_s_grn_llab_peg_sugar") && !changed.count("dros_s_grn_rlab_l_sugar"));
  FLY_CHECK(all_start_with(changed, {"dros_s_grn_llab_"}));
  // lobes open + pump: pegs, oral touch, pharyngeal flow and pharyngeal sugar cells
  const std::size_t open = dof("labellum_l_open");
  q[open] = 0.6;
  in.pump = 1.0;
  test = sense_run(senses, in, steps);
  changed = sense_changed(senses, lab_dry, test);
  FLY_CHECK(changed.count("dros_s_grn_llab_peg_sugar") && changed.count("dros_s_tpt_llab") &&
            changed.count("dros_s_phm_llso") && changed.count("dros_s_grn_lphx_lso_sugar"));
  FLY_CHECK(!changed.count("dros_s_grn_lphx_lso_bitter"));
  q = q0;
  in.pump = 0.0;
  in.lobe_contact[0] = false;
  in.lobe_substance[0] = nullptr;
  sense_run(senses, in, 400);
  // 6. halteres: body rotation is felt only while they beat
  in.omega_body = {0.0, 0.0, 500.0 * flyt::kDegToRad};  // yaw to the left
  test = sense_run(senses, in, steps);
  changed = sense_changed(senses, base, test);
  FLY_CHECK(changed.empty());
  in.beating = true;
  in.wing_power = 1.0;
  in.wing_amplitude = {1.0, 1.0};
  const auto flying = [&] {
    flyt::FlySenseInput still = in;
    still.omega_body = {0.0, 0.0, 0.0};
    return still;
  }();
  sense_run(senses, flying, 400);
  const auto beat = sense_run(senses, flying, steps);
  test = sense_run(senses, in, steps);
  changed = sense_changed(senses, beat, test);
  FLY_CHECK(changed.count("dros_s_hal_l_cs_yaw_ipsi_0") && changed.count("dros_s_hal_r_cs_yaw_contra_0"));
  FLY_CHECK(!changed.count("dros_s_hal_l_cs_yaw_contra_0") && !changed.count("dros_s_hal_l_cs_pitch_up_0"));
  FLY_CHECK(all_start_with(changed, {"dros_s_hal_l_cs_yaw_ipsi", "dros_s_hal_r_cs_yaw_contra"}));
  in = flyt::FlySenseInput{};
  in.q = q.data();
  in.qdot = qdot.data();
  in.torque = tau.data();
  sense_run(senses, in, 400);
  // 7. Johnston's organ: a head roll moves the static zones of the two antennae oppositely
  in.gravity_head = {0.0, 1.0, 0.0};
  sense_run(senses, in, 100);
  const auto roll = sense_run(senses, in, steps);
  in.gravity_head = {0.0, -1.0, 0.0};
  sense_run(senses, in, 100);
  test = sense_run(senses, in, steps);
  changed = sense_changed(senses, roll, test);
  FLY_CHECK(all_start_with(changed, {"dros_s_jo_"}));
  FLY_CHECK(!changed.empty());
  in.gravity_head = {0.0, 0.0, -1.0};
  sense_run(senses, in, 400);
  // 8. odour at the left antenna: the left Or42b neurons fire more than the right
  in.antenna_odour[0] = flyt::parse_odours("nm_odours: ethyl_acetate=1e-6");
  test = sense_run(senses, in, 60);
  std::uint64_t left = 0, right = 0;
  for (std::size_t i = 0; i < test.size(); ++i) {
    const auto &l = senses.channels()[i].label;
    if (l.rfind("dros_s_orn_lant_or42b", 0) == 0)
      left += test[i];
    if (l.rfind("dros_s_orn_rant_or42b", 0) == 0)
      right += test[i];
  }
  FLY_CHECK(left > 2 * right);
  in.antenna_odour[0] = flyt::OdourTable{};
  sense_run(senses, in, 800);
  // 9. vision: light in the left eye only
  std::vector<float> lit(3 * flyt::kOmmatidiumCount, 0.8f), dark(3 * flyt::kOmmatidiumCount, 0.0f);
  in.eye_rgb = {dark.data(), dark.data()};
  in.eye_frame = true;
  const auto dark_counts = sense_run(senses, in, steps);
  in.eye_rgb = {lit.data(), dark.data()};
  test = sense_run(senses, in, steps);
  changed = sense_changed(senses, dark_counts, test);
  FLY_CHECK(changed.size() == 3u * flyt::kOmmatidiumCount);
  FLY_CHECK(all_start_with(changed, {"dros_s_eye_l_"}));
  // the frame latch: 1 for channels that fired since the previous take
  std::vector<float> frame;
  senses.take(frame);
  FLY_CHECK(frame.size() == senses.size());
  senses.take(frame);
  FLY_CHECK(std::all_of(frame.begin(), frame.end(), [](float v) { return v == 0.0f; }));
  senses.update(in);
  senses.take(frame);
  FLY_CHECK(std::any_of(frame.begin(), frame.end(), [](float v) { return v == 1.0f; }));
}

void test_fly_substance_parsing() {
  const auto t = flyt::parse_substances("nm_substances: sucrose=0.1 nacl=0.05, chc_7t=1; nm_odours: co2=2 diacetyl=1e-5");
  FLY_CHECK(t.any && near(t.c[flyt::kSucrose], 0.1) && near(t.c[flyt::kNaCl], 0.05) &&
            near(t.c[flyt::kChc7T], 1.0) && near(t.c[flyt::kWater], 0.0));
  const auto o = flyt::parse_odours("nm_substances: sucrose=0.1; nm_odours: co2=2 diacetyl=1e-5");
  FLY_CHECK(o.any && near(o.c[flyt::kCo2Gas], 2.0) && near(o.c[flyt::kDiacetyl], 1e-5));
  FLY_CHECK(!flyt::parse_substances("a robot").any);
  FLY_CHECK(!flyt::parse_substances("nm_substances: bogus=1 sucrose=-1").any);
  // dose-responses: sugar cells rise with sucrose, are blocked by bitter; water cells fall
  // with solutes; the pheromone cells split by sex
  const auto s = [](const char *d) { return flyt::parse_substances(d); };
  using K = flyt::GrnKind;
  FLY_CHECK(flyt::grn_activation(K::sugar_gr5a, s("nm_substances: sucrose=0.3")) >
            flyt::grn_activation(K::sugar_gr5a, s("nm_substances: sucrose=0.01")));
  FLY_CHECK(flyt::grn_activation(K::sugar_gr5a, s("nm_substances: sucrose=0.1 quinine=0.005")) <
            0.5 * flyt::grn_activation(K::sugar_gr5a, s("nm_substances: sucrose=0.1")));
  FLY_CHECK(flyt::grn_activation(K::water, s("nm_substances: water=1")) > 0.9);
  FLY_CHECK(flyt::grn_activation(K::water, s("nm_substances: water=1 sucrose=1")) < 0.1);
  FLY_CHECK(flyt::grn_activation(K::water, s("nm_substances: sucrose=1")) == 0.0);
  FLY_CHECK(flyt::grn_activation(K::high_salt, s("nm_substances: nacl=0.5")) > 0.6);
  FLY_CHECK(flyt::grn_activation(K::high_salt, s("nm_substances: nacl=0.05")) < 0.05);
  FLY_CHECK(flyt::grn_activation(K::sugar_gr64f, s("nm_substances: nacl=0.05")) > 0.2);
  FLY_CHECK(flyt::grn_activation(K::bitter, s("nm_substances: nacl=0.5")) > 0.4);
  FLY_CHECK(flyt::grn_activation(K::ppk23_male_chc, s("nm_substances: chc_7t=1")) > 0.8 &&
            flyt::grn_activation(K::ppk23_male_chc, s("nm_substances: chc_711hd=1")) == 0.0);
  FLY_CHECK(flyt::grn_activation(K::ppk25_female_chc, s("nm_substances: chc_711hd=1")) > 0.8 &&
            flyt::grn_activation(K::ppk25_female_chc, s("nm_substances: chc_7t=1")) == 0.0);
}

// Review fixes (M3): mirror symmetry, joint signs, per-sex bodies, ingestion, input checks
// and adaptation start-up.
namespace {

// Spike counts of the channels whose labels start with `prefix`, keyed by the rest of the
// label ("dros_s_jo_lant_c_0" -> "lant_c_0" for the prefix "dros_s_jo_").
std::map<std::string, std::uint64_t> counts_by_label(const flyt::FlySenses &senses,
                                                     const std::vector<std::uint64_t> &counts,
                                                     const std::string &prefix) {
  std::map<std::string, std::uint64_t> out;
  for (std::size_t i = 0; i < counts.size(); ++i) {
    const auto &l = senses.channels()[i].label;
    if (l.rfind(prefix, 0) == 0)
      out[l.substr(prefix.size())] = counts[i];
  }
  return out;
}

std::uint64_t count_diff(std::uint64_t a, std::uint64_t b) { return a > b ? a - b : b - a; }

std::uint64_t sum_prefix(const flyt::FlySenses &senses, const std::vector<std::uint64_t> &counts,
                         const std::string &prefix) {
  std::uint64_t n = 0;
  for (std::size_t i = 0; i < counts.size(); ++i)
    if (senses.channels()[i].label.rfind(prefix, 0) == 0)
      n += counts[i];
  return n;
}

bool same_relative(double a, double b) { return std::fabs(a - b) <= 1e-12 * std::fabs(b); }

}  // namespace

void test_fly_jo_mirror() {
  flyt::FlySenses senses;
  senses.configure(flyt::all_sense_labels(false), false);
  std::vector<double> q = neutral_q(), qdot(flyt::kDofCount, 0.0), tau(flyt::kDofCount, 0.0);
  flyt::FlySenseInput rest;
  rest.q = q.data();
  rest.qdot = qdot.data();
  rest.torque = tau.data();
  const auto jo = [&](const flyt::FlySenseInput &in) {
    sense_run(senses, in, 100);
    return counts_by_label(senses, sense_run(senses, in, 250), "dros_s_jo_");
  };
  // mirror-symmetric stimuli drive the two organs alike, zone by zone and member by member:
  // still air with the head upright, air from the front, the head pitched, the own wingbeat
  std::vector<flyt::FlySenseInput> symmetric(4, rest);
  symmetric[1].air_head = {-1.0, 0.0, 0.0};
  symmetric[2].gravity_head = {0.5, 0.0, -0.8660254037844386};
  symmetric[3].beating = true;
  symmetric[3].wing_power = 1.0;
  for (const auto &in : symmetric) {
    const auto c = jo(in);
    FLY_CHECK(c.size() == 20u);
    std::uint64_t static_zones = 0;
    for (const auto &[key, n] : c) {
      if (key.rfind("lant_", 0) != 0)
        continue;
      const auto twin = c.find("rant_" + key.substr(5));
      FLY_CHECK(twin != c.end());
      FLY_CHECK(count_diff(n, twin->second) <= 1);  // label-seeded spike phases differ
      if (key[5] == 'c' || key[5] == 'e')
        static_zones += n;
    }
    FLY_CHECK(static_zones > 20);  // the stimulus does deflect the funiculi
  }
  // a head roll (gravity along the head's y axis) drives them oppositely: zone C of one
  // antenna and zone E of the other, and the opposite roll the mirror image
  flyt::FlySenseInput roll_a = rest, roll_b = rest;
  roll_a.gravity_head = {0.0, 1.0, 0.0};
  roll_b.gravity_head = {0.0, -1.0, 0.0};
  const auto a = jo(roll_a), b = jo(roll_b);
  for (const auto &[key, n] : a) {
    const std::string twin = (key[0] == 'l' ? "rant_" : "lant_") + key.substr(5);
    FLY_CHECK(count_diff(n, b.at(twin)) <= 1);
  }
  const auto d = [&](const char *key) {
    return static_cast<long long>(a.at(key)) - static_cast<long long>(b.at(key));
  };
  FLY_CHECK(d("lant_c_0") * d("rant_c_0") < 0 && d("lant_e_0") * d("rant_e_0") < 0);
  // the geometry behind it: the right antenna is the left's mirror image, and its push (a
  // force direction) mirrors as a polar vector (x, -y, z)
  const auto l = flyt::antenna_geometry(0), r = flyt::antenna_geometry(1);
  FLY_CHECK(near(r.push[0], l.push[0], 1e-12) && near(r.push[1], -l.push[1], 1e-12) &&
            near(r.push[2], l.push[2], 1e-12));
}

void test_fly_tita_sign() {
  // TiTa: + = flexion, as at the FTi (the PROTO's tita and fti hinges share the axis 0 1 0 on
  // segments along -z): flexing the tarsus drives the flexion-tuned chordotonal neuron only,
  // extending it the extension-tuned one
  flyt::FlySenses senses;
  senses.configure(flyt::all_sense_labels(false), false);
  const auto q0 = neutral_q();
  std::vector<double> q = q0, qdot(flyt::kDofCount, 0.0), tau(flyt::kDofCount, 0.0);
  flyt::FlySenseInput in;
  in.q = q.data();
  in.qdot = qdot.data();
  in.torque = tau.data();
  sense_run(senses, in, 400);
  const auto base = sense_run(senses, in, 250);
  for (const char *leg : {"lf", "rh"}) {
    const std::size_t tita = dof(std::string(leg) + "_tita");
    const std::string co = std::string("dros_s_co_") + leg + "_tita_";
    for (const double dq : {0.6, -0.6}) {
      q[tita] = q0[tita] + dq;
      const auto test = sense_run(senses, in, 250);
      const auto changed = sense_changed(senses, base, test);
      FLY_CHECK(changed.count(co + (dq > 0 ? "flex" : "ext")) &&
                !changed.count(co + (dq > 0 ? "ext" : "flex")));
      FLY_CHECK(all_start_with(changed, {co.c_str()}));
      q[tita] = q0[tita];
      sense_run(senses, in, 400);
    }
  }
}

void test_fly_senses_per_sex() {
  // the sense tables carry each sex's body (body_spec.json, body_spec_male.json)
  const char *specs[2] = {"../../protos/meshes/drosophila_melanogaster/body_spec.json",
                          "../../protos/meshes/drosophila_melanogaster/body_spec_male.json"};
  for (int male = 0; male < 2; ++male) {
    std::ifstream f(specs[male]);
    const auto spec = nlohmann::json::parse(f);
    const auto &body = flyt::sense_body(male == 1);
    FLY_CHECK(spec["sex"].get<std::string>() == body.sex);
    FLY_CHECK(same_relative(body.mass_real_g, spec["total_mass_real_g"].get<double>()));
    FLY_CHECK(same_relative(body.length_ratio, spec["length_ratio_to_female"].get<double>()));
    int n = 0;
    for (const auto &d : spec["dofs"]) {
      if (d["motor"].is_null())
        continue;
      const auto &j = body.dofs[dof(d["motor"].get<std::string>())];
      FLY_CHECK(same_relative(j.stiffness_model, d["stiffness_model"].get<double>()));
      FLY_CHECK(same_relative(j.damping_model, d["damping_model"].get<double>()));
      FLY_CHECK(same_relative(j.max_torque_model, d["max_torque_model"].get<double>()));
      ++n;
    }
    FLY_CHECK(n == flyt::kDofCount);
  }
  // weight in proportion to mass; the male's abdomen in proportion to his length
  const auto &fb = flyt::sense_body(false), &mb = flyt::sense_body(true);
  FLY_CHECK(near(flyt::body_weight_model_n(true) / flyt::body_weight_model_n(false),
                 mb.mass_real_g / fb.mass_real_g, 1e-12));
  FLY_CHECK(mb.mass_real_g < 0.75 * fb.mass_real_g);
  FLY_CHECK(near(mb.abdomen_capsule_half_length / fb.abdomen_capsule_half_length,
                 mb.length_ratio, 2e-3));
  // the terminalia: the last 15 % of each sex's abdomen
  for (const bool male : {false, true}) {
    const auto &b = flyt::sense_body(male);
    const auto at = [&](double s) {
      double p[3];
      for (int i = 0; i < 3; ++i)
        p[i] = b.abdomen_capsule_centre[i] +
               s * b.abdomen_capsule_half_length * b.abdomen_capsule_axis[i];
      return flyt::terminalia_point(p, male);
    };
    FLY_CHECK(at(0.98) && at(0.72) && !at(0.68) && !at(0.0) && !at(-0.98));
  }
  // the male's joints: a CTr angle held by his own spring loads no campaniform sensillum;
  // held by the female's (stiffer) spring, the extra moment is felt as body load
  flyt::FlySenses senses;
  senses.configure(flyt::all_sense_labels(true), true);
  const auto q0 = neutral_q();
  std::vector<double> q = q0, qdot(flyt::kDofCount, 0.0), tau(flyt::kDofCount, 0.0);
  flyt::FlySenseInput in;
  in.q = q.data();
  in.qdot = qdot.data();
  in.torque = tau.data();
  sense_run(senses, in, 400);
  const auto base = sense_run(senses, in, 250);
  const std::size_t ctr = dof("lm_ctr_pitch");
  const double qw = 0.5;
  q[ctr] = q0[ctr] + qw;
  tau[ctr] = mb.dofs[ctr].stiffness_model * qw;
  sense_run(senses, in, 100);
  auto changed = sense_changed(senses, base, sense_run(senses, in, 250));
  for (const auto &label : changed)
    FLY_CHECK(label.rfind("dros_s_cs_", 0) != 0);
  tau[ctr] = fb.dofs[ctr].stiffness_model * qw;
  sense_run(senses, in, 100);
  changed = sense_changed(senses, base, sense_run(senses, in, 250));
  FLY_CHECK(changed.count("dros_s_cs_lm_trd_0") && !changed.count("dros_s_cs_lm_trv_0"));
  FLY_CHECK(all_start_with(changed, {"dros_s_cs_lm_", "dros_s_hp_lm_"}));
}

void test_fly_ingestion_lobe() {
  // the pharynx tastes the fluid the labellum drinks: only from a lobe that is open on a wet
  // surface, never from the other lobe's dry cuticle or a closed lobe
  flyt::FlySenses senses;
  senses.configure(flyt::all_sense_labels(true), true);
  std::vector<double> q = neutral_q(), qdot(flyt::kDofCount, 0.0), tau(flyt::kDofCount, 0.0);
  flyt::FlySenseInput in;
  in.q = q.data();
  in.qdot = qdot.data();
  in.torque = tau.data();
  const auto water = flyt::parse_substances("nm_substances: water=1");
  const auto sugar = flyt::parse_substances("nm_substances: sucrose=0.1 water=1");
  const auto cuticle = flyt::parse_substances("nm_substances: chc_711hd=1");
  const std::size_t open_l = dof("labellum_l_open"), open_r = dof("labellum_r_open");
  in.lobe_contact = {true, true};
  in.pump = 1.0;
  const auto window = [&] {
    sense_run(senses, in, 400);
    return sense_run(senses, in, 250);
  };
  // 1. left lobe on a female's cuticle, right lobe drinking: the pharynx tastes the right
  in.lobe_substance = {&cuticle, &water};
  q[open_l] = q[open_r] = 0.6;
  const auto plain = window();
  in.lobe_substance = {&cuticle, &sugar};
  auto changed = sense_changed(senses, plain, window());
  FLY_CHECK(changed.count("dros_s_grn_lphx_lso_sugar") &&
            changed.count("dros_s_grn_rphx_lso_sugar"));
  FLY_CHECK(all_start_with(changed, {"dros_s_grn_rlab_", "dros_s_grn_lphx_", "dros_s_grn_rphx_"}));
  // 2. sugar water at the closed left lobe, the open right lobe drinking water: no
  // pharyngeal sugar
  q[open_l] = 0.0;
  in.lobe_substance = {&water, &water};
  const auto closed = window();
  in.lobe_substance = {&sugar, &water};
  changed = sense_changed(senses, closed, window());
  FLY_CHECK(!changed.count("dros_s_grn_lphx_lso_sugar") &&
            !changed.count("dros_s_grn_rphx_lso_sugar"));
  FLY_CHECK(changed.count("dros_s_grn_llab_l_sugar"));
  FLY_CHECK(all_start_with(changed, {"dros_s_grn_llab_"}));
  // 3. both lobes drinking: the two fluids mix
  q[open_l] = 0.6;
  in.lobe_substance = {&water, &water};
  const auto both = window();
  in.lobe_substance = {&sugar, &water};
  changed = sense_changed(senses, both, window());
  FLY_CHECK(changed.count("dros_s_grn_lphx_lso_sugar"));
}

void test_fly_sense_input_checks() {
  // descriptions: case and whitespace tolerant; unknown names and bad entries reported
  std::vector<std::string> unknown;
  const auto t = flyt::parse_substances("NM_Substances:\tSucrose = 0.1\nWATER=1, bogus=2 nacl=x",
                                        &unknown);
  FLY_CHECK(t.any && near(t.c[flyt::kSucrose], 0.1) && near(t.c[flyt::kWater], 1.0) &&
            near(t.c[flyt::kNaCl], 0.0));
  FLY_CHECK(unknown == (std::vector<std::string>{"nacl=x", "bogus"}));
  unknown.clear();
  const auto o = flyt::parse_odours("nm_substances: water=1; Nm_Odours:  CO2 =2 , musk=1",
                                    &unknown);
  FLY_CHECK(o.any && near(o.c[flyt::kCo2Gas], 2.0));
  FLY_CHECK(unknown == (std::vector<std::string>{"musk"}));
  FLY_CHECK(flyt::parse_tagged("nm_substances: a= 1 b =2", "nm_substances") ==
            (std::map<std::string, double>{{"a", 1.0}, {"b", 2.0}}));
  // taste classes this model does not know stay unmapped (reported by configure)
  using flyt::Organ;
  FLY_CHECK(flyt::FlySenses::organ_of_group("grn_lf_ta25_bogus") == Organ::none);
  FLY_CHECK(flyt::FlySenses::organ_of_group("grn_llab_l_bogus") == Organ::none);
  FLY_CHECK(flyt::FlySenses::organ_of_group("grn_lf_ta25_ir52cd") == Organ::grn);
  FLY_CHECK(flyt::FlySenses::organ_of_group("grn_lphx_dcso_ir76b") == Organ::grn);
  // sensory channel_index: 0..n-1, each once
  const auto doc = [](const char *channels) {
    return nlohmann::json::parse(std::string(R"({"sensory_channels":)") + channels + "}");
  };
  const auto ok = flyt::parse_fly_sensory_labels(doc(
      R"([{"channel_index":1,"sensor_name":"b"},{"channel_index":0,"sensor_name":"a"}])"));
  FLY_CHECK(ok == (std::vector<std::string>{"a", "b"}));
  const auto rejects = [&](const char *channels, const char *message) {
    try {
      flyt::parse_fly_sensory_labels(doc(channels));
    } catch (const std::runtime_error &e) {
      return std::string(e.what()).find(message) != std::string::npos;
    }
    return false;
  };
  FLY_CHECK(rejects(R"([{"channel_index":0,"sensor_name":"a"},)"
                    R"({"channel_index":2,"sensor_name":"c"}])",
                    "channel_index 1 is missing"));
  FLY_CHECK(rejects(R"([{"channel_index":1,"sensor_name":"b"},)"
                    R"({"channel_index":2,"sensor_name":"c"}])",
                    "channel_index 0 is missing"));
  FLY_CHECK(rejects(R"([{"channel_index":0,"sensor_name":"a"},)"
                    R"({"channel_index":0,"sensor_name":"b"}])",
                    "appears twice"));
}

void test_fly_senses_dynamics() {
  std::vector<double> q = neutral_q(), qdot(flyt::kDofCount, 0.0), tau(flyt::kDofCount, 0.0);
  flyt::FlySenseInput in;
  in.q = q.data();
  in.qdot = qdot.data();
  in.torque = tau.data();
  // 1. photoreceptors start adapted to the first image the eye sees, also when it arrives
  // after the first steps (the eye cameras' first frame): no start-up burst
  {
    flyt::FlySenses senses;
    senses.configure(flyt::all_sense_labels(false), false);
    sense_run(senses, in, 50);  // no image yet
    std::vector<float> lit(3 * flyt::kOmmatidiumCount, 0.8f);
    flyt::FlySenseInput eyes = in;
    eyes.eye_rgb = {lit.data(), lit.data()};
    eyes.eye_frame = true;
    const int window = 106;  // 0.3 s real, the adaptation time constant
    const auto first = sum_prefix(senses, sense_run(senses, eyes, window), "dros_s_eye_");
    sense_run(senses, eyes, 800);
    const auto later = sum_prefix(senses, sense_run(senses, eyes, window), "dros_s_eye_");
    FLY_CHECK(later > 1000);
    FLY_CHECK(static_cast<double>(first) < 1.05 * static_cast<double>(later) &&
              static_cast<double>(first) > 0.95 * static_cast<double>(later));
  }
  flyt::FlySenses senses;
  senses.configure(flyt::all_sense_labels(true), true);
  sense_run(senses, in, 400);
  const auto base = sense_run(senses, in, 250);
  // 2. substrate vibration through the tarsus (TaTa velocity) drives that leg's club neurons
  for (int s = 0; s < 250; ++s) {
    in.tata_dot[2] = (s % 2 ? 1.0 : -1.0) * 3.0;  // lh, real rad/s
    senses.update(in);
  }
  const auto before = senses.counts();
  for (int s = 0; s < 250; ++s) {
    in.tata_dot[2] = (s % 2 ? 1.0 : -1.0) * 3.0;
    senses.update(in);
  }
  auto test = senses.counts();
  for (std::size_t i = 0; i < test.size(); ++i)
    test[i] -= before[i];
  auto changed = sense_changed(senses, base, test);
  FLY_CHECK(changed.count("dros_s_feco_lh_club_0"));
  FLY_CHECK(all_start_with(changed, {"dros_s_feco_lh_club_"}));
  in.tata_dot[2] = 0.0;
  sense_run(senses, in, 400);
  // 3. the tegula hair plate reads the wing out of its rest fold, from the wing's pose
  const std::size_t stroke = dof("lw_stroke");
  q[stroke] = 0.0;  // swept forward out of the fold
  changed = sense_changed(senses, base, sense_run(senses, in, 250));
  FLY_CHECK(changed.count("dros_s_teg_l_hp") && !changed.count("dros_s_teg_r_hp"));
  FLY_CHECK(all_start_with(changed, {"dros_s_teg_l_hp"}));
  q[stroke] = flyt::kDofs[stroke].neutral_rad;
  changed = sense_changed(senses, base, sense_run(senses, in, 250));
  FLY_CHECK(changed.empty());
}

// ---------------------------------------------------------------------------------------
// M7: the M4 networks' motor decoder (drosophila_mn_muscles_v1 through mn_outputs_*.csv),
// its population code and the per-sex muscle layer (D58).
struct M4Net {
  const char *dataset;
  const char *csv;
  const char *labels;
  bool male;
};
const M4Net kM4Nets[2] = {
    {"banc", "fly_data/mn_outputs_banc.csv",
     "../../configs/drosophila_banc_bio_channel_labels.json", false},
    {"malecns", "fly_data/mn_outputs_malecns.csv",
     "../../configs/drosophila_malecns_bio_channel_labels.json", true}};

std::vector<std::string> m4_output_labels(const M4Net &net) {
  std::ifstream in(net.labels);
  FLY_CHECK(in.good());
  const auto doc = nlohmann::json::parse(in);
  FLY_CHECK(doc["connectome_labels"]["motor_contract"].get<std::string>() ==
            flyt::kFlyBioMotorContract);
  return flyt::parse_fly_output_labels(doc);
}

std::vector<std::string> split_words(const std::string &text) {
  std::vector<std::string> out;
  std::istringstream in(text);
  for (std::string w; in >> w;)
    out.push_back(w);
  return out;
}

void test_fly_mn_outputs_match_sources() {
  // the compiled table is both CSVs, row for row, in each network's output order
  int row = 0;
  for (const auto &net : kM4Nets) {
    const auto csv = read_csv(net.csv);
    const auto &head = csv[0];
    auto col = [&](const char *name) {
      const auto it = std::find(head.begin(), head.end(), name);
      assert(it != head.end());
      return static_cast<std::size_t>(it - head.begin());
    };
    const auto labels = m4_output_labels(net);
    FLY_CHECK(labels.size() + 1 == csv.size());
    for (std::size_t i = 1; i < csv.size(); ++i, ++row) {
      const auto &r = flyt::kMnOutputs[row];
      const auto &c = csv[i];
      FLY_CHECK(std::string(r.dataset) == net.dataset);
      FLY_CHECK(c[col("output_index")] == std::to_string(i - 1));
      FLY_CHECK(c[col("label")] == r.label && c[col("cell_type")] == r.cell_type &&
                c[col("side")] == r.side && c[col("effector")] == r.effector &&
                c[col("peripheral_target")] == r.peripheral_target &&
                c[col("dofs")] == r.dofs && c[col("model_units")] == r.model_units &&
                c[col("class")] == r.cls && c[col("action")] == r.action &&
                c[col("confidence")] == r.confidence);
      FLY_CHECK(labels[i - 1] == r.label);
      FLY_CHECK(flyt::mn_output_row(r.label) == row);
    }
  }
  FLY_CHECK(row == flyt::kMnOutputRows);
  FLY_CHECK(flyt::mn_output_row("MN:nothing:L:1") == -1);
  // the per-sex motor constants are the body specs'
  for (int sex = 0; sex < 2; ++sex) {
    std::ifstream in(sex ? "../../protos/meshes/drosophila_melanogaster/body_spec_male.json"
                         : "../../protos/meshes/drosophila_melanogaster/body_spec.json");
    FLY_CHECK(in.good());
    const auto spec = nlohmann::json::parse(in);
    const auto &b = flyt::motor_body(sex == 1);
    FLY_CHECK(spec["sex"].get<std::string>() == b.sex);
    FLY_CHECK(near(spec["total_mass_real_g"].get<double>(), b.mass_real_g, 1e-15));
    for (int k = 0; k < 3; ++k) {
      FLY_CHECK(near(spec["com_real_mm"][k].get<double>(), b.com_real_mm[k], 1e-12));
      FLY_CHECK(near(spec["wing"]["hinge_left_real_mm"][k].get<double>(),
                     b.wing_hinge_left_real_mm[k], 1e-12));
      FLY_CHECK(near(spec["wing"]["hinge_right_real_mm"][k].get<double>(),
                     b.wing_hinge_right_real_mm[k], 1e-12));
    }
    FLY_CHECK(near(spec["wing"]["length_real_mm"].get<double>(), b.wing_length_real_mm, 1e-12));
    const auto &strips = spec["wing"]["strips_real_mm"];
    FLY_CHECK(strips.size() == static_cast<std::size_t>(flyt::kWingStrips));
    for (int i = 0; i < flyt::kWingStrips; ++i)
      FLY_CHECK(near(strips[i][0].get<double>(), b.wing_strips_real_mm[i][0], 1e-12) &&
                near(strips[i][1].get<double>(), b.wing_strips_real_mm[i][1], 1e-12));
    int d = 0;
    for (const auto &j : spec["dofs"]) {
      if (!j.contains("motor") || !j["motor"].is_string())
        continue;  // passive tarsal joints
      FLY_CHECK(j["motor"].get<std::string>() == flyt::kDofs[d].motor);
      FLY_CHECK(near(j["max_torque_model"].get<double>(), b.dofs[d].max_torque_model, 1e-15));
      FLY_CHECK(near(j["stiffness_model"].get<double>(), b.dofs[d].stiffness_model, 1e-15));
      ++d;
    }
    FLY_CHECK(d == flyt::kDofCount);
    const auto &pd = spec["proboscis"]["dofs"];
    for (int i = 0; i < flyt::kProboscisDofCount; ++i)
      FLY_CHECK(near(pd[i]["muscle_torque_unit_model"].get<double>(), b.proboscis_unit_model[i],
                     1e-15));
    // D30: the male's legs are the female model at the length ratio (forces x r^3)
    const double r = sex ? spec["muscles"]["length_ratio_to_reference"].get<double>() : 1.0;
    FLY_CHECK(near(b.muscle_length_ratio, r, 1e-15));
    FLY_CHECK(near(b.muscle_force_ratio, r * r * r, 1e-15));
    FLY_CHECK(near(b.length_ratio, spec["length_ratio_to_female"].get<double>(), 1e-15));
  }
  FLY_CHECK(flyt::motor_body(true).muscle_length_ratio < 1.0);
}

void test_fly_mn_label_parsing() {
  auto p = flyt::parse_mn_label("MN:DProN5:R:720575941530511747");
  FLY_CHECK(p.ok && p.type == "DProN5" && p.cls.empty() && p.side == "right" &&
            p.id == "720575941530511747");
  p = flyt::parse_mn_label("MN:MNx02:MNx:L:10047");  // male CNS: class token, short id
  FLY_CHECK(p.ok && p.type == "MNx02" && p.cls == "MNx" && p.side == "left" && p.id == "10047");
  p = flyt::parse_mn_label("MN:Ti-extensor-MN:R:800158");
  FLY_CHECK(p.ok && p.type == "Ti-extensor-MN" && p.side == "right" && p.id == "800158");
  p = flyt::parse_mn_label("MN:EFFabg10:U:720575941000000001");
  FLY_CHECK(p.ok && p.side == "unresolved");
  for (const char *bad : {"", "MN:", "MN:a:L", "MN::L:1", "MN:a::L:1", "MN:a:Q:1", "MN:a:l:1",
                          "MN:a:L:", "MN:a:L:12x", "MN:a:b:c:L:1", "mn:a:L:1",
                          "dros_o_005_720575941493231536", "DN:a:L:1"})
    FLY_CHECK(!flyt::parse_mn_label(bad).ok);
  // every table label parses, and its side and class agree with the table's
  for (int r = 0; r < flyt::kMnOutputRows; ++r) {
    const auto &row = flyt::kMnOutputs[r];
    const auto parsed = flyt::parse_mn_label(row.label);
    FLY_CHECK(parsed.ok && parsed.side == row.side);
    FLY_CHECK(parsed.cls.empty() || parsed.cls == row.cls);
  }
}

// Resolution of every output of both networks, by one decoder.
void test_fly_mn_decoder() {
  struct Expect {
    std::size_t leg, wing, proboscis, none, direct;
    std::map<std::string, std::size_t> inert;
  };
  const Expect expect[2] = {
      {357, 60, 57, 253, 78,
       {{"unresolved_side", 111}, {"neck_direction_untabled", 49},
        {"abdomen_direction_untabled", 57}, {"leg_direction_untabled", 34},
        {"wing_class_unknown", 2}}},
      {347, 52, 44, 321, 73,
       {{"unresolved_side", 182}, {"neck_direction_untabled", 33},
        {"abdomen_direction_untabled", 76}, {"leg_direction_untabled", 20},
        {"leg_muscle_unidentified", 10}}}};
  // leg_of_motor and leg_is_right against a literal table, so the per-row leg check below
  // does not rest on the decoder's own helper alone
  const std::pair<const char *, flyt::Leg> legs[] = {
      {"lf_fti", flyt::Leg::lf}, {"lm_fti", flyt::Leg::lm}, {"lh_fti", flyt::Leg::lh},
      {"rf_fti", flyt::Leg::rf}, {"rm_fti", flyt::Leg::rm}, {"rh_fti", flyt::Leg::rh}};
  for (const auto &[motor, leg] : legs) {
    FLY_CHECK(flyt::leg_of_motor(motor) == leg);
    FLY_CHECK(flyt::leg_is_right(leg) == (motor[0] == 'r'));
  }
  FLY_CHECK(flyt::leg_of_motor("rostrum_pitch") == flyt::Leg::count);
  FLY_CHECK(flyt::leg_of_motor("lfx_fti") == flyt::Leg::count);
  for (int n = 0; n < 2; ++n) {
    const auto labels = m4_output_labels(kM4Nets[n]);
    const auto map = flyt::FlyMotorMap::from_labels(labels);
    FLY_CHECK(map.outputs.size() == labels.size());
    FLY_CHECK(map.leg == expect[n].leg && map.wing == expect[n].wing &&
              map.proboscis == expect[n].proboscis && map.none == expect[n].none);
    std::size_t inert = 0, direct = 0;
    for (const auto &[reason, outputs] : map.inert) {
      FLY_CHECK(expect[n].inert.count(reason) && expect[n].inert.at(reason) == outputs.size());
      inert += outputs.size();
    }
    FLY_CHECK(inert == map.none && map.inert.size() == expect[n].inert.size());
    for (std::size_t o = 0; o < labels.size(); ++o) {
      const auto &spec = map.outputs[o];
      FLY_CHECK(spec.table_row >= 0);
      const auto &row = flyt::kMnOutputs[spec.table_row];
      FLY_CHECK(labels[o] == row.label && spec.dataset == kM4Nets[n].dataset);
      FLY_CHECK(spec.side == row.side && spec.root_id == flyt::parse_mn_label(row.label).id);
      FLY_CHECK((spec.effector == flyt::Effector::none) == !spec.inert.empty());
      const std::string side = row.side, effector = row.effector, target = row.peripheral_target;
      const auto dofs = split_words(row.dofs), units = split_words(row.model_units);
      if (side == "unresolved") {
        FLY_CHECK(spec.inert == "unresolved_side");
        continue;
      }
      if (effector == "leg_muscle" && !dofs.empty()) {
        // the leg is the one the CSV's DOFs name, on the MN's own side
        FLY_CHECK(spec.leg == flyt::leg_of_motor(dofs[0]) || spec.inert == "leg_direction_untabled");
        if (spec.effector == flyt::Effector::leg_muscle)
          FLY_CHECK(flyt::leg_is_right(spec.leg) == (side == "right"));
        if (!units.empty()) {
          FLY_CHECK(spec.effector == flyt::Effector::leg_muscle && spec.direct_dof < 0);
          FLY_CHECK(spec.muscles.size() == units.size());
          for (std::size_t k = 0; k < units.size(); ++k)
            FLY_CHECK(flyt::kMuscles[spec.muscles[k]].name == units[k]);
        } else if (target == "femur_reductor_muscle") {
          FLY_CHECK(spec.inert == "leg_direction_untabled");
        } else {
          FLY_CHECK(spec.effector == flyt::Effector::leg_muscle && spec.muscles.empty());
          FLY_CHECK(dofs.size() == 1 && spec.direct_dof == flyt::dof_index(dofs[0]));
          const double sign = target == "tarsus_levator_muscle" ? -1.0 : 1.0;
          FLY_CHECK(dofs[0].substr(2) == "_tita" && spec.direct_sign == sign);
          ++direct;
        }
        const bool fast = spec.cell_type.find("FETi") != std::string::npos;
        const bool slow = spec.cell_type.find("SETi") != std::string::npos;
        FLY_CHECK(spec.kinetics == (fast   ? flyt::MnKinetics::fast
                                    : slow ? flyt::MnKinetics::slow
                                           : flyt::MnKinetics::intermediate));
      } else if (effector == "leg_muscle") {
        FLY_CHECK(spec.inert == "leg_muscle_unidentified");
      } else if (effector == "wing") {
        if (spec.effector == flyt::Effector::wing)
          FLY_CHECK(spec.flight_class == flyt::flight_class_named(row.cls));
        else
          FLY_CHECK(std::string(row.cls).empty() && spec.inert == "wing_class_unknown");
      } else if (effector == "proboscis") {
        FLY_CHECK(spec.effector == flyt::Effector::proboscis &&
                  spec.proboscis_class == flyt::proboscis_class_named(row.cls));
      } else {
        FLY_CHECK(spec.inert == effector + "_direction_untabled");
      }
    }
    FLY_CHECK(direct == expect[n].direct);
  }
  // one decoder for both sexes: each network's labels are absent from the other's table
  // rows, and an M4 label wins over the root-id path
  const auto banc = m4_output_labels(kM4Nets[0]);
  const auto male = m4_output_labels(kM4Nets[1]);
  for (const auto &l : banc)
    FLY_CHECK(std::find(male.begin(), male.end(), l) == male.end());
  FLY_CHECK(flyt::resolve_label(male[0]).dataset == "malecns" &&
            flyt::resolve_label(banc[0]).dataset == "banc");
  // an MN label in neither table is inert ("unmapped"); a DN label is not an MN
  FLY_CHECK(flyt::resolve_label("MN:XYZ1:L:123").inert == "unmapped");
  // a malformed MN label (extra ':' field) is inert and reported too
  FLY_CHECK(flyt::resolve_label("MN:XYZ1:a:b:L:123").inert == "unmapped");
  FLY_CHECK(flyt::resolve_label("DN:DNa01:L:123").inert.empty());
  // the male's MN2D annotated on muscle m4b follows its class (rostrum), flagged
  bool flagged = false;
  for (const auto &l : male) {
    const auto s = flyt::resolve_label(l);
    if (s.peripheral_target == "proboscis_m4b_muscle" && s.cell_type.find("MN2D") == 0) {
      FLY_CHECK(s.proboscis_class == flyt::proboscis_class_of("MN2D"));
      FLY_CHECK(s.flags.find("TARGET_CLASS_CONFLICT") != std::string::npos);
      flagged = true;
    }
  }
  FLY_CHECK(flagged);
}

// Each MN drives its own muscle only: driven alone, a leg MN moves only the DOFs its
// muscle spans on its own leg, a wing MN only its class on its side, a proboscis MN only
// its class's joints, and an inert MN nothing.
void test_fly_mn_own_muscles_only() {
  const std::vector<double> q = neutral_q(), qdot(flyt::kDofCount, 0.0);
  for (const auto &net : kM4Nets) {
    const auto labels = m4_output_labels(net);
    const auto map = flyt::FlyMotorMap::from_labels(labels);
    std::vector<double> excite(labels.size(), 0.0);
    {
      flyt::FlyLegMuscles legs(map, net.male);
      const auto tau = leg_torque(legs, excite, 20);
      FLY_CHECK(std::all_of(tau.begin(), tau.end(), [](double v) { return v == 0.0; }));
    }
    for (std::size_t o = 0; o < labels.size(); ++o) {
      const auto &spec = map.outputs[o];
      excite.assign(labels.size(), 0.0);
      excite[o] = 1.0;
      flyt::FlyLegMuscles legs(map, net.male);
      const auto tau = leg_torque(legs, excite, 15);
      std::set<std::size_t> allowed;
      if (spec.direct_dof >= 0)
        allowed.insert(static_cast<std::size_t>(spec.direct_dof));
      for (int m : spec.muscles)
        for (int d = 0; d < flyt::kMuscles[m].dof_count; ++d)
          allowed.insert(dof(flyt::leg_dof(spec.leg, flyt::kMuscles[m].dofs[d].dof)));
      bool moved = false;
      for (std::size_t i = 0; i < tau.size(); ++i) {
        if (!allowed.count(i))
          FLY_CHECK(tau[i] == 0.0);
        moved = moved || tau[i] != 0.0;
      }
      FLY_CHECK(moved == (spec.effector == flyt::Effector::leg_muscle));
      for (std::size_t i : allowed)  // the MN's own leg
        FLY_CHECK(std::string(flyt::kDofs[i].motor).substr(0, 2) ==
                  flyt::kLegPrefix[static_cast<int>(spec.leg)]);
      if (spec.direct_dof >= 0)  // tarsal muscles: the tabled direction
        FLY_CHECK(tau[static_cast<std::size_t>(spec.direct_dof)] * spec.direct_sign > 0.0);
      // proboscis
      flyt::FlyProboscisMuscles prob(map, net.male);
      std::vector<double> ptau(flyt::kDofCount, 0.0);
      for (int s = 0; s < 15; ++s) {
        std::fill(ptau.begin(), ptau.end(), 0.0);
        prob.step(excite, 8.0, ptau.data());
      }
      const bool positioning = spec.effector == flyt::Effector::proboscis &&
                               flyt::proboscis_effect_of(spec.proboscis_class) >= 0 &&
                               std::string(flyt::kProboscisMuscles[spec.proboscis_class].name) !=
                                   "MN8";
      std::size_t touched = 0;
      for (int i = 0; i < flyt::kDofCount; ++i)
        if (ptau[static_cast<std::size_t>(i)] != 0.0) {
          ++touched;
          FLY_CHECK(flyt::proboscis_unit(flyt::kDofs[i].motor) > 0.0);
        }
      FLY_CHECK((touched > 0) == positioning);
      FLY_CHECK((prob.activation(o) > 0.0) == (spec.effector == flyt::Effector::proboscis));
      // wings
      flyt::FlyWingMuscles wings(map);
      wings.set_sex(net.male);
      wings.configure(map);
      for (int s = 0; s < 15; ++s)
        wings.step(excite, 8.0);
      const bool wing = spec.effector == flyt::Effector::wing;
      const bool power = wing && flyt::kFlightMuscles[static_cast<std::size_t>(spec.flight_class)]
                                         .group == flyt::FlightGroup::power;
      FLY_CHECK((wings.power() > 0.0) == power);
      for (int right = 0; right < 2; ++right)
        for (std::size_t c = 0; c < flyt::kFlightMuscles.size(); ++c) {
          const bool own = wing && !power && static_cast<int>(c) == spec.flight_class &&
                           (right == 1) == (spec.side == "right");
          FLY_CHECK((wings.activation(right == 1, static_cast<int>(c)) > 0.0) == own);
        }
    }
  }
}

// Population code: the MNs of a muscle share its peak force (D58).
void test_fly_mn_population_code() {
  for (int n = 0; n < 2; ++n) {
    const auto labels = m4_output_labels(kM4Nets[n]);
    const auto map = flyt::FlyMotorMap::from_labels(labels);
    std::map<std::pair<int, int>, std::vector<std::size_t>> pools;
    for (std::size_t o = 0; o < map.outputs.size(); ++o) {
      const auto &s = map.outputs[o];
      FLY_CHECK(s.shares.size() == s.muscles.size());
      for (std::size_t k = 0; k < s.muscles.size(); ++k)
        pools[{static_cast<int>(s.leg), s.muscles[k]}].push_back(o);
    }
    FLY_CHECK(!pools.empty());
    for (const auto &[key, members] : pools) {
      double total = 0.0;
      for (std::size_t o : members) {
        const auto &s = map.outputs[o];
        for (std::size_t k = 0; k < s.muscles.size(); ++k)
          if (s.muscles[k] == key.second)
            total += s.shares[k];
        FLY_CHECK(s.pool == static_cast<int>(members.size()));
      }
      FLY_CHECK(near(total, 1.0, 1e-12));
    }
    // the tibia extensor of every leg: FETi 0.9 / SETi 0.1 (BANC); the male CNS types it
    // only as "Ti extensor MN", so its two MNs share equally
    const int ext = flyt::muscle_index("LFTibia_extensor_93932");
    for (int leg = 0; leg < 6; ++leg) {
      const auto &members = pools[{leg, ext}];
      FLY_CHECK(members.size() == 2);
      for (std::size_t o : members) {
        const auto &s = map.outputs[o];
        const double want = n == 1 ? 0.5 : s.kinetics == flyt::MnKinetics::fast ? 0.9 : 0.1;
        FLY_CHECK(near(s.shares[0], want, 1e-12));
      }
    }
  }
  // recruitment: one MN of the lf tibia flexor pool gives 1/n of the whole pool's torque,
  // and the whole pool at full activation stays within the muscle's peak force
  const auto labels = m4_output_labels(kM4Nets[0]);
  const auto map = flyt::FlyMotorMap::from_labels(labels);
  const int flex = flyt::muscle_index("LFTibia_flex_93434");
  std::vector<std::size_t> pool;
  for (std::size_t o = 0; o < map.outputs.size(); ++o)
    if (map.outputs[o].leg == flyt::Leg::lf && map.outputs[o].muscles.size() == 1 &&
        map.outputs[o].muscles[0] == flex)
      pool.push_back(o);
  FLY_CHECK(pool.size() == 17);  // 12 accessory + 5 tibia flexor MNs (BANC v888)
  std::vector<double> one(labels.size(), 0.0), all(labels.size(), 0.0);
  one[pool[0]] = 1.0;
  for (std::size_t o : pool)
    all[o] = 1.0;
  const auto t1 = leg_torque(map, one, 400);
  flyt::FlyLegMuscles legs(map);
  const auto ta = leg_torque(legs, all, 400);
  const std::size_t fti = dof("lf_fti");
  FLY_CHECK(ta[fti] > 0.0 && near(t1[fti], ta[fti] / 17.0, 1e-9 * std::fabs(ta[fti])));
  double force = 0.0;
  for (std::size_t u = 0; u < legs.units(); ++u)
    if (legs.unit(u).muscle == flex && legs.unit(u).leg == flyt::Leg::lf)
      force += legs.unit(u).reading.force_uN;
  FLY_CHECK(force > 0.0 && force <= flyt::kMuscles[flex].peak_force_uN * (1.0 + 1e-9));
  // the lf long tendon muscle (8 MNs) at full drive gives the whole muscle's unit on lf_tita
  std::vector<double> ltm(labels.size(), 0.0);
  std::size_t n_ltm = 0;
  for (std::size_t o = 0; o < map.outputs.size(); ++o)
    if (map.outputs[o].peripheral_target == "long_tendon_muscle" &&
        map.outputs[o].leg == flyt::Leg::lf) {
      ltm[o] = 1.0;
      ++n_ltm;
    }
  FLY_CHECK(n_ltm == 8);
  const std::size_t tita = dof("lf_tita");
  const double unit = flyt::direct_muscle_unit(static_cast<int>(tita), 1.0, false);
  const auto tl = leg_torque(map, ltm, 600);
  FLY_CHECK(unit > 0.0 && tl[tita] > 0.99 * std::min(unit, flyt::kDofs[tita].max_torque_model));
  // proboscis: the right MN3 pool has 3 MNs in BANC v888 (m3l x2, m3m), the left 2
  for (const auto &s : map.outputs)
    if (s.effector == flyt::Effector::proboscis &&
        std::string(flyt::kProboscisMuscles[s.proboscis_class].name) == "MN3")
      FLY_CHECK(s.pool == (s.side == "right" ? 3 : 2));
  // ... and each whole pool gives its class's full one-side drive, whatever its size: the
  // BANC right MN3 pool (3 MNs) and left (2), and the male's 3 + 3, all reach -1 x the
  // haustellum unit
  for (const auto &net : kM4Nets) {
    const auto net_map = flyt::FlyMotorMap::from_labels(m4_output_labels(net));
    const flyt::FlyProboscisMuscles prob(net_map, net.male);
    const int haus = flyt::dof_index("haustellum_pitch");
    const double haus_unit = flyt::proboscis_unit("haustellum_pitch", net.male);
    double sum[2] = {0.0, 0.0};
    int members[2] = {0, 0};
    for (const auto &unit : prob.units()) {
      if (std::string(flyt::kProboscisMuscles[unit.cls].name) != "MN3")
        continue;
      ++members[unit.right ? 1 : 0];
      for (const auto &term : unit.terms)
        if (term.dof == haus)
          sum[unit.right ? 1 : 0] += term.per_unit;
    }
    FLY_CHECK(haus_unit > 0.0 && members[0] > 0 && members[1] > 0);
    for (int side = 0; side < 2; ++side)
      FLY_CHECK(near(sum[side], -haus_unit, 1e-12 * haus_unit));
  }
}

// The male body: his own muscle constants, never the female's (D58).
void test_fly_muscles_per_sex() {
  const auto labels = m4_output_labels(kM4Nets[0]);
  const auto map = flyt::FlyMotorMap::from_labels(labels);
  const double r = flyt::motor_body(true).muscle_length_ratio;
  // a few leg MNs at half drive: every torque of the male is the female's x r^4 (D30)
  std::vector<double> excite(labels.size(), 0.0);
  int picked = 0;
  for (std::size_t o = 0; o < map.outputs.size() && picked < 12; ++o)
    if (map.outputs[o].effector == flyt::Effector::leg_muscle && map.outputs[o].direct_dof < 0 &&
        o % 7 == 0) {
      excite[o] = 0.5;
      ++picked;
    }
  FLY_CHECK(picked == 12);
  flyt::FlyLegMuscles female(map, false), male(map, true);
  FLY_CHECK(!female.male() && male.male());
  const auto tf = leg_torque(female, excite, 60);
  const auto tm = leg_torque(male, excite, 60);
  int nonzero = 0;
  for (std::size_t i = 0; i < tf.size(); ++i) {
    FLY_CHECK(near(tm[i], tf[i] * std::pow(r, 4), 1e-9 * std::fabs(tf[i]) + 1e-30));
    nonzero += tf[i] != 0.0;
  }
  FLY_CHECK(nonzero > 4);
  // tarsal muscles: each sex's joint spring sets the drive
  const int tita = flyt::dof_index("lf_tita");
  FLY_CHECK(near(flyt::direct_muscle_unit(tita, 1.0, true) / flyt::direct_muscle_unit(tita, 1.0, false),
                 flyt::kDofPassiveMale[tita].stiffness_model /
                     flyt::kDofPassiveFemale[tita].stiffness_model,
                 1e-12));
  // a whole leg's muscles at full drive stay within the male motors' rating (the clamps are
  // the male's, kDofPassiveMale; muscles and ratings both scale as r^4)
  std::vector<double> full(labels.size(), 0.0);
  for (std::size_t o = 0; o < map.outputs.size(); ++o)
    if (map.outputs[o].leg == flyt::Leg::rm)
      full[o] = 1.0;
  flyt::FlyLegMuscles hard(map, true);
  const auto th = leg_torque(hard, full, 300);
  for (int i = 0; i < flyt::kDofCount; ++i)
    FLY_CHECK(std::fabs(th[static_cast<std::size_t>(i)]) <=
              flyt::kDofPassiveMale[i].max_torque_model * (1.0 + 1e-12));
  // proboscis: the male's own torque units
  std::vector<double> mn9(labels.size(), 0.0);
  for (std::size_t o = 0; o < map.outputs.size(); ++o)
    if (map.outputs[o].effector == flyt::Effector::proboscis &&
        std::string(flyt::kProboscisMuscles[map.outputs[o].proboscis_class].name) == "MN9")
      mn9[o] = 1.0;
  double p[2] = {0.0, 0.0};
  for (int sex = 0; sex < 2; ++sex) {
    flyt::FlyProboscisMuscles prob(map, sex == 1);
    std::vector<double> t(flyt::kDofCount, 0.0);
    for (int s = 0; s < 200; ++s) {
      std::fill(t.begin(), t.end(), 0.0);
      prob.step(mn9, 8.0, t.data());
    }
    p[sex] = t[dof("rostrum_pitch")];
  }
  FLY_CHECK(p[0] > 0.0 && near(p[1] / p[0], flyt::kProboscisUnitMale[0] / flyt::kProboscisUnitFemale[0],
                               1e-9));
  // wings: the male beats faster (Froude-similar, D30) and hovers on his own wing and mass
  const auto hm = flyt::hover_kinematics(true);
  FLY_CHECK(near(hm.frequency_hz, flyt::HoverKinematics{}.frequency_hz /
                                      std::sqrt(flyt::motor_body(true).length_ratio),
                 1e-12));
  FLY_CHECK(near(flyt::hover_kinematics(false).frequency_hz, 218.0, 1e-12));
  for (int sex = 0; sex < 2; ++sex) {
    const auto &fly = flyt::motor_body(sex == 1);
    const auto hover = flyt::hover_kinematics(sex == 1);
    flyt::FlyWingMuscles wm(flyt::FlyMotorMap{}, hover);
    for (std::size_t c = 0; c < flyt::kFlightMuscles.size(); ++c)
      for (bool right : {false, true})
        wm.set_activation(right, static_cast<int>(c), flyt::kFlightMuscles[c].hover_activation);
    wm.set_power(hover.power_excitation);
    const double s = flyt::kBodyScale * 1e-3;
    const flyt::Vec3 com{fly.com_real_mm[0] * s, fly.com_real_mm[1] * s, fly.com_real_mm[2] * s};
    flyt::Vec3 force{0, 0, 0}, moment{0, 0, 0};
    for (int side = 0; side < 2; ++side) {
      const auto f = flyt::wing_force(wm.envelope(side == 1), side == 1, hover, {}, {}, 32, 4, fly);
      const double *h = side ? fly.wing_hinge_right_real_mm : fly.wing_hinge_left_real_mm;
      const flyt::Vec3 hinge{h[0] * s, h[1] * s, h[2] * s};
      force = flyt::v_add(force, f.force);
      moment = flyt::v_add(moment,
                           flyt::v_add(f.moment, flyt::v_cross(flyt::v_sub(hinge, com), f.force)));
    }
    const double weight = fly.mass_real_g * 1e-3 * std::pow(flyt::kBodyScale, 3) * 9.81;
    const double tilt = flyt::deg(hover.stroke_plane_deg);
    const double lift = force[0] * std::sin(tilt) + force[2] * std::cos(tilt);
    FLY_CHECK(lift / weight > 0.9 && lift / weight < 1.3);
    const double span = fly.wing_length_real_mm * flyt::kBodyScale * 1e-3;
    FLY_CHECK(std::fabs(moment[1]) / (weight * span) < 0.01);
  }
}

int main() {
  using nm_webots::InjectionResult;

  assert(nm_webots::kSameFrameRetryWindow == std::chrono::seconds(120));
  assert(nm_webots::classify_injection_failure(true, 0) ==
         InjectionResult::retryable_failure);
  for (const long status : {408L, 425L, 429L, 500L, 503L, 599L})
    assert(nm_webots::classify_injection_failure(false, status) ==
           InjectionResult::retryable_failure);
  for (const long status : {0L, 400L, 401L, 403L, 404L, 422L, 600L})
    assert(nm_webots::classify_injection_failure(false, status) ==
           InjectionResult::permanent_failure);

  const long expected_delays[] = {250, 500, 1000, 2000, 4000, 8000, 16000, 16000};
  for (std::uint32_t index = 0; index < 8; ++index)
    assert(nm_webots::same_frame_retry_delay(index) ==
           std::chrono::milliseconds(expected_delays[index]));

  // A permanent rejection parks the session: 30 s, doubling to a 10 min cap,
  // so a network registered or granted later is picked up without a restart.
  const long parked_s[] = {30, 30, 60, 120, 240, 480, 600, 600, 600};
  for (std::uint32_t rejections = 0; rejections < 9; ++rejections)
    assert(nm_webots::parked_session_delay(rejections) ==
           std::chrono::seconds(parked_s[rejections]));

  nm_webots::CoalescedFrameMetrics metrics;
  auto empty = metrics.take_snapshot();
  assert(empty.count == 0);
  assert(empty.total == 0);

  metrics.record_replacement(101);
  metrics.record_replacement(102);
  auto first_batch = metrics.take_snapshot();
  assert(first_batch.count == 2);
  assert(first_batch.first_step == 101);
  assert(first_batch.last_step == 102);
  assert(first_batch.total == 2);

  metrics.record_replacement(109);
  auto second_batch = metrics.take_snapshot();
  assert(second_batch.count == 1);
  assert(second_batch.first_step == 109);
  assert(second_batch.last_step == 109);
  assert(second_batch.total == 3);

  // The shared API bridge must turn admitted muscle-channel output into a
  // physical spine command; neutral channels must not generate movement.
  std::vector<std::string> worm_names;
  for (int segment = 1; segment <= 8; ++segment) {
    std::ostringstream suffix;
    suffix << std::setw(2) << std::setfill('0') << segment;
    worm_names.push_back("celegans_spine_" + suffix.str());
    for (const char *group : {"MDL", "MDR", "MVL", "MVR"})
      worm_names.push_back("celegans_o_001_" + std::string(group) + suffix.str());
  }
  nm_webots::CelegansSpineEffectors worm(32.0f);
  worm.discover(worm_names);
  assert(worm.active());
  std::vector<float> worm_commands(worm_names.size(), 0.5f);
  worm.apply(worm_commands);
  assert(std::fabs(worm_commands[0] - 0.5f) < 0.0001f);
  worm_commands[3] = 0.75f;  // MVL01
  worm_commands[4] = 0.75f;  // MVR01
  for (int step = 0; step < 6; ++step)
    worm.apply(worm_commands);
  assert(worm_commands[0] > 0.52f);

  std::vector<std::string> fly_names;
  for (int channel = 0; channel < 16; ++channel)
    fly_names.push_back("dros_o_" + std::to_string(channel) + "_motor");
  fly_names.push_back("wing_left_flap");
  fly_names.push_back("wing_right_flap");
  for (const char *side : {"left", "right"})
    for (const char *position : {"front", "mid", "rear"})
      for (const char *joint : {"coxa", "femur", "tibia", "tarsus"})
        fly_names.push_back("leg_" + std::string(side) + "_" + position + "_" + joint);
  nm_webots::FlyEffectors fly;
  fly.discover(fly_names);
  assert(fly.active());
  std::vector<float> fly_commands(fly_names.size(), 0.5f);
  assert(fly.apply(fly_commands, 8.0f) == 0.0f);
  for (int channel = 0; channel < 8; ++channel)
    fly_commands[channel] = 0.75f;
  const float fly_activity = fly.apply(fly_commands, 8.0f);
  assert(fly_activity > 0.0f && fly_activity <= 1.0f);
  assert(std::fabs(fly_commands[16] - 0.5f) > 0.001f);
  assert(std::any_of(fly_commands.begin() + 18, fly_commands.end(),
                     [](float value) { return std::fabs(value - 0.5f) > 0.001f; }));
  for (int channel = 0; channel < 8; ++channel)
    fly_commands[channel] = 0.5f;
  assert(fly.apply(fly_commands, 8.0f) == 0.0f);

  test_deferral_contract();
  test_nao_channel_names();
  test_nao_standing_default();
  test_nao_vote_and_hysteresis();
  test_nao_pause_and_posture();
  test_nao_motion_helpers();
  test_nao_senses();
  test_nao_fall_recovery();
  test_nao_reset_place();
  test_nao_label_contract();
  test_nao_led_drive();
  test_nao_joint_drive();
  test_nao_hearing();
  test_nao_hearing_no_subnormals();
  test_nao_voice();
  test_nao_audio_path();
  test_camera_sampling();
  test_fly_tables_match_sources();
  test_fly_label_contract();
  test_fly_body_selection();
  test_fly_activation_and_hill();
  test_fly_leg_muscles();
  test_fly_wings();
  test_fly_proboscis();
  test_fly_sense_tables_match_csv();
  test_fly_substance_parsing();
  test_fly_senses_resolve();
  test_fly_senses_selectivity();
  test_fly_jo_mirror();
  test_fly_tita_sign();
  test_fly_senses_per_sex();
  test_fly_ingestion_lobe();
  test_fly_sense_input_checks();
  test_fly_senses_dynamics();
  test_fly_mn_outputs_match_sources();
  test_fly_mn_label_parsing();
  test_fly_mn_decoder();
  test_fly_mn_own_muscles_only();
  test_fly_mn_population_code();
  test_fly_muscles_per_sex();
  test_air_odour_field();
  test_sonar_rays();
  std::cout << "fly muscle layer and senses: " << g_fly_checks << " checks passed" << std::endl;
  std::cout << "nm_api_robot_controller tests passed" << std::endl;
}
