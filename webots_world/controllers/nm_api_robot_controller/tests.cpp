// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#include "coalesced_frame_metrics.hpp"
#include "exploration_gate.hpp"
#include "inference_retry_policy.hpp"
#include "nao_effectors.hpp"
#include "nao_joint_drive.hpp"
#include "nao_led_drive.hpp"
#include "nao_label_contract.hpp"
#include "nao_safety.hpp"
#include "nao_senses.hpp"
#include "neural_effectors.hpp"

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
  // Up vectors derived from Webots R2025a accelerometer readings, (ax,-ay,-az).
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
  // are never put back on a pad the other may be standing on; leaving the
  // reset bounds or dropping through the floor goes home.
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
  // The full-body network: 250 DeviceMapper channels plus the inertial unit,
  // 40 motors plus 17 LED channels.
  assert(set.sensory.size() == 253);
  assert(set.outputs.size() == 57);
  assert(set.source_sha256.size() == 64);
  assert(set.cameras.size() == 2);
  for (const auto &camera : set.cameras) {
    assert(camera.camera == "CameraBottom" || camera.camera == "CameraTop");
    assert(camera.cols == 8 && camera.rows == 6);
  }
  std::size_t events = 0;
  for (const auto &label : set.sensory)
    events += nm_webots::nao_label_is_event(label) ? 1 : 0;
  assert(events == 2 * 96 + 4);  // Retina ON/OFF cells plus four foot bumpers.
  assert(set.sensory.front() == "CameraBottom.on.r00c00");
  assert(set.sensory[249] == "gyro.z");
  assert(set.sensory.back() == "inertial unit.yaw");
  assert(set.outputs.front() == "HeadPitch");
  assert(set.outputs[39] == "RWristYaw");
  assert(set.outputs[40] == "ChestBoard/Led.r");
  assert(set.outputs.back() == "RFoot/Led.b");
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
  std::cout << "nm_api_robot_controller tests passed" << std::endl;
}
