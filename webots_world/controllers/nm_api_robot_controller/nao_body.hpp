// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// Webots glue for the shared SNN's NAO body. The decisions live in the
// Webots-free headers below so they can be tested without a simulator; this
// file reads devices, plays motion primitives and writes joint targets.

#include "nao_effectors.hpp"
#include "nao_joint_drive.hpp"
#include "nao_led_drive.hpp"
#include "nao_safety.hpp"
#include "nao_senses.hpp"
#include "nao_voice.hpp"

#include <webots/Accelerometer.hpp>
#include <webots/Camera.hpp>
#include <webots/Device.hpp>
#include <webots/DistanceSensor.hpp>
#include <webots/Field.hpp>
#include <webots/Gyro.hpp>
#include <webots/LED.hpp>
#include <webots/Motor.hpp>
#include <webots/Node.hpp>
#include <webots/PositionSensor.hpp>
#include <webots/Supervisor.hpp>
#include <webots/TouchSensor.hpp>
#include <webots/utils/Motion.hpp>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <bitset>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace nm_webots {

class NaoBody {
 public:
  // A NAO is recognised by its device set, not by robot name, so the same
  // controller keeps any NAO standing even when its slot is unbound.
  static bool detect(webots::Robot &robot) {
    const std::set<std::string> required{"HeadYaw", "LHipPitch", "RHipPitch", "LKneePitch",
                                         "RKneePitch", "LShoulderPitch", "RShoulderPitch",
                                         "accelerometer", "Sonar/Left", "Sonar/Right"};
    std::size_t found = 0;
    for (int i = 0; i < robot.getNumberOfDevices(); ++i) {
      // Null for a NAO+ Microphone: the C++ API has no class for it.
      const webots::Device *device = robot.getDeviceByIndex(i);
      if (device && required.count(device->getName()))
        ++found;
    }
    return found == required.size();
  }

  NaoBody(webots::Supervisor &robot, int timestep_ms, std::string robot_name,
          const std::string &motions_dir)
      : robot_(robot),
        timestep_ms_(std::max(1, timestep_ms)),
        robot_name_(std::move(robot_name)) {
    for (int i = 0; i < robot_.getNumberOfDevices(); ++i) {
      webots::Device *device = robot_.getDeviceByIndex(i);
      if (device)
        devices_[device->getName()] = device;
    }
    const auto &stand = nao_stand_pose();
    for (std::size_t j = 0; j < kNaoStandJoints; ++j) {
      motors_[j] = dynamic_cast<webots::Motor *>(device(stand[j].joint));
      sensors_[j] =
          dynamic_cast<webots::PositionSensor *>(device(std::string(stand[j].joint) + "S"));
      if (sensors_[j])
        sensors_[j]->enable(timestep_ms_);
      last_command_[j] = stand[j].position;
    }
    // Contact and range sensors change slowly relative to the 8 ms physics
    // step; sampling them every 32 ms keeps controller overhead low.
    const int slow_ms = sampling_period(32);
    sonar_left_ = dynamic_cast<webots::DistanceSensor *>(device("Sonar/Left"));
    sonar_right_ = dynamic_cast<webots::DistanceSensor *>(device("Sonar/Right"));
    for (auto *sonar : {sonar_left_, sonar_right_})
      if (sonar)
        sonar->enable(slow_ms);
    const std::array<const char *, 4> bumper_names{
        "LFoot/Bumper/Left", "LFoot/Bumper/Right", "RFoot/Bumper/Left", "RFoot/Bumper/Right"};
    for (std::size_t i = 0; i < bumper_names.size(); ++i) {
      bumpers_[i] = dynamic_cast<webots::TouchSensor *>(device(bumper_names[i]));
      if (bumpers_[i])
        bumpers_[i]->enable(slow_ms);
    }
    fsr_left_ = dynamic_cast<webots::TouchSensor *>(device("LFsr"));
    fsr_right_ = dynamic_cast<webots::TouchSensor *>(device("RFsr"));
    for (auto *fsr : {fsr_left_, fsr_right_})
      if (fsr)
        fsr->enable(slow_ms);
    accelerometer_ = dynamic_cast<webots::Accelerometer *>(device("accelerometer"));
    if (accelerometer_)
      accelerometer_->enable(timestep_ms_);
    gyro_ = dynamic_cast<webots::Gyro *>(device("gyro"));
    if (gyro_)
      gyro_->enable(timestep_ms_);
    // One low-rate camera is enough for a three-strip retina; CameraBottom
    // stays disabled so the server does not render a second view.
    camera_ = dynamic_cast<webots::Camera *>(device("CameraTop"));
    if (camera_) {
      camera_period_ms_ = sampling_period(64);
      camera_->enable(camera_period_ms_);
    }
    eye_left_ = dynamic_cast<webots::LED *>(device("Face/Led/Left"));
    eye_right_ = dynamic_cast<webots::LED *>(device("Face/Led/Right"));

    self_ = robot_.getSelf();
    translation_ = self_ ? self_->getField("translation") : nullptr;
    rotation_ = self_ ? self_->getField("rotation") : nullptr;
    load_home();
    load_motions(motions_dir);

    std::size_t motors = 0;
    for (auto *motor : motors_)
      motors += motor ? 1 : 0;
    std::size_t primitives = 0;
    for (bool loaded : available_)
      primitives += loaded ? 1 : 0;
    std::cout << "[nm_api_robot] nao body ready robot=" << robot_name_
              << " joints=" << motors << "/" << kNaoStandJoints
              << " primitives=" << primitives << "/" << kNaoPrimitiveCount
              << " motions_dir=" << motions_dir << " home=(" << home_[0] << "," << home_[1]
              << "," << home_[2] << ") home_yaw=" << home_yaw_ << " home_source=" << home_source_
              << " camera=" << (camera_ ? "CameraTop" : "none")
              << (camera_ ? " " + std::to_string(camera_->getWidth()) + "x" +
                                std::to_string(camera_->getHeight()) + "@" +
                                std::to_string(camera_period_ms_) + "ms"
                          : std::string())
              << " supervisor=" << (self_ ? "yes" : "no") << std::endl;
  }

  bool ready() const {
    for (auto *motor : motors_)
      if (!motor)
        return false;
    return accelerometer_ != nullptr;
  }

  void set_network(std::string network_id) { network_id_ = std::move(network_id); }
  void set_bound(bool bound) { bound_ = bound; }

  // Read the body's devices and encode the 32 sensory channels.
  const std::array<float, kNaoSenseChannels> &sense(double sim_ms) {
    const double dt_ms = has_sensed_ ? std::max(0.0, sim_ms - last_sense_ms_) : timestep_ms_;
    last_sense_ms_ = sim_ms;
    has_sensed_ = true;

    NaoRawSenses raw;
    if (sonar_left_)
      raw.sonar_left_m = sonar_left_->getValue();
    if (sonar_right_)
      raw.sonar_right_m = sonar_right_->getValue();
    for (std::size_t i = 0; i < bumpers_.size(); ++i)
      raw.bumpers[i] = bumpers_[i] && bumpers_[i]->getValue() > 0.5;
    if (fsr_left_)
      raw.sole_force_left_n = fsr_left_->getValues()[2];
    if (fsr_right_)
      raw.sole_force_right_n = fsr_right_->getValues()[2];
    update_up_vector(dt_ms);
    raw.up_body = up_body_;
    if (gyro_) {
      const double *rates = gyro_->getValues();
      raw.roll_rate = rates[0];
      raw.pitch_rate = rates[1];
    }
    if (self_) {
      // The R2025a NAO gyro has no z axis and its inertial unit omits the
      // vertical axis, so the supervisor's torso heading stands in for the
      // semicircular-canal yaw signal.
      const double *orientation = self_->getOrientation();
      const double forward_x = orientation[0];
      const double forward_y = orientation[3];
      raw.heading_valid = std::hypot(forward_x, forward_y) > 0.3;
      raw.heading_rad = std::atan2(forward_y, forward_x);
    }
    if (sensors_[nao_joint::head_yaw])
      raw.head_yaw = sensors_[nao_joint::head_yaw]->getValue();
    if (sensors_[nao_joint::head_pitch])
      raw.head_pitch = sensors_[nao_joint::head_pitch]->getValue();
    sample_retina(sim_ms, raw);
    raw.gait_active = nao_primitive_is_locomotion(current_);
    raw.posture_alarm = safety_.alarm();
    return senses_.update(raw, dt_ms);
  }

  void command_spikes(const std::vector<std::size_t> &channels, double sim_ms) {
    for (std::size_t channel : channels)
      effectors_.observe(channel, sim_ms);
  }

  void set_exploration_paused(bool paused) {
    effectors_.set_paused(paused);
    joint_drive_.set_paused(paused);
    led_drive_.set_paused(paused);
    voice_drive_.set_paused(paused);
  }

  // NAO+ vocal muscles: output labels naming one (nao_voice.hpp) drive the
  // voice; call before use_joint_drive, which then leaves them alone.
  // Returns how many muscles the network has outputs for.
  std::size_t use_voice_drive(const std::vector<std::string> &labels) {
    voice_claimed_ = voice_drive_.configure(labels);
    return voice_drive_.muscles();
  }

  // The vocal muscles' activation now, for the synthesiser.
  std::array<double, kNaoVoiceMuscles> voice_activation(double sim_ms) const {
    return voice_drive_.activation(sim_ms);
  }

  // LED outputs of a full-body network: output labels naming a channel of an
  // LED in `kinds` (the label file's led_drive) light that LED. Call before
  // use_joint_drive, which then leaves those labels alone. Returns the LED
  // labels this body has no LED for; they stay silent.
  std::vector<std::string> use_led_drive(const std::vector<std::string> &labels,
                                         const std::map<std::string, std::string> &kinds) {
    led_claimed_ = led_drive_.configure(labels, kinds);
    leds_.clear();
    network_eyes_ = false;
    std::vector<std::string> missing;
    for (std::size_t i = 0; i < led_drive_.size(); ++i) {
      const auto &led = led_drive_.led(i);
      auto *device_led = dynamic_cast<webots::LED *>(device(led.name));
      if (!device_led) {
        for (int channel : led.channel)
          if (channel >= 0)
            missing.push_back(labels[static_cast<std::size_t>(channel)]);
        continue;
      }
      const bool eye = device_led == eye_left_ || device_led == eye_right_;
      network_eyes_ = network_eyes_ || eye;
      leds_.push_back({i, device_led, eye, -1});
    }
    return missing;
  }

  std::size_t driven_leds() const { return leds_.size(); }

  // Motor contract nao_proto_joints_v1: output neuron k drives the motor named
  // by labels[k] (see nao_joint_drive.hpp) instead of descending commands.
  // Returns the labels this body has no motor for; they stay silent.
  std::vector<std::string> use_joint_drive(const std::vector<std::string> &labels) {
    const auto &stand = nao_stand_pose();
    std::vector<NaoJointSpec> specs;
    std::vector<std::string> missing;
    stand_channel_.fill(-1);
    extra_joints_.clear();
    for (std::size_t k = 0; k < labels.size(); ++k) {
      // LED and vocal-muscle outputs belong to their own drives.
      const bool claimed = (k < led_claimed_.size() && led_claimed_[k]) ||
                           (k < voice_claimed_.size() && voice_claimed_[k]);
      auto *motor = claimed ? nullptr : dynamic_cast<webots::Motor *>(device(labels[k]));
      NaoJointSpec spec;
      spec.label = labels[k];
      spec.present = motor != nullptr;
      if (!motor) {
        if (!claimed)
          missing.push_back(labels[k]);
        specs.push_back(spec);
        continue;
      }
      spec.min_position = motor->getMinPosition();
      spec.max_position = motor->getMaxPosition();
      int stand_index = -1;
      for (std::size_t j = 0; j < kNaoStandJoints; ++j)
        if (labels[k] == stand[j].joint)
          stand_index = static_cast<int>(j);
      if (stand_index >= 0) {
        spec.rest = stand[static_cast<std::size_t>(stand_index)].position;
        stand_channel_[static_cast<std::size_t>(stand_index)] = static_cast<int>(k);
      } else {
        // Joints outside the standing pose (the fingers) rest at zero: open.
        extra_joints_.push_back({k, motor, 0.0, false});
      }
      specs.push_back(spec);
    }
    joint_drive_.configure(specs);
    for (auto &extra : extra_joints_)
      extra.last = joint_drive_.channel(extra.channel).rest;
    joint_mode_ = true;
    return missing;
  }

  void command_joint_spikes(const std::vector<std::size_t> &outputs, double sim_ms) {
    for (std::size_t output : outputs) {
      joint_drive_.observe(output, sim_ms);
      led_drive_.observe(output, sim_ms);
      voice_drive_.observe(output, sim_ms);
    }
  }

  bool joint_mode() const { return joint_mode_; }
  const NaoJointDrive &joint_drive() const { return joint_drive_; }
  const NaoLedDrive &led_drive() const { return led_drive_; }

  // Update only the posture estimate the safety layer uses. Under the label
  // contract the sensory frame comes from the labelled devices instead of the
  // 32 encoded senses, so those are not computed.
  void observe_posture(double sim_ms) {
    const double dt_ms = has_sensed_ ? std::max(0.0, sim_ms - last_sense_ms_) : timestep_ms_;
    last_sense_ms_ = sim_ms;
    has_sensed_ = true;
    update_up_vector(dt_ms);
  }

  // Advance safety, primitive selection and posture by one control step.
  void step(double sim_ms) {
    if (!seeded_)
      seed_commands_from_sensors();
    const double dt_ms = has_stepped_ ? std::max(0.0, sim_ms - last_step_ms_) : timestep_ms_;
    last_step_ms_ = sim_ms;
    has_stepped_ = true;

    const bool was_fallen = safety_.fallen();
    safety_.update(up_body_, sim_ms);
    if (safety_.fallen() && !was_fallen)
      std::cout << "[nm_api_robot] nao fall detected robot=" << robot_name_
                << " sim_s=" << sim_ms * 0.001 << " kind=" << nao_fall_kind_name(safety_.kind())
                << " tilt_deg=" << static_cast<int>(safety_.tilt_rad() * 57.2958)
                << " primitive=" << nao_primitive_name(current_) << std::endl;
    check_bounds();
    finish_motion_if_over(sim_ms);

    if (safety_.fallen() && current_ != NaoPrimitive::none &&
        current_ != NaoPrimitive::stand_up_from_front) {
      // The stride is already lost; free the joints for self-righting.
      stop_motion(sim_ms);
    }

    const bool stand_up_ready =
        available_[nao_primitive_index(NaoPrimitive::stand_up_from_front)] &&
        current_ == NaoPrimitive::none;
    switch (safety_.next_action(stand_up_ready)) {
      case NaoRecoveryAction::stand_up_from_front:
        std::cout << "[nm_api_robot] nao self-righting robot=" << robot_name_
                  << " sim_s=" << sim_ms * 0.001 << " action=stand_up_from_front"
                  << " attempt=" << safety_.stand_up_attempts() << std::endl;
        // Ease the limbs into the motion's first (prone) frame before playing
        // it; Motion::play() would otherwise snap every joint there at once
        // and can kick the lying body onto its side.
        stand_up_play_at_ms_ = sim_ms + kStandUpPrepareMs;
        seed_commands_from_sensors();
        break;
      case NaoRecoveryAction::reset_to_home:
        reset_to_home(sim_ms);
        break;
      default:
        break;
    }
    if (safety_.take_reset_deferred() && sim_ms >= next_deferral_log_ms_) {
      std::cout << "[nm_api_robot] nao reset rate-limited robot=" << robot_name_
                << " retry_in_ms="
                << static_cast<long>(std::max(0.0, safety_.next_reset_allowed_ms() - sim_ms))
                << std::endl;
      next_deferral_log_ms_ = sim_ms + 10000.0;
    }
    if (safety_.take_recovered_event())
      std::cout << "[nm_api_robot] nao recovered robot=" << robot_name_
                << " sim_s=" << sim_ms * 0.001 << " recoveries=" << safety_.recoveries()
                << " resets=" << safety_.resets() << std::endl;

    if (stand_up_play_at_ms_ >= 0.0 && sim_ms >= stand_up_play_at_ms_) {
      stand_up_play_at_ms_ = -1.0;
      play(NaoPrimitive::stand_up_from_front, sim_ms);
    }

    if (current_ == NaoPrimitive::none && stand_up_play_at_ms_ < 0.0) {
      const NaoPrimitive next = effectors_.select(sim_ms, available_, safety_.body_ready());
      if (next != NaoPrimitive::none) {
        const double vote = effectors_.trace(nao_primitive_command_channel(next), sim_ms);
        play(next, sim_ms);
        effectors_.on_primitive_started(next, sim_ms);
        ++primitive_counts_[nao_primitive_index(next)];
        ++primitives_started_;
        if (primitives_started_ <= 10 || sim_ms >= next_primitive_log_ms_) {
          std::cout << "[nm_api_robot] nao primitive started robot=" << robot_name_
                    << " network=" << network_id_ << " primitive=" << nao_primitive_name(next)
                    << " sim_s=" << sim_ms * 0.001
                    << " vote=" << vote << " started_total=" << primitives_started_ << std::endl;
          next_primitive_log_ms_ = sim_ms + 10000.0;
        }
      }
    }

    write_joint_targets(sim_ms, dt_ms);
    update_eyes();
    write_leds(sim_ms);
  }

  // Joints currently moved by neural commands: those owned by a brain-chosen
  // primitive plus head and shoulder joints displaced from the stand pose.
  std::size_t commanded_joints() const { return commanded_joints_; }
  NaoPrimitive current_primitive() const { return current_; }
  const NaoSafety &safety() const { return safety_; }
  const NaoEffectors &effectors() const { return effectors_; }
  const std::array<std::uint64_t, kNaoPrimitiveCount> &primitive_counts() const {
    return primitive_counts_;
  }

 private:
  webots::Device *device(const std::string &name) const {
    const auto found = devices_.find(name);
    return found == devices_.end() ? nullptr : found->second;
  }

  int sampling_period(int requested_ms) const {
    // Webots sensor periods must be multiples of the basic time step.
    return std::max(timestep_ms_, (requested_ms / timestep_ms_) * timestep_ms_);
  }

  void load_home() {
    const double *position = self_ ? self_->getPosition() : nullptr;
    const double *orientation = self_ ? self_->getOrientation() : nullptr;
    if (position) {
      home_ = {position[0], position[1], position[2]};
      home_yaw_ = std::atan2(orientation[3], orientation[0]);
      home_source_ = "startup_pose";
    }
    // The world file records the pad in the robot's customData so the pad
    // survives world snapshots in which the robot has walked elsewhere.
    const auto custom = nlohmann::json::parse(robot_.getCustomData(), nullptr, false);
    if (custom.is_discarded() || !custom.is_object())
      return;
    const auto home = custom.value("nm_home", nlohmann::json::object());
    if (!home.is_object())
      return;
    const auto translation = home.value("translation", nlohmann::json::array());
    if (translation.is_array() && translation.size() == 3 &&
        std::all_of(translation.begin(), translation.end(),
                    [](const nlohmann::json &v) { return v.is_number(); })) {
      home_ = {translation[0].get<double>(), translation[1].get<double>(),
               translation[2].get<double>()};
      home_yaw_ = home.value("yaw", 0.0);
      home_source_ = "custom_data";
    }
    const auto bounds = home.value("bounds", nlohmann::json::array());
    if (bounds.is_array() && bounds.size() == 4 &&
        std::all_of(bounds.begin(), bounds.end(),
                    [](const nlohmann::json &v) { return v.is_number(); })) {
      bounds_ = {bounds[0].get<double>(), bounds[1].get<double>(), bounds[2].get<double>(),
                 bounds[3].get<double>()};
      has_bounds_ = bounds_[0] < bounds_[1] && bounds_[2] < bounds_[3];
    }
  }

  void load_motions(const std::string &motions_dir) {
    const auto &stand = nao_stand_pose();
    for (std::size_t i = 0; i < kNaoPrimitiveCount; ++i) {
      const auto primitive = static_cast<NaoPrimitive>(static_cast<int>(i));
      const std::string path = motions_dir + "/" + nao_primitive_motion_file(primitive);
      std::ifstream file(path);
      std::string header;
      if (!file || !std::getline(file, header)) {
        std::cerr << "[nm_api_robot] nao motion unavailable robot=" << robot_name_
                  << " primitive=" << nao_primitive_name(primitive) << " path=" << path
                  << std::endl;
        continue;
      }
      auto motion = std::make_unique<webots::Motion>(path);
      if (!motion->isValid()) {
        std::cerr << "[nm_api_robot] nao motion invalid robot=" << robot_name_
                  << " primitive=" << nao_primitive_name(primitive) << " path=" << path
                  << std::endl;
        continue;
      }
      motion->setLoop(false);
      const auto joints = parse_motion_joint_names(header);
      std::string first_pose;
      std::getline(file, first_pose);
      const auto pose = parse_motion_pose(first_pose, joints.size());
      for (std::size_t k = 0; k < joints.size(); ++k)
        for (std::size_t j = 0; j < kNaoStandJoints; ++j)
          if (joints[k] == stand[j].joint) {
            owned_[i].set(j);
            if (primitive == NaoPrimitive::stand_up_from_front && std::isfinite(pose[k])) {
              stand_up_first_pose_[j] = pose[k];
              stand_up_first_mask_.set(j);
            }
          }
      motions_[i] = std::move(motion);
      available_[i] = true;
    }
  }

  void update_up_vector(double dt_ms) {
    if (!accelerometer_)
      return;
    const double *a = accelerometer_->getValues();
    // Nao.proto mounts the accelerometer rotated by pi about x, so the torso
    // frame reads (ax, -ay, -az); at rest it measures +g along world-up.
    std::array<double, 3> up{a[0], -a[1], -a[2]};
    const double norm = std::sqrt(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
    if (!std::isfinite(norm) || norm < 1.0)
      return;  // Free fall or invalid reading: keep the last estimate.
    for (auto &component : up)
      component /= norm;
    // Low-pass like otolith dynamics so footfall jolts do not read as tilt.
    const double alpha = up_initialized_ ? 1.0 - std::exp(-dt_ms / 120.0) : 1.0;
    for (std::size_t i = 0; i < 3; ++i)
      up_body_[i] += alpha * (up[i] - up_body_[i]);
    up_initialized_ = true;
  }

  void sample_retina(double sim_ms, NaoRawSenses &raw) {
    if (!camera_ || sim_ms < next_camera_ms_)
      return;
    next_camera_ms_ = sim_ms + camera_period_ms_;
    const unsigned char *image = camera_->getImage();
    const int width = camera_->getWidth();
    const int height = camera_->getHeight();
    if (!image || width < kRetinaCols || height < kRetinaRows)
      return;
    // Pool the image into a coarse grid of retina cells (5x5 pixels at 80x60).
    raw.retina_cols = kRetinaCols;
    raw.retina_rows = kRetinaRows;
    raw.retina_cells.assign(static_cast<std::size_t>(kRetinaCols * kRetinaRows), 0.0f);
    for (int row = 0; row < kRetinaRows; ++row) {
      const int y0 = row * height / kRetinaRows;
      const int y1 = (row + 1) * height / kRetinaRows;
      for (int col = 0; col < kRetinaCols; ++col) {
        const int x0 = col * width / kRetinaCols;
        const int x1 = (col + 1) * width / kRetinaCols;
        double sum = 0.0;
        for (int y = y0; y < y1; ++y)
          for (int x = x0; x < x1; ++x)
            sum += webots::Camera::imageGetGray(image, width, x, y);
        const int count = std::max(1, (y1 - y0) * (x1 - x0));
        raw.retina_cells[static_cast<std::size_t>(row * kRetinaCols + col)] =
            static_cast<float>(sum / (255.0 * count));
      }
    }
    raw.retina_fresh = true;
  }

  void seed_commands_from_sensors() {
    for (std::size_t j = 0; j < kNaoStandJoints; ++j) {
      const double measured = sensors_[j] ? sensors_[j]->getValue() : NAN;
      if (std::isfinite(measured))
        last_command_[j] = measured;
    }
    seeded_ = true;
  }

  void play(NaoPrimitive primitive, double sim_ms) {
    const std::size_t index = nao_primitive_index(primitive);
    if (index >= kNaoPrimitiveCount || !motions_[index])
      return;
    if (current_ != NaoPrimitive::none)
      stop_motion(sim_ms);
    motions_[index]->setTime(0);
    motions_[index]->play();
    current_ = primitive;
  }

  void stop_motion(double sim_ms) {
    const std::size_t index = nao_primitive_index(current_);
    if (index < kNaoPrimitiveCount && motions_[index])
      motions_[index]->stop();
    if (current_ == NaoPrimitive::stand_up_from_front) {
      safety_.on_stand_up_finished();
      // The motion ends straight-legged with the body still swaying; hold
      // that pose until it settles before folding into the crouched stance.
      hold_pose_until_ms_ = sim_ms + kStandUpSettleMs;
    } else if (current_ != NaoPrimitive::none) {
      effectors_.on_primitive_finished(sim_ms);
    }
    current_ = NaoPrimitive::none;
    // Continue from where the motion left each joint, not from a stale target.
    seed_commands_from_sensors();
  }

  void finish_motion_if_over(double sim_ms) {
    const std::size_t index = nao_primitive_index(current_);
    if (current_ == NaoPrimitive::none || index >= kNaoPrimitiveCount || !motions_[index] ||
        !motions_[index]->isOver())
      return;
    stop_motion(sim_ms);
  }

  void check_bounds() {
    if (!self_)
      return;
    const double *position = self_->getPosition();
    const bool dropped = position[2] < home_[2] - 0.6;
    const bool outside = has_bounds_ && (position[0] < bounds_[0] || position[0] > bounds_[1] ||
                                         position[1] < bounds_[2] || position[1] > bounds_[3]);
    if ((dropped || outside) && !bounds_reported_) {
      std::cout << "[nm_api_robot] nao left its region robot=" << robot_name_
                << " reason=" << (dropped ? "dropped" : "out_of_bounds") << " position=("
                << position[0] << "," << position[1] << "," << position[2] << ")" << std::endl;
      bounds_reported_ = true;
    }
    if (dropped || outside)
      safety_.request_reset();
    else
      bounds_reported_ = false;
  }

  void reset_to_home(double sim_ms) {
    std::string reason = nao_fall_kind_name(safety_.kind());
    if (bounds_reported_)
      reason = "left_region";
    else if (safety_.kind() == NaoFallKind::face_down)
      reason = "stand_up_failed";
    if (current_ != NaoPrimitive::none)
      stop_motion(sim_ms);
    stand_up_play_at_ms_ = -1.0;
    hold_pose_until_ms_ = -1.0;
    const auto &stand = nao_stand_pose();
    std::size_t joints_placed = 0;
    for (std::size_t j = 0; j < kNaoStandJoints; ++j) {
      if (!motors_[j])
        continue;
      // Place each hinge in the standing pose so the body lands on its feet
      // instead of having to fold up from a lying configuration.
      webots::Node *motor_node = robot_.getFromDevice(motors_[j]);
      webots::Node *joint = motor_node ? motor_node->getParentNode() : nullptr;
      if (joint) {
        joint->setJointPosition(stand[j].position);
        ++joints_placed;
      }
      motors_[j]->setPosition(stand[j].position);
      last_command_[j] = stand[j].position;
    }
    // A fall is righted where it happened; only a body that left the world's
    // ground (customData bounds) or dropped through it goes back to its pad.
    const NaoResetPlace place = nao_reset_place(bounds_reported_);
    std::array<double, 3> target = home_;
    double target_yaw = home_yaw_;
    if (place == NaoResetPlace::where_it_lies && self_) {
      const double *position = self_->getPosition();
      target = {position[0], position[1], home_[2]};
      target_yaw = nao_yaw_from_orientation(self_->getOrientation());
    }
    if (translation_ && rotation_) {
      translation_->setSFVec3f(target.data());
      const double rotation[4]{0.0, 0.0, 1.0, target_yaw};
      rotation_->setSFRotation(rotation);
    }
    if (self_)
      self_->resetPhysics();
    up_body_ = {0.0, 0.0, 1.0};
    effectors_.clear();
    joint_drive_.clear();
    led_drive_.clear();
    voice_drive_.clear();
    safety_.on_reset();
    bounds_reported_ = false;
    std::cout << "[nm_api_robot] nao reset robot=" << robot_name_ << " reason=" << reason
              << " place=" << (place == NaoResetPlace::home_pad ? "home_pad" : "where_it_lies")
              << " position=(" << target[0] << "," << target[1] << ")"
              << " sim_s=" << sim_ms * 0.001
              << " resets=" << safety_.resets() << " joints_placed=" << joints_placed
              << " next_reset_allowed_in_ms="
              << static_cast<long>(std::max(0.0, safety_.next_reset_allowed_ms() - sim_ms))
              << std::endl;
  }

  void write_joint_targets(double sim_ms, double dt_ms) {
    const auto &stand = nao_stand_pose();
    const NaoPostureTargets posture = effectors_.posture(sim_ms);
    const std::size_t owner = nao_primitive_index(current_);
    const bool brain_primitive = current_ != NaoPrimitive::none &&
                                 current_ != NaoPrimitive::stand_up_from_front;
    std::array<double, kNaoStandJoints> target{};
    std::array<bool, kNaoStandJoints> legs{};
    std::array<bool, kNaoStandJoints> free_joint{};
    std::size_t commanded = 0;
    for (std::size_t j = 0; j < kNaoStandJoints; ++j) {
      target[j] = stand[j].position;
      if (joint_mode_) {
        if (stand_channel_[j] >= 0)
          target[j] = joint_drive_.target(static_cast<std::size_t>(stand_channel_[j]), sim_ms);
      } else if (j == nao_joint::head_yaw)
        target[j] = posture.head_yaw;
      else if (j == nao_joint::head_pitch)
        target[j] = posture.head_pitch;
      else if (j == nao_joint::l_shoulder_pitch)
        target[j] = posture.l_shoulder_pitch;
      else if (j == nao_joint::r_shoulder_pitch)
        target[j] = posture.r_shoulder_pitch;
      if (stand_up_play_at_ms_ >= 0.0 && stand_up_first_mask_.test(j))
        target[j] = stand_up_first_pose_[j];
      if (sim_ms < hold_pose_until_ms_)
        target[j] = last_command_[j];
      const bool owned = owner < kNaoPrimitiveCount && owned_[owner].test(j);
      // Primitives own their joints; writing them here would fight the gait.
      free_joint[j] = motors_[j] && !owned;
      legs[j] = free_joint[j] && nao_is_leg_joint(j);
      if (owned && brain_primitive)
        ++commanded;
      else if (free_joint[j] && std::fabs(target[j] - stand[j].position) > 0.02)
        ++commanded;
    }
    // Postural moves are deliberately gentle; legs move as one chain.
    const double max_delta = kPostureSlewRadPerS * dt_ms * 0.001;
    std::array<double, kNaoStandJoints> next = last_command_;
    slew_group_toward(next, target, legs, max_delta);
    for (std::size_t j = 0; j < kNaoStandJoints; ++j) {
      if (!free_joint[j] || legs[j])
        continue;
      next[j] = slew_toward(last_command_[j], target[j], max_delta);
    }
    for (std::size_t j = 0; j < kNaoStandJoints; ++j) {
      if (!free_joint[j])
        continue;
      next[j] = std::clamp(next[j], motors_[j]->getMinPosition(), motors_[j]->getMaxPosition());
      if (std::fabs(next[j] - last_command_[j]) > 1e-5 || !written_once_[j]) {
        motors_[j]->setPosition(next[j]);
        written_once_[j] = true;
      }
      last_command_[j] = next[j];
    }
    if (joint_mode_) {
      // Finger joints: no primitive or recovery pose owns them, so they follow
      // the drive except while a primitive runs or the body is being righted.
      const bool free = current_ == NaoPrimitive::none && stand_up_play_at_ms_ < 0.0 &&
                        sim_ms >= hold_pose_until_ms_;
      for (auto &extra : extra_joints_) {
        const auto &channel = joint_drive_.channel(extra.channel);
        const double goal = free ? joint_drive_.target(extra.channel, sim_ms) : channel.rest;
        double next_position = slew_toward(extra.last, goal, max_delta);
        next_position = std::clamp(next_position, extra.motor->getMinPosition(),
                                   extra.motor->getMaxPosition());
        if (std::fabs(next_position - extra.last) > 1e-5 || !extra.written) {
          extra.motor->setPosition(next_position);
          extra.written = true;
        }
        extra.last = next_position;
        if (std::fabs(goal - channel.rest) > 0.02)
          ++commanded;
      }
    }
    commanded_joints_ = commanded;
  }

  void update_eyes() {
    // Visible state for stream viewers: blue exploring, amber paused while the
    // brain answers Gail, red when fallen or self-righting, grey unbound. A
    // full-body network has its own eye LED neurons: they light the eyes
    // while it explores, and the status colours take over otherwise.
    int colour = 0x303030;
    eyes_status_ = true;
    if (safety_.fallen() || safety_.recovering())
      colour = 0xff2000;
    else if (bound_ && (joint_mode_ ? joint_drive_.paused() : effectors_.paused()))
      colour = 0xffa000;
    else if (bound_ && network_eyes_) {
      eyes_status_ = false;
      eye_colour_ = -1;
      return;
    } else if (bound_)
      colour = 0x1e90ff;
    if (colour == eye_colour_)
      return;
    eye_colour_ = colour;
    for (auto *eye : {eye_left_, eye_right_})
      if (eye)
        eye->set(colour);
  }

  void write_leds(double sim_ms) {
    for (auto &out : leds_) {
      if (out.eye && eyes_status_) {
        out.last = -1;  // Rewrite when the network gets the eyes back.
        continue;
      }
      const int value = led_drive_.value(out.led, sim_ms);
      if (value == out.last)
        continue;
      out.last = value;
      out.device->set(value);
    }
  }

  static constexpr double kPostureSlewRadPerS = 1.5;
  static constexpr double kStandUpPrepareMs = 1000.0;
  static constexpr double kStandUpSettleMs = 1500.0;
  static constexpr int kRetinaCols = 16;
  static constexpr int kRetinaRows = 12;

  webots::Supervisor &robot_;
  int timestep_ms_;
  std::string robot_name_;
  std::string network_id_;
  bool bound_ = false;
  std::map<std::string, webots::Device *> devices_;
  std::array<webots::Motor *, kNaoStandJoints> motors_{};
  std::array<webots::PositionSensor *, kNaoStandJoints> sensors_{};
  std::array<double, kNaoStandJoints> last_command_{};
  std::array<bool, kNaoStandJoints> written_once_{};
  webots::DistanceSensor *sonar_left_ = nullptr;
  webots::DistanceSensor *sonar_right_ = nullptr;
  std::array<webots::TouchSensor *, 4> bumpers_{};
  webots::TouchSensor *fsr_left_ = nullptr;
  webots::TouchSensor *fsr_right_ = nullptr;
  webots::Accelerometer *accelerometer_ = nullptr;
  webots::Gyro *gyro_ = nullptr;
  webots::Camera *camera_ = nullptr;
  int camera_period_ms_ = 64;
  double next_camera_ms_ = 0.0;
  webots::LED *eye_left_ = nullptr;
  webots::LED *eye_right_ = nullptr;
  int eye_colour_ = -1;
  webots::Node *self_ = nullptr;
  webots::Field *translation_ = nullptr;
  webots::Field *rotation_ = nullptr;
  std::array<double, 3> home_{0.0, 0.0, 0.334};
  double home_yaw_ = 0.0;
  std::string home_source_ = "default";
  std::array<double, 4> bounds_{};
  bool has_bounds_ = false;
  bool bounds_reported_ = false;
  std::array<std::unique_ptr<webots::Motion>, kNaoPrimitiveCount> motions_{};
  std::array<bool, kNaoPrimitiveCount> available_{};
  std::array<std::bitset<kNaoStandJoints>, kNaoPrimitiveCount> owned_{};
  NaoPrimitive current_ = NaoPrimitive::none;
  double stand_up_play_at_ms_ = -1.0;
  double hold_pose_until_ms_ = -1.0;
  std::array<double, kNaoStandJoints> stand_up_first_pose_{};
  std::bitset<kNaoStandJoints> stand_up_first_mask_;
  std::array<std::uint64_t, kNaoPrimitiveCount> primitive_counts_{};
  std::uint64_t primitives_started_ = 0;
  double next_primitive_log_ms_ = 0.0;
  double next_deferral_log_ms_ = 0.0;
  std::array<double, 3> up_body_{0.0, 0.0, 1.0};
  bool up_initialized_ = false;
  NaoSenses senses_;
  NaoEffectors effectors_;
  // nao_proto_joints_v1 state: output channel per standing-pose joint (-1 if
  // the network has no output for it) and the joints outside that pose.
  struct ExtraJoint {
    std::size_t channel;
    webots::Motor *motor;
    double last;
    bool written;
  };
  bool joint_mode_ = false;
  NaoJointDrive joint_drive_;
  // LED outputs (full-body networks): the drive's LED index, its device,
  // whether it is an eye (shared with the status colours) and the last value.
  struct LedOut {
    std::size_t led;
    webots::LED *device;
    bool eye;
    int last;
  };
  NaoLedDrive led_drive_;
  std::vector<bool> led_claimed_;
  NaoVoiceDrive voice_drive_;
  std::vector<bool> voice_claimed_;
  std::vector<LedOut> leds_;
  bool network_eyes_ = false;
  bool eyes_status_ = true;
  std::array<int, kNaoStandJoints> stand_channel_{};
  std::vector<ExtraJoint> extra_joints_;
  NaoSafety safety_;
  bool seeded_ = false;
  bool has_sensed_ = false;
  double last_sense_ms_ = 0.0;
  bool has_stepped_ = false;
  double last_step_ms_ = 0.0;
  std::size_t commanded_joints_ = 0;
};

}  // namespace nm_webots
