// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// Webots glue for the nao_proto_labels_v1 sensory contract (see
// nao_label_contract.hpp). The channels come from the same DeviceMapper the
// label set was generated against, including its camera event encoder (an
// ON/OFF event cell per retina cell, here 8x6 per camera), so each label
// carries exactly the encoding the network was built for. Only the selection
// and order follow the labels, and only the sampling periods change: cameras
// at camera_interval_ms, contact and range sensors at 32 ms, as on the
// shared NAO. The inertial unit, which the DeviceMapper does not read, is
// added here for full-body networks: "inertial unit.roll" .pitch .yaw on the
// mapper's symmetric angle scale (nao_angle_unit). A NAO+ network's touch
// pads come through the mapper like the bumpers; its hearing channels come
// from NaoAudio (nao_audio_io.hpp), which also plays the voice.

#include "nao_audio_io.hpp"
#include "nao_label_contract.hpp"

#include <device_mapper.hpp>
#include <webots/Accelerometer.hpp>
#include <webots/Camera.hpp>
#include <webots/Device.hpp>
#include <webots/DistanceSensor.hpp>
#include <webots/Gyro.hpp>
#include <webots/InertialUnit.hpp>
#include <webots/Node.hpp>
#include <webots/PositionSensor.hpp>
#include <webots/Robot.hpp>
#include <webots/TouchSensor.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace nm_webots {

class NaoLabelIo {
 public:
  NaoLabelIo(webots::Robot &robot, int timestep_ms, const NaoLabelSet &labels,
             int camera_interval_ms, std::string robot_name)
      : timestep_ms_(std::max(1, timestep_ms)), robot_name_(std::move(robot_name)) {
    // DeviceMapper takes its retina geometry and worker threads from the
    // environment of this controller process. Give each labelled camera the
    // labels' grid, any other camera a single cell, and encode serially: the
    // grid is small and a thread pool per control step would cost more.
    setenv("NM_CAMERA_RETINA_WIDTH", "1", 1);
    setenv("NM_CAMERA_RETINA_HEIGHT", "1", 1);
    for (const auto &camera : labels.cameras) {
      const std::string suffix = env_suffix(camera.camera);
      setenv(("NM_CAMERA_RETINA_WIDTH_" + suffix).c_str(), std::to_string(camera.cols).c_str(), 1);
      setenv(("NM_CAMERA_RETINA_HEIGHT_" + suffix).c_str(), std::to_string(camera.rows).c_str(), 1);
    }
    setenv("NM_CAMERA_EVENT_THREADS", "1", 0);
    mapper_.discover(robot, timestep_ms_);

    std::map<std::string, webots::Device *> devices;
    for (int i = 0; i < robot.getNumberOfDevices(); ++i) {
      webots::Device *device = robot.getDeviceByIndex(i);
      if (device)  // Null for a Microphone: the C++ API has no class for it.
        devices.emplace(device->getName(), device);
    }

    // Provided channels: the mapper's, then the inertial unit angles the
    // labels ask for.
    std::vector<std::string> provided_names = mapper_.get_sensor_names();
    mapper_size_ = static_cast<std::size_t>(mapper_.get_sensory_size());
    provided_names.resize(mapper_size_);
    for (const auto &label : labels.sensory) {
      std::string name;
      const int axis = nao_inertial_axis(label, &name);
      const auto found = axis >= 0 ? devices.find(name) : devices.end();
      if (found == devices.end() || found->second->getNodeType() != webots::Node::INERTIAL_UNIT)
        continue;
      auto *unit = static_cast<webots::InertialUnit *>(found->second);
      unit->enable(timestep_ms_);
      inertial_.push_back({unit, axis});
      provided_names.push_back(label);
    }
    // NAO+ hearing channels, computed from the microphones' PCM.
    hearing_offset_ = provided_names.size();
    if (labels.hearing.present || labels.voice.present) {
      audio_ = std::make_unique<NaoAudio>(timestep_ms_, sampling_period(32), labels, robot_name_);
      const auto &hearing = audio_->hearing_names();
      provided_names.insert(provided_names.end(), hearing.begin(), hearing.end());
    }
    // Device channels of this body that no label takes (owner rule: every
    // device channel has a neuron); reported, and checked statically by
    // scripts/check_shared_world_contract.py.
    const std::set<std::string> labelled(labels.sensory.begin(), labels.sensory.end());
    for (std::size_t i = 0; i < mapper_size_; ++i)
      if (!labelled.count(provided_names[i]))
        uncovered_.push_back(provided_names[i]);
    const NaoPlusDevices plus = nao_plus_devices();
    for (const auto &mic : plus.microphones) {
      const bool heard = std::any_of(labels.sensory.begin(), labels.sensory.end(), [&](const auto &label) {
        return label.compare(0, mic.size() + 1, mic + "/") == 0;
      });
      if (!heard)
        uncovered_.push_back(mic);
    }
    plan_ = plan_nao_labels(labels.sensory, provided_names);
    frame_.configure(labels.sensory, plan_.source_index);
    provided_.assign(provided_names.size(), 0.0f);
    unreadable_.assign(labels.sensory.size(), false);
    labels_ = labels.sensory;
    readers_.resize(labels.sensory.size());
    for (std::size_t i = 0; i < labels.sensory.size(); ++i)
      readers_[i] = raw_reader(devices, labels.sensory[i]);

    camera_period_ms_ = sampling_period(camera_interval_ms > 0 ? camera_interval_ms : 64);
    const int slow_ms = sampling_period(32);
    for (const auto &[name, device] : devices) {
      const int type = device->getNodeType();
      if (type == webots::Node::CAMERA)
        static_cast<webots::Camera *>(device)->enable(camera_period_ms_);
      else if (type == webots::Node::DISTANCE_SENSOR)
        static_cast<webots::DistanceSensor *>(device)->enable(slow_ms);
      else if (type == webots::Node::TOUCH_SENSOR)
        static_cast<webots::TouchSensor *>(device)->enable(slow_ms);
    }
  }

  // Read every labelled channel once per control step. `voice` is the vocal
  // muscles' activation (NAO+), played before the microphones are read.
  void sample(const std::array<double, kNaoVoiceMuscles> *voice = nullptr) {
    mapper_.fill_sensors(provided_);  // Writes the first mapper_size_ entries.
    for (std::size_t j = 0; j < inertial_.size(); ++j)
      provided_[mapper_size_ + j] =
          nao_angle_unit(inertial_[j].unit->getRollPitchYaw()[inertial_[j].axis]);
    if (audio_)
      audio_->step(voice, provided_.data() + hearing_offset_);
    for (std::size_t i = 0; i < readers_.size(); ++i)
      unreadable_[i] = readers_[i].device && !std::isfinite(read(readers_[i]));
    frame_.observe(provided_, &unreadable_);
    if (++samples_ == kReportAfterSamples) {
      std::vector<std::string> silent;
      for (std::size_t i = 0; i < unreadable_.size(); ++i)
        if (unreadable_[i])
          silent.push_back(labels_[i]);
      std::cout << "[nm_api_robot] nao label channels unreadable robot=" << robot_name_
                << " count=" << silent.size() << " labels=" << join(silent)
                << " (device axis disabled in the proto; the channel stays silent)"
                << std::endl;
    }
  }

  std::vector<float> take() { return frame_.take(); }

  const NaoLabelPlan &plan() const { return plan_; }
  const NaoAudio *audio() const { return audio_.get(); }
  // Device channels of the body without a label (should be empty).
  const std::vector<std::string> &uncovered() const { return uncovered_; }
  int camera_period_ms() const { return camera_period_ms_; }
  std::size_t size() const { return frame_.size(); }

  static std::string join(const std::vector<std::string> &values) {
    std::string out = "[";
    for (std::size_t i = 0; i < values.size(); ++i)
      out += (i ? "," : "") + values[i];
    return out + "]";
  }

 private:
  struct InertialChannel {
    webots::InertialUnit *unit;
    int axis;
  };

  struct RawReader {
    webots::Device *device = nullptr;
    int type = 0;
    int axis = -1;
  };

  static constexpr std::uint64_t kReportAfterSamples = 64;

  static std::string env_suffix(const std::string &name) {
    // Same transformation as DeviceMapper::sanitize_env_suffix.
    std::string out;
    for (unsigned char ch : name)
      out.push_back(std::isalnum(ch) ? static_cast<char>(std::toupper(ch)) : '_');
    return out.empty() ? "CAMERA" : out;
  }

  int sampling_period(int requested_ms) const {
    // Webots sensor periods must be multiples of the basic time step.
    return std::max(timestep_ms_, (requested_ms / timestep_ms_) * timestep_ms_);
  }

  static RawReader raw_reader(const std::map<std::string, webots::Device *> &devices,
                              const std::string &label) {
    NaoCameraCell cell;
    if (parse_nao_camera_cell(label, cell))
      return {};  // Event cells come from the encoder; a camera always has pixels.
    auto found = devices.find(label);
    if (found != devices.end())
      return {found->second, found->second->getNodeType(), -1};
    std::string unit_name;
    const int angle = nao_inertial_axis(label, &unit_name);
    if (angle >= 0) {
      found = devices.find(unit_name);
      if (found != devices.end() && found->second->getNodeType() == webots::Node::INERTIAL_UNIT)
        return {found->second, webots::Node::INERTIAL_UNIT, angle};
    }
    if (label.size() > 2 && label[label.size() - 2] == '.') {
      const char axis = label.back();
      found = devices.find(label.substr(0, label.size() - 2));
      if (found != devices.end() && (axis == 'x' || axis == 'y' || axis == 'z'))
        return {found->second, found->second->getNodeType(), axis - 'x'};
    }
    return {};
  }

  static double read(const RawReader &reader) {
    switch (reader.type) {
      case webots::Node::ACCELEROMETER:
        return static_cast<webots::Accelerometer *>(reader.device)
            ->getValues()[std::max(0, reader.axis)];
      case webots::Node::GYRO:
        return static_cast<webots::Gyro *>(reader.device)->getValues()[std::max(0, reader.axis)];
      case webots::Node::TOUCH_SENSOR: {
        auto *touch = static_cast<webots::TouchSensor *>(reader.device);
        return reader.axis >= 0 ? touch->getValues()[reader.axis] : touch->getValue();
      }
      case webots::Node::POSITION_SENSOR:
        return static_cast<webots::PositionSensor *>(reader.device)->getValue();
      case webots::Node::DISTANCE_SENSOR:
        return static_cast<webots::DistanceSensor *>(reader.device)->getValue();
      case webots::Node::INERTIAL_UNIT:
        return static_cast<webots::InertialUnit *>(reader.device)
            ->getRollPitchYaw()[std::max(0, reader.axis)];
      default:
        return 0.0;
    }
  }

  int timestep_ms_;
  std::string robot_name_;
  webots::DeviceMapper mapper_;
  NaoLabelPlan plan_;
  NaoLabelFrame frame_;
  std::vector<float> provided_;
  std::size_t mapper_size_ = 0;
  std::vector<InertialChannel> inertial_;
  std::vector<bool> unreadable_;
  std::vector<std::string> labels_;
  std::vector<RawReader> readers_;
  std::size_t hearing_offset_ = 0;
  std::unique_ptr<NaoAudio> audio_;
  std::vector<std::string> uncovered_;
  int camera_period_ms_ = 64;
  std::uint64_t samples_ = 0;
};

}  // namespace nm_webots
