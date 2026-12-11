// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// Sensory contract nao_proto_labels_v1 and motor contract nao_proto_joints_v1.
//
// A network generated from the Webots R2025a Nao.proto (aarnn_rust
// network_nao.json, connectome_labels.label_mode = proto_exact) names each of
// its sensory and output neurons after a NAO device channel: CameraTop.on.r00c00
// .. CameraBottom.off.r05c07 (8x6 ON/OFF retina event cells per camera, from
// the DeviceMapper camera event encoder), HeadYawS, LFsr.z, Sonar/Left,
// gyro.x, ... for senses and HeadYaw, LKneePitch, RPhalanx3, ... for joints.
// A full-body network (build_nao_network_json.py --body-io webots_body)
// appends the devices the DeviceMapper does not read: "inertial unit.roll"
// .pitch .yaw senses and LED outputs ("Face/Led/Left.r" .g .b for an RGB
// LED, "Ears/Led/Left" for a single-colour one; label file key led_drive).
// The network is driven through exactly those channels, in the label order of
// connectome_labels.sensory_nodes / output_nodes: sensory frame index i is
// label i, output neuron j commands the motor or LED channel named by output
// label j. A label whose device is absent on the simulated NAO stays silent;
// nothing is remapped onto another channel.
//
// This header is Webots-free so the label handling can be tested without a
// simulator; nao_label_io.hpp reads the devices.

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace nm_webots {

inline constexpr const char *kNaoLabelSensoryContract = "nao_proto_labels_v1";
inline constexpr const char *kNaoLabelMotorContract = "nao_proto_joints_v1";

// Retina geometry of one camera, recovered from its ON/OFF cell labels.
struct NaoCameraRetina {
  std::string camera;
  int rows = 0;
  int cols = 0;
};

struct NaoLabelSet {
  std::vector<std::string> sensory;
  std::vector<std::string> outputs;
  std::vector<NaoCameraRetina> cameras;
  // LED name -> "rgb", "intensity" or "on_off" (how Webots LED::set takes it).
  std::map<std::string, std::string> led_drive;
  std::string source;
  std::string source_sha256;
};

// "<device>.roll|pitch|yaw": an InertialUnit angle; returns the axis 0..2 and
// the device name, or -1.
inline int nao_inertial_axis(const std::string &label, std::string *device = nullptr) {
  static const char *const kAxes[] = {"roll", "pitch", "yaw"};
  for (int axis = 0; axis < 3; ++axis) {
    const std::string suffix = std::string(".") + kAxes[axis];
    if (label.size() > suffix.size() &&
        label.compare(label.size() - suffix.size(), suffix.size(), suffix) == 0) {
      if (device)
        *device = label.substr(0, label.size() - suffix.size());
      return axis;
    }
  }
  return -1;
}

// An angle in radians on the DeviceMapper's symmetric angle scale
// (-pi..pi -> 0..1, as for joint positions); NaN stays NaN so the caller can
// silence a disabled axis.
inline float nao_angle_unit(double radians) {
  if (!std::isfinite(radians))
    return radians;
  constexpr double kPi = 3.14159265358979323846;
  return static_cast<float>(std::clamp((radians + kPi) / (2.0 * kPi), 0.0, 1.0));
}

// "<camera>.<on|off>.r<row>c<col>", the DeviceMapper camera channel name.
struct NaoCameraCell {
  std::string camera;
  bool on = false;
  int row = 0;
  int col = 0;
};

inline bool parse_nao_camera_cell(const std::string &label, NaoCameraCell &cell) {
  std::size_t polarity_at = std::string::npos;
  bool on = false;
  for (const char *marker : {".on.r", ".off.r"}) {
    const std::size_t found = label.rfind(marker);
    if (found != std::string::npos && found > 0) {
      polarity_at = found;
      on = std::string(marker) == ".on.r";
      break;
    }
  }
  if (polarity_at == std::string::npos)
    return false;
  const std::size_t digits_at = polarity_at + (on ? 5 : 6);
  const std::size_t c_at = label.find('c', digits_at);
  if (c_at == std::string::npos || c_at == digits_at || c_at + 1 >= label.size())
    return false;
  const std::string row_text = label.substr(digits_at, c_at - digits_at);
  const std::string col_text = label.substr(c_at + 1);
  const auto all_digits = [](const std::string &text) {
    return !text.empty() && text.size() <= 4 &&
           std::all_of(text.begin(), text.end(), [](unsigned char ch) { return std::isdigit(ch); });
  };
  if (!all_digits(row_text) || !all_digits(col_text))
    return false;
  cell.camera = label.substr(0, polarity_at);
  cell.on = on;
  cell.row = std::stoi(row_text);
  cell.col = std::stoi(col_text);
  return true;
}

// Event channels carry brief events (retinal ON/OFF changes, bumper taps):
// a frame carries an event that occurred at any control step since the
// previous frame. Every other channel is a level and carries its latest value.
inline bool nao_label_is_event(const std::string &label) {
  NaoCameraCell cell;
  return parse_nao_camera_cell(label, cell) || label.find("/Bumper/") != std::string::npos;
}

inline std::vector<NaoCameraRetina> nao_camera_retinas(const std::vector<std::string> &labels) {
  std::map<std::string, std::pair<int, int>> extent;
  std::map<std::string, std::set<std::string>> seen;
  for (const auto &label : labels) {
    NaoCameraCell cell;
    if (!parse_nao_camera_cell(label, cell))
      continue;
    auto &bounds = extent[cell.camera];
    bounds.first = std::max(bounds.first, cell.row + 1);
    bounds.second = std::max(bounds.second, cell.col + 1);
    seen[cell.camera].insert(label);
  }
  std::vector<NaoCameraRetina> cameras;
  for (const auto &[camera, bounds] : extent) {
    const auto cells = static_cast<std::size_t>(bounds.first) * static_cast<std::size_t>(bounds.second);
    if (seen[camera].size() != 2 * cells)
      throw std::runtime_error("camera " + camera + " labels do not form a complete " +
                               std::to_string(bounds.second) + "x" + std::to_string(bounds.first) +
                               " ON/OFF retina");
    cameras.push_back({camera, bounds.first, bounds.second});
  }
  return cameras;
}

inline NaoLabelSet parse_nao_label_set(const nlohmann::json &document) {
  if (!document.is_object())
    throw std::runtime_error("channel label file root must be a JSON object");
  const auto read_labels = [&](const char *key) {
    const auto found = document.find(key);
    if (found == document.end() || !found->is_array() || found->empty())
      throw std::runtime_error(std::string("channel label file needs a non-empty ") + key);
    std::vector<std::string> labels;
    std::set<std::string> unique;
    for (const auto &value : *found) {
      if (!value.is_string() || value.get<std::string>().empty())
        throw std::runtime_error(std::string(key) + " entries must be non-empty strings");
      labels.push_back(value.get<std::string>());
      if (!unique.insert(labels.back()).second)
        throw std::runtime_error(std::string(key) + " repeats label " + labels.back());
    }
    return labels;
  };
  NaoLabelSet set;
  set.sensory = read_labels("sensory_nodes");
  set.outputs = read_labels("output_nodes");
  set.cameras = nao_camera_retinas(set.sensory);
  const auto leds = document.find("led_drive");
  if (leds != document.end()) {
    if (!leds->is_object())
      throw std::runtime_error("led_drive must map LED names to rgb, intensity or on_off");
    for (const auto &[name, kind] : leds->items()) {
      if (!kind.is_string() || (kind != "rgb" && kind != "intensity" && kind != "on_off"))
        throw std::runtime_error("led_drive " + name + " must be rgb, intensity or on_off");
      set.led_drive.emplace(name, kind.get<std::string>());
    }
  }
  set.source = document.value("source", std::string{});
  set.source_sha256 = document.value("source_sha256", std::string{});
  return set;
}

// Where each label's value comes from in a provider's channel list (for
// example DeviceMapper::get_sensor_names()); -1 marks a label the simulated
// body does not have.
struct NaoLabelPlan {
  std::vector<int> source_index;
  std::vector<std::string> missing;
};

inline NaoLabelPlan plan_nao_labels(const std::vector<std::string> &labels,
                                    const std::vector<std::string> &provided) {
  std::map<std::string, int> index;
  for (std::size_t i = 0; i < provided.size(); ++i)
    index.emplace(provided[i], static_cast<int>(i));  // First wins, as Robot::getDevice does.
  NaoLabelPlan plan;
  plan.source_index.reserve(labels.size());
  for (const auto &label : labels) {
    const auto found = index.find(label);
    plan.source_index.push_back(found == index.end() ? -1 : found->second);
    if (found == index.end())
      plan.missing.push_back(label);
  }
  return plan;
}

// Builds one sensory frame per network sample from control-step readings.
class NaoLabelFrame {
 public:
  void configure(const std::vector<std::string> &labels, std::vector<int> source_index) {
    source_index_ = std::move(source_index);
    source_index_.resize(labels.size(), -1);
    event_.assign(labels.size(), false);
    for (std::size_t i = 0; i < labels.size(); ++i)
      event_[i] = nao_label_is_event(labels[i]);
    values_.assign(labels.size(), 0.0f);
  }

  // One control step. `provided` holds the provider's encoded channel values
  // in [0, 1]; `unreadable[i]` (when given) silences label i this step, for a
  // device axis that reads NaN (the R2025a gyro has no z axis).
  void observe(const std::vector<float> &provided, const std::vector<bool> *unreadable = nullptr) {
    for (std::size_t i = 0; i < source_index_.size(); ++i) {
      const int source = source_index_[i];
      float value = 0.0f;
      if (source >= 0 && static_cast<std::size_t>(source) < provided.size() &&
          !(unreadable && i < unreadable->size() && (*unreadable)[i])) {
        value = provided[static_cast<std::size_t>(source)];
        value = std::isfinite(value) ? std::clamp(value, 0.0f, 1.0f) : 0.0f;
      }
      values_[i] = event_[i] ? std::max(values_[i], value) : value;
    }
  }

  // The frame for the network; events held since the last take are cleared.
  std::vector<float> take() {
    std::vector<float> frame = values_;
    for (std::size_t i = 0; i < values_.size(); ++i)
      if (event_[i])
        values_[i] = 0.0f;
    return frame;
  }

  const std::vector<float> &values() const { return values_; }
  std::size_t size() const { return values_.size(); }
  bool is_event(std::size_t i) const { return i < event_.size() && event_[i]; }

 private:
  std::vector<int> source_index_;
  std::vector<bool> event_;
  std::vector<float> values_;
};

}  // namespace nm_webots
