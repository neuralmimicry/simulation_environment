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
// A NAO+ network (--body-io naoplus, webots_world/protos/NaoPlus.proto) also
// has touch pads ("Head/Touch/Front", "LHand/Touch/Back", "ChestBoard/Button",
// read through the DeviceMapper like the bumpers), hearing channels computed
// here from the microphones' PCM ("Microphone/FrontLeft/erb03.sustained",
// ".onset", "Hearing/ITD/low.left_leads", "Hearing/ILD/high.rear_louder"; see
// nao_hearing.hpp) and vocal muscles ("Voice/Larynx/Cricothyroid"; see
// nao_voice.hpp). The label file's "hearing" and "voice" blocks give the band
// centres, sample rate and microphone and speaker positions.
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

#include "nao_hearing.hpp"
#include "nao_voice.hpp"

namespace nm_webots {

inline constexpr const char *kNaoLabelSensoryContract = "nao_proto_labels_v1";
inline constexpr const char *kNaoLabelMotorContract = "nao_proto_joints_v1";

// Retina geometry of one camera, recovered from its ON/OFF cell labels.
struct NaoCameraRetina {
  std::string camera;
  int rows = 0;
  int cols = 0;
};

// The label file's hearing block (NAO+ networks).
struct NaoHearingSpec {
  bool present = false;
  double sample_rate_hz = 16000.0;
  std::vector<double> centres_hz;
  double itd_split_hz = 500.0;
  double itd_limit_hz = 1400.0;
  std::vector<NaoMicrophone> microphones;
};

// The label file's voice block (NAO+ networks).
struct NaoVoiceSpec {
  bool present = false;
  double sample_rate_hz = 16000.0;
  std::vector<NaoMicrophone> speakers;  // name and position, as for microphones
};

struct NaoLabelSet {
  std::vector<std::string> sensory;
  std::vector<std::string> outputs;
  std::vector<NaoCameraRetina> cameras;
  // LED name -> "rgb", "intensity" or "on_off" (how Webots LED::set takes it).
  std::map<std::string, std::string> led_drive;
  NaoHearingSpec hearing;
  NaoVoiceSpec voice;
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

inline bool nao_label_ends_with(const std::string &label, const std::string &suffix) {
  return label.size() >= suffix.size() &&
         label.compare(label.size() - suffix.size(), suffix.size(), suffix) == 0;
}

// Event channels carry brief events (retinal ON/OFF changes, bumper taps,
// touches and presses, sound onsets): a frame carries an event that occurred
// at any control step since the previous frame. Every other channel is a
// level and carries its latest value.
inline bool nao_label_is_event(const std::string &label) {
  NaoCameraCell cell;
  return parse_nao_camera_cell(label, cell) || label.find("/Bumper/") != std::string::npos ||
         label.find("/Touch/") != std::string::npos || label == "ChestBoard/Button" ||
         (label.compare(0, 11, "Microphone/") == 0 && nao_label_ends_with(label, ".onset"));
}

inline bool nao_label_is_hearing(const std::string &label) {
  return label.compare(0, 11, "Microphone/") == 0 || label.compare(0, 8, "Hearing/") == 0;
}

inline bool nao_label_is_voice(const std::string &label) {
  return label.compare(0, 6, "Voice/") == 0;
}

// {"name": ..., "position": [x, y, z]} entries of a hearing or voice block.
inline std::vector<NaoMicrophone> parse_nao_placed_devices(const nlohmann::json &list,
                                                           const std::string &what) {
  if (!list.is_array() || list.empty())
    throw std::runtime_error(what + " must be a non-empty list");
  std::vector<NaoMicrophone> devices;
  for (const auto &entry : list) {
    const auto position = entry.find("position");
    if (!entry.is_object() || !entry.contains("name") || !entry["name"].is_string() ||
        position == entry.end() || !position->is_array() || position->size() != 3)
      throw std::runtime_error(what + " entries need a name and a 3-element position");
    NaoMicrophone device;
    device.name = entry["name"].get<std::string>();
    for (std::size_t k = 0; k < 3; ++k)
      device.position[k] = (*position)[k].get<double>();
    devices.push_back(device);
  }
  return devices;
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
  const auto hearing = document.find("hearing");
  if (hearing != document.end() && !hearing->is_null()) {
    if (!hearing->is_object())
      throw std::runtime_error("hearing must be an object");
    set.hearing.present = true;
    set.hearing.sample_rate_hz = hearing->value("sample_rate_hz", 16000.0);
    set.hearing.itd_split_hz = hearing->value("itd_split_hz", 500.0);
    set.hearing.itd_limit_hz = hearing->value("itd_limit_hz", 1400.0);
    const auto centres = hearing->find("centres_hz");
    if (centres == hearing->end() || !centres->is_array() || centres->empty())
      throw std::runtime_error("hearing needs centres_hz");
    for (const auto &centre : *centres)
      set.hearing.centres_hz.push_back(centre.get<double>());
    if (!(set.hearing.sample_rate_hz >= 8000.0) ||
        !std::is_sorted(set.hearing.centres_hz.begin(), set.hearing.centres_hz.end()) ||
        set.hearing.centres_hz.front() <= 0.0 ||
        set.hearing.centres_hz.back() >= 0.5 * set.hearing.sample_rate_hz)
      throw std::runtime_error("hearing centres_hz must rise and stay below half the sample rate");
    set.hearing.microphones =
        parse_nao_placed_devices(hearing->value("microphones", nlohmann::json()), "hearing microphones");
  }
  const auto voice = document.find("voice");
  if (voice != document.end() && !voice->is_null()) {
    if (!voice->is_object())
      throw std::runtime_error("voice must be an object");
    set.voice.present = true;
    set.voice.sample_rate_hz = voice->value("sample_rate_hz", 16000.0);
    set.voice.speakers =
        parse_nao_placed_devices(voice->value("speakers", nlohmann::json()), "voice speakers");
  }
  const bool hears = std::any_of(set.sensory.begin(), set.sensory.end(), nao_label_is_hearing);
  if (hears && !set.hearing.present)
    throw std::runtime_error("hearing labels need the label file's hearing block");
  const bool speaks = std::any_of(set.outputs.begin(), set.outputs.end(), nao_label_is_voice);
  if (speaks && !set.voice.present)
    throw std::runtime_error("voice labels need the label file's voice block");
  for (const auto &label : set.outputs)
    if (nao_label_is_voice(label) &&
        std::none_of(nao_voice_muscle_labels().begin(), nao_voice_muscle_labels().end(),
                     [&](const char *muscle) { return label == muscle; }))
      throw std::runtime_error("unknown vocal muscle label " + label);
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
