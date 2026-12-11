// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// LED outputs of a full-body NAO network (nao_proto_joints_v1 with LED
// labels). Each LED channel is driven like a joint muscle: an output spike
// adds to a decaying trace and the channel's brightness follows the trace,
// so a neuron firing steadily holds its light on and a silent one lets it
// fade. Labels name the Webots LED and, for an RGB LED, the colour component:
// "Face/Led/Left.r" .g .b. A single-colour LED takes one intensity channel
// ("Ears/Led/Left"); an on/off LED lights while its trace is above half.
//
// Webots-free so it can be tested without a simulator; NaoBody owns the
// devices.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <string>
#include <vector>

namespace nm_webots {

enum class NaoLedKind { rgb, intensity, on_off };

struct NaoLedDriveConfig {
  double trace_tau_ms = 600.0;
  double trace_cap = 3.0;
};

class NaoLedDrive {
 public:
  struct Led {
    std::string name;
    NaoLedKind kind = NaoLedKind::intensity;
    // Output channel per colour component (rgb) or in [0] (single colour);
    // -1 when the network has no channel for it.
    std::array<int, 3> channel{-1, -1, -1};
  };

  explicit NaoLedDrive(NaoLedDriveConfig config = {}) : config_(config) {}

  // Claim the output labels that name a channel of an LED in `kinds` (the
  // label file's led_drive). Returns, per label, whether it is an LED channel.
  std::vector<bool> configure(const std::vector<std::string> &labels,
                              const std::map<std::string, std::string> &kinds) {
    leds_.clear();
    channel_led_.assign(labels.size(), -1);
    value_.assign(labels.size(), 0.0);
    stamp_.assign(labels.size(), 0.0);
    std::map<std::string, std::size_t> by_name;
    const auto led_for = [&](const std::string &name, NaoLedKind kind) {
      auto found = by_name.find(name);
      if (found == by_name.end()) {
        found = by_name.emplace(name, leds_.size()).first;
        leds_.push_back({name, kind, {-1, -1, -1}});
      }
      return found->second;
    };
    std::vector<bool> claimed(labels.size(), false);
    for (std::size_t k = 0; k < labels.size(); ++k) {
      const std::string &label = labels[k];
      const auto single = kinds.find(label);
      if (single != kinds.end() && single->second != "rgb") {
        const std::size_t led =
            led_for(label, single->second == "on_off" ? NaoLedKind::on_off : NaoLedKind::intensity);
        leds_[led].channel[0] = static_cast<int>(k);
        channel_led_[k] = static_cast<int>(led);
        claimed[k] = true;
        continue;
      }
      if (label.size() > 2 && label[label.size() - 2] == '.') {
        static const std::string kComponents = "rgb";
        const std::size_t component = kComponents.find(label.back());
        const std::string name = label.substr(0, label.size() - 2);
        const auto rgb = kinds.find(name);
        if (component != std::string::npos && rgb != kinds.end() && rgb->second == "rgb") {
          const std::size_t led = led_for(name, NaoLedKind::rgb);
          leds_[led].channel[component] = static_cast<int>(k);
          channel_led_[k] = static_cast<int>(led);
          claimed[k] = true;
        }
      }
    }
    return claimed;
  }

  std::size_t size() const { return leds_.size(); }
  const Led &led(std::size_t i) const { return leds_.at(i); }
  bool is_led_channel(std::size_t index) const {
    return index < channel_led_.size() && channel_led_[index] >= 0;
  }

  // One output spike for output neuron `index` at simulation time now_ms.
  void observe(std::size_t index, double now_ms) {
    if (paused_ || !is_led_channel(index))
      return;
    value_[index] = std::min(config_.trace_cap, trace(index, now_ms) + 1.0);
    stamp_[index] = now_ms;
  }

  // Brightness 0..1 of output channel `index`.
  double level(std::size_t index, double now_ms) const {
    return std::clamp(trace(index, now_ms) / std::max(1e-9, config_.trace_cap), 0.0, 1.0);
  }

  // The value for webots::LED::set: 0xRRGGBB for an RGB LED, 0..255 for a
  // single-colour gradual LED, 0 or 1 for an on/off LED.
  int value(std::size_t led_index, double now_ms) const {
    const Led &out = leds_.at(led_index);
    const auto byte = [&](int channel) {
      return channel < 0 ? 0
                         : static_cast<int>(std::lround(255.0 * level(static_cast<std::size_t>(channel), now_ms)));
    };
    switch (out.kind) {
      case NaoLedKind::rgb:
        return (byte(out.channel[0]) << 16) | (byte(out.channel[1]) << 8) | byte(out.channel[2]);
      case NaoLedKind::intensity:
        return byte(out.channel[0]);
      case NaoLedKind::on_off:
        return out.channel[0] >= 0 && level(static_cast<std::size_t>(out.channel[0]), now_ms) >= 0.5 ? 1
                                                                                                         : 0;
    }
    return 0;
  }

  // While AARNN holds this network for an LLM mirror the lights go dark.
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

 private:
  double trace(std::size_t index, double now_ms) const {
    if (index >= value_.size() || value_[index] <= 0.0)
      return 0.0;
    const double elapsed = std::max(0.0, now_ms - stamp_[index]);
    return value_[index] * std::exp(-elapsed / std::max(1.0, config_.trace_tau_ms));
  }

  NaoLedDriveConfig config_;
  std::vector<Led> leds_;
  std::vector<int> channel_led_;
  std::vector<double> value_;
  std::vector<double> stamp_;
  bool paused_ = false;
};

}  // namespace nm_webots
