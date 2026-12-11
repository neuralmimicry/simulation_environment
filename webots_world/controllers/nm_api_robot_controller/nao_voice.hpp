// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// Voice for NAO+ full-body networks: motor neurons drive a vocal apparatus
// whose sound is synthesised here and played through the ear speakers. Nothing
// is spoken from text; what the robot says is whatever its neurons learn to
// make, and it hears it back through its microphones (Gail stays the text
// channel of the shared brain and never goes through this).
//
// Motor channels (output labels), one muscle each, driven like the joints: an
// output spike adds to a decaying trace (trace_tau_ms, capped at trace_cap)
// and the muscle's activation is trace / cap:
//   Voice/Respiration/Expiration     subglottal pressure: loudness, and the
//                                    breath that whispers without phonation
//   Voice/Larynx/Adduction           vocal folds closed: phonation (voicing)
//   Voice/Larynx/Cricothyroid        fold tension: raises pitch
//   Voice/Larynx/Thyroarytenoid      fold slackening: lowers pitch
//   Voice/Jaw/Opening                raises the first formant
//   Voice/Tongue/Front               raises the second formant
//   Voice/Tongue/Back                lowers the second formant
//   Voice/Lips/Rounding              lowers the second and third formants
// Source-filter synthesis: a Rosenberg glottal pulse train at f0 plus
// aspiration noise, through three formant resonators (Klatt) and lip
// radiation. A child-sized tract: f0 150-600 Hz around 300 Hz, F1 250-1100,
// F2 700-3000, F3 2300-3600 Hz. Random spikes babble.
//
// Webots-free so it can be tested without a simulator; NaoBody owns the
// speakers.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace nm_webots {

inline constexpr std::size_t kNaoVoiceMuscles = 8;

inline const std::array<const char *, kNaoVoiceMuscles> &nao_voice_muscle_labels() {
  static const std::array<const char *, kNaoVoiceMuscles> labels{
      "Voice/Respiration/Expiration", "Voice/Larynx/Adduction",  "Voice/Larynx/Cricothyroid",
      "Voice/Larynx/Thyroarytenoid",  "Voice/Jaw/Opening",       "Voice/Tongue/Front",
      "Voice/Tongue/Back",            "Voice/Lips/Rounding"};
  return labels;
}

enum NaoVoiceMuscle : std::size_t {
  kExpiration = 0,
  kAdduction,
  kCricothyroid,
  kThyroarytenoid,
  kJawOpening,
  kTongueFront,
  kTongueBack,
  kLipRounding,
};

struct NaoVoiceConfig {
  double trace_tau_ms = 250.0;
  double trace_cap = 3.0;
  double f0_rest_hz = 300.0;
  double f0_octaves = 1.0;
};

struct NaoVoiceParams {
  double f0_hz = 300.0;
  double pressure = 0.0;  // 0..1
  double voicing = 0.0;   // 0 whisper .. 1 modal phonation
  std::array<double, 3> formant_hz{500.0, 1500.0, 2900.0};
  std::array<double, 3> bandwidth_hz{90.0, 110.0, 170.0};
};

inline double nao_smoothstep(double edge0, double edge1, double x) {
  const double t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

// Muscle activations (0..1, in NaoVoiceMuscle order) to vocal parameters.
inline NaoVoiceParams nao_voice_params(const std::array<double, kNaoVoiceMuscles> &a,
                                       const NaoVoiceConfig &config = {}) {
  NaoVoiceParams p;
  p.pressure = std::clamp(a[kExpiration], 0.0, 1.0);
  p.voicing = nao_smoothstep(0.25, 0.6, a[kAdduction]);
  // Pitch follows fold tension and rises a little with subglottal pressure.
  const double octaves = config.f0_octaves * (a[kCricothyroid] - a[kThyroarytenoid]) +
                         0.15 * (p.pressure - 0.5);
  p.f0_hz = config.f0_rest_hz * std::pow(2.0, std::clamp(octaves, -1.2, 1.2));
  double f1 = 350.0 + 650.0 * a[kJawOpening] - 60.0 * a[kLipRounding];
  double f2 = 1600.0 + 900.0 * a[kTongueFront] - 700.0 * a[kTongueBack] - 400.0 * a[kLipRounding];
  double f3 = 2900.0 + 300.0 * a[kTongueFront] - 400.0 * a[kLipRounding];
  f1 = std::clamp(f1, 250.0, 1100.0);
  f2 = std::clamp(f2, std::max(700.0, f1 + 150.0), 3000.0);
  f3 = std::clamp(f3, std::max(2300.0, f2 + 200.0), 3600.0);
  p.formant_hz = {f1, f2, f3};
  const double breath = 1.0 - p.voicing;
  p.bandwidth_hz = {90.0 + 60.0 * breath, 110.0 + 40.0 * breath, 170.0 + 40.0 * breath};
  return p;
}

// The vocal muscles' output channels and their spike traces.
class NaoVoiceDrive {
 public:
  explicit NaoVoiceDrive(NaoVoiceConfig config = {}) : config_(config) {}

  // Claim the output labels that name a vocal muscle. Returns, per label,
  // whether it is a voice channel.
  std::vector<bool> configure(const std::vector<std::string> &labels) {
    channel_.fill(-1);
    muscle_of_.assign(labels.size(), -1);
    std::vector<bool> claimed(labels.size(), false);
    const auto &names = nao_voice_muscle_labels();
    for (std::size_t k = 0; k < labels.size(); ++k)
      for (std::size_t m = 0; m < kNaoVoiceMuscles; ++m)
        if (labels[k] == names[m]) {
          channel_[m] = static_cast<int>(k);
          muscle_of_[k] = static_cast<int>(m);
          claimed[k] = true;
        }
    clear();
    return claimed;
  }

  // Number of muscles the network has a channel for.
  std::size_t muscles() const {
    return static_cast<std::size_t>(std::count_if(channel_.begin(), channel_.end(),
                                                  [](int c) { return c >= 0; }));
  }
  bool is_voice_channel(std::size_t index) const {
    return index < muscle_of_.size() && muscle_of_[index] >= 0;
  }

  void observe(std::size_t index, double now_ms) {
    if (paused_ || !is_voice_channel(index))
      return;
    const auto m = static_cast<std::size_t>(muscle_of_[index]);
    value_[m] = std::min(config_.trace_cap, trace(m, now_ms) + 1.0);
    stamp_[m] = now_ms;
  }

  std::array<double, kNaoVoiceMuscles> activation(double now_ms) const {
    std::array<double, kNaoVoiceMuscles> a{};
    for (std::size_t m = 0; m < kNaoVoiceMuscles; ++m)
      a[m] = std::clamp(trace(m, now_ms) / std::max(1e-9, config_.trace_cap), 0.0, 1.0);
    return a;
  }

  // While AARNN holds this network for an LLM mirror the voice is silent.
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

  const NaoVoiceConfig &config() const { return config_; }

 private:
  double trace(std::size_t m, double now_ms) const {
    if (value_[m] <= 0.0)
      return 0.0;
    const double elapsed = std::max(0.0, now_ms - stamp_[m]);
    return value_[m] * std::exp(-elapsed / std::max(1.0, config_.trace_tau_ms));
  }

  NaoVoiceConfig config_;
  std::array<int, kNaoVoiceMuscles> channel_{};
  std::vector<int> muscle_of_;
  std::array<double, kNaoVoiceMuscles> value_{};
  std::array<double, kNaoVoiceMuscles> stamp_{};
  bool paused_ = false;
};

// Source-filter synthesis of the voice at sample_rate_hz. The default gain
// puts an open vowel at full breath pressure near 0.15 RMS of full scale:
// about 70 dB SPL at 1 m from the fork's ear speakers (85 dB SPL at 1 m for a
// full-scale sine), a child's loud voice; ordinary vowels sit nearer 60 dB.
class NaoVoiceSynth {
 public:
  explicit NaoVoiceSynth(double sample_rate_hz = 16000.0, double gain = 0.08)
      : fs_(std::max(1000.0, sample_rate_hz)), gain_(gain) {}

  double sample_rate_hz() const { return fs_; }

  // Render n samples moving smoothly (5 ms) towards `target`.
  void render(const NaoVoiceParams &target, float *out, std::size_t n) {
    const double smooth = 1.0 - std::exp(-1.0 / (fs_ * 0.005));
    for (std::size_t s = 0; s < n; ++s) {
      cur_.f0_hz += smooth * (target.f0_hz - cur_.f0_hz);
      cur_.pressure += smooth * (target.pressure - cur_.pressure);
      cur_.voicing += smooth * (target.voicing - cur_.voicing);
      for (int k = 0; k < 3; ++k) {
        cur_.formant_hz[k] += smooth * (target.formant_hz[k] - cur_.formant_hz[k]);
        cur_.bandwidth_hz[k] += smooth * (target.bandwidth_hz[k] - cur_.bandwidth_hz[k]);
      }
      // Glottal flow (Rosenberg): opening 40 %, closing 16 % of the period.
      phase_ += cur_.f0_hz / fs_;
      if (phase_ >= 1.0)
        phase_ -= std::floor(phase_);
      double flow = 0.0;
      if (phase_ < 0.4)
        flow = 0.5 * (1.0 - std::cos(kPi * phase_ / 0.4));
      else if (phase_ < 0.56)
        flow = std::cos(kPi * (phase_ - 0.4) / 0.32);
      const double noise = uniform() * 2.0 - 1.0;
      // Breath turbulence: whisper without phonation, a little in any voice.
      const double source = cur_.voicing * flow + (0.25 * (1.0 - cur_.voicing) + 0.03) * noise;
      double y = source * cur_.pressure;
      for (int k = 0; k < 3; ++k)
        y = resonate(k, y);
      // Lip radiation: first difference.
      const double radiated = y - last_;
      last_ = y;
      out[s] = static_cast<float>(std::tanh(gain_ * 6.0 * radiated));
    }
  }

  void reset() {
    cur_ = {};
    cur_.pressure = 0.0;
    phase_ = 0.0;
    last_ = 0.0;
    for (auto &state : state_)
      state = {0.0, 0.0};
  }

 private:
  static constexpr double kPi = 3.14159265358979323846;

  // Klatt resonator with unity gain at 0 Hz.
  double resonate(int k, double x) {
    const double t = 1.0 / fs_;
    const double c = -std::exp(-2.0 * kPi * cur_.bandwidth_hz[k] * t);
    const double b = 2.0 * std::exp(-kPi * cur_.bandwidth_hz[k] * t) *
                     std::cos(2.0 * kPi * cur_.formant_hz[k] * t);
    const double a = 1.0 - b - c;
    const double y = a * x + b * state_[k][0] + c * state_[k][1];
    state_[k][1] = state_[k][0];
    state_[k][0] = y;
    return y;
  }

  double uniform() {
    rng_ = rng_ * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(rng_ >> 11) * (1.0 / 9007199254740992.0);
  }

  double fs_;
  double gain_;
  NaoVoiceParams cur_{};
  double phase_ = 0.0;
  double last_ = 0.0;
  std::array<std::array<double, 2>, 3> state_{};
  std::uint64_t rng_ = 0x9E3779B97F4A7C15ULL;
};

}  // namespace nm_webots
