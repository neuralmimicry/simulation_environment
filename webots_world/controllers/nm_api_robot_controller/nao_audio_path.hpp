// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// The PCM path between the NAO+ microphones and speakers and the hearing and
// voice models, Webots-free so it can be tested without a simulator:
//
//   - microphone buffers to float: the simulated-acoustics Webots fork
//     (neuralmimicry/webots feat/simulated-acoustics, interface v1) delivers
//     mono int16 (little-endian, full scale 32767) or float32 (full scale 1)
//     per Microphone device, wb_microphone_get_sample_size in bytes;
//   - an integer decimator for microphones sampled faster than the hearing
//     rate (fourth-order Butterworth low-pass, then every k-th sample);
//   - a stub room for runs without simulated acoustics (stock Webots
//     microphones deliver nothing): the robot hears its own voice, delayed and
//     attenuated from each ear speaker to each microphone as the fork would
//     (c = 343 m/s, near field clamped at 2 cm, 85 dB SPL at 1 m for full scale,
//     microphone sensitivity -26 dBFS at 94 dB SPL), plus a -70 dBFS noise
//     floor. Tests and pace measurements only; it is off unless asked for.

#include "nao_hearing.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace nm_webots {

enum class NaoPcmFormat { int16, float32 };

inline bool parse_nao_pcm_format(const std::string &text, NaoPcmFormat &format) {
  if (text == "int16" || text == "s16") {
    format = NaoPcmFormat::int16;
    return true;
  }
  if (text == "float32" || text == "f32") {
    format = NaoPcmFormat::float32;
    return true;
  }
  return false;
}

inline std::size_t nao_pcm_bytes_per_sample(NaoPcmFormat format) {
  return format == NaoPcmFormat::int16 ? 2 : 4;
}

// Appends the samples of one microphone buffer to `out`, full scale 1.
inline std::size_t nao_pcm_to_float(const void *data, std::size_t bytes, NaoPcmFormat format,
                                    std::vector<float> &out) {
  if (!data)
    return 0;
  const std::size_t width = nao_pcm_bytes_per_sample(format);
  const std::size_t count = bytes / width;
  const auto *raw = static_cast<const unsigned char *>(data);
  out.reserve(out.size() + count);
  for (std::size_t i = 0; i < count; ++i) {
    if (format == NaoPcmFormat::int16) {
      const auto value = static_cast<std::int16_t>(
          static_cast<std::uint16_t>(raw[2 * i]) | (static_cast<std::uint16_t>(raw[2 * i + 1]) << 8));
      out.push_back(static_cast<float>(value) / 32767.0f);
    } else {
      float value;
      std::memcpy(&value, raw + 4 * i, sizeof(value));
      out.push_back(std::isfinite(value) ? nao_flush_subnormal(value) : 0.0f);
    }
  }
  return count;
}

// Integer-factor decimator: two RBJ low-pass biquads (Butterworth, Q 0.5412
// and 1.3066) at 0.45 of the output rate, then every factor-th sample.
class NaoDecimator {
 public:
  void configure(int factor, double input_rate_hz) {
    factor_ = std::max(1, factor);
    phase_ = 0;
    for (auto &state : state_)
      state = {0.0, 0.0, 0.0, 0.0};
    if (factor_ == 1)
      return;
    const double cutoff = 0.45 * input_rate_hz / factor_;
    const double w = 2.0 * kNaoHearingPi * cutoff / input_rate_hz;
    const std::array<double, 2> q{0.5412, 1.3066};
    for (std::size_t k = 0; k < 2; ++k) {
      const double alpha = std::sin(w) / (2.0 * q[k]);
      const double a0 = 1.0 + alpha;
      const double c = std::cos(w);
      coeff_[k] = {(1.0 - c) / 2.0 / a0, (1.0 - c) / a0, (1.0 - c) / 2.0 / a0,
                   -2.0 * c / a0, (1.0 - alpha) / a0};
    }
  }

  int factor() const { return factor_; }

  // Filters `in` and appends the kept samples to `out`.
  void process(const float *in, std::size_t n, std::vector<float> &out) {
    if (factor_ == 1) {
      out.insert(out.end(), in, in + n);
      return;
    }
    for (std::size_t i = 0; i < n; ++i) {
      double x = in[i];
      for (std::size_t k = 0; k < 2; ++k) {
        const auto &c = coeff_[k];
        auto &s = state_[k];  // x1, x2, y1, y2
        double y = c[0] * x + c[1] * s[0] + c[2] * s[1] - c[3] * s[2] - c[4] * s[3];
        nao_flush_tiny(y);  // see kNaoAudioTiny
        s[1] = s[0];
        s[0] = x;
        s[3] = s[2];
        s[2] = y;
        x = y;
      }
      if (phase_ == 0)
        out.push_back(static_cast<float>(x));
      phase_ = (phase_ + 1) % factor_;
    }
  }

 private:
  int factor_ = 1;
  int phase_ = 0;
  std::array<std::array<double, 5>, 2> coeff_{};
  std::array<std::array<double, 4>, 2> state_{};
};

// The robot's own voice at its microphones, for runs without simulated
// acoustics (see the header comment).
class NaoSelfHearingStub {
 public:
  void configure(const std::vector<NaoMicrophone> &microphones,
                 const std::vector<NaoMicrophone> &speakers, double sample_rate_hz,
                 double noise_dbfs = -70.0) {
    fs_ = sample_rate_hz;
    paths_.assign(microphones.size(), {});
    std::size_t longest = 1;
    for (std::size_t m = 0; m < microphones.size(); ++m)
      for (const auto &speaker : speakers) {
        double d = 0.0;
        for (std::size_t k = 0; k < 3; ++k)
          d += std::pow(microphones[m].position[k] - speaker.position[k], 2.0);
        d = std::sqrt(d);
        Path path;
        path.delay = d / 343.0 * fs_;
        path.gain = kPeakAtOneMetre / std::max(0.02, d);  // Near field clamped at 2 cm.
        longest = std::max(longest, static_cast<std::size_t>(std::ceil(path.delay)) + 2);
        paths_[m].push_back(path);
      }
    history_.assign(longest, 0.0f);
    write_ = 0;
    noise_rms_ = std::pow(10.0, noise_dbfs / 20.0);
  }

  // Feed the voice block (one mono signal radiated by every speaker) and get
  // each microphone's block of the same length.
  void render(const float *voice, std::size_t n, std::vector<std::vector<float>> &mics) {
    mics.assign(paths_.size(), std::vector<float>(n, 0.0f));
    const std::size_t size = history_.size();
    for (std::size_t s = 0; s < n; ++s) {
      history_[write_] = voice ? voice[s] : 0.0f;
      for (std::size_t m = 0; m < paths_.size(); ++m) {
        double y = 0.0;
        for (const auto &path : paths_[m]) {
          const double back = path.delay;
          const auto whole = static_cast<std::size_t>(back);
          const double frac = back - static_cast<double>(whole);
          const float a = history_[(write_ + size - whole % size) % size];
          const float b = history_[(write_ + size - (whole + 1) % size) % size];
          y += path.gain * ((1.0 - frac) * a + frac * b);
        }
        // Uniform noise of the given RMS: sqrt(3) * rms * U(-1, 1).
        y += 1.7320508 * noise_rms_ * (2.0 * uniform() - 1.0);
        mics[m][s] = static_cast<float>(y);
      }
      write_ = (write_ + 1) % size;
    }
  }

 private:
  // 2e-5 Pa * 10^((85 dB SPL - 26 dB) / 20): a full-scale sine's peak at the
  // microphone 1 m away, as in the fork's level model.
  static constexpr double kPeakAtOneMetre = 0.0178;

  struct Path {
    double delay = 0.0;  // samples
    double gain = 0.0;
  };

  double uniform() {
    rng_ = rng_ * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(rng_ >> 11) * (1.0 / 9007199254740992.0);
  }

  double fs_ = 16000.0;
  std::vector<std::vector<Path>> paths_;
  std::vector<float> history_;
  std::size_t write_ = 0;
  double noise_rms_ = 0.0;
  std::uint64_t rng_ = 0x2545F4914F6CDD1DULL;
};

}  // namespace nm_webots
