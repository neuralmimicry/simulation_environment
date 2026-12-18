// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// Hearing for NAO+ full-body networks: a cochlea-like encoding of the four
// head microphones' PCM into labelled sensory channels.
//
//   - Cochlea. Per microphone, a bank of 4th-order gammatone filters with
//     centres equally spaced on the ERB-rate scale (Glasberg and Moore) and
//     bandwidth 1.019 ERB, run as complex baseband filters (Holdsworth's
//     method), so each band gives its Hilbert envelope and phase.
//   - Auditory nerve, per microphone and band (labels
//     "<microphone>/erbNN.sustained" and ".onset"):
//       sustained: the band level, integrated over level_tau_ms, in dB full
//         scale mapped from [floor_dbfs, floor_dbfs + range_db] to [0, 1]
//         (tonic fibres);
//       onset: the rise of that level over an adapted level (adaptation_tau_ms),
//         onset_db for 1 (phasic fibres; an event, held for the frame).
//   - Binaural brainstem stages, because a frame of spikes every 250 ms cannot
//     carry sub-millisecond timing:
//       "Hearing/ITD/<low|mid>.<left|right|front|rear>_leads": interaural time
//         difference in the low bands (below itd_split_hz, and itd_split_hz to
//         itd_limit_hz), from the interaural phase of each band, as the
//         two-channel (hemifield) code of the mammalian medial superior olive;
//         left/right from the left-right microphone pairs, front/rear from the
//         front-rear pairs, 1 at the largest delay the pair allows;
//       "Hearing/ILD/high.<left|right|front|rear>_louder": interaural level
//         difference above itd_limit_hz (lateral superior olive), each band
//         weighted by its level above the floor, 1 at ild_full_db.
//
// The microphones' positions (head frame) decide which is front, rear, left
// and right and the largest delay of each pair. Webots-free; NaoLabelIo feeds
// it the PCM.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace nm_webots {

inline constexpr double kNaoHearingPi = 3.14159265358979323846;

// Values this far below full scale (-600 dB, while the quietest channel reads
// floor_dbfs) cannot reach any channel, so the filters set them to zero.
// Without that, a filter ringing down in silence ends up in subnormal numbers
// and stays there (once k * s rounds to zero the state stops decaying), and on
// x86 each instruction that reads a subnormal takes a microcode assist of
// about 150 cycles: on the shared NAO this cost about 3 ms of every 8 ms
// step, which the whole world waited for. Between two flushes (one 1 ms hop
// here, one sample in NaoDecimator) a value falls by far less than the factor
// from 1e-30 down to the smallest normal double, so it never gets there.
inline constexpr double kNaoAudioTiny = 1e-30;
inline void nao_flush_tiny(double &value) {
  if (std::fabs(value) < kNaoAudioTiny)
    value = 0.0;
}
// A subnormal float reads as zero. The test looks at the bits, so it never
// uses the subnormal as an operand itself.
inline float nao_flush_subnormal(float value) {
  std::uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  return (bits & 0x7f800000u) == 0u ? 0.0f : value;
}

inline double nao_erb_hz(double hz) { return 24.7 * (4.37 * hz / 1000.0 + 1.0); }
inline double nao_erb_rate(double hz) { return 21.4 * std::log10(4.37 * hz / 1000.0 + 1.0); }
inline double nao_erb_rate_to_hz(double rate) {
  return (std::pow(10.0, rate / 21.4) - 1.0) * 1000.0 / 4.37;
}

// Band centres equally spaced on the ERB-rate scale, low_hz and high_hz
// included. The network generator uses the same formula.
inline std::vector<double> nao_hearing_band_centres(int bands, double low_hz, double high_hz) {
  std::vector<double> centres;
  if (bands <= 0 || !(high_hz > low_hz) || low_hz <= 0.0)
    return centres;
  const double lo = nao_erb_rate(low_hz);
  const double hi = nao_erb_rate(high_hz);
  for (int b = 0; b < bands; ++b) {
    const double rate = bands == 1 ? lo : lo + (hi - lo) * b / (bands - 1);
    centres.push_back(nao_erb_rate_to_hz(rate));
  }
  return centres;
}

struct NaoMicrophone {
  std::string name;
  std::array<double, 3> position{0.0, 0.0, 0.0};  // head frame, metres
};

struct NaoHearingConfig {
  double sample_rate_hz = 16000.0;
  std::vector<double> centres_hz;
  double floor_dbfs = -70.0;
  double range_db = 60.0;
  double level_tau_ms = 20.0;
  double adaptation_tau_ms = 60.0;
  double onset_db = 12.0;
  double binaural_tau_ms = 80.0;
  double itd_split_hz = 500.0;
  double itd_limit_hz = 1400.0;
  double ild_full_db = 10.0;
  double speed_of_sound = 343.0;
};

class NaoHearing {
 public:
  // `labels` is the network's whole sensory label list; the channels this
  // encoder recognises become names(), in label order.
  void configure(const NaoHearingConfig &config, const std::vector<NaoMicrophone> &microphones,
                 const std::vector<std::string> &labels) {
    config_ = config;
    mics_ = microphones;
    const double fs = std::max(1000.0, config_.sample_rate_hz);
    bands_.clear();
    for (double fc : config_.centres_hz) {
      Band band;
      band.fc = fc;
      band.rot_re = std::cos(2.0 * kNaoHearingPi * fc / fs);
      band.rot_im = std::sin(2.0 * kNaoHearingPi * fc / fs);
      band.pole = std::exp(-2.0 * kNaoHearingPi * 1.019 * nao_erb_hz(fc) / fs);
      bands_.push_back(band);
    }
    const std::size_t m = mics_.size(), b = bands_.size();
    stage_.assign(m * b, std::array<double, 8>{});
    power_.assign(m * b, 0.0);
    adapted_db_.assign(m * b, config_.floor_dbfs);
    onset_peak_.assign(m * b, 0.0);
    level_alpha_ = 1.0 - std::exp(-1.0 / (fs * 1e-3 * std::max(0.1, config_.level_tau_ms)));
    binaural_alpha_ = 1.0 - std::exp(-1.0 / (fs * 1e-3 * std::max(0.1, config_.binaural_tau_ms)));
    hop_ = std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(fs / 1000.0)));
    adapt_beta_ = 1.0 - std::exp(-static_cast<double>(hop_) /
                                 (fs * 1e-3 * std::max(0.1, config_.adaptation_tau_ms)));
    since_hop_ = 0;
    assign_quadrants();
    cross_.assign(pairs_.size() * b, {0.0, 0.0});

    channels_.clear();
    names_.clear();
    for (const auto &label : labels) {
      Channel channel;
      if (!parse(label, channel))
        continue;
      channels_.push_back(channel);
      names_.push_back(label);
    }
  }

  const std::vector<std::string> &names() const { return names_; }
  std::size_t microphones() const { return mics_.size(); }
  std::size_t bands() const { return bands_.size(); }
  const NaoHearingConfig &config() const { return config_; }
  const std::vector<NaoMicrophone> &microphone_list() const { return mics_; }

  // Feed n samples per microphone, in [-1, 1]; pcm[i] belongs to microphone
  // i of configure(); a null pointer is silence.
  void process(const std::vector<const float *> &pcm, std::size_t n) {
    const std::size_t m = mics_.size(), nb = bands_.size();
    if (m == 0 || nb == 0 || n == 0)
      return;
    // One band and microphone at a time over the whole block, in plain real
    // arithmetic: tight loops the CPU can pipeline (std::complex<double>
    // products would go through the IEEE-checking __muldc3 call).
    mix_re_.resize(n);
    mix_im_.resize(n);
    z_re_.resize(m * n);
    z_im_.resize(m * n);
    // Each microphone's block in double once, not once per band; a missing
    // microphone is silence.
    in_.resize(m * n);
    for (std::size_t i = 0; i < m; ++i) {
      const float *x = i < pcm.size() ? pcm[i] : nullptr;
      double *in = in_.data() + i * n;
      for (std::size_t s = 0; s < n; ++s)
        in[s] = x ? static_cast<double>(nao_flush_subnormal(x[s])) : 0.0;
    }
    for (std::size_t b = 0; b < nb; ++b) {
      Band &band = bands_[b];
      double pr = band.ph_re, pi = band.ph_im;
      for (std::size_t s = 0; s < n; ++s) {
        mix_re_[s] = pr;  // conj(phase) mixes the band down to 0 Hz
        mix_im_[s] = -pi;
        const double re = pr * band.rot_re - pi * band.rot_im;
        pi = pr * band.rot_im + pi * band.rot_re;
        pr = re;
      }
      const double norm = std::hypot(pr, pi);  // Stay on the unit circle.
      band.ph_re = pr / norm;
      band.ph_im = pi / norm;
      const bool binaural = band.fc < config_.itd_limit_hz && !pairs_.empty();
      const double k = 1.0 - band.pole;
      for (std::size_t i = 0; i < m; ++i) {
        const double *in = in_.data() + i * n;
        auto &st = stage_[i * nb + b];
        double s0r = st[0], s0i = st[1], s1r = st[2], s1i = st[3];
        double s2r = st[4], s2i = st[5], s3r = st[6], s3i = st[7];
        const std::size_t index = i * nb + b;
        double power = power_[index];
        std::size_t since_hop = since_hop_;
        double *zr = z_re_.data() + i * n;
        double *zi = z_im_.data() + i * n;
        for (std::size_t s = 0; s < n; ++s) {
          const double v = in[s];
          s0r += k * (v * mix_re_[s] - s0r);
          s0i += k * (v * mix_im_[s] - s0i);
          s1r += k * (s0r - s1r);
          s1i += k * (s0i - s1i);
          s2r += k * (s1r - s2r);
          s2i += k * (s1i - s2i);
          s3r += k * (s2r - s3r);
          s3i += k * (s2i - s3i);
          // 2|z|^2 is the band's mean-square level for a tone at the centre.
          power += level_alpha_ * (2.0 * (s3r * s3r + s3i * s3i) - power);
          zr[s] = s3r;
          zi[s] = s3i;
          if (++since_hop >= hop_) {
            since_hop = 0;
            adapt(index, power);
            for (double *state : {&s0r, &s0i, &s1r, &s1i, &s2r, &s2i, &s3r, &s3i, &power})
              nao_flush_tiny(*state);
          }
        }
        st = {s0r, s0i, s1r, s1i, s2r, s2i, s3r, s3i};
        power_[index] = power;
      }
      if (!binaural)
        continue;
      for (std::size_t p = 0; p < pairs_.size(); ++p) {
        // Smoothed z_a conj(z_b).
        const double *ar = z_re_.data() + pairs_[p].a * n, *ai = z_im_.data() + pairs_[p].a * n;
        const double *br = z_re_.data() + pairs_[p].b * n, *bi = z_im_.data() + pairs_[p].b * n;
        auto &cross = cross_[p * nb + b];
        double cr = cross[0], ci = cross[1];
        for (std::size_t s = 0; s < n; ++s) {
          cr += binaural_alpha_ * (ar[s] * br[s] + ai[s] * bi[s] - cr);
          ci += binaural_alpha_ * (ai[s] * br[s] - ar[s] * bi[s] - ci);
        }
        // binaural_tau_ms is long: the smoothed product decays slowly enough
        // to be flushed once per block.
        nao_flush_tiny(cr);
        nao_flush_tiny(ci);
        cross = {cr, ci};
      }
    }
    since_hop_ = (since_hop_ + n) % hop_;
  }

  // Channel values for names(), in [0, 1]. Onsets report their peak since
  // the previous call (NaoLabelFrame then holds them for the frame).
  void take_step_values(float *out) {
    for (std::size_t c = 0; c < channels_.size(); ++c)
      out[c] = static_cast<float>(value(channels_[c]));
    std::fill(onset_peak_.begin(), onset_peak_.end(), 0.0);
  }

  // Whether a filter state is subnormal (tests: see kNaoAudioTiny).
  bool has_subnormal_state() const {
    const auto subnormal = [](double v) { return std::fpclassify(v) == FP_SUBNORMAL; };
    for (const auto &st : stage_)
      if (std::any_of(st.begin(), st.end(), subnormal))
        return true;
    for (const auto &cross : cross_)
      if (subnormal(cross[0]) || subnormal(cross[1]))
        return true;
    return std::any_of(power_.begin(), power_.end(), subnormal);
  }

  // Band level in dB full scale (tests and diagnostics).
  double level_db(std::size_t mic, std::size_t band) const {
    return 10.0 * std::log10(power_.at(mic * bands_.size() + band) + 1e-15);
  }

  void reset() {
    for (auto &st : stage_)
      st.fill(0.0);
    std::fill(power_.begin(), power_.end(), 0.0);
    std::fill(adapted_db_.begin(), adapted_db_.end(), config_.floor_dbfs);
    std::fill(onset_peak_.begin(), onset_peak_.end(), 0.0);
    for (auto &cross : cross_)
      cross = {0.0, 0.0};
  }

 private:
  struct Band {
    double fc = 0.0;
    double rot_re = 1.0, rot_im = 0.0;  // per-sample rotation e^(i 2 pi fc / fs)
    double ph_re = 1.0, ph_im = 0.0;    // oscillator phase
    double pole = 0.0;
  };
  enum class Kind { sustained, onset, itd, ild };
  enum class Axis { left_right, front_rear };
  struct Channel {
    Kind kind = Kind::sustained;
    std::size_t mic = 0;
    std::size_t band = 0;
    int group = 0;  // ITD: 0 low, 1 mid
    Axis axis = Axis::left_right;
    int sign = 1;   // +1 left/front, -1 right/rear
  };
  // A microphone pair: `a` is the left (left-right pairs) or front
  // (front-rear pairs) microphone; max_delay_s is distance / c.
  struct Pair {
    std::size_t a = 0, b = 0;
    Axis axis = Axis::left_right;
    double max_delay_s = 0.0;
  };

  void assign_quadrants() {
    pairs_.clear();
    quadrant_ok_ = false;
    if (mics_.size() != 4)
      return;
    double mean_x = 0.0;
    for (const auto &mic : mics_)
      mean_x += mic.position[0] / 4.0;
    int fl = -1, fr = -1, rl = -1, rr = -1;
    for (int i = 0; i < 4; ++i) {
      const bool front = mics_[i].position[0] >= mean_x;
      const bool left = mics_[i].position[1] > 0.0;
      int &slot = front ? (left ? fl : fr) : (left ? rl : rr);
      if (slot >= 0)
        return;  // Two microphones in one quadrant: no binaural channels.
      slot = i;
    }
    const auto distance = [&](int a, int b) {
      double d = 0.0;
      for (int k = 0; k < 3; ++k)
        d += std::pow(mics_[a].position[k] - mics_[b].position[k], 2.0);
      return std::sqrt(d);
    };
    const auto add = [&](int a, int b, Axis axis) {
      pairs_.push_back({static_cast<std::size_t>(a), static_cast<std::size_t>(b), axis,
                        distance(a, b) / config_.speed_of_sound});
    };
    add(fl, fr, Axis::left_right);
    add(rl, rr, Axis::left_right);
    add(fl, rl, Axis::front_rear);
    add(fr, rr, Axis::front_rear);
    left_ = {static_cast<std::size_t>(fl), static_cast<std::size_t>(rl)};
    right_ = {static_cast<std::size_t>(fr), static_cast<std::size_t>(rr)};
    front_ = {static_cast<std::size_t>(fl), static_cast<std::size_t>(fr)};
    rear_ = {static_cast<std::size_t>(rl), static_cast<std::size_t>(rr)};
    quadrant_ok_ = true;
  }

  // Every hop (about 1 ms): the onset is the level's rise over the adapted
  // level, which then follows the level.
  void adapt(std::size_t k, double power) {
    const double level = std::max(10.0 * std::log10(power + 1e-15), config_.floor_dbfs);
    const double onset = std::clamp((level - adapted_db_[k]) / std::max(1e-6, config_.onset_db), 0.0, 1.0);
    onset_peak_[k] = std::max(onset_peak_[k], onset);
    adapted_db_[k] += adapt_beta_ * (level - adapted_db_[k]);
  }

  double sustained(std::size_t mic, std::size_t band) const {
    const double db = 10.0 * std::log10(power_[mic * bands_.size() + band] + 1e-15);
    return std::clamp((db - config_.floor_dbfs) / std::max(1e-6, config_.range_db), 0.0, 1.0);
  }

  bool group_has(int group, double fc) const {
    if (fc >= config_.itd_limit_hz)
      return false;
    return group == 0 ? fc < config_.itd_split_hz : fc >= config_.itd_split_hz;
  }

  double itd(int group, Axis axis) const {
    double sum = 0.0, weight = 0.0;
    const std::size_t nb = bands_.size();
    for (std::size_t p = 0; p < pairs_.size(); ++p) {
      if (pairs_[p].axis != axis || pairs_[p].max_delay_s <= 0.0)
        continue;
      for (std::size_t b = 0; b < nb; ++b) {
        if (!group_has(group, bands_[b].fc))
          continue;
        // Only bands the microphones hear above the floor carry timing.
        if (sustained(pairs_[p].a, b) <= 0.0 && sustained(pairs_[p].b, b) <= 0.0)
          continue;
        const auto &c = cross_[p * nb + b];
        const double w = std::hypot(c[0], c[1]);
        if (w <= 0.0)
          continue;
        const double delay = std::atan2(c[1], c[0]) / (2.0 * kNaoHearingPi * bands_[b].fc);
        sum += w * std::clamp(delay / pairs_[p].max_delay_s, -1.0, 1.0);
        weight += w;
      }
    }
    return weight > 0.0 ? sum / weight : 0.0;
  }

  // Level difference per high band, weighted by how far the band is above
  // the floor, so silent bands do not dilute the cue.
  double ild(Axis axis) const {
    const auto &first = axis == Axis::left_right ? left_ : front_;
    const auto &second = axis == Axis::left_right ? right_ : rear_;
    double sum = 0.0, weight = 0.0;
    for (std::size_t band = 0; band < bands_.size(); ++band) {
      if (bands_[band].fc < config_.itd_limit_hz)
        continue;
      double a = 0.0, b = 0.0, w = 0.0;
      for (std::size_t mic : first) {
        a += 0.5 * std::max(config_.floor_dbfs, level_db(mic, band));
        w = std::max(w, sustained(mic, band));
      }
      for (std::size_t mic : second) {
        b += 0.5 * std::max(config_.floor_dbfs, level_db(mic, band));
        w = std::max(w, sustained(mic, band));
      }
      sum += w * (a - b);
      weight += w;
    }
    if (weight <= 0.0)
      return 0.0;
    return std::clamp(sum / weight / std::max(1e-6, config_.ild_full_db), -1.0, 1.0);
  }

  double value(const Channel &channel) const {
    switch (channel.kind) {
      case Kind::sustained:
        return sustained(channel.mic, channel.band);
      case Kind::onset:
        return onset_peak_[channel.mic * bands_.size() + channel.band];
      case Kind::itd:
        return quadrant_ok_ ? std::max(0.0, channel.sign * itd(channel.group, channel.axis)) : 0.0;
      case Kind::ild:
        return quadrant_ok_ ? std::max(0.0, channel.sign * ild(channel.axis)) : 0.0;
    }
    return 0.0;
  }

  bool parse(const std::string &label, Channel &channel) const {
    // "<microphone>/erbNN.sustained" | ".onset"
    for (std::size_t i = 0; i < mics_.size(); ++i) {
      const std::string prefix = mics_[i].name + "/erb";
      if (label.compare(0, prefix.size(), prefix) != 0)
        continue;
      const std::size_t dot = label.find('.', prefix.size());
      if (dot == std::string::npos)
        return false;
      const std::string digits = label.substr(prefix.size(), dot - prefix.size());
      if (digits.empty() || digits.find_first_not_of("0123456789") != std::string::npos)
        return false;
      const std::size_t band = static_cast<std::size_t>(std::atoi(digits.c_str()));
      const std::string kind = label.substr(dot + 1);
      if (band >= bands_.size() || (kind != "sustained" && kind != "onset"))
        return false;
      channel.kind = kind == "onset" ? Kind::onset : Kind::sustained;
      channel.mic = i;
      channel.band = band;
      return true;
    }
    // "Hearing/ITD/<low|mid>.<dir>_leads", "Hearing/ILD/high.<dir>_louder"
    static const std::string kItd = "Hearing/ITD/", kIld = "Hearing/ILD/high.";
    std::string direction;
    if (label.compare(0, kItd.size(), kItd) == 0) {
      const std::size_t dot = label.find('.', kItd.size());
      if (dot == std::string::npos)
        return false;
      const std::string group = label.substr(kItd.size(), dot - kItd.size());
      if (group != "low" && group != "mid")
        return false;
      const std::string rest = label.substr(dot + 1);
      const std::string suffix = "_leads";
      if (rest.size() <= suffix.size() || rest.compare(rest.size() - suffix.size(), suffix.size(), suffix) != 0)
        return false;
      channel.kind = Kind::itd;
      channel.group = group == "low" ? 0 : 1;
      direction = rest.substr(0, rest.size() - suffix.size());
    } else if (label.compare(0, kIld.size(), kIld) == 0) {
      const std::string rest = label.substr(kIld.size());
      const std::string suffix = "_louder";
      if (rest.size() <= suffix.size() || rest.compare(rest.size() - suffix.size(), suffix.size(), suffix) != 0)
        return false;
      channel.kind = Kind::ild;
      direction = rest.substr(0, rest.size() - suffix.size());
    } else {
      return false;
    }
    if (direction == "left" || direction == "right")
      channel.axis = Axis::left_right;
    else if (direction == "front" || direction == "rear")
      channel.axis = Axis::front_rear;
    else
      return false;
    channel.sign = (direction == "left" || direction == "front") ? 1 : -1;
    return true;
  }

  NaoHearingConfig config_;
  std::vector<NaoMicrophone> mics_;
  std::vector<Band> bands_;
  std::vector<std::array<double, 8>> stage_;  // 4 complex stages: re, im
  std::vector<double> power_;
  std::vector<double> adapted_db_;
  std::vector<double> onset_peak_;
  std::vector<std::array<double, 2>> cross_;  // smoothed z_a conj(z_b)
  std::vector<double> in_, mix_re_, mix_im_, z_re_, z_im_;  // per-block scratch
  std::vector<Pair> pairs_;
  std::array<std::size_t, 2> left_{}, right_{}, front_{}, rear_{};
  bool quadrant_ok_ = false;
  double level_alpha_ = 0.0;
  double binaural_alpha_ = 0.0;
  double adapt_beta_ = 0.0;
  std::size_t hop_ = 16;
  std::size_t since_hop_ = 0;
  std::vector<Channel> channels_;
  std::vector<std::string> names_;
};

}  // namespace nm_webots
