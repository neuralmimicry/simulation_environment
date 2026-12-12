// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// Webots glue for NAO+ hearing and voice (NaoPlus.proto: four head
// Microphones, two ear Speakers), written against the simulated-acoustics
// Webots fork (neuralmimicry/webots feat/simulated-acoustics), interface
// v1.1:
//
//   - Microphones: the standard C API (the C++ API has no Microphone class in
//     R2027a). Enabled at period P, a microphone's buffer after a step holds
//     every sample since its previous delivery (mono, oldest first,
//     contiguous), or is empty when less than P has passed; the size is in
//     bytes; default 16 kHz int16. All microphones share one sample clock, so
//     same-step blocks are sample-aligned and interaural delays are physical.
//     NM_NAO_MIC_SAMPLE_FORMAT (int16|float32) and NM_NAO_MIC_SAMPLE_RATE_HZ
//     override the defaults when a world sets the fork's sampleFormat or
//     sampleRate fields (NaoPlus.proto leaves them at the defaults).
//   - Speakers: the voice streams one control step of mono float PCM per
//     step through wb_speaker_stream_samples (gapless, one step of latency),
//     with wb_speaker_get_stream_queue for flow control. Both are bound as
//     weak symbols, so the controller still links and runs on stock Webots
//     R2027a, where the voice is synthesised but not played and the
//     microphones stay silent (the hearing channels then read zero and the
//     controller says so).
//   - NM_NAO_STUB_ACOUSTICS=1 feeds the robot's own voice to its microphones
//     through NaoSelfHearingStub when the microphones deliver nothing (tests
//     and pace measurements on stock Webots only).

#ifndef WB_ALLOW_MIXING_C_AND_CPP_API
#define WB_ALLOW_MIXING_C_AND_CPP_API 1
#endif

#include "nao_audio_path.hpp"
#include "nao_hearing.hpp"
#include "nao_label_contract.hpp"
#include "nao_voice.hpp"

#include <webots/Robot.hpp>
#include <webots/device.h>
#include <webots/microphone.h>
#include <webots/nodes.h>
#include <webots/robot.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

// Interface v1.1 of the simulated-acoustics fork; absent from stock Webots.
extern "C" {
void wb_speaker_stream_samples(WbDeviceTag tag, const float *samples, int count, int sample_rate)
    __attribute__((weak));
int wb_speaker_get_stream_queue(WbDeviceTag tag) __attribute__((weak));
}

namespace nm_webots {

// Devices of a NAO+ body the C++ device list cannot name (microphones) or
// that only NAO+ has, found through the C API.
struct NaoPlusDevices {
  std::vector<std::string> touch;
  std::vector<std::string> microphones;
  std::vector<std::string> speakers;
  bool any() const { return !touch.empty() || !microphones.empty() || !speakers.empty(); }
};

inline NaoPlusDevices nao_plus_devices() {
  NaoPlusDevices found;
  const int count = wb_robot_get_number_of_devices();
  for (int i = 0; i < count; ++i) {
    const WbDeviceTag tag = wb_robot_get_device_by_index(i);
    const char *raw = wb_device_get_name(tag);
    const std::string name = raw ? raw : "";
    const WbNodeType type = wb_device_get_node_type(tag);
    if (type == WB_NODE_MICROPHONE)
      found.microphones.push_back(name);
    else if (type == WB_NODE_SPEAKER)
      found.speakers.push_back(name);
    else if (type == WB_NODE_TOUCH_SENSOR &&
             (name.find("/Touch/") != std::string::npos || name == "ChestBoard/Button"))
      found.touch.push_back(name);
  }
  return found;
}

class NaoAudio {
 public:
  NaoAudio(int timestep_ms, int microphone_period_ms, const NaoLabelSet &labels,
           std::string robot_name)
      : timestep_ms_(std::max(1, timestep_ms)), robot_name_(std::move(robot_name)) {
    if (labels.hearing.present)
      setup_hearing(labels, microphone_period_ms);
    if (labels.voice.present)
      setup_voice(labels);
  }

  // Hearing channel names, in label order; step() writes their values.
  const std::vector<std::string> &hearing_names() const { return hearing_.names(); }
  bool hears() const { return !mic_tags_.empty() && !hearing_.names().empty(); }
  bool speaks() const { return !speaker_tags_.empty(); }
  const std::vector<std::string> &missing_microphones() const { return missing_mics_; }
  const std::vector<std::string> &missing_speakers() const { return missing_speakers_; }

  // One control step: play this step of the voice, then hear what the
  // microphones delivered. `activation` is the vocal muscles' activation
  // (null: silent); `hearing_out` gets hearing_names().size() values.
  void step(const std::array<double, kNaoVoiceMuscles> *activation, float *hearing_out) {
    ++steps_;
    const std::vector<float> *voice = speak(activation);
    if (hears()) {
      hear(voice);
      hearing_.take_step_values(hearing_out);
    } else if (!hearing_.names().empty()) {
      std::fill(hearing_out, hearing_out + hearing_.names().size(), 0.0f);
    }
    if (steps_ == kReportAfterSteps)
      report();
  }

  std::string describe() const {
    std::string text = "hearing=";
    if (hearing_.names().empty())
      text += "none";
    else
      text += std::to_string(hearing_.names().size()) + "ch/" + std::to_string(mic_tags_.size()) +
              "mics/" + std::to_string(hearing_.bands()) + "bands@" +
              std::to_string(static_cast<int>(hearing_.config().sample_rate_hz)) + "Hz";
    text += " voice=";
    text += synth_ ? (std::to_string(speaker_tags_.size()) + "speakers " +
                      (wb_speaker_stream_samples ? "streamed" : "not-played(stock-webots)"))
                   : "none";
    if (stub_)
      text += " stub_acoustics=on";
    return text;
  }

 private:
  static constexpr std::uint64_t kReportAfterSteps = 256;

  void setup_hearing(const NaoLabelSet &labels, int period_ms) {
    std::vector<NaoMicrophone> present;
    for (const auto &mic : labels.hearing.microphones) {
      const WbDeviceTag tag = wb_robot_get_device(mic.name.c_str());
      if (tag == 0 || wb_device_get_node_type(tag) != WB_NODE_MICROPHONE) {
        missing_mics_.push_back(mic.name);
        continue;
      }
      wb_microphone_enable(tag, period_ms);
      mic_tags_.push_back(tag);
      present.push_back(mic);
    }
    const char *format = std::getenv("NM_NAO_MIC_SAMPLE_FORMAT");
    if (format && !parse_nao_pcm_format(format, format_))
      std::cerr << "[nm_api_robot] NM_NAO_MIC_SAMPLE_FORMAT=" << format
                << " is not int16 or float32; using int16\n";
    const double hearing_rate = labels.hearing.sample_rate_hz;
    mic_rate_hz_ = hearing_rate;
    if (const char *rate = std::getenv("NM_NAO_MIC_SAMPLE_RATE_HZ"))
      mic_rate_hz_ = std::max(8000.0, std::atof(rate));
    // A microphone sampled at k times the hearing rate is decimated; any
    // other rate is heard at its own rate (the band centres stay the same).
    const double ratio = mic_rate_hz_ / hearing_rate;
    const int factor = static_cast<int>(std::lround(ratio));
    double rate = mic_rate_hz_;
    if (factor > 1 && std::fabs(ratio - factor) < 1e-6)
      rate = hearing_rate;
    decimators_.assign(mic_tags_.size(), {});
    for (auto &decimator : decimators_)
      decimator.configure(rate == mic_rate_hz_ ? 1 : factor, mic_rate_hz_);
    NaoHearingConfig config;
    config.sample_rate_hz = rate;
    config.centres_hz = labels.hearing.centres_hz;
    config.itd_split_hz = labels.hearing.itd_split_hz;
    config.itd_limit_hz = labels.hearing.itd_limit_hz;
    // A microphone missing from the body keeps its slot silent: configure
    // with every labelled microphone so the label channels keep their order.
    hearing_.configure(config, labels.hearing.microphones, labels.sensory);
    mic_slot_.clear();
    for (const auto &mic : present)
      for (std::size_t i = 0; i < labels.hearing.microphones.size(); ++i)
        if (labels.hearing.microphones[i].name == mic.name)
          mic_slot_.push_back(i);
    expected_per_delivery_ = mic_rate_hz_ * period_ms / 1000.0;
    const char *stub = std::getenv("NM_NAO_STUB_ACOUSTICS");
    stub_ = stub && std::string(stub) == "1";
    if (stub_ && labels.voice.present)
      stub_room_.configure(labels.hearing.microphones, labels.voice.speakers, rate);
    stub_rate_hz_ = rate;
  }

  void setup_voice(const NaoLabelSet &labels) {
    for (const auto &speaker : labels.voice.speakers) {
      const WbDeviceTag tag = wb_robot_get_device(speaker.name.c_str());
      if (tag == 0 || wb_device_get_node_type(tag) != WB_NODE_SPEAKER) {
        missing_speakers_.push_back(speaker.name);
        continue;
      }
      speaker_tags_.push_back(tag);
    }
    voice_rate_hz_ = labels.voice.sample_rate_hz;
    synth_ = std::make_unique<NaoVoiceSynth>(voice_rate_hz_);
  }

  const std::vector<float> *speak(const std::array<double, kNaoVoiceMuscles> *activation) {
    if (!synth_)
      return nullptr;
    const auto n = static_cast<std::size_t>(std::lround(voice_rate_hz_ * timestep_ms_ / 1000.0));
    block_.assign(n, 0.0f);
    std::array<double, kNaoVoiceMuscles> zero{};
    const NaoVoiceParams params = nao_voice_params(activation ? *activation : zero);
    synth_->render(params, block_.data(), n);
    double energy = 0.0;
    float peak = 0.0f;
    for (float x : block_) {
      energy += static_cast<double>(x) * x;
      peak = std::max(peak, std::fabs(x));
    }
    const bool audible = peak > 1e-4f;
    if (audible) {
      ++voiced_steps_;
      voice_energy_ += energy;
      voice_samples_ += n;
      f0_sum_ += params.f0_hz * params.voicing;
      voicing_sum_ += params.voicing;
    }
    // Stream while audible and for a short tail, so the speaker's queue
    // neither runs dry mid-sound nor carries silence forever.
    if (audible)
      tail_steps_ = 4;
    if (wb_speaker_stream_samples && (audible || tail_steps_ > 0)) {
      if (!audible)
        --tail_steps_;
      for (WbDeviceTag tag : speaker_tags_) {
        const int queued = wb_speaker_get_stream_queue ? wb_speaker_get_stream_queue(tag) : 0;
        if (queued > static_cast<int>(4 * n)) {
          ++dropped_blocks_;
          continue;  // Keep the latency bounded if playback falls behind.
        }
        wb_speaker_stream_samples(tag, block_.data(), static_cast<int>(n),
                                  static_cast<int>(std::lround(voice_rate_hz_)));
        streamed_samples_ += n;
      }
    }
    return &block_;
  }

  void hear(const std::vector<float> *voice) {
    const std::size_t labelled = hearing_.microphones();
    std::vector<std::vector<float>> pcm(labelled);
    std::size_t delivered = 0, count = 0;
    bool any = false;
    for (std::size_t j = 0; j < mic_tags_.size(); ++j) {
      const int bytes = wb_microphone_get_sample_size(mic_tags_[j]);
      if (bytes <= 0)
        continue;
      std::vector<float> raw;
      nao_pcm_to_float(wb_microphone_get_sample_data(mic_tags_[j]), static_cast<std::size_t>(bytes),
                       format_, raw);
      delivered = std::max(delivered, raw.size());
      decimators_[j].process(raw.data(), raw.size(), pcm[mic_slot_[j]]);
      any = true;
    }
    if (any) {
      simulated_ = true;
      ++deliveries_;
      mic_samples_ += delivered;
      if (!delivery_checked_) {
        delivery_checked_ = true;
        if (std::fabs(static_cast<double>(delivered) - expected_per_delivery_) >
            0.25 * expected_per_delivery_)
          std::cerr << "[nm_api_robot] nao microphones deliver " << delivered
                    << " samples per period, not " << expected_per_delivery_ << " ("
                    << mic_rate_hz_ << " Hz "
                    << (format_ == NaoPcmFormat::int16 ? "int16" : "float32")
                    << "); set NM_NAO_MIC_SAMPLE_RATE_HZ / NM_NAO_MIC_SAMPLE_FORMAT robot="
                    << robot_name_ << "\n";
      }
    } else if (stub_ && !simulated_) {
      std::vector<std::vector<float>> mics;
      const auto n = voice ? voice->size()
                           : static_cast<std::size_t>(std::lround(stub_rate_hz_ * timestep_ms_ / 1000.0));
      stub_room_.render(voice ? voice->data() : nullptr, n, mics);
      for (std::size_t i = 0; i < labelled && i < mics.size(); ++i)
        pcm[i] = std::move(mics[i]);
      ++stub_blocks_;
    } else {
      return;
    }
    for (const auto &channel : pcm)
      count = std::max(count, channel.size());
    std::vector<const float *> pointers(labelled, nullptr);
    for (std::size_t i = 0; i < labelled; ++i) {
      pcm[i].resize(count, 0.0f);  // A silent or missing microphone reads zero.
      pointers[i] = pcm[i].data();
    }
    hearing_.process(pointers, count);
  }

  void report() const {
    std::cout << "[nm_api_robot] nao+ audio robot=" << robot_name_ << " " << describe()
              << " microphone_source="
              << (simulated_ ? "simulated" : stub_ ? "stub(own voice)" : "none")
              << " mic_deliveries=" << deliveries_ << " mic_samples=" << mic_samples_
              << " stub_blocks=" << stub_blocks_ << " voiced_steps=" << voiced_steps_ << "/"
              << steps_ << " voice_rms="
              << (voice_samples_ ? std::sqrt(voice_energy_ / voice_samples_) : 0.0)
              << " mean_f0_hz=" << (voicing_sum_ > 0.0 ? f0_sum_ / voicing_sum_ : 0.0)
              << " streamed_samples=" << streamed_samples_ << " dropped_blocks=" << dropped_blocks_
              << (hears() && !simulated_ && !stub_
                      ? " (no microphone PCM: Webots without simulated acoustics; the hearing "
                        "channels stay silent)"
                      : "")
              << std::endl;
  }

  int timestep_ms_;
  std::string robot_name_;
  NaoHearing hearing_;
  std::vector<WbDeviceTag> mic_tags_;
  std::vector<std::size_t> mic_slot_;
  std::vector<NaoDecimator> decimators_;
  std::vector<std::string> missing_mics_;
  NaoPcmFormat format_ = NaoPcmFormat::int16;
  double mic_rate_hz_ = 16000.0;
  double expected_per_delivery_ = 0.0;
  bool delivery_checked_ = false;
  bool simulated_ = false;
  bool stub_ = false;
  double stub_rate_hz_ = 16000.0;
  NaoSelfHearingStub stub_room_;
  std::vector<WbDeviceTag> speaker_tags_;
  std::vector<std::string> missing_speakers_;
  double voice_rate_hz_ = 16000.0;
  std::unique_ptr<NaoVoiceSynth> synth_;
  std::vector<float> block_;
  int tail_steps_ = 0;
  std::uint64_t steps_ = 0;
  std::uint64_t voiced_steps_ = 0;
  std::uint64_t voice_samples_ = 0;
  double voice_energy_ = 0.0;
  double f0_sum_ = 0.0;
  double voicing_sum_ = 0.0;
  std::uint64_t streamed_samples_ = 0;
  std::uint64_t dropped_blocks_ = 0;
  std::uint64_t deliveries_ = 0;
  std::uint64_t mic_samples_ = 0;
  std::uint64_t stub_blocks_ = 0;
};

}  // namespace nm_webots
