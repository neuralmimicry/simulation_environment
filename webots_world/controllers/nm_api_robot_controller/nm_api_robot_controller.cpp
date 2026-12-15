// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#include <webots/Camera.hpp>
#include <webots/Device.hpp>
#include <webots/Node.hpp>
#include <webots/Supervisor.hpp>
#include <device_mapper.hpp>
#include "camera_sampling.hpp"
#include "coalesced_frame_metrics.hpp"
#include "exploration_gate.hpp"
#include "fly_body_io.hpp"
#include "fly_senses_io.hpp"
#include "fly_label_contract.hpp"
#include "inference_retry_policy.hpp"
#include "nao_body.hpp"
#include "nao_label_io.hpp"
#include "neural_effectors.hpp"

#include <curl/curl.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <mutex>
#include <regex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using nlohmann::json;
using webots::DeviceMapper;
using webots::Supervisor;

namespace {
// Channel contracts between a body and its network. "devices" exposes the
// DeviceMapper's raw sensors and motors. A NAO either exposes 32 encoded
// senses and 16 descending commands (nao_senses_v1 / nao_descending_v1, see
// nao_senses.hpp / nao_effectors.hpp), or, for a network generated from the
// NAO proto's own device labels, those labelled channels in label order
// (nao_proto_labels_v1 / nao_proto_joints_v1, see nao_label_contract.hpp).
constexpr const char *kAutoContract = "auto";
constexpr const char *kDeviceContract = "devices";
constexpr const char *kNaoSensoryContract = "nao_senses_v1";
constexpr const char *kNaoMotorContract = "nao_descending_v1";

struct Binding {
  std::string network_id;
  std::regex sensor_pattern;
  std::regex actuator_pattern;
  std::size_t expected_sensory = 0;
  std::size_t expected_outputs = 0;
  std::string sensory_encoder = kAutoContract;
  std::string motor_decoder = kAutoContract;
  // Zero keeps the fleet-wide inference_interval_ms. A slower per-robot
  // cadence bounds the request rate a body adds to the shared AARNN API.
  int inference_interval_ms = 0;
  // nao_proto_labels_v1 only: the channel label file (connectome_labels of
  // the network) and the camera sampling period (0 = 64 ms).
  std::string channel_labels;
  int camera_interval_ms = 0;
  // DrosophilaMelanogaster bodies: false keeps the eye cameras off for this robot
  // (as NM_FLY_EYES=0 does for every fly of the world); reversible per slot.
  bool fly_eyes = true;
};

struct Frame {
  std::uint64_t step = 0;
  double time_ms = 0.0;
  double dt_ms = 0.0;
  std::vector<float> values;
};

struct HttpResult {
  CURLcode code = CURLE_OK;
  long status = 0;
  double total_time_seconds = 0.0;
  long new_connections = 0;
  std::string body;
};

std::string read_file(const std::string &path) {
  if (path.empty())
    return {};
  std::ifstream file(path);
  if (!file)
    return {};
  return std::string(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
}

std::string read_token(const std::string &path) {
  std::string token = read_file(path);
  token.erase(std::remove_if(token.begin(), token.end(), [](unsigned char ch) {
                return std::isspace(ch);
              }),
              token.end());
  return token;
}

double load_world_elapsed_seconds(const std::string &world_path) {
  if (world_path.empty())
    return 0.0;
  std::ifstream input(world_path + ".clock");
  double elapsed = 0.0;
  if (input >> elapsed && std::isfinite(elapsed) && elapsed > 0.0)
    return elapsed;
  return 0.0;
}

std::string env_or(const char *key, const char *fallback) {
  const char *value = std::getenv(key);
  return value && *value ? value : fallback;
}

// Distributed physics: before a robot changes physics worker, the worker
// agent asks its controller to exit, so Webots never has to stop a running
// controller (that hung R2025a workers in trials). The request is a file
// NM_DPHYS_CTL_DIR/<robot name>.exit holding a token; the controller writes
// the token to <robot name>.exit_ack and exits.
bool dphys_exit_requested(const std::string &request_path) {
  if (request_path.empty())
    return false;
  std::ifstream request(request_path);
  if (!request)
    return false;
  std::string token;
  std::getline(request, token);
  const std::string ack = request_path + "_ack";
  {
    std::ofstream out(ack + ".tmp");
    out << token << "\n";
  }
  std::rename((ack + ".tmp").c_str(), ack.c_str());
  std::cout << "[nm_api_robot] exit requested by the physics worker: " << request_path
            << std::endl;
  return true;
}

std::string make_session_id(const std::string &robot_name) {
  std::string safe_name;
  safe_name.reserve(std::min<std::size_t>(robot_name.size(), 48));
  for (const unsigned char ch : robot_name) {
    if (safe_name.size() == 48)
      break;
    safe_name.push_back(std::isalnum(ch) || ch == '-' || ch == '_' ? ch : '-');
  }
  if (safe_name.empty())
    safe_name = "robot";
  const auto epoch = std::chrono::steady_clock::now().time_since_epoch().count();
  return "webots-" + safe_name + "-" + std::to_string(epoch);
}

size_t append_response(char *data, size_t size, size_t count, void *opaque) {
  const auto bytes = size * count;
  static_cast<std::string *>(opaque)->append(data, bytes);
  return bytes;
}

HttpResult perform_http(CURL *curl, const std::string &url,
                        const std::string &token,
                        const std::string *post_body = nullptr,
                        long timeout_ms = 25000L) {
  curl_easy_reset(curl);
  HttpResult result;
  struct curl_slist *headers = nullptr;
  headers = curl_slist_append(headers, "Accept: application/json");
  if (post_body)
    headers = curl_slist_append(headers, "Content-Type: application/json");
  const std::string authorization = "Authorization: Bearer " + token;
  headers = curl_slist_append(headers, authorization.c_str());

  curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
  curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
  curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, append_response);
  curl_easy_setopt(curl, CURLOPT_WRITEDATA, &result.body);
  curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT_MS, 3000L);
  // Bound each request by the remaining same-frame retry budget. Simulation
  // stepping continues on its independent controller thread.
  curl_easy_setopt(curl, CURLOPT_TIMEOUT_MS, std::max(1L, timeout_ms));
  curl_easy_setopt(curl, CURLOPT_NOSIGNAL, 1L);
  if (post_body) {
    curl_easy_setopt(curl, CURLOPT_POST, 1L);
    curl_easy_setopt(curl, CURLOPT_POSTFIELDS, post_body->c_str());
    curl_easy_setopt(curl, CURLOPT_POSTFIELDSIZE, static_cast<long>(post_body->size()));
  } else {
    curl_easy_setopt(curl, CURLOPT_HTTPGET, 1L);
  }

  result.code = curl_easy_perform(curl);
  curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &result.status);
  curl_easy_getinfo(curl, CURLINFO_TOTAL_TIME, &result.total_time_seconds);
  curl_easy_getinfo(curl, CURLINFO_NUM_CONNECTS, &result.new_connections);
  // Reset borrowed request pointers but preserve libcurl's live connection cache.
  curl_easy_reset(curl);
  curl_slist_free_all(headers);
  return result;
}

class InferenceWorker {
 public:
  InferenceWorker(std::string api_base, std::string activity_addr,
                  std::string token_file, std::string token,
                  std::string network_id, std::string robot_name,
                  std::size_t actuator_count, float input_spike_threshold)
      : api_base_(std::move(api_base)),
        activity_addr_(std::move(activity_addr)),
        token_file_(std::move(token_file)),
        token_(std::move(token)),
        network_id_(std::move(network_id)),
        robot_name_(std::move(robot_name)),
        session_id_(make_session_id(robot_name_)),
        actuator_count_(actuator_count),
        input_spike_threshold_(std::isfinite(input_spike_threshold)
                                   ? std::clamp(input_spike_threshold, 0.0f, 1.0f)
                                   : 0.5f),
        thread_([this] { run(); }) {}

  ~InferenceWorker() { stop(); }

  void submit(Frame frame) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stopping_ || session_stopped_)
        return;
      if (has_pending_)
        coalesced_frames_.record_replacement(pending_.step);
      pending_ = std::move(frame);  // Keep only the latest unadmitted sample.
      has_pending_ = true;
    }
    condition_.notify_one();
  }

  // True while AARNN defers frames because it is answering a Gail-mirrored
  // stimulus. The body then stops starting new exploratory actions.
  bool exploration_paused() const { return exploration_paused_.load(); }

  bool take_outputs(std::vector<std::uint32_t> &outputs) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!outputs_pending_)
      return false;
    outputs = std::move(outputs_);
    outputs_pending_ = false;
    return true;
  }

  void stop() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    condition_.notify_one();
    if (thread_.joinable())
      thread_.join();
  }

 private:
  std::string api_base_;
  std::string activity_addr_;
  std::string token_file_;
  std::string token_;
  std::string network_id_;
  std::string robot_name_;
  std::string session_id_;
  std::size_t actuator_count_;
  float input_spike_threshold_;
  std::uint64_t last_activity_step_ = 0;
  bool has_last_activity_step_ = false;
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  Frame pending_;
  bool has_pending_ = false;
  bool stopping_ = false;
  bool session_stopped_ = false;
  std::vector<std::uint32_t> outputs_;
  bool outputs_pending_ = false;
  nm_webots::CoalescedFrameMetrics coalesced_frames_;
  std::chrono::steady_clock::time_point next_activity_warning_ =
      std::chrono::steady_clock::time_point::min();
  // Deferral state is owned by the worker thread; only the flag is shared.
  std::atomic<bool> exploration_paused_{false};
  nm_webots::ExplorationGate exploration_gate_;
  const std::chrono::steady_clock::time_point started_ = std::chrono::steady_clock::now();
  std::chrono::steady_clock::time_point not_before_ = std::chrono::steady_clock::time_point::min();
  std::chrono::steady_clock::time_point next_deferral_log_ =
      std::chrono::steady_clock::time_point::min();
  bool llm_mirror_seen_ = false;
  bool llm_mirror_active_ = false;
  // Worker-thread state: rejections since the last admitted frame.
  std::uint32_t consecutive_rejections_ = 0;
  std::thread thread_;

  bool reload_rotated_token() {
    const std::string current = read_token(token_file_);
    if (current.empty() || current == token_)
      return false;
    token_ = current;
    std::cout << "[nm_api_robot] reloaded rotated service credential robot="
              << robot_name_ << " network=" << network_id_ << std::endl;
    return true;
  }

  HttpResult perform_authenticated_http(CURL *curl, const std::string &url,
                                        const std::string *post_body = nullptr,
                                        long timeout_ms = 25000L) {
    const auto started = std::chrono::steady_clock::now();
    HttpResult response = perform_http(curl, url, token_, post_body, timeout_ms);
    if (response.code != CURLE_OK || response.status != 401 || !reload_rotated_token())
      return response;

    const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - started)
                                .count();
    const long remaining_timeout_ms =
        std::max(1L, timeout_ms - static_cast<long>(elapsed_ms));
    HttpResult retry = perform_http(curl, url, token_, post_body, remaining_timeout_ms);
    retry.total_time_seconds += response.total_time_seconds;
    retry.new_connections += response.new_connections;
    return retry;
  }

  double elapsed_ms(std::chrono::steady_clock::time_point at) const {
    return std::chrono::duration<double, std::milli>(at - started_).count();
  }

  void note_llm_mirror(const nm_webots::LlmMirrorState &mirror, const char *source) {
    if (!mirror.present || (llm_mirror_seen_ && mirror.active == llm_mirror_active_))
      return;
    llm_mirror_seen_ = true;
    llm_mirror_active_ = mirror.active;
    std::cout << "[nm_api_robot] llm mirror state robot=" << robot_name_
              << " network=" << network_id_ << " active=" << (mirror.active ? "true" : "false")
              << " idle_ms=" << (mirror.idle_known ? std::to_string(mirror.idle_ms) : "null")
              << " hold_ms=" << mirror.hold_ms << " source=" << source << std::endl;
  }

  nm_webots::InjectionResult infer(
      CURL *curl, const Frame &frame, std::vector<std::uint32_t> &result,
      bool &activity_available, double &request_ms, long &new_connections,
      long injection_timeout_ms, nm_webots::InjectReply &inject_reply) {
    // Leave the injection address unset so the orchestrator can choose the
    // current sensory bridge and preserve cluster fan-out. A configured worker
    // address may be a backup or become stale after a placement change.
    std::vector<std::uint32_t> input_spike_indices;
    input_spike_indices.reserve(frame.values.size());
    for (std::size_t i = 0; i < frame.values.size(); ++i) {
      const float value = frame.values[i];
      if (std::isfinite(value) && value >= input_spike_threshold_)
        input_spike_indices.push_back(static_cast<std::uint32_t>(i));
    }

    json request = {{"network_id", network_id_},
                    {"session_id", session_id_},
                    {"step_index", frame.step},
                    {"time_ms", frame.time_ms},
                    {"dt_ms", frame.dt_ms},
                    {"aer_base", 0},
                    {"spike_indices", input_spike_indices}};
    const std::string body = request.dump();
    request_ms = 0.0;
    new_connections = 0;
    activity_available = false;
    auto account_request = [&](const HttpResult &http) {
      request_ms += http.total_time_seconds * 1000.0;
      new_connections += http.new_connections;
    };
    auto log_http_failure = [&](const char *stage, const HttpResult &http) {
      constexpr std::size_t max_error_body = 512;
      std::string response = http.body;
      const bool body_truncated = response.size() > max_error_body;
      if (body_truncated)
        response.resize(max_error_body);
      std::cerr << "[nm_api_robot] " << stage << " request failed robot=" << robot_name_
                << " network=" << network_id_ << " step=" << frame.step << " reason="
                << (http.code == CURLE_OK ? "HTTP " + std::to_string(http.status)
                                          : curl_easy_strerror(http.code))
                << " request_ms=" << static_cast<long>(request_ms)
                << " new_connections=" << new_connections;
      if (!response.empty())
        std::cerr << " response=" << response << (body_truncated ? "...[truncated]" : "");
      std::cerr << std::endl;
    };

    const HttpResult injection = perform_authenticated_http(
        curl, api_base_ + "/simulation/aer/inject", &body, injection_timeout_ms);
    account_request(injection);
    if (injection.code != CURLE_OK || injection.status < 200 || injection.status >= 300) {
      log_http_failure("inject", injection);
      return nm_webots::classify_injection_failure(injection.code != CURLE_OK,
                                                   injection.status);
    }
    inject_reply = nm_webots::classify_inject_reply(injection.status, injection.body);
    note_llm_mirror(inject_reply.llm_mirror, "inject");
    if (inject_reply.deferred) {
      // The frame was not injected; activity would only describe the brain's
      // work on the mirrored stimulus, so do not read or act on it.
      return nm_webots::InjectionResult::deferred;
    }

    char *escaped_network = curl_easy_escape(
        curl, network_id_.c_str(), static_cast<int>(network_id_.size()));
    if (!escaped_network) {
      std::cerr << "[nm_api_robot] cannot encode activity query robot=" << robot_name_
                << " network=" << network_id_ << std::endl;
      return nm_webots::InjectionResult::admitted;
    }
    const std::string network_query = escaped_network;
    curl_free(escaped_network);
    std::string activity_url = api_base_ + "/activity?network_id=" + network_query;
    if (!activity_addr_.empty()) {
      char *escaped_addr = curl_easy_escape(
          curl, activity_addr_.c_str(), static_cast<int>(activity_addr_.size()));
      if (!escaped_addr) {
        std::cerr << "[nm_api_robot] cannot encode activity address robot=" << robot_name_
                  << " network=" << network_id_ << std::endl;
        return nm_webots::InjectionResult::admitted;
      }
      activity_url += "&addr=";
      activity_url += escaped_addr;
      curl_free(escaped_addr);
    }

    HttpResult activity = perform_authenticated_http(curl, activity_url);
    account_request(activity);
    if ((activity.code != CURLE_OK || activity.status >= 500) && !activity_addr_.empty()) {
      // The cached direct node may be offline. Let the API's normal cluster
      // discovery select a replacement, then follow its returned source.
      const std::string fallback_url = api_base_ + "/activity?network_id=" + network_query;
      activity = perform_authenticated_http(curl, fallback_url);
      account_request(activity);
    }
    if (activity.code != CURLE_OK || activity.status < 200 || activity.status >= 300) {
      // Sensory admission already succeeded. The AARNN activity endpoint is
      // a best-effort projection and may return 503 while the network is
      // traversing; do not treat that as a rejected frame or back off input.
      const auto now = std::chrono::steady_clock::now();
      if (now >= next_activity_warning_) {
        log_http_failure("activity projection", activity);
        next_activity_warning_ = now + std::chrono::seconds(30);
      }
      return nm_webots::InjectionResult::admitted;
    }

    try {
      const auto parsed = json::parse(activity.body);
      note_llm_mirror(nm_webots::parse_llm_mirror(parsed), "activity");
      const std::uint64_t sim_step = parsed.value("sim_step", std::uint64_t{0});
      const bool step_reset = has_last_activity_step_ && sim_step < last_activity_step_;
      const std::uint64_t previous_step = step_reset ? 0 : last_activity_step_;
      if (!has_last_activity_step_ || step_reset || sim_step > previous_step) {
        const auto output = parsed.value("output", json::object());
        if (output.is_object())
          result = output.value("indices", std::vector<std::uint32_t>{});
        if (result.empty()) {
          const auto history = parsed.value("output_history", json::array());
          if (history.is_array()) {
            for (const auto &entry : history) {
              if (!entry.is_object() || entry.value("step", std::uint64_t{0}) <= previous_step)
                continue;
              const auto indices = entry.value("indices", std::vector<std::uint32_t>{});
              if (!indices.empty()) {
                result = indices;
                break;
              }
            }
          }
        }
      }
      last_activity_step_ = sim_step;
      has_last_activity_step_ = true;
      activity_available = true;
      return nm_webots::InjectionResult::admitted;
    } catch (const std::exception &error) {
      std::cerr << "[nm_api_robot] invalid activity response robot=" << robot_name_
                << " network=" << network_id_ << " step=" << frame.step
                << " reason=" << error.what() << "\n";
      // The sensory frame was admitted; a malformed optional projection must
      // not trigger exponential backoff for later controller frames.
      return nm_webots::InjectionResult::admitted;
    }
  }

  void park_input_session(const Frame &frame) {
    // The network is ungranted or refuses this frame (HTTP 4xx). Sleep this
    // worker thread only (the world and the body keep stepping) and retry
    // with the newest frame later, so a network registered or granted after
    // the world started is picked up without a restart.
    ++consecutive_rejections_;
    const auto delay = nm_webots::parked_session_delay(consecutive_rejections_);
    not_before_ = std::chrono::steady_clock::now() + delay;
    std::cerr << "[nm_api_robot] input session parked robot=" << robot_name_
              << " network=" << network_id_ << " session=" << session_id_
              << " step=" << frame.step << " reason=permanent injection error"
              << " rejections=" << consecutive_rejections_
              << " retry_in_s=" << delay.count() << std::endl;
  }

  void expire_input_frame(const Frame &frame,
                          std::chrono::steady_clock::duration elapsed) const {
    // The old frame cannot be safely retried forever, but a transient
    // orchestrator/bridge outage must not permanently disable this robot.
    // submit() keeps only the newest world frame, so the worker can resume
    // from the shared world clock as soon as the route becomes available.
    std::cerr << "[nm_api_robot] sensory frame expired robot=" << robot_name_
              << " network=" << network_id_ << " session=" << session_id_
              << " step=" << frame.step << " reason=same-frame retry window expired"
              << " elapsed_ms="
              << std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count()
              << " action=resume with latest world frame" << std::endl;
  }

  void log_coalesced_frames(const nm_webots::CoalescedFrameSnapshot &snapshot) const {
    if (snapshot.count == 0)
      return;
    std::clog << "[nm_api_robot] unadmitted frames coalesced robot=" << robot_name_
              << " network=" << network_id_
              << " count_since_report=" << snapshot.count
              << " first_skipped_world_step=" << snapshot.first_step
              << " last_skipped_world_step=" << snapshot.last_step
              << " total_coalesced=" << snapshot.total << std::endl;
  }

  void run() {
    CURL *curl = curl_easy_init();
    if (!curl) {
      std::cerr << "[nm_api_robot] cannot create HTTP client robot=" << robot_name_
                << " network=" << network_id_ << std::endl;
      std::lock_guard<std::mutex> lock(mutex_);
      session_stopped_ = true;
      return;
    }

    std::uint64_t successful_frames = 0;
    auto next_status_log = std::chrono::steady_clock::now();
    while (true) {
      Frame frame;
      nm_webots::CoalescedFrameSnapshot coalesced_snapshot;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        condition_.wait(lock, [this] {
          return stopping_ || session_stopped_ || has_pending_;
        });
        if (stopping_ || session_stopped_)
          break;
        if (std::chrono::steady_clock::now() < not_before_) {
          // Honour the orchestrator's retry_after_ms after a deferral. The
          // controller keeps replacing pending_, so the newest frame is sent.
          condition_.wait_until(lock, not_before_, [this] { return stopping_; });
          if (stopping_)
            break;
        }
        frame = std::move(pending_);
        has_pending_ = false;
        coalesced_snapshot = coalesced_frames_.take_snapshot();
      }
      log_coalesced_frames(coalesced_snapshot);

      std::vector<std::uint32_t> next_outputs;
      bool activity_available = false;
      double total_request_ms = 0.0;
      long total_new_connections = 0;
      const auto retry_started = std::chrono::steady_clock::now();
      std::uint32_t retry_index = 0;
      bool frame_finished = false;
      while (!frame_finished) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (stopping_) {
            frame_finished = true;
            break;
          }
        }

        const auto before_request = std::chrono::steady_clock::now();
        const auto elapsed = before_request - retry_started;
        const auto remaining = nm_webots::kSameFrameRetryWindow - elapsed;
        if (remaining <= std::chrono::steady_clock::duration::zero()) {
          expire_input_frame(frame, elapsed);
          frame_finished = true;
          break;
        }
        const long timeout_ms = std::max(
            1L, static_cast<long>(
                    std::chrono::duration_cast<std::chrono::milliseconds>(remaining)
                        .count()));

        double attempt_request_ms = 0.0;
        long attempt_new_connections = 0;
        nm_webots::InjectReply inject_reply;
        const auto injection_result = infer(
            curl, frame, next_outputs, activity_available, attempt_request_ms,
            attempt_new_connections, timeout_ms, inject_reply);
        total_request_ms += attempt_request_ms;
        total_new_connections += attempt_new_connections;

        if (injection_result == nm_webots::InjectionResult::deferred) {
          const auto now = std::chrono::steady_clock::now();
          not_before_ = now + std::chrono::milliseconds(inject_reply.retry_after_ms);
          exploration_paused_.store(true);
          const auto transition = exploration_gate_.on_deferred(elapsed_ms(now));
          if (transition.changed || now >= next_deferral_log_) {
            std::cout << "[nm_api_robot] exploration "
                      << (transition.changed ? "paused" : "still paused")
                      << " robot=" << robot_name_ << " network=" << network_id_
                      << " reason=" << inject_reply.reason
                      << " retry_after_ms=" << inject_reply.retry_after_ms
                      << " deferred_frames=" << transition.deferred_frames
                      << " step=" << frame.step;
            if (inject_reply.llm_mirror.present)
              std::cout << " llm_mirror_active="
                        << (inject_reply.llm_mirror.active ? "true" : "false")
                        << " llm_mirror_idle_ms="
                        << (inject_reply.llm_mirror.idle_known
                                ? std::to_string(inject_reply.llm_mirror.idle_ms)
                                : std::string("null"))
                        << " llm_mirror_hold_ms=" << inject_reply.llm_mirror.hold_ms;
            std::cout << std::endl;
            next_deferral_log_ = now + std::chrono::seconds(30);
          }
          frame_finished = true;
        } else if (injection_result == nm_webots::InjectionResult::admitted) {
          if (consecutive_rejections_ > 0) {
            std::cout << "[nm_api_robot] input session resumed robot=" << robot_name_
                      << " network=" << network_id_ << " after_rejections="
                      << consecutive_rejections_ << " step=" << frame.step << std::endl;
            consecutive_rejections_ = 0;
          }
          const auto resumed = exploration_gate_.on_admitted(
              elapsed_ms(std::chrono::steady_clock::now()));
          if (resumed.changed) {
            exploration_paused_.store(false);
            std::cout << "[nm_api_robot] exploration resumed robot=" << robot_name_
                      << " network=" << network_id_
                      << " paused_ms=" << static_cast<long>(resumed.paused_ms)
                      << " deferred_frames=" << resumed.deferred_frames
                      << " step=" << frame.step << std::endl;
          }
          const auto mapped_outputs = static_cast<std::size_t>(std::count_if(
              next_outputs.begin(), next_outputs.end(),
              [this](std::uint32_t index) { return index < actuator_count_; }));
          if (activity_available) {
            std::lock_guard<std::mutex> lock(mutex_);
            outputs_ = next_outputs;
            outputs_pending_ = true;
          }
          ++successful_frames;
          const auto now = std::chrono::steady_clock::now();
          if (successful_frames == 1 || now >= next_status_log) {
            std::cout << "[nm_api_robot] sensory frame admitted robot="
                      << robot_name_ << " network=" << network_id_
                      << " admitted_frames=" << successful_frames
                      << " step=" << frame.step << " input_spikes="
                      << std::count_if(frame.values.begin(), frame.values.end(),
                                       [this](float value) {
                                         return std::isfinite(value) &&
                                                value >= input_spike_threshold_;
                                       })
                      << " activity_snapshot="
                      << (activity_available ? "available" : "pending");
            if (activity_available)
              std::cout << " output_spikes=" << next_outputs.size()
                        << " mapped_actuators=" << mapped_outputs;
            std::cout << " request_ms=" << static_cast<long>(total_request_ms)
                      << " new_connections=" << total_new_connections << std::endl;
            next_status_log = now + std::chrono::seconds(30);
          }
          frame_finished = true;
        } else if (injection_result == nm_webots::InjectionResult::permanent_failure) {
          park_input_session(frame);
          frame_finished = true;
        } else {
          const auto retry_now = std::chrono::steady_clock::now();
          const auto retry_elapsed = retry_now - retry_started;
          const auto retry_remaining = nm_webots::kSameFrameRetryWindow - retry_elapsed;
          if (retry_remaining <= std::chrono::steady_clock::duration::zero()) {
            expire_input_frame(frame, retry_elapsed);
            frame_finished = true;
            break;
          }
          const auto policy_delay = nm_webots::same_frame_retry_delay(retry_index++);
          const auto delay = std::min(
              policy_delay,
              std::chrono::duration_cast<std::chrono::milliseconds>(retry_remaining));
          std::cerr << "[nm_api_robot] retrying same sensory frame robot="
                    << robot_name_ << " network=" << network_id_
                    << " session=" << session_id_ << " step=" << frame.step
                    << " delay_ms=" << delay.count()
                    << " elapsed_ms="
                    << std::chrono::duration_cast<std::chrono::milliseconds>(retry_elapsed).count()
                    << " retry_index=" << retry_index << std::endl;
          std::unique_lock<std::mutex> lock(mutex_);
          condition_.wait_for(lock, delay, [this] { return stopping_; });
          if (stopping_) {
            frame_finished = true;
            break;
          }
        }
      }
    }

    nm_webots::CoalescedFrameSnapshot final_coalesced_snapshot;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      final_coalesced_snapshot = coalesced_frames_.take_snapshot();
    }
    log_coalesced_frames(final_coalesced_snapshot);
    curl_easy_cleanup(curl);
  }
};

Binding load_binding(const json &config, const std::string &robot_name) {
  const auto robots = config.value("robots", json::object());
  const auto found = robots.find(robot_name);
  if (found == robots.end())
    throw std::runtime_error("no fleet binding for robot " + robot_name);
  const auto &entry = *found;
  const std::string sensor_regex = entry.value("sensor_regex", "^celegans_s_.*$");
  const std::string actuator_regex = entry.value("actuator_regex", "^celegans_o_.*$");
  return {entry.value("network_id", ""),
          std::regex(sensor_regex),
          std::regex(actuator_regex),
          entry.value("expected_sensory", std::size_t{0}),
          entry.value("expected_outputs", std::size_t{0}),
          entry.value("sensory_encoder", std::string(kAutoContract)),
          entry.value("motor_decoder", std::string(kAutoContract)),
          entry.value("inference_interval_ms", 0),
          entry.value("channel_labels", std::string{}),
          entry.value("camera_interval_ms", 0),
          entry.value("fly_eyes", true)};
}

bool label_contract(const Binding &binding) {
  return binding.sensory_encoder == nm_webots::kNaoLabelSensoryContract;
}

// A relative channel label path is resolved against webots_world/configs,
// which Webots places two levels above this controller's working directory.
std::string resolve_channel_labels_path(const std::string &path) {
  if (path.empty() || path.front() == '/')
    return path;
  const std::string configs_dir = env_or("NM_WEBOTS_CONFIGS_DIR", "../../configs");
  return configs_dir + "/" + path;
}

nm_webots::NaoLabelSet load_channel_labels(const Binding &binding) {
  const std::string path = resolve_channel_labels_path(binding.channel_labels);
  if (path.empty())
    throw std::runtime_error(std::string(nm_webots::kNaoLabelSensoryContract) +
                             " needs channel_labels in the fleet binding");
  const std::string contents = read_file(path);
  if (contents.empty())
    throw std::runtime_error("channel label file is unavailable: " + path);
  return nm_webots::parse_nao_label_set(json::parse(contents));
}

// Resolve "auto" against the body and refuse contracts the body cannot honour.
// Raw per-joint mapping on a NAO would drive every joint to mid-range when the
// network is silent, which folds the biped, so it is rejected outright. The
// DrosophilaMelanogaster body takes its outputs only as identified motor neurons
// (drosophila_mn_muscles_v1, fly_body.hpp). Its senses are its sense organs, one
// labelled afferent class per channel (drosophila_senses_v1, fly_senses.hpp, M3; the
// default since M7), or, when a binding names "devices", the legacy device channels.
void resolve_contracts(Binding &binding, bool nao_body, bool fly_bio = false) {
  if (fly_bio) {
    if (binding.sensory_encoder.empty() || binding.sensory_encoder == kAutoContract)
      binding.sensory_encoder = nm_webots::fly::kFlySenseContract;
    if (binding.motor_decoder.empty() || binding.motor_decoder == kAutoContract)
      binding.motor_decoder = nm_webots::fly::kFlyBioMotorContract;
    if ((binding.sensory_encoder != kDeviceContract &&
         binding.sensory_encoder != nm_webots::fly::kFlySenseContract) ||
        binding.motor_decoder != nm_webots::fly::kFlyBioMotorContract)
      throw std::runtime_error(std::string("a DrosophilaMelanogaster body requires ") +
                               "sensory_encoder " + kDeviceContract + " or " +
                               nm_webots::fly::kFlySenseContract + " and motor_decoder " +
                               nm_webots::fly::kFlyBioMotorContract + "; got " +
                               binding.sensory_encoder + "/" + binding.motor_decoder);
    return;
  }
  if (binding.sensory_encoder.empty() || binding.sensory_encoder == kAutoContract)
    binding.sensory_encoder = nao_body ? kNaoSensoryContract : kDeviceContract;
  if (binding.motor_decoder.empty() || binding.motor_decoder == kAutoContract)
    binding.motor_decoder = nao_body ? kNaoMotorContract : kDeviceContract;
  const bool nao_v1 = binding.sensory_encoder == kNaoSensoryContract &&
                      binding.motor_decoder == kNaoMotorContract;
  const bool nao_labels = binding.sensory_encoder == nm_webots::kNaoLabelSensoryContract &&
                          binding.motor_decoder == nm_webots::kNaoLabelMotorContract;
  if (nao_body && !nao_v1 && !nao_labels)
    throw std::runtime_error(std::string("a NAO body requires sensory_encoder/motor_decoder ") +
                             kNaoSensoryContract + "/" + kNaoMotorContract + " or " +
                             nm_webots::kNaoLabelSensoryContract + "/" +
                             nm_webots::kNaoLabelMotorContract + "; got " +
                             binding.sensory_encoder + "/" + binding.motor_decoder);
  if (!nao_body && (binding.sensory_encoder != kDeviceContract ||
                    binding.motor_decoder != kDeviceContract))
    throw std::runtime_error("sensory_encoder/motor_decoder " + binding.sensory_encoder + "/" +
                             binding.motor_decoder + " need a NAO body; this robot supports " +
                             kDeviceContract + " only");
}

std::string resolve_nao_motions_dir(const json &config) {
  const std::string from_env = env_or("NM_NAO_MOTIONS_DIR", "");
  if (!from_env.empty())
    return from_env;
  const std::string from_config = config.value("nao_motions_dir", std::string{});
  if (!from_config.empty())
    return from_config;
  // Webots exports WEBOTS_HOME to controllers; the motions ship with Webots.
  return env_or("WEBOTS_HOME", "/usr/local/webots") + "/projects/robots/softbank/nao/motions";
}
}  // namespace

int main() {
  Supervisor robot;
  const int timestep = static_cast<int>(robot.getBasicTimeStep());
  const double world_elapsed_before_start = load_world_elapsed_seconds(
      env_or("NM_WEBOTS_RUNTIME_WORLD_FILE", ""));

  const std::string robot_name = robot.getName();
  const std::string config_path = env_or("NM_WEBOTS_FLEET_CONFIG", "/etc/neuralmimicry/webots/fleet.json");
  json config = json::object();
  const std::string config_contents = read_file(config_path);
  try {
    if (!config_contents.empty()) {
      config = json::parse(config_contents);
      if (!config.is_object())
        throw std::runtime_error("fleet config root must be a JSON object");
    } else {
      std::cerr << "[nm_api_robot] fleet config is unavailable at " << config_path
                << "; robot will remain safely unbound\n";
    }
  } catch (const std::exception &error) {
    std::cerr << "[nm_api_robot] cannot load fleet config " << config_path << ": " << error.what() << "\n";
    config = json::object();
  }

  // A NAO gets its own body model: encoded senses and descending commands.
  // Skipping DeviceMapper for it also avoids enabling both 160x120 cameras at
  // the physics rate and building tens of thousands of unused retina channels.
  DeviceMapper mapper;
  std::unique_ptr<nm_webots::NaoBody> nao;
  // The DrosophilaMelanogaster body: identified MNs drive Hill-type muscles in torque
  // mode and the wing envelope (fly_body_io.hpp). The legacy fly PROTOs never take
  // this path; they keep FlyEffectors below until the fleet switch (M7).
  std::unique_ptr<nm_webots::fly::FlyBioBody> fly_bio;
  nm_webots::fly::FlySpikeDrive fly_spikes;
  std::vector<double> fly_excitation;
  // Its sense organs (drosophila_senses_v1): created once a binding names the contract.
  std::unique_ptr<nm_webots::fly::FlySensesIo> fly_senses_io;
  nm_webots::fly::FlySenses fly_senses;
  std::vector<float> fly_sense_frame;
  std::vector<std::string> sensor_names;
  std::vector<std::string> actuator_names;
  // Device-channel cameras sample at NM_WEBOTS_CAMERA_PERIOD_MS instead of every step.
  auto sample_cameras = [&] {
    const int camera_period = nm_webots::camera_sample_period_ms(
        timestep, nm_webots::parse_camera_period_ms(std::getenv("NM_WEBOTS_CAMERA_PERIOD_MS")));
    if (camera_period > timestep) {
      int cameras = 0;
      for (int i = 0; i < robot.getNumberOfDevices(); ++i) {
        webots::Device *device = robot.getDeviceByIndex(i);
        if (device && device->getNodeType() == webots::Node::CAMERA) {
          static_cast<webots::Camera *>(device)->enable(camera_period);
          ++cameras;
        }
      }
      if (cameras > 0)
        std::cout << "[nm_api_robot] camera sampling robot=" << robot_name
                  << " cameras=" << cameras << " period_ms=" << camera_period << std::endl;
    }
  };
  if (nm_webots::NaoBody::detect(robot)) {
    nao = std::make_unique<nm_webots::NaoBody>(robot, timestep, robot_name,
                                                resolve_nao_motions_dir(config));
    if (!nao->ready())
      std::cerr << "[nm_api_robot] NAO body is missing joints or its accelerometer robot="
                << robot_name << "; it will not be driven\n";
    const auto &senses = nm_webots::nao_sense_channel_names();
    const auto &commands = nm_webots::nao_command_channel_names();
    sensor_names.assign(senses.begin(), senses.end());
    actuator_names.assign(commands.begin(), commands.end());
  } else if (nm_webots::fly::detect_bio_body(robot)) {
    // The DeviceMapper is set up only if the binding keeps the legacy device channels
    // (below): it would otherwise enable the eye cameras at the physics rate.
    fly_bio = std::make_unique<nm_webots::fly::FlyBioBody>(robot, timestep);
    if (!fly_bio->ready())
      std::cerr << "[nm_api_robot] DrosophilaMelanogaster body is missing devices robot="
                << robot_name << " missing=" << nm_webots::NaoLabelIo::join(fly_bio->missing())
                << "\n";
    // Until a network is bound every muscle is silent (no controller tone, D15).
    fly_bio->configure(nm_webots::fly::FlyMotorMap{});
    std::cout << "[nm_api_robot] DrosophilaMelanogaster body robot=" << robot_name
              << " muscles=torque_mode aero=" << (fly_bio->aero() ? "on" : "off") << std::endl;
  } else {
    mapper.discover(robot, timestep);
    sensor_names = mapper.get_sensor_names();
    actuator_names = mapper.get_actuator_names();
    sample_cameras();
  }

  std::unique_ptr<InferenceWorker> worker;
  std::unique_ptr<nm_webots::NaoLabelIo> label_io;
  nm_webots::NaoLabelSet channel_labels;
  bool nao_voice = false;
  Binding binding;
  std::vector<int> sensor_indices;
  std::vector<int> actuator_indices;
  nm_webots::CelegansSpineEffectors celegans_effectors(static_cast<float>(timestep));
  nm_webots::FlyEffectors fly_effectors;
  celegans_effectors.discover(actuator_names);
  fly_effectors.discover(actuator_names);
  try {
    binding = load_binding(config, robot_name);
    resolve_contracts(binding, nao != nullptr, fly_bio != nullptr);
    if (fly_bio) {
      // Outputs are the network's own labelled channels, resolved by connectome id.
      const std::string path = resolve_channel_labels_path(binding.channel_labels);
      const std::string contents = read_file(path);
      if (path.empty() || contents.empty())
        throw std::runtime_error(std::string(nm_webots::fly::kFlyBioMotorContract) +
                                 " needs channel_labels (the network's output labels): " + path);
      const json labels_doc = json::parse(contents);
      // a label file that names its motor contract must name this binding's
      const json &meta = labels_doc.contains("connectome_labels")
                             ? labels_doc["connectome_labels"] : labels_doc;
      if (meta.is_object() && meta.contains("motor_contract") &&
          meta["motor_contract"] != binding.motor_decoder)
        throw std::runtime_error("channel labels " + path + " are for motor contract " +
                                 meta["motor_contract"].dump() + ", the binding names " +
                                 binding.motor_decoder);
      actuator_names = nm_webots::fly::parse_fly_output_labels(labels_doc);
      for (std::size_t i = 0; i < actuator_names.size(); ++i)
        actuator_indices.push_back(static_cast<int>(i));
      if (binding.sensory_encoder == nm_webots::fly::kFlySenseContract) {
        // The network's sensory labels, every one in label order (fly_senses.hpp).
        sensor_names = nm_webots::fly::parse_fly_sensory_labels(labels_doc);
        if (sensor_names.empty())
          throw std::runtime_error(std::string(nm_webots::fly::kFlySenseContract) +
                                   " needs the network's sensory labels in " + path);
        const webots::Node *self = robot.getSelf();
        const std::string type = self ? self->getTypeName() : "";
        const bool male = nm_webots::fly::fly_body_is_male(type);
        fly_senses.configure(sensor_names, male);
        for (std::size_t i = 0; i < sensor_names.size(); ++i)
          sensor_indices.push_back(static_cast<int>(i));
        // Every label is fed in label order, so the binding's patterns select nothing here:
        // they check that the label file is the network the slot names (a label outside
        // them means a different network or contract).
        const auto outside = [](const std::vector<std::string> &labels, const std::regex &re) {
          std::size_t n = 0;
          std::string first;
          for (const auto &label : labels)
            if (!std::regex_match(label, re) && n++ == 0)
              first = label;
          return std::make_pair(n, first);
        };
        const auto [bad_s, first_s] = outside(sensor_names, binding.sensor_pattern);
        const auto [bad_o, first_o] = outside(actuator_names, binding.actuator_pattern);
        if (bad_s || bad_o)
          throw std::runtime_error("channel labels " + path + " fall outside the binding's " +
                                   "sensor_regex/actuator_regex: " + std::to_string(bad_s) +
                                   " sensory (first " + first_s + "), " +
                                   std::to_string(bad_o) + " outputs (first " + first_o + ")");
        std::cout << "[nm_api_robot] fly sense organs robot=" << robot_name
                  << " contract=" << nm_webots::fly::kFlySenseContract
                  << " body=" << (male ? "male" : "female")
                  << " sensory=" << sensor_names.size() << " mapped=" << fly_senses.mapped()
                  << " absent_on_body=" << fly_senses.absent().size()
                  << " unknown=" << nm_webots::NaoLabelIo::join(fly_senses.unknown());
        for (const auto &[modality, n] : fly_senses.modality_counts())
          std::cout << " " << modality << "=" << n;
        std::cout << std::endl;
      } else {
        mapper.discover(robot, timestep);  // the eye cameras become device channels too
        sample_cameras();
        sensor_names = mapper.get_sensor_names();
        for (std::size_t i = 0; i < sensor_names.size(); ++i)
          if (std::regex_match(sensor_names[i], binding.sensor_pattern))
            sensor_indices.push_back(static_cast<int>(i));
      }
      const auto map = nm_webots::fly::FlyMotorMap::from_labels(actuator_names);
      fly_bio->configure(map);
      fly_spikes.resize(map.outputs.size());
      std::cout << "[nm_api_robot] fly motor map robot=" << robot_name
                << " contract=" << nm_webots::fly::kFlyBioMotorContract
                << " body=" << (fly_bio->male() ? "male" : "female")
                << " outputs=" << map.outputs.size() << " leg_mns=" << map.leg
                << " wing_mns=" << map.wing << " proboscis_mns=" << map.proboscis
                << " no_muscle=" << map.none << " leg_muscle_units=" << fly_bio->legs().units()
                << " tarsal_mns=" << fly_bio->legs().direct().size()
                << " wing_channels=" << fly_bio->wings().channels() << std::endl;
      // MNs that stay inert, once per reason (unresolved side, untabled direction, ...)
      for (const auto &[reason, outputs] : map.inert) {
        std::cout << "[nm_api_robot] fly inert MNs robot=" << robot_name << " reason=" << reason
                  << " count=" << outputs.size() << " labels=";
        for (std::size_t k = 0; k < outputs.size() && k < 6; ++k)
          std::cout << (k ? "," : "") << map.outputs[outputs[k]].label;
        std::cout << (outputs.size() > 6 ? ",..." : "") << std::endl;
      }
    } else if (nao && label_contract(binding)) {
      // The network's own labelled channels, every one in label order.
      channel_labels = load_channel_labels(binding);
      sensor_names = channel_labels.sensory;
      actuator_names = channel_labels.outputs;
      for (std::size_t i = 0; i < sensor_names.size(); ++i)
        sensor_indices.push_back(static_cast<int>(i));
      for (std::size_t i = 0; i < actuator_names.size(); ++i)
        actuator_indices.push_back(static_cast<int>(i));
    } else {
      for (std::size_t i = 0; i < sensor_names.size(); ++i)
        if (std::regex_match(sensor_names[i], binding.sensor_pattern))
          sensor_indices.push_back(static_cast<int>(i));
      for (std::size_t i = 0; i < actuator_names.size(); ++i)
        if (std::regex_match(actuator_names[i], binding.actuator_pattern))
          actuator_indices.push_back(static_cast<int>(i));
    }

    const std::string api_base = config.value("api_base", "https://aarnn.neuralmimicry.ai/api");
    const std::string activity_addr = config.value("activity_addr", "");
    const std::string token_file = config.value("access_token_file", "");
    std::string token = read_token(token_file);
    if (!binding.network_id.empty() && !token.empty()) {
      if ((binding.expected_sensory && sensor_indices.size() != binding.expected_sensory) ||
          (binding.expected_outputs && actuator_indices.size() != binding.expected_outputs)) {
        throw std::runtime_error("Webots device alignment differs from the configured AARNN profile");
      }
      if (nao && !nao->ready())
        throw std::runtime_error("NAO body is incomplete");
      curl_global_init(CURL_GLOBAL_DEFAULT);
      worker = std::make_unique<InferenceWorker>(api_base, activity_addr,
                                                 token_file, token,
                                                 binding.network_id, robot_name,
                                                 actuator_indices.size(),
                                                 config.value("input_spike_threshold", 0.5f));
      std::cout << "[nm_api_robot] connected robot=" << robot_name << " network=" << binding.network_id
                << " sensors=" << sensor_indices.size() << " actuators=" << actuator_indices.size()
                << " sensory_encoder=" << binding.sensory_encoder
                << " motor_decoder=" << binding.motor_decoder << " inference_interval_ms="
                << (binding.inference_interval_ms > 0 ? binding.inference_interval_ms
                                                      : config.value("inference_interval_ms", 1000))
                << "\n";
      if (fly_bio && binding.sensory_encoder == nm_webots::fly::kFlySenseContract) {
        auto sense_config = nm_webots::fly::senses_io_config_from_env();
        sense_config.eyes = sense_config.eyes && binding.fly_eyes;  // either switch turns off
        fly_senses_io = std::make_unique<nm_webots::fly::FlySensesIo>(robot, timestep,
                                                                      sense_config);
        std::cout << "[nm_api_robot] fly sense io robot=" << robot_name
                  << " surfaces=" << fly_senses_io->surfaces()
                  << " odour_sources=" << fly_senses_io->odour_sources()
                  << " eyes=" << (fly_senses_io->eyes_on() ? "on" : "off")
                  << (binding.fly_eyes ? "" : " (binding fly_eyes=false)")
                  << " missing=" << nm_webots::NaoLabelIo::join(fly_senses_io->missing())
                  << std::endl;
      }
      if (nao && label_contract(binding)) {
        label_io = std::make_unique<nm_webots::NaoLabelIo>(
            robot, timestep, channel_labels, binding.camera_interval_ms, robot_name);
        auto missing_outputs = nao->use_led_drive(channel_labels.outputs, channel_labels.led_drive);
        nao->use_voice_drive(channel_labels.outputs);
        nao_voice = channel_labels.voice.present;
        if (const auto *audio = label_io->audio()) {
          // Vocal muscles without a speaker to sound through stay silent.
          if (!audio->speaks())
            for (const auto &label : channel_labels.outputs)
              if (nm_webots::nao_label_is_voice(label))
                missing_outputs.push_back(label);
        }
        const auto missing_joints = nao->use_joint_drive(channel_labels.outputs);
        missing_outputs.insert(missing_outputs.end(), missing_joints.begin(), missing_joints.end());
        std::cout << "[nm_api_robot] nao label channels robot=" << robot_name
                  << " source=" << channel_labels.source
                  << " source_sha256=" << channel_labels.source_sha256
                  << " sensory=" << channel_labels.sensory.size()
                  << " sensory_mapped=" << (channel_labels.sensory.size() - label_io->plan().missing.size())
                  << " sensory_missing=" << nm_webots::NaoLabelIo::join(label_io->plan().missing)
                  << " outputs=" << channel_labels.outputs.size()
                  << " outputs_mapped=" << (channel_labels.outputs.size() - missing_outputs.size())
                  << " outputs_missing=" << nm_webots::NaoLabelIo::join(missing_outputs)
                  << " leds=" << nao->driven_leds()
                  << " cameras=";
        for (std::size_t i = 0; i < channel_labels.cameras.size(); ++i)
          std::cout << (i ? "," : "") << channel_labels.cameras[i].camera << ":"
                    << channel_labels.cameras[i].cols << "x" << channel_labels.cameras[i].rows;
        std::cout << " camera_period_ms=" << label_io->camera_period_ms();
        if (const auto *audio = label_io->audio())
          std::cout << " " << audio->describe()
                    << " microphones_missing=" << nm_webots::NaoLabelIo::join(audio->missing_microphones())
                    << " speakers_missing=" << nm_webots::NaoLabelIo::join(audio->missing_speakers());
        std::cout << " uncovered_devices=" << nm_webots::NaoLabelIo::join(label_io->uncovered())
                  << std::endl;
        if (!label_io->uncovered().empty())
          std::cerr << "[nm_api_robot] nao device channels without a neuron robot=" << robot_name
                    << " channels=" << nm_webots::NaoLabelIo::join(label_io->uncovered())
                    << " (every device channel needs one; regenerate the network for this body)\n";
      }
      if (nao && !label_contract(binding)) {
        // A NAO on the shared SNN's 32/16 contract: NAO+ devices it has no
        // channel for stay unconnected until the owner approves an
        // expanded contract.
        const auto plus = nm_webots::nao_plus_devices();
        if (plus.any())
          std::cout << "[nm_api_robot] nao+ devices unconnected robot=" << robot_name
                    << " contract=" << binding.sensory_encoder << "/" << binding.motor_decoder
                    << " touch=" << nm_webots::NaoLabelIo::join(plus.touch)
                    << " microphones=" << nm_webots::NaoLabelIo::join(plus.microphones)
                    << " speakers=" << nm_webots::NaoLabelIo::join(plus.speakers)
                    << " (not read or driven; pending owner approval of an expanded contract)"
                    << std::endl;
      }
      if (nao) {
        nao->set_network(binding.network_id);
        nao->set_bound(true);
      }
      if (nao && !label_io) {
        // Record the exact channel order the network receives, once per start.
        std::cout << "[nm_api_robot] nao channel map robot=" << robot_name << " sensors=";
        for (std::size_t i = 0; i < sensor_indices.size(); ++i)
          std::cout << (i ? "," : "") << sensor_names[static_cast<std::size_t>(sensor_indices[i])];
        std::cout << " actuators=";
        for (std::size_t i = 0; i < actuator_indices.size(); ++i)
          std::cout << (i ? "," : "") << actuator_names[static_cast<std::size_t>(actuator_indices[i])];
        std::cout << std::endl;
      }
    } else {
      std::cout << "[nm_api_robot] robot=" << robot_name
                << " has no active AARNN binding; set its network_id and access_token_file in "
                << config_path << "\n";
    }
  } catch (const std::exception &error) {
    std::cerr << "[nm_api_robot] binding disabled for " << robot_name << ": " << error.what() << "\n";
    // A failure after the worker started (for example the label channels)
    // must not leave it sending frames of the wrong shape.
    worker.reset();
    label_io.reset();
  }

  const auto interval = std::chrono::milliseconds(std::max(
      20, binding.inference_interval_ms > 0 ? binding.inference_interval_ms
                                            : config.value("inference_interval_ms", 1000)));
  const auto output_hold = std::chrono::milliseconds(
      std::max(20, config.value("output_hold_ms", 1500)));
  auto next_inference = std::chrono::steady_clock::now();
  std::uint64_t last_source_step = 0;
  std::vector<float> all_sensors(static_cast<std::size_t>(mapper.get_sensory_size()));
  std::vector<float> all_actuators(static_cast<std::size_t>(mapper.get_output_size()), 0.5f);
  std::vector<std::chrono::steady_clock::time_point> output_until(actuator_indices.size());
  auto next_motor_status_log = std::chrono::steady_clock::time_point::min();
  // Seconds between "motor outputs applied" lines (default 30).
  const auto motor_status_interval = std::chrono::milliseconds(static_cast<long>(
      1000.0 * std::clamp(std::atof(env_or("NM_WEBOTS_MOTOR_LOG_S", "30").c_str()), 0.5, 3600.0)));
  webots::Node *fly_body = worker && fly_effectors.active() ? robot.getSelf() : nullptr;
  double fly_lift_force = 0.0;
  double previous_fly_altitude = 0.0;
  bool fly_altitude_initialized = false;

  // Build one sensory frame from the selected channels, stamped on the shared
  // world clock, and hand it to the worker (which keeps only the newest).
  auto submit_frame = [&](const auto &channel_values) {
    const double world_time_ms =
        (world_elapsed_before_start + robot.getTime()) * 1000.0;
    // Preserve the shared world's established 32 ms source-sequence
    // mapping when the physics step is refined to 8 ms for flight. Capture
    // time stays at the actual Webots instant; two captures in one source
    // quantum receive distinct sequence numbers in this session.
    constexpr double kSourceSequenceQuantumMs = 32.0;
    const auto world_step = std::llround(world_time_ms / kSourceSequenceQuantumMs);
    Frame frame;
    // Sparse AARNN ingress sequences frames by step_index. Derive it from
    // the shared, persisted world clock instead of advancing a private
    // controller counter, so every network sees the same world timeline.
    const auto mapped_step = world_step > 0 ? static_cast<std::uint64_t>(world_step) : 0;
    frame.step = std::max(mapped_step, last_source_step + 1);
    last_source_step = frame.step;
    // Webots supplies one simulation clock to every robot and the ecology
    // supervisor. Restore the persisted epoch so a simulator restart does
    // not move sensory timestamps backwards relative to the living network.
    frame.time_ms = world_time_ms;
    frame.dt_ms = timestep;
    frame.values.reserve(sensor_indices.size());
    for (int index : sensor_indices)
      frame.values.push_back(channel_values[static_cast<std::size_t>(index)]);
    worker->submit(std::move(frame));
  };

  const std::string dphys_exit_path =
      env_or("NM_DPHYS_CTL_DIR", "").empty()
          ? std::string()
          : env_or("NM_DPHYS_CTL_DIR", "") + "/" + robot.getName() + ".exit";
  while (robot.step(timestep) != -1) {
    if (dphys_exit_requested(dphys_exit_path))
      break;
    if (fly_bio) {
      const double sim_ms = robot.getTime() * 1000.0;
      if (worker) {
        const auto now = std::chrono::steady_clock::now();
        if (fly_senses_io) {
          // afferents that fired since the previous frame (fly_senses.hpp)
          if (now >= next_inference) {
            fly_senses.take(fly_sense_frame);
            submit_frame(fly_sense_frame);
            next_inference = now + interval;
          }
        } else {
          mapper.fill_sensors(all_sensors);
          if (now >= next_inference) {
            submit_frame(all_sensors);
            next_inference = now + interval;
          }
        }
        std::vector<std::uint32_t> outputs;
        if (worker->take_outputs(outputs))
          for (std::uint32_t index : outputs)
            fly_spikes.spike(index, sim_ms);
      }
      fly_spikes.excitation(sim_ms, fly_excitation);
      fly_bio->step(fly_excitation);
      if (fly_senses_io)
        fly_senses_io->step(*fly_bio, fly_senses);
      continue;
    }
    if (nao) {
      // The NAO body runs whether or not a network is bound, so an unbound or
      // paused NAO still stands and rights itself.
      const double sim_ms = robot.getTime() * 1000.0;
      const std::array<float, nm_webots::kNaoSenseChannels> *senses = nullptr;
      if (label_io) {
        nao->observe_posture(sim_ms);
        if (nao_voice) {
          const auto voice = nao->voice_activation(sim_ms);
          label_io->sample(&voice);
        } else {
          label_io->sample();
        }
      } else {
        senses = &nao->sense(sim_ms);
      }
      if (worker) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= next_inference) {
          if (label_io)
            submit_frame(label_io->take());
          else
            submit_frame(*senses);
          next_inference = now + interval;
        }
        std::vector<std::uint32_t> outputs;
        if (worker->take_outputs(outputs)) {
          std::vector<std::size_t> commands;
          commands.reserve(outputs.size());
          for (std::uint32_t index : outputs)
            if (index < actuator_indices.size())
              commands.push_back(static_cast<std::size_t>(actuator_indices[index]));
          if (label_io)
            nao->command_joint_spikes(commands, sim_ms);
          else
            nao->command_spikes(commands, sim_ms);
        }
        nao->set_exploration_paused(worker->exploration_paused());
      }
      if (nao->ready())
        nao->step(sim_ms);
      const std::size_t active_motors = nao->commanded_joints();
      if (worker && active_motors > 0 && std::chrono::steady_clock::now() >= next_motor_status_log) {
        std::cout << "[nm_api_robot] motor outputs applied robot=" << robot_name
                  << " network=" << binding.network_id
                  << " active_motors=" << active_motors
                  << " nao_action=" << nm_webots::nao_primitive_name(nao->current_primitive())
                  << " active_commands="
                  << (nao->joint_mode() ? nao->joint_drive().active_channels(sim_ms)
                                        : nao->effectors().active_channels(sim_ms))
                  << std::endl;
        next_motor_status_log = std::chrono::steady_clock::now() + motor_status_interval;
      }
      continue;
    }
    if (worker) {
      mapper.fill_sensors(all_sensors);
      const auto now = std::chrono::steady_clock::now();
      if (now >= next_inference) {
        submit_frame(all_sensors);
        next_inference = now + interval;
      }

      std::vector<std::uint32_t> outputs;
      if (worker->take_outputs(outputs))
        for (std::uint32_t index : outputs)
          if (index < output_until.size())
            output_until[index] = now + output_hold;
      std::fill(all_actuators.begin(), all_actuators.end(), 0.5f);
      std::size_t active_motors = 0;
      for (std::size_t i = 0; i < actuator_indices.size(); ++i)
        if (output_until[i] > now) {
          all_actuators[static_cast<std::size_t>(actuator_indices[i])] = 0.75f;
          ++active_motors;
        }
      celegans_effectors.apply(all_actuators);
      const float fly_activity = fly_effectors.apply(all_actuators,
                                                    static_cast<float>(timestep));
      mapper.apply_actuators(all_actuators);
      if (fly_body) {
        // Approximate the same bounded, world-vertical wing lift as the local
        // AARNN controller. The force returns to zero when output holds expire.
        const double altitude = fly_body->getPosition()[2];
        double vertical_speed = 0.0;
        if (std::isfinite(altitude)) {
          if (fly_altitude_initialized)
            vertical_speed = std::clamp(
                (altitude - previous_fly_altitude) / (timestep * 0.001), -3.0, 3.0);
          previous_fly_altitude = altitude;
          fly_altitude_initialized = true;
        }
        const double requested_force = std::clamp(
            0.014 * 9.81 + 0.45 * (0.32 - (std::isfinite(altitude) ? altitude : 0.0)) -
                0.12 * vertical_speed,
            0.0, 0.20);
        const double target_force = fly_activity * requested_force;
        fly_lift_force += std::clamp(target_force - fly_lift_force, -0.05, 0.05);
        const double force[3] = {0.0, 0.0, fly_lift_force};
        fly_body->addForce(force, false);
      }
      if (active_motors > 0 && now >= next_motor_status_log) {
        std::cout << "[nm_api_robot] motor outputs applied robot=" << robot_name
                  << " network=" << binding.network_id
                  << " active_motors=" << active_motors << std::endl;
        next_motor_status_log = now + motor_status_interval;
      }
    }
  }

  if (worker)
    worker->stop();
  curl_global_cleanup();
  return 0;
}
