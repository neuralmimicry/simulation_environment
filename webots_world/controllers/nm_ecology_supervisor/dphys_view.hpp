// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
//
// Ownership view for distributed physics. When one world is split over
// several Webots workers, every worker runs this supervisor, but each body
// (robot or play-area toy) is simulated by exactly one worker. The worker's
// distributed-physics agent publishes, in NM_DPHYS_OWNERSHIP_FILE, the
// bodies this worker owns and every body's owner, position and heading from
// the coordinator. The supervisor only acts on bodies it owns and uses the
// coordinator's positions for region logic. Without the variable, the view
// is disabled and every body counts as owned (single-instance world).
#pragma once

#include <nlohmann/json.hpp>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <string>
#include <system_error>

namespace nm_webots {

struct DphysEntity {
  std::string owner;
  bool has_pos = false;
  double x = 0.0, y = 0.0, z = 0.0;
  bool has_yaw = false;
  double yaw = 0.0;
};

class DphysView {
 public:
  DphysView() {
    const char *path = std::getenv("NM_DPHYS_OWNERSHIP_FILE");
    if (path && *path)
      path_ = path;
  }

  bool enabled() const { return !path_.empty(); }
  bool loaded() const { return loaded_; }
  bool world_host() const { return !enabled() || world_host_; }
  const std::string &worker() const { return worker_; }
  long epoch() const { return epoch_; }
  std::size_t owned_count() const { return owned_.size(); }

  // Re-reads the file if it changed. Returns true when the owned set changed.
  bool refresh() {
    if (!enabled())
      return false;
    std::error_code ec;
    const auto stamp = std::filesystem::last_write_time(path_, ec);
    if (ec || (loaded_ && stamp == stamp_))
      return false;
    std::ifstream input(path_);
    if (!input)
      return false;
    nlohmann::json doc;
    try {
      doc = nlohmann::json::parse(input);
    } catch (const nlohmann::json::exception &) {
      return false;  // caught mid-replace; the next refresh reads it
    }
    stamp_ = stamp;
    loaded_ = true;
    worker_ = doc.value("worker", worker_);
    world_host_ = doc.value("world_host", false);
    owned_.clear();
    for (const auto &name : doc.value("owned", nlohmann::json::array()))
      if (name.is_string())
        owned_.insert(name.get<std::string>());
    entities_.clear();
    const nlohmann::json entities = doc.value("entities", nlohmann::json::object());
    for (const auto &[name, e] : entities.items()) {
      DphysEntity d;
      d.owner = e.value("owner", std::string{});
      const auto p = e.value("p", nlohmann::json());
      if (p.is_array() && p.size() >= 3 && p[0].is_number()) {
        d.has_pos = true;
        d.x = p[0].get<double>();
        d.y = p[1].get<double>();
        d.z = p[2].get<double>();
      }
      const auto yaw = e.value("yaw", nlohmann::json());
      if (yaw.is_number()) {
        d.has_yaw = true;
        d.yaw = yaw.get<double>();
      }
      entities_[name] = d;
    }
    const long epoch = doc.value("epoch", 0L);
    const bool changed = epoch != epoch_;
    epoch_ = epoch;
    return changed;
  }

  // True when this worker simulates the body (always, when disabled).
  bool owns(const std::string &name) const { return !enabled() || owned_.count(name) > 0; }

  const DphysEntity *entity(const std::string &name) const {
    const auto found = entities_.find(name);
    return found == entities_.end() ? nullptr : &found->second;
  }

  const std::map<std::string, DphysEntity> &entities() const { return entities_; }

 private:
  std::string path_;
  bool loaded_ = false;
  std::filesystem::file_time_type stamp_{};
  std::string worker_;
  bool world_host_ = false;
  long epoch_ = -1;
  std::set<std::string> owned_;
  std::map<std::string, DphysEntity> entities_;
};

}  // namespace nm_webots
