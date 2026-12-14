// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// Webots glue that keeps the NAO play area alive: the rover's drive forces,
// the button and dock contact effects, bump colour changes, ball nudges,
// gentle rearrangement and upkeep. All work is a few field reads and writes
// per step; nothing blocks the supervisor loop. Object poses, colours, the
// lamp and the dock charge live in scene fields, so the supervisor's periodic
// world snapshot persists them with the rest of the world.

#include "dphys_view.hpp"
#include "light_response.hpp"
#include "play_area.hpp"

#include <webots/Field.hpp>
#include <webots/Node.hpp>
#include <webots/Supervisor.hpp>
#include <webots/TouchSensor.hpp>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace nm_webots {

class PlayAreaRuntime {
 public:
  // Distributed physics: set before load(). The runtime then acts only on
  // the play objects this worker owns, takes robot positions from the
  // coordinator's map, and runs the button and dock on the world host only.
  void set_dphys(const DphysView *view) { dphys_ = (view && view->enabled()) ? view : nullptr; }

  // Re-binds play objects after an ownership change (handles of bodies that
  // moved to another worker, or arrived from one, are stale).
  void on_ownership_change() {
    std::size_t owned = 0;
    for (auto &object : objects_) {
      bind(object);
      owned += object.node ? 1 : 0;
    }
    if (dphys_)
      std::cout << "[nm_play] ownership worker=" << dphys_->worker() << " epoch=" << dphys_->epoch()
                << " objects_owned=" << owned << "/" << objects_.size()
                << " world_host=" << (dphys_->world_host() ? "true" : "false") << std::endl;
  }

  bool load(webots::Supervisor &supervisor, const std::string &config_path, int step_ms) {
    supervisor_ = &supervisor;
    std::ifstream input(config_path);
    if (!input) {
      std::cerr << "[nm_play] play area config is unavailable at " << config_path
                << "; its objects stay physical but unmanaged\n";
      return false;
    }
    nlohmann::json config;
    try {
      config = nlohmann::json::parse(input);
    } catch (const nlohmann::json::exception &error) {
      std::cerr << "[nm_play] cannot parse play area config " << config_path << ": "
                << error.what() << "\n";
      return false;
    }
    const auto interior = config.value("interior", nlohmann::json::object());
    bounds_ = {interior.value("min_x", 0.0), interior.value("max_x", 0.0),
               interior.value("min_y", 0.0), interior.value("max_y", 0.0)};
    if (!(bounds_.min_x < bounds_.max_x && bounds_.min_y < bounds_.max_y)) {
      std::cerr << "[nm_play] play area interior is empty; disabled\n";
      return false;
    }
    // Residents are the robots that live in the pen (both NAOs). The older
    // single "occupant" key is still read.
    resident_names_.clear();
    for (const auto &name : config.value("occupants", nlohmann::json::array()))
      if (name.is_string() && !name.get<std::string>().empty())
        resident_names_.push_back(name.get<std::string>());
    const std::string single_occupant = config.value("occupant", std::string{});
    if (!single_occupant.empty() &&
        std::find(resident_names_.begin(), resident_names_.end(), single_occupant) ==
            resident_names_.end())
      resident_names_.push_back(single_occupant);
    // Every robot whose name has this prefix is kept clear of supervisor-made
    // moves, including visitors from other habitats.
    body_prefix_ = config.value("keep_clear_robot_prefix", std::string{"AARNN_"});
    summary_interval_s_ = config.value("summary_interval_s", 600.0);

    const auto upkeep = config.value("upkeep", nlohmann::json::object());
    UpkeepLimits limits;
    limits.margin = upkeep.value("margin_m", limits.margin);
    limits.min_z = upkeep.value("min_z", limits.min_z);
    limits.max_z = upkeep.value("max_z", limits.max_z);
    limits.outside_grace_s = upkeep.value("outside_grace_s", limits.outside_grace_s);
    limits.object_cooldown_s = upkeep.value("object_cooldown_s", limits.object_cooldown_s);
    limits.global_cooldown_s = upkeep.value("global_cooldown_s", limits.global_cooldown_s);
    limits.min_robot_distance = upkeep.value("min_robot_distance_m", limits.min_robot_distance);
    limits_ = limits;
    upkeep_ = UpkeepTracker(limits);
    righting_after_s_ = upkeep.value("toppled_skittle_s", 180.0);

    for (const auto &entry : config.value("objects", nlohmann::json::array())) {
      PlayObject object;
      object.def = entry.value("def", std::string{});
      object.kind = entry.value("kind", std::string{"block"});
      object.node = object.def.empty() ? nullptr : supervisor.getFromDef(object.def);
      const auto home = entry.value("home", nlohmann::json::array());
      // Under distributed physics an object owned elsewhere may already be
      // gone from this worker; it is bound when it arrives.
      if ((!object.node && !dphys_) || object.def.empty() || !home.is_array() || home.size() != 3) {
        std::cerr << "[nm_play] skipping play object " << object.def
                  << " (missing node or home)\n";
        continue;
      }
      object.home = {home[0].get<double>(), home[1].get<double>(), home[2].get<double>()};
      const auto rotation = entry.value("rotation", nlohmann::json::array());
      if (rotation.is_array() && rotation.size() == 4)
        object.rotation = {rotation[0].get<double>(), rotation[1].get<double>(),
                           rotation[2].get<double>(), rotation[3].get<double>()};
      for (const auto &colour : entry.value("palette", nlohmann::json::array()))
        if (colour.is_array() && colour.size() == 3)
          object.palette.push_back(
              {colour[0].get<double>(), colour[1].get<double>(), colour[2].get<double>()});
      bind(object);
      if (object.colour_field)
        object.colour_index = nearest_colour(object.colour_field, object.palette);
      objects_.push_back(std::move(object));
      if (objects_.size() >= UpkeepTracker::kMaxObjects)
        break;
    }

    const auto npc = config.value("npc", nlohmann::json::object());
    npc_index_ = find_object(npc.value("def", std::string{}));
    npc_speed_ = npc.value("speed_m_s", 0.22);
    npc_max_force_ = npc.value("max_force_n", 3.0);
    npc_mass_ = npc.value("mass_kg", 0.8);
    npc_waypoint_s_ = std::max(1.0, npc.value("waypoint_s", 10.0));
    npc_visit_every_ = npc.value("visit_every", 4);
    npc_visit_distance_ = npc.value("visit_distance_m", 0.6);
    npc_margin_ = npc.value("margin_m", 0.2);
    npc_stuck_s_ = npc.value("stuck_s", 4.0);

    const int sensor_ms = std::max(step_ms, (32 / std::max(1, step_ms)) * step_ms);
    const auto button = config.value("button", nlohmann::json::object());
    button_sensor_ = touch_sensor(button.value("sensor", std::string{}), sensor_ms);
    button_pad_colour_ = def_appearance_field(button.value("pad", std::string{}), "baseColor");
    button_pad_glow_ = def_appearance_field(button.value("pad", std::string{}), "emissiveColor");
    button_bulb_glow_ = def_appearance_field(button.value("bulb", std::string{}), "emissiveColor");
    webots::Node *lamp = node(button.value("light", std::string{}));
    lamp_on_field_ = lamp ? lamp->getField("on") : nullptr;
    button_ = ContactToggle(lamp_on_field_ && lamp_on_field_->getSFBool(),
                            button.value("debounce_s", 1.0));

    const auto dock = config.value("dock", nlohmann::json::object());
    dock_sensor_ = touch_sensor(dock.value("sensor", std::string{}), sensor_ms);
    dock_glow_ = def_appearance_field(dock.value("pad", std::string{}), "emissiveColor");
    if (webots::Node *pad = node(dock.value("pad", std::string{}))) {
      const double *centre = pad->getField("translation")->getSFVec3f();
      dock_centre_ = {centre[0], centre[1]};
    }
    dock_reach_ = dock.value("occupant_reach_m", 0.4);
    webots::Node *bar = node(dock.value("bar", std::string{}));
    dock_bar_scale_ = bar ? bar->getField("scale") : nullptr;
    webots::Node *dock_light = node(dock.value("light", std::string{}));
    dock_light_intensity_ = dock_light ? dock_light->getField("intensity") : nullptr;
    // Recover the persisted charge from the bar height saved with the world.
    const double saved_charge =
        dock_bar_scale_ ? (dock_bar_scale_->getSFVec3f()[2] - kBarMin) / (1.0 - kBarMin) : 0.0;
    dock_ = DockCharge(saved_charge, dock.value("fill_s", 20.0), dock.value("drain_s", 600.0));
    shown_charge_ = -1.0;

    const auto nudge = config.value("nudge", nlohmann::json::object());
    nudge_min_s_ = nudge.value("min_interval_s", 45.0);
    nudge_max_s_ = nudge.value("max_interval_s", 75.0);
    nudge_min_speed_ = nudge.value("min_speed_m_s", 0.35);
    nudge_max_speed_ = nudge.value("max_speed_m_s", 0.6);
    nudge_robot_distance_ = nudge.value("min_robot_distance_m", 0.6);

    const auto rearrange = config.value("rearrange", nlohmann::json::object());
    rearrange_interval_s_ = rearrange.value("interval_s", 480.0);
    rearrange_robot_distance_ = rearrange.value("min_robot_distance_m", 1.0);
    rearrange_object_distance_ = rearrange.value("min_object_distance_m", 0.35);
    for (const auto &spot : rearrange.value("spots", nlohmann::json::array()))
      if (spot.is_array() && spot.size() == 2)
        spots_.push_back({spot[0].get<double>(), spot[1].get<double>()});

    enabled_ = !objects_.empty();
    resolve_bodies();
    std::string residents;
    for (const auto &name : resident_names_)
      residents += (residents.empty() ? "" : ",") + name;
    std::cout << "[nm_play] NAO play area ready objects=" << objects_.size()
              << " npc=" << (npc_index_ < objects_.size() ? "yes" : "no")
              << " button=" << (button_sensor_ ? "yes" : "no")
              << " dock=" << (dock_sensor_ ? "yes" : "no")
              << " lamp_on=" << (button_.state() ? "true" : "false")
              << " dock_charge=" << dock_.charge() << " residents=" << residents
              << " residents_present=" << residents_.size()
              << " robots_kept_clear=" << bodies_.size() << std::endl;
    return enabled_;
  }

  void step(double world_s, double dt_s) {
    if (!enabled_)
      return;
    if (!started_) {
      // Schedules restart from the current shared clock after a reload.
      next_nudge_s_ = world_s + play_interval(static_cast<std::uint64_t>(world_s), 7,
                                              nudge_min_s_, nudge_max_s_);
      next_rearrange_s_ = world_s + rearrange_interval_s_;
      next_summary_s_ = world_s + summary_interval_s_;
      refresh_body_positions();
      started_ = true;
    }
    drive_npc(world_s);
    if (!dphys_ || dphys_->world_host()) {
      update_button(world_s);
      update_dock(world_s, dt_s);
    }
    // Each getPosition is a round trip to Webots inside the physics step, so
    // read the robot bodies every fourth step (32 ms), with the objects; the
    // keep-clear checks that use them act over seconds.
    if (++step_count_ % 4 == 0) {
      refresh_body_positions();
      update_objects(world_s);
    }
    if (world_s >= next_nudge_s_)
      nudge_ball(world_s);
    if (world_s >= next_rearrange_s_)
      rearrange_one(world_s);
    if (world_s >= next_summary_s_) {
      std::cout << "[nm_play] summary world_s=" << static_cast<long>(world_s)
                << " npc_path_m=" << npc_path_m_ << " bumps=" << bumps_
                << " button_toggles=" << button_toggles_ << " lamp_on="
                << (button_.state() ? "true" : "false") << " dock_contacts=" << dock_contacts_
                << " dock_charge=" << dock_.charge() << " nudges=" << nudges_
                << " rearrangements=" << rearrangements_ << " returns=" << upkeep_.returns()
                << std::endl;
      next_summary_s_ = world_s + summary_interval_s_;
    }
  }

 private:
  struct PlayObject {
    std::string def;
    std::string kind;
    webots::Node *node = nullptr;
    webots::Field *translation_field = nullptr;
    webots::Field *rotation_field = nullptr;
    webots::Field *colour_field = nullptr;
    std::array<double, 3> home{};
    std::array<double, 4> rotation{0.0, 0.0, 1.0, 0.0};
    std::vector<std::array<double, 3>> palette;
    std::size_t colour_index = 0;
    BumpDetector bump;
    double suppress_until_s = 0.0;
    double tipped_since_s = -1.0;
  };

  static constexpr double kBarMin = 0.02;

  webots::Node *node(const std::string &def) const {
    return def.empty() ? nullptr : supervisor_->getFromDef(def);
  }

  // Binds an object's node and fields, or clears them when another worker
  // owns the object.
  void bind(PlayObject &object) {
    object.node = (dphys_ && !dphys_->owns(object.def)) ? nullptr : node(object.def);
    object.translation_field = object.node ? object.node->getField("translation") : nullptr;
    object.rotation_field = object.node ? object.node->getField("rotation") : nullptr;
    object.colour_field = object.node && !object.palette.empty()
                              ? appearance_field(object.node, "baseColor") : nullptr;
  }

  // Position of an object: from its node when owned here, otherwise from
  // the coordinator's map, otherwise its home.
  std::array<double, 3> object_position(const PlayObject &object) const {
    if (object.node) {
      const double *p = object.node->getPosition();
      return {p[0], p[1], p[2]};
    }
    if (dphys_)
      if (const DphysEntity *e = dphys_->entity(object.def); e && e->has_pos)
        return {e->x, e->y, e->z};
    return object.home;
  }

  struct ResidentPose {
    double x = 0.0;
    double y = 0.0;
    double heading = 0.0;
  };

  // The residents' poses, wherever they are simulated.
  std::vector<ResidentPose> resident_poses() const {
    std::vector<ResidentPose> out;
    if (dphys_) {
      for (const auto &name : resident_names_)
        if (const DphysEntity *e = dphys_->entity(name); e && e->has_pos)
          out.push_back({e->x, e->y, e->has_yaw ? e->yaw : 0.0});
      return out;
    }
    for (webots::Node *resident : residents_) {
      const double *p = resident->getPosition();
      const double *o = resident->getOrientation();
      out.push_back({p[0], p[1], std::atan2(o[3], o[0])});
    }
    return out;
  }

  // First Shape child of a Solid/Transform -> its appearance -> field.
  static webots::Field *appearance_field(webots::Node *owner, const char *field) {
    if (!owner)
      return nullptr;
    webots::Field *children = owner->getField("children");
    webots::Node *shape = children && children->getCount() > 0 ? children->getMFNode(0) : nullptr;
    // A Pose may wrap the Shape (dock bar); descend one level.
    if (shape && shape->getTypeName() != "Shape") {
      webots::Field *nested = shape->getField("children");
      shape = nested && nested->getCount() > 0 ? nested->getMFNode(0) : nullptr;
    }
    webots::Field *appearance = shape ? shape->getField("appearance") : nullptr;
    webots::Node *material = appearance ? appearance->getSFNode() : nullptr;
    return material ? material->getField(field) : nullptr;
  }

  webots::Field *def_appearance_field(const std::string &def, const char *field) const {
    return appearance_field(node(def), field);
  }

  webots::TouchSensor *touch_sensor(const std::string &name, int period_ms) const {
    if (name.empty())
      return nullptr;
    for (int i = 0; i < supervisor_->getNumberOfDevices(); ++i) {
      webots::Device *device = supervisor_->getDeviceByIndex(i);
      if (device->getName() == name) {
        auto *sensor = dynamic_cast<webots::TouchSensor *>(device);
        if (sensor)
          sensor->enable(period_ms);
        return sensor;
      }
    }
    std::cerr << "[nm_play] contact sensor " << name << " is missing from the supervisor\n";
    return nullptr;
  }

  static std::size_t nearest_colour(webots::Field *field,
                                    const std::vector<std::array<double, 3>> &palette) {
    if (!field)
      return 0;
    const double *current = field->getSFColor();
    std::size_t best = 0;
    double best_distance = 1e9;
    for (std::size_t i = 0; i < palette.size(); ++i) {
      double distance = 0.0;
      for (int c = 0; c < 3; ++c)
        distance += std::fabs(palette[i][c] - current[c]);
      if (distance < best_distance) {
        best_distance = distance;
        best = i;
      }
    }
    return best;
  }

  std::size_t find_object(const std::string &def) const {
    for (std::size_t i = 0; i < objects_.size(); ++i)
      if (objects_[i].def == def)
        return i;
    return objects_.size();
  }

  // Bound robots are pruned before the play area loads and are never removed
  // afterwards, so their nodes are resolved once.
  void resolve_bodies() {
    residents_.clear();
    bodies_.clear();
    if (dphys_)
      return;  // robot positions come from the coordinator's map
    webots::Field *children = supervisor_->getRoot()->getField("children");
    if (!children)
      return;
    for (int i = 0; i < children->getCount(); ++i) {
      webots::Node *candidate = children->getMFNode(i);
      webots::Field *name_field = candidate ? candidate->getField("name") : nullptr;
      if (!name_field)
        continue;
      const std::string name = name_field->getSFString();
      const auto resident = std::find(resident_names_.begin(), resident_names_.end(), name);
      if (resident != resident_names_.end())
        residents_.push_back(candidate);
      if (resident != resident_names_.end() ||
          (!body_prefix_.empty() && name.rfind(body_prefix_, 0) == 0))
        bodies_.push_back(candidate);
    }
    body_positions_.assign(bodies_.size(), PlayPoint{});
  }

  void refresh_body_positions() {
    if (dphys_) {
      body_positions_.clear();
      for (const auto &[name, e] : dphys_->entities()) {
        const bool resident =
            std::find(resident_names_.begin(), resident_names_.end(), name) != resident_names_.end();
        if (e.has_pos && (resident || (!body_prefix_.empty() && name.rfind(body_prefix_, 0) == 0)))
          body_positions_.push_back({e.x, e.y});
      }
      return;
    }
    for (std::size_t i = 0; i < bodies_.size(); ++i) {
      const double *p = bodies_[i]->getPosition();
      body_positions_[i] = {p[0], p[1]};
    }
  }

  // Distance to the nearest robot body (residents and visitors).
  double occupant_distance(double x, double y) const {
    return body_positions_.empty() ? 1e9 : nearest_body_distance(body_positions_, x, y);
  }

  bool resident_near(double x, double y, double reach) const {
    for (const ResidentPose &resident : resident_poses())
      if (std::hypot(resident.x - x, resident.y - y) < reach)
        return true;
    return false;
  }

  void drive_npc(double world_s) {
    if (npc_index_ >= objects_.size())
      return;
    PlayObject &npc = objects_[npc_index_];
    if (!npc.node)
      return;  // simulated by another worker, which drives it
    const double *p = npc.node->getPosition();
    const double *v = npc.node->getVelocity();
    const auto bucket = static_cast<std::uint64_t>(world_s / npc_waypoint_s_) + npc_skip_;
    if (bucket != npc_bucket_) {
      // Take turns visiting the residents that are inside the pen.
      const std::vector<ResidentPose> residents = resident_poses();
      std::vector<bool> inside(residents.size(), false);
      for (std::size_t i = 0; i < residents.size(); ++i)
        inside[i] = bounds_.contains(residents[i].x, residents[i].y);
      const std::size_t chosen = npc_visit_choice(bucket, npc_visit_every_, inside);
      PlayPoint robot{0.0, 0.0};
      double heading = 0.0;
      if (chosen < residents.size()) {
        robot = {residents[chosen].x, residents[chosen].y};
        heading = residents[chosen].heading;
      }
      const NpcWaypoint next = npc_waypoint(bucket, bounds_, npc_margin_,
                                            chosen < residents.size(), robot, heading,
                                            npc_visit_every_, npc_visit_distance_);
      npc_target_ = next.target;
      npc_bucket_ = bucket;
      npc_stalled_since_s_ = -1.0;
      if (next.visit)
        ++npc_visits_;
    }
    if (has_npc_last_) {
      npc_path_m_ += std::hypot(p[0] - npc_last_[0], p[1] - npc_last_[1]);
    }
    npc_last_ = {p[0], p[1]};
    has_npc_last_ = true;
    const double distance = std::hypot(npc_target_.x - p[0], npc_target_.y - p[1]);
    const double speed = std::hypot(v[0], v[1]);
    if (distance > 0.15 && speed < 0.03) {
      if (npc_stalled_since_s_ < 0.0)
        npc_stalled_since_s_ = world_s;
      if (world_s - npc_stalled_since_s_ > npc_stuck_s_) {
        ++npc_skip_;  // Blocked (wall, NAO, gate): pick the next waypoint now.
        npc_stalled_since_s_ = -1.0;
      }
    } else {
      npc_stalled_since_s_ = -1.0;
    }
    const auto force = npc_drive_force({p[0], p[1]}, {v[0], v[1]}, npc_target_, npc_speed_,
                                       npc_mass_, npc_max_force_);
    const double applied[3]{force[0], force[1], 0.0};
    npc.node->addForce(applied, false);
  }

  void update_button(double world_s) {
    if (!button_sensor_)
      return;
    const bool touched = button_sensor_->getValue() > 0.5;
    if (!button_.update(touched, world_s))
      return;
    ++button_toggles_;
    const bool on = button_.state();
    if (lamp_on_field_)
      lamp_on_field_->setSFBool(on);
    const double bulb[3]{on ? 1.0 : 0.0, on ? 0.85 : 0.0, on ? 0.5 : 0.0};
    if (button_bulb_glow_)
      button_bulb_glow_->setSFColor(bulb);
    const double pad[3]{on ? 0.15 : 0.75, on ? 0.75 : 0.12, on ? 0.2 : 0.1};
    const double pad_glow[3]{0.0, on ? 0.25 : 0.0, 0.0};
    if (button_pad_colour_)
      button_pad_colour_->setSFColor(pad);
    if (button_pad_glow_)
      button_pad_glow_->setSFColor(pad_glow);
    if (button_toggles_ <= 20 || world_s >= next_button_log_s_) {
      std::cout << "[nm_play] button toggled world_s=" << world_s
                << " lamp_on=" << (on ? "true" : "false") << " toggles=" << button_toggles_
                << std::endl;
      next_button_log_s_ = world_s + 30.0;
    }
  }

  void update_dock(double world_s, double dt_s) {
    if (!dock_sensor_)
      return;
    const bool touched = dock_sensor_->getValue() > 0.5;
    // Only a resident NAO's own contact charges the dock (its energy state);
    // a ball, the rover or a visiting robot on the pad just makes it flicker.
    // Either NAO may use it; the charge is shared world state.
    const bool occupant_on =
        touched && resident_near(dock_centre_.x, dock_centre_.y, dock_reach_);
    if (occupant_on != dock_touched_) {
      if (occupant_on)
        ++dock_contacts_;
      if (dock_contacts_ <= 20 || world_s >= next_dock_log_s_) {
        std::cout << "[nm_play] dock contact " << (occupant_on ? "began" : "ended")
                  << " world_s=" << world_s << " charge=" << dock_.charge()
                  << " contacts=" << dock_contacts_ << std::endl;
        next_dock_log_s_ = world_s + 30.0;
      }
      dock_touched_ = occupant_on;
    }
    const double charge = dock_.update(occupant_on, dt_s);
    const bool flicker = touched && !occupant_on;
    if (std::fabs(charge - shown_charge_) < 0.01 && flicker == dock_flicker_)
      return;
    shown_charge_ = charge;
    dock_flicker_ = flicker;
    if (dock_bar_scale_) {
      const double scale[3]{1.0, 1.0, kBarMin + (1.0 - kBarMin) * charge};
      dock_bar_scale_->setSFVec3f(scale);
    }
    if (dock_light_intensity_)
      dock_light_intensity_->setSFFloat(pbr_light_intensity(0.05 + 0.6 * charge, linear_lights_));
    if (dock_glow_) {
      const double glow[3]{flicker ? 0.25 : 0.0, 0.05 + 0.6 * charge, 0.06 + 0.5 * charge};
      dock_glow_->setSFColor(glow);
    }
  }

  void update_objects(double world_s) {
    for (std::size_t i = 0; i < objects_.size(); ++i) {
      PlayObject &object = objects_[i];
      if (!object.node)
        continue;  // owned by another worker
      const double *p = object.node->getPosition();
      const double *v = object.node->getVelocity();
      const double linear = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
      const double angular = std::sqrt(v[3] * v[3] + v[4] * v[4] + v[5] * v[5]);
      const bool bumped = object.bump.update(linear, angular, world_s,
                                             world_s < object.suppress_until_s);
      if (bumped && object.kind != "npc") {
        ++bumps_;
        if (!object.palette.empty() && object.colour_field) {
          // Contingent feedback: a bumped block shows a new colour.
          object.colour_index = (object.colour_index + 1) % object.palette.size();
          object.colour_field->setSFColor(object.palette[object.colour_index].data());
        }
      }
      const UpkeepReason reason = upkeep_reason(bounds_, limits_, p[0], p[1], p[2]);
      if (upkeep_.should_return(i, reason, world_s,
                                occupant_distance(object.home[0], object.home[1]))) {
        std::cout << "[nm_play] returned object=" << object.def
                  << " reason=" << upkeep_reason_name(reason) << " world_s=" << world_s
                  << " from=(" << p[0] << "," << p[1] << "," << p[2] << ")"
                  << " returns=" << upkeep_.returns() + 1 << std::endl;
        place(object, object.home[0], object.home[1], world_s);
        upkeep_.on_returned(i, world_s);
        continue;
      }
      // Tall objects left lying for minutes are stood back up in place.
      if (object.kind == "block") {
        const double up_z = object.node->getOrientation()[8];
        if (up_z < 0.5 && object.bump.at_rest(world_s, 2.0)) {
          if (object.tipped_since_s < 0.0)
            object.tipped_since_s = world_s;
          if (world_s - object.tipped_since_s > righting_after_s_ &&
              occupant_distance(p[0], p[1]) >= limits_.min_robot_distance) {
            std::cout << "[nm_play] righted object=" << object.def << " world_s=" << world_s
                      << std::endl;
            place(object, p[0], p[1], world_s);
          }
        } else {
          object.tipped_since_s = -1.0;
        }
      }
    }
  }

  void place(PlayObject &object, double x, double y, double world_s) {
    const double translation[3]{x, y, object.home[2]};
    object.translation_field->setSFVec3f(translation);
    object.rotation_field->setSFRotation(object.rotation.data());
    object.node->resetPhysics();
    object.suppress_until_s = world_s + 3.0;
    object.tipped_since_s = -1.0;
  }

  void nudge_ball(double world_s) {
    const auto bucket = static_cast<std::uint64_t>(world_s);
    next_nudge_s_ = world_s + play_interval(bucket, 11, nudge_min_s_, nudge_max_s_);
    std::vector<std::size_t> candidates;
    for (std::size_t i = 0; i < objects_.size(); ++i) {
      const PlayObject &object = objects_[i];
      if (!object.node)
        continue;
      const double *p = object.node->getPosition();
      if (object.kind == "ball" && object.bump.at_rest(world_s, 2.0) &&
          occupant_distance(p[0], p[1]) >= nudge_robot_distance_)
        candidates.push_back(i);
    }
    if (candidates.empty())
      return;
    PlayObject &ball = objects_[candidates[play_mix(bucket) % candidates.size()]];
    const double *p = ball.node->getPosition();
    // Roll roughly towards the pen centre so nudged balls stay in play.
    const double cx = 0.5 * (bounds_.min_x + bounds_.max_x);
    const double cy = 0.5 * (bounds_.min_y + bounds_.max_y);
    const double heading = std::atan2(cy - p[1], cx - p[0]) + (play_unit(bucket, 3) - 0.5) * 2.1;
    const double speed =
        nudge_min_speed_ + play_unit(bucket, 4) * (nudge_max_speed_ - nudge_min_speed_);
    const double velocity[6]{speed * std::cos(heading), speed * std::sin(heading), 0.0,
                             0.0, 0.0, 0.0};
    ball.node->setVelocity(velocity);
    ball.suppress_until_s = world_s + 3.0;
    ++nudges_;
    if (nudges_ <= 10 || world_s >= next_nudge_log_s_) {
      std::cout << "[nm_play] nudged object=" << ball.def << " world_s=" << world_s
                << " speed_m_s=" << speed << " nudges=" << nudges_ << std::endl;
      next_nudge_log_s_ = world_s + 600.0;
    }
  }

  void rearrange_one(double world_s) {
    const auto bucket = static_cast<std::uint64_t>(world_s / std::max(1.0, rearrange_interval_s_));
    next_rearrange_s_ = world_s + rearrange_interval_s_;
    if (spots_.empty())
      return;
    std::vector<std::size_t> movable;
    for (std::size_t i = 0; i < objects_.size(); ++i) {
      const PlayObject &object = objects_[i];
      if (!object.node)
        continue;
      const double *p = object.node->getPosition();
      if (object.kind != "npc" && object.bump.at_rest(world_s, 5.0) &&
          occupant_distance(p[0], p[1]) >= rearrange_robot_distance_)
        movable.push_back(i);
    }
    if (movable.empty())
      return;
    PlayObject &object = objects_[movable[play_mix(bucket + 17) % movable.size()]];
    for (std::size_t attempt = 0; attempt < spots_.size(); ++attempt) {
      const PlayPoint &spot = spots_[(play_mix(bucket + 29) + attempt) % spots_.size()];
      if (occupant_distance(spot.x, spot.y) < rearrange_robot_distance_)
        continue;
      bool clear = true;
      for (const PlayObject &other : objects_) {
        if (&other == &object)
          continue;
        const auto q = object_position(other);
        if (std::hypot(q[0] - spot.x, q[1] - spot.y) < rearrange_object_distance_) {
          clear = false;
          break;
        }
      }
      if (!clear)
        continue;
      place(object, spot.x, spot.y, world_s);
      ++rearrangements_;
      std::cout << "[nm_play] rearranged object=" << object.def << " to=(" << spot.x << ","
                << spot.y << ") world_s=" << world_s << " rearrangements=" << rearrangements_
                << std::endl;
      return;
    }
  }

  webots::Supervisor *supervisor_ = nullptr;
  const DphysView *dphys_ = nullptr;
  bool enabled_ = false;
  bool started_ = false;
  std::uint64_t step_count_ = 0;
  PlayBounds bounds_;
  UpkeepLimits limits_;
  UpkeepTracker upkeep_;
  double righting_after_s_ = 180.0;
  std::vector<PlayObject> objects_;
  std::vector<std::string> resident_names_;
  std::string body_prefix_ = "AARNN_";
  std::vector<webots::Node *> residents_;
  std::vector<webots::Node *> bodies_;
  std::vector<PlayPoint> body_positions_;

  std::size_t npc_index_ = 0;
  double npc_speed_ = 0.22;
  double npc_max_force_ = 3.0;
  double npc_mass_ = 0.8;
  double npc_waypoint_s_ = 10.0;
  int npc_visit_every_ = 4;
  double npc_visit_distance_ = 0.6;
  double npc_margin_ = 0.2;
  double npc_stuck_s_ = 4.0;
  std::uint64_t npc_bucket_ = std::numeric_limits<std::uint64_t>::max();
  std::uint64_t npc_skip_ = 0;
  PlayPoint npc_target_;
  double npc_stalled_since_s_ = -1.0;
  std::array<double, 2> npc_last_{};
  bool has_npc_last_ = false;
  double npc_path_m_ = 0.0;
  std::uint64_t npc_visits_ = 0;

  webots::TouchSensor *button_sensor_ = nullptr;
  webots::Field *button_pad_colour_ = nullptr;
  webots::Field *button_pad_glow_ = nullptr;
  webots::Field *button_bulb_glow_ = nullptr;
  webots::Field *lamp_on_field_ = nullptr;
  ContactToggle button_;
  std::uint64_t button_toggles_ = 0;
  double next_button_log_s_ = 0.0;

  webots::TouchSensor *dock_sensor_ = nullptr;
  webots::Field *dock_glow_ = nullptr;
  webots::Field *dock_bar_scale_ = nullptr;
  webots::Field *dock_light_intensity_ = nullptr;
  // The beacon ramp is tuned for R2025a lighting; see light_response.hpp.
  const bool linear_lights_ = linear_pbr_lighting();
  DockCharge dock_{0.0, 20.0, 600.0};
  double shown_charge_ = -1.0;
  bool dock_touched_ = false;
  bool dock_flicker_ = false;
  PlayPoint dock_centre_;
  double dock_reach_ = 0.4;
  std::uint64_t dock_contacts_ = 0;
  double next_dock_log_s_ = 0.0;

  double nudge_min_s_ = 45.0;
  double nudge_max_s_ = 75.0;
  double nudge_min_speed_ = 0.35;
  double nudge_max_speed_ = 0.6;
  double nudge_robot_distance_ = 0.6;
  double next_nudge_s_ = 0.0;
  double next_nudge_log_s_ = 0.0;
  std::uint64_t nudges_ = 0;

  double rearrange_interval_s_ = 480.0;
  double rearrange_robot_distance_ = 1.0;
  double rearrange_object_distance_ = 0.35;
  std::vector<PlayPoint> spots_;
  double next_rearrange_s_ = 0.0;
  std::uint64_t rearrangements_ = 0;

  std::uint64_t bumps_ = 0;
  double summary_interval_s_ = 600.0;
  double next_summary_s_ = 0.0;
};

}  // namespace nm_webots
