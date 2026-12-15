// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// Webots side of the DrosophilaMelanogaster sense organs (M3): gathers the physical state
// that fly_senses.hpp transduces, each basic time step.
//
//   joints        FlyBioBody (angles, velocities, muscle torques) and the passive tarsal
//                 joints' PositionSensors
//   contact       Supervisor contact points of the robot and its descendants, classified by
//                 the PROTO's solid DEFs (LF_COXA ... RH_TARSUS_DISTAL, HEAD, HAUSTELLUM,
//                 LABELLUM_L/R, ABDOMEN; the thorax is the Robot) plus the lobes'
//                 TouchSensors
//   chemistry     every Solid or Robot whose description holds "nm_substances: ..." is a
//                 surface; a fly contact point that coincides with one of that surface's own
//                 contact points (both lists carry the same ODE contact positions) touches
//                 it. "nm_odours: ..." sources give odour concentration ~ 1/r (steady
//                 diffusion from a point; plumes are M3b); wet surfaces raise humidity
//   motion        thorax angular velocity, head orientation (gravity) and head velocity
//                 (air relative to the head; there is no wind field yet), from the poses of
//                 the thorax and head (velocities by differences over the basic step)
//   flight        the wing motor's power, envelope and aerodynamic force (FlyWingMuscles)
//   eyes          the two eye cameras of the PROTO (NeuroMechFly v2 poses). Each
//                 ommatidium pools the camera pixels around its optical axis with a Gaussian
//                 acceptance (FWHM kOmmatidiumAcceptanceFwhmDeg); the head, proboscis,
//                 thorax and front coxae are hidden from the eyes as in NeuroMechFly v2.
// Poses come from Supervisor pose tracking (getPose), and contact points from contact-point
// tracking, so gathering costs no extra round trip to Webots per step.
//
// The sex comes from the PROTO type (DrosophilaMelanogasterMale): its mass, joint springs,
// abdomen length and head size (fly_sense_tables.hpp) scale the body-relative quantities.
// The world's substance and odour sources are scanned at construction and again whenever
// the number of top-level nodes changes (checked once per model second); a source added or
// removed deeper in the scene tree, or a description edited in place, needs rescan().
// Unknown substance names and malformed entries are reported once per surface.
// Environment:
//   NM_FLY_EYES=0            eye cameras off (photoreceptors silent)
//   NM_FLY_EYE_PERIOD_MS     eye camera period in model ms (default 32)
//   NM_FLY_AMBIENT_RH        ambient relative humidity 0..1 (default 0.5)

#include <webots/Camera.hpp>
#include <webots/Field.hpp>
#include <webots/Node.hpp>
#include <webots/PositionSensor.hpp>
#include <webots/Supervisor.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "fly_body_io.hpp"
#include "fly_senses.hpp"

namespace nm_webots::fly {

struct FlySensesIoConfig {
  bool eyes = true;
  int eye_period_ms = 32;
  double ambient_rh = 0.5;
};

inline FlySensesIoConfig senses_io_config_from_env() {
  FlySensesIoConfig c;
  const std::string eyes = env_text("NM_FLY_EYES");
  if (eyes == "0" || eyes == "off" || eyes == "false")
    c.eyes = false;
  const std::string period = env_text("NM_FLY_EYE_PERIOD_MS");
  if (!period.empty())
    c.eye_period_ms = std::clamp(std::atoi(period.c_str()), 1, 1000);
  const std::string rh = env_text("NM_FLY_AMBIENT_RH");
  if (!rh.empty())
    c.ambient_rh = std::clamp(std::atof(rh.c_str()), 0.0, 1.0);
  return c;
}

class FlySensesIo {
 public:
  FlySensesIo(webots::Supervisor &robot, int timestep_ms, FlySensesIoConfig config = {})
      : robot_(robot),
        timestep_ms_(timestep_ms),
        config_(config),
        self_(robot.getSelf()),
        male_(self_ && fly_body_is_male(self_->getTypeName())) {
    for (int i = 0; i < kTarsalJointCount; ++i) {
      tata_[i] = dynamic_cast<webots::PositionSensor *>(robot.getDevice(kTarsalJoints[i].sensor));
      if (tata_[i])
        tata_[i]->enable(timestep_ms);
      else
        missing_.push_back(kTarsalJoints[i].sensor);
    }
    if (!self_)
      return;
    self_id_ = self_->getId();
    const char *segs[kLegSegments] = {"COXA", "FEMUR", "TIBIA", "TARSUS1", "TARSUS_DISTAL"};
    for (int leg = 0; leg < 6; ++leg)
      for (int s = 0; s < kLegSegments; ++s) {
        std::string def = kLegPrefix[leg];
        std::transform(def.begin(), def.end(), def.begin(), ::toupper);
        add_part(def + "_" + segs[s], Part::leg, leg, s);
      }
    head_ = add_part("HEAD", Part::head);
    rostrum_ = add_part("ROSTRUM", Part::rostrum);
    add_part("HAUSTELLUM", Part::haustellum);
    add_part("LABELLUM", Part::haustellum);  // the labellum's stalk between the lobes
    add_part("LABELLUM_L", Part::lobe, -1, 0);
    add_part("LABELLUM_R", Part::lobe, -1, 1);
    abdomen_ = add_part("ABDOMEN", Part::abdomen);
    self_->enableContactPointsTracking(timestep_ms, true);
    for (webots::Node *n : {self_, head_, rostrum_, abdomen_})
      if (n)
        n->enablePoseTracking(timestep_ms);
    scan_world();
    if (config_.eyes)
      setup_eyes();
    rgb_[0].assign(3 * kOmmatidiumCount, 0.0f);
    rgb_[1].assign(3 * kOmmatidiumCount, 0.0f);
    for (int v = 0; v < 256; ++v)
      linear_[v] = static_cast<float>(std::pow(v / 255.0, 2.2));
  }

  const std::vector<std::string> &missing() const { return missing_; }
  std::size_t surfaces() const { return surfaces_.size(); }
  std::size_t odour_sources() const { return odours_.size(); }
  bool eyes_on() const { return eye_cam_[0] && eye_cam_[1]; }
  bool male() const { return male_; }
  const FlySenseInput &input() const { return in_; }
  // Re-scan the world for substance and odour sources (after the world changed).
  void rescan() { scan_world(); }

  // Gathers this step's physical state from the body and the world and updates the senses.
  void step(const FlyBioBody &body, FlySenses &senses) {
    gather(body);
    senses.update(in_);
  }

  void gather(const FlyBioBody &body) {
    const double stretch = time_stretch();
    in_ = FlySenseInput{};
    in_.dt_model_ms = timestep_ms_;
    qdot_real_.resize(body.qdot().size());
    for (std::size_t i = 0; i < qdot_real_.size(); ++i)
      qdot_real_[i] = body.qdot()[i] * stretch;
    in_.q = body.q().data();
    in_.qdot = qdot_real_.data();
    in_.torque = body.torque().data();
    for (int i = 0; i < kTarsalJointCount; ++i) {
      const double v = tata_[i] ? tata_[i]->getValue() : 0.0;
      const double d = std::isfinite(v) ? v : 0.0;
      in_.tata[static_cast<std::size_t>(i)] = d;
      in_.tata_dot[static_cast<std::size_t>(i)] =
          started_ ? (d - tata_prev_[i]) / (timestep_ms_ * 1e-3) * stretch : 0.0;
      tata_prev_[i] = d;
    }
    if (!self_) {
      started_ = true;
      return;
    }
    poses();
    started_ = true;
    if (++rescan_clock_ * timestep_ms_ >= 1000) {
      rescan_clock_ = 0;
      webots::Node *root = robot_.getRoot();
      webots::Field *children = root ? root->getField("children") : nullptr;
      if (children && children->getCount() != root_children_)
        scan_world();
    }
    contacts(body);
    motion();
    flight(body);
    chemistry_fields();
    in_.pump = pump(body);
    if (config_.eyes)
      eyes();
  }

 private:
  enum class Part { leg, head, rostrum, haustellum, lobe, abdomen };
  struct PartRef {
    Part part;
    int leg = -1;
    int index = 0;  // leg segment or lobe side
  };
  struct Surface {
    webots::Node *node = nullptr;
    bool descendants = false;
    SubstanceTable table;
  };
  struct OdourSource {
    webots::Node *node = nullptr;
    OdourTable table;
  };
  // A node's world pose: rotation (row-major, world = R * local) and position.
  struct Pose {
    double r[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    double p[3] = {0, 0, 0};
  };
  static Pose pose_of(const webots::Node *n) {
    Pose x;
    if (!n)
      return x;
    const double *m = n->getPose();  // 4 x 4, row-major
    if (!m)
      return x;
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j)
        x.r[3 * i + j] = m[4 * i + j];
      x.p[i] = m[4 * i + 3];
    }
    return x;
  }

  // This step's poses of the thorax, head, rostrum and abdomen, and the thorax angular and
  // head linear velocity (world frame, model units) from the previous step's poses.
  void poses() {
    const Pose self_prev = self_pose_, head_prev = head_pose_;
    self_pose_ = pose_of(self_);
    head_pose_ = pose_of(head_);
    rostrum_pose_ = rostrum_ ? pose_of(rostrum_) : head_pose_;
    abdomen_pose_ = pose_of(abdomen_);
    const double dt = timestep_ms_ * 1e-3;
    omega_world_ = {0.0, 0.0, 0.0};
    head_velocity_ = {0.0, 0.0, 0.0};
    if (!started_ || dt <= 0.0)
      return;
    // dR = R_now R_prev^T; its rotation vector over dt is the world angular velocity
    double d[9];
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        double v = 0.0;
        for (int k = 0; k < 3; ++k)
          v += self_pose_.r[3 * i + k] * self_prev.r[3 * j + k];
        d[3 * i + j] = v;
      }
    const double ax[3] = {d[7] - d[5], d[2] - d[6], d[3] - d[1]};
    const double c = std::clamp(0.5 * (d[0] + d[4] + d[8] - 1.0), -1.0, 1.0);
    const double th = std::acos(c), sn = std::sin(th);
    const double k = sn > 1e-9 ? th / (2.0 * sn) : 0.5;
    for (int i = 0; i < 3; ++i) {
      omega_world_[static_cast<std::size_t>(i)] = k * ax[i] / dt;
      head_velocity_[static_cast<std::size_t>(i)] = (head_pose_.p[i] - head_prev.p[i]) / dt;
    }
  }

  webots::Node *add_part(const std::string &def, Part part, int leg = -1, int index = 0) {
    webots::Node *n = self_->getFromProtoDef(def);
    if (!n) {
      missing_.push_back(def);
      return nullptr;
    }
    // keyed by node: getId() is refused for a PROTO's internal nodes; contact ids are
    // resolved to these nodes with getFromId (part_of)
    parts_[n] = {part, leg, index};
    return n;
  }

  // Every Solid/Robot with a substance table or odour source in the scene tree.
  void scan_world() {
    surfaces_.clear();
    odours_.clear();
    wet_.clear();
    part_ids_.clear();
    webots::Node *root = robot_.getRoot();
    if (!root)
      return;
    webots::Field *children = root->getField("children");
    root_children_ = children ? children->getCount() : 0;
    walk(children, 0);
  }

  void walk(webots::Field *children, int depth) {
    if (!children || depth > 8)
      return;
    const int n = children->getCount();
    for (int i = 0; i < n; ++i) {
      webots::Node *node = children->getMFNode(i);
      if (!node)
        continue;
      if (node == self_)
        continue;  // the own cuticle is not tasted (no self-collision)
      const std::string base = node->getBaseTypeName();
      const bool solid = base == "Solid" || base == "Robot";
      webots::Field *desc = solid ? node->getField("description") : nullptr;
      if (desc && desc->getType() == webots::Field::SF_STRING) {
        const std::string d = desc->getSFString();
        std::vector<std::string> unknown;
        const SubstanceTable t = parse_substances(d, &unknown);
        const bool robot = base == "Robot";
        const OdourTable o = parse_odours(d, &unknown);
        if (!unknown.empty() && reported_.insert(node).second) {
          std::cerr << "[fly_senses] surface '" << node->getTypeName() << "' (id "
                    << node->getId() << "): ignored in its description:";
          for (const auto &u : unknown)
            std::cerr << " " << u;
          std::cerr << std::endl;
        }
        if (t.c[kWater] >= 0.5 || o.any)
          node->enablePoseTracking(timestep_ms_);
        if (t.any) {
          node->enableContactPointsTracking(timestep_ms_, robot);
          surfaces_.push_back({node, robot, t});
          if (t.c[kWater] >= 0.5)
            wet_.push_back(node);
        }
        if (o.any)
          odours_.push_back({node, o});
      }
      const bool group = solid || base == "Group" || base == "Transform" || base == "Pose";
      if (group && !node->isProto())
        walk(node->getField("children"), depth + 1);
    }
  }

  void contacts(const FlyBioBody &body) {
    for (int lobe = 0; lobe < 2; ++lobe)
      in_.lobe_contact[static_cast<std::size_t>(lobe)] = body.labellum_contact(lobe);
    int count = 0;
    const webots::ContactPoint *cps = self_->getContactPoints(true, &count);
    if (!cps || count <= 0)
      return;
    // surface contact lists, fetched once per step
    surface_points_.resize(surfaces_.size());
    for (std::size_t s = 0; s < surfaces_.size(); ++s) {
      int n = 0;
      const webots::ContactPoint *sp =
          surfaces_[s].node->getContactPoints(surfaces_[s].descendants, &n);
      surface_points_[s].assign(sp, sp + std::max(0, n));
    }
    const double *rt = self_pose_.r, *pt = self_pose_.p;
    for (int c = 0; c < count; ++c) {
      const auto &cp = cps[c];
      const SubstanceTable *touched = surface_at(cp.point);
      if (cp.node_id == self_id_) {
        in_.thorax_contact[local_y(rt, pt, cp.point) < 0.0 ? 1 : 0] = true;
        continue;
      }
      const PartRef *part = part_of(cp.node_id);
      if (!part)
        continue;
      const PartRef &ref = *part;
      switch (ref.part) {
        case Part::leg: {
          const auto leg = static_cast<std::size_t>(ref.leg);
          in_.leg_contact[leg][static_cast<std::size_t>(ref.index)] = true;
          if (ref.index == kTarsus1 && touched)
            in_.leg_substance[leg][0] = touched;
          if (ref.index == kTarsusDistal && touched)
            in_.leg_substance[leg][1] = touched;
          break;
        }
        case Part::head: {
          // real mm
          const double y = local_y(head_pose_.r, head_pose_.p, cp.point) / kBodyScale * 1e3;
          const std::size_t side = y < 0.0 ? 1 : 0;
          // the compound eyes cover the head's sides beyond about 0.25 mm (female) from the
          // midline
          if (std::abs(y) > 0.25 * sense_body(male_).length_ratio)
            in_.eye_contact[side] = true;
          else
            in_.head_contact[side] = true;
          break;
        }
        case Part::rostrum:
        case Part::haustellum:
          in_.haustellum_contact = true;
          break;
        case Part::lobe: {
          const auto lobe = static_cast<std::size_t>(ref.index);
          in_.lobe_contact[lobe] = true;
          if (touched)
            in_.lobe_substance[lobe] = touched;
          break;
        }
        case Part::abdomen: {
          const double *ra = abdomen_pose_.r, *pa = abdomen_pose_.p;
          const double d[3] = {cp.point[0] - pa[0], cp.point[1] - pa[1], cp.point[2] - pa[2]};
          double local[3];
          to_local(ra, d, local);
          if (terminalia_point(local, male_))  // the tip of this sex's abdomen
            in_.terminalia_contact = true;
          else
            in_.abdomen_contact[local_y(rt, pt, cp.point) < 0.0 ? 1 : 0] = true;
          break;
        }
      }
    }
  }

  // The body part a contact's solid belongs to (nullptr: not a sensing part), cached per id.
  const PartRef *part_of(int id) {
    const auto hit = part_ids_.find(id);
    if (hit != part_ids_.end())
      return hit->second;
    const auto it = parts_.find(robot_.getFromId(id));
    const PartRef *ref = it == parts_.end() ? nullptr : &it->second;
    part_ids_.emplace(id, ref);
    return ref;
  }

  // y of a world point in a node's frame (Webots orientation: world = R * local, row-major).
  static double local_y(const double *r, const double *t, const double *p) {
    const double d[3] = {p[0] - t[0], p[1] - t[1], p[2] - t[2]};
    return r[1] * d[0] + r[4] * d[1] + r[7] * d[2];
  }
  static void to_local(const double *r, const double *v, double *out) {
    for (int i = 0; i < 3; ++i)
      out[i] = r[0 * 3 + i] * v[0] + r[1 * 3 + i] * v[1] + r[2 * 3 + i] * v[2];
  }

  const SubstanceTable *surface_at(const double *p) const {
    // both lists hold the same ODE contact positions; 1 um model tolerance
    for (std::size_t s = 0; s < surfaces_.size(); ++s)
      for (const auto &q : surface_points_[s]) {
        const double dx = q.point[0] - p[0], dy = q.point[1] - p[1], dz = q.point[2] - p[2];
        if (dx * dx + dy * dy + dz * dz < 1e-12)
          return &surfaces_[s].table;
      }
    return nullptr;
  }

  void motion() {
    const double stretch = time_stretch();
    double w[3];
    to_local(self_pose_.r, omega_world_.data(), w);
    for (int i = 0; i < 3; ++i)
      in_.omega_body[static_cast<std::size_t>(i)] = w[i] * stretch;  // real rad/s
    if (!head_)
      return;
    const double *rh = head_pose_.r;
    const double down[3] = {0.0, 0.0, -1.0};
    double g[3];
    to_local(rh, down, g);
    double a[3];
    to_local(rh, head_velocity_.data(), a);
    for (int i = 0; i < 3; ++i) {
      in_.gravity_head[static_cast<std::size_t>(i)] = g[i];
      in_.air_head[static_cast<std::size_t>(i)] = -a[i] / stretch;  // real m/s, still air
    }
  }

  void flight(const FlyBioBody &body) {
    const auto &wings = body.wings();
    in_.beating = wings.flying();
    in_.wing_power = std::clamp(wings.power(), 0.0, 1.0);
    const double weight = body_weight_model_n(male_);
    const double amp = wings.hover().amplitude_deg * kSensePi / 180.0;
    for (int side = 0; side < 2; ++side) {
      const WingEnvelope env = wings.envelope(side == 1);
      if (env.powered && env.frequency_hz > 0.0)
        in_.wingbeat_hz = env.frequency_hz;
      in_.wing_amplitude[static_cast<std::size_t>(side)] =
          env.powered ? (env.ventral_rad + env.dorsal_rad) / std::max(1e-6, amp) : 0.0;
      const auto &f = side == 0 ? body.left_force().force : body.right_force().force;
      in_.wing_load_bw[static_cast<std::size_t>(side)] =
          std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]) / weight;
    }
  }

  // Odour at the antennae (funiculi) and maxillary palps; humidity near wet surfaces.
  void chemistry_fields() {
    in_.humidity = {config_.ambient_rh, config_.ambient_rh};
    if (!head_ || (odours_.empty() && wet_.empty()))
      return;
    const double *rh = head_pose_.r, *ph = head_pose_.p;
    // funiculus in the head frame (NeuroMechFly rigging, real mm; the female's, scaled)
    const double lr = sense_body(male_).length_ratio;
    const double ant[3] = {0.48 * lr, 0.09 * lr, 0.04 * lr};
    std::array<std::array<double, 3>, 2> antenna{}, palp{};
    for (int side = 0; side < 2; ++side) {
      const double local[3] = {ant[0], side == 0 ? ant[1] : -ant[1], ant[2]};
      for (int i = 0; i < 3; ++i) {
        double w = 0.0;
        for (int j = 0; j < 3; ++j)
          w += rh[i * 3 + j] * local[j] * kBodyScale * 1e-3;
        antenna[static_cast<std::size_t>(side)][static_cast<std::size_t>(i)] = ph[i] + w;
      }
      const double *pr = rostrum_pose_.p;
      for (int i = 0; i < 3; ++i)
        palp[static_cast<std::size_t>(side)][static_cast<std::size_t>(i)] =
            pr[i] + (side == 0 ? 1.0 : -1.0) * rh[i * 3 + 1] * 0.08 * lr * kBodyScale * 1e-3;
    }
    auto real_mm = [](const std::array<double, 3> &a, const double *b) {
      const double dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
      return std::sqrt(dx * dx + dy * dy + dz * dz) / kBodyScale * 1e3;
    };
    for (const auto &src : odours_) {
      const Pose src_pose = pose_of(src.node);
      const double *ps = src_pose.p;
      for (int side = 0; side < 2; ++side) {
        const double ra = std::max(1.0, real_mm(antenna[static_cast<std::size_t>(side)], ps));
        const double rp = std::max(1.0, real_mm(palp[static_cast<std::size_t>(side)], ps));
        for (int o = 0; o < kOdourCount; ++o) {
          in_.antenna_odour[static_cast<std::size_t>(side)].c[static_cast<std::size_t>(o)] +=
              src.table.c[static_cast<std::size_t>(o)] / ra;
          in_.palp_odour[static_cast<std::size_t>(side)].c[static_cast<std::size_t>(o)] +=
              src.table.c[static_cast<std::size_t>(o)] / rp;
        }
        in_.antenna_odour[static_cast<std::size_t>(side)].any = true;
        in_.palp_odour[static_cast<std::size_t>(side)].any = true;
      }
    }
    for (webots::Node *w : wet_) {
      const Pose wet_pose = pose_of(w);
      const double *ps = wet_pose.p;
      for (int side = 0; side < 2; ++side) {
        const double r = std::max(0.5, real_mm(antenna[static_cast<std::size_t>(side)], ps));
        auto &h = in_.humidity[static_cast<std::size_t>(side)];
        h = std::min(1.0, h + (1.0 - config_.ambient_rh) * 0.5 / r);
      }
    }
  }

  // Cibarial pump drive: the MN11/MN12 activations (fly_proboscis.hpp exposes them).
  static double pump(const FlyBioBody &body) {
    const auto &prob = body.proboscis();
    double a = 0.0;
    for (const auto &unit : prob.units()) {
      if (unit.cls < 0)
        continue;
      const std::string name = kProboscisMuscles[static_cast<std::size_t>(unit.cls)].name;
      if (name == "MN11D" || name == "MN11V" || name == "MN12D" || name == "MN12V")
        a = std::max(a, prob.activation(static_cast<std::size_t>(unit.output)));
    }
    return a;
  }

  void setup_eyes() {
    for (int e = 0; e < kEyeCameraCount && e < 2; ++e) {
      eye_cam_[e] = dynamic_cast<webots::Camera *>(robot_.getDevice(kEyeCameras[e].name));
      if (!eye_cam_[e]) {
        missing_.push_back(kEyeCameras[e].name);
        continue;
      }
      eye_cam_[e]->enable(std::max(timestep_ms_, config_.eye_period_ms));
      webots::Node *cam_node = self_->getFromProtoDef(kEyeCameras[e].def);
      if (cam_node)
        for (int h = 0; h < kEyeHiddenCount; ++h)
          if (webots::Node *n = self_->getFromProtoDef(kEyeHidden[h]))
            n->setVisibility(cam_node, false);
      build_pool(e);
    }
  }

  // Gaussian acceptance of each ommatidium over the camera pixels (planar projection).
  void build_pool(int e) {
    auto *cam = eye_cam_[e];
    const int w = cam->getWidth(), h = cam->getHeight();
    const double f = 0.5 * w / std::tan(0.5 * cam->getFov());
    const double sigma = kOmmatidiumAcceptanceFwhmDeg * kDegToRad / 2.3548;
    auto &pool = pool_[e];
    pool.start.assign(kOmmatidiumCount + 1, 0);
    pool.pixel.clear();
    pool.weight.clear();
    for (int i = 0; i < kOmmatidiumCount; ++i) {
      pool.start[static_cast<std::size_t>(i)] = static_cast<int>(pool.pixel.size());
      const double *d = kOmmatidia[i].dir;
      if (d[0] <= 1e-6)
        continue;
      const double u = 0.5 * w - f * d[1] / d[0], v = 0.5 * h - f * d[2] / d[0];
      const double off = std::acos(std::clamp(d[0], -1.0, 1.0));
      const int rad = std::clamp(
          static_cast<int>(std::ceil(f * 2.5 * sigma / std::pow(std::cos(off), 2.0))) + 1, 1, 60);
      double total = 0.0;
      const std::size_t first = pool.pixel.size();
      for (int py = static_cast<int>(v) - rad; py <= static_cast<int>(v) + rad; ++py)
        for (int px = static_cast<int>(u) - rad; px <= static_cast<int>(u) + rad; ++px) {
          if (px < 0 || py < 0 || px >= w || py >= h)
            continue;
          double pd[3] = {1.0, (0.5 * w - (px + 0.5)) / f, (0.5 * h - (py + 0.5)) / f};
          const double n = std::sqrt(pd[0] * pd[0] + pd[1] * pd[1] + pd[2] * pd[2]);
          const double c = (pd[0] * d[0] + pd[1] * d[1] + pd[2] * d[2]) / n;
          const double th = std::acos(std::clamp(c, -1.0, 1.0));
          if (th > 2.5 * sigma)
            continue;
          const double wgt = std::exp(-0.5 * th * th / (sigma * sigma));
          pool.pixel.push_back(py * w + px);
          pool.weight.push_back(static_cast<float>(wgt));
          total += wgt;
        }
      if (total <= 0.0) {  // the axis falls between pixels: take the nearest one
        const int px = std::clamp(static_cast<int>(u), 0, w - 1),
                  py = std::clamp(static_cast<int>(v), 0, h - 1);
        pool.pixel.push_back(py * w + px);
        pool.weight.push_back(1.0f);
        total = 1.0;
      }
      for (std::size_t k = first; k < pool.weight.size(); ++k)
        pool.weight[k] = static_cast<float>(pool.weight[k] / total);
    }
    pool.start[kOmmatidiumCount] = static_cast<int>(pool.pixel.size());
  }

  void eyes() {
    const int period = std::max(timestep_ms_, config_.eye_period_ms);
    eye_clock_ms_ += timestep_ms_;
    if (eye_clock_ms_ < period)
      return;
    eye_clock_ms_ = 0;
    bool any = false;
    for (int e = 0; e < 2; ++e) {
      if (!eye_cam_[e])
        continue;
      const unsigned char *img = eye_cam_[e]->getImage();
      if (!img)
        continue;
      const auto &pool = pool_[e];
      for (int i = 0; i < kOmmatidiumCount; ++i) {
        float r = 0.0f, g = 0.0f, b = 0.0f;
        const std::size_t oi = static_cast<std::size_t>(i);
        for (int k = pool.start[oi]; k < pool.start[oi + 1]; ++k) {
          const unsigned char *px = img + 4 * pool.pixel[static_cast<std::size_t>(k)];  // BGRA
          const float wgt = pool.weight[static_cast<std::size_t>(k)];
          b += wgt * linear_[px[0]];
          g += wgt * linear_[px[1]];
          r += wgt * linear_[px[2]];
        }
        rgb_[e][static_cast<std::size_t>(3 * i)] = r;
        rgb_[e][static_cast<std::size_t>(3 * i + 1)] = g;
        rgb_[e][static_cast<std::size_t>(3 * i + 2)] = b;
      }
      in_.eye_rgb[static_cast<std::size_t>(e)] = rgb_[e].data();
      any = true;
    }
    in_.eye_frame = any;
  }

  struct Pool {
    std::vector<int> start;
    std::vector<int> pixel;
    std::vector<float> weight;
  };

  webots::Supervisor &robot_;
  int timestep_ms_;
  FlySensesIoConfig config_;
  webots::Node *self_ = nullptr;
  bool male_ = false;
  int self_id_ = -1;
  int root_children_ = 0;
  int rescan_clock_ = 0;
  std::set<const webots::Node *> reported_;
  webots::Node *head_ = nullptr;
  webots::Node *rostrum_ = nullptr;
  webots::Node *abdomen_ = nullptr;
  Pose self_pose_, head_pose_, rostrum_pose_, abdomen_pose_;
  std::array<double, 3> omega_world_{}, head_velocity_{};
  std::unordered_map<const webots::Node *, PartRef> parts_;
  std::unordered_map<int, const PartRef *> part_ids_;
  std::vector<Surface> surfaces_;
  std::vector<std::vector<webots::ContactPoint>> surface_points_;
  std::vector<OdourSource> odours_;
  std::vector<webots::Node *> wet_;
  webots::PositionSensor *tata_[kTarsalJointCount] = {};
  double tata_prev_[kTarsalJointCount] = {};
  bool started_ = false;
  std::vector<double> qdot_real_;
  webots::Camera *eye_cam_[2] = {};
  Pool pool_[2];
  std::array<std::vector<float>, 2> rgb_;
  float linear_[256] = {};
  int eye_clock_ms_ = 0;
  std::vector<std::string> missing_;
  FlySenseInput in_;
};

}  // namespace nm_webots::fly
