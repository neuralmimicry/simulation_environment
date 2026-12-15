// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// Webots side of the DrosophilaMelanogaster muscle layer: finds the body's motors and
// joint sensors, runs the leg muscles (fly_muscles.hpp), the proboscis muscles
// (fly_proboscis.hpp) and the wings (fly_wings.hpp) every basic time step, applies the leg
// and proboscis torques with the motors in torque mode, poses the kinematic wing hinges and
// applies the cycle-averaged aerodynamic force at each hinge. It also reads the labellum
// contact sensors (bumper TouchSensors: binary contact; Webots measures force only on a
// TouchSensor fixed to its parent, never on a joint endPoint such as a lobe) for the
// sensory side.
//
// Used only for the DrosophilaMelanogaster PROTO (detect_bio_body). The legacy fly PROTOs
// keep FlyEffectors (neural_effectors.hpp) until the owner-gated fleet switch (M7).
// Environment:
//   NM_FLY_BODY=bio      treat the robot as the new body even under another PROTO name
//   NM_FLY_BODY=legacy   never use this path
//   NM_FLY_AERO=0        no aerodynamic force (tethered limb probes); default on (D2)

#include <webots/Motor.hpp>
#include <webots/Node.hpp>
#include <webots/PositionSensor.hpp>
#include <webots/Supervisor.hpp>
#include <webots/TouchSensor.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

#include "fly_proboscis.hpp"
#include "fly_wings.hpp"

namespace nm_webots::fly {

inline std::string env_text(const char *key) {
  const char *value = std::getenv(key);
  return value ? value : "";
}

inline bool detect_bio_body(webots::Supervisor &robot) {
  bool motors = true;
  for (const char *motor : {"lf_thc_yaw", "rh_fti", "lw_stroke", "rw_stroke", "neck_yaw"})
    motors = motors && dynamic_cast<webots::Motor *>(robot.getDevice(motor)) != nullptr;
  const webots::Node *self = robot.getSelf();
  return bio_body_selected(env_text("NM_FLY_BODY"), motors, self ? self->getTypeName() : "");
}

inline bool aero_enabled() { return aero_switch_on(env_text("NM_FLY_AERO")); }

class FlyBioBody {
 public:
  FlyBioBody(webots::Supervisor &robot, int timestep_ms)
      : timestep_ms_(timestep_ms),
        self_(robot.getSelf()),
        aero_(aero_enabled()),
        male_(self_ && fly_body_is_male(self_->getTypeName())) {
    wings_.set_sex(male_);
    motors_.assign(kDofCount, nullptr);
    sensors_.assign(kDofCount, nullptr);
    for (int i = 0; i < kDofCount; ++i) {
      motors_[i] = dynamic_cast<webots::Motor *>(robot.getDevice(kDofs[i].motor));
      sensors_[i] = dynamic_cast<webots::PositionSensor *>(
          robot.getDevice(std::string(kDofs[i].motor) + "_sensor"));
      if (sensors_[i])
        sensors_[i]->enable(timestep_ms);
      if (!motors_[i] || !sensors_[i])
        missing_.push_back(kDofs[i].motor);
    }
    for (int i = 0; i < kTouchSensorCount; ++i) {
      touch_[i] = dynamic_cast<webots::TouchSensor *>(robot.getDevice(kTouchSensors[i]));
      if (touch_[i])
        touch_[i]->enable(timestep_ms);
      else
        missing_.push_back(kTouchSensors[i]);
    }
    q_.assign(kDofCount, 0.0);
    q_prev_.assign(kDofCount, 0.0);
    qdot_.assign(kDofCount, 0.0);
    torque_.assign(kDofCount, 0.0);
  }

  bool ready() const { return missing_.empty(); }
  const std::vector<std::string> &missing() const { return missing_; }
  bool aero() const { return aero_; }
  void set_aero(bool on) { aero_ = on; }
  // The sex of the PROTO (DrosophilaMelanogasterMale): the per-sex muscle tables (D58).
  bool male() const { return male_; }

  void configure(const FlyMotorMap &map) {
    map_ = map;
    legs_.configure(map_, male_);
    proboscis_.configure(map_, male_);
    wings_.configure(map_);
  }
  const FlyMotorMap &map() const { return map_; }
  FlyLegMuscles &legs() { return legs_; }
  FlyWingMuscles &wings() { return wings_; }
  FlyProboscisMuscles &proboscis() { return proboscis_; }
  const FlyWingMuscles &wings() const { return wings_; }
  const FlyProboscisMuscles &proboscis() const { return proboscis_; }
  // Labellum contact (kTouchSensors order): true while the lobe's collider touches another
  // solid. Binary, no force (the sensor is a joint endPoint).
  bool labellum_contact(int lobe) const {
    if (lobe < 0 || lobe >= kTouchSensorCount || !touch_[lobe])
      return false;
    const double v = touch_[lobe]->getValue();
    return std::isfinite(v) && v > 0.5;
  }
  const std::vector<double> &q() const { return q_; }
  // Joint velocity (model rad/s) and the muscle torque applied (model N m), kDofs order.
  const std::vector<double> &qdot() const { return qdot_; }
  const std::vector<double> &torque() const { return torque_; }
  // Probes only: an external torque on one DOF (model N m), added to the muscles' torque
  // (deflects a joint as an experimenter's probe would). Never used by the fleet controller.
  void set_probe_torque(int dof, double tau) {
    if (probe_torque_.empty())
      probe_torque_.assign(kDofCount, 0.0);
    if (dof >= 0 && dof < kDofCount)
      probe_torque_[static_cast<std::size_t>(dof)] = tau;
  }
  // Probes only: clamp one DOF at an anatomical angle by the motor's position control (a
  // joint waxed in place, as for tip recordings); NaN releases it to torque mode.
  void set_probe_hold(int dof, double q) {
    if (probe_hold_.empty())
      probe_hold_.assign(kDofCount, std::nan(""));
    if (dof >= 0 && dof < kDofCount)
      probe_hold_[static_cast<std::size_t>(dof)] = q;
  }
  const WingForce &left_force() const { return force_[0]; }
  const WingForce &right_force() const { return force_[1]; }

  // One basic step: read joints, run the muscles on `excitation` (one value per network
  // output), apply torques, wing pose and aerodynamic force.
  void step(const std::vector<double> &excitation) {
    const double dt = timestep_ms_;
    for (int i = 0; i < kDofCount; ++i) {
      if (!sensors_[i])
        continue;
      const double v = sensors_[i]->getValue();
      q_[i] = std::isfinite(v) ? v + joint_zero(i) : kDofs[i].neutral_rad;  // anatomical
      qdot_[i] = started_ ? (q_[i] - q_prev_[i]) / (dt * 1e-3) : 0.0;
      q_prev_[i] = q_[i];
    }
    if (!started_) {
      // torque mode for every physical joint: no position hold for the new body
      for (int i = 0; i < kDofCount; ++i)
        if (motors_[i] && !kDofs[i].kinematic)
          motors_[i]->setTorque(0.0);
      started_ = true;
    }
    std::fill(torque_.begin(), torque_.end(), 0.0);
    legs_.step(excitation, q_.data(), qdot_.data(), dt, torque_.data());
    proboscis_.step(excitation, dt, torque_.data());
    for (int i = 0; i < kDofCount; ++i)
      if (motors_[i] && !kDofs[i].kinematic) {
        const std::size_t k = static_cast<std::size_t>(i);
        const double hold = probe_hold_.empty() ? std::nan("") : probe_hold_[k];
        if (std::isfinite(hold)) {
          // a joint pushed onto its soft stop can sit past the motor's range
          double target = hold - joint_zero(i);
          const double lo = motors_[i]->getMinPosition(), hi = motors_[i]->getMaxPosition();
          if (lo < hi)
            target = std::clamp(target, lo, hi);
          motors_[i]->setPosition(target);
          continue;
        }
        const double probe = probe_torque_.empty() ? 0.0 : probe_torque_[k];
        motors_[i]->setTorque(torque_[i] + probe);
      }
    wings_.step(excitation, dt);
    pose_wings();
    apply_aero();
  }

 private:
  void pose_wings() {
    const double t = wings_.phase();
    for (int side = 0; side < 2; ++side) {
      const bool right = side == 1;
      const std::string p = right ? "rw_" : "lw_";
      const int s = dof_index(p + "stroke"), d = dof_index(p + "deviation"),
                pitch = dof_index(p + "pitch");
      if (s < 0 || d < 0 || pitch < 0 || !motors_[s] || !motors_[d] || !motors_[pitch])
        continue;
      const WingEnvelope env = wings_.envelope(right);
      if (!env.powered) {  // folded over the abdomen at rest
        motors_[s]->setPosition(kDofs[s].neutral_rad - joint_zero(s));
        motors_[d]->setPosition(kDofs[d].neutral_rad - joint_zero(d));
        motors_[pitch]->setPosition(kDofs[pitch].neutral_rad - joint_zero(pitch));
        continue;
      }
      const WingPose pose = wing_pose(env, right, wings_.hover(), t);
      const auto clampd = [](int i, double v) {
        return std::clamp(v, kDofs[i].min_rad, kDofs[i].max_rad) - joint_zero(i);
      };
      motors_[s]->setPosition(clampd(s, pose.stroke));
      motors_[d]->setPosition(clampd(d, pose.deviation));
      motors_[pitch]->setPosition(clampd(pitch, pose.pitch_offset));
    }
  }

  void apply_aero() {
    force_[0] = WingForce{};
    force_[1] = WingForce{};
    if (!aero_ || !self_ || !wings_.flying())
      return;
    // body velocity in the robot frame (Webots: world = R * local, R row-major)
    const double *v = self_->getVelocity();
    const double *r = self_->getOrientation();
    BodyMotion body;
    for (int i = 0; i < 3; ++i) {
      body.velocity[i] = r[0 * 3 + i] * v[0] + r[1 * 3 + i] * v[1] + r[2 * 3 + i] * v[2];
      body.angular_velocity[i] = r[0 * 3 + i] * v[3] + r[1 * 3 + i] * v[4] + r[2 * 3 + i] * v[5];
    }
    for (int side = 0; side < 2; ++side) {
      const bool right = side == 1;
      const MotorBody &fly = motor_body(male_);
      force_[side] = wing_force(wings_.envelope(right), right, wings_.hover(), body, {}, 32, 4,
                                fly);
      const double *h = right ? fly.wing_hinge_right_real_mm : fly.wing_hinge_left_real_mm;
      const double offset[3] = {h[0] * kBodyScale * 1e-3, h[1] * kBodyScale * 1e-3,
                                h[2] * kBodyScale * 1e-3};
      self_->addForceWithOffset(force_[side].force.data(), offset, true);
      self_->addTorque(force_[side].moment.data(), true);
    }
  }

  int timestep_ms_;
  webots::Node *self_;
  bool aero_;
  bool male_;
  bool started_ = false;
  std::vector<webots::Motor *> motors_;
  std::vector<webots::PositionSensor *> sensors_;
  std::vector<std::string> missing_;
  std::vector<double> q_, q_prev_, qdot_, torque_, probe_torque_, probe_hold_;
  FlyMotorMap map_;
  FlyLegMuscles legs_;
  FlyProboscisMuscles proboscis_;
  FlyWingMuscles wings_;
  webots::TouchSensor *touch_[kTouchSensorCount] = {};
  WingForce force_[2];
};

}  // namespace nm_webots::fly
