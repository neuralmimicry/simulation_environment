// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
//
// Muscle probe for the DrosophilaMelanogaster body (ExecPlan M2). No network: a scripted
// output vector drives the same muscle layer the fleet controller uses (fly_body_io.hpp).
//
// mode=probe (default): stimulate each motor neuron of fly_data/mn_joint_map.csv alone and
//   record every joint, as in single-MN stimulation of a tethered fly. Use it with the
//   tethered PROTO variant (drosophila-body --proto-only --tethered: thorax fixed in the
//   world) and NM_FLY_AERO=0. One silent slot first measures the noise floor. Prints one
//   MNPROBE_JSON line per slot.
// mode=cost: cycle scripted excitation through all MNs on the free-standing body (aero
//   on, power silent) so the muscle layer runs every step, for the physics cost probe.
// mode=contact (M1c): labellum contact test. Rest (silent), then the proboscis extended by
//   its own MNs (MN9, MN4 and MN6 of both sides, every MN of each class), then the lobes
//   opened (MN7), then silent again; counts the steps on which each labellar TouchSensor
//   reports contact and prints one CONTACT_JSON line. Run it with and without a surface
//   under the head.
//
// controllerArgs: mode=probe|cost|contact  set=csv|proboscis  warm_s=5  on_s=3  off_s=6
//   level=1
//   set=proboscis  probe mode over the proboscis MN classes (labels MN:<class>:<L|R>, one
//                  MN each) instead of the mn_joint_map.csv leg MNs
//   only=<slot>  probe one MN (slot = CSV row; -1 = the silent slot)
//   trace=1      print joint angles while warming and the stimulated leg while ON
//   ramp=0.2     cost mode: common slow excitation ramp (ramp=0 level=0: silent body)
// The M2 results used warm_s=8 on_s=3 off_s=12 (recovery to < 2 % before the next slot).
#include <webots/Node.hpp>
#include <webots/PositionSensor.hpp>
#include <webots/Supervisor.hpp>

#include "fly_body_io.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace nm_webots::fly;

namespace {

std::map<std::string, std::string> parse_args(int argc, char **argv) {
  std::map<std::string, std::string> out;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const auto eq = a.find('=');
    if (eq != std::string::npos)
      out[a.substr(0, eq)] = a.substr(eq + 1);
  }
  return out;
}

double arg(const std::map<std::string, std::string> &args, const char *key, double fallback) {
  const auto it = args.find(key);
  return it == args.end() ? fallback : std::stod(it->second);
}

struct Anatomy {
  webots::Node *coxa, *femur, *tibia, *tarsus;
};

using V = std::array<double, 3>;

V to_robot(webots::Node *self, const double *world) {
  const double *p = self->getPosition();
  const double *r = self->getOrientation();
  const V d{world[0] - p[0], world[1] - p[1], world[2] - p[2]};
  return {r[0] * d[0] + r[3] * d[1] + r[6] * d[2], r[1] * d[0] + r[4] * d[1] + r[7] * d[2],
          r[2] * d[0] + r[5] * d[1] + r[8] * d[2]};
}

double interior(V prox, V joint, V dist) {
  V a{prox[0] - joint[0], prox[1] - joint[1], prox[2] - joint[2]};
  V b{dist[0] - joint[0], dist[1] - joint[1], dist[2] - joint[2]};
  const double na = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  const double nb = std::sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
  const double c = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / std::max(1e-15, na * nb);
  return std::acos(std::clamp(c, -1.0, 1.0));
}

struct LegShape {
  V tip;        // coxa distal end (femur origin), robot frame
  double ctr;   // coxa-trochanter interior angle
  double fti;   // femur-tibia interior angle
};

LegShape leg_shape(webots::Node *self, const Anatomy &a) {
  const V c = to_robot(self, a.coxa->getPosition());
  const V f = to_robot(self, a.femur->getPosition());
  const V t = to_robot(self, a.tibia->getPosition());
  const V s = to_robot(self, a.tarsus->getPosition());
  return {f, interior(c, f, t), interior(f, t, s)};
}

}  // namespace

int main(int argc, char **argv) {
  webots::Supervisor robot;
  const int timestep = static_cast<int>(robot.getBasicTimeStep());
  const auto args = parse_args(argc, argv);
  const std::string mode = args.count("mode") ? args.at("mode") : "probe";
  const double warm_s = arg(args, "warm_s", 5.0);
  const double on_s = arg(args, "on_s", 3.0);
  const double off_s = arg(args, "off_s", 6.0);
  const double level = arg(args, "level", 1.0);

  FlyBioBody body(robot, timestep);
  if (!body.ready()) {
    std::cerr << "probe: body incomplete" << std::endl;
    return 1;
  }
  const std::string set = args.count("set") ? args.at("set") : "csv";
  std::vector<std::string> labels;
  if (mode == "contact") {
    for (const char *cls : {"MN9", "MN4", "MN6", "MN7"})
      for (const auto &e : kProboscisEffects)
        if (std::string(e.name) == cls)
          for (int n = 0; n < e.mns_per_side; ++n)
            for (const char *side : {"L", "R"})
              labels.push_back(std::string("MN:") + cls + ":" + side);
  } else if (set == "proboscis") {
    for (const auto &e : kProboscisEffects)
      for (const char *side : {"L", "R"})
        labels.push_back(std::string("MN:") + e.name + ":" + side);
    for (const char *cls : {"MN5", "MN12D"})  // pump classes: no joint
      for (const char *side : {"L", "R"})
        labels.push_back(std::string("MN:") + cls + ":" + side);
  } else {
    for (int row = 0; row < kMnCsvRows; ++row)
      labels.push_back(kMnCsv[row].actuator);
  }
  const FlyMotorMap map = FlyMotorMap::from_labels(labels);
  body.configure(map);
  webots::Node *self = robot.getSelf();
  std::map<Leg, Anatomy> anatomy;
  for (int l = 0; l < 6; ++l) {
    std::string p = kLegPrefix[l];
    for (auto &ch : p)
      ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    anatomy[static_cast<Leg>(l)] = {self->getFromProtoDef(p + "_COXA"),
                                     self->getFromProtoDef(p + "_FEMUR"),
                                     self->getFromProtoDef(p + "_TIBIA"),
                                     self->getFromProtoDef(p + "_TARSUS1")};
  }
  std::vector<webots::PositionSensor *> tata;
  std::vector<std::string> tata_names;
  for (int l = 0; l < 6; ++l) {
    const std::string n = std::string(kLegPrefix[l]) + "_tata_sensor";
    auto *s = dynamic_cast<webots::PositionSensor *>(robot.getDevice(n));
    if (s) {
      s->enable(timestep);
      tata.push_back(s);
      tata_names.push_back(n);
    }
  }
  std::cout << "MNPROBE_INFO {\"mode\":\"" << mode << "\",\"mns\":" << map.outputs.size()
            << ",\"leg_units\":" << body.legs().units()
            << ",\"proboscis_units\":" << body.proboscis().units().size()
            << ",\"wing_channels\":" << body.wings().channels()
            << ",\"aero\":" << (body.aero() ? "true" : "false") << "}" << std::endl;

  std::vector<double> excitation(map.outputs.size(), 0.0);
  const double dt = timestep * 1e-3;
  if (mode == "contact") {
    webots::Node *lobe[2] = {self->getFromProtoDef("LABELLUM_L"),
                             self->getFromProtoDef("LABELLUM_R")};
    const double rest_s = arg(args, "rest_s", 3.0);
    const double open_s = arg(args, "open_s", 1.5);
    double t = 0.0;
    while (t < warm_s && robot.step(timestep) != -1) {
      t += dt;
      body.step(excitation);
    }
    std::ostringstream js;
    js.precision(6);
    js << "CONTACT_JSON {\"levels\":" << level;
    // phases: rest, extend (MN9/MN4/MN6), open (+MN7), release (silent)
    const char *phase_names[4] = {"rest", "extend", "open", "release"};
    const double phase_s[4] = {rest_s, on_s, open_s, off_s};
    for (int ph = 0; ph < 4; ++ph) {
      for (std::size_t o = 0; o < labels.size(); ++o) {
        const bool mn7 = labels[o].find(":MN7:") != std::string::npos;
        excitation[o] = (ph == 1 && !mn7) || ph == 2 ? level : 0.0;
      }
      int steps = 0, contact[2] = {0, 0}, last_contact[2] = {0, 0};
      double first = -1.0, zmin = 1e9;
      double s = 0.0;
      while (s < phase_s[ph] && robot.step(timestep) != -1) {
        s += dt;
        body.step(excitation);
        ++steps;
        for (int k = 0; k < 2; ++k) {
          if (body.labellum_contact(k)) {
            ++contact[k];
            if (s > phase_s[ph] - 0.5)
              ++last_contact[k];
            if (first < 0.0)
              first = s;
          }
          if (lobe[k])
            zmin = std::min(zmin, lobe[k]->getPosition()[2]);
        }
      }
      const auto q = [&](const char *m) { return body.q()[static_cast<std::size_t>(dof_index(m))]; };
      js << ",\"" << phase_names[ph] << "\":{\"s\":" << phase_s[ph] << ",\"steps\":" << steps
         << ",\"contact_steps\":[" << contact[0] << "," << contact[1]
         << "],\"contact_steps_last_0_5s\":[" << last_contact[0] << "," << last_contact[1]
         << "],\"first_contact_s\":" << first
         << ",\"lobe_origin_min_z_real_mm\":" << zmin * 1e3 / kBodyScale
         << ",\"q_end\":{\"rostrum\":" << q("rostrum_pitch") << ",\"haustellum\":"
         << q("haustellum_pitch") << ",\"labellum\":" << q("labellum_pitch")
         << ",\"lobe_l\":" << q("labellum_l_open") << ",\"lobe_r\":" << q("labellum_r_open")
         << "}}";
    }
    js << "}";
    std::cout << js.str() << std::endl;
    robot.simulationQuit(0);
    robot.step(timestep);
    return 0;
  }
  if (mode == "cost") {
    // one MN after another, 0.5 s each, plus a slow common ramp (ramp=0 and level=0 give
    // the silent body: passive torque-mode cost)
    const double ramp = arg(args, "ramp", 0.2);
    double t = 0.0;
    while (robot.step(timestep) != -1) {
      t += dt;
      std::fill(excitation.begin(), excitation.end(), 0.0);
      const auto slot = static_cast<std::size_t>(t / 0.5) % excitation.size();
      excitation[slot] = level;
      for (auto &e : excitation)
        e = std::max(e, ramp * (0.5 + 0.5 * std::sin(t)));
      body.step(excitation);
    }
    return 0;
  }

  // probe: slot -1 is the silent noise slot, then each MN alone
  const int n_dof = kDofCount;
  const int n_all = n_dof + static_cast<int>(tata.size());
  auto read_all = [&](std::vector<double> &out) {
    out.assign(static_cast<std::size_t>(n_all), 0.0);
    for (int i = 0; i < n_dof; ++i)
      out[static_cast<std::size_t>(i)] = body.q()[static_cast<std::size_t>(i)];
    for (std::size_t k = 0; k < tata.size(); ++k)
      out[static_cast<std::size_t>(n_dof) + k] = tata[k]->getValue();
  };
  auto name_of = [&](int i) {
    return i < n_dof ? std::string(kDofs[i].motor)
                     : tata_names[static_cast<std::size_t>(i - n_dof)];
  };
  double t = 0.0;
  std::vector<double> q;
  // warm: settle the passive tethered pose (trace=1 prints joint angles every 0.1 s)
  const bool trace = arg(args, "trace", 0.0) > 0.0;
  int tick = 0;
  while (t < warm_s && robot.step(timestep) != -1) {
    t += dt;
    body.step(excitation);
    if (trace && (++tick % 12) == 0) {
      std::cout << "TRACE " << robot.getTime();
      for (const char *n : {"lf_thc_yaw", "lf_thc_pitch", "lf_thc_roll", "lf_ctr_pitch",
                            "lf_ctr_roll", "lf_fti", "lf_tita", "lh_ctr_roll", "lh_fti"})
        std::cout << " " << n << "=" << body.q()[static_cast<std::size_t>(dof_index(n))];
      std::cout << std::endl;
    }
  }
  // only=<slot> probes one MN (debugging); trace=1 also prints its leg during the ON window
  const int only = static_cast<int>(arg(args, "only", -2.0));
  for (int slot = -1; slot < static_cast<int>(map.outputs.size()); ++slot) {
    if (only >= -1 && slot != only)
      continue;
    // baseline: last 0.5 s before stimulation
    std::vector<double> base(static_cast<std::size_t>(n_all), 0.0), peak(base), end(base),
        after(base);
    std::map<Leg, LegShape> shape0, shape1;
    int nb = 0, ne = 0, na = 0;
    double s = 0.0;
    while (s < 0.5 && robot.step(timestep) != -1) {
      s += dt;
      body.step(excitation);
      read_all(q);
      for (int i = 0; i < n_all; ++i)
        base[static_cast<std::size_t>(i)] += q[static_cast<std::size_t>(i)];
      ++nb;
    }
    for (auto &b : base)
      b /= std::max(1, nb);
    for (auto &[leg, a] : anatomy)
      shape0[leg] = leg_shape(self, a);
    if (slot >= 0)
      excitation[static_cast<std::size_t>(slot)] = level;
    s = 0.0;
    while (s < on_s && robot.step(timestep) != -1) {
      s += dt;
      body.step(excitation);
      read_all(q);
      if (trace && slot >= 0 && map.outputs[static_cast<std::size_t>(slot)].leg != Leg::count) {
        const std::string lp = kLegPrefix[static_cast<int>(map.outputs[static_cast<std::size_t>(slot)].leg)];
        std::cout << "TRACE_ON " << s;
        for (const char *j : {"_thc_yaw", "_thc_pitch", "_thc_roll", "_ctr_pitch", "_ctr_roll", "_fti"}) {
          const int i = dof_index(lp + j);
          std::cout << " " << lp << j << "=" << body.q()[static_cast<std::size_t>(i)] << "/"
                    << body.torque()[static_cast<std::size_t>(i)];
        }
        std::cout << std::endl;
      }
      for (int i = 0; i < n_all; ++i) {
        const double d = q[static_cast<std::size_t>(i)] - base[static_cast<std::size_t>(i)];
        if (std::fabs(d) > std::fabs(peak[static_cast<std::size_t>(i)]))
          peak[static_cast<std::size_t>(i)] = d;
        if (s > on_s - 0.5) {
          end[static_cast<std::size_t>(i)] += d;
          if (i == 0)
            ++ne;
        }
      }
    }
    for (auto &e : end)
      e /= std::max(1, ne);
    for (auto &[leg, a] : anatomy)
      shape1[leg] = leg_shape(self, a);
    double peak_force = 0.0;
    for (std::size_t u = 0; u < body.legs().units(); ++u)
      if (body.legs().unit(u).output == slot)
        peak_force = std::max(peak_force, body.legs().unit(u).reading.force_uN);
    if (slot >= 0)
      excitation[static_cast<std::size_t>(slot)] = 0.0;
    s = 0.0;
    while (s < off_s && robot.step(timestep) != -1) {
      s += dt;
      body.step(excitation);
      if (s > off_s - 0.5) {
        read_all(q);
        for (int i = 0; i < n_all; ++i)
          after[static_cast<std::size_t>(i)] +=
              q[static_cast<std::size_t>(i)] - base[static_cast<std::size_t>(i)];
        ++na;
      }
    }
    for (auto &x : after)
      x /= std::max(1, na);
    std::ostringstream js;
    js.precision(6);
    js << "MNPROBE_JSON {\"slot\":" << slot;
    if (slot >= 0) {
      const auto &spec = map.outputs[static_cast<std::size_t>(slot)];
      const std::string idx = set == "proboscis" ? labels[static_cast<std::size_t>(slot)]
                                                 : std::string(kMnCsv[slot].idx);
      js << ",\"idx\":\"" << idx << "\",\"cell_type\":\"" << spec.cell_type
         << "\",\"side\":\"" << spec.side << "\",\"effector\":" << static_cast<int>(spec.effector)
         << ",\"leg\":\"" << (spec.leg != Leg::count ? kLegPrefix[static_cast<int>(spec.leg)] : "")
         << "\",\"action\":\"" << spec.action << "\",\"flags\":\"" << spec.flags
         << "\",\"peak_force_uN\":" << peak_force;
      if (spec.leg != Leg::count) {
        const auto &a = shape0[spec.leg];
        const auto &b = shape1[spec.leg];
        js << ",\"tip_delta_real_mm\":[" << (b.tip[0] - a.tip[0]) * 1e3 / kBodyScale << ","
           << (b.tip[1] - a.tip[1]) * 1e3 / kBodyScale << ","
           << (b.tip[2] - a.tip[2]) * 1e3 / kBodyScale << "],\"ctr_interior_delta\":"
           << b.ctr - a.ctr << ",\"fti_interior_delta\":" << b.fti - a.fti;
      }
      if (spec.effector == Effector::wing) {
        const bool right = spec.side == "right";
        const auto env = body.wings().envelope(right);
        js << ",\"wing_powered\":" << (env.powered ? "true" : "false")
           << ",\"activation\":" << body.wings().activation(right, spec.flight_class);
      }
    }
    js << ",\"joints\":{";
    for (int i = 0; i < n_all; ++i)
      js << (i ? "," : "") << "\"" << name_of(i) << "\":[" << end[static_cast<std::size_t>(i)]
         << "," << peak[static_cast<std::size_t>(i)] << "," << after[static_cast<std::size_t>(i)]
         << "]";
    js << "}}";
    std::cout << js.str() << std::endl;
  }
  std::cout << "MNPROBE_DONE {\"t\":" << robot.getTime() << ",\"torque_clamped_steps\":"
            << body.legs().clamped_steps() << ",\"proboscis_clamped_steps\":"
            << body.proboscis().clamped_steps() << "}" << std::endl;
  robot.simulationQuit(0);
  robot.step(timestep);
  return 0;
}
