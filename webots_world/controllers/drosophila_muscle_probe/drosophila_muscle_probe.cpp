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
// mode=senses (M3): the sense organs (fly_senses_io.hpp) read every channel of the
//   drosophila_senses_v1 table (the male rows too on the male body) while scripted stimuli
//   touch one organ at a time on the tethered body: a null control (two unstimulated
//   windows), a probe torque on single joints, a block raised under one foot (contact and
//   load), the same block wet (water agar), with sugar and with caffeine (each against
//   water), 7,11-HD under a fore foot, a block raised to the labellum until a lobe touches it
//   (water against dry, sugar against water), a light in the left visual field. Each
//   stimulus window is compared with the window before it; one SENSEPROBE_JSON line per
//   stimulus lists the channels that changed and whether all of them belong to the
//   stimulated organ. Use the tethered PROTO, NM_FLY_AERO=0 and a dark world (no lights, no
//   unlit white shapes) so the eyes see nothing but the light stimulus.
//   senses=1 in mode=cost runs the sense organs (all channels) every step as well; pd=1 in
//   mode=cost holds the pose by PD torque (muscles silent) as drosophila_hold_neutral mode=pd.
// controllerArgs: mode=probe|cost|contact|senses  set=csv|proboscis|labels  warm_s=5  on_s=3
//   off_s=6  level=1
//   set=proboscis  probe mode over the proboscis MN classes (labels MN:<class>:<L|R>, one
//                  MN each) instead of the mn_joint_map.csv leg MNs
//   set=labels     probe mode over a connectome network's own MN labels (M7, decoder
//                  drosophila_mn_muscles_v1): labels_file=<channel labels JSON> (its
//                  connectome_labels.output_nodes) and groups=<i+j+k>,<l>,... of output
//                  indices; each group (a muscle's MN pool, say) is stimulated together.
//                  Each MNPROBE_JSON line lists the group's labels, the joints its
//                  muscles act on ("allowed"; the decoder's own map), the largest muscle
//                  torque on those joints and on every other one, and the peak activation
//                  of a wing or proboscis MN, so the analysis can check that nothing else
//                  is driven or moves. In mode=cost, set=labels runs the whole network's
//                  muscle layer (the decoder) instead of the 21 CSV MNs.
//   only=<slot>  probe one MN (slot = CSV row; -1 = the silent slot)
//   trace=1      print joint angles while warming and the stimulated leg while ON
//   ramp=0.2     cost mode: common slow excitation ramp (ramp=0 level=0: silent body)
// The M2 results used warm_s=8 on_s=3 off_s=12 (recovery to < 2 % before the next slot).
#include <webots/Node.hpp>
#include <webots/PositionSensor.hpp>
#include <webots/Supervisor.hpp>

#include "fly_body_io.hpp"
#include "fly_senses_io.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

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

// "1+2+3,7,9+10" -> {{1,2,3},{7},{9,10}}
std::vector<std::vector<int>> parse_groups(const std::string &text) {
  std::vector<std::vector<int>> out;
  std::stringstream groups(text);
  std::string group;
  while (std::getline(groups, group, ',')) {
    std::vector<int> members;
    std::stringstream items(group);
    std::string item;
    while (std::getline(items, item, '+'))
      if (!item.empty())
        members.push_back(std::stoi(item));
    if (!members.empty())
      out.push_back(members);
  }
  return out;
}

// The joints (kDofs indices) an MN's muscles act on, from the decoder's map: its leg
// muscles' spans, its tarsal muscle, its proboscis class's joints and its wing's motors.
std::set<int> allowed_dofs(const FlyMotorMap &map, const FlyBioBody &body, int o) {
  const auto &spec = map.outputs[static_cast<std::size_t>(o)];
  std::set<int> out;
  for (int m : spec.muscles)
    for (int d = 0; d < kMuscles[m].dof_count; ++d)
      out.insert(dof_index(leg_dof(spec.leg, kMuscles[m].dofs[d].dof)));
  if (spec.direct_dof >= 0)
    out.insert(spec.direct_dof);
  for (const auto &unit : body.proboscis().units())
    if (unit.output == o)
      for (const auto &term : unit.terms)
        out.insert(term.dof);
  if (spec.effector == Effector::wing) {
    const std::string w = spec.side == "right" ? "rw_" : "lw_";
    for (const char *j : {"stroke", "deviation", "pitch"})
      out.insert(dof_index(w + j));
  }
  return out;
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

std::string join(const std::vector<std::string> &items) {
  std::string out;
  for (const auto &i : items)
    out += (out.empty() ? "" : ",") + i;
  return out;
}

// Channel label without its member index and class: the organ/site it belongs to.
std::string organ_site(const std::string &label) {
  // dros_s_<organ>_<site>_... -> first three tokens
  std::size_t n = 0, at = 0;
  while (n < 4 && (at = label.find('_', at + 1)) != std::string::npos)
    ++n;
  return at == std::string::npos ? label : label.substr(0, at);
}

struct SenseRig {
  webots::Supervisor &robot;
  FlyBioBody &body;
  FlySensesIo &io;
  FlySenses &senses;
  std::vector<double> &excitation;
  int timestep;
  // `each` (optional) runs after every step, for per-step tallies
  void run(double seconds, const std::function<void()> &each = {}) {
    double s = 0.0;
    while (s < seconds && robot.step(timestep) != -1) {
      s += timestep * 1e-3;
      body.step(excitation);
      io.step(body, senses);
      if (each)
        each();
    }
  }
  std::vector<std::uint64_t> window(double seconds, const std::function<void()> &each = {}) {
    const auto before = senses.counts();
    run(seconds, each);
    auto after = senses.counts();
    for (std::size_t i = 0; i < after.size(); ++i)
      after[i] -= before[i];
    return after;
  }
};

// Spawns a static block (a Solid with a substance table in its description) at `pos`.
webots::Node *spawn_block(webots::Supervisor &robot, const std::string &def, const V &pos,
                          const V &size, const std::string &description, bool emissive) {
  webots::Field *children = robot.getRoot()->getField("children");
  std::ostringstream n;
  n.precision(9);
  n << "DEF " << def << " Solid { translation " << pos[0] << " " << pos[1] << " " << pos[2]
    << " name \"" << def << "\" description \"" << description << "\" children [ Shape { "
    << "appearance PBRAppearance { baseColor 1 1 1 emissiveColor "
    << (emissive ? "1 1 1" : "0 0 0") << " } geometry Box { size " << size[0] << " "
    << size[1] << " " << size[2] << " } } ]";
  if (!emissive)
    n << " boundingObject Box { size " << size[0] << " " << size[1] << " " << size[2] << " }";
  n << " }";
  children->importMFNodeFromString(-1, n.str());
  return robot.getFromDef(def);
}

void move_block(webots::Node *block, const V &pos) {
  if (!block)
    return;
  const double p[3] = {pos[0], pos[1], pos[2]};
  block->getField("translation")->setSFVec3f(p);
}

// One stimulus: the channels whose counts changed between the window before and the window
// with the stimulus, and whether all of them start with one of `expect`.
void report(const FlySenses &senses, const std::string &name,
            const std::vector<std::uint64_t> &base, const std::vector<std::uint64_t> &test,
            const std::vector<std::string> &expect, const std::string &extra = "") {
  std::map<std::string, int> groups;
  int changed = 0, outside = 0;
  std::vector<std::string> stray, labels;
  std::uint64_t spikes_base = 0, spikes_test = 0;
  for (std::size_t i = 0; i < base.size(); ++i) {
    spikes_base += base[i];
    spikes_test += test[i];
    const double b = static_cast<double>(base[i]), t = static_cast<double>(test[i]);
    if (std::abs(t - b) <= std::max(3.0, 0.25 * b))
      continue;
    const std::string &l = senses.channels()[i].label;
    ++changed;
    ++groups[organ_site(l)];
    if (labels.size() < 40)
      labels.push_back(l);
    bool ok = false;
    for (const auto &e : expect)
      ok = ok || l.rfind(e, 0) == 0;
    if (!ok) {
      ++outside;
      if (stray.size() < 12)
        stray.push_back(l);
    }
  }
  std::ostringstream js;
  js << "SENSEPROBE_JSON {\"stimulus\":\"" << name << "\",\"changed\":" << changed
     << ",\"outside_expected\":" << outside << ",\"spikes_base\":" << spikes_base
     << ",\"spikes_stim\":" << spikes_test << ",\"expected\":[";
  for (std::size_t i = 0; i < expect.size(); ++i)
    js << (i ? "," : "") << "\"" << expect[i] << "\"";
  js << "],\"groups\":{";
  bool first = true;
  for (const auto &[g, n] : groups) {
    js << (first ? "" : ",") << "\"" << g << "\":" << n;
    first = false;
  }
  js << "},\"stray\":[";
  for (std::size_t i = 0; i < stray.size(); ++i)
    js << (i ? "," : "") << "\"" << stray[i] << "\"";
  js << "],\"changed_labels\":[";
  for (std::size_t i = 0; i < labels.size(); ++i)
    js << (i ? "," : "") << "\"" << labels[i] << "\"";
  js << "]" << extra << "}";
  std::cout << js.str() << std::endl;
}

// Mean of one DOF's angle over a window's steps is not kept; the angle at the window's end
// relative to a reference is enough to show that the probe torque deflected the joint.
std::string dq_json(const FlyBioBody &body, const std::vector<double> &q_ref,
                    const std::vector<std::string> &dofs) {
  std::ostringstream o;
  o.precision(4);
  o << ",\"dq_rad\":{";
  for (std::size_t k = 0; k < dofs.size(); ++k) {
    const auto i = static_cast<std::size_t>(dof_index(dofs[k]));
    o << (k ? "," : "") << "\"" << dofs[k] << "\":" << body.q()[i] - q_ref[i];
  }
  o << "}";
  return o.str();
}

int run_senses(webots::Supervisor &robot, FlyBioBody &body, std::vector<double> &excitation,
               int timestep, bool male, const FlySensesIoConfig &cfg,
               const std::map<std::string, std::string> &args) {
  webots::Node *self = robot.getSelf();
  FlySensesIo io(robot, timestep, cfg);
  FlySenses senses;
  senses.configure(all_sense_labels(male), male);
  SenseRig rig{robot, body, io, senses, excitation, timestep};
  const double warm_s = arg(args, "warm_s", 6.0);
  const double win = arg(args, "win_s", 1.0);
  const double rec = arg(args, "rec_s", 2.0);
  // a deflected passive joint returns with tau = c/k of about 2.8 s model, so the joint
  // stimuli are spaced 12 s apart (as the M2 probe) to keep each baseline clean
  const double joint_rec = arg(args, "joint_rec_s", 12.0);
  std::cout << "SENSEPROBE_INFO {\"channels\":" << senses.size() << ",\"mapped\":"
            << senses.mapped() << ",\"male\":" << (male ? "true" : "false")
            << ",\"eyes\":" << (io.eyes_on() ? "true" : "false") << ",\"missing\":\""
            << join(io.missing()) << "\",\"modalities\":{";
  {
    bool first = true;
    for (const auto &[m, n] : senses.modality_counts()) {
      std::cout << (first ? "" : ",") << "\"" << m << "\":" << n;
      first = false;
    }
  }
  std::cout << "}}" << std::endl;
  rig.run(warm_s);
  const auto total0 = senses.counts();
  // 0. null control: two windows without any stimulus (the noise floor of the comparison)
  {
    const auto a = rig.window(win);
    const auto b = rig.window(win);
    report(senses, "null", a, b, {});
  }
  // 1. probe torques on single joints (fraction of the joint's maxTorque)
  struct JointStim {
    const char *dof;
    double frac;
    std::vector<std::string> expect;
  };
  const std::vector<JointStim> joints = {
      {"lf_fti", 0.5, {"dros_s_feco_lf_", "dros_s_cs_lf_", "dros_s_co_lf_"}},
      {"rm_ctr_pitch", -0.5, {"dros_s_hp_rm_", "dros_s_cs_rm_", "dros_s_feco_rm_", "dros_s_co_rm_"}},
      {"lh_thc_pitch", 0.5, {"dros_s_hp_lh_", "dros_s_cs_lh_", "dros_s_feco_lh_", "dros_s_co_lh_"}},
      {"neck_yaw", 0.6, {"dros_s_hp_lprost", "dros_s_hp_rprost", "dros_s_co_lneck", "dros_s_co_rneck", "dros_s_jo_"}},
      // + lifts the abdomen: at rest it hangs on its ventral stop (the passive spring does
      // not carry its weight), so a flexing probe would not move it
      {"abdomen_pitch", 0.6, {"dros_s_abdpp_"}},
  };
  for (const auto &j : joints) {
    const int i = dof_index(j.dof);
    const auto base = rig.window(win);
    const std::vector<double> q_ref = body.q();
    body.set_probe_torque(i, j.frac * kDofs[i].max_torque_model);
    const auto test = rig.window(win);
    std::string dq = dq_json(body, q_ref, {j.dof});
    {  // the largest change of any other joint (mechanical coupling through the body)
      int worst = -1;
      double big = 0.0;
      for (int k = 0; k < kDofCount; ++k) {
        const double d = std::fabs(body.q()[static_cast<std::size_t>(k)] - q_ref[static_cast<std::size_t>(k)]);
        if (k != i && !kDofs[k].kinematic && d > big) {
          big = d;
          worst = k;
        }
      }
      if (worst >= 0)
        dq += ",\"largest_other\":{\"" + std::string(kDofs[worst].motor) + "\":" + std::to_string(big) + "}";
    }
    body.set_probe_torque(i, 0.0);
    report(senses, std::string("joint_") + j.dof, base, test, j.expect, dq);
    rig.run(joint_rec);
  }
  // 2. a block raised under the left hind foot: contact and load of that leg
  webots::Node *foot = self->getFromProtoDef("LH_TARSUS_DISTAL");
  const double *fp = foot->getPosition();
  const double edge = 0.004, thick = 0.004;
  V above{fp[0], fp[1], fp[2] - 0.5 * thick - 0.0015};
  webots::Node *block = spawn_block(robot, "STIM_FOOT", above, {edge, edge, thick}, "", false);
  io.rescan();
  auto raise = [&](double lift) {
    // 0.4 s ramp up into the tarsus, then hold
    for (int k = 1; k <= 10; ++k) {
      move_block(block, {above[0], above[1], above[2] + lift * k / 10.0});
      rig.run(0.04);
    }
  };
  auto lower = [&] { move_block(block, above); };
  // a tastant is compared with its solvent (water agar) under the same foot, as in
  // tip-recording and proboscis-extension assays; the water block with the dry block
  auto foot_trial = [&](const std::string &name, const std::string &desc,
                        const std::vector<std::string> &expect, const char *control) {
    std::vector<std::uint64_t> base;
    if (control) {
      block->getField("description")->setSFString(control);
      io.rescan();
      raise(0.0025);
      base = rig.window(win);
      lower();
      rig.run(rec);
    } else {
      base = rig.window(win);
    }
    block->getField("description")->setSFString(desc);
    io.rescan();
    raise(0.0025);
    const auto test = rig.window(win);
    lower();
    report(senses, name, base, test, expect);
    rig.run(rec);
  };
  const char *water = "nm_substances: water=1";
  foot_trial("foot_lh_dry", "",
             {"dros_s_brs_lh_", "dros_s_tbt_lh_", "dros_s_cs_lh_", "dros_s_feco_lh_",
              "dros_s_co_lh_", "dros_s_hp_lh_"},
             nullptr);
  // water: the tarsi carry no water (ppk28) GRN class, so only the hygroreceptors (a wet
  // surface near the fly) may change
  foot_trial("foot_lh_water", water, {"dros_s_hrn_"}, "");
  foot_trial("foot_lh_sucrose", "nm_substances: sucrose=0.1 water=1",
             {"dros_s_grn_lh_ta1_sugar", "dros_s_grn_lh_ta25_sugar"}, water);
  foot_trial("foot_lh_caffeine", "nm_substances: caffeine=0.01 water=1",
             {"dros_s_grn_lh_ta1_bitter", "dros_s_grn_lh_ta25_bitter"}, water);
  // the female cuticular pheromone (7,11-HD, as on a female's cuticle) under the left fore
  // foot against the dry block: the F cells (ppk23+ ppk25+) and Ir52 cells of that tarsus
  // (Ir52c/d on the male only), not the 7-T (M) cells
  if (webots::Node *fore = self->getFromProtoDef("LF_TARSUS_DISTAL")) {
    move_block(block, {0.0, 0.0, -1.0});
    rig.run(rec);
    const double *p = fore->getPosition();
    above = {p[0], p[1], p[2] - 0.5 * thick - 0.0015};
    move_block(block, above);
    rig.run(rec);
    foot_trial("foot_lf_711hd", "nm_substances: chc_711hd=1",
               {"dros_s_grn_lf_ta1_ppk23_ppk25", "dros_s_grn_lf_ta25_ppk23_ppk25",
                "dros_s_grn_lf_ta1_ir52", "dros_s_grn_lf_ta25_ir52"},
               "");
  }
  move_block(block, {0.0, 0.0, -1.0});
  // 3. the labellum. At rest the proboscis lies folded in the head's ventral groove and the
  //    head capsule meets a surface before the lobes do, so the probe extends the proboscis
  //    with probe torques and then clamps it there (proboscis waxed in the extended pose,
  //    as for tip recordings), then raises a block under the lobes' colliders until a lobe
  //    touches it and 0.1 mm model further: a mechanical null (water against water) first,
  //    then water against dry and sucrose against water, the substance swapped on the
  //    block while it stays in contact.
  webots::Node *lobe_node[2] = {self->getFromProtoDef("LABELLUM_L"),
                                self->getFromProtoDef("LABELLUM_R")};
  if (lobe_node[0] && lobe_node[1]) {
    const std::vector<std::pair<const char *, double>> extend = {
        {"rostrum_pitch", 0.8}, {"haustellum_pitch", 0.8}, {"labellum_pitch", 0.5}};
    for (const auto &[dof, frac] : extend)
      body.set_probe_torque(dof_index(dof), frac * kDofs[dof_index(dof)].max_torque_model);
    rig.run(1.0);
    // then clamp the reached pose by position control (an explicit stiff PD at the 8 ms step
    // is unstable on these light segments, and so is clamping the lobes and the neck as well)
    std::vector<std::string> clamped;
    for (const auto &[dof, frac] : extend)
      clamped.push_back(dof);
    for (const auto &dof : clamped) {
      const int i = dof_index(dof);
      body.set_probe_torque(i, 0.0);
      body.set_probe_hold(i, body.q()[static_cast<std::size_t>(i)]);
    }
    // centre of each lobe's capsule collider (PROTO boundingObject, lobe frame, model m)
    const double cap[2][3] = {{9.44e-4, 3.27e-4, -7.99e-4}, {9.46e-4, -3.64e-4, -7.96e-4}};
    V mid{0.0, 0.0, 1e9};
    for (int k = 0; k < 2; ++k) {
      const double *p = lobe_node[k]->getPosition(), *r = lobe_node[k]->getOrientation();
      for (int i = 0; i < 3; ++i) {
        const double w = p[i] + r[3 * i] * cap[k][0] + r[3 * i + 1] * cap[k][1] + r[3 * i + 2] * cap[k][2];
        if (i < 2)
          mid[static_cast<std::size_t>(i)] += 0.5 * w;
        else
          mid[2] = std::min(mid[2], w - 7e-4);  // capsule radius about 0.7 mm model
      }
    }
    const double w = 0.002;
    const V under{mid[0], mid[1], mid[2] - 0.5 * w - 0.0015};
    webots::Node *lab = spawn_block(robot, "STIM_LAB", under, {w, 1.5 * w, w}, "", false);
    io.rescan();
    double touch_lift = -1.0;
    auto lobe_touch = [&] { return io.input().lobe_contact[0] || io.input().lobe_contact[1]; };
    auto lift_lab = [&] {
      double lift = 0.0;
      if (touch_lift < 0.0) {  // first approach: 0.05 mm model per step until touch
        while (lift < 0.003 && !lobe_touch()) {
          lift += 0.00005;
          move_block(lab, {under[0], under[1], under[2] + lift});
          rig.run(timestep * 1e-3);
        }
        touch_lift = lobe_touch() ? lift : 0.0;  // no touch: stay below (reported as 0)
        const auto &in = io.input();
        std::cout << "LABPROBE_INFO {\"approach_mm\":" << lift * 1e3 << ",\"lobe_touch\":["
                  << body.labellum_contact(0) << "," << body.labellum_contact(1)
                  << "],\"haustellum_contact\":" << in.haustellum_contact << ",\"head_contact\":"
                  << (in.head_contact[0] || in.head_contact[1] || in.eye_contact[0] ||
                      in.eye_contact[1])
                  << "}" << std::endl;
      }
      if (touch_lift <= 0.0) {
        move_block(lab, under);
        rig.run(0.4);
        return;
      }
      for (int k = 1; k <= 10; ++k) {
        move_block(lab, {under[0], under[1], under[2] + (touch_lift + 0.0001) * k / 10.0});
        rig.run(0.04);
      }
    };
    const std::vector<std::string> pose = {"neck_pitch", "rostrum_pitch", "haustellum_pitch",
                                           "labellum_pitch"};
    auto lab_trial = [&](const std::string &name, const char *control, const char *desc,
                         const std::vector<std::string> &expect) {
      // the block stays on the lobes and only its substance table changes, so the contact
      // mechanics are identical in both windows
      lab->getField("description")->setSFString(control);
      io.rescan();
      lift_lab();
      rig.run(1.5);  // let the lobes settle on the block
      const std::vector<double> q_ref = body.q();
      // share of each window's steps on which each lobe touched the block (and, in the test
      // window, tasted it)
      int base_steps = 0, base_touched[2] = {0, 0};
      const auto base = rig.window(win, [&] {
        ++base_steps;
        for (int k = 0; k < 2; ++k)
          base_touched[k] += io.input().lobe_contact[static_cast<std::size_t>(k)] ? 1 : 0;
      });
      lab->getField("description")->setSFString(desc);
      io.rescan();
      int steps = 0, touched[2] = {0, 0}, tasted[2] = {0, 0};
      const auto test = rig.window(win, [&] {
        ++steps;
        for (int k = 0; k < 2; ++k) {
          touched[k] += io.input().lobe_contact[static_cast<std::size_t>(k)] ? 1 : 0;
          tasted[k] += io.input().lobe_substance[static_cast<std::size_t>(k)] ? 1 : 0;
        }
      });
      auto share = [](int n, int of) { return n / std::max(1.0, 1.0 * of); };
      std::ostringstream extra;
      extra.precision(3);
      extra << ",\"touch_lift_model_mm\":" << touch_lift * 1e3 << ",\"lobe_touch_share_base\":["
            << share(base_touched[0], base_steps) << "," << share(base_touched[1], base_steps)
            << "],\"lobe_touch_share\":[" << share(touched[0], steps) << ","
            << share(touched[1], steps) << "],\"lobe_taste_share\":[" << share(tasted[0], steps)
            << "," << share(tasted[1], steps) << "]" << dq_json(body, q_ref, pose);
      move_block(lab, under);
      report(senses, name, base, test, expect, extra.str());
      rig.run(rec);
    };
    // mechanical null first (the same contact, the substance unchanged), so the first
    // approach and its settling fall outside the tastant trials
    lab_trial("labellum_null", "nm_substances: water=1", "nm_substances: water=1", {});
    lab_trial("labellum_water", "", "nm_substances: water=1",
              {"dros_s_grn_llab_l_water", "dros_s_grn_llab_s_water", "dros_s_grn_rlab_l_water",
               "dros_s_grn_rlab_s_water", "dros_s_hrn_"});
    // sucrose excites the sugar cells; its osmolarity inhibits the water cells (ppk28)
    std::vector<std::string> sweet;
    for (const char *site : {"dros_s_grn_llab_", "dros_s_grn_rlab_"})
      for (const char *cls : {"l_sugar", "i_sugar", "s_sugar", "peg_sugar", "l_water", "s_water"})
        sweet.push_back(std::string(site) + cls);
    lab_trial("labellum_sucrose", "nm_substances: water=1", "nm_substances: sucrose=0.1 water=1",
              sweet);
    move_block(lab, {0.0, 0.0, -1.0});
    for (const auto &dof : clamped)
      body.set_probe_hold(dof_index(dof), std::nan(""));
    rig.run(rec);
  }
  // 4. light in the left visual field (the world has no lights: dark eyes otherwise)
  if (io.eyes_on()) {
    webots::Node *head = self->getFromProtoDef("HEAD");
    const double *ph = head->getPosition(), *rh = head->getOrientation();
    const double d = 0.06;  // 60 mm model to the left of the head
    const V pos{ph[0] + rh[1] * d, ph[1] + rh[4] * d, ph[2] + rh[7] * d};
    const auto base = rig.window(win);
    webots::Node *lamp = spawn_block(robot, "STIM_LIGHT", pos, {0.03, 0.002, 0.03}, "", true);
    const auto test = rig.window(win);
    report(senses, "light_left", base, test, {"dros_s_eye_l_"});
    if (lamp)
      lamp->remove();
    rig.run(rec);
  }
  // every channel read: spikes per modality over the whole probe, and silent channels
  const auto total1 = senses.counts();
  std::map<std::string, std::uint64_t> per_mod;
  std::map<std::string, int> silent;
  for (std::size_t i = 0; i < total1.size(); ++i) {
    const auto &ch = senses.channels()[i];
    std::string mod = kSenseGroups[ch.group].modality;
    mod = mod.substr(0, mod.find(':'));
    per_mod[mod] += total1[i] - total0[i];
    if (total1[i] == total0[i])
      ++silent[mod];
  }
  std::cout << "SENSEPROBE_DONE {\"channels_read\":" << total1.size() << ",\"spikes\":{";
  bool first = true;
  for (const auto &[m, n] : per_mod) {
    std::cout << (first ? "" : ",") << "\"" << m << "\":" << n;
    first = false;
  }
  std::cout << "},\"silent_channels\":{";
  first = true;
  for (const auto &[m, n] : silent) {
    std::cout << (first ? "" : ",") << "\"" << m << "\":" << n;
    first = false;
  }
  std::cout << "},\"surfaces\":" << io.surfaces() << "}" << std::endl;
  robot.simulationQuit(0);
  robot.step(timestep);
  return 0;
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
  } else if (set == "labels") {
    std::ifstream in(args.count("labels_file") ? args.at("labels_file") : "");
    if (!in) {
      std::cerr << "probe: set=labels needs a readable labels_file=" << std::endl;
      return 1;
    }
    const auto doc = nlohmann::json::parse(in);
    labels = doc.at("connectome_labels").at("output_nodes").get<std::vector<std::string>>();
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
  const std::string type = self->getTypeName();
  const bool male = fly_body_is_male(type);
  FlySensesIoConfig sense_cfg = senses_io_config_from_env();
  if (args.count("eyes"))
    sense_cfg.eyes = arg(args, "eyes", 1.0) > 0.0;
  if (mode == "cost") {
    // one MN after another, 0.5 s each, plus a slow common ramp (ramp=0 and level=0 give
    // the silent body: passive torque-mode cost); senses=1 adds the sense organs
    const double ramp = arg(args, "ramp", 0.2);
    std::unique_ptr<FlySensesIo> io;
    FlySenses senses;
    std::vector<float> frame;
    if (arg(args, "senses", 0.0) > 0.0) {
      io = std::make_unique<FlySensesIo>(robot, timestep, sense_cfg);
      senses.configure(all_sense_labels(male), male);
      std::cout << "SENSE_COST_INFO {\"channels\":" << senses.size() << ",\"eyes\":"
                << (io->eyes_on() ? "true" : "false") << "}" << std::endl;
    }
    // pd=1: the muscles silent and the C++ twin of drosophila_hold_neutral mode=pd on every
    // physical joint (tau = -pd_gain maxTorque (q - q0), capped at torque_frac maxTorque),
    // so the sense organs can be timed on the PD stand as well
    const bool pd = arg(args, "pd", 0.0) > 0.0;
    const double pd_gain = arg(args, "pd_gain", 2.0), pd_frac = arg(args, "torque_frac", 0.25);
    std::vector<double> q0;
    std::array<double, 5> touch_tally{};
    double t = 0.0;
    int step = 0;
    while (robot.step(timestep) != -1) {
      t += dt;
      std::fill(excitation.begin(), excitation.end(), 0.0);
      if (pd) {
        if (q0.empty() && step > 0)
          q0 = body.q();
        for (int i = 0; i < kDofCount && !q0.empty(); ++i) {
          if (kDofs[i].kinematic)
            continue;
          const double cap = pd_frac * kDofs[i].max_torque_model;
          const double tau = -pd_gain * kDofs[i].max_torque_model *
                             (body.q()[static_cast<std::size_t>(i)] - q0[static_cast<std::size_t>(i)]);
          body.set_probe_torque(i, std::clamp(tau, -cap, cap));
        }
      } else {
        const auto slot = static_cast<std::size_t>(t / 0.5) % excitation.size();
        excitation[slot] = level;
        for (auto &e : excitation)
          e = std::max(e, ramp * (0.5 + 0.5 * std::sin(t)));
      }
      body.step(excitation);
      if (pd && !io)
        ++step;
      if (io) {
        io->step(body, senses);
        if (++step % 4 == 0)  // one frame per 32 ms agent step
          senses.take(frame);
        // which body parts touch something (share of steps, every 10 s model)
        const auto &in = io->input();
        int tarsi = 0;
        for (const auto &leg : in.leg_contact)
          tarsi += leg[kTarsusDistal] ? 1 : 0;
        touch_tally[0] += tarsi / 6.0;
        touch_tally[1] += in.abdomen_contact[0] || in.abdomen_contact[1] ? 1 : 0;
        touch_tally[2] += in.terminalia_contact ? 1 : 0;
        touch_tally[3] += in.head_contact[0] || in.head_contact[1] || in.eye_contact[0] ||
                                  in.eye_contact[1]
                              ? 1
                              : 0;
        touch_tally[4] += in.haustellum_contact || in.lobe_contact[0] || in.lobe_contact[1] ? 1 : 0;
        if (step % 1250 == 0) {
          std::cout << "SENSE_COST_TOUCH {\"t\":" << robot.getTime() << ",\"distal_tarsi\":"
                    << touch_tally[0] / 1250 << ",\"abdomen\":" << touch_tally[1] / 1250
                    << ",\"terminalia\":" << touch_tally[2] / 1250 << ",\"head\":"
                    << touch_tally[3] / 1250 << ",\"proboscis\":" << touch_tally[4] / 1250 << "}"
                    << std::endl;
          touch_tally.fill(0.0);
        }
      }
    }
    return 0;
  }
  if (mode == "senses")
    return run_senses(robot, body, excitation, timestep, male, sense_cfg, args);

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
  // only=<slot> probes one MN (debugging); trace=1 also prints its leg during the ON window.
  // A slot is one MN, or one group of MNs stimulated together under set=labels.
  std::vector<std::vector<int>> groups;
  if (set == "labels") {
    groups = parse_groups(args.count("groups") ? args.at("groups") : "");
    for (const auto &members : groups)
      for (int o : members)
        if (o < 0 || o >= static_cast<int>(map.outputs.size())) {
          std::cerr << "probe: output index " << o << " is outside the network" << std::endl;
          return 1;
        }
  } else {
    for (int o = 0; o < static_cast<int>(map.outputs.size()); ++o)
      groups.push_back({o});
  }
  const int only = static_cast<int>(arg(args, "only", -2.0));
  for (int slot = -1; slot < static_cast<int>(groups.size()); ++slot) {
    if (only >= -1 && slot != only)
      continue;
    const std::vector<int> members = slot >= 0 ? groups[static_cast<std::size_t>(slot)]
                                               : std::vector<int>{};
    const int first = members.empty() ? -1 : members.front();
    // the joints the group's muscles act on, from the decoder's own map
    std::set<int> allowed;
    for (int o : members) {
      const auto own = allowed_dofs(map, body, o);
      allowed.insert(own.begin(), own.end());
    }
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
    for (int o : members)
      excitation[static_cast<std::size_t>(o)] = level;
    // the first MN's own muscle activation at its peak in the ON window (wing steering
    // muscles move no joint while the power muscles are silent)
    double activation_peak = 0.0;
    // the largest muscle torque the decoder puts on any other joint (must stay 0) and on
    // the allowed ones
    double torque_outside = 0.0, torque_inside = 0.0;
    s = 0.0;
    while (s < on_s && robot.step(timestep) != -1) {
      s += dt;
      body.step(excitation);
      read_all(q);
      if (first >= 0) {
        const auto &spec = map.outputs[static_cast<std::size_t>(first)];
        const double a =
            spec.effector == Effector::wing
                ? body.wings().activation(spec.side == "right", spec.flight_class)
                : body.proboscis().activation(static_cast<std::size_t>(first));
        activation_peak = std::max(activation_peak, a);
      }
      for (int i = 0; i < kDofCount; ++i) {
        const double tau = std::fabs(body.torque()[static_cast<std::size_t>(i)]);
        double &peak_tau = allowed.count(i) ? torque_inside : torque_outside;
        peak_tau = std::max(peak_tau, tau);
      }
      if (trace && first >= 0 && map.outputs[static_cast<std::size_t>(first)].leg != Leg::count) {
        const std::string lp = kLegPrefix[static_cast<int>(map.outputs[static_cast<std::size_t>(first)].leg)];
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
      if (std::find(members.begin(), members.end(), body.legs().unit(u).output) != members.end())
        peak_force = std::max(peak_force, body.legs().unit(u).reading.force_uN);
    for (int o : members)
      excitation[static_cast<std::size_t>(o)] = 0.0;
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
      const auto &spec = map.outputs[static_cast<std::size_t>(first)];
      const std::string idx = set == "csv" ? std::string(kMnCsv[first].idx)
                                           : labels[static_cast<std::size_t>(first)];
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
      js << ",\"activation_peak\":" << activation_peak;
      if (set == "labels") {
        js << ",\"muscle_torque_max\":{\"allowed\":" << torque_inside
           << ",\"elsewhere\":" << torque_outside << "}";
        js << ",\"members\":[";
        for (std::size_t k = 0; k < members.size(); ++k) {
          const auto &m = map.outputs[static_cast<std::size_t>(members[k])];
          js << (k ? "," : "") << "{\"label\":\"" << labels[static_cast<std::size_t>(members[k])]
             << "\",\"effector\":" << static_cast<int>(m.effector) << ",\"inert\":\"" << m.inert
             << "\",\"target\":\"" << m.peripheral_target << "\"}";
        }
        js << "],\"allowed\":[";
        bool comma = false;
        for (int i : allowed) {
          js << (comma ? "," : "") << "\"" << kDofs[i].motor << "\"";
          comma = true;
        }
        js << "]";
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
