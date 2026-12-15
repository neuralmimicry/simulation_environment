// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// Licensed under the MIT License. See LICENSE in the project root.
#pragma once

// Motor contract drosophila_mn_muscles_v1 of the DrosophilaMelanogaster body (milestone M2
// of aarnn_rust docs/execplans/biomimetic-drosophila.md).
//
// Every network output is identified by its connectome root id (the 18-digit BANC id in
// its label, e.g. dros_o_005_720575941493231536), never by output index or a hash. A motor
// neuron (MN) found in fly_data/mn_joint_map.csv drives the muscle that MN innervates in
// the fly:
//   - leg MNs: a Hill-type muscle of the musculoskeletal front-leg model (Ozdil et al.
//     2026; fly_body_tables.hpp) on that MN's own leg, with the moment arms in the leg's
//     own joint coordinates (fly_muscles.hpp);
//   - wing MNs: the stroke envelope of that side's wing (fly_wings.hpp);
//   - proboscis MNs: the proboscis joints (fly_proboscis.hpp, M1c).
// Descending neurons (DNs) and every other output drive no muscle: in the fly they act
// through the ventral nerve cord, which the network gains in M4.
//
// Side mirroring is part of the table: an MN's action is the left-front musculoskeletal
// muscle moved to the MN's leg, and each DOF carries a mirror sign derived from the body's
// joint axes (right axes are the axial-vector mirror images of the left ones, so the sign
// is +1 for this body; tests fail if the generator ever changes that). There is no
// command-flip for right legs.
//
// Header only and Webots-free so the tables can be tested without a simulator.

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "fly_body_tables.hpp"

namespace nm_webots::fly {

inline constexpr const char *kFlyBioMotorContract = "drosophila_mn_muscles_v1";
inline constexpr const char *kFlyBioProtoName = "DrosophilaMelanogaster";

// Froude scaling of the body (decision D3): time runs sqrt(S) slower, torques scale S^4.
inline double time_stretch() { return std::sqrt(kBodyScale); }
inline double torque_scale() { return std::pow(kBodyScale, 4.0); }

enum class Leg : int { lf = 0, lm, lh, rf, rm, rh, count };
inline constexpr const char *kLegPrefix[6] = {"lf", "lm", "lh", "rf", "rm", "rh"};
inline bool leg_is_right(Leg leg) { return static_cast<int>(leg) >= 3; }

enum class Effector { none, leg_muscle, wing, proboscis };

// Motor-unit kinetics of leg MNs (fly_muscles.hpp gives the constants and sources).
enum class MnKinetics { slow, intermediate, fast };

inline const char *kinetics_name(MnKinetics k) {
  switch (k) {
    case MnKinetics::slow: return "slow";
    case MnKinetics::intermediate: return "intermediate";
    case MnKinetics::fast: return "fast";
  }
  return "?";
}

// ---------------------------------------------------------------------------------------
// Flight muscles (per side). Effects on the stroke envelope at full activation, relative to
// the class's hover activation (tonic muscles fire through straight flight, so silence moves
// the wing away from hover in the opposite direction). Signs from the sources listed;
// magnitudes are estimates scaled to the 10-20 deg amplitude changes of tethered turns
// (Lindsay et al. 2017). Power and tension act through fly_wings.hpp.
enum class FlightGroup { power, steering, tension };

struct FlightMuscleClass {
  const char *name;           // canonical class (BANC/maleCNS spelling in `aliases`)
  const char *aliases;        // space-separated cell-type spellings that select the class
  FlightGroup group;
  bool tonic;
  double hover_activation;    // activation at hover (tonic 0.5, phasic 0)
  double d_amp_ventral_deg;   // ventral (front) stroke reversal moves forward (+)
  double d_amp_dorsal_deg;    // dorsal (rear) stroke reversal moves back (+)
  double d_dev_ventral_deg;   // deviation above the stroke plane at ventral reversal
  double d_dev_dorsal_deg;    // deviation above the stroke plane at dorsal reversal
  double d_aoa_down_deg;      // mid-downstroke angle of attack
  double d_aoa_up_deg;        // mid-upstroke angle of attack
  double d_rotation_cycles;   // wing rotation timing, + = advanced (fraction of a cycle)
  double d_frequency_frac;    // wingbeat frequency (tension muscles; thoracic stiffness)
  const char *source;
  const char *confidence;
};

inline constexpr std::array<FlightMuscleClass, 18> kFlightMuscles{{
    // Power: asynchronous, stretch-activated; MN rate sets power, not the beat (fly_wings.hpp).
    {"DLM", "DLM DLMn DLMn_a DLMn_b DLMn_c DLMn_d DLMn_e DLMn_f DLM_MN", FlightGroup::power,
     true, 0.25, 0, 0, 0, 0, 0, 0, 0, 0,
     "Gordon & Dickinson 2006 PNAS 103:4311 (rate 3->9 Hz gives 1.7x power; tau 0.44/1.79 s)",
     "power law verified; per-class split DLM/DVM not modelled"},
    {"DVM", "DVM DVMn DVMn_1 DVMn_2 DVMn_3 DVMn1 DVMn2 DVMn3 DVM_MN", FlightGroup::power, true,
     0.25, 0, 0, 0, 0, 0, 0, 0, 0, "Gordon & Dickinson 2006 PNAS", "as DLM"},
    // Basalar.
    {"b1", "b1 b1_MN", FlightGroup::steering, true, 0.5, 8, 0, 2, 0, 0, 0, 0.02, 0,
     "Tu & Dickinson 1996 (phase advance -> larger amplitude); Melis 2023 thesis",
     "sign verified, magnitude estimated"},
    {"b2", "b2 b2_MN", FlightGroup::steering, false, 0.0, 15, 0, 3, 0, 0, 0, 0.02, 0,
     "Heide & Gotz 1996 JEB; Lindsay et al. 2017 Curr Biol 27:345 (outer wing of a turn)",
     "sign verified, magnitude estimated"},
    {"b3", "b3 b3_MN", FlightGroup::steering, true, 0.5, -4, -4, -2, -2, 5, 0, 0, 0,
     "Melis 2023 (b3 group lowers amplitude, deviation, downstroke pitch); Cheong et al. eLife",
     "model inference"},
    // First axillary.
    {"i1", "i1 i1_MN I1", FlightGroup::steering, false, 0.0, -10, 0, 0, 0, 0, 0, 0, 0,
     "Balint & Dickinson 2001; Lindsay et al. 2017 (inner wing of a turn)", "sign verified"},
    {"i2", "i2 i2_MN I2", FlightGroup::steering, true, 0.5, -2, -2, -3, 0, 0, 0, 0, 0,
     "Melis 2023 (b3 group; lowers ventral deviation); Lindsay et al. 2017 (tonic)",
     "model inference; mn_joint_map flags the i2 sign as 'check'"},
    // Third axillary (Drosophila has iii1, iii3, iii4; there is no iii2: Lindsay 2017).
    {"iii1", "iii1 iii1_MN III1", FlightGroup::steering, false, 0.0, 0, 0, 0, -3, 0, 0, 0, 0,
     "Lindsay et al. 2017; Melis 2023 (also wing unfolding and folding)", "few data"},
    {"iii3", "iii3 iii3_MN III3", FlightGroup::steering, true, 0.5, 6, 0, 2, 0, 0, 0, 0.02, 0,
     "Lindsay et al. 2017 supplement (tracks same-side amplitude); Melis 2023",
     "sign verified"},
    {"iii4", "iii4 iii4_MN III4", FlightGroup::steering, false, 0.0, 4, 4, 2, 2, 0, 0, 0, 0,
     "Melis 2023 (as 'iii2'); Lindsay et al. 2017 (phasic)", "model inference; tonic in Melis"},
    // Fourth axillary (hg1-4; FANC/BANC iv1-4, matched by number: assumed).
    {"hg1", "hg1 hg1_MN iv1 iv1_MN", FlightGroup::steering, false, 0.0, -4, -4, -2, -2, 3, 3,
     0, 0, "Melis 2023; Lindsay et al. 2017 (inner wing)", "model inference"},
    {"hg2", "hg2 hg2_MN iv2 iv2_MN", FlightGroup::steering, false, 0.0, -2, -2, -1, -1, 2, 2,
     0, 0, "Melis 2023", "model inference"},
    {"hg3", "hg3 hg3_MN iv3 iv3_MN", FlightGroup::steering, false, 0.0, 10, 0, 3, 0, 0, -5,
     0.03, 0, "Melis 2023 (strongest ventral amplitude increase); Lindsay et al. 2017",
     "model inference"},
    {"hg4", "hg4 hg4_MN iv4 iv4_MN", FlightGroup::steering, true, 0.5, -4, -2, 0, 0, 0, 0, 0,
     0, "Lindsay et al. 2017 supplement (activity opposite to same-side amplitude)",
     "CONFLICT: Melis 2023 model has the opposite sign"},
    // Tension (pleurosternal, tergopleural): thoracic stiffness -> wingbeat frequency.
    {"ps1", "ps1 PS1 ps1_MN PSn_u MNwm36", FlightGroup::tension, false, 0.0, 0, 0, 0, 0, 0,
     0, 0, 0.08, "Nachtigall & Wilson 1967 (Calliphora); Dickinson & Tu 1997",
     "sign recalled, unverified for Drosophila; magnitude estimated"},
    {"ps2", "ps2 PS2 ps2_MN", FlightGroup::tension, false, 0.0, 0, 0, 0, 0, 0, 0, 0, 0.05,
     "as ps1", "as ps1"},
    {"tp1", "tp1 tp1_MN", FlightGroup::tension, false, 0.0, 0, 0, 0, 0, 0, 0, 0, 0.04,
     "Dickinson & Tu 1997; Cheong et al. (thoracic stiffness)", "sign unverified"},
    {"tp2", "tp2 tp2_MN tpn", FlightGroup::tension, false, 0.0, 0, 0, 0, 0, 0, 0, 0, 0.04,
     "as tp1", "sign unverified"},
}};

inline int flight_class_index(const std::string &name) {
  for (std::size_t i = 0; i < kFlightMuscles.size(); ++i)
    if (name == kFlightMuscles[i].name)
      return static_cast<int>(i);
  return -1;
}

// ---------------------------------------------------------------------------------------
// Proboscis MNs (McKellar et al. 2020 eLife 9:e54978, Tables 1 and 3; cibarial pump from
// Manzo et al. 2012 PNAS 109:6307). The positioning classes drive the M1c proboscis joints
// (fly_proboscis.hpp); the pump and salivary classes wait for the M3b body model. Sugar
// GRNs drive MN9 (and MN6, MN8, MN11) in Shiu et al. 2024 Nature.
struct ProboscisMuscleClass {
  const char *name;
  const char *aliases;  // BANC v888 cell types and McKellar names
  const char *muscle;
  const char *action;    // McKellar et al. 2020 unless marked
  const char *joint;     // the M1c joint or pump it will drive
  const char *conflict;  // where Schwarz et al. 2017 differs ("" = agrees or untested)
  const char *confidence;
  bool in_banc;          // false: the class has no BANC v888 neuron
};

// Proboscis and pharynx MNs (the positioning classes move the M1c proboscis joints; M4
// imports the MNs). Source: the taste/feeding evidence record
// docs/research/drosophila-taste-feeding-2026-12-14/proboscis_mn.csv (McKellar et al. 2020
// eLife; Schwarz et al. 2017 eLife; Gordon & Scott 2009; Shiu et al. 2024 Nature; BANC v888).
inline constexpr std::array<ProboscisMuscleClass, 18> kProboscisMuscles{{
    {"MN1", "MN1 mn1", "muscle 1 (lateral labial adductor / retractor of rostrum)",
     "rostrum retraction and haustellum flexion", "rostrum",
     "Schwarz: proboscis retraction (inferred from anatomy)", "medium-high", true},
    {"MN2D", "MN2D MN2Da MN2Db mn2D", "muscle 2D (maxillary retractor); BANC splits 2Da/2Db",
     "accessory rostrum retraction from the extended position", "rostrum",
     "CONFLICT: Schwarz 'MN2' = haustellum extension toward the activated side", "medium",
     true},
    {"MN2V", "MN2V mn2V", "muscle 2V", "accessory rostrum retraction from rest", "rostrum", "",
     "medium-high", true},
    {"MN3", "MN3 MN3L MN3M mn3", "muscle 3 (flexor of labrum); BANC splits 3L/3M",
     "haustellum flexion", "haustellum", "", "medium-high", true},
    {"MN4", "MN4 MN4a MN4b mn4", "muscle 4 (maxillary muscle); BANC splits 4a/4b",
     "haustellum extension (also from rest)", "haustellum",
     "CONFLICT: Schwarz assigns haustellum extension to MN2", "medium-high", true},
    {"MN5", "MN5 mn5", "muscle 5 (labral compressor)", "pharynx / ingestion (not tested)",
     "pharynx", "", "low", true},
    {"MN6", "MN6 mn6", "muscle 6 (palpal muscle / retractor of paraphysis)",
     "labellar extension", "labellum", "", "high", true},
    {"MN7", "MN7 mn7", "muscle 7 (palpal muscle / retractor of furca)",
     "labellar abduction (lobes open)", "labellum",
     "CONFLICT: Schwarz found no role for MN7 and assigns labellar spreading to MN8", "medium",
     true},
    {"MN8", "MN8 mn8", "muscle 8 (transverse labial muscle)",
     "not a positioning muscle (McKellar)", "labellum",
     "CONFLICT: Schwarz: potential labellar spreading", "medium-low", true},
    {"MN9", "MN9 mn9",
     "muscle 9 (lateral pharyngeal muscle / protractor of fulcrum, 'protractor of rostrum')",
     "rostrum protraction (lift, PER) and haustellum extension; necessary and sufficient",
     "rostrum", "", "high", true},
    {"MN10", "MN10 mn10", "muscle 10 (median pharyngeal muscle)", "pharyngeal (not tested)",
     "pharynx", "", "low", true},
    {"MN11D", "MN11D mn11D MN11", "muscle 11 (dorsal pharyngeal dilator)",
     "swallowing (tentative); pumps only together with MN12", "cibarium", "", "medium", true},
    {"MN11V", "MN11V mn11V", "muscle 11v in BANC (McKellar Table 1 may put it on muscle 12)",
     "cibarial pump (filling)", "cibarium", "", "low (muscle assignment unclear)", true},
    {"MN12D", "MN12D mn12D MN12", "muscle 12 (cibarial muscle / ventral pharyngeal dilator)",
     "cibarial pump filling (dilation), about 6 Hz with MN11", "cibarium", "", "medium", true},
    {"MN12V", "MN12V mn12V", "muscle 12 (McKellar)", "cibarial pump", "cibarium",
     "absent in BANC v888: no neuron to wire", "low", false},
    {"MN13", "MN13 mn13", "muscle 13 (dorsal salivary muscle)",
     "salivary valve opening (predicted, untested)", "salivary duct", "", "low", true},
    {"MNx", "MNx01 MNx02 MNx03 MNx04 MNx05", "pharyngeal or proboscis MN, no muscle assigned",
     "unknown", "pharynx", "", "n/a", true},
    {"CEM", "CEM", "crop entry muscle (BANC annotation only)", "crop entry", "crop", "", "n/a",
     true},
}};

// ---------------------------------------------------------------------------------------
// Leg muscle identity: BANC peripheral target -> musculoskeletal muscle-tendon unit(s).
struct LegMuscleMap {
  const char *peripheral_target;
  const char *muscles[2];     // musculoskeletal heads driven together
  const char *action;         // anatomical action of the MN
  int anatomical_mn_count;    // MNs innervating the muscle in T1 (0 = unknown)
  const char *count_source;
};

inline constexpr std::array<LegMuscleMap, 5> kLegMuscleMap{{
    {"tibia_extensor_muscle", {"LFTibia_extensor_93932", nullptr}, "FTi extension", 2,
     "FANC (Azevedo et al. 2024) Suppl. Table 1: FETi + SETi"},
    {"trochanter_extensor_muscle", {"LFF_trochanter_extensor", nullptr},
     "CTr extension (femur depression)", 2, "FANC Suppl. Table 1"},
    {"sternotrochanter_extensor_muscle",
     {"LFF_sterno-tergo-trochanter_extensor_a", "LFF_sterno-tergo-trochanter_extensor_b"},
     "CTr extension (femur depression)", 2, "FANC Suppl. Table 1"},
    {"sternal_anterior_rotator_muscle", {"LFC_sternal_anterior_rotator", nullptr},
     "ThC anterior rotation", 0, "unknown: shared equally (assumed 2)"},
    {"pleural_remotor_and_abductor_muscle", {"LFC_pleural_remotor_and_abductor", nullptr},
     "ThC remotion and abduction", 0, "unknown: shared equally (assumed 2)"},
}};

inline int muscle_index(const char *name) {
  for (int i = 0; i < kMuscleCount; ++i)
    if (name && std::strcmp(kMuscles[i].name, name) == 0)
      return i;
  return -1;
}

inline int dof_index(const std::string &motor) {
  for (int i = 0; i < kDofCount; ++i)
    if (motor == kDofs[i].motor)
      return i;
  return -1;
}

// Body selection: NM_FLY_BODY=legacy never selects the new body; it needs the signature
// motors; then NM_FLY_BODY=bio or the PROTO type name (either sex: DrosophilaMelanogaster or
// DrosophilaMelanogasterMale) selects it. Legacy PROTOs keep FlyEffectors.
inline bool bio_body_selected(const std::string &mode, bool signature_motors,
                              const std::string &proto_type) {
  if (mode == "legacy" || !signature_motors)
    return false;
  return mode == "bio" || proto_type == kFlyBioProtoName ||
         proto_type == std::string(kFlyBioProtoName) + "Male";
}

// NM_FLY_AERO: "0", "off" or "false" turns the aerodynamic force off (tethered limb probes).
inline bool aero_switch_on(const std::string &value) {
  return !(value == "0" || value == "off" || value == "false");
}

// Webots joint position at the anatomical angle 0 of DOF i: the PROTO puts joint zero at
// the neutral pose because Webots joint springs pull toward position 0 (D17), so
// anatomical = position + joint_zero(i).
inline double joint_zero(int i) { return kJointZeroIsNeutral ? kDofs[i].neutral_rad : 0.0; }

// Mirror sign of a right-side DOF: the right axis is the axial-vector mirror (x, -y, z
// reflection, so a -> (-ax, ay, -az)) of the left axis times this sign. Left DOFs: +1.
inline double mirror_sign(const std::string &motor) {
  if (motor.size() < 3 || motor[0] != 'r')
    return 1.0;
  const int right = dof_index(motor);
  const int left = dof_index("l" + motor.substr(1));
  if (right < 0 || left < 0)
    return 1.0;
  const double *a = kDofs[left].axis;
  const double *b = kDofs[right].axis;
  const double d = -a[0] * b[0] + a[1] * b[1] - a[2] * b[2];
  return d >= 0.0 ? 1.0 : -1.0;
}

// ---------------------------------------------------------------------------------------
// One network output, resolved.
struct MnSpec {
  std::string label;
  std::string root_id;
  std::string cell_type;
  std::string side;
  Effector effector = Effector::none;
  // Leg MNs.
  Leg leg = Leg::count;
  std::vector<int> muscles;  // kMuscles indices
  MnKinetics kinetics = MnKinetics::intermediate;
  double force_share = 0.0;  // share of the muscle's peak force this MN's motor units give
  std::string action;
  // Wing and proboscis MNs.
  int flight_class = -1;
  int proboscis_class = -1;
  // Provenance.
  int csv_row = -1;
  std::string confidence;
  std::string flags;
};

inline std::string root_id_of(const std::string &label) {
  std::string best;
  std::string run;
  for (char ch : label + "_") {
    if (std::isdigit(static_cast<unsigned char>(ch))) {
      run.push_back(ch);
    } else {
      if (run.size() >= 15 && run.size() > best.size())
        best = run;
      run.clear();
    }
  }
  return best;
}

inline Leg leg_of(const std::string &side, const std::string &effector) {
  const bool right = side == "right";
  int position = -1;
  if (effector == "front_leg")
    position = 0;
  else if (effector == "middle_leg")
    position = 1;
  else if (effector == "hind_leg")
    position = 2;
  if (position < 0)
    return Leg::count;
  return static_cast<Leg>((right ? 3 : 0) + position);
}

inline bool contains(const std::string &text, const char *part) {
  return text.find(part) != std::string::npos;
}

inline bool alias_match(const char *aliases, const std::string &token) {
  std::string word;
  for (const char *p = aliases;; ++p) {
    if (*p == ' ' || *p == '\0') {
      if (!word.empty() && word == token)
        return true;
      word.clear();
      if (*p == '\0')
        break;
    } else {
      word.push_back(*p);
    }
  }
  return false;
}

// Flight or proboscis class of a cell type (MN label tokens), or -1.
inline int flight_class_of(const std::string &cell_type) {
  for (std::size_t i = 0; i < kFlightMuscles.size(); ++i)
    if (alias_match(kFlightMuscles[i].aliases, cell_type))
      return static_cast<int>(i);
  return -1;
}

inline int proboscis_class_of(const std::string &cell_type) {
  for (std::size_t i = 0; i < kProboscisMuscles.size(); ++i)
    if (alias_match(kProboscisMuscles[i].aliases, cell_type))
      return static_cast<int>(i);
  return -1;
}

// Resolve one mn_joint_map.csv row (the table's own fields, never its output index).
inline MnSpec resolve_csv_row(int row) {
  const MnCsvRow &r = kMnCsv[row];
  MnSpec spec;
  spec.label = r.actuator;
  spec.root_id = root_id_of(r.actuator);
  spec.cell_type = r.cell_type_banc;
  spec.side = r.side;
  spec.csv_row = row;
  spec.confidence = r.mapping_confidence;
  const std::string target = r.peripheral_target;
  const std::string evidence = r.mapping_evidence;
  if (contains(evidence, "LR_TYPE_CONFLICT"))
    spec.flags += "LR_TYPE_CONFLICT;";
  if (contains(spec.confidence, "conflict"))
    spec.flags += "MANC_TYPE_CONFLICT;";
  if (std::string(r.body_part_effector) == "wing") {
    spec.effector = Effector::wing;
    std::string type = spec.cell_type;
    if (target == "pleurosternal_muscle") {
      // BANC PSn_u; MANC calls it a ps1 MN (likely the left homologue of PS1).
      type = "ps1";
      spec.flags += "PSn_u_AS_ps1;";
    } else if (target == "ps1_muscle") {
      type = "ps1";
    }
    spec.flight_class = flight_class_of(type);
    if (contains(r.command_direction, "check"))
      spec.flags += "SIGN_CHECK;";
    spec.action = spec.flight_class >= 0 ? kFlightMuscles[spec.flight_class].name : "";
    return spec;
  }
  spec.leg = leg_of(spec.side, r.body_part_effector);
  for (const auto &map : kLegMuscleMap) {
    if (target != map.peripheral_target)
      continue;
    for (const char *name : map.muscles)
      if (name && muscle_index(name) >= 0)
        spec.muscles.push_back(muscle_index(name));
    spec.action = map.action;
    const int count = map.anatomical_mn_count > 0 ? map.anatomical_mn_count : 2;
    spec.force_share = 1.0 / count;
  }
  if (contains(spec.cell_type, "SETi")) {
    // Slow and fast motor units of the same muscle: the slow unit gives a small share
    // (single-spike force <0.1 uN vs ~10 uN for fast units, Azevedo et al. 2020; tetanic
    // shares are not measured in Drosophila, so this split is an estimate).
    spec.kinetics = MnKinetics::slow;
    spec.force_share = 0.1;
  } else if (contains(spec.cell_type, "FETi")) {
    spec.kinetics = MnKinetics::fast;
    spec.force_share = 0.9;
  } else {
    spec.kinetics = MnKinetics::intermediate;
  }
  if (spec.leg != Leg::count && !spec.muscles.empty())
    spec.effector = Effector::leg_muscle;
  return spec;
}

// Resolve a network output label. MNs are matched by root id against mn_joint_map.csv;
// labels that carry a flight or proboscis MN type (M4 imports) select that class; anything
// else (DNs, interneurons) drives no muscle.
inline MnSpec resolve_label(const std::string &label) {
  const std::string root = root_id_of(label);
  if (!root.empty())
    for (int row = 0; row < kMnCsvRows; ++row)
      if (root_id_of(kMnCsv[row].actuator) == root) {
        MnSpec spec = resolve_csv_row(row);
        spec.label = label;
        return spec;
      }
  MnSpec spec;
  spec.label = label;
  spec.root_id = root;
  // Tokens: split on ':' '/' ',' and spaces (labels of the form MN:<type>:<side>:<root>).
  std::vector<std::string> tokens;
  std::string token;
  for (char ch : label + ":") {
    if (ch == ':' || ch == '/' || ch == ',' || ch == ' ') {
      if (!token.empty())
        tokens.push_back(token);
      token.clear();
    } else {
      token.push_back(ch);
    }
  }
  for (const auto &t : tokens) {
    if (t == "L" || t == "left")
      spec.side = "left";
    else if (t == "R" || t == "right")
      spec.side = "right";
  }
  for (const auto &t : tokens) {
    const int flight = flight_class_of(t);
    if (flight >= 0 && !spec.side.empty()) {
      spec.effector = Effector::wing;
      spec.flight_class = flight;
      spec.cell_type = t;
      spec.action = kFlightMuscles[flight].name;
      return spec;
    }
    const int proboscis = proboscis_class_of(t);
    if (proboscis >= 0) {
      spec.effector = Effector::proboscis;
      spec.proboscis_class = proboscis;
      spec.cell_type = t;
      spec.action = kProboscisMuscles[proboscis].action;
      if (std::strncmp(kProboscisMuscles[proboscis].conflict, "CONFLICT", 8) == 0)
        spec.flags += "PROBOSCIS_SOURCE_CONFLICT;";
      return spec;
    }
  }
  return spec;
}

// The output channels of one network, resolved in output order.
struct FlyMotorMap {
  std::vector<MnSpec> outputs;
  std::size_t leg = 0, wing = 0, proboscis = 0, none = 0;

  static FlyMotorMap from_labels(const std::vector<std::string> &labels) {
    FlyMotorMap map;
    for (const auto &label : labels) {
      map.outputs.push_back(resolve_label(label));
      switch (map.outputs.back().effector) {
        case Effector::leg_muscle: ++map.leg; break;
        case Effector::wing: ++map.wing; break;
        case Effector::proboscis: ++map.proboscis; break;
        case Effector::none: ++map.none; break;
      }
    }
    return map;
  }
};

// The motor name of a left-front muscle DOF on another leg (lf_fti -> rm_fti).
inline std::string leg_dof(Leg leg, const char *lf_dof) {
  return std::string(kLegPrefix[static_cast<int>(leg)]) + std::string(lf_dof).substr(2);
}

}  // namespace nm_webots::fly
