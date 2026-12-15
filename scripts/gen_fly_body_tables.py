#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License. See LICENSE in the project root.
"""Write fly_body_tables.hpp and fly_sense_tables.hpp for the DrosophilaMelanogaster body.

Inputs (all copied from aarnn_rust and checked by check_aarnn_webots_parity.py):
  webots_world/protos/meshes/drosophila_melanogaster/body_spec.json, body_spec_male.json
      the body's DOFs, the musculoskeletal front-leg muscles and the eye model
      (tools/drosophila-body); the male spec gives the male's passive joints and mass
  webots_world/protos/DrosophilaMelanogaster.proto, DrosophilaMelanogasterMale.proto
      each sex's abdomen collider (the terminalia zone of the sense organs)
  webots_world/controllers/nm_api_robot_controller/fly_data/mn_joint_map.csv
      the BANC v888 identity of the motor neurons among the M2 network outputs
  webots_world/controllers/nm_api_robot_controller/fly_data/mn_outputs_banc.csv,
  mn_outputs_malecns.csv
      every motor neuron output of the M4 networks (BANC v888 female, male CNS v1.0):
      label, side, effector, peripheral target, DOFs, musculoskeletal units and class
  webots_world/controllers/nm_api_robot_controller/fly_data/sensory_channels.csv
      the sensory channel table of the drosophila_senses_v1 contract (milestone M3)

The headers hold the data only; fly_body.hpp and fly_senses.hpp interpret them. tests.cpp
re-reads the files and fails if the compiled tables differ from them, so rerun this script
after any input changes:

  python3 scripts/gen_fly_body_tables.py
"""

import csv
import json
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / "webots_world/protos/meshes/drosophila_melanogaster/body_spec.json"
SPEC_MALE = ROOT / "webots_world/protos/meshes/drosophila_melanogaster/body_spec_male.json"
PROTOS = (ROOT / "webots_world/protos/DrosophilaMelanogaster.proto",
          ROOT / "webots_world/protos/DrosophilaMelanogasterMale.proto")
CSV = ROOT / "webots_world/controllers/nm_api_robot_controller/fly_data/mn_joint_map.csv"
MN_OUTPUTS = (("banc", ROOT / "webots_world/controllers/nm_api_robot_controller/fly_data/"
               "mn_outputs_banc.csv"),
              ("malecns", ROOT / "webots_world/controllers/nm_api_robot_controller/fly_data/"
               "mn_outputs_malecns.csv"))
MN_OUTPUT_FIELDS = ("label", "cell_type", "side", "effector", "peripheral_target", "dofs",
                    "model_units", "class", "action", "confidence")
OUT = ROOT / "webots_world/controllers/nm_api_robot_controller/fly_body_tables.hpp"
SENSE_CSV = ROOT / "webots_world/controllers/nm_api_robot_controller/fly_data/sensory_channels.csv"
SENSE_OUT = ROOT / "webots_world/controllers/nm_api_robot_controller/fly_sense_tables.hpp"
SENSE_FIELDS = ("group", "label_pattern", "n_channels", "sex", "modality", "banc_field",
                "banc_value", "malecns_types", "confidence")
CSV_FIELDS = ("idx", "actuator", "cell_type_banc", "manc_type", "side", "neuromere",
              "body_part_effector", "peripheral_target", "role", "command_direction",
              "mapping_confidence", "mapping_evidence")


def q(text: str) -> str:
    return json.dumps(text, ensure_ascii=True)


def num(value: float) -> str:
    return repr(float(value))


def arr(values) -> str:
    return "{" + ", ".join(num(v) for v in values) + "}"


def abdomen_capsule(proto: Path):
    """The ABDOMEN solid's capsule collider: centre, unit axis toward the tip (the end
    farther from the abdomen origin) and half length including the cap, abdomen frame (m)."""
    text = proto.read_text()
    at = text.index("DEF ABDOMEN Solid")
    m = re.compile(
        r"boundingObject Group \{ children \[\s*Pose \{ translation (\S+) (\S+) (\S+) "
        r"rotation (\S+) (\S+) (\S+) (\S+) children \[ Capsule \{ height (\S+) radius (\S+)"
    ).search(text, at)
    if not m:
        raise SystemExit(f"{proto.name}: no capsule collider on ABDOMEN")
    c = [float(v) for v in m.groups()[0:3]]
    ax = [float(v) for v in m.groups()[3:6]]
    ang = float(m.group(7))
    h, r = float(m.group(8)), float(m.group(9))
    n = math.sqrt(sum(v * v for v in ax))
    kx, ky, kz = (v / n for v in ax)
    # Rodrigues: the capsule's z axis (Webots R2023+) in the abdomen frame
    cs, sn = math.cos(ang), math.sin(ang)
    z = (0.0, 0.0, 1.0)
    dot = kz
    cross = (ky * z[2] - kz * z[1], kz * z[0] - kx * z[2], kx * z[1] - ky * z[0])
    u = [z[i] * cs + cross[i] * sn + (kx, ky, kz)[i] * dot * (1 - cs) for i in range(3)]
    half = 0.5 * h + r
    ends = [[c[i] + sgn * half * u[i] for i in range(3)] for sgn in (1.0, -1.0)]
    if sum(v * v for v in ends[1]) > sum(v * v for v in ends[0]):
        u = [-v for v in u]
    return c, u, half


def dof_passive(spec: dict) -> list:
    return [d for d in spec["dofs"] if d.get("motor")]


def motor_body_lines(spec: dict, spec_male: dict) -> list:
    """Per-sex constants of the muscle layer (D30, D58). The male spec carries no muscle
    table of its own: it names the female model as its reference and the length ratio, and
    the male is Froude-similar to it (lengths and moment arms x ratio, forces x ratio^3)."""
    ref = spec_male["muscles"]
    if ref.get("female") != spec["muscles"]:
        raise SystemExit("body_spec_male.json: the muscle reference is not body_spec.json's")
    ratio = float(ref["length_ratio_to_reference"])
    if [d["motor"] for d in dof_passive(spec)] != [d["motor"] for d in dof_passive(spec_male)]:
        raise SystemExit("body_spec_male.json: DOFs differ from body_spec.json")
    if [d["motor"] for d in spec["proboscis"]["dofs"]] != \
            [d["motor"] for d in spec_male["proboscis"]["dofs"]]:
        raise SystemExit("body_spec_male.json: proboscis DOFs differ from body_spec.json")
    lines = [
        "// Passive joint elements (model units: N m/rad, N m s/rad) and the motor rating (N m),",
        "// kDofs order, per sex (body_spec.json, body_spec_male.json).",
        "struct DofPassive {",
        "  double stiffness_model;",
        "  double damping_model;",
        "  double max_torque_model;",
        "};",
    ]
    for name, sp in (("kDofPassiveFemale", spec), ("kDofPassiveMale", spec_male)):
        dofs = dof_passive(sp)
        lines.append(f"inline const DofPassive {name}[{len(dofs)}] = {{")
        for d in dofs:
            lines.append(f"    {{{num(d['stiffness_model'])}, {num(d['damping_model'])}, "
                         f"{num(d['max_torque_model'])}}},")
        lines += ["};"]
    for name, sp in (("kProboscisUnitFemale", spec), ("kProboscisUnitMale", spec_male)):
        lines.append(f"inline const double {name}[kProboscisDofCount] = "
                     f"{arr(d['muscle_torque_unit_model'] for d in sp['proboscis']['dofs'])};")
    lines.append("inline const double kWingStripRealMmMale[kWingStrips][2] = {")
    if len(spec_male["wing"]["strips_real_mm"]) != len(spec["wing"]["strips_real_mm"]):
        raise SystemExit("body_spec_male.json: wing strip count differs from body_spec.json")
    for r, c in spec_male["wing"]["strips_real_mm"]:
        lines.append(f"    {{{num(r)}, {num(c)}}},")
    lines += [
        "};",
        "",
        "// Per-sex constants of the muscle layer (0 female, 1 male). The male's musculoskeletal",
        "// legs are the female model Froude-scaled at muscle_length_ratio (D30): tendon lengths",
        "// and moment arms x ratio, peak forces x ratio^3 (muscle_force_ratio).",
        "struct MotorBody {",
        "  const char *sex;",
        "  double mass_real_g;",
        "  double com_real_mm[3];",
        "  double length_ratio;         // body length / the female's",
        "  double muscle_length_ratio;  // musculoskeletal lengths and moment arms / the female's",
        "  double muscle_force_ratio;   // muscle peak forces / the female's",
        "  const DofPassive *dofs;      // kDofs order",
        "  const double *proboscis_unit_model;  // kProboscisDofs order",
        "  double wing_length_real_mm;",
        "  double wing_area_real_mm2;",
        "  double wing_hinge_left_real_mm[3];",
        "  double wing_hinge_right_real_mm[3];",
        "  const double (*wing_strips_real_mm)[2];",
        "};",
        "inline const MotorBody kMotorBodies[2] = {",
    ]
    for sp, dofs, prob, strips, lr, fr in (
            (spec, "kDofPassiveFemale", "kProboscisUnitFemale", "kWingStripRealMm", 1.0, 1.0),
            (spec_male, "kDofPassiveMale", "kProboscisUnitMale", "kWingStripRealMmMale", ratio,
             ratio ** 3)):
        w = sp["wing"]
        lines.append(
            f"    {{{q(sp['sex'])}, {num(sp['total_mass_real_g'])}, {arr(sp['com_real_mm'])}, "
            f"{num(sp.get('length_ratio_to_female', 1.0))}, {num(lr)}, {num(fr)}, {dofs}, {prob}, "
            f"{num(w['length_real_mm'])}, {num(w['area_real_mm2'])}, "
            f"{arr(w['hinge_left_real_mm'])}, {arr(w['hinge_right_real_mm'])}, {strips}}},")
    lines += ["};", ""]
    return lines


def mn_output_lines() -> tuple:
    """The M4 networks' motor neuron outputs, both datasets, in table order."""
    lines = [
        "// Motor neuron outputs of the M4 networks (fly_data/mn_outputs_*.csv, verbatim fields):",
        "// labels MN:<type>[:<class>]:<L|R|U>:<id>, unique across both datasets.",
        "struct MnOutputRow {",
        "  const char *dataset;",
    ]
    lines += [f"  const char *{'cls' if f == 'class' else f};" for f in MN_OUTPUT_FIELDS]
    body, seen, counts = [], set(), {}
    for dataset, path in MN_OUTPUTS:
        rows = list(csv.DictReader(path.open(newline="")))
        counts[dataset] = len(rows)
        for i, row in enumerate(rows):
            if int(row["output_index"]) != i:
                raise SystemExit(f"{path.name}: output_index {row['output_index']} at row {i}")
            if row["label"] in seen:
                raise SystemExit(f"{path.name}: label {row['label']} repeats")
            seen.add(row["label"])
            body.append("    {" + ", ".join([q(dataset)] + [q(row[f]) for f in MN_OUTPUT_FIELDS])
                        + "},")
    lines += ["};", f"inline constexpr int kMnOutputRows = {len(body)};",
              "inline const MnOutputRow kMnOutputs[kMnOutputRows] = {"] + body + ["};", ""]
    return lines, counts


def main() -> None:
    spec = json.loads(SPEC.read_text())
    spec_male = json.loads(SPEC_MALE.read_text())
    rows = list(csv.DictReader(CSV.open(newline="")))
    lines = [
        "// SPDX-FileCopyrightText: masterkiga",
        "// SPDX-License-Identifier: MIT",
        "//",
        "// Licensed under the MIT License. See LICENSE in the project root.",
        "//",
        "// GENERATED by scripts/gen_fly_body_tables.py from body_spec.json and body_spec_male.json",
        "// (tools/drosophila-body, musculoskeletal front leg of Ozdil et al. 2026 in flygym,",
        "// Apache-2.0), fly_data/mn_joint_map.csv and fly_data/mn_outputs_*.csv (BANC v888, Bates",
        "// et al. 2026, and the male CNS v1.0, CC BY 4.0). Do not edit.",
        "#pragma once",
        "",
        "namespace nm_webots::fly {",
        "",
        f"inline constexpr double kBodyScale = {num(spec['scale'])};",
        f"inline constexpr double kBodyMassRealG = {num(spec['total_mass_real_g'])};",
        f"inline constexpr double kComRealMm[3] = {arr(spec['com_real_mm'])};",
        "// Webots joint position = anatomical angle - neutral_rad when true (D17: Webots",
        "// joint springs pull toward position 0, so the PROTO puts joint zero at neutral).",
        "inline constexpr bool kJointZeroIsNeutral = "
        f"{'true' if str(spec.get('joint_zero', '')).startswith('neutral') else 'false'};",
        "",
        "// Body DOFs (motor name, neutral, range, maxTorque in model N m, kinematic flag).",
        "struct DofSpec {",
        "  const char *motor;",
        "  double axis[3];",
        "  double neutral_rad;",
        "  double min_rad;",
        "  double max_rad;",
        "  double max_torque_model;",
        "  bool kinematic;",
        "};",
    ]
    dofs = [d for d in spec["dofs"] if d.get("motor")]
    lines.append(f"inline constexpr int kDofCount = {len(dofs)};")
    lines.append("inline const DofSpec kDofs[kDofCount] = {")
    for d in dofs:
        lines.append(f"    {{{q(d['motor'])}, {arr(d['axis'])}, {num(d['neutral_rad'])}, "
                     f"{num(d['min_rad'])}, {num(d['max_rad'])}, {num(d['max_torque_model'])}, "
                     f"{'true' if d['kinematic'] else 'false'}}},")
    lines += ["};", ""]

    muscles = spec["muscles"]["items"]
    samples = len(next(iter(muscles[0]["samples"].values()))["q_rad"])
    lines += [
        "// Musculoskeletal front-leg muscle-tendon units (real fly: mm, uN). r = -dL/dq in the",
        "// body's joint coordinate; samples vary one DOF over its range, the others at neutral.",
        f"inline constexpr int kMuscleSamples = {samples};",
        "struct MuscleDof {",
        "  const char *dof;  // left front leg motor name (lf_*)",
        "  double r_neutral_mm;",
        "  double q_rad[kMuscleSamples];",
        "  double length_mm[kMuscleSamples];",
        "  double r_mm[kMuscleSamples];",
        "};",
        "struct MuscleGeometry {",
        "  const char *name;",
        "  double peak_force_uN;",
        "  double range[2];",
        "  double lengthrange_mm[2];",
        "  double optimal_length_mm;",
        "  double length_neutral_mm;",
        "  double lmin;",
        "  double lmax;",
        "  double vmax_L0_per_s;",
        "  double fpmax;",
        "  double fvmax;",
        "  int dof_count;",
        "  MuscleDof dofs[3];",
        "  double coxa_tip_delta_mm[3];  // action at neutral (thorax frame: x anterior, y left)",
        "  double ctr_interior_delta_rad;  // > 0: coxa-trochanter opens (extension)",
        "  double fti_interior_delta_rad;  // > 0: femur-tibia opens (extension)",
        "};",
        f"inline constexpr int kMuscleCount = {len(muscles)};",
        "inline const MuscleGeometry kMuscles[kMuscleCount] = {",
    ]
    for m in muscles:
        a = m["action_at_neutral"]
        dof_entries = []
        for dof in m["dofs"]:
            s = m["samples"][dof]
            dof_entries.append(f"{{{q(dof)}, {num(m['r_neutral_mm'][dof])}, {arr(s['q_rad'])}, "
                               f"{arr(s['length_mm'])}, {arr(s['r_mm'])}}}")
        while len(dof_entries) < 3:
            dof_entries.append("{nullptr, 0.0, {}, {}, {}}")
        lines.append(
            f"    {{{q(m['name'])}, {num(m['peak_force_uN'])}, {arr(m['range'])}, "
            f"{arr(m['lengthrange_mm'])}, {num(m['optimal_length_mm'])}, "
            f"{num(m['length_neutral_mm'])}, {num(m['lmin'])}, {num(m['lmax'])}, "
            f"{num(m['vmax_L0_per_s'])}, {num(m['fpmax'])}, {num(m['fvmax'])}, "
            f"{len(m['dofs'])}, {{{', '.join(dof_entries)}}}, {arr(a['coxa_tip_delta_mm'])}, "
            f"{num(a['ctr_interior_delta_rad'])}, {num(a['fti_interior_delta_rad'])}}},")
    lines += ["};", ""]

    wing = spec["wing"]
    strips = wing["strips_real_mm"]
    lines += [
        "// Wing outline (left; the right is its mirror) and hinge positions, real mm.",
        f"inline constexpr double kWingLengthRealMm = {num(wing['length_real_mm'])};",
        f"inline constexpr double kWingAreaRealMm2 = {num(wing['area_real_mm2'])};",
        f"inline constexpr double kWingR2Hat = {num(wing['r2_hat'])};",
        f"inline constexpr double kWingHingeLeftRealMm[3] = {arr(wing['hinge_left_real_mm'])};",
        f"inline constexpr double kWingHingeRightRealMm[3] = {arr(wing['hinge_right_real_mm'])};",
        f"inline constexpr int kWingStrips = {len(strips)};",
        "inline const double kWingStripRealMm[kWingStrips][2] = {",
    ]
    for r, c in strips:
        lines.append(f"    {{{num(r)}, {num(c)}}},")
    lines += ["};", ""]

    prob = spec["proboscis"]
    lines += [
        "// Proboscis muscle torque units (D27): one side's full drive per DOF, model N m.",
        f"inline constexpr double kProboscisSideDrive = {num(prob['side_drive_fraction'])};",
        "struct ProboscisDof {",
        "  const char *motor;",
        "  double muscle_torque_unit_model;",
        "};",
        f"inline constexpr int kProboscisDofCount = {len(prob['dofs'])};",
        "inline const ProboscisDof kProboscisDofs[kProboscisDofCount] = {",
    ]
    for d in prob["dofs"]:
        lines.append(f"    {{{q(d['motor'])}, {num(d['muscle_torque_unit_model'])}}},")
    lines += ["};", ""]
    touch = spec["touch_sensors"]
    lines += [
        "// Labellum contact sensors (TouchSensor, bumper: 1 while the lobe touches a surface).",
        f"inline constexpr int kTouchSensorCount = {len(touch)};",
        "inline const char *const kTouchSensors[kTouchSensorCount] = {"
        + ", ".join(q(t["name"]) for t in touch) + "};",
        f"inline constexpr int kGustatorySiteCount = {len(spec['gustatory_sites'])};",
        "",
    ]

    lines += motor_body_lines(spec, spec_male)
    mn_lines, mn_counts = mn_output_lines()
    lines += mn_lines
    lines += [
        "// mn_joint_map.csv rows, verbatim (identity and documented action).",
        "struct MnCsvRow {",
    ]
    lines += [f"  const char *{field};" for field in CSV_FIELDS]
    lines += ["};", f"inline constexpr int kMnCsvRows = {len(rows)};",
              "inline const MnCsvRow kMnCsv[kMnCsvRows] = {"]
    for row in rows:
        lines.append("    {" + ", ".join(q(row[f]) for f in CSV_FIELDS) + "},")
    lines += ["};", "", "}  // namespace nm_webots::fly", ""]
    OUT.write_text("\n".join(lines))
    print(f"wrote {OUT.relative_to(ROOT)}: {len(dofs)} DOFs, {len(muscles)} muscles, "
          f"{len(strips)} wing strips, {len(prob['dofs'])} proboscis DOFs, "
          f"{len(touch)} touch sensors, {len(rows)} MN rows, "
          f"MN outputs {', '.join(f'{k} {v}' for k, v in mn_counts.items())}")


def write_sense_tables(spec: dict, spec_male: dict) -> None:
    rows = list(csv.DictReader(SENSE_CSV.open(newline="")))
    eyes = spec["eyes"]
    om = eyes["ommatidia"]
    passive = [d for d in spec["dofs"] if d.get("motor")]
    passive_male = [d for d in spec_male["dofs"] if d.get("motor")]
    if [d["motor"] for d in passive] != [d["motor"] for d in passive_male]:
        raise SystemExit("body_spec_male.json: DOFs differ from body_spec.json")
    tarsal = [d for d in spec["dofs"] if not d.get("motor")]
    lines = [
        "// SPDX-FileCopyrightText: masterkiga",
        "// SPDX-License-Identifier: MIT",
        "//",
        "// Licensed under the MIT License. See LICENSE in the project root.",
        "//",
        "// GENERATED by scripts/gen_fly_body_tables.py from fly_data/sensory_channels.csv",
        "// (drosophila_senses_v1; BANC v888/v626, Bates et al. 2026, and the male CNS v1.0,",
        "// CC BY 4.0) and body_spec.json (tools/drosophila-body; NeuroMechFly v2 eye model,",
        "// Apache-2.0). Do not edit.",
        "#pragma once",
        "",
        "#include \"fly_body_tables.hpp\"  // DofPassive, kDofPassiveFemale, kDofPassiveMale",
        "",
        "namespace nm_webots::fly {",
        "",
        "// Sensory channel groups, one per sensory_channels.csv row. label_pattern expands",
        "// {a..b} into one label per integer (zero-padded to the width of a).",
        "struct SenseGroup {",
    ]
    lines += [f"  const char *{f};" if f != "n_channels" else "  int n_channels;" for f in SENSE_FIELDS]
    lines += ["};", f"inline constexpr int kSenseGroupCount = {len(rows)};",
              f"inline constexpr int kSenseChannelCount = {sum(int(r['n_channels']) for r in rows)};",
              "inline const SenseGroup kSenseGroups[kSenseGroupCount] = {"]
    for r in rows:
        vals = [r[f] if f != "n_channels" else None for f in SENSE_FIELDS]
        lines.append("    {" + ", ".join(q(v) if f != "n_channels" else str(int(r[f]))
                                          for f, v in zip(SENSE_FIELDS, vals)) + "},")
    lines += ["};", ""]
    # The strain of the campaniform sensilla is the joint moment the passive joint elements
    # (kDofPassiveFemale/Male in fly_body_tables.hpp) and the muscles leave unbalanced, as a
    # fraction of the joint's torque scale.
    bodies = []
    for sp, proto, dofs_name in ((spec, PROTOS[0], "kDofPassiveFemale"),
                                 (spec_male, PROTOS[1], "kDofPassiveMale")):
        c, u, half = abdomen_capsule(proto)
        bodies.append(f"    {{{q(sp['sex'])}, {num(sp['total_mass_real_g'])}, "
                      f"{num(sp.get('length_ratio_to_female', 1.0))}, {arr(c)}, {arr(u)}, "
                      f"{num(half)}, {dofs_name}}},")
    lines += [
        "",
        "// Per-sex body constants of the sense organs (0 female, 1 male): body_spec*.json and",
        "// each PROTO's abdomen capsule collider (abdomen frame, model m; axis toward the tip).",
        "struct SenseBody {",
        "  const char *sex;",
        "  double mass_real_g;",
        "  double length_ratio;  // body length / the female's",
        "  double abdomen_capsule_centre[3];",
        "  double abdomen_capsule_axis[3];",
        "  double abdomen_capsule_half_length;  // half the height plus the cap radius",
        "  const DofPassive *dofs;",
        "};",
        "inline const SenseBody kSenseBodies[2] = {",
    ] + bodies + ["};"]
    lines += ["", "// Passive tarsal joints (spring only; PositionSensor), leg order lf lm lh rf rm rh.",
              "struct TarsalJoint {", "  const char *sensor;", "  const char *solid;",
              "  double stiffness_model;", "  double damping_model;", "};",
              f"inline constexpr int kTarsalJointCount = {len(tarsal)};",
              "inline const TarsalJoint kTarsalJoints[kTarsalJointCount] = {"]
    for d in tarsal:
        lines.append(f"    {{{q(d['sensor'])}, {q(d['solid'])}, {num(d['stiffness_model'])}, "
                     f"{num(d['damping_model'])}}},")
    lines += ["};", ""]
    cams = eyes["cameras"]
    lines += [
        "// Eye cameras (NeuroMechFly v2 poses) and the ommatidium optical axes in the Webots",
        "// camera frame (x optical axis, y left, z up), the same for both eyes.",
        "struct EyeCamera {",
        "  const char *name;",
        "  const char *def;",
        "  double field_of_view_h_rad;",
        "  int width;",
        "  int height;",
        "};",
        f"inline constexpr int kEyeCameraCount = {len(cams)};",
        "inline const EyeCamera kEyeCameras[kEyeCameraCount] = {",
    ]
    for c in cams:
        lines.append(f"    {{{q(c['name'])}, {q(c['def'])}, {num(c['field_of_view_h_rad'])}, "
                     f"{c['width']}, {c['height']}}},")
    hidden = eyes["hidden_from_eyes"]
    lines += ["};",
              f"inline constexpr int kEyeHiddenCount = {len(hidden)};",
              "inline const char *const kEyeHidden[kEyeHiddenCount] = {"
              + ", ".join(q(h) for h in hidden) + "};",
              f"inline constexpr double kOmmatidiumAcceptanceFwhmDeg = {num(eyes['acceptance_fwhm_deg'])};",
              "struct Ommatidium {", "  double dir[3];", "  bool pale;", "};",
              f"inline constexpr int kOmmatidiumCount = {len(om)};",
              "inline const Ommatidium kOmmatidia[kOmmatidiumCount] = {"]
    for o in om:
        lines.append(f"    {{{arr(o['dir_cam'])}, {'true' if o['type'] == 'pale' else 'false'}}},")
    lines += ["};", "", "}  // namespace nm_webots::fly", ""]
    SENSE_OUT.write_text("\n".join(lines))
    print(f"wrote {SENSE_OUT.relative_to(ROOT)}: {len(rows)} channel groups, "
          f"{sum(int(r['n_channels']) for r in rows)} channels, {len(om)} ommatidia, "
          f"{len(tarsal)} tarsal joints")


if __name__ == "__main__":
    main()
    write_sense_tables(json.loads(SPEC.read_text()), json.loads(SPEC_MALE.read_text()))
