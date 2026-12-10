#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License. See LICENSE in the project root.
"""Physics statistics of plain (template-free) Webots PROTO files.

Counts what drives ODE cost per body: dynamic solids (Solid with Physics),
joints and how many join two dynamic solids, collision primitives in
boundingObject subtrees, devices and the mass range.
"""
import re
import sys
from collections import Counter

TOKEN = re.compile(r'"(?:\\.|[^"\\])*"|[{}\[\]]|[^\s{}\[\]"]+')
GEOMETRY = {"Sphere", "Box", "Capsule", "Cylinder", "Plane", "Mesh", "IndexedFaceSet",
            "ElevationGrid", "Cone"}
JOINTS = {"HingeJoint", "Hinge2Joint", "BallJoint", "SliderJoint"}
DEVICES = {"RotationalMotor", "LinearMotor", "PositionSensor", "TouchSensor", "Camera",
           "InertialUnit", "Gyro", "Accelerometer", "DistanceSensor", "LightSensor",
           "GPS", "Compass", "Receiver", "Emitter", "LED"}


def tokens(text):
    out = []
    for line in text.splitlines():
        # strip comments outside strings
        cleaned, in_str, i = [], False, 0
        while i < len(line):
            ch = line[i]
            if ch == '"' and (i == 0 or line[i - 1] != "\\"):
                in_str = not in_str
            if ch == "#" and not in_str:
                break
            cleaned.append(ch)
            i += 1
        out.extend(TOKEN.findall("".join(cleaned)))
    return out


class Node:
    def __init__(self, type_):
        self.type = type_
        self.fields = {}

    def walk(self):
        yield self
        for value in self.fields.values():
            for child in value if isinstance(value, list) else [value]:
                if isinstance(child, Node):
                    yield from child.walk()


def parse_value(toks, i):
    tok = toks[i]
    if tok == "DEF":
        return parse_value(toks, i + 2)
    if tok == "USE":
        return ("USE", toks[i + 1]), i + 2
    if tok == "IS":
        return ("IS", toks[i + 1]), i + 2
    if tok == "[":
        items, i = [], i + 1
        while toks[i] != "]":
            item, i = parse_value(toks, i)
            items.append(item)
        return items, i + 1
    if i + 1 < len(toks) and toks[i + 1] == "{" and re.match(r"^[A-Z]\w*$", tok):
        node, i = Node(tok), i + 2
        while toks[i] != "}":
            name = toks[i]
            value, i = parse_value(toks, i + 1)
            node.fields[name] = value
        return node, i + 1
    # scalar value: one or more numbers, booleans, strings or NULL, up to the
    # next field name or the end of the node / list
    values = [tok]
    i += 1
    while i < len(toks) and toks[i] not in ("}", "]", "[", "{") and not re.match(r"^[a-z]\w*$", toks[i]):
        values.append(toks[i])
        i += 1
    return " ".join(values), i


def parse_proto(text):
    toks = tokens(text)
    start = toks.index("PROTO")
    depth, i = 0, start + 2
    # skip the interface [ ... ]
    while True:
        if toks[i] == "[":
            depth += 1
        elif toks[i] == "]":
            depth -= 1
            if depth == 0:
                break
        i += 1
    assert toks[i + 1] == "{"
    body, _ = parse_value(toks, i + 2)
    return body


def has_physics(node):
    return isinstance(node.fields.get("physics"), Node)


def stats(root):
    c = Counter()
    masses = []
    for node in root.walk():
        if node.type in ("Solid", "Robot"):
            c["solids"] += 1
            if has_physics(node):
                c["dynamic_solids"] += 1
                mass = node.fields["physics"].fields.get("mass")
                try:
                    if mass is not None and float(mass) > 0:
                        masses.append(float(mass))
                except ValueError:
                    pass
            bo = node.fields.get("boundingObject")
            if isinstance(bo, Node):
                c["solids_with_collision"] += 1
                for g in bo.walk():
                    if g.type in GEOMETRY:
                        c["collision_" + g.type] += 1
                        c["collision_primitives"] += 1
        if node.type in JOINTS:
            c["joints"] += 1
            end = node.fields.get("endPoint")
            if isinstance(end, Node) and has_physics(end):
                c["dynamic_joints"] += 1
        if node.type in DEVICES:
            c["dev_" + node.type] += 1
        if node.type == "ImmersionProperties":
            c["immersion"] += 1
    return c, masses


def main():
    for path in sys.argv[1:]:
        c, masses = stats(parse_proto(open(path).read()))
        name = path.rsplit("/", 1)[-1]
        mass = (f" mass_total={sum(masses):.3g}kg mass_min={min(masses):.3g}kg "
                f"mass_max={max(masses):.3g}kg ratio={max(masses)/min(masses):.0f}") if masses else ""
        print(name + mass)
        for key in sorted(c):
            print(f"  {key}={c[key]}")


if __name__ == "__main__":
    main()
