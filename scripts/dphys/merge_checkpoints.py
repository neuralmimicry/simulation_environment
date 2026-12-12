#!/usr/bin/env python3
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Merge the distributed world's checkpoints into one world file (rollback).

The coordinator's state file (--state-file) keeps the latest checkpoint of
every body: the node as its owning worker exported it, with pose, hidden
joint positions and velocities. This tool writes them into a single-process
world file, so a rollback from distributed physics to nm-webots-shared-world
keeps every robot's and prop's pose instead of starting from the last
single-process save.

    merge_checkpoints.py --state coordinator-state.json --world base.wbt --out merged.wbt
        [--protos-from worker_world.wbt] [--check]

- A body is matched by its robot name (``name "AARNN_..."``) or, for props,
  by its DEF name, as the worker agent names them.
- Its node in the base world is replaced by the checkpoint. The base's DEF
  name is kept if the export dropped it. A checkpoint taken before the
  body's controller started (a start-up seed names controller "<none>")
  gets the base node's controller back.
- Bodies in the state but not in the base world are appended. PROTOs they
  use must be declared in the base world or in --protos-from (a worker world
  declares every robot PROTO), or the merge stops.
- Everything else in the base world (scenery, WorldInfo, the order of nodes)
  is kept byte for byte.

Prints a JSON summary. Exit status: 0 merged, 1 bad input, 2 missing PROTO
declarations.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
from dataclasses import dataclass, field

ROBOT_PREFIX = "AARNN_"
# Node types that need no EXTERNPROTO (built-in Webots nodes a body may be).
BUILTIN_TYPES = {"Solid", "Robot", "Pose", "Transform", "Group", "Charger", "Fluid", "Track"}
_IDENT = re.compile(r"[A-Za-z_][A-Za-z0-9_+\-]*")


@dataclass
class Node:
    start: int  # index of DEF (or of the type name) in the text
    end: int  # index just past the closing brace
    type: str
    def_name: str | None
    fields: dict[str, tuple[int, int, str]] = field(default_factory=dict)  # top-level string fields

    def entity(self) -> str | None:
        name = self.fields.get("name")
        if name is not None and name[2].startswith(ROBOT_PREFIX):
            return name[2]
        return self.def_name


@dataclass
class World:
    text: str
    nodes: list[Node]
    externprotos: list[tuple[int, int, str]]  # (start, end, url) of each declaration line


class ParseError(ValueError):
    pass


def _skip_space(text: str, i: int) -> int:
    n = len(text)
    while i < n:
        c = text[i]
        if c == "#":
            j = text.find("\n", i)
            i = n if j < 0 else j + 1
        elif c in " \t\r\n,":
            i += 1
        else:
            break
    return i


def _string_end(text: str, i: int) -> int:
    """Index just past the string starting at text[i] == '"'."""
    j = i + 1
    n = len(text)
    while j < n:
        if text[j] == "\\":
            j += 2
            continue
        if text[j] == '"':
            return j + 1
        j += 1
    raise ParseError(f"unterminated string at {i}")


def _unquote(raw: str) -> str:
    return re.sub(r"\\(.)", r"\1", raw[1:-1])


def _block_end(text: str, i: int) -> tuple[int, dict[str, tuple[int, int, str]]]:
    """text[i] == '{': index past the matching '}', and the block's top-level
    string fields (name -> (start, end, value) of the quoted value)."""
    depth = 0
    n = len(text)
    fields: dict[str, tuple[int, int, str]] = {}
    pending: str | None = None  # identifier at depth 1 that may be a field name
    j = i
    while j < n:
        c = text[j]
        if c == "#":
            k = text.find("\n", j)
            j = n if k < 0 else k + 1
            continue
        if c == '"':
            k = _string_end(text, j)
            if depth == 1 and pending is not None and pending not in fields:
                fields[pending] = (j, k, _unquote(text[j:k]))
            pending = None
            j = k
            continue
        if c in "{[":
            depth += 1
            pending = None
        elif c in "}]":
            depth -= 1
            pending = None
            if depth == 0:
                return j + 1, fields
        elif depth == 1:
            m = _IDENT.match(text, j)
            if m:
                pending = m.group(0)
                j = m.end()
                continue
        j += 1
    raise ParseError(f"unbalanced braces from {i}")


def parse_world(text: str) -> World:
    nodes: list[Node] = []
    protos: list[tuple[int, int, str]] = []
    i = _skip_space(text, 0)
    n = len(text)
    while i < n:
        m = _IDENT.match(text, i)
        if not m:
            raise ParseError(f"unexpected {text[i:i + 20]!r} at {i}")
        word = m.group(0)
        if word in ("EXTERNPROTO", "IMPORTABLE"):
            start = i
            j = m.end()
            if word == "IMPORTABLE":
                j = _skip_space(text, j)
                m2 = _IDENT.match(text, j)
                if not m2 or m2.group(0) != "EXTERNPROTO":
                    raise ParseError(f"IMPORTABLE without EXTERNPROTO at {i}")
                j = m2.end()
            j = _skip_space(text, j)
            if j >= n or text[j] != '"':
                raise ParseError(f"EXTERNPROTO without a URL at {i}")
            k = _string_end(text, j)
            protos.append((start, k, _unquote(text[j:k])))
            i = _skip_space(text, k)
            continue
        start = i
        def_name = None
        j = m.end()
        if word == "DEF":
            j = _skip_space(text, j)
            m2 = _IDENT.match(text, j)
            if not m2:
                raise ParseError(f"DEF without a name at {i}")
            def_name = m2.group(0)
            j = _skip_space(text, m2.end())
            m3 = _IDENT.match(text, j)
            if not m3:
                raise ParseError(f"DEF {def_name} without a node at {i}")
            word = m3.group(0)
            j = m3.end()
        elif word == "USE":
            j = _skip_space(text, j)
            m2 = _IDENT.match(text, j)
            i = _skip_space(text, m2.end() if m2 else j)
            continue
        j = _skip_space(text, j)
        if j >= n or text[j] != "{":
            raise ParseError(f"node {word} without a body at {start}")
        end, fields = _block_end(text, j)
        nodes.append(Node(start, end, word, def_name, fields))
        i = _skip_space(text, end)
    return World(text, nodes, protos)


def parse_node(text: str) -> Node:
    world = parse_world(text.strip())
    if len(world.nodes) != 1:
        raise ParseError(f"a checkpoint must hold one node, not {len(world.nodes)}")
    return world.nodes[0]


def proto_name(url: str) -> str:
    return os.path.basename(url.split("?", 1)[0])[: -len(".proto")] if url.endswith(".proto") else url


def fix_checkpoint(wbt: str, base: Node | None, base_text: str) -> str:
    """Keep the base node's DEF name and controller where the export lost them."""
    wbt = wbt.strip()
    node = parse_node(wbt)
    if base is not None:
        base_ctrl = base.fields.get("controller")
        ctrl = node.fields.get("controller")
        if ctrl is not None and ctrl[2] == "<none>" and base_ctrl is not None and base_ctrl[2] != "<none>":
            # The seed was exported before its deferred controller started.
            wbt = wbt[:ctrl[0]] + base_text[base_ctrl[0]:base_ctrl[1]] + wbt[ctrl[1]:]
        if base.def_name and node.def_name is None:
            wbt = f"DEF {base.def_name} {wbt}"
    return wbt


def merge(base_text: str, checkpoints: dict[str, str], protos_from: str | None = None) -> tuple[str, dict]:
    world = parse_world(base_text)
    by_entity = {nd.entity(): nd for nd in world.nodes if nd.entity()}
    declared = {proto_name(url) for _s, _e, url in world.externprotos}
    extra_decls = parse_world(protos_from).externprotos if protos_from else []
    extra_by_name = {proto_name(url): protos_from[s:e] for s, e, url in extra_decls} if protos_from else {}
    replacements: list[tuple[int, int, str]] = []
    appended: list[str] = []
    new_decls: list[str] = []
    missing: list[str] = []
    summary: dict = {"replaced": [], "appended": [], "kept": [], "missing_protos": []}
    for name in sorted(checkpoints):
        base = by_entity.get(name)
        text = fix_checkpoint(checkpoints[name], base, base_text)
        node_type = parse_node(text).type
        if base is not None:
            if node_type != base.type and node_type not in declared and node_type not in BUILTIN_TYPES:
                (new_decls if node_type in extra_by_name else missing).append(node_type)
            replacements.append((base.start, base.end, text))
            summary["replaced"].append(name)
        else:
            if node_type not in declared and node_type not in BUILTIN_TYPES:
                (new_decls if node_type in extra_by_name else missing).append(node_type)
            appended.append(text)
            summary["appended"].append(name)
    summary["kept"] = sorted(e for e in by_entity if e not in checkpoints)
    if missing:
        summary["missing_protos"] = sorted(set(missing))
        return base_text, summary
    out = base_text
    for start, end, text in sorted(replacements, reverse=True):
        out = out[:start] + text + out[end:]
    if appended:
        out = out.rstrip("\n") + "\n" + "\n".join(appended) + "\n"
    decls = [extra_by_name[t] for t in sorted(set(new_decls))]
    if decls:
        # New declarations go after the base world's last EXTERNPROTO line
        # (or after the header comment when it has none).
        if world.externprotos:
            at = max(e for _s, e, _u in world.externprotos)
        else:
            first = out.find("\n")
            at = first if first >= 0 else len(out)
        out = out[:at] + "\n" + "\n".join(decls) + out[at:]
        summary["added_protos"] = sorted(set(new_decls))
    return out, summary


def load_checkpoints(path: str) -> dict[str, str]:
    with open(path, encoding="utf-8") as f:
        doc = json.load(f)
    cps = doc.get("checkpoints")
    if not isinstance(cps, dict):
        raise ValueError(f"{path} holds no checkpoints")
    out = {}
    for name, value in cps.items():
        if not (isinstance(value, list) and len(value) == 2 and isinstance(value[1], str)):
            raise ValueError(f"bad checkpoint for {name} in {path}")
        out[name] = value[1]
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    ap.add_argument("--state", required=True, help="the coordinator's state file")
    ap.add_argument("--world", required=True, help="the single-process world to merge into")
    ap.add_argument("--out", help="merged world (required unless --check)")
    ap.add_argument("--protos-from", help="a world declaring PROTOs the base lacks (a worker world)")
    ap.add_argument("--check", action="store_true", help="report only; write nothing")
    args = ap.parse_args(argv)
    if not args.check and not args.out:
        ap.error("--out is required unless --check")
    try:
        checkpoints = load_checkpoints(args.state)
        with open(args.world, encoding="utf-8") as f:
            base = f.read()
        protos = None
        if args.protos_from:
            with open(args.protos_from, encoding="utf-8") as f:
                protos = f.read()
        merged, summary = merge(base, checkpoints, protos)
    except (OSError, ValueError) as e:
        print(json.dumps({"error": str(e)}))
        return 1
    print(json.dumps(summary, indent=1))
    if summary["missing_protos"]:
        return 2
    if not args.check:
        tmp = f"{args.out}.tmp.{os.getpid()}"
        with open(tmp, "w", encoding="utf-8") as f:
            f.write(merged)
        os.replace(tmp, args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
