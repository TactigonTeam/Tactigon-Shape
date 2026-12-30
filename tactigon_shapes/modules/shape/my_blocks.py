#********************************************************************************
# Copyright (c) 2025 Next Industries s.r.l.
#
# This program and the accompanying materials are made available under the
# terms of the Apache 2.0 which is available at http://www.apache.org/licenses/LICENSE-2.0
#
# SPDX-License-Identifier: Apache-2.0
#
# Project Name:
# Tactigon Soul - Shape
# 
# Release date: 30/09/2025
# Release version: 1.0
#
# Contributors:
# - Massimiliano Bellino
# - Stefano Barbareschi
#********************************************************************************/

"""User blocks ("I miei blocchi"): one JSON file per block, no code inside.

A file only declares what the block does (send / when), on which topic, with which
message and with which text. The code is always written by SHAPE.
"""

import json
import re

from pathlib import Path
from typing import Any, Callable

SCHEMA = "shape-block-2"
ACTIONS = ("send", "when")
INTEGERS = ("int8", "int16", "int32", "int64", "uint8", "uint16", "uint32", "uint64")
FIELD_TYPES = ("string", "bool", *INTEGERS, "float32", "float64")
TRANSFORMS = {"uppercase": "UPPERCASE", "lowercase": "LOWERCASE"}  # existing SHAPE text block
REQUIRED = {"schema", "id", "action", "topic", "message_type", "fields", "label"}
MAX_LABEL = 80
MAX_FIELDS = 12
MAX_FILE_BYTES = 8192

_ID = re.compile(r"[a-z][a-z0-9_]{2,40}")
_TOPIC = re.compile(r"/?[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*")
_MESSAGE = re.compile(r"[a-z][a-z0-9_]*/[A-Z][A-Za-z0-9]*")
_FIELD = re.compile(r"[a-z][a-z0-9_]*")
_PATH = re.compile(r"[a-z][a-z0-9_]*(\.[a-z][a-z0-9_]*){1,3}")  # a value inside another one, e.g. p1.x
_VALUE = re.compile(r"[A-Za-z0-9_.-]{1,40}")


class InvalidBlock(ValueError):
    """The declared block cannot be shown in the toolbox."""


def _check_keys(what: str, data: Any, required: set[str], optional: set[str]) -> None:
    if not isinstance(data, dict):
        raise InvalidBlock(f"{what} must be a JSON object")
    missing, unknown = required - data.keys(), data.keys() - required - optional
    if missing or unknown:
        raise InvalidBlock(f"{what}: missing {sorted(missing)}, unknown {sorted(unknown)}")


def _match(what: str, pattern: re.Pattern, value: Any) -> None:
    if not isinstance(value, str) or not pattern.fullmatch(value):
        raise InvalidBlock(f"{what} is not valid: {value!r}")


def validate_block(data: Any) -> dict[str, Any]:
    """Returns the block if every field is valid, otherwise raises InvalidBlock."""
    _check_keys("block", data, REQUIRED, {"transform", "each"})
    if data["schema"] != SCHEMA:
        raise InvalidBlock(f"schema must be {SCHEMA}")
    _match("id", _ID, data["id"])
    _match("topic", _TOPIC, data["topic"])
    _match("message_type", _MESSAGE, data["message_type"])
    if data["action"] not in ACTIONS:
        raise InvalidBlock(f"action must be one of {', '.join(ACTIONS)}")

    if "each" in data:  # the field with the list: the block is repeated for every item
        if data["action"] != "when":
            raise InvalidBlock("each is only for a block that receives")
        _match("each", _FIELD, data["each"])

    fields = data["fields"]
    if not isinstance(fields, list) or len(fields) > MAX_FIELDS:
        raise InvalidBlock(f"fields: a list of at most {MAX_FIELDS}")
    for f in fields:
        _check_keys("field", f, {"name", "type"}, {"values", "path"})
        _match("field name", _FIELD, f["name"])
        if "path" in f:
            if data["action"] != "when":
                raise InvalidBlock(f"field {f['name']}: path is only for a block that receives")
            _match(f"path of {f['name']}", _PATH, f["path"])
        if f["type"] not in FIELD_TYPES:
            raise InvalidBlock(f"field {f['name']}: type {f['type']!r} is not supported")
        if "values" in f:
            if f["type"] != "string" or not isinstance(f["values"], list) or not 1 < len(f["values"]) <= 30:
                raise InvalidBlock(f"field {f['name']}: values are for a text, from 2 to 30")
            for value in f["values"]:
                _match(f"value of {f['name']}", _VALUE, value)
    if len({f["name"] for f in fields}) != len(fields):
        raise InvalidBlock("two fields have the same name")

    if "transform" in data and (data["transform"] not in TRANSFORMS or not accepts_transform(data)):
        raise InvalidBlock("transform cannot be used in this block")

    label = data["label"]
    # "%" is a placeholder for Blockly
    if not isinstance(label, str) or not label.strip() or len(label) > MAX_LABEL or "%" in label or not label.isprintable():
        raise InvalidBlock(f"label: from 1 to {MAX_LABEL} characters, without % and line breaks")

    return dict(data)


def accepts_transform(block: dict[str, Any]) -> bool:
    return block["action"] == "send" and any(f["type"] == "string" and "values" not in f for f in block["fields"])


def load_blocks(
    folder: str | Path, unavailable: Callable[[dict[str, Any]], str | None] | None = None
) -> tuple[list[dict[str, Any]], list[str]]:
    """Reads the folder. A wrong file is refused and reported, the others are still loaded."""
    blocks: dict[str, dict[str, Any]] = {}
    errors: list[str] = []

    for file in sorted(Path(folder).glob("*.json")):
        try:
            if file.stat().st_size > MAX_FILE_BYTES:
                raise InvalidBlock("the file is too large")
            block = validate_block(json.loads(file.read_text(encoding="utf-8")))
            if block["id"] in blocks:
                raise InvalidBlock(f"id {block['id']} is already used by another file")
            if unavailable and (reason := unavailable(block)):
                raise InvalidBlock(reason)
            blocks[block["id"]] = block
        except (OSError, ValueError, RecursionError) as e:
            errors.append(f"{file.name}: {e}")

    return list(blocks.values()), errors


def save_block(folder: str | Path, data: dict[str, Any]) -> None:
    """Writes one block. The file is replaced only when the new one is complete."""
    block = validate_block(data)
    path = Path(folder)
    path.mkdir(parents=True, exist_ok=True)
    temporary = path / f"{block['id']}.tmp"
    temporary.write_text(json.dumps(block, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    temporary.replace(path / f"{block['id']}.json")


def can_run_alone(blocks: list[dict[str, Any]]) -> bool:
    """Only plain text is sent without asking: any other message may move a machine."""
    return all(b["message_type"] == "std_msgs/String" for b in blocks if b["action"] == "send")


def trial_program(blocks: list[dict[str, Any]]) -> dict:
    """A small program: shows what the node answers and, only if can_run_alone, sends a text every 2 seconds."""
    body: dict = {"type": "shapes_sleep", "inputs": {"NUM": {"block": {"type": "math_number", "fields": {"NUM": 2}}}}}
    if can_run_alone(blocks):
        for b in reversed([b for b in blocks if b["action"] == "send"]):
            value: dict = {"type": "text", "fields": {"TEXT": "ciao"}}
            if "transform" in b:
                value = {"type": "text_changeCase", "fields": {"CASE": TRANSFORMS[b["transform"]]}, "inputs": {"TEXT": {"block": value}}}
            body = {"type": f"my_block_{b['id']}", "inputs": {"data": {"block": value}}, "next": {"block": body}}

    top = [
        {"type": "tactigon_shape_setup", "x": 30, "y": 30, "deletable": False},
        {"type": "tactigon_shape_function", "x": 30, "y": 130, "deletable": False, "inputs": {"BODY": {"block": body}}},
    ]
    variables = []
    y = 270 + 40 * len(blocks)
    for i, b in enumerate((b for b in blocks if b["action"] == "when"), 1):
        parts: list[dict] = []
        names = {}
        for f in b["fields"]:
            name = f"risposta_{f['name']}" + (f"_{i}" if i > 1 else "")
            variables.append({"name": name, "id": name})
            names[f["name"]] = {"id": name}
            value = {"type": "variables_get", "fields": {"VAR": {"id": name}}}
            parts += [{"type": "text", "fields": {"TEXT": f" {f['name']}="}}, value] if len(b["fields"]) > 1 else [value]
        show: dict | None = None
        if parts:  # one line for each message: "id=5 p1_x=100 ..."
            text = parts[0] if len(parts) == 1 else {
                "type": "text_join", "extraState": {"itemCount": len(parts)}, "inline": True,
                "inputs": {f"ADD{n}": {"block": part} for n, part in enumerate(parts)},
            }
            show = {"type": "tactigon_shape_debug", "inputs": {"TEXT": {"block": text}}}
        block = {"type": f"my_block_{b['id']}", "x": 30, "y": y, "fields": names}
        top.append({**block, "inputs": {"function": {"block": show}}} if show else block)
        y += 140 + 35 * len({f.get("path", "").split(".")[0] for f in b["fields"]})
    top.append({"type": "tactigon_shape_close", "x": 30, "y": y, "deletable": False})

    return {"blocks": {"languageVersion": 0, "blocks": top}, "variables": variables}
