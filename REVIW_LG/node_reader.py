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

"""Reads a ROS 2 node folder and proposes the blocks to use it.

The code of the node is only parsed, never imported or executed. What cannot be found
with certainty is reported, never guessed. Three sources: the Python code (topics and
messages), the .msg files (fields), the README of the node (meaning and allowed values).
"""

import ast
import hashlib
import json
import re

from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

from tactigon_shapes.modules.shape.my_blocks import FIELD_TYPES, SCHEMA, TRANSFORMS, InvalidBlock, accepts_transform, validate_block

# What the node does -> what the user can do with a block
CALLS = {"create_subscription": "send", "create_publisher": "when"}
STD_FIELDS = {"String": "string", "Bool": "bool"} | {t.capitalize().replace("Uint", "UInt"): t for t in FIELD_TYPES if t[-1].isdigit()}
MAX_FILE_BYTES = 512 * 1024
IMAGE_MESSAGES = ("sensor_msgs/Image", "sensor_msgs/CompressedImage")
IMAGES = "sono immagini, per ora non c'è un blocco"

_MSG_FIELD = re.compile(r"([A-Za-z][\w/]*)(\[[^\]]*\])?\s+([a-z]\w*)(?:\s+[^=\s].*)?")
_MSG_CONSTANT = re.compile(r"[a-z]\w*\s+[A-Z]\w*\s*=.*")
_README_VALUES = re.compile(r'^\s*string\s+(\w+)\s+#\s*("[^"]+"(?:\s*\|\s*"[^"]+")+)\s*$', re.M)


@dataclass
class Proposal:
    node: str
    blocks: list[dict[str, Any]] = field(default_factory=list)
    refused: list[str] = field(default_factory=list)
    meanings: dict[str, str] = field(default_factory=dict)  # topic -> text of the README


def list_nodes(folder: str | Path) -> list[str]:
    return sorted(p.parent.name for p in Path(folder).glob("*/package.xml"))


# --- the code of the node

def _parse(node_path: Path) -> list[ast.Module]:
    trees = []
    for file in sorted(node_path.rglob("*.py")):
        if "test" in file.relative_to(node_path).parts[:-1] or file.stat().st_size > MAX_FILE_BYTES:
            continue
        trees.append(ast.parse(file.read_text(encoding="utf-8")))
    return trees


def _config(node_path: Path) -> dict:
    """Values of the JSON files next to package.xml. A key with two different values is dropped."""
    values: dict = {}
    ambiguous = set()
    for file in sorted(node_path.glob("*.json")):
        data = json.loads(file.read_text(encoding="utf-8"))
        for key, value in data.items() if isinstance(data, dict) else ():
            if key in values and values[key] != value:
                ambiguous.add(key)
            values[key] = value
    return {k: v for k, v in values.items() if k not in ambiguous}


def _constants(tree: ast.Module) -> dict[str, str]:
    found: dict[str, list[str]] = {}
    for item in tree.body:
        if isinstance(item, ast.Assign) and isinstance(item.value, ast.Constant) and isinstance(item.value.value, str):
            for target in item.targets:
                if isinstance(target, ast.Name):
                    found.setdefault(target.id, []).append(item.value.value)
    return {name: values[0] for name, values in found.items() if len(values) == 1}


def _config_keys(trees: list[ast.Module]) -> dict[str, str]:
    """Attribute of the config class -> key of the JSON file, as written in its FromJSON."""
    keys: dict[str, str] = {}
    for cls in (c for t in trees for c in ast.walk(t) if isinstance(c, ast.ClassDef)):
        fields = [s.target.id for s in cls.body if isinstance(s, ast.AnnAssign) and isinstance(s.target, ast.Name)]
        for method in (m for m in cls.body if isinstance(m, ast.FunctionDef) and m.name == "FromJSON"):
            for call in (c for c in ast.walk(method) if isinstance(c, ast.Call) and getattr(c.func, "id", "") == "cls"):
                args = list(zip(fields, call.args)) + [(k.arg, k.value) for k in call.keywords if k.arg]
                for name, value in args:
                    if key := _json_key(value):
                        keys[name] = key
    return keys


def _json_key(value: ast.expr) -> str | None:
    """json.get("key", ...) or json["key"]"""
    if isinstance(value, ast.Call) and getattr(value.func, "attr", "") == "get" and value.args:
        value = value.args[0]
    elif isinstance(value, ast.Subscript):
        value = value.slice
    else:
        return None
    return value.value if isinstance(value, ast.Constant) and isinstance(value.value, str) else None


def _topic(expr: ast.expr, constants: dict[str, str], keys: dict[str, str], config: dict) -> str | None:
    if isinstance(expr, ast.Constant):
        value = expr.value
    elif isinstance(expr, ast.Name):
        value = constants.get(expr.id)
    elif isinstance(expr, ast.Attribute) and isinstance(expr.value, ast.Attribute) and expr.value.attr == "config":
        value = config.get(keys.get(expr.attr, ""))  # self.config.<attribute>
    else:
        value = None
    return value if isinstance(value, str) else None


def _imports(tree: ast.Module) -> dict[str, str]:
    """Name used in the file -> message ("pkg/Type") or message module ("pkg")."""
    names = {}
    for item in ast.walk(tree):
        if isinstance(item, ast.ImportFrom) and item.module and item.module.endswith(".msg"):
            for a in item.names:
                names[a.asname or a.name] = f"{item.module.removesuffix('.msg')}/{a.name}"
        elif isinstance(item, ast.Import):
            for a in item.names:
                if a.asname and a.name.endswith(".msg"):
                    names[a.asname] = a.name.removesuffix(".msg")
    return names


def _message(expr: ast.expr, imports: dict[str, str]) -> str | None:
    if isinstance(expr, ast.Name):
        found = imports.get(expr.id, "")
        return found if "/" in found else None
    if isinstance(expr, ast.Attribute) and isinstance(expr.value, ast.Name) and expr.value.id in imports:
        return f"{imports[expr.value.id]}/{expr.attr}"
    return None


def _argument(call: ast.Call, position: int, name: str) -> ast.expr | None:
    if len(call.args) > position:
        return call.args[position]
    return next((k.value for k in call.keywords if k.arg == name), None)


# --- the messages

def _fields(folder: Path, message: str, level: int = 0) -> list[dict[str, Any]]:
    """The values of a message. A value inside another one has a path: p1.x becomes p1_x."""
    package, name = message.split("/")
    if package == "std_msgs" and name in STD_FIELDS:
        return [{"name": "data", "type": STD_FIELDS[name]}]

    file = folder.parent / "msgs" / package / "msg" / f"{name}.msg"
    if not file.is_file():
        raise InvalidBlock(IMAGES if message in IMAGE_MESSAGES else f"non so ancora usare il messaggio {message}")
    fields = []
    for kind, is_list, name in _lines(file, message):
        if is_list:
            raise InvalidBlock(f"non so ancora usare l'elenco «{name}» del messaggio {message}")
        if kind in FIELD_TYPES:
            fields.append({"name": name, "type": kind})
        elif level == 3:
            raise InvalidBlock(f"il messaggio {message} ha troppi livelli")
        else:
            for f in _fields(folder, kind if "/" in kind else f"{package}/{kind}", level + 1):
                fields.append({"name": f"{name}_{f['name']}", "type": f["type"], "path": f"{name}.{f.get('path', f['name'])}"})
    return fields


def _lines(file: Path, message: str) -> list[tuple[str, bool, str]]:
    """Type, is it a list, name."""
    found = []
    for line in file.read_text(encoding="utf-8").splitlines():
        line = line.split("#")[0].strip()
        if not line or line == "---" or _MSG_CONSTANT.fullmatch(line):
            continue
        match = _MSG_FIELD.fullmatch(line)
        if not match:
            raise InvalidBlock(f"non so leggere «{line}» nel messaggio {message}")
        found.append((match[1], bool(match[2]), match[3]))
    return found


def _list_of(folder: Path, message: str) -> tuple[str, str] | None:
    """If the message is only a list of other messages: the name of the list and the message of one item."""
    package, name = message.split("/")
    file = folder.parent / "msgs" / package / "msg" / f"{name}.msg"
    lines = _lines(file, message) if file.is_file() else []
    if len(lines) != 1 or not lines[0][1] or lines[0][0] in FIELD_TYPES:
        return None
    kind, _, name = lines[0]
    return name, kind if "/" in kind else f"{package}/{kind}"


# --- the README

def _readme(node_path: Path) -> str:
    file = node_path / "README.md"
    return file.read_text(encoding="utf-8") if file.is_file() and file.stat().st_size < MAX_FILE_BYTES else ""


def _allowed_values(readme: str) -> dict[str, list[str]]:
    """string wrist_state  # "HORIZONTAL" | "VERTICAL". A name with two different lists is dropped."""
    found: dict[str, set[tuple[str, ...]]] = {}
    for name, values in _README_VALUES.findall(readme):
        found.setdefault(name, set()).add(tuple(re.findall(r'"([^"]+)"', values)))
    return {name: list(next(iter(lists))) for name, lists in found.items() if len(lists) == 1}


def _meanings(readme: str, topics: set[str]) -> dict[str, str]:
    """Rows of the tables that start with a topic: the last cell says what it does."""
    found = {}
    for line in readme.splitlines():
        cells = [c.strip().replace("`", "") for c in line.strip().strip("|").split("|")]
        if line.strip().startswith("|") and len(cells) > 1 and cells[0] in topics:
            found.setdefault(cells[0], cells[-1][:160])
    return found


# --- the proposal

def _block_id(node: str, action: str, topic: str, transform: str = "") -> str:
    name = re.sub(r"[^a-z0-9]+", "_", f"n_{node}_{action}".lower()).strip("_")[:32]
    return f"{name}_{hashlib.sha256(f'{node}|{action}|{topic}{transform}'.encode()).hexdigest()[:8]}"


def _label(node: str, action: str, topic: str, fields: list[dict[str, Any]], alone: bool, item: str = "") -> str:
    name = node if alone else f"{node} ({topic.strip('/').split('/')[-1]})"
    kind = fields[0]["type"] if [f["name"] for f in fields] == ["data"] else ""
    if action == "send":
        what = {"": "", "string": " il testo", "bool": " vero o falso"}.get(kind, " il numero")
        return f"Invia a {name}{what}"
    if item:
        return f"Per ogni {item} da {name}, salva"
    what = {"": "un messaggio", "string": "un testo", "bool": "vero o falso"}.get(kind, "un numero")
    return f"Quando arriva {what} da {name}, " + ("salvalo in" if kind else "salva")


def propose_blocks(folder: str | Path, node: str) -> Proposal:
    folder = Path(folder)
    if node not in list_nodes(folder):
        raise InvalidBlock(f"node {node!r} not found")

    node_path = folder / node
    proposal = Proposal(node)
    try:
        trees, config, readme = _parse(node_path), _config(node_path), _readme(node_path)
    except (OSError, SyntaxError, ValueError) as e:
        proposal.refused.append(f"Non riesco a leggere il nodo: {e}")
        return proposal

    keys = _config_keys(trees)
    found: dict[tuple[str, str], str] = {}

    for tree in trees:
        constants, imports = _constants(tree), _imports(tree)
        for call in (c for c in ast.walk(tree) if isinstance(c, ast.Call)):
            action = CALLS.get(getattr(call.func, "attr", ""))
            type_expr, topic_expr = _argument(call, 0, "msg_type"), _argument(call, 1, "topic")
            if not action or type_expr is None or topic_expr is None:
                continue
            topic, message = _topic(topic_expr, constants, keys, config), _message(type_expr, imports)
            if topic is None:
                proposal.refused.append(f"{ast.unparse(topic_expr)}: non riesco a leggere il nome del topic")
            elif message is None:
                proposal.refused.append(f"{topic}: non riesco a leggere il tipo di messaggio")
            else:
                found[(action, topic)] = message

    values = _allowed_values(readme)
    proposal.meanings = _meanings(readme, {topic for _, topic in found})
    actions = [action for action, _ in found]
    for (action, topic), message in found.items():
        try:
            items = _list_of(folder, message) if action == "when" else None
            fields = _fields(folder, items[1] if items else message)
            if action == "send" and any("path" in f for f in fields):
                raise InvalidBlock(f"non so ancora mandare i dati composti del messaggio {message}")
            if action == "send":
                fields = [{**f, "values": values[f["name"]]} if f["type"] == "string" and f["name"] in values else f for f in fields]
            proposal.blocks.append(validate_block({
                "schema": SCHEMA,
                "id": _block_id(node, action, topic),
                "action": action,
                "topic": topic,
                "message_type": message,
                "fields": fields,
                "label": _label(node, action, topic, fields, actions.count(action) == 1, items[1].split("/")[1].lower() if items else ""),
                **({"each": items[0]} if items else {}),
            }))
        except InvalidBlock as e:
            proposal.refused.append(f"{topic}: {e}")

    return proposal


def with_transform(node: str, block: dict[str, Any], transform: str) -> dict[str, Any]:
    """The same block with an existing SHAPE text block already joined."""
    return {**block, "id": _block_id(node, block["action"], block["topic"], transform), "transform": transform}


def choices(proposal: Proposal) -> dict[str, dict[str, Any]]:
    """A short name for every block, seen from the user: send_... goes to the node, receive_... comes from it."""
    found: dict[str, dict[str, Any]] = {}
    actions = [b["action"] for b in proposal.blocks]
    for b in proposal.blocks:
        verb = "send" if b["action"] == "send" else "receive"
        kind = b["fields"][0]["type"] if [f["name"] for f in b["fields"]] == ["data"] else ""
        what = {"string": "text", "bool": "yes_no", "": ""}.get(kind, "number")
        parts = b["topic"].strip("/").split("/")
        name = f"{verb}_{what}" if what and actions.count(b["action"]) == 1 else f"{verb}_{parts[-1]}"
        if name in found:
            name = f"{verb}_{'_'.join(parts)}"
        found[name] = b
        if accepts_transform(b):
            for transform in TRANSFORMS:
                found[f"{name}_{transform}"] = with_transform(proposal.node, b, transform)
    return found


def pick(proposal: Proposal, names: str) -> tuple[Proposal, list[str]]:
    """The blocks named in a list separated by commas or semicolons (or all, all_send, all_receive), and the names not found."""
    known = choices(proposal)
    groups = {"all": ("send", "when"), "all_send": ("send",), "all_receive": ("when",)}
    chosen: dict[str, dict[str, Any]] = {}
    unknown = []
    for name in (n.strip().lower() for n in re.split(r"[,;]", names)):
        if name in groups:
            chosen |= {b["id"]: b for b in proposal.blocks if b["action"] in groups[name]}
        elif name in known:
            chosen[known[name]["id"]] = known[name]
        elif name:
            unknown.append(name)
    whole = len(chosen) >= len(proposal.blocks)
    return replace(proposal, blocks=list(chosen.values()), refused=list(proposal.refused) if whole else []), unknown
