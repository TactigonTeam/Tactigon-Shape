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

"""From a ROS 2 node to the user blocks: ask or choose, preview, confirm, try."""

import json
import os
import subprocess
import urllib.request

from datetime import datetime
from os import path
from uuid import uuid4

from flask import Blueprint, flash, redirect, render_template, request, url_for

from tactigon_shapes.extensions.extension import get_interface
from tactigon_shapes.models import BASE_PATH
from tactigon_shapes.modules.shape.extension import Program, Shape, ShapeConfig, message_problem
from tactigon_shapes.modules.shape.my_blocks import (
    InvalidBlock, can_run_alone, load_blocks, save_block, trial_program, validate_block
)
from tactigon_shapes.modules.shape.node_reader import Proposal, choices, list_nodes, pick, propose_blocks

NODES_PATH = path.join(BASE_PATH, "ros", "nodes")
ASSISTANT_TIMEOUT = 60

bp = Blueprint("node_blocks", __name__, url_prefix="/node_blocks", template_folder="templates")


def _assistant() -> str | None:
    """Address of the ASTRID node that understands the requests. Without it the page works with the buttons."""
    return os.environ.get("BLOCKS_ASSISTANT_URL") or None


def _ask(text: str) -> dict:
    body = json.dumps({"text": text}).encode()
    call = urllib.request.Request(f"{_assistant()}/ask", data=body, headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(call, timeout=ASSISTANT_TIMEOUT) as answer:
        return json.loads(answer.read())


def _node_is_on(wanted: set[str]) -> bool | None:
    """Are these topics on the network? None if it cannot be read. ROS 2 may miss some at first: up to 5 readings."""
    seen: set[str] = set()
    for _ in range(5):
        try:
            result = subprocess.run(
                ["ros2", "topic", "list", "--no-daemon", "--spin-time", "2"], capture_output=True, text=True, timeout=15
            )
        except (OSError, subprocess.TimeoutExpired):
            return None
        if result.returncode != 0:
            return None
        seen |= set(result.stdout.split())
        if wanted <= seen:
            return True
    return False


def _page(shape: Shape, proposal: Proposal | None = None, chat: dict | None = None):
    installed = {b["id"]: b for b in load_blocks(shape.my_blocks_path)[0]}
    if proposal:
        usable = []
        for b in proposal.blocks:
            if problem := message_problem(b):
                proposal.refused.append(f"{b['topic']}: {problem}")
            else:  # keep the text already chosen by the user
                usable.append({**b, "label": installed[b["id"]]["label"]} if b["id"] in installed else b)
        proposal.blocks = usable
    return render_template(
        "shapes/node_blocks.jinja", nodes=list_nodes(NODES_PATH), proposal=proposal, installed=installed,
        chat=chat, assistant=bool(_assistant()),
    )


@bp.route("/")
def index():
    shape = get_interface(Shape)
    if not shape:
        flash("Shapes app not found!", category="danger")
        return redirect(url_for("main.index"))

    node = request.args.get("node")
    if node and node not in list_nodes(NODES_PATH):
        flash("Nodo non trovato.", category="danger")
        return redirect(url_for("node_blocks.index"))
    return _page(shape, propose_blocks(NODES_PATH, node) if node else None)


@bp.route("/ask", methods=["POST"])
def ask():
    """The assistant only chooses the node and the names of the blocks. The blocks are read here from the node."""
    shape = get_interface(Shape)
    if not shape:
        flash("Shapes app not found!", category="danger")
        return redirect(url_for("main.index"))

    text = request.form.get("text", "").strip()[:500]
    if not text or not _assistant():
        return redirect(url_for("node_blocks.index"))

    nodes = ", ".join(list_nodes(NODES_PATH))
    chat = {"text": text}
    try:
        choice = _ask(text)
        kind = choice["kind"]
        if kind == "blocks":
            node = choice["node"]
            if node not in list_nodes(NODES_PATH):
                raise ValueError("unexpected choice")
            proposal, unknown = pick(propose_blocks(NODES_PATH, node), str(choice["blocks"]))
            if unknown:
                raise ValueError("unexpected choice")
            count = len(proposal.blocks)
            chat["answer"] = f"Per {node} non ho blocchi da proporre." if not count else f"Per {node} ti propongo un blocco." if count == 1 else f"Per {node} ti propongo {count} blocchi."
            if any("transform" in b for b in proposal.blocks):
                chat["answer"] += " Ho già unito il blocco di SHAPE che cambia maiuscole e minuscole."
            if count:
                chat["answer"] += " Controlla che ci sia tutto quello che hai chiesto: preparo solo i blocchi che vedi qui sotto."
            return _page(shape, proposal, chat)
        chat["answer"] = {
            "nodes": f"Ci sono questi nodi: {nodes}.",
            "unknown_node": f"Il nodo «{choice.get('node', '')}» non esiste. Ci sono: {nodes}.",
            "unknown_block": f"Non ho trovato il comando richiesto in {choice.get('node', '')}. Scegli il nodo qui sotto per vederli tutti.",
            "error": "Il modello non risponde: forse è spento. Puoi comunque scegliere il nodo qui sotto.",
        }.get(kind, "Questo non lo so fare. So elencare i nodi e preparare i blocchi di un nodo.")
    except (OSError, ValueError, KeyError, TypeError) as e:
        chat["answer"] = "L'assistente non risponde. Puoi comunque scegliere il nodo qui sotto."
        shape._logger.warning("Blocks assistant: %s", e)
    return _page(shape, None, chat)


@bp.route("/<string:node>/install", methods=["POST"])
def install(node: str):
    """Only the choice and the text come from the page: topic and message are read again from the node."""
    shape = get_interface(Shape)
    if not shape:
        flash("Shapes app not found!", category="danger")
        return redirect(url_for("main.index"))

    back = redirect(url_for("node_blocks.index", node=node))
    chosen = request.form.getlist("blocks")
    try:
        blocks = [
            validate_block({**b, "label": request.form.get(f"label_{b['id']}", "").strip()})
            for b in choices(propose_blocks(NODES_PATH, node)).values() if b["id"] in chosen
        ]
        if not blocks:
            flash("Scegli almeno un blocco.", category="warning")
            return back
        for block in blocks:
            if problem := message_problem(block):
                raise InvalidBlock(problem)
        for block in blocks:
            save_block(shape.my_blocks_path, block)
    except (InvalidBlock, OSError) as e:
        flash(f"Blocchi non aggiunti. {e}", category="danger")
        return back

    flash("Fatto: un blocco in «I miei blocchi»." if len(blocks) == 1 else f"Fatto: {len(blocks)} blocchi in «I miei blocchi».", category="success")
    return back


@bp.route("/<string:node>/try", methods=["POST"])
def try_blocks(node: str):
    shape = get_interface(Shape)
    if not shape:
        flash("Shapes app not found!", category="danger")
        return redirect(url_for("main.index"))

    try:
        proposed = {(b["action"], b["topic"]) for b in propose_blocks(NODES_PATH, node).blocks}
    except InvalidBlock as e:
        flash(str(e), category="danger")
        return redirect(url_for("node_blocks.index"))
    # one block per topic: if it is in the menu twice, the one with the text change
    in_menu = sorted(load_blocks(shape.my_blocks_path, message_problem)[0], key=lambda b: "transform" in b)
    unique = {(b["action"], b["topic"]): b for b in in_menu}
    blocks = [b for key, b in unique.items() if key in proposed]
    if not blocks:
        flash("Prima metti i blocchi nel menu.", category="warning")
        return redirect(url_for("node_blocks.index", node=node))

    is_on = _node_is_on({"/" + b["topic"].lstrip("/") for b in blocks})
    if is_on is None:
        flash("Non riesco a controllare se il nodo è acceso.", category="warning")
    elif not is_on:
        flash(f"{node} sembra spento: accendilo e premi di nuovo «Provalo».", category="warning")
        return redirect(url_for("node_blocks.index", node=node))

    name, i = f"Prova {node}", 2
    while shape.find_shape_by_name(name):
        name, i = f"Prova {node} {i}", i + 1
    config = ShapeConfig(id=uuid4(), name=name, created_on=datetime.now(), modified_on=datetime.now(), description="")
    shape.add(config, Program(state=trial_program(blocks)))

    if not can_run_alone(blocks):
        flash("Questo nodo potrebbe muovere una macchina: non avvio niente da solo. "
              "Trascina il comando da «I miei blocchi», controlla i valori, salva e avvia tu.", category="warning")
        return redirect(url_for("shapes.edit", program_id=config.id))
    # The editor writes the code, as always: it saves the program and starts it
    return redirect(url_for("shapes.edit", program_id=config.id, start=1))
