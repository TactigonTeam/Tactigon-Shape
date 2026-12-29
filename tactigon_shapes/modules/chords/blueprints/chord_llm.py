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

from flask import Blueprint, redirect, render_template, flash, url_for

from tactigon_shapes.extensions.extension import get_interface
from tactigon_shapes.modules.keys import require_auth
from tactigon_shapes.modules.keys.models import ShapeModuleNameEnum
from tactigon_shapes.modules.chords.extension import ChordLLM
from tactigon_shapes.modules.chords.models import ChordLLMConfig

from tactigon_shapes.utils.request_utils import get_from_request, stop_running_shape

bp = Blueprint("chord_llm", __name__, url_prefix="/chord-llm", template_folder="../templates")

@bp.before_request
def manage():
    auth_response = require_auth(ShapeModuleNameEnum.CHORDS_LLM)
    if auth_response:
        return auth_response
    stop_running_shape()

@bp.route("/")
def index(edit: bool = False):
    app = get_interface(ChordLLM)

    if not app:
        flash("Chords interface not running", category="danger")
        return redirect(url_for("main.index"))

    config = app.config or ChordLLMConfig.Default()
    edit = not config.valid()
        
    return render_template("chord_llm/index.jinja", configured=app.configured, config=config, edit=edit, prompts=app.prompts)

@bp.route("/edit")
def edit():
    app = get_interface(ChordLLM)

    if not app:
        flash("Chords interface not running", category="danger")
        return redirect(url_for("main.index"))
    
    return index(True)

@bp.route("/save", methods=["POST"])
def save():
    app = get_interface(ChordLLM)

    if not app:
        flash("Chords interface not running", category="danger")
        return redirect(url_for("main.index"))
    
    username = get_from_request("username")
    password = get_from_request("password")
    url = get_from_request("url")

    if not username or not password:
        flash("Cannot save Chords configurations. Username or password are required", category="danger")
        return redirect(url_for("chord_llm.index"))
    
    _url = url if url else ChordLLMConfig.url
    #flash(f"_url = {_url}, username = {username}, password = {password}")
    token = app.login(_url, username, password)

    if not token:
        flash("Cannot save Chords configurations. Username or password or url are incorrect", category="danger")
        return redirect(url_for("chord_llm.index"))
    
    new_config = ChordLLMConfig(
        username=username, 
        password=password, 
        url=_url
    )

    app.save_config(new_config)

    flash("Chords configured succesfully", category="success")
    return redirect(url_for("chord_llm.index"))


@bp.route("/remove")
def remove():
    app = get_interface(ChordLLM)

    if not app:
        flash("Chords interface not running", category="danger")
        return redirect(url_for("main.index"))
       
    app.reset()

    flash("Chords configuration removed", category="success")
    return redirect(url_for("chord_llm.edit"))


@bp.route("/prompts/refresh")
def refresh_prompts():
    app = get_interface(ChordLLM)

    if not app:
        flash("Chords interface not running", category="danger")
        return redirect(url_for("main.index"))
    
    app.prompts = app.get_prompts()

    flash(F"Chords prompt list refreshed ({len(app.prompts)} loaded)", category="success")
    return redirect(url_for("chord_llm.index"))
