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


import json
from flask import Blueprint, render_template, redirect, url_for, flash

from tactigon_shapes.extensions.extension import get_interface
from tactigon_shapes.modules.keys import require_auth
from tactigon_shapes.modules.keys.models import ShapeModuleNameEnum
from tactigon_shapes.modules.braccio.extension import BraccioConfig, Braccio

from tactigon_shapes.utils.extensions import stop_extensions
from tactigon_shapes.utils.request_utils import get_from_request

bp = Blueprint("braccio", __name__, url_prefix="/braccio", template_folder="templates")

@bp.before_request
def manage():
    auth_response = require_auth(ShapeModuleNameEnum.BRACCIO)
    if auth_response:
        return auth_response
    stop_extensions(Braccio.__name__)

@bp.route("/")
def index():
    app = get_interface(Braccio)

    if not app:
        flash("Braccio interface not running", category="danger")
        return redirect(url_for("main.index"))

    return render_template("braccio/index.jinja", configured=app.configured, config=app.config)

@bp.route("/scan")
def scan():
    app = get_interface(Braccio)

    if not app:
        return json.dumps({"error": "Braccio interface not running"}), 500
    
    return json.dumps(app.find_devices())

@bp.route("/save", methods=["POST"])
def save():
    app = get_interface(Braccio)

    if not app:
        flash("Braccio interface not running", category="danger")
        return redirect(url_for("main.index"))
    
    name = get_from_request("name")
    address = get_from_request("address")

    if name is None:
        flash("Cannot save Braccio configurations. Name missing", category="danger")
        return redirect(url_for("braccio.index"))
    
    if address is None:
        flash("Cannot save Braccio configurations. Address missing", category="danger")
        return redirect(url_for("braccio.index"))
    
    new_config = BraccioConfig(name, address)
    app.save_config(new_config)

    flash("Braccio configured succesfully", category="success")
    return redirect(url_for("braccio.index"))

@bp.route("/remove")
def remove():
    app = get_interface(Braccio)

    if not app:
        flash("Braccio interface not running", category="danger")
        return redirect(url_for("main.index"))

    app.reset()

    flash("Braccio configuration removed!", category="success")
    return redirect(url_for("braccio.index"))

@bp.route("/start")
def start():
    app = get_interface(Braccio)

    if not app:
        flash("Braccio interface not running", category="danger")
        return redirect(url_for("main.index"))
    
    if app.config is None:
        flash("Invalid configuration", category="danger")
        return redirect(url_for("braccio.index"))
    
    app.start()
    flash("Braccio started!", category="success")
    return redirect(url_for("braccio.index"))

@bp.route("/stop")
def stop():
    app = get_interface(Braccio)

    if not app:
        flash("Braccio interface not running", category="danger")
        return redirect(url_for("main.index"))
    
    app.stop()
    flash("Braccio stopped", category="success")
    return redirect(url_for("braccio.index"))
