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
import asyncio
from bleak import BleakScanner
from flask import Blueprint, render_template, redirect, url_for, flash

from tactigon_shapes.extensions.extension import get_interface
from tactigon_shapes.modules.keys import require_auth
from tactigon_shapes.modules.keys.models import ShapeModuleNameEnum
from tactigon_shapes.modules.ironboy.extension import IronBoy
from tactigon_shapes.modules.ironboy.models import IronBoyConfigWrapper

from tactigon_shapes.utils.extensions import stop_extensions
from tactigon_shapes.utils.request_utils import get_from_request

bp = Blueprint("ironboy", __name__, url_prefix="/ironboy", template_folder="templates")

@bp.before_request
def manage():
    auth_response = require_auth(ShapeModuleNameEnum.IRONBOY)
    if auth_response:
        return auth_response
    stop_extensions(IronBoy.__name__)

@bp.route("/")
def index():
    app = get_interface(IronBoy)

    if not app:
        flash("Iron Boy interface not running", category="danger")
        return redirect(url_for("main.index"))

    return render_template("ironboy/index.jinja", configured=app.configured, config=app.config)

@bp.route("/scan")
def scan():
    app = get_interface(IronBoy)

    if not app:
        flash("Iron Boy interface not running", category="danger")
        return redirect(url_for("main.index"))
    
    async def find_devices():
        devices = await BleakScanner.discover()
        return filter(lambda d: str(d.name).startswith("A") , devices)

    devices = [{"name": d.name, "id": d.address, "address": d.address} for d in asyncio.run(find_devices())]

    return json.dumps(devices)

@bp.route("/save", methods=["POST"])
def save():
    app = get_interface(IronBoy)

    if not app:
        flash("Iron Boy interface not running", category="danger")
        return redirect(url_for("main.index"))
    
    name = get_from_request("name")
    address = get_from_request("address")

    if name is None:
        flash("Cannot save ironboy configurations. Name missing", category="danger")
        return redirect(url_for("ironboy.index"))
    
    if address is None:
        flash("Cannot save ironboy configurations. Address missing", category="danger")
        return redirect(url_for("ironboy.index"))
    
    new_config = IronBoyConfigWrapper(name, address)
    app.save_config(new_config)

    flash("Iron Boy configured succesfully", category="success")
    return redirect(url_for("ironboy.index"))

@bp.route("/remove")
def remove():
    app = get_interface(IronBoy)

    if not app:
        flash("Iron Boy interface not running", category="danger")
        return redirect(url_for("main.index"))

    app.reset()

    flash("Iron Boy configuration removed!", category="success")
    return redirect(url_for("ironboy.index"))

@bp.route("/start")
def start():
    app = get_interface(IronBoy)

    if not app:
        flash("Iron Boy interface not running", category="danger")
        return redirect(url_for("main.index"))
    
    if app.config is None:
        flash("Invalid configuration", category="danger")
        return redirect(url_for("ironboy.index"))
    
    app.start()
    flash("Iron Boy started!", category="success")
    return redirect(url_for("ironboy.index"))

@bp.route("/stop")
def stop():
    app = get_interface(IronBoy)

    if not app:
        flash("Iron Boy interface not running", category="danger")
        return redirect(url_for("main.index"))
    
    app.stop()
    flash("Iron Boy stopped", category="success")
    return redirect(url_for("ironboy.index"))
