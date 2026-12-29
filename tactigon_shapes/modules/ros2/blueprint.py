#********************************************************************************
# Copyright (c) 2025 Next Industries s.r.l.
#
# This program and the accompanying materials are made available under the
# terms of the Apache 2.0 which is available at http://www.apache.org/licenses/LICENSE-2.0
#
# SPDX-License-Identifier: Apache-2.0
#
# Contributors:
# Massimiliano Bellino
# Stefano Barbareschi
#********************************************************************************

from flask import Flask, Blueprint, flash, redirect, url_for, render_template, request

from tactigon_shapes.extensions.extension import get_interface
from tactigon_shapes.modules.keys import require_auth
from tactigon_shapes.modules.keys.models import ShapeModuleNameEnum
from tactigon_shapes.modules.ros2.extension import ROS2
from tactigon_shapes.modules.ros2.models import Ros2Command

from tactigon_shapes.utils.request_utils import get_from_request

bp = Blueprint("ros2", __name__, url_prefix="/ros2", template_folder="templates")

@bp.before_request
def manage():
    return require_auth(ShapeModuleNameEnum.ROS2)

@bp.route("/")
def index():
    app = get_interface(ROS2)

    if not app:
        flash("Ros 2 interface not running", category="danger")
        return redirect(url_for("main.index"))
    
    return render_template("ros2/index.jinja", config=app._config)

@bp.route("/add", methods=["POST"])
def add():
    app = get_interface(ROS2)

    if not app:
        flash("Ros 2 interface not running", category="danger")
        return redirect(url_for("main.index"))

    param_file = request.files.get("ros2_parameters", None)
    if not param_file or param_file.filename == "":
        flash("Missing parameter file!", category="danger")
        return redirect(url_for("ros2.index"))
    
    package_name = get_from_request("ros2_package")
    node_name = get_from_request("ros2_node")

    if not package_name:
        flash("Missing package name!", category="danger")
        return redirect(url_for("ros2.index"))
    
    if not node_name:
        flash("Missing node name!", category="danger")
        return redirect(url_for("ros2.index"))
    
    if app.get_package_command(package_name, node_name):
        flash(f"A configuration already exists for {package_name} {node_name}", category="danger")
        return redirect(url_for("ros2.index"))
    
    if not app.add(package_name, node_name, param_file):
        flash("An error occurred saving the configurations!", category="danger")
        return redirect(url_for("ros2.index"))
    
    flash("Node saved correclty!", category="success")
    return redirect(url_for("ros2.index"))

@bp.route("/<string:identifier>/delete")
def delete(identifier: str):
    app = get_interface(ROS2)

    if not app:
        flash("Ros 2 interface not running", category="danger")
        return redirect(url_for("main.index"))

    package_name, node_name = Ros2Command.get_package_and_node_from_identifier(identifier)

    if not app.remove(package_name, node_name):
        flash("An error occurred deleting the configurations!", category="danger")
        return redirect(url_for("ros2.index"))

    flash("Node deleted correclty!", category="success")
    return redirect(url_for("ros2.index"))
