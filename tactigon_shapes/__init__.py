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


from platform import system
from tactigon_shapes.modules.keys.extension import ShapeAuth
from tactigon_shapes.modules.shape.context import ShapeContext
from tactigon_shapes.extensions.extension import get_interface, get_interface_name
from tactigon_shapes.modules.ollama.extension import Ollama
from tactigon_shapes.modules.shape.context import ShapeContext

platform_name = system()
__version__ = f"5.5.0.3"

import sys
import sys
import logging
import traceback
from os import path
from flask import Flask, render_template, send_from_directory, request, current_app
from gevent.pywsgi import WSGIServer
from werkzeug.exceptions import HTTPException
from geventwebsocket.handler import WebSocketHandler

from tactigon_shapes.config import app_config
from tactigon_shapes.models import BASE_PATH, TACTIGON_GEAR

from tactigon_shapes.extensions.extension import Extension, get_interface

from tactigon_shapes.modules.socketio import Socket, get_socket_app
from tactigon_shapes.modules.tskin.extension import TSkin
from tactigon_shapes.modules.braccio.extension import Braccio
from tactigon_shapes.modules.shape.extension import Shape
from tactigon_shapes.modules.zion.extension import Zion
# from tactigon_shapes.modules.tskin.manager import load_tskin, start_tskin, stop_tskin, TSKIN_EXTENSION
from tactigon_shapes.modules.ironboy.extension import IronBoy
from tactigon_shapes.modules.ros2.extension import ROS2
from tactigon_shapes.modules.file_manager.extension import FileManager
from tactigon_shapes.modules.chords.extension import ChordLLM, ChordML

from tactigon_shapes.utils.extensions import stop_extensions
from tactigon_shapes.utils.bluetooth import install_connect_gate, wait_for_bluetooth

class TactigonShapes:
    url: str
    port: int
    debug: bool
    
    _app: Flask

    def __init__(self, url: str = "localhost", port: int = 5000, debug: bool = False):
        self.url = url
        self.port = port
        self.debug = debug

        self._app = self.create_app(self.debug)

    @property
    def address(self) -> str:
        return F"http://{self.url}:{self.port}"

    @staticmethod
    def load_blueprints(flask_app: Flask):
        from tactigon_shapes import main
        from tactigon_shapes.modules.tskin.blueprint import bp as tskin_bp
        from tactigon_shapes.modules.shape.blueprint import bp as shapes_bp
        from tactigon_shapes.modules.braccio.blueprint import bp as braccio_bp
        from tactigon_shapes.modules.zion.blueprint import bp as zion_bp
        from tactigon_shapes.modules.ros2.blueprint import bp as ros2_bp
        from tactigon_shapes.modules.ironboy.blueprint import bp as ironboy_bp
        from tactigon_shapes.modules.chords.blueprints.chord_llm import bp as chords_bp
        from tactigon_shapes.modules.file_manager.blueprint import bp as file_manager_bp
        from tactigon_shapes.modules.keys.blueprint import bp as keys_bp

        flask_app.register_blueprint(main.bp)
        flask_app.register_blueprint(keys_bp)
        flask_app.register_blueprint(tskin_bp)
        flask_app.register_blueprint(shapes_bp)
        flask_app.register_blueprint(braccio_bp)
        flask_app.register_blueprint(zion_bp)
        flask_app.register_blueprint(ros2_bp)
        flask_app.register_blueprint(ironboy_bp)
        flask_app.register_blueprint(chords_bp)
        flask_app.register_blueprint(file_manager_bp)

    @staticmethod
    def load_shared_context() -> dict:
        
        enabled_extensions = {
            ext.name: not ext.disabled
            for ext in current_app.extensions.values()
            if isinstance(ext, Extension)
        }
        
        tskin_interface = get_interface(TSkin)
        braccio_interface = get_interface(Braccio)
        zion_interface = get_interface(Zion)
        ironboy_interface = get_interface(IronBoy)
        chord_llm_interface = get_interface(ChordLLM)

        if tskin_interface and not tskin_interface.disabled:
            tskin_config = tskin_interface.tskin_config
            tskin_hand = tskin_interface.tskin_hand
        else:
            tskin_config = None
            tskin_hand = None

        if braccio_interface and not braccio_interface.disabled:
            braccio_config = braccio_interface.config
            braccio_status = braccio_interface.running
            braccio_connected = braccio_interface.connected
            has_braccio = True
        else:
            braccio_config = None
            has_braccio = braccio_status = braccio_connected = False

        if ironboy_interface and not ironboy_interface.disabled:
            ironboy_config = ironboy_interface.config
            ironboy_status = ironboy_interface.running
            ironboy_connected = ironboy_interface.connected
            has_ironboy = True
        else:
            ironboy_config = None
            has_ironboy = ironboy_status = ironboy_connected = False

        if zion_interface and not zion_interface.disabled:
            zion_config = zion_interface.config
        else:
            zion_config = None

        if chord_llm_interface and not chord_llm_interface.disabled:
            chord_llm_config = chord_llm_interface.config
        else:
            chord_llm_config = None

        return dict(
            DEBUG=app_config.DEBUG,
            BASE_PATH=BASE_PATH,
            platform=sys.platform,
            tskin_config=tskin_config,
            hand=tskin_hand,
            request_path=request.path,
            braccio_config=braccio_config,
            braccio_status=braccio_status,
            braccio_connected=braccio_connected,
            tactigon_gear=TACTIGON_GEAR,
            has_braccio=has_braccio,
            zion_config=zion_config,
            ironboy_config=ironboy_config,
            has_ironboy=has_ironboy,
            ironboy_status=ironboy_status,
            ironboy_connected=ironboy_connected,
            chord_llm_config=chord_llm_config,
            enabled_extensions=enabled_extensions,
        )

    
    def create_app(self, debug: bool = False):
        flask_app = Flask(__name__, template_folder="templates", static_folder="static")
        flask_app.config.from_object(app_config)
        flask_app.extensions["tactigon_shapes"] = self

        install_connect_gate()
        wait_for_bluetooth()

        with flask_app.app_context():
            
            ShapeAuth(path.join(BASE_PATH, "config", "keys"))
            self.load_blueprints(flask_app)

            flask_app.debug = debug
            self.initialize_extensions(flask_app, autostart=True)

            @flask_app.route('/favicon.ico')
            def favicon():
                return send_from_directory(path.join(flask_app.root_path, "static", "images"), 'favicon.ico', mimetype='image/vnd.microsoft.icon')

            @flask_app.errorhandler(Exception)
            def handle_exception(e):
                if isinstance(e, HTTPException):
                    return e

                current_app.logger.error("Exception while loading the page %s %s. Exception %s", request.method, request.url, e, exc_info=e)
                tb = "".join(traceback.format_exception(type(e), e, e.__traceback__))
                return render_template("error.jinja", error=e, url=request.url, method=request.method, args=request.args, form=request.form, traceback=tb), 500

            flask_app.context_processor(self.load_shared_context)                

        return flask_app
    def initialize_extensions(self, flask_app: Flask, autostart: bool = False):
        extensions = (
            (TSkin, "tskin"),
            (Braccio, "braccio"),
            (Zion, "zion"),
            (ROS2, "ros2"),
            (IronBoy, "ironboy"),
            (FileManager, "file_manager"),
            (ChordLLM, "chords"),
            (ChordML, "chords"),
        )

        for extension_type, config_name in extensions:
            if get_interface(extension_type, flask_app) is None:
                extension_type(path.join(BASE_PATH, "config", config_name), flask_app)

        shapes_app = get_interface(Shape, flask_app)
        if shapes_app is None:
            shapes_app = Shape(path.join(BASE_PATH, "config", "shapes"), flask_app)

        ShapeAuth().update_extensions(flask_app)

        if shapes_app:
            shapes_app.load_context(flask_app)

        socket_app = Socket(flask_app)
        socket_app.load_interfaces(flask_app)

        if autostart and shapes_app:
            shapes_app.autostart()
            
    def serve(self):
        try:
            self._app.logger.info(f"Serving application on {self.address}, port {self.port}")
            self._server = WSGIServer(
                listener=(self.url, self.port), 
                application=self._app,
                handler_class=WebSocketHandler,
                log=self._app.logger,
            )
            self._server.serve_forever()
        except Exception as e:
            logging.error(e)
            self.stop()

    def stop(self):
        try:
            with self._app.app_context():
                ShapeContext.clear()
                tskin_interface = ShapeContext.tskin_safe()
                if tskin_interface:
                    tskin_interface.stop()

                get_socket_app().stop()

        except Exception as e:
            logging.error(e)
        
        sys.exit(0)
