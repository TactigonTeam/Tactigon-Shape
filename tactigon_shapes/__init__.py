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


from typing import TypeVar
from importlib import import_module
from platform import system

from tactigon_shapes.modules.keys.manager import get_modules_state, get_shape_auth

platform_name = system()
__version__ = f"5.5.0.3"

import sys
import logging
from os import path
from flask import Flask, render_template, send_from_directory, request, current_app, abort
from gevent.pywsgi import WSGIServer
from geventwebsocket.handler import WebSocketHandler
from werkzeug.exceptions import HTTPException

from tactigon_shapes.config import app_config
from tactigon_shapes.models import BASE_PATH, TACTIGON_GEAR

from tactigon_shapes.modules.socketio import SocketApp, get_socket_app
from tactigon_shapes.modules.braccio.extension import BraccioInterface
from tactigon_shapes.modules.braccio.manager import get_braccio_interface
from tactigon_shapes.modules.shapes.extension import ShapesApp
from tactigon_shapes.modules.zion.extension import ZionInterface
from tactigon_shapes.modules.zion.manager import get_zion_interface
from tactigon_shapes.modules.tskin.manager import load_tskin, start_tskin, stop_tskin, TSKIN_EXTENSION
from tactigon_shapes.modules.ironboy.extension import IronBoyInterface
from tactigon_shapes.modules.ironboy.manager import get_ironboy_interface
from tactigon_shapes.modules.ros2.extension import Ros2Interface
from tactigon_shapes.modules.file_manager.extension import FileManager
from tactigon_shapes.modules.chords.extension import ChordLLMInterface, ChordMLInterface
from tactigon_shapes.modules.chords.manager import get_chord_llm_config
from tactigon_shapes.modules.keys.extension import ShapeAuth
from tactigon_shapes.modules.keys.models import ShapeModule
from tactigon_shapes.utils.extensions import force_stop_apps

        
T = TypeVar("T")
    
    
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
    
    def create_app(self, debug: bool = False):
        flask_app = Flask(__name__, template_folder="templates", static_folder="static")
        flask_app.config.from_object(app_config)

        with flask_app.app_context():
            auth = ShapeAuth()
            auth.init_app(flask_app)

            @flask_app.context_processor
            def inject_license_state():
                return {
                    "license_modules": get_modules_state(),
                    "license_error": auth.error_message,
                }

            socket_app = SocketApp()
            shapes_app = ShapesApp(path.join(BASE_PATH, "config", "shapes"), auth=auth)
            shapes_app.init_app(flask_app)

            flask_app.debug = debug
            file_manager         = self.build_interface(flask_app, auth, ShapeModule.SHAPE,      FileManager,       "file_manager")
            braccio_interface    = self.build_interface(flask_app, auth, ShapeModule.BRACCIO,    BraccioInterface,  "braccio")
            zion_interface       = self.build_interface(flask_app, auth, ShapeModule.ZION,       ZionInterface,     "zion")
            ros2_interface       = self.build_interface(flask_app, auth, ShapeModule.ROS,        Ros2Interface,     "ros2")
            ironboy_interface    = self.build_interface(flask_app, auth, ShapeModule.IRONBOY,    IronBoyInterface,  "ironboy")
            chords_llm_interface = self.build_interface(flask_app, auth, ShapeModule.CHORDS_LLM, ChordLLMInterface, "chords")
            chords_ml_interface  = self.build_interface(flask_app, auth, ShapeModule.CHORDS_ML,  ChordMLInterface,  "chords")

            shapes_app.braccio_interface = braccio_interface
            shapes_app.zion_interface = zion_interface
            shapes_app.ros2_interface = ros2_interface
            shapes_app.ironboy_interface = ironboy_interface
            shapes_app.file_manager = file_manager
            shapes_app.chords_llm = chords_llm_interface
            shapes_app.chords_ml = chords_ml_interface

            socket_app.shapes_app = shapes_app
            socket_app.braccio_interface = braccio_interface
            socket_app.ironboy_interface = ironboy_interface

            tskin = None
            if app_config.TSKIN and app_config.TSKIN_SOCKET:
                load_tskin(app_config.TSKIN, app_config.TSKIN_SOCKET)
                tskin = start_tskin()

            if tskin:
                socket_app.setTSkin(tskin)
            socket_app.init_app(flask_app)

            from tactigon_shapes import main
            from tactigon_shapes.modules.shapes.blueprint import bp as shapes_bp
            from tactigon_shapes.modules.tskin.blueprint import bp as tskin_bp
            from tactigon_shapes.modules.keys.blueprint import bp as keys_bp

            flask_app.register_blueprint(main.bp)
            flask_app.register_blueprint(shapes_bp)
            flask_app.register_blueprint(tskin_bp)
            flask_app.register_blueprint(keys_bp)

            module_blueprints = [
                (ShapeModule.BRACCIO,    "tactigon_shapes.modules.braccio.blueprint"),
                (ShapeModule.ZION,       "tactigon_shapes.modules.zion.blueprint"),
                (ShapeModule.ROS,        "tactigon_shapes.modules.ros2.blueprint"),
                (ShapeModule.IRONBOY,    "tactigon_shapes.modules.ironboy.blueprint"),
                (ShapeModule.CHORDS_LLM, "tactigon_shapes.modules.chords.blueprints.chord_llm"),
                (ShapeModule.SHAPE,      "tactigon_shapes.modules.file_manager.blueprint"),
            ]
            for module, module_path in module_blueprints:
                bp = import_module(module_path).bp
                bp.shape_module = module
                flask_app.register_blueprint(bp)

            @flask_app.before_request
            def check_module_license():
                if not request.blueprint:
                    return

                bp = flask_app.blueprints.get(request.blueprint)
                module: ShapeModule | None = getattr(bp, "shape_module", None)
                if module is None:
                    return

                current_auth = get_shape_auth()
                if not current_auth or not current_auth.check_auth(module):
                    abort(403)

            @flask_app.route('/favicon.ico')
            def favicon():
                return send_from_directory(path.join(flask_app.root_path, "static", "images"), 'favicon.ico', mimetype='image/vnd.microsoft.icon')

            @flask_app.errorhandler(Exception)
            def handle_exception(e):
                if isinstance(e, HTTPException):
                    return e
                # now you're handling non-HTTP exceptions only
                current_app.logger.error("Exception while loading the page %s %s. Exception %s", request.method, request.url, e)
                return render_template("error.jinja", error=e, url=request.url, method=request.method, args=request.args, form=request.form), 500

            @flask_app.context_processor
            def inject_data():
                braccio_interface = get_braccio_interface()
                zion_interface = get_zion_interface()
                ironboy_interface = get_ironboy_interface()
                chord_llm_config = get_chord_llm_config()

                if braccio_interface:
                    braccio_config = braccio_interface.config
                    braccio_status = braccio_interface.running
                    braccio_connected = braccio_interface.connected
                    has_braccio = True
                else:
                    braccio_config = None
                    has_braccio = braccio_status = braccio_connected = False

                if ironboy_interface:
                    ironboy_config = ironboy_interface.config
                    ironboy_status = ironboy_interface.running
                    ironboy_connected = ironboy_interface.connected
                    has_ironboy = True
                else:
                    ironboy_config = None
                    has_ironboy = ironboy_status = ironboy_connected = False

                if zion_interface:
                    zion_config = zion_interface.config
                else:
                    zion_config = None

                return dict(
                    DEBUG=app_config.DEBUG,
                    BASE_PATH=BASE_PATH,
                    platform=sys.platform,
                    tskin_config=app_config.TSKIN,
                    hand=app_config.TSKIN.hand.value if app_config.TSKIN else None,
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
                    chord_llm_config=chord_llm_config
                )

        return flask_app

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
                force_stop_apps()
                stop_tskin()

                app = get_socket_app()
                if app and app.is_running:
                    app.stop()

        except Exception as e:
            logging.error(e)
        
        sys.exit(0)
        

    @staticmethod
    def build_interface(flask_app: Flask,auth: ShapeAuth,module: ShapeModule,
                        cls: type[T],config_folder: str) -> T | None:
        
        if not auth.check_auth(module):
            return None
        instance = cls(path.join(BASE_PATH, "config", config_folder))
        instance.init_app(flask_app)
        return instance