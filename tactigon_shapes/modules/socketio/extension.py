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

import logging

from threading import Thread, Event
from flask import Flask
from flask_socketio import SocketIO

from tactigon_shapes.extensions.extension import get_interface
from tactigon_shapes.extensions.worker_extension import SocketData
from tactigon_shapes.modules.tskin.extension import TSkin, TSkinSocketData
from tactigon_shapes.modules.ironboy.extension import IronBoy
from tactigon_shapes.modules.braccio.extension import Braccio
from tactigon_shapes.modules.shape.extension import Shape

class Socket(SocketIO):
    _TICK: float = 0.02
    socket_thread: Thread | None
    _stop_event: Event
    _shapes_app: Shape | None = None
    _braccio_interface: Braccio | None = None
    _ironboy_interface: IronBoy | None = None
    _tskin_interface: TSkin | None = None
    _last_connection_status: bool | None

    def __init__(self, app: Flask | None = None, **kwargs):
        self.socket_thread = None
        self._stop_event = Event()
        self._last_connection_status = None
        self._logger = logging.getLogger(Socket.__name__)

        SocketIO.__init__(self, app, **kwargs)

    def init_app(self, app: Flask, *args, **kwargs):
        SocketIO.init_app(self, app, *args, **kwargs)
        app.extensions[Socket.__name__] = self

        self._stop_event.clear()
        self.socket_thread = self.start_background_task(target=self.socket_emit_function)

    @property
    def running(self) -> bool:
        return not self._stop_event.is_set()

    @property
    def name(self) -> str:
        return Socket.__name__

    def load_interfaces(self, app: Flask):
        self._shapes_app = get_interface(Shape, app)
        self._braccio_interface = get_interface(Braccio, app)
        self._ironboy_interface = get_interface(IronBoy, app)
        self._tskin_interface = get_interface(TSkin, app)

    def stop(self):
        """
        Stop reading Tactigon Skin's data from the socket
        """
        self._stop_event.set()
        self.socket_thread = None

    def socket_emit_function(self):
        logging.info("Starting SocketIO Tactigon Skin thread")
        while not self._stop_event.is_set():
            payload = {
                "braccio": self._braccio_interface.get_socket_data().toJSON() if self._braccio_interface else SocketData(running=False, connected=False).toJSON(),
                "ironboy": self._ironboy_interface.get_socket_data().toJSON() if self._ironboy_interface else SocketData(running=False, connected=False).toJSON(),
                "tskin": self._tskin_interface.get_socket_data().toJSON() if self._tskin_interface else TSkinSocketData(running=False, connected=False).toJSON(),
            }
            
            self.emit("state", payload)

            if self._shapes_app:
                msg = self._shapes_app.get_log()
                if msg:
                    self.emit("logging", msg.toJSON(), callback=self._shapes_app.logging_read)

            self.sleep(Socket._TICK)  # type: ignore

        logging.info("Stopped SocketIO thread")