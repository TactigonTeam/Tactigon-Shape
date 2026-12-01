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
import json
import time

from os import path, makedirs, remove
from typing import Generic, TypeVar, get_args, get_origin
from flask import Flask, current_app
from abc import ABC, abstractmethod
from threading import Thread, Event as ThreadEvent
from multiprocessing import Process, Event as MPEvent


from tactigon_shapes.interfaces.interface_config import C
from tactigon_shapes.interfaces.interface import Interface


class ConfigurableInterface(Interface[C]):
    """Abstract interface bound to a config type: `class MyInterface(Interface[MyConfig])`.
    `config_class` is resolved automatically from the generic argument.
    """
    _config_path: str
    _config: C | None = None

    def __init__(self, config_path: str, app: Flask | None = None):
        self._logger = logging.getLogger(self.name)
        self._config_path = config_path
        self.configure()
        self.post_init()
        if app:
            self.init_app(app)

    @property
    def config_file(self) -> str:
        return path.join(self._config_path, "config.json")

    @property
    def configured(self) -> bool:
        return self._config.valid() if self._config is not None else False

    @property
    def config(self) -> C | None:
        return self._config

    def post_load_config(self):
        pass

    def init_app(self, flask_app: Flask):
        flask_app.extensions[self.name] = self

    def configure(self):        
        if path.exists(self.config_file):
            with open(self.config_file, "r") as f:
                self._config = self._config_class.FromJSON(json.load(f))
                self._logger.debug("%s configuration loaded. %s", self.name, self._config)
        else:
            self._config = None

        self.post_load_config()

    def save_config(self, config: C):
        if not path.exists(self._config_path):
            makedirs(self._config_path)

        with open(self.config_file, "w") as f:
            json.dump(config.toJSON(), f, indent=4)

        self._logger.info("%s configuration saved.", self.name)
        self.configure()

    def reset(self):
        """ remove config file and reloads it
        """
        if path.exists(self._config_path) and path.exists(self.config_file):
            remove(self.config_file)

        self.configure()