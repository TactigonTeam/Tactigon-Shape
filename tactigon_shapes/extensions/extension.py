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
from flask import Flask, current_app,has_app_context
from abc import ABC, abstractmethod
from threading import Thread, Event as ThreadEvent
from multiprocessing import Process, Event as MPEvent


from tactigon_shapes.extensions.extension_config import ExtensionConfig, C


class Extension(ABC, Generic[C]):
    _config_class: type[C]
    _requires_auth: bool = True

    def __new__(cls, *args, **kwargs):
        if cls._requires_auth:
            from tactigon_shapes.modules.keys.extension import ShapeAuth

            auth = get_interface(ShapeAuth)
            if auth is None or not auth.check_auth(cls.__name__):
                return None
        return super().__new__(cls)

    def __init_subclass__(cls, **kwargs):
        super().__init_subclass__(**kwargs)
        for base in getattr(cls, "__orig_bases__", ()):
            origin = get_origin(base)
            if isinstance(origin, type) and issubclass(origin, Extension):
                config_type = get_args(base)[0]
                if isinstance(config_type, type):
                    cls._config_class = config_type

    def __init__(self, config: C | None = None):
        self._logger = logging.getLogger(self.name)
        self.configure(config)
        self.post_init()
    
    @property
    def name(self) -> str:
        return type(self).__name__

    def post_load_config(self):
        pass

    def configure(self, config: C | None = None):
        self._config = config
        self.post_load_config()

    @abstractmethod
    def reset(self):
        pass

    @abstractmethod
    def get_shape_blocks(self) -> dict:
        pass

    def post_init(self):
        pass


T = TypeVar("T", bound=Extension)


def get_interface(interface: type[T], app: Flask = current_app) -> T | None:
    if app is current_app and not has_app_context():
        return None
    ext = app.extensions.get(get_interface_name(interface))
    if isinstance(ext, interface):
        return ext
    return None


def get_interface_name(interface: type[Extension]) -> str:
    return interface.__name__