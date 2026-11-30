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


class InterfaceConfig(ABC):
    @abstractmethod
    def toJSON(self) -> dict:
        pass

    @classmethod
    @abstractmethod
    def FromJSON(cls, data: dict):
        pass

    @classmethod
    def Default(cls):
        return None


C = TypeVar("C", bound=InterfaceConfig)


class Interface(ABC, Generic[C]):
    _config_class: type[C]

    def __init_subclass__(cls, **kwargs):
        super().__init_subclass__(**kwargs)
        for base in getattr(cls, "__orig_bases__", ()):
            origin = get_origin(base)
            if isinstance(origin, type) and issubclass(origin, Interface):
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

    @abstractmethod
    def configure(self, config: C | None = None):
        pass

    @abstractmethod
    def reset(self):
        pass

    @abstractmethod
    def get_shape_blocks(self) -> dict:
        pass

    def post_init(self):
        pass


T = TypeVar("T", bound=Interface)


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
        return False if self._config is None else True

    @property
    def can_run(self) -> bool:
        return self.configured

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
            json.dump(config.toJSON(), f)

        self._logger.info("%s configuration saved.", self.name)
        self.configure()

    def reset(self):
        """ remove config file and reloads it
        """
        if path.exists(self._config_path) and path.exists(self.config_file):
            remove(self.config_file)

        self.configure()


class InterfaceWorker(ABC):
    TICK: float = 0.02
    _logger: logging.Logger

    def __init__(self):
        self._logger = logging.getLogger(self.name)

    @property
    def name(self) -> str:
        return type(self).__name__

    @property
    @abstractmethod
    def is_running(self) -> bool:
        pass

    @abstractmethod
    def run(self):
        pass

    @abstractmethod
    def start(self):
        pass

    @abstractmethod
    def stop(self):
        pass


class InterfaceThread(InterfaceWorker, Thread, ABC):
    _stop_event: ThreadEvent
    _logger: logging.Logger

    def __init__(self):
        Thread.__init__(self, daemon=False)
        self._logger = logging.getLogger(self.name)
        self._stop_event = ThreadEvent()

    def run(self):
        while not self._stop_event.is_set():
            self.main()
            time.sleep(self.TICK)

    @abstractmethod
    def main(self):
        pass

    @property
    def is_running(self) -> bool:
        return not self._stop_event.is_set() and self.is_alive()

    def start(self):
        self._stop_event.clear()
        Thread.start(self)

    def stop(self):
        self._stop_event.set()
        Thread.join(self)


TH = TypeVar("TH", bound=InterfaceThread)


class ThreadedInterface(ConfigurableInterface[C], Generic[C, TH]):
    """Interface that runs a thread: `class MyInterface(ThreadedInterface[MyConfig, MyThread])`."""
    _thread: TH | None = None

    @property
    def thread(self) -> TH | None:
        return self._thread

    @thread.setter
    def thread(self, thread: TH | None):
        self._thread = thread

    @property
    def running(self) -> bool:
        if self._thread:
            return self._thread.is_running

        return False

    def stop(self):
        if self.running and self.thread:
            self.thread.stop()
            if self.thread.is_alive():
                self.thread.join(0.5)

        self.thread = None


class InterfaceProcess(InterfaceWorker, Process, ABC):
    _logger: logging.Logger

    def __init__(self):
        Process.__init__(self)
        self._logger = logging.getLogger(self.name)
        self._stop_event = MPEvent()

    @abstractmethod
    def run(self):
        pass

    @property
    def is_running(self) -> bool:
        return not self._stop_event.is_set() and self.is_alive()

    def start(self):
        self._stop_event.clear()
        Process.start(self)

    def stop(self):
        self._stop_event.set()
        Process.join(self)


TP = TypeVar("TP", bound=InterfaceProcess)


class ProcessInterface(ConfigurableInterface[C], Generic[C, TP]):
    _process: TP | None = None

    @property
    def process(self) -> TP | None:
        return self._process

    @process.setter
    def process(self, process: TP | None):
        self._process = process

    @property
    def running(self) -> bool:
        if self._process:
            return self._process.is_running

        return False

    def stop(self):
        if self.running and self.process:
            self.process.stop()
            if self.process.is_alive():
                self.process.join(0.5)

        self.process = None


def get_interface(interface: type[T], app: Flask = current_app) -> T | None:
    ext = app.extensions.get(get_interface_name(interface))
    if isinstance(ext, interface):
        return ext
    return None


def get_interface_name(interface: type[Interface]) -> str:
    return interface.__name__