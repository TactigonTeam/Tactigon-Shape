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

from typing import TypeVar
from abc import ABC, abstractmethod
from threading import Thread, Event as ThreadEvent, current_thread
from multiprocessing import Process, Event as MPEvent


class ABCWorker(ABC):
    TICK: float = 0.02
    _logger: logging.Logger

    def __init__(self):
        self._logger = logging.getLogger(self.name)

    @property
    def name(self) -> str:
        return type(self).__name__

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, exception_type, exception_value, exception_traceback):
        self.stop()

    @property
    @abstractmethod
    def running(self) -> bool:
        pass

    @abstractmethod
    def run(self):
        pass

    @abstractmethod
    def start(self):
        pass

    @abstractmethod
    def stop(self, timeout: float | None = None):
        pass

    @property
    def is_running(self) -> bool:
        return self.running


class ThreadWorker(ABCWorker, Thread, ABC):
    """Worker running in a thread. `run()` must loop on `while not self._stop_event.is_set()`."""

    def __init__(self):
        Thread.__init__(self, daemon=True)
        ABCWorker.__init__(self)
        self._stop_event = ThreadEvent()

    @property
    def running(self) -> bool:
        return self.is_alive() and not self._stop_event.is_set()

    @abstractmethod
    def run(self):
        pass

    def start(self):
        self._stop_event.clear()
        Thread.start(self)

    def stop(self, timeout: float | None = None):
        self._stop_event.set()
        if self.is_alive() and current_thread() is not self:
            Thread.join(self, timeout)


class ProcessWorker(ABCWorker, Process, ABC):
    """Worker running in a separate process. `run()` must loop on `while not self._stop_event.is_set()`."""

    def __init__(self):
        Process.__init__(self, daemon=True)
        ABCWorker.__init__(self)
        self._stop_event = MPEvent()

    @property
    def running(self) -> bool:
        return self.is_alive() and not self._stop_event.is_set()

    @abstractmethod
    def run(self):
        pass

    def start(self):
        self._stop_event.clear()
        Process.start(self)

    def stop(self, timeout: float | None = None):
        self._stop_event.set()
        if self.is_alive():
            Process.join(self, timeout)


W = TypeVar("W", bound=ABCWorker)
