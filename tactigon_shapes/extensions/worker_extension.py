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
from typing import Generic
from abc import abstractmethod
from dataclasses import dataclass

from tactigon_shapes.extensions.extension_config import C
from tactigon_shapes.extensions.configurable_extension import ConfigurableExtension
from tactigon_shapes.extensions.workers import W


@dataclass
class SocketData:
    running: bool
    connected: bool = False

    def toJSON(self) -> dict:
        return self.__dict__


class WorkerExtension(ConfigurableExtension[C], Generic[C, W]):
    """Interface that owns a worker (thread or process) and keeps its reference:
    `class MyInterface(WorkerInterface[MyConfig, MyWorker])`.
    """
    _worker: W | None = None

    @property
    def running(self) -> bool:
        return self._worker.is_running if self._worker else False

    @abstractmethod
    def create_worker(self, config: C) -> W:
        """Build the (not started) worker from the current config."""

    def get_socket_data(self) -> SocketData:
        return SocketData(
            running=self.running,
            connected=bool(self._worker) if self._worker else False
        )

    def start(self):
        if self._worker:
            self.stop()

        if self._config:
            self._worker = self.create_worker(self._config)
            self._worker.start()

    def stop(self):
        if self._worker and self._worker.is_running:
            self._worker.stop()

        self._worker = None