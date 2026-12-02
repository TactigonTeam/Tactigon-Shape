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

from typing import Generic
from abc import abstractmethod


from tactigon_shapes.interfaces.interface_config import C
from tactigon_shapes.interfaces.configurable_interface import ConfigurableInterface
from tactigon_shapes.interfaces.workers import W


class WorkerInterface(ConfigurableInterface[C], Generic[C, W]):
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