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


import time
from tactigon_ironboy import IronBoy as IronBoyBase, IronBoyCommand

from tactigon_shapes.modules.ironboy.models import IronBoyConfigWrapper
from tactigon_shapes.extensions.worker_extension import SocketData, WorkerExtension
from tactigon_shapes.extensions.workers import ABCWorker


class IronBoyWorker(ABCWorker):
    """Adapter exposing the IronBoy thread through the worker API."""
    ironboy: IronBoyBase

    def __init__(self, config: IronBoyConfigWrapper):
        super().__init__()
        self.ironboy = IronBoyBase(config)

    @property
    def running(self) -> bool:
        return self.ironboy.is_alive()

    def run(self):
        # the IronBoy thread runs itself once started
        pass

    def start(self):
        self.ironboy.start()

    def stop(self, timeout: float | None = None):
        if timeout is None:
            self.ironboy.stop()
        else:
            self.ironboy.stop(timeout)


class IronBoy(WorkerExtension[IronBoyConfigWrapper, IronBoyWorker]):
    @property
    def executing(self) -> bool:
        return self._worker.ironboy.executing if self._worker else False
    
    @property
    def connected(self) -> bool:
        return bool(self._worker.ironboy.connected) if self._worker else False

    def get_socket_data(self) -> SocketData:
        return SocketData(
            running=self.running,
            connected=self.connected
        )

    def create_worker(self, config: IronBoyConfigWrapper) -> IronBoyWorker:
        return IronBoyWorker(config)

    def command(self, command: IronBoyCommand, reps: int = 1) -> bool:
        if not self._worker:
            return False

        ironboy = self._worker.ironboy

        if not ironboy.send_command(command=command, iterations=reps):
            return False
        while True:
            if not ironboy.executing:
                return True
            if not ironboy._current_command:
                return False
            if ironboy._current_command.is_timeout:
                return False
            time.sleep(0.01)  
    
    def get_shape_blocks(self):
        return {
            "commands": [(c.name.replace("_", " ").title(), c.name) for c in IronBoyCommand if c != IronBoyCommand.ACK]
        }


    
            
