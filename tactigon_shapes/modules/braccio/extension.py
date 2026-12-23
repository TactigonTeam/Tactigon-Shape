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
import asyncio
import json
import os
from flask import Flask
from bleak import BleakClient, BleakScanner
from threading import Thread, Event
from queue import Queue

from typing import Tuple

from tactigon_shapes.extensions.worker_extension import SocketData, WorkerExtension
from tactigon_shapes.extensions.workers import ThreadWorker
from tactigon_shapes.modules.braccio.middleware import Solver
from tactigon_shapes.modules.braccio.models import BraccioConfig, BraccioCommand, BraccioPosition, CommandStatus, Wrist, Gripper

class BraccioWorker(ThreadWorker):
    TICK: float = 0.1
    CMD: str = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
    STATUS: str = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

    config: BraccioConfig

    solver: Solver
    _cmd_status: CommandStatus | None
    client: BleakClient | None
    _running: bool = False
    x_coord: float = 0
    y_coord: float = 0
    z_coord: float = 0
    base_angle: int = 0
    shoulder_angle: int = 0
    elbow_angle: int = 0
    wrist_angle: int = 0
    wrist_position: Wrist = Wrist.HORIZONTAL
    gripper_position: Gripper = Gripper.CLOSE

    def __init__(self, config: BraccioConfig):
        ThreadWorker.__init__(self)

        self.config = config
        self.command_queue = Queue()
        self.solver = Solver()
        self._cmd_status = None
        self.client = None

    @property
    def connected(self) -> bool:
        return self.client.is_connected if self.client else False
    
    @staticmethod
    def get_cmd_string(command: BraccioCommand):
        return f"{command.toString()}|"

    @staticmethod
    def get_cmd_bytes(command: BraccioCommand):
        return BraccioWorker.get_cmd_string(command).encode()

    def run(self):
        self.loop = asyncio.new_event_loop()
        self.loop.run_until_complete(self.loop.create_task(self.main()))

    def update(self, char, data: bytearray):
        recv = data.decode()
        self._cmd_status = CommandStatus(recv)

    async def main(self):
        while not self._stop_event.is_set():
            self.client = BleakClient(self.config.address)
            try:
                await self.client.connect()
                await self.client.start_notify(BraccioWorker.STATUS, self.update)
            except Exception as e:
                self._logger.error("Braccio %s connection error: %r", self.config.address, e)

            while self.client.is_connected:
                if self._stop_event.is_set():
                    await self.client.disconnect()
                    return

                command = self.get_command()
                if command:
                    self._cmd_status = CommandStatus.EXECUTING
                    command_bytes = self.get_cmd_bytes(command)
                    while command_bytes:
                        payload = command_bytes[:20]
                        command_bytes = command_bytes[20:]
                        await self.client.write_gatt_char(
                            self.CMD,
                            payload
                        )

                await asyncio.sleep(self.TICK)

            await asyncio.sleep(self.TICK)

        if self.client:
            await self.client.disconnect()

    def add_command(self, command: BraccioCommand):
        self.command_queue.put(command)

    def get_command(self) -> BraccioCommand | None:
        try:
            return self.command_queue.get_nowait()
        except Exception as e:
            return None
        
    def send_command(self, command: BraccioCommand, timeout: float = 10) -> Tuple[bool, CommandStatus, float]:
        self.add_command(command)
        t = 0

        while t < timeout:
            cmd_status = self._cmd_status
            if cmd_status and cmd_status is not CommandStatus.EXECUTING:
                self._cmd_status = None
                return (cmd_status is CommandStatus.OK, cmd_status, t)
                
            t += self.TICK
            time.sleep(self.TICK) 
        
        self._cmd_status = None
        return (False, CommandStatus.TIMEOUT, t)

    def x(self, value: float):
        return self.move(value, self._y, self._z)
    
    def y(self, value: float):
        return self.move(self._x, value, self._z)
    
    def z(self, value: float):
        return self.move(self._x, self._y, value)

    def wrist(self, wrist: Wrist):
        self.wrist_position = wrist

        return self.send_command(
            BraccioCommand.Move(
                BraccioPosition(
                    self.base_angle, 
                    self.shoulder_angle, 
                    self.elbow_angle, 
                    self.wrist_angle, 
                    self.wrist_position, 
                    self.gripper_position)
                )
        )
    
    def gripper(self, gripper: Gripper):
        self.gripper_position = gripper

        return self.send_command(
            BraccioCommand.Move(
                BraccioPosition(
                    self.base_angle, 
                    self.shoulder_angle, 
                    self.elbow_angle, 
                    self.wrist_angle, 
                    self.wrist_position, 
                    self.gripper_position)
                )
        )

    def move(self, x: float, y: float, z: float, wrist: Wrist = Wrist.HORIZONTAL, gripper: Gripper = Gripper.CLOSE, timeout: float = 10) -> Tuple[bool, CommandStatus, float]:
        try:
            self.base_angle, self.shoulder_angle, self.elbow_angle, self.wrist_angle, self._x, self._y, self._z = self.solver.move_to_position_cart(x, y, z)
            self.wrist_position = wrist
            self.gripper_position = gripper
        except Exception as e:
            return (False, CommandStatus.OUT_OF_RANGE, 0)
        
        return self.send_command(
            BraccioCommand.Move(
                BraccioPosition(
                    self.base_angle, 
                    self.shoulder_angle, 
                    self.elbow_angle, 
                    self.wrist_angle, 
                    self.wrist_position, 
                    self.gripper_position)
                )
            , timeout
        )
        
    def home(self) -> Tuple[bool, CommandStatus, float]:
        return self.send_command(BraccioCommand.Home())

    def on(self) -> Tuple[bool, CommandStatus, float]:
        return self.send_command(BraccioCommand.On())

    def off(self) -> Tuple[bool, CommandStatus, float]:
        return self.send_command(BraccioCommand.Off())


class Braccio(WorkerExtension[BraccioConfig, BraccioWorker]):    
    @property
    def connected(self) -> bool:
        return bool(self._worker.connected) if self._worker else False

    def find_devices(self) -> list[dict]:
        async def find_devices():
            devices = await BleakScanner.discover()
            return filter(lambda d: str(d.name).upper().startswith("ADA") , devices)
    
        return [{"name": d.name, "id": d.address, "address": d.address} for d in asyncio.run(find_devices())]

    def get_socket_data(self) -> SocketData:
        return SocketData(
            running=self.running,
            connected=self.connected
        )

    def get_shape_blocks(self) -> dict:
        return {
            "wrist": [[e.name.capitalize(), e.name] for e in Wrist],
            "gripper": [[e.name.capitalize(), e.name] for e in Gripper]
        }

    def create_worker(self, config: BraccioConfig) -> BraccioWorker:
        return BraccioWorker(config)

    def start(self):
        super().start()
        if self._worker:
            self.move(0, 100, 100)
            
    def wrist(self, wrist: Wrist):
        if self._worker:
            return self._worker.wrist(wrist)

        return None
    
    def gripper(self, gripper: Gripper):
        if self._worker:
            return self._worker.gripper(gripper)
        
        return None
    
    def move(self, x: float, y: float, z: float, timeout: float = 10):
        if self._worker:
            return self._worker.move(x, y, z, self._worker.wrist_position, self._worker.gripper_position, timeout)
        
        return None
        
    def home(self):
        if self._worker:
            return self._worker.home()
        
        return None

    def on(self):
        if self._worker:
            return self._worker.on()
        
        return None

    def off(self):
        if self._worker:
            return self._worker.off()
        
        return None