#********************************************************************************
# Copyright (c) 2025 Next Industries s.r.l.
#
# This program and the accompanying materials are made available under the
# terms of the Apache 2.0 which is available at http://www.apache.org/licenses/LICENSE-2.0
#
# SPDX-License-Identifier: Apache-2.0
#
# Contributors:
# Massimiliano Bellino
# Stefano Barbareschi
#********************************************************************************

import json
from concurrent.futures import Future
from rclpy.node import Node

from braccio_ros_msgs.msg import (
    BraccioCommand as BraccioCommandMsg,
    BraccioMove,
    BraccioWrist,
    BraccioGripper,
    BraccioHome,
    BraccioOn,
    BraccioOff,
    BraccioResponse,
)

from braccio_ros.client import BraccioClient, Result
from braccio_ros.models import BraccioCommand, BraccioPosition, BraccioRosConfig, CommandStatus, Gripper, Wrist
from braccio_ros.solver import Solver

class BraccioRosNode(Node):
    """
    Controls an Arduino Braccio over BLE.

    Subscribes (braccio_ros_msgs):
        command_topic: BraccioCommand  position, wrist and gripper
        move_topic:    BraccioMove     position only (wrist and gripper unchanged)
        wrist_topic:   BraccioWrist    wrist only (position and gripper unchanged)
        gripper_topic: BraccioGripper  gripper only (position and wrist unchanged)
        home_topic:    BraccioHome
        on_topic:      BraccioOn
        off_topic:     BraccioOff

    Publishes on `status_topic` a BraccioResponse for every command received.
    """
    config: BraccioRosConfig

    INITIAL_POSITION = (0, 100, 100)
    INITIAL_WRIST = Wrist.HORIZONTAL
    INITIAL_GRIPPER = Gripper.CLOSE

    def __init__(self, config_path: str):
        Node.__init__(self, BraccioRosNode.__name__)
        self.get_logger().info("Starting Braccio Node...")

        self.config = self.load_config(config_path)

        self.solver = Solver()
        self.angles = self.solver.move_to_position_cart(*self.INITIAL_POSITION)
        self.wrist = self.INITIAL_WRIST
        self.gripper = self.INITIAL_GRIPPER

        self.client = BraccioClient(self.config.address, self.get_logger(), self.go_to_initial_position)
        self.client.start()

        self._publisher = self.create_publisher(BraccioResponse, self.config.status_topic, 10)
        self.create_subscription(BraccioCommandMsg, self.config.command_topic, self.on_command, 10)
        self.create_subscription(BraccioMove, self.config.move_topic, self.on_move, 10)
        self.create_subscription(BraccioWrist, self.config.wrist_topic, self.on_wrist, 10)
        self.create_subscription(BraccioGripper, self.config.gripper_topic, self.on_gripper, 10)
        self.create_subscription(BraccioHome, self.config.home_topic, self.on_home, 10)
        self.create_subscription(BraccioOn, self.config.on_topic, self.on_on, 10)
        self.create_subscription(BraccioOff, self.config.off_topic, self.on_off, 10)

        self.get_logger().info(
            "Braccio Node started. Listening on topics: "
            f"command={self.config.command_topic}, "
            f"move={self.config.move_topic}, "
            f"wrist={self.config.wrist_topic}, "
            f"gripper={self.config.gripper_topic}, "
            f"home={self.config.home_topic}, "
            f"on={self.config.on_topic}, "
            f"off={self.config.off_topic}. "
            f"Publishing status on: {self.config.status_topic}"
        )

    def load_config(self, config_path: str) -> BraccioRosConfig:
        with open(config_path) as cf:
            return BraccioRosConfig.FromJSON(json.load(cf))

    def go_to_initial_position(self):
        self.get_logger().info(f"First connection: moving to initial position {self.INITIAL_POSITION}, {self.INITIAL_WRIST.name}, {self.INITIAL_GRIPPER.name}")
        angles = self.solver.move_to_position_cart(*self.INITIAL_POSITION)
        self.send_position(angles, self.INITIAL_WRIST, self.INITIAL_GRIPPER)

    def destroy_node(self):
        self.client.stop()
        return super().destroy_node()

    def on_command(self, msg: BraccioCommandMsg):
        self.log_received(msg)
        try:
            wrist = Wrist[msg.wrist_state.upper()]
            gripper = Gripper[msg.gripper_state.upper()]
        except KeyError:
            self.fail(f"Invalid wrist_state {msg.wrist_state!r} or gripper_state {msg.gripper_state!r}", CommandStatus.ERROR_1)
            return

        self.move(msg.x, msg.y, msg.z, wrist, gripper)

    def on_move(self, msg: BraccioMove):
        self.log_received(msg)
        self.move(msg.x, msg.y, msg.z, self.wrist, self.gripper)

    def on_wrist(self, msg: BraccioWrist):
        self.log_received(msg)
        try:
            wrist = Wrist[msg.wrist_state.upper()]
        except KeyError:
            self.fail(f"Invalid wrist_state {msg.wrist_state!r}", CommandStatus.ERROR_1)
            return

        self.send_position(self.angles, wrist, self.gripper)

    def on_gripper(self, msg: BraccioGripper):
        self.log_received(msg)
        try:
            gripper = Gripper[msg.gripper_state.upper()]
        except KeyError:
            self.fail(f"Invalid gripper_state {msg.gripper_state!r}", CommandStatus.ERROR_1)
            return

        self.send_position(self.angles, self.wrist, gripper)

    def on_home(self, msg: BraccioHome):
        self.log_received(msg)
        self.send(BraccioCommand.Home())

    def on_on(self, msg: BraccioOn):
        self.log_received(msg)
        self.send(BraccioCommand.On())

    def on_off(self, msg: BraccioOff):
        self.log_received(msg)
        self.send(BraccioCommand.Off())

    def move(self, x: float, y: float, z: float, wrist: Wrist, gripper: Gripper):
        try:
            angles = self.solver.move_to_position_cart(x, y, z)
        except ValueError:
            self.fail(f"Position ({x}, {y}, {z}) out of range", CommandStatus.OUT_OF_RANGE)
            return

        self.send_position(angles, wrist, gripper)

    def send_position(self, angles: tuple[int, int, int, int], wrist: Wrist, gripper: Gripper):
        self.angles = angles
        self.wrist = wrist
        self.gripper = gripper
        self.send(BraccioCommand.Move(BraccioPosition(*angles, wrist, gripper)))

    def send(self, command: BraccioCommand):
        future = self.client.send(command, self.config.command_timeout)
        future.add_done_callback(self.on_result)

    def on_result(self, future: "Future[Result]"):
        try:
            result = future.result()
        except Exception as e:
            self.get_logger().error(f"Command failed: {e!r}")
            result = (False, CommandStatus.ERROR_2, 0.0)

        self.publish_status(result)

    def fail(self, error: str, status: CommandStatus):
        self.get_logger().error(error)
        self.publish_status((False, status, 0.0))

    def log_received(self, msg):
        if self.config.debug:
            self.get_logger().info(f"Received command: {msg}")

    def publish_status(self, result: Result):
        success, status, elapsed = result
        self._publisher.publish(BraccioResponse(success=success, status=status.name, move_time=float(elapsed)))
