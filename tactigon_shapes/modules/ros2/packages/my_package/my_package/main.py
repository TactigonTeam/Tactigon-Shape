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

import sys
import rclpy
from rclpy.logging import get_logger

import json
from rclpy.node import Node
from std_msgs.msg import String

class MyNode(Node):
    def __init__(self):
        super().__init__("my_node")

        print("Starting My node ------")
        self.get_logger().info("Starting My Node...")

        self._subscriber = self.create_subscription(
            String,
            "/my_subscription",
            self.on_message,
            10
        )

        self._publisher = self.create_publisher(
            String,
            "/my_publish",
            10
        )

        self.get_logger().info(
            "My Node started. Listening on topic: /my_subscription"
        )

    def on_message(self, msg: String):
        self.get_logger().info(f"Received message: {msg.data}")
        print(f"Received message: {msg.data}")

        response = String()
        response.data = f"Echo: {msg.data}"

        self._publisher.publish(response)
        

l = get_logger(MyNode.__name__)
def main(args=None):

    print("Starting My node ")

    l.error("Starting My node ")
    
    
    spin_node(args)

def spin_node( args=None):
    rclpy.init(args=args)
    
    node = MyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()

    rclpy.try_shutdown()

