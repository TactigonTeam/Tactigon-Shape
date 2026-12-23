import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from std_msgs.msg import String

import paho.mqtt.client as mqtt
import json

from dataclasses import dataclass, fields


@dataclass
class ConfigParams:
    broker: str = "broker.emqx.io"
    port: int = 1883
    mqtt_topic: str = "test/shape/data"
    ros_topic: str = "/shape/data"
    client_id: str = "tactigon_shape_id"
    keepalive: int = 60

    @classmethod
    def from_node(cls, node):

        defaults = cls()
        params = {}

        for field in fields(cls):

            param = node.declare_parameter(field.name)

            if param.type_ == Parameter.Type.NOT_SET:
                params[field.name] = getattr(defaults, field.name)
            else:
                params[field.name] = param.value

        return cls(**params)


class MqttConnectionNode(Node):

    def __init__(self):
        super().__init__('mqtt_connection_node')

        self.config = ConfigParams.from_node(self)

        self.get_logger().info(
            f'MQTT configuration loaded: '
            f'{self.config.broker}:{self.config.port}'
        )

        # ROS Publisher
        self.publisher_ = self.create_publisher(
            String,
            self.config.ros_topic,
            10
        )

        # MQTT Client
        self.client = mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id=self.config.client_id
        )

        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message

        self.client.connect(
            self.config.broker,
            self.config.port,
            keepalive=self.config.keepalive
        )

        self.client.loop_start()

        self.get_logger().info('MQTT client started')

    def on_connect(self, client, userdata, flags, reason_code, properties):

        if reason_code == 0:

            self.get_logger().info(
                f'Connected to MQTT Broker: {self.config.broker}'
            )

            client.subscribe(self.config.mqtt_topic)

            self.get_logger().info(
                f'Subscribed to topic: {self.config.mqtt_topic}'
            )

        else:
            self.get_logger().error(
                f'Failed to connect, reason code: {reason_code}'
            )

    def on_message(self, client, userdata, msg):

        try:
            data = msg.payload.decode('utf-8')
            json_data = json.loads(data)

            self.get_logger().info(
                f'Received message: {json_data}'
            )

            ros_msg = String()
            ros_msg.data = json.dumps(json_data)

            self.publisher_.publish(ros_msg)

        except json.JSONDecodeError:
            self.get_logger().error(
                'Received message is not valid JSON'
            )

        except UnicodeDecodeError:
            self.get_logger().error(
                'Received message is not valid UTF-8'
            )

        except Exception as e:
            self.get_logger().error(f'Message processing error: {e}')

    def destroy_node(self):

        self.get_logger().info('Stopping MQTT connection...')

        self.client.disconnect()
        self.client.loop_stop()

        self.get_logger().info('MQTT connection stopped')

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = MqttConnectionNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()