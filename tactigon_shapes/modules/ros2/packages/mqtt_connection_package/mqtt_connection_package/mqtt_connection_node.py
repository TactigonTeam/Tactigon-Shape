import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import paho.mqtt.client as mqtt
import json

class MqttConnectionNode(Node):
    def __init__(self):
        super().__init__('mqtt_connection_node')

        self.publisher_ = self.create_publisher(String, '/shape/data', 10)

        self.broker = 'broker.emqx.io'
        self.port = 1883
        self.topic = 'test/shape/data'

        self.client = mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id="mqtt_connection_node"
        )

        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message

        self.client.connect(
            self.broker,
            self.port,
            keepalive=60
        )

        self.client.loop_start()

        self.get_logger().info('MQTT Node started')
    
    def on_connect(self, client, userdata, flags, reason_code, properties):
        if reason_code == 0:
            self.get_logger().info(f'Connected to MQTT Broker: {self.broker}')
        
            client.subscribe(self.topic)

            self.get_logger().info(
                f'Subscribed on topic: {self.topic}'
            )

        else:
            self.get_logger().error(
                f'Failed to connect, reason code: {reason_code}'
            )

    def on_message(self, client, userdata, msg):
        try:
            data = msg.payload.decode('utf-8')

            json_data = json.loads(data)

            self.get_logger().info(f'Received message: {json_data}')

            ros_msg = String()
            ros_msg.data = json.dumps(json_data)
            self.publisher_.publish(ros_msg)
        
        except json.JSONDecodeError:
            self.get_logger().error('Received message is not valid JSON')
        
        except Exception as e:
            self.get_logger().error(f'Error: {e}')

    def destroy_node(self):
        self.client.loop_stop()
        self.client.disconnect()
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