import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import psutil
import json

class SystemInfoPublisher(Node):
    def __init__(self):
        super().__init__('system_info_publisher')
        self.publisher_ = self.create_publisher(String, 'system_info', 10)
        self.timer = self.create_timer(1.0, self.publish_system_info)
        self.get_logger().info("System Info Publisher Node has started.")

    def publish_system_info(self):
        info = {
            "cpu_usage": psutil.cpu_percent(interval=None),
            "memory_usage": psutil.virtual_memory().percent,
            "disk_usage": psutil.disk_usage('/').percent
        }
        msg = String()
        msg.data = json.dumps(info)
        self.publisher_.publish(msg)
        self.get_logger().info(f"Published system info: {msg.data}")


def main(args=None):
    rclpy.init(args=args)
    node = SystemInfoPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

