import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3

class RelativeYawPrinter(Node):
    def __init__(self):
        super().__init__('relative_yaw_printer')
        self.subscription = self.create_subscription(
            Vector3,
            '/imu/relative_yaw',
            self.listener_callback,
            10
        )

    def listener_callback(self, msg):
        self.get_logger().info(f"Relative Yaw: {msg.z:.2f}°")

def main(args=None):
    rclpy.init(args=args)
    node = RelativeYawPrinter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
