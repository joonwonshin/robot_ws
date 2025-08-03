# flask_bridge.py
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import threading

latest_filtered_location = {'lat': 37.3402, 'lng': 126.7331}

class OdometryListener(Node):
    def __init__(self):
        super().__init__('flask_bridge_node')
        self.subscription = self.create_subscription(
            Odometry,
            '/odometry/filtered',
            self.odom_callback,
            10
        )

    def odom_callback(self, msg):
        global latest_filtered_location
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # 출력용 (UTM 좌표 기준)
        print(f"📍 EKF 위치: x={x:.4f}, y={y:.4f}")

        latest_filtered_location['lat'] = y
        latest_filtered_location['lng'] = x

def ros_thread():
    rclpy.init()
    node = OdometryListener()
    rclpy.spin(node)
