import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import numpy as np
import serial
import time

class LidarMotorCommander(Node):
    def __init__(self):
        super().__init__('lidar_motor_commander')

        # QoS 설정 (BEST_EFFORT)
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10
        )

        # Lidar 구독자 생성
        self.subscription = self.create_subscription(
            LaserScan,
            'scan',
            self.scan_callback,
            qos_profile
        )

        # 시리얼 통신 설정
        try:
            self.ser = serial.Serial(
                port='/dev/ttyAMA0',
                baudrate=115200,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                bytesize=serial.EIGHTBITS,
                timeout=1
            )
            self.get_logger().info("Serial port opened successfully.")
        except Exception as e:
            self.get_logger().error(f"Serial port failed to open: {e}")
            self.ser = None

        # 퍼블리셔 (필요 시 사용 가능)
        self.publisher = self.create_publisher(String, '/motor_cmd', 10)

        # 설정
        self.obstacle_threshold = 0.5  # m
        self.last_cmd = None
        self.last_sent_time = self.get_clock().now()

    def scan_callback(self, msg):
        angle_increment = msg.angle_increment
        angle_min = msg.angle_min

        obstacle_angles = []
        min_angle = None
        max_angle = None
        min_distance = float('inf')
        max_distance = float('inf')

        for i, distance in enumerate(msg.ranges):
            angle = angle_min + i * angle_increment
            angle_deg = np.degrees(angle)

            if -90 <= angle_deg <= 90 and 0.0 < distance < self.obstacle_threshold:
                obstacle_angles.append(angle_deg)

                if min_angle is None or angle_deg < min_angle:
                    min_angle = angle_deg
                    min_distance = distance
                if max_angle is None or angle_deg > max_angle:
                    max_angle = angle_deg
                    max_distance = distance

        # 장애물 판단 및 방향 결정
        direction = None
        if obstacle_angles:
            if max_angle < 0:
                direction = 'L'
                self.get_logger().info(f'오른쪽에 장애물, 왼쪽으로 회피, 거리: {max_distance:.2f} m')
            elif min_angle > 0:
                direction = 'R'
                self.get_logger().info(f'왼쪽에 장애물, 오른쪽으로 회피, 거리: {min_distance:.2f} m')
            elif max_angle + min_angle > 0:
                direction = 'R'
                self.get_logger().info(f'전방 왼쪽에 장애물, 오른쪽으로 회피')
            elif max_angle + min_angle < 0:
                direction = 'L'
                self.get_logger().info(f'전방 오른쪽에 장애물, 왼쪽으로 회피')
        else:
            direction = 'F'
            self.get_logger().info('전방에 장애물 없음, 직진')

        # 중복 전송 방지 + 일정 주기 제한
        now = self.get_clock().now()
        if direction and (direction != self.last_cmd or (now - self.last_sent_time).nanoseconds > 1e9):
            self.send_motor_command(direction)
            self.last_cmd = direction
            self.last_sent_time = now

    def send_motor_command(self, cmd):
        # ROS2 퍼블리시
        msg = String()
        msg.data = cmd
        self.publisher.publish(msg)
        self.get_logger().info(f'Published and Sent: {cmd}')

        # 시리얼 전송
        if self.ser:
            self.ser.write(cmd.encode())

            time.sleep(0.1)
            if self.ser.in_waiting > 0:
                response = self.ser.read(self.ser.in_waiting).decode(errors='ignore')
                self.get_logger().info(f'Received Echo: {response.strip()}')
            else:
                self.get_logger().info('No echo received.')

def main(args=None):
    rclpy.init(args=args)
    node = LidarMotorCommander()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser:
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
