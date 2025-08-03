import time
import math
import serial
import struct
import numpy as np
import threading
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Vector3

key = 0
buff = {}
angularVelocity = [0, 0, 0]
acceleration = [0, 0, 0]
magnetometer = [0, 0, 0]
angle_degree = [0, 0, 0]


def hex_to_short(raw_data):
    return list(struct.unpack("hhhh", bytearray(raw_data)))


def check_sum(list_data, check_data):
    return sum(list_data) & 0xff == check_data


def handle_serial_data(raw_data):
    global buff, key, angle_degree, magnetometer, acceleration, angularVelocity
    angle_flag = False
    buff[key] = raw_data
    key += 1
    if buff[0] != 0x55:
        key = 0
        return
    if key < 11:
        return
    else:
        data_buff = list(buff.values())
        if buff[1] == 0x51 and check_sum(data_buff[0:10], data_buff[10]):
            acceleration[:] = [hex_to_short(data_buff[2:10])[i] / 32768.0 * 16 * 9.8 for i in range(3)]
        elif buff[1] == 0x52 and check_sum(data_buff[0:10], data_buff[10]):
            angularVelocity[:] = [hex_to_short(data_buff[2:10])[i] / 32768.0 * 2000 * math.pi / 180 for i in range(3)]
        elif buff[1] == 0x53 and check_sum(data_buff[0:10], data_buff[10]):
            angle_degree[:] = [hex_to_short(data_buff[2:10])[i] / 32768.0 * 180 for i in range(3)]
            angle_flag = True
        elif buff[1] == 0x54 and check_sum(data_buff[0:10], data_buff[10]):
            magnetometer[:] = hex_to_short(data_buff[2:10])

        buff.clear()
        key = 0
        return angle_flag


def get_quaternion_from_euler(roll, pitch, yaw):
    qx = np.sin(roll / 2) * np.cos(pitch / 2) * np.cos(yaw / 2) - np.cos(roll / 2) * np.sin(pitch / 2) * np.sin(yaw / 2)
    qy = np.cos(roll / 2) * np.sin(pitch / 2) * np.cos(yaw / 2) + np.sin(roll / 2) * np.cos(pitch / 2) * np.sin(yaw / 2)
    qz = np.cos(roll / 2) * np.cos(pitch / 2) * np.sin(yaw / 2) - np.sin(roll / 2) * np.sin(pitch / 2) * np.cos(yaw / 2)
    qw = np.cos(roll / 2) * np.cos(pitch / 2) * np.cos(yaw / 2) + np.sin(roll / 2) * np.sin(pitch / 2) * np.sin(yaw / 2)
    return [qx, qy, qz, qw]


def normalize_angle(deg):
    while deg > 180:
        deg -= 360
    while deg < -180:
        deg += 360
    return deg


class IMUDriverNode(Node):
    def __init__(self, port_name):
        super().__init__('imu_driver_node')

        self.imu_msg = Imu()
        self.imu_msg.header.frame_id = 'imu_link'

        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.rpy_pub = self.create_publisher(Vector3, 'imu/rpy', 10)
        self.heading_pub = self.create_publisher(Vector3, 'imu/heading', 10)
        self.cal_rpy_pub = self.create_publisher(Vector3, 'imu/cal_rpy', 10)
        self.relative_yaw_pub = self.create_publisher(Vector3, 'imu/relative_yaw', 10)

        # 기준 yaw 관련
        self.yaw_samples = []
        self.initial_yaw_offset = None
        self.start_time = time.time()

        # 드라이버 스레드 시작
        self.driver_thread = threading.Thread(target=self.driver_loop, args=(port_name,))
        self.driver_thread.start()

    def driver_loop(self, port_name):
        try:
            ser = serial.Serial(port="/dev/imu_usb", baudrate=9600, timeout=0.5)
            if ser.isOpen():
                self.get_logger().info("✔ IMU 포트 연결 성공")
        except Exception as e:
            self.get_logger().error(f"✖ 포트 연결 실패: {e}")
            exit(0)

        while True:
            try:
                count = ser.in_waiting
            except Exception as e:
                self.get_logger().error(f"시리얼 오류: {e}")
                exit(0)
            else:
                if count > 0:
                    data = ser.read(count)
                    for i in range(count):
                        if handle_serial_data(data[i]):
                            self.imu_data()

    def imu_data(self):
        ax, ay, az = acceleration
        gx, gy, gz = angularVelocity
        roll, pitch, yaw = angle_degree

        # 상대 yaw 계산
        relative_yaw_msg = Vector3()
        if self.initial_yaw_offset is None:
            self.yaw_samples.append(yaw)
            elapsed = time.time() - self.start_time
            if elapsed >= 10:
                self.initial_yaw_offset = sum(self.yaw_samples) / len(self.yaw_samples)
                self.get_logger().info(f"기준 yaw 설정 완료: {self.initial_yaw_offset:.2f}°")
        else:
            relative = (yaw - self.initial_yaw_offset + 360) % 360
            relative_yaw_msg.z = relative
            self.relative_yaw_pub.publish(relative_yaw_msg)

        # ROS 메시지 설정
        self.imu_msg.header.stamp = self.get_clock().now().to_msg()
        self.imu_msg.linear_acceleration.x = float(ax)
        self.imu_msg.linear_acceleration.y = float(ay)
        self.imu_msg.linear_acceleration.z = float(az)
        self.imu_msg.angular_velocity.x = float(gx)
        self.imu_msg.angular_velocity.y = float(gy)
        self.imu_msg.angular_velocity.z = float(gz)

        # orientation
        roll_rad = math.radians(roll)
        pitch_rad = math.radians(pitch)
        yaw_rad = math.radians(yaw)
        q = get_quaternion_from_euler(roll_rad, pitch_rad, yaw_rad)
        self.imu_msg.orientation.x = q[0]
        self.imu_msg.orientation.y = q[1]
        self.imu_msg.orientation.z = q[2]
        self.imu_msg.orientation.w = q[3]

        self.imu_pub.publish(self.imu_msg)

        # RPY 퍼블리시
        rpy_msg = Vector3()
        rpy_msg.x = roll
        rpy_msg.y = pitch
        rpy_msg.z = yaw
        self.rpy_pub.publish(rpy_msg)

        # heading (magnetometer)
        mx, my = magnetometer[0], magnetometer[1]
        heading = (math.degrees(math.atan2(my, mx)) + 360) % 360
        heading_msg = Vector3()
        heading_msg.x = heading
        self.heading_pub.publish(heading_msg)

        # 예제용 RPY (계산 기반)
        cal_roll, cal_pitch, cal_yaw = self.compute_orientation(gx, gy, gz, ax, ay, az, 0.01)
        cal_msg = Vector3()
        cal_msg.x = math.degrees(cal_roll)
        cal_msg.y = math.degrees(cal_pitch)
        cal_msg.z = math.degrees(cal_yaw)
        self.cal_rpy_pub.publish(cal_msg)

    def compute_orientation(self, wx, wy, wz, ax, ay, az, dt):
        Rx = np.array([[1, 0, 0],
                       [0, math.cos(ax), -math.sin(ax)],
                       [0, math.sin(ax), math.cos(ax)]])
        Ry = np.array([[math.cos(ay), 0, math.sin(ay)],
                       [0, 1, 0],
                       [-math.sin(ay), 0, math.cos(ay)]])
        Rz = np.array([[math.cos(wz), -math.sin(wz), 0],
                       [math.sin(wz), math.cos(wz), 0],
                       [0, 0, 1]])
        R = Rz.dot(Ry).dot(Rx)
        roll = math.atan2(R[2][1], R[2][2])
        pitch = math.atan2(-R[2][0], math.sqrt(R[2][1] ** 2 + R[2][2] ** 2))
        yaw = math.atan2(R[1][0], R[0][0])
        return roll, pitch, yaw


def main():
    rclpy.init()
    node = IMUDriverNode('/dev/imu_usb')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
