import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
import math
import json
import os
import time
import numpy as np
from mpu9250_jmdev.registers import *
from mpu9250_jmdev.mpu_9250 import MPU9250

WAYPOINT_FILE = "/home/ubuntu/robot_ws/flask_server/waypoints.json"
ALPHA = 0.8  # IMU 신뢰도 (0~1)

class YawKalmanFilter:
    def __init__(self):
        self.yaw = 0.0
        self.bias = 0.0
        self.P = 1.0
        self.R = 5.0
        self.Q = 0.01

    def update(self, gyro_z, mag_yaw, dt):
        self.yaw += (gyro_z - self.bias) * dt
        self.P += self.Q
        K = self.P / (self.P + self.R)
        yaw_error = (mag_yaw - self.yaw + 540) % 360 - 180
        self.yaw += K * yaw_error
        self.bias += K * (gyro_z - self.bias)
        self.P *= (1 - K)
        self.yaw %= 360
        return self.yaw

def calibrate_gyro(samples=200):
    offset = np.zeros(3)
    for _ in range(samples):
        offset += np.array(mpu.readGyroscopeMaster())
        time.sleep(0.01)
    return offset / samples

def calculate_tilt_compensated_yaw(accel, mag):
    ax, ay, az = accel
    mx, my, mz = mag
    roll = math.atan2(ay, az)
    pitch = math.atan2(-ax, math.sqrt(ay**2 + az**2))
    mx2 = mx * math.cos(pitch) + mz * math.sin(pitch)
    my2 = mx * math.sin(roll) * math.sin(pitch) + my * math.cos(roll) - mz * math.sin(roll) * math.cos(pitch)
    yaw_rad = math.atan2(mx2, my2)
    return (-math.degrees(yaw_rad)) % 360

# IMU 초기화
mpu = MPU9250(
    address_ak=AK8963_ADDRESS,
    address_mpu_master=MPU9050_ADDRESS_68,
    address_mpu_slave=None,
    bus=1,
    gfs=GFS_250,
    afs=AFS_2G,
    mfs=AK8963_BIT_16,
    mode=AK8963_MODE_C100HZ
)
mpu.configure()
gyro_offset = calibrate_gyro()
kf = YawKalmanFilter()
prev_imu_time = time.time()


class MotorController(Node):
    def __init__(self):
        super().__init__('motor_controller_fused')

        self.waypoints = self.load_route(WAYPOINT_FILE)
        if not self.waypoints:
            self.get_logger().error("❌ 경로 파일이 비어있거나 없습니다.")
            return

        self.current_index = 0
        self.prev_position = None
        self.subscription = self.create_subscription(NavSatFix, '/gps/fix', self.gps_callback, 10)

    def load_route(self, path):
        if not os.path.exists(path):
            self.get_logger().error(f"🚫 경로 파일 '{path}'이 존재하지 않습니다.")
            return []
        with open(path, "r") as f:
            try:
                data = json.load(f)
                return data["coordinates"]
            except Exception as e:
                self.get_logger().error(f"❌ JSON 파싱 실패: {e}")
                return []

    def get_imu_yaw(self):
        global prev_imu_time
        now = time.time()
        dt = now - prev_imu_time
        prev_imu_time = now

        accel = np.array(mpu.readAccelerometerMaster())
        gyro = np.array(mpu.readGyroscopeMaster()) - gyro_offset
        mag_raw = np.array(mpu.readMagnetometerMaster())
        mag = mag_raw[[1, 0, 2]] * np.array([1, 1, -1])
        mag /= np.linalg.norm(mag)

        mag_yaw = calculate_tilt_compensated_yaw(accel, mag)
        return kf.update(gyro[2], mag_yaw, dt)

    def gps_callback(self, msg):
        curr_lat = msg.latitude
        curr_lon = msg.longitude
        current = {'lat': curr_lat, 'lon': curr_lon}

        if self.prev_position is None:
            self.prev_position = current
            self.get_logger().info("🟢 첫 위치 저장")
            return

        # 1. GPS 기반 bearing
        gps_bearing = self.calculate_bearing(
            self.prev_position['lat'], self.prev_position['lon'],
            current['lat'], current['lon']
        )

        # 2. IMU 기반 yaw
        imu_yaw = self.get_imu_yaw()

        # 3. 상보 필터로 결합
        fused_heading = (ALPHA * imu_yaw + (1 - ALPHA) * gps_bearing) % 360

        # 목표 위치
        if self.current_index >= len(self.waypoints):
            self.get_logger().info("✅ 모든 경로 이동 완료")
            return

        next_lat = self.waypoints[self.current_index][1]
        next_lon = self.waypoints[self.current_index][0]

        target_bearing = self.calculate_bearing(curr_lat, curr_lon, next_lat, next_lon)
        angle_diff = (target_bearing - fused_heading + 360) % 360

        if angle_diff < 15 or angle_diff > 345:
            direction = 'FORWARD'
        elif angle_diff < 180:
            direction = 'LEFT'
        else:
            direction = 'RIGHT'

        self.get_logger().info(f"📍 GPS: ({curr_lat:.6f}, {curr_lon:.6f})")
        self.get_logger().info(f"🧭 IMU yaw: {imu_yaw:.2f}°, GPS bearing: {gps_bearing:.2f}° → Fused: {fused_heading:.2f}°")
        self.get_logger().info(f"🎯 목표: {target_bearing:.2f}° → Δ: {angle_diff:.2f}° → {direction}")

        if self.haversine(curr_lat, curr_lon, next_lat, next_lon) < 3.0:
            self.get_logger().info("🚩 다음 waypoint 도달")
            self.current_index += 1

        self.prev_position = current

    def calculate_bearing(self, lat1, lon1, lat2, lon2):
        dLon = math.radians(lon2 - lon1)
        y = math.sin(dLon) * math.cos(math.radians(lat2))
        x = math.cos(math.radians(lat1)) * math.sin(math.radians(lat2)) - \
            math.sin(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.cos(dLon)
        bearing = math.degrees(math.atan2(y, x))
        return (bearing + 360) % 360

    def haversine(self, lat1, lon1, lat2, lon2):
        R = 6371000
        dlat = math.radians(lat2 - lat1)
        dlon = math.radians(lon2 - lon1)
        a = math.sin(dlat/2)**2 + math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.sin(dlon/2)**2
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
        return R * c


def main(args=None):
    rclpy.init(args=args)
    node = MotorController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
