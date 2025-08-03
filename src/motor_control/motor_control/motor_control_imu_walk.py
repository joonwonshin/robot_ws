import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
import math
import json
import os
from geometry_msgs.msg import Vector3
import serial

WAYPOINT_FILE = "/home/ubuntu/robot_ws/flask_server/waypoints.json"

class MotorController(Node):
    def __init__(self):
        super().__init__('motor_controller')

        # 시리얼 연결 설정 (STM32 통신용)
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

        self.waypoints = self.load_route(WAYPOINT_FILE)
        if not self.waypoints:
            self.get_logger().error("== 경로 파일이 비어있거나 없습니다.==")
            return

        self.current_index = 0
        self.gps_sub = self.create_subscription(NavSatFix, '/fix', self.gps_callback, 10)
        self.imu_sub = self.create_subscription(Vector3, 'imu/relative_yaw', self.imu_callback, 10)
        self.yaw = None

    def load_route(self, path):
        if not os.path.exists(path):
            self.get_logger().error(f"== 경로 파일 '{path}'이 존재하지 않습니다. ==")
            return []
        with open(path, "r") as f:
            try:
                data = json.load(f)
                return data["coordinates"]  # [[lon, lat], ...]
            except Exception as e:
                self.get_logger().error(f"== JSON 파싱 실패: {e} ==")
                return []

    def imu_callback(self, msg):
        self.yaw = msg.z

    def gps_callback(self, msg):
        curr_lat = msg.latitude
        curr_lon = msg.longitude

        if self.current_index >= len(self.waypoints):
            self.get_logger().info("== 모든 경로를 따라 이동 완료 ==")
            return

        # ===== 보정된 bearing 계산 시도 =====
        corrected = self.correct_bearing(curr_lat, curr_lon, self.waypoints)
        if corrected is not None:
            target_bearing = corrected
            self.get_logger().info(f"보정된 도보 bearing 사용: {target_bearing:.2f}°")
        else:
            # fallback: 현재 위치 → 다음 waypoint
            next_lat = self.waypoints[self.current_index][1]
            next_lon = self.waypoints[self.current_index][0]
            target_bearing = self.calculate_bearing(curr_lat, curr_lon, next_lat, next_lon)
            self.get_logger().info(f"⚠️ 보정 안함, 기본 bearing 사용: {target_bearing:.2f}°")

        if self.yaw is None:
            self.get_logger().warn("== 아직 yaw 데이터를 수신하지 못했습니다. ==")
            return

        # yaw 보정 (반시계 + → 시계 + 로)
        compensated_yaw = (-self.yaw + 360) % 360
        angle_diff = (target_bearing - compensated_yaw + 360) % 360

        if angle_diff < 45 or angle_diff > 315:
            direction = 'FORWARD'
        elif angle_diff < 180:
            direction = 'RIGHT'
        else:
            direction = 'LEFT'

        self.get_logger().info(f" 현재 위치: ({curr_lat:.6f}, {curr_lon:.6f})")
        self.get_logger().info(f" 현재 heading: {self.yaw:.2f}°, 목표: {target_bearing:.2f}° → Δ: {angle_diff:.2f}° → {direction}")

        if self.ser and self.ser.is_open:
            try:
                self.ser.write(direction[0].encode())  # 'F', 'L', 'R'
                self.get_logger().info(f"Sent to STM32: {direction[0]}")
            except Exception as e:
                self.get_logger().error(f"시리얼 전송 실패: {e}")
        else:
            self.get_logger().warn("시리얼 포트가 열려 있지 않음.")

        # waypoint 도달 판단
        next_lat = self.waypoints[self.current_index][1]
        next_lon = self.waypoints[self.current_index][0]
        if self.haversine(curr_lat, curr_lon, next_lat, next_lon) < 1.5:
            self.get_logger().info("== 다음 waypoint에 도달했습니다.==")
            self.current_index += 1

    # ===== bearing 관련 계산 =====
    def calculate_bearing(self, lat1, lon1, lat2, lon2):
        dLon = math.radians(lon2 - lon1)
        y = math.sin(dLon) * math.cos(math.radians(lat2))
        x = math.cos(math.radians(lat1)) * math.sin(math.radians(lat2)) - \
            math.sin(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.cos(dLon)
        bearing = math.degrees(math.atan2(y, x))
        return (bearing + 360) % 360

    def haversine(self, lat1, lon1, lat2, lon2):
        R = 6371000  # meters
        dlat = math.radians(lat2 - lat1)
        dlon = math.radians(lon2 - lon1)
        a = math.sin(dlat/2)**2 + math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.sin(dlon/2)**2
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
        return R * c

    def project_point(self, px, py, ax, ay, bx, by):
        apx, apy = px - ax, py - ay
        abx, aby = bx - ax, by - ay
        ab_sq = abx**2 + aby**2
        if ab_sq == 0:
            return ax, ay
        t = max(0, min(1, (apx * abx + apy * aby) / ab_sq))
        return ax + abx * t, ay + aby * t

    def correct_bearing(self, curr_lat, curr_lon, waypoints):
        min_dist = float('inf')
        corrected_bearing = None

        for i in range(len(waypoints) - 1):
            lat1, lon1 = waypoints[i][1], waypoints[i][0]
            lat2, lon2 = waypoints[i + 1][1], waypoints[i + 1][0]

            proj_lon, proj_lat = self.project_point(curr_lon, curr_lat, lon1, lat1, lon2, lat2)
            dist = self.haversine(curr_lat, curr_lon, proj_lat, proj_lon)

            if dist < min_dist:
                min_dist = dist
                corrected_bearing = self.calculate_bearing(lat1, lon1, lat2, lon2)

        # 도보에서 0.5m 이상이면 보정된 bearing 사용
        if min_dist >= 0.5:
            return corrected_bearing
        else:
            return None


def main(args=None):
    rclpy.init(args=args)
    node = MotorController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser and node.ser.is_open:
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
