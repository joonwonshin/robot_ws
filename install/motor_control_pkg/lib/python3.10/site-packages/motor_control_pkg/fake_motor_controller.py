import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
import math
import json
import os

WAYPOINT_FILE = "/home/ubuntu/robot_ws/flask_server/fake_waypoints.json"

class FakeMotorController(Node):
    def __init__(self):
        super().__init__('fake_motor_controller')

        self.waypoints = self.load_route(WAYPOINT_FILE)
        if not self.waypoints:
            self.get_logger().error("❌ 경로 파일이 비어있거나 없습니다.")
            return

        self.current_index = 0
        self.subscription = self.create_subscription(NavSatFix, '/gps/fix', self.gps_callback, 10)

        self.prev_position = None  # 🔹 GPS 이동 기반 heading 추정용

    def load_route(self, path):
        if not os.path.exists(path):
            self.get_logger().error(f"🚫 경로 파일 '{path}'이 존재하지 않습니다.")
            return []
        with open(path, "r") as f:
            try:
                data = json.load(f)
                return data["coordinates"]  # [[lon, lat], ...]
            except Exception as e:
                self.get_logger().error(f"❌ JSON 파싱 실패: {e}")
                return []

    def gps_callback(self, msg):
        curr_lat = msg.latitude
        curr_lon = msg.longitude
        current = {'lat': curr_lat, 'lon': curr_lon}

        # 이전 위치 없으면 저장만
        if self.prev_position is None:
            self.prev_position = current
            self.get_logger().info("🟢 첫 GPS 위치 저장 (방향 추정용)")
            return

        # 현재 heading 계산 (이전 → 현재)
        current_heading = self.calculate_bearing(
            self.prev_position['lat'], self.prev_position['lon'],
            current['lat'], current['lon']
        )

        # 다음 waypoint
        if self.current_index >= len(self.waypoints):
            self.get_logger().info("✅ 모든 경로를 따라 이동 완료")
            return

        next_lat = self.waypoints[self.current_index][1]
        next_lon = self.waypoints[self.current_index][0]

        target_bearing = self.calculate_bearing(curr_lat, curr_lon, next_lat, next_lon)
        angle_diff = (target_bearing - current_heading + 360) % 360

        if angle_diff < 15 or angle_diff > 345:
            direction = 'FORWARD'
        elif angle_diff < 180:
            direction = 'LEFT'
        else:
            direction = 'RIGHT'

        self.get_logger().info(f"📍 현재 위치: ({curr_lat:.6f}, {curr_lon:.6f})")
        self.get_logger().info(f"🎯 다음 지점: ({next_lat:.6f}, {next_lon:.6f})")
        self.get_logger().info(f"🧭 현재 heading: {current_heading:.2f}°, 목표: {target_bearing:.2f}° → Δ: {angle_diff:.2f}° → {direction}")

        # 위치 이동 기록 갱신
        self.prev_position = current

        # waypoint 도달 확인
        if self.haversine(curr_lat, curr_lon, next_lat, next_lon) < 3.0:
            self.get_logger().info("🚩 다음 waypoint에 도달했습니다.")
            self.current_index += 1

    def calculate_bearing(self, lat1, lon1, lat2, lon2):
        dLon = math.radians(lon2 - lon1)
        y = math.sin(dLon) * math.cos(math.radians(lat2))
        x = math.cos(math.radians(lat1)) * math.sin(math.radians(lat2)) - \
            math.sin(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.cos(dLon)
        bearing = math.degrees(math.atan2(y, x))
        return (bearing + 360) % 360

    def haversine(self, lat1, lon1, lat2, lon2):
        R = 6371000  # m
        dlat = math.radians(lat2 - lat1)
        dlon = math.radians(lon2 - lon1)
        a = math.sin(dlat / 2) ** 2 + math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.sin(dlon / 2) ** 2
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
        return R * c

def main(args=None):
    rclpy.init(args=args)
    node = FakeMotorController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
