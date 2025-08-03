import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, NavSatFix
from std_msgs.msg import String
from geometry_msgs.msg import Vector3
import serial
import json
import math
import os
import time
import numpy as np

WAYPOINT_FILE = "/home/ubuntu/robot_ws/flask_server/waypoints.json"
#WAYPOINT_FILE = "/home/ubuntu/robot_ws/waypoints.json"

class UnifiedMotorController(Node):
    def __init__(self):
        super().__init__('motor_control')
        self.get_logger().info("motor_control 노드 초기화 시작됨")

        # 시리얼 연결
        try:
            self.ser = serial.Serial(
                port='/dev/ttyAMA0',
                baudrate=115200,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                bytesize=serial.EIGHTBITS,
                timeout=1
            )
            self.get_logger().info("Serial port opened.")
        except Exception as e:
            self.get_logger().error(f"Serial error: {e}")
            self.ser = None

        # 센서값 구독
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=10)
        self.create_subscription(LaserScan, 'scan', self.lidar_callback, qos) # 라이다
        self.create_subscription(NavSatFix, '/fix', self.gps_callback, 10) # gps
        self.create_subscription(Vector3, 'imu/relative_yaw', self.imu_callback, 10) # imu

        # == 변수 초기화 ==
        # waypoint
        self.waypoints = self.load_route(WAYPOINT_FILE)
        if len(self.waypoints) < 2:
            self.get_logger().error("== 경로가 2개 미만입니다. 최소 2개 이상 필요합니다. ==")
            return
        self.current_index = 1 # waypoint 1번째로 가는것으로 시작(0번째 waypoint가 현재위치에 생성되어 시작을 이상하게하는것같음)
        # imu
        self.yaw = None
        # Lidar
        self.obstacle_threshold = 1.0 # m단위
        self.reverse_threshold = 0.5
        self.obstacle_mode = False
        self.obstacle_direction = None
        # send_motor_command()
        self.last_sent_time = self.get_clock().now()
        self.last_cmd = None
        # gps
        self.lat = None
        self.lon = None


    # waypoint 불러오기
    def load_route(self, path):
        if not os.path.exists(path): return []
        with open(path, "r") as f:
            try: return json.load(f)["coordinates"]
            except: return []

    # imu
    def imu_callback(self, msg):
        self.yaw = msg.z
        self.yaw = (-self.yaw + 360) % 360
        self.drive()

    # Lidar 장애물 회피
    def lidar_callback(self, msg):
        angle_min = msg.angle_min
        angle_increment = msg.angle_increment
        obstacle_angles = []
        min_angle = max_angle = None
        too_close = False  # ← 후진 조건용 플래그

        for i, dist in enumerate(msg.ranges):
            angle = math.degrees(angle_min + i * angle_increment)
            if -90 <= angle <= 90 and 0.0 < dist < self.obstacle_threshold:
                obstacle_angles.append(angle)
                min_angle = angle if min_angle is None else min(min_angle, angle)
                max_angle = angle if max_angle is None else max(max_angle, angle)
                if dist < self.reverse_threshold:
                    too_close = True  # 매우 근접한 장애물 감지됨

        if obstacle_angles:
            self.obstacle_mode = True
            if too_close:
                self.obstacle_direction = 'B'  # 후진 명령
            elif max_angle < 0 or (max_angle + min_angle < 0):
                self.obstacle_direction = 'L'
            else:
                self.obstacle_direction = 'R'
        else:
            self.obstacle_mode = False
            self.obstacle_direction = None
        
        self.drive()

    # Gps
    def gps_callback(self, msg):
        raw_lat = msg.latitude
        raw_lon = msg.longitude

        # 보정 시도
        proj_point = self.correct_gps(raw_lat, raw_lon, self.waypoints, self.current_index)
        if proj_point:
            self.lat, self.lon = proj_point  # ← 보정된 GPS로 덮어씀
            self.get_logger().info("GPS 보정 적용됨")
        else:
            self.lat = raw_lat
            self.lon = raw_lon

        self.drive()

    # gps 보정
    def correct_gps(self, curr_lat, curr_lon, waypoints, current_index):
        """
        주행 선분(current_index-1 ~ current_index)에 대해
        - GPS → 도보 위 projection 계산
        - projection과 GPS 거리 비교
        → 0.5m 이상 차이 날 경우 보정된 gps 반환
        → 그 외에는 None 반환 (보정 안 함)
        """
        if current_index <= 0 or current_index >= len(waypoints):
            return None

        # 현재 주행 중인 선분
        lat1, lon1 = waypoints[current_index - 1][1], waypoints[current_index - 1][0] # prev waypoint
        lat2, lon2 = waypoints[current_index][1], waypoints[current_index][0] # target waypoint

        # 도보 위 projection
        proj_lon, proj_lat = self.project_point(curr_lon, curr_lat, lon1, lat1, lon2, lat2)

        # 실제 GPS → projection 거리 계산
        dist_to_projection = self.haversine(curr_lat, curr_lon, proj_lat, proj_lon)

        # 거리차 0.5m 이상일 때만 보정
        if dist_to_projection >= 0.5:
            return (proj_lat, proj_lon)
        else:
            return None

    # Drive
    def drive(self):
        if self.ser is None or not self.ser.is_open: return
        if self.lat is None or self.lon is None or self.yaw is None: return
        if self.current_index >= len(self.waypoints): return

        source = 'DRIVE'

        target_bearing = None

        # 현재 좌표
        curr_lat = self.lat
        curr_lon = self.lon

        # 목표 waypoint 좌표
        next_lat = self.waypoints[self.current_index][1]
        next_lon = self.waypoints[self.current_index][0]

        # waypoint 각도 계산
        target_bearing = self.calculate_bearing(curr_lat, curr_lon, next_lat, next_lon)

        # 주행 방향 전환
        if self.obstacle_mode:
            source = 'LIDAR'
            direction = self.obstacle_direction or 'F'

        else:
            angle_diff = (target_bearing - self.yaw + 360) % 360
            if angle_diff < 45 or angle_diff > 315:
                direction = 'F'
            elif angle_diff < 180:
                direction = 'R'
            else:
                direction = 'L'
        
        # waypoint 도착 여부 판단
        distance = self.haversine(curr_lat, curr_lon, next_lat, next_lon)
        if distance < 3.0:
            self.get_logger().info(f"==> Waypoint {self.current_index} 도달!")
            self.current_index += 1
            if self.current_index >= len(self.waypoints):
                self.get_logger().info("==> 모든 waypoint 도달 완료!")
                return
            self.save_current_waypoint_index()

        # 모터 명령 주기
        now = self.get_clock().now()
        if direction != self.last_cmd or (now - self.last_sent_time).nanoseconds > 1e9:
            self.send_motor_command(direction, source, self.current_index, self.yaw, target_bearing, distance)
            self.last_cmd = direction
            self.last_sent_time = now

    # 방향 측정
    def calculate_bearing(self, lat1, lon1, lat2, lon2):
        dLon = math.radians(lon2 - lon1)
        y = math.sin(dLon) * math.cos(math.radians(lat2))
        x = math.cos(math.radians(lat1)) * math.sin(math.radians(lat2)) - \
            math.sin(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.cos(dLon)
        return (math.degrees(math.atan2(y, x)) + 360) % 360

    # 거리 측정
    def haversine(self, lat1, lon1, lat2, lon2):
        R = 6371000
        dlat = math.radians(lat2 - lat1)
        dlon = math.radians(lon2 - lon1)
        a = math.sin(dlat/2)**2 + math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.sin(dlon/2)**2
        return R * 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))

    # 모터 제어신호 전송 및 터미널 프린트
    def send_motor_command(self, cmd, source='DRIVE', waypoint_index=None, yaw=None, target=None, distance = None):
        try:
            self.ser.write(cmd.encode())
            wp_info = f"[Waypoint{waypoint_index}로 가는중 distance = {distance:.2f}m]" if (waypoint_index is not None and distance is not None) else ""
            yaw_info = f"[yaw:{yaw:.1f}]" if yaw is not None else ""
            target_info = f"[target:{target:.1f}]" if target is not None else ""
            self.get_logger().info(f"[{source}]{wp_info} {yaw_info} {target_info} Sent: {cmd}")
        except Exception as e:
            self.get_logger().error(f"[{source}] Send fail: {e}")

    # 투영
    def project_point(self, px, py, ax, ay, bx, by):
        apx, apy = px - ax, py - ay
        abx, aby = bx - ax, by - ay
        ab_sq = abx**2 + aby**2
        if ab_sq == 0: return ax, ay
        t = max(0, min(1, (apx * abx + apy * aby) / ab_sq))
        return ax + abx * t, ay + aby * t

    # 현재 waypoint 저장
    def save_current_waypoint_index(self):
            try:
                with open("/home/ubuntu/robot_ws/flask_server/current_index.json", "w") as f:
                    json.dump({"current_index": self.current_index}, f)
            except Exception as e:
                self.get_logger().error(f"현재 waypoint index 저장 실패: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = UnifiedMotorController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser: node.ser.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
