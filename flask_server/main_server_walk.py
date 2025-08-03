from flask import Flask, jsonify, request, render_template
import json
import threading
import math
import logging

# ROS2 관련
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix

app = Flask(__name__)

latest_location = {'lat': 37.3402, 'lng': 126.7331}
target_location = {}

# log 터미널 제한
log = logging.getLogger('werkzeug')
log.setLevel(logging.ERROR)  # 또는 logging.CRITICAL

# ========================
# ROS2에서 /fix 구독
# ========================
class GPSListener(Node):
    def __init__(self):
        super().__init__('flask_gps_listener')
        self.subscription = self.create_subscription(
            NavSatFix,
            '/fix',
            self.listener_callback,
            10
        )

    def listener_callback(self, msg):
        global latest_location
        latest_location = {
            'lat': msg.latitude,
            'lng': msg.longitude
        }

def ros_spin():
    rclpy.init()
    node = GPSListener()
    rclpy.spin(node)

# ========================
# Flask 라우팅
# ========================
@app.route("/")
def home():
    return render_template("main_server_walk.html")

@app.route("/location")
def location():
    return jsonify(latest_location)

@app.route("/target", methods=["POST"])
def set_target():
    data = request.get_json()
    target_location["lat"] = data["lat"]
    target_location["lon"] = data["lon"]
    return jsonify({"status": "ok"})

@app.route("/target", methods=["GET"])
def get_target():
    if "lat" in target_location and "lon" in target_location:
        return jsonify(target_location)
    else:
        return jsonify({"error": "No target set"}), 404

@app.route("/save_route", methods=["POST"])
def save_route():
    try:
        data = request.get_json()
        with open("waypoints.json", "w") as f:
            json.dump(data, f)
        return jsonify({"status": "saved"})
    except Exception as e:
        print("⚠️ 경로 저장 실패:", e)
        return jsonify({"error": "save failed"}), 500
        

@app.route("/waypoints", methods=["GET"])
def get_waypoints():
    try:
        with open("waypoints.json", "r") as f:
            data = json.load(f)
            return jsonify(data)
    except Exception as e:
        print("⚠️ 경로 파일 로드 실패:", e)
        return jsonify({"error": "file not found"}), 404

# ========================
# 보정된 위치 반환 API
# ========================
@app.route("/corrected_location")
def corrected_location():
    try:
        with open("waypoints.json", "r") as f:
            data = json.load(f)
            waypoints = data["coordinates"]  # [[lon, lat], ...]

        result = corrected_location_logic(
            gps_lat=latest_location["lat"],
            gps_lon=latest_location["lng"],
            waypoints=waypoints
        )
        return jsonify(result)
    except Exception as e:
        print(" corrected_location 오류:", e)
        return jsonify({"error": "correction failed"}), 500

def corrected_location_logic(gps_lat, gps_lon, waypoints, threshold=0.5):
    def haversine(lat1, lon1, lat2, lon2):
        R = 6371000
        dlat = math.radians(lat2 - lat1)
        dlon = math.radians(lon2 - lon1)
        a = math.sin(dlat/2)**2 + math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.sin(dlon/2)**2
        return R * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))

    def project_point(px, py, ax, ay, bx, by):
        apx, apy = px - ax, py - ay
        abx, aby = bx - ax, by - ay
        ab_sq = abx**2 + aby**2
        if ab_sq == 0:
            return ax, ay
        t = max(0, min(1, (apx * abx + apy * aby) / ab_sq))
        return ax + abx * t, ay + aby * t

    min_dist = float('inf')
    corrected_latlon = (gps_lat, gps_lon)
    used_correction = False

    for i in range(len(waypoints) - 1):
        lat1, lon1 = waypoints[i][1], waypoints[i][0]
        lat2, lon2 = waypoints[i+1][1], waypoints[i+1][0]
        proj_lon, proj_lat = project_point(gps_lon, gps_lat, lon1, lat1, lon2, lat2)
        dist = haversine(gps_lat, gps_lon, proj_lat, proj_lon)
        if dist < min_dist:
            min_dist = dist
            corrected_latlon = (proj_lat, proj_lon)

    if min_dist >= threshold:
        used_correction = True
    else:
        corrected_latlon = (gps_lat, gps_lon)

    return {
        "gps_lat": gps_lat,
        "gps_lon": gps_lon,
        "corrected_lat": corrected_latlon[0],
        "corrected_lon": corrected_latlon[1],
        "used_correction": used_correction,
        "distance": min_dist
    }


# ========================
# 서버 시작
# ========================
if __name__ == "__main__":
    ros_thread = threading.Thread(target=ros_spin, daemon=True)
    ros_thread.start()
    app.run(host="0.0.0.0", port=5001)
