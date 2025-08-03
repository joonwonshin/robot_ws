from flask import Flask, jsonify, request, render_template
import json
import threading

# ROS2 관련
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import Vector3  # /imu/rpy 메시지 타입

app = Flask(__name__)

latest_location = {'lat': 37.3402, 'lng': 126.7331, 'yaw': 0.0}
target_location = {}

# ========================
# ROS2에서 /fix, /imu/rpy 구독
# ========================
class SensorListener(Node):
    def __init__(self):
        super().__init__('flask_sensor_listener')

        self.create_subscription(
            NavSatFix,
            '/fix',
            self.gps_callback,
            10
        )

        self.create_subscription(
            Vector3,
            '/imu/rpy',
            self.imu_callback,
            10
        )

    def gps_callback(self, msg):
        global latest_location
        latest_location['lat'] = msg.latitude
        latest_location['lng'] = msg.longitude

    def imu_callback(self, msg):
        global latest_location
        yaw = msg.z
        latest_location['yaw'] = yaw

def ros_spin():
    rclpy.init()
    node = SensorListener()
    rclpy.spin(node)

# ========================
# Flask 라우팅
# ========================
@app.route("/")
def home():
    return render_template("gpsd.html")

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
# 서버 시작
# ========================
if __name__ == "__main__":
    ros_thread = threading.Thread(target=ros_spin, daemon=True)
    ros_thread.start()
    app.run(host="0.0.0.0", port=5000)
