from flask import Flask, jsonify, render_template, request
import threading
import json

# ROS 2 관련 import
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix

app = Flask(__name__)
latest_location = {'lat': 37.3402, 'lng': 126.7331}
target_location = {}

# ========================
# ROS2에서 /gps/fix 구독
# ========================
class GPSListener(Node):
    def __init__(self):
        super().__init__('flask_gps_listener')
        self.subscription = self.create_subscription(
            NavSatFix,
            '/gps/fix',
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
    return render_template("fake.html")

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
        with open("fake_waypoints.json", "w") as f:
            json.dump(data, f)
        return jsonify({"status": "saved"})
    except Exception as e:
        print("⚠️ 경로 저장 실패:", e)
        return jsonify({"error": "save failed"}), 500

@app.route("/waypoints", methods=["GET"])
def get_waypoints():
    try:
        with open("fake_waypoints.json", "r") as f:
            data = json.load(f)
            return jsonify(data)  # {"coordinates": [[lon, lat], ...]}
    except Exception as e:
        print("⚠️ 경로 파일 로드 실패:", e)
        return jsonify({"error": "file not found"}), 404


# ========================
# 실행
# ========================
if __name__ == "__main__":
    threading.Thread(target=ros_spin, daemon=True).start()
    app.run(host="0.0.0.0", port=5000)
