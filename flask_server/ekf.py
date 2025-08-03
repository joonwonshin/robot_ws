from flask_bridge import latest_filtered_location, ros_thread
import threading
from flask import Flask, jsonify, request, render_template
import gps
import json

app = Flask(__name__)

@app.route("/")
def home():
    return render_template("ekf.html")

@app.route("/location")
def location():
    return jsonify(latest_filtered_location)


# 목적지 저장
target_location = {}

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
            return jsonify(data)  # {"coordinates": [[lon, lat], ...]} 형태
    except Exception as e:
        print("⚠️ 경로 파일 로드 실패:", e)
        return jsonify({"error": "file not found"}), 404


if __name__ == "__main__":
    ros_threading = threading.Thread(target=ros_thread, daemon=True)
    ros_threading.start()
    app.run(host="0.0.0.0", port=5000)
