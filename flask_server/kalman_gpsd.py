from flask import Flask, jsonify, request, render_template
import gps
import json
from filterpy.kalman import KalmanFilter
import numpy as np

app = Flask(__name__)

@app.route("/")
def home():
    return render_template("kalman_gpsd.html")

# GPSD 세션
try:
    session = gps.gps(mode=gps.WATCH_ENABLE)
except Exception as e:
    print("⚠️ GPS 세션 초기화 실패:", e)
    session = None

last_valid_location = {'lat': 37.3402, 'lng': 126.7331}
satellite_status = {"used": 0, "visible": 0}

# ====================
# 칼만 필터 초기화
# ====================
kf_lat = KalmanFilter(dim_x=2, dim_z=1)
kf_lat.x = np.array([[last_valid_location['lat']], [0.]])
kf_lat.F = np.array([[1., 1.], [0., 1.]])  # 상태 전이 행렬
kf_lat.H = np.array([[1., 0.]])            # 관측 행렬
kf_lat.P *= 10.                            # 오차 공분산 초기값
kf_lat.R *= 0.0001                         # 측정 오차
kf_lat.Q = np.array([[1e-5, 0.], [0., 1e-5]])  # 프로세스 잡음

kf_lng = KalmanFilter(dim_x=2, dim_z=1)
kf_lng.x = np.array([[last_valid_location['lng']], [0.]])
kf_lng.F = kf_lat.F.copy()
kf_lng.H = kf_lat.H.copy()
kf_lng.P = kf_lat.P.copy()
kf_lng.R = kf_lat.R.copy()
kf_lng.Q = kf_lat.Q.copy()

def apply_kalman_filter(lat, lng):
    kf_lat.predict()
    kf_lat.update(lat)

    kf_lng.predict()
    kf_lng.update(lng)

    return {
        'lat': float(kf_lat.x[0][0]),
        'lng': float(kf_lng.x[0][0])
    }

# ====================
# GPS 위치 라우터
# ====================
@app.route("/location")
def location():
    global last_valid_location, satellite_status

    if session is None:
        return jsonify(last_valid_location)

    try:
        for _ in range(5):  # 최대 5번 시도
            report = session.next()
            report_class = report.get('class', '')

            if report_class == 'SKY':
                satellite_status['used'] = getattr(report, 'uSat', 0)
                satellite_status['visible'] = getattr(report, 'nSat', 0)
                print(f"🛰️ 위성 사용: {satellite_status['used']} / 감지: {satellite_status['visible']}")


            elif report_class == 'TPV':
                lat = getattr(report, 'lat', None)
                lon = getattr(report, 'lon', None)
                eph = getattr(report, 'eph', None)

                if lat is not None and lon is not None:
                    filtered = apply_kalman_filter(lat, lon)
                    print(f"📍 필터 전: ({lat:.6f}, {lon:.6f}), 필터 후: ({filtered['lat']:.6f}, {filtered['lng']:.6f})")
                    last_valid_location = filtered
                    break

        return jsonify(last_valid_location)

    except Exception as e:
        print("📡 GPS 데이터 수신 실패:", e)
        return jsonify(last_valid_location)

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
    app.run(host="0.0.0.0", port=5000)
