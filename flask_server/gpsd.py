from flask import Flask, jsonify, request, render_template
import gps
import json

app = Flask(__name__)

@app.route("/")
def home():
    return render_template("gpsd.html")

# GPSD 세션
try:
    session = gps.gps(mode=gps.WATCH_ENABLE)
except Exception as e:
    print("⚠️ GPS 세션 초기화 실패:", e)
    session = None

last_valid_location = {'lat': 37.3402, 'lng': 126.7331}
satellite_status = {"used": 0, "visible": 0}  # 위성 정보 저장용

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
                    print(f"📍 위치: 위도={lat:.6f}, 경도={lon:.6f}, 수평오차(eph): {eph} m")
                    print(f"🛰️ 위성 사용: {satellite_status['used']} / 감지: {satellite_status['visible']}\n")
                    last_valid_location = {'lat': lat, 'lng': lon}
                    break
                else:
                    print("⚠️ TPV 수신됨, 그러나 유효한 위경도 없음")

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
