import serial
import time

# USB 직렬 포트에 맞춰서 수정 (보통 ttyUSB0 또는 ttyACM0)
ser = serial.Serial('/dev/ttyUSB1', baudrate=115200, timeout=1)

# 자동 누적 보정 명령 (CALSW 레지스터 0x01에 0x01 쓰기)
calibration_cmd = bytes([0xFF, 0xAA, 0x01, 0x08, 0x00])

# 명령 전송
ser.write(calibration_cmd)
print("✅ 자동 누적 보정 명령 전송 완료")

# 약간 대기 후 응답 확인
time.sleep(0.5)
if ser.in_waiting:
    response = ser.read(ser.in_waiting)
    print("📨 응답:", response.hex())

ser.close()
