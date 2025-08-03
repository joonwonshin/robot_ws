import serial
import time

ser = serial.Serial('/dev/ttyUSB1', baudrate=115200, timeout=1)

# CALSW 레지스터 읽기 명령 (FF AA 27)
read_cmd = bytes([0xFF, 0xAA, 0x27, 0x01, 0x00])
ser.write(read_cmd)
print("📤 CALSW 읽기 명령 전송")

time.sleep(0.1)

if ser.in_waiting:
    resp = ser.read(ser.in_waiting)
    print("📨 응답:", resp.hex())
else:
    print("⛔ 센서 응답 없음")

ser.close()
