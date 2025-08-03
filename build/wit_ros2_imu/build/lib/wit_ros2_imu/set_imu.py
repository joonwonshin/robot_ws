import serial
import time

def send_output_content_command(port='/dev/imu_usb', baudrate=9600):
    try:
        ser = serial.Serial(port, baudrate, timeout=1)
        print(f"✅ {port} opened")

        # 0x51(가속도), 0x52(자이로), 0x53(각도) 포함 설정 명령
        # 명령어: FF AA 27 03 08 0A
        cmd = bytes.fromhex('FFAA2703080A')
        ser.write(cmd)
        print("📤 명령어 전송됨: FF AA 27 03 08 0A")

        time.sleep(0.5)  # 잠시 대기
        ser.close()
        print("✅ 설정 완료 후 포트 종료")

    except Exception as e:
        print(f"❌ 포트 열기 실패: {e}")

if __name__ == '__main__':
    send_output_content_command()
