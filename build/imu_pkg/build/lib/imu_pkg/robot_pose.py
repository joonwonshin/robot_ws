import serial
import struct
import math
import time

def convert_to_value(data, scale):
    x, y, z = struct.unpack('<hhh', data)
    return x / scale, y / scale, z / scale

def calc_yaw_from_magnetometer(mx, my):
    yaw = math.degrees(math.atan2(my, mx))
    return yaw + 360 if yaw < 0 else yaw

def main():
    ser = serial.Serial('/dev/ttyUSB0', 9600, timeout=1)
    ser.reset_input_buffer()
    buffer = bytearray()

    ax = ay = az = gx = gy = gz = mx = my = mz = None
    last_time = time.time()
    accumulated_yaw = 0.0
    velocity_x = velocity_y = 0.0

    try:
        while True:
            buffer.extend(ser.read(33))

            while len(buffer) >= 11:
                if buffer[0] != 0x55:
                    buffer.pop(0)
                    continue

                data_type = buffer[1]
                data = buffer[2:11]

                if data_type == 0x51:  # Accelerometer
                    ax, ay, az = convert_to_value(data[:6], 16384.0)
                elif data_type == 0x52:  # Gyroscope
                    gx, gy, gz = convert_to_value(data[:6], 16.4)
                elif data_type == 0x54:  # Magnetometer
                    mx, my, mz = convert_to_value(data[:6], 1.0)

                buffer = buffer[11:]

                if None not in [ax, ay, az, gx, gy, gz, mx, my, mz]:
                    now = time.time()
                    dt = now - last_time
                    last_time = now

                    # 지자기 센서 기준 북쪽 방향 (Yaw)
                    yaw_mag = calc_yaw_from_magnetometer(mx, my)

                    # 자이로 누적 yaw 계산 (z축 회전, dt 시간동안의 회전량)
                    accumulated_yaw += gz * dt

                    # 수평 속도 계산 (가속도 → 속도 적분, 단순 예시)
                    velocity_x += ax * 9.8 * dt  # m/s² * s = m/s
                    velocity_y += ay * 9.8 * dt
                    speed = math.sqrt(velocity_x**2 + velocity_y**2)

                    print("=== IMU Sensor Data ===")
                    print(f"Yaw (North-based):  {yaw_mag:.2f}°")
                    print(f"Gyro Rotation (Z):  ΔYaw ≈ {accumulated_yaw:.2f}°")
                    print(f"Speed Estimate:     {speed:.2f} m/s")
                    print(f"Accel (g):          ax={ax:.3f}, ay={ay:.3f}, az={az:.3f}")
                    print(f"Gyro (°/s):         gz={gz:.2f}")
                    print(f"Mag:                mx={int(mx)}, my={int(my)}")
                    print("------------------------------")

                    # 초기화하여 다음 세트 대기
                    ax = ay = az = gx = gy = gz = mx = my = mz = None

    except KeyboardInterrupt:
        print("종료됨")
    finally:
        ser.close()

if __name__ == '__main__':
    main()