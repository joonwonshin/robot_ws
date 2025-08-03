import serial
import struct

def convert_to_value(data, scale):
    x, y, z = struct.unpack('<hhh', data)
    return x / scale, y / scale, z / scale

def main():
    ser = serial.Serial('/dev/ttyUSB0', 9600, timeout=1)
    ser.reset_input_buffer()
    buffer = bytearray()

    # 센서 데이터 초기화
    ax = ay = az = gx = gy = gz = mx = my = mz = None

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

                # 모든 데이터가 한번씩 들어왔을 때 출력
                if None not in [ax, ay, az, gx, gy, gz, mx, my, mz]:
                    print("=== IMU Sensor Data ===")
                    print(f"Accelerometer (g): ax={ax:>6.3f}, ay={ay:>6.3f}, az={az:>6.3f}")
                    print(f"Gyroscope (°/s):   gx={gx:>6.2f}, gy={gy:>6.2f}, gz={gz:>6.2f}")
                    print(f"Magnetometer:      mx={int(mx):>4}, my={int(my):>4}, mz={int(mz):>4}")
                    print(f"\033[91mStatus:            OK\033[0m")
                    print("-" * 30)

                    # 다시 기다리도록 초기화
                    ax = ay = az = gx = gy = gz = mx = my = mz = None

    except KeyboardInterrupt:
        print("종료됨")
    finally:
        ser.close()

if __name__ == '__main__':
    main()