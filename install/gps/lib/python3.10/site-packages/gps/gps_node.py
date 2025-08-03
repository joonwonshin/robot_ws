import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
import serial
import time

class SIM7600GPSNode(Node):
    def __init__(self):
        super().__init__('sim7600_gps_node')
        self.publisher_ = self.create_publisher(NavSatFix, '/fix', 10)
        self.timer = self.create_timer(1.0, self.read_gps)

        self.ser = serial.Serial('/dev/ttyUSB3', 115200, timeout=1)
        time.sleep(1)
        self.ser.write(b'AT+CGPS=1,1\r')  # GPS ON
        time.sleep(2)

    def read_gps(self):
        self.ser.write(b'AT+CGPSINFO\r')
        time.sleep(0.5)
        lines = self.ser.readlines()

        for line in lines:
            if b'+CGPSINFO:' in line:
                try:
                    data = line.decode().split(':')[1].strip()
                    fields = data.split(',')

                    if fields[0] and fields[2]:  # latitude & longitude 존재
                        lat = self.convert_to_decimal(fields[0], fields[1])
                        lon = self.convert_to_decimal(fields[2], fields[3])
                        msg = NavSatFix()
                        msg.latitude = lat
                        msg.longitude = lon
                        msg.altitude = 0.0  # SIM7600은 고도 잘 안 줌
                        self.publisher_.publish(msg)
                        self.get_logger().info(f"📍 GPS: {lat}, {lon}")
                except Exception as e:
                    self.get_logger().warn(f"Parse error: {e}")

    def convert_to_decimal(self, raw, direction):
    # 위도는 2자리, 경도는 3자리 degree를 분리해야 함
        if direction in ['N', 'S']:
            degrees = int(raw[:2])
            minutes = float(raw[2:])
        elif direction in ['E', 'W']:
            degrees = int(raw[:3])
            minutes = float(raw[3:])
        else:
            raise ValueError(f"Invalid direction: {direction}")

        result = degrees + minutes / 60.0
        if direction in ['S', 'W']:
            result *= -1
        return result


def main(args=None):
    rclpy.init(args=args)
    node = SIM7600GPSNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
