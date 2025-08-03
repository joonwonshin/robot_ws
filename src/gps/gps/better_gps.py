import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, Imu
import serial
import time
import threading

class GPSIMUFusionNode(Node):
    def __init__(self):
        super().__init__('gps_imu_fusion_node')

        self.publisher_ = self.create_publisher(NavSatFix, '/fix', 10)
        self.sub_imu = self.create_subscription(Imu, '/imu/data_raw', self.imu_callback, 10)

        # ''''''''''''''''''''' 보정 및 퍼블리시 주기 설정 (1초에 1번)
        self.timer = self.create_timer(1.0, self.publish_corrected_position)

        self.ser = serial.Serial('/dev/ttyUSB2', 115200, timeout=1)
        time.sleep(1)
        self.ser.write(b'AT+CGPS=1,1\r')
        time.sleep(2)

        self.gps_lat = 37.34655
        self.gps_lon = 126.72312

        self.imu_x = 0.0
        self.imu_y = 0.0
        self.velocity_x = 0.0
        self.velocity_y = 0.0
        self.last_time = time.time()

        self.last_gps_lat = self.gps_lat
        self.last_gps_lon = self.gps_lon
        self.last_gps_time = time.time()

        self.ax = 0.0
        self.ay = 0.0

        self.gps_updated = False

        # GPS 읽기 스레드 시작
        self.gps_thread = threading.Thread(target=self.gps_polling_loop, daemon=True)
        self.gps_thread.start()

    def imu_callback(self, msg: Imu):
        now = time.time()
        dt = now - self.last_time
        self.last_time = now

        self.ax = msg.linear_acceleration.x
        self.ay = msg.linear_acceleration.y
        self.imu_to_position(self.ax, self.ay, dt)

    def imu_to_position(self, ax, ay, dt):
        self.velocity_x += ax * 9.8 * dt
        self.velocity_y += ay * 9.8 * dt
        self.imu_x += self.velocity_x * dt
        self.imu_y += self.velocity_y * dt

    def gps_polling_loop(self):
        while rclpy.ok():
            gps_lat, gps_lon = self.read_gps()
            if gps_lat and gps_lon:
                self.last_gps_lat = gps_lat
                self.last_gps_lon = gps_lon
                self.last_gps_time = time.time()
                self.gps_updated = True
            time.sleep(1)

    def read_gps(self):
        try:
            self.ser.reset_input_buffer()
            self.ser.write(b'AT+CGPSINFO\r')
            response = self.ser.read_until(b'\n')
            if b'+CGPSINFO:' in response:
                data = response.decode().split(':')[1].strip()
                fields = data.split(',')
                if fields[0] and fields[2]:
                    lat = self.convert_to_decimal(fields[0], fields[1])
                    lon = self.convert_to_decimal(fields[2], fields[3])
                    return lat, lon
        except Exception as e:
            self.get_logger().warn(f"GPS 파싱 오류: {e}")
        return None, None

    def convert_to_decimal(self, raw, direction):
        if direction in ['N', 'S']:
            degrees = int(raw[:2])
            minutes = float(raw[2:])
        else:
            degrees = int(raw[:3])
            minutes = float(raw[3:])
        result = degrees + minutes / 60.0
        if direction in ['S', 'W']:
            result *= -1
        return result

    def gps_correction(self):
        true_x = (self.last_gps_lon - self.gps_lon) * 88000
        true_y = (self.last_gps_lat - self.gps_lat) * 111000
        self.imu_x += 0.1 * (true_x - self.imu_x)
        self.imu_y += 0.1 * (true_y - self.imu_y)

    def publish_corrected_position(self):
        # ''''''''''''''''''''' GPS 갱신된 경우에만 보정 수행
        if self.gps_updated:
            self.gps_correction()
            self.gps_updated = False

        msg = NavSatFix()
        msg.latitude = self.gps_lat + self.imu_y / 111000.0
        msg.longitude = self.gps_lon + self.imu_x / 88000.0
        msg.altitude = 0.0
        self.publisher_.publish(msg)

        self.get_logger().info(f"퍼블리시: lat={msg.latitude:.6f}, lon={msg.longitude:.6f}")

def main(args=None):
    rclpy.init(args=args)
    node = GPSIMUFusionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
