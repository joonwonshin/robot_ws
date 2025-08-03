import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
import gps

class GPSPublisher(Node):
    def __init__(self):
        super().__init__('gps_publisher')
        self.publisher_ = self.create_publisher(NavSatFix, 'gps/fix', 10)
        self.timer = self.create_timer(1.0, self.publish_gps_data)

        # GPSD 세션 초기화
        try:
            self.session = gps.gps(mode=gps.WATCH_ENABLE)
            self.get_logger().info("✅ GPSD 세션 시작됨")
        except Exception as e:
            self.get_logger().error(f"⚠️ GPS 세션 시작 실패: {e}")
            self.session = None

        self.last_valid_location = {'lat': 37.3402, 'lng': 126.7331}

    def publish_gps_data(self):
        if self.session is None:
            self.get_logger().warn("GPS 세션 없음. 기본 위치를 퍼블리시합니다.")
            self.publish_dummy_location()
            return

        try:
            for _ in range(5):  # 최대 5회 시도
                report = self.session.next()
                if report.get('class') == 'TPV':
                    lat = getattr(report, 'lat', None)
                    lon = getattr(report, 'lon', None)
                    alt = getattr(report, 'alt', 0.0)

                    if lat is not None and lon is not None:
                        msg = NavSatFix()
                        msg.header.stamp = self.get_clock().now().to_msg()
                        msg.header.frame_id = "gps_link"
                        msg.status.status = NavSatStatus.STATUS_FIX
                        msg.status.service = NavSatStatus.SERVICE_GPS
                        msg.latitude = lat
                        msg.longitude = lon
                        msg.altitude = alt

                        self.publisher_.publish(msg)
                        self.get_logger().info(f"📡 퍼블리시: 위도={lat:.6f}, 경도={lon:.6f}, 고도={alt:.2f}")
                        self.last_valid_location = {'lat': lat, 'lng': lon}
                        return

            # 유효 데이터 없으면 마지막 위치라도 퍼블리시
            self.publish_dummy_location()

        except Exception as e:
            self.get_logger().error(f"📡 GPS 수신 실패: {e}")
            self.publish_dummy_location()

    def publish_dummy_location(self):
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "gps_link"
        msg.status.status = NavSatStatus.STATUS_NO_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude = self.last_valid_location['lat']
        msg.longitude = self.last_valid_location['lng']
        msg.altitude = 0.0
        self.publisher_.publish(msg)
        self.get_logger().warn("❗ GPS 오류: 마지막 유효 위치 퍼블리시")

def main(args=None):
    rclpy.init(args=args)
    node = GPSPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
