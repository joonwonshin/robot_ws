import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
import threading
import sys
import termios
import tty

class KeyboardGPSPublisher(Node):
    def __init__(self):
        super().__init__('keyboard_gps_publisher')
        self.publisher_ = self.create_publisher(NavSatFix, 'gps/fix', 10)
        self.timer = self.create_timer(1.0, self.publish_gps)

        # 초기 위치 (한양대 에리카 기준)
        self.lat = 37.3402
        self.lon = 126.7331
        self.alt = 20.0
        self.step = 0.000005  # 이동 단위: 약 0.5~0.6m

        # 키보드 입력을 별도 스레드에서 감지
        threading.Thread(target=self.keyboard_loop, daemon=True).start()

    def keyboard_loop(self):
        print("🔼 WASD 키로 GPS 위치 이동 (q: 종료)")
        while True:
            key = self.get_key()
            if key == 'w':
                self.lat += self.step
            elif key == 's':
                self.lat -= self.step
            elif key == 'a':
                self.lon -= self.step
            elif key == 'd':
                self.lon += self.step
            elif key == 'q':
                print("🛑 종료됨.")
                rclpy.shutdown()
                break
            print(f"🛰️ 위치 이동됨 → 위도: {self.lat:.6f}, 경도: {self.lon:.6f}")

    def publish_gps(self):
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'gps_link'
        msg.status.status = NavSatStatus.STATUS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude = self.lat
        msg.longitude = self.lon
        msg.altitude = self.alt

        self.publisher_.publish(msg)

    def get_key(self):
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            ch = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        return ch

def main(args=None):
    rclpy.init(args=args)
    node = KeyboardGPSPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
