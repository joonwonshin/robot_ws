import rclpy
from rclpy.node import Node
import serial
import sys
import termios
import tty
import time

class MotorCommander(Node):
    def __init__(self):
        super().__init__('motor_commander')

        # 시리얼 연결
        self.ser = serial.Serial(
            port='/dev/ttyAMA0',
            baudrate=115200,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            bytesize=serial.EIGHTBITS,
            timeout=1
        )

        self.get_logger().info("🕹️  W/A/S/D로 제어 (Q: 종료)")
        self.run()

    def get_key(self):
        """터미널에서 한 글자 키 입력을 실시간으로 받는 함수"""
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            ch = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        return ch

    def run(self):
        key_cmd_map = {
            'w': 'F',
            'a': 'L',
            's': 'B',
            'd': 'R',
            'f': 'S',
        }

        while rclpy.ok():
            key = self.get_key().lower()

            if key == 'q':
                self.get_logger().info("종료합니다.")
                break

            cmd = key_cmd_map.get(key)
            if cmd:
                self.send_command(cmd)

    def send_command(self, cmd):
        try:
            self.ser.write(cmd.encode())
            self.get_logger().info(f"Sent to STM: {cmd}")

            time.sleep(0.1)
            if self.ser.in_waiting > 0:
                response = self.ser.read(self.ser.in_waiting).decode(errors='ignore')
                self.get_logger().info(f"Echo: {response.strip()}")
        except Exception as e:
            self.get_logger().error(f"Serial error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = MotorCommander()
    try:
        pass  # run()은 생성자에서 실행됨
    except KeyboardInterrupt:
        pass
    finally:
        node.ser.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
