"""Alat bantu: tampilkan axis / tombol mana yang bergerak, untuk mengisi config/teleop.yaml.

Jalankan joy_node, lalu:  ros2 run stm32_bridge joy_probe
Gerakkan satu stik / tekan satu tombol, catat nomor yang muncul.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

try:
    from rclpy.executors import ExternalShutdownException
except ImportError:
    class ExternalShutdownException(Exception):
        pass


class JoyProbe(Node):

    def __init__(self) -> None:
        super().__init__('joy_probe')
        self.base = None
        self.prev_buttons = []
        self.active_axes = set()
        self.create_subscription(Joy, 'joy', self.on_joy, 10)
        self.get_logger().info('Gerakkan stik / tekan tombol. (Ctrl+C untuk berhenti)')

    def on_joy(self, msg: Joy) -> None:
        if self.base is None:
            self.base = list(msg.axes)          # posisi diam (trigger bisa diam di -1)
            self.get_logger().info(f'{len(msg.axes)} axis, {len(msg.buttons)} tombol terdeteksi')
        for i, a in enumerate(msg.axes):
            moved = abs(a - self.base[i]) > 0.5
            if moved and i not in self.active_axes:
                self.active_axes.add(i)
                self.get_logger().info(f'AXIS {i} bergerak, nilai {a:+.2f} (diam {self.base[i]:+.2f})')
            elif not moved and abs(a - self.base[i]) < 0.2:
                self.active_axes.discard(i)
        for i, b in enumerate(msg.buttons):
            if b and not (i < len(self.prev_buttons) and self.prev_buttons[i]):
                self.get_logger().info(f'BUTTON {i} ditekan')
        self.prev_buttons = list(msg.buttons)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JoyProbe()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
