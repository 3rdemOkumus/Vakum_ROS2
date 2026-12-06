import argparse
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class PressureSensor(Node):
    def __init__(self, chamber, pressure):
        super().__init__(f"pressure_sensor_{chamber}")
        self.pressure = pressure
        self.publisher = self.create_publisher(
            Float32, f"/vacuum_{chamber}", 10
        )
        self.timer = self.create_timer(0.1, self.publish_pressure)

    def publish_pressure(self):
        msg = Float32()
        msg.data = self.pressure
        self.publisher.publish(msg)


def main():
    parser = argparse.ArgumentParser(description="Sanal vakum sensoru")
    parser.add_argument("chamber", type=int, choices=[1, 2])
    parser.add_argument("pressure", type=float, nargs="?")
    args = parser.parse_args()

    defaults = {1: 5000.0, 2: 4200.0}
    pressure = defaults[args.chamber] if args.pressure is None else args.pressure
    if not math.isfinite(pressure) or not 0.0 <= pressure <= 100000.0:
        parser.error("Basinc 0-100000 Pa araliginda sonlu bir sayi olmali.")

    # Komut satiri argumanlarini argparse isledi; ROS'a aktarmiyoruz.
    rclpy.init(args=[])
    node = PressureSensor(args.chamber, pressure)
    node.get_logger().info(f"Sanal basinc: {pressure:.1f} Pa (10 Hz)")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
