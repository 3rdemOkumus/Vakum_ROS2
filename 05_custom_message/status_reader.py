import rclpy
from rclpy.node import Node
from vacuum_interfaces.msg import VacuumStatus


class StatusReader(Node):
    def __init__(self):
        super().__init__("vacuum_status_reader")
        self.subscription = self.create_subscription(
            VacuumStatus, "/vacuum_status", self.on_status, 10
        )

    def on_status(self, msg):
        self.get_logger().info(
            f"P1: {msg.pressure_1:.1f} Pa | "
            f"P2: {msg.pressure_2:.1f} Pa | "
            f"Fark: {msg.pressure_difference:.1f} Pa"
        )


def main():
    rclpy.init()
    node = StatusReader()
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
