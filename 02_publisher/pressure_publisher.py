import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class PressureNode(Node):
    def __init__(self):
        super().__init__("pressure_node")
        self.publisher = self.create_publisher(Float32, "/vacuum_1", 10)
        self.timer = self.create_timer(0.1, self.publish_pressure)
        self.get_logger().info("Sanal basinc sensoru aktif!")

    def publish_pressure(self):
        msg = Float32()
        # Eğitim: atmosfer ile oda arasındaki pozitif basınç farkı (Pa).
        msg.data = 4850.5
        self.publisher.publish(msg)
        self.get_logger().info(f"Basinc: {msg.data} Pa")


def main():
    rclpy.init()
    node = PressureNode()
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
