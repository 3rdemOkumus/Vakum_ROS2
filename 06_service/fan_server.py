import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool


class FanServer(Node):
    def __init__(self):
        super().__init__("fan_server")
        # Sadece sanal durum: GPIO, motor veya gercek fan baglantisi yok.
        self.fan_enabled = False
        self.service = self.create_service(
            SetBool, "/fan_enable", self.handle_fan
        )
        self.get_logger().info("Service hazir. Sanal fan: KAPALI")

    def handle_fan(self, request, response):
        self.fan_enabled = request.data
        state = "ACIK" if self.fan_enabled else "KAPALI"
        response.success = True
        response.message = f"Sanal fan: {state}"
        self.get_logger().info(response.message)
        return response


def main():
    rclpy.init()
    node = FanServer()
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
