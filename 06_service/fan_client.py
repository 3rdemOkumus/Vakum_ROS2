import argparse

import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool


def main():
    parser = argparse.ArgumentParser(description="Sanal fan komutu")
    parser.add_argument("state", choices=["on", "off"])
    args = parser.parse_args()

    rclpy.init(args=[])
    node = Node("fan_client")
    try:
        client = node.create_client(SetBool, "/fan_enable")
        if not client.wait_for_service(timeout_sec=3.0):
            node.get_logger().error("Service bulunamadi (3 s).")
            return 1

        request = SetBool.Request()
        request.data = args.state == "on"

        node.get_logger().info(f"Request: data={request.data}")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)

        if not future.done():
            node.get_logger().error(
                "Cevap zaman asimi (5 s). Komutun uygulanip uygulanmadigi bilinmiyor."
            )
            return 1

        response = future.result()
        node.get_logger().info(
            f"Response: success={response.success}, message={response.message}"
        )
        return 0 if response.success else 1
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        node.get_logger().error(f"Service hatasi: {exc}")
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
