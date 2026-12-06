import rclpy
from rclpy.node import Node


def main():
    rclpy.init()
    node = Node("ilk_node")
    node.get_logger().info("Merhaba ROS 2!")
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
