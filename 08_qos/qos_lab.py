import argparse
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy,
)
from std_msgs.msg import Int32


TOPIC = "/qos_test"


def make_qos(args):
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST if args.history == "keep_last"
        else HistoryPolicy.KEEP_ALL,
        depth=args.depth if args.history == "keep_last" else 0,
        reliability=ReliabilityPolicy.RELIABLE if args.reliability == "reliable"
        else ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.TRANSIENT_LOCAL
        if args.durability == "transient_local" else DurabilityPolicy.VOLATILE,
    )


class TestPublisher(Node):
    def __init__(self, args, qos):
        super().__init__("qos_publisher")
        self.publisher = self.create_publisher(Int32, TOPIC, qos)
        self.sequence = 0
        self.count = args.count
        self.timer = self.create_timer(1.0 / args.hz, self.send)
        self.get_logger().info("Publisher hazir.")

    def send(self):
        self.sequence += 1
        msg = Int32()
        msg.data = self.sequence
        self.publisher.publish(msg)
        self.get_logger().info(f"Gonderilen: {msg.data}")
        if self.count and self.sequence >= self.count:
            self.timer.cancel()
            self.get_logger().info(
                "Yayin bitti. Publisher aktif kalacak; Ctrl+C ile kapat."
            )


class TestSubscriber(Node):
    def __init__(self, qos):
        super().__init__("qos_subscriber")
        self.received = 0
        self.subscription = self.create_subscription(
            Int32, TOPIC, self.receive, qos
        )
        self.get_logger().info("Subscriber hazir. Mesaj bekleniyor.")

    def receive(self, msg):
        self.received += 1
        self.get_logger().info(
            f"Alinan: {msg.data} | Toplam alinan: {self.received}"
        )


def main():
    parser = argparse.ArgumentParser(description="ROS 2 QoS laboratuvari")
    parser.add_argument("role", choices=["pub", "sub"])
    parser.add_argument("--reliability", choices=["reliable", "best_effort"],
                        default="reliable")
    parser.add_argument("--durability", choices=["volatile", "transient_local"],
                        default="volatile")
    parser.add_argument("--history", choices=["keep_last", "keep_all"],
                        default="keep_last")
    parser.add_argument("--depth", type=int, default=10)
    parser.add_argument("--hz", type=float, default=5.0)
    parser.add_argument("--count", type=int, default=0,
                        help="0: surekli; pozitif: bu kadar mesajdan sonra bekle")
    args = parser.parse_args()
    if args.depth < 1 or args.count < 0 or args.count > 2147483647:
        parser.error("depth >= 1 ve count 0-2147483647 olmali.")
    if not math.isfinite(args.hz) or not 0.1 <= args.hz <= 100:
        parser.error("hz 0.1-100 araliginda olmali.")
    qos = make_qos(args)
    rclpy.init(args=[])
    node = TestPublisher(args, qos) if args.role == "pub" else TestSubscriber(qos)
    node.get_logger().info(
        f"QoS: {args.reliability}, {args.durability}, {args.history}, "
        f"depth={args.depth if args.history == 'keep_last' else 'ignored'}"
    )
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
