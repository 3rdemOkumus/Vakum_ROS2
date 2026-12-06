import argparse
import math

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from vacuum_interfaces.action import MoveDistance


def main():
    parser = argparse.ArgumentParser(description="Sanal ilerleme gorevi")
    parser.add_argument("distance", type=float)
    parser.add_argument("--cancel-at", type=float, help="Iptal istenecek yuzde (0-100 arasi)")
    args = parser.parse_args()
    if not math.isfinite(args.distance) or not 0 < args.distance <= 100:
        parser.error("Mesafe 0'dan buyuk ve en fazla 100 m olmali.")
    if args.cancel_at is not None and (
        not math.isfinite(args.cancel_at) or not 0 < args.cancel_at < 100
    ):
        parser.error("Iptal yuzdesi 0 ile 100 arasinda olmali.")

    rclpy.init(args=[])
    node = Node("move_client")
    client = ActionClient(node, MoveDistance, "/move_distance")
    goal_handle = None
    cancel_sent = False
    last_progress = 0.0

    def on_cancel_reply(future):
        try:
            reply = future.result()
            node.get_logger().info(
                "Iptal istegi kabul edildi." if reply.goals_canceling
                else "Iptal istegi kabul edilmedi."
            )
        except Exception as exc:
            node.get_logger().error(f"Iptal cevabi hatasi: {exc}")

    def maybe_cancel():
        nonlocal cancel_sent
        if (goal_handle is not None and args.cancel_at is not None
                and not cancel_sent and last_progress >= args.cancel_at):
            cancel_sent = True
            node.get_logger().info("Cancel istegi gonderiliyor.")
            goal_handle.cancel_goal_async().add_done_callback(on_cancel_reply)

    def on_feedback(message):
        nonlocal last_progress
        feedback = message.feedback
        last_progress = feedback.progress_percent
        node.get_logger().info(
            f"Feedback: {feedback.traveled_m:.2f} m | %{last_progress:.1f}"
        )
        maybe_cancel()

    try:
        if not client.wait_for_server(timeout_sec=3.0):
            node.get_logger().error("Action Server bulunamadi (3 s).")
            return 1
        goal = MoveDistance.Goal()
        goal.distance_m = args.distance
        sent = client.send_goal_async(goal, feedback_callback=on_feedback)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=5.0)
        if not sent.done():
            node.get_logger().error("Goal cevabi zaman asimi; gorev durumu bilinmiyor.")
            return 1
        goal_handle = sent.result()
        if not goal_handle.accepted:
            node.get_logger().warning("Goal reddedildi.")
            return 1
        node.get_logger().info("Goal kabul edildi.")
        maybe_cancel()
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=70.0)
        if not result_future.done():
            node.get_logger().error("Result zaman asimi; gorev durumu bilinmiyor.")
            return 1
        reply = result_future.result()
        names = {
            GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
            GoalStatus.STATUS_CANCELED: "CANCELED",
            GoalStatus.STATUS_ABORTED: "ABORTED",
        }
        node.get_logger().info(
            f"Result: {names.get(reply.status, str(reply.status))} | "
            f"{reply.result.traveled_m:.2f} m | {reply.result.message}"
        )
        return 0 if reply.status in (
            GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED
        ) else 1
    except KeyboardInterrupt:
        node.get_logger().warning("Client durdu; bu, gorevi iptal etmez.")
        return 130
    except Exception as exc:
        node.get_logger().error(f"Action hatasi: {exc}")
        return 1
    finally:
        client.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
