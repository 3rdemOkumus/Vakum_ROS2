import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy.node import Node
from vacuum_interfaces.action import MoveDistance


class MoveServer(Node):
    def __init__(self):
        super().__init__("move_server")
        self.lock = threading.Lock()
        self.busy = False
        self.server = ActionServer(
            self, MoveDistance, "/move_distance",
            execute_callback=self.execute,
            goal_callback=self.accept_goal,
            cancel_callback=self.accept_cancel,
            callback_group=ReentrantCallbackGroup(),
        )
        self.get_logger().info("Action hazir. Yalnizca sanal hareket.")

    def accept_goal(self, request):
        if not math.isfinite(request.distance_m) or not 0 < request.distance_m <= 100:
            return GoalResponse.REJECT
        with self.lock:
            if self.busy:
                return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT

    def accept_cancel(self, goal_handle):
        return CancelResponse.ACCEPT

    def execute(self, goal_handle):
        target = float(goal_handle.request.distance_m)
        traveled = 0.0
        result = MoveDistance.Result()
        try:
            self.get_logger().info(f"Goal: {target:.2f} m")
            while traveled < target:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.traveled_m = traveled
                    result.message = "Sanal gorev iptal edildi."
                    return result

                # Egitim: her 0.25 saniyede 0.5 m sanal ilerleme.
                # Gercek motor, odometri veya zaman garantisi yok.
                time.sleep(0.25)
                traveled = min(target, traveled + 0.5)
                feedback = MoveDistance.Feedback()
                feedback.traveled_m = traveled
                feedback.progress_percent = 100.0 * traveled / target
                goal_handle.publish_feedback(feedback)

            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.message = "Sanal gorev iptal edildi."
            else:
                goal_handle.succeed()
                result.message = "Sanal gorev tamamlandi."
            result.traveled_m = traveled
            return result
        except Exception as exc:
            self.get_logger().error(str(exc))
            if goal_handle.is_active:
                goal_handle.abort()
            result.traveled_m = traveled
            result.message = "Sanal gorev hatasi."
            return result
        finally:
            with self.lock:
                self.busy = False


def main():
    rclpy.init()
    node = MoveServer()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.server.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
