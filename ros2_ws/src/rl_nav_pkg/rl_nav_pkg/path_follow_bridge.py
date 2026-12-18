"""Bridge /global_path to Nav2 controller_server FollowPath action.

Used only by the fair local-controller comparison: the global path comes from
the same route_manager/planner_server as the PPO stack, while Nav2's local
controller consumes it directly. The safety node remains the only /cmd_vel
publisher in both stacks.
"""
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from action_msgs.msg import GoalStatus
from nav_msgs.msg import Path
from nav2_msgs.action import FollowPath


class PathFollowBridge(Node):
    def __init__(self):
        super().__init__('path_follow_bridge')
        self.declare_parameter('path_topic', '/global_path')
        self.declare_parameter('controller_id', 'FollowPath')
        self.declare_parameter('goal_checker_id', 'general_goal_checker')
        self.declare_parameter('resend_period', 1.0)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Path, self.get_parameter('path_topic').value, self.on_path, qos)
        self.client = ActionClient(self, FollowPath, '/follow_path')
        self.latest = None
        self.active_handle = None
        self.sent_key = None
        self.last_result_time = 0.0
        self.create_timer(0.2, self.tick)
        self.get_logger().info('path_follow_bridge ready')

    @staticmethod
    def _key(message):
        poses = message.poses
        end = poses[-1].pose.position
        length = 0.0
        previous = None
        for pose in poses:
            point = (pose.pose.position.x, pose.pose.position.y)
            if previous is not None:
                length += math.dist(point, previous)
            previous = point
        return (round(end.x, 2), round(end.y, 2), round(length, 1), len(poses))

    def cancel(self):
        if self.active_handle is not None:
            self.active_handle.cancel_goal_async()
        self.active_handle = None
        self.sent_key = None

    def send(self, message):
        if not self.client.server_is_ready():
            self.sent_key = None
            return
        if self.active_handle is not None:
            self.active_handle.cancel_goal_async()
            self.active_handle = None
        goal = FollowPath.Goal()
        goal.path = message
        goal.controller_id = self.get_parameter('controller_id').value
        goal.goal_checker_id = self.get_parameter('goal_checker_id').value
        self.sent_key = self._key(message)
        self.get_logger().info(
            f'follow_path send poses={len(message.poses)} key={self.sent_key}')
        self.client.send_goal_async(goal).add_done_callback(self.on_accepted)

    def on_accepted(self, future):
        try:
            handle = future.result()
        except Exception as error:
            self.get_logger().warning(f'follow_path accept error: {error}')
            self.sent_key = None
            return
        if not handle.accepted:
            self.get_logger().warning('follow_path rejected')
            self.sent_key = None
            return
        self.active_handle = handle
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        status = None
        try:
            status = future.result().status
        except Exception as error:
            self.get_logger().warning(f'follow_path result error: {error}')
        self.active_handle = None
        self.last_result_time = time.monotonic()
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.sent_key = None
        self.get_logger().info(f'follow_path result status={status}')

    def on_path(self, message):
        if not message.poses:
            self.latest = None
            self.cancel()
            return
        self.latest = message
        key = self._key(message)
        if key != self.sent_key:
            self.send(message)

    def tick(self):
        if self.latest is None or self.active_handle is not None or self.sent_key is not None:
            return
        if time.monotonic() - self.last_result_time >= float(self.get_parameter('resend_period').value):
            self.send(self.latest)


def main(args=None):
    rclpy.init(args=args)
    node = PathFollowBridge()
    try:
        rclpy.spin(node)
    finally:
        node.cancel()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
