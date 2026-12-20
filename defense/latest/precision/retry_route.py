"""Latest-goal planning; failures explicitly invalidate the old path."""
import copy
import json
import math
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from rclpy.duration import Duration
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from nav2_msgs.action import ComputePathToPose
from std_msgs.msg import Empty, String
import tf2_ros
from rl_nav_pkg.path_tracking import GoalEpoch


class RouteManager(Node):
    def __init__(self):
        super().__init__('route_manager')
        for name, value in [('planner_action', '/compute_path_to_pose'), ('goal_topic', '/goal_pose'),
                            ('path_topic', '/global_path'), ('server_timeout', 5.0),
                            ('planning_timeout', 10.0), ('replan_period', 2.0),
                            ('blocked_timeout', 2.0), ('blocked_progress', 0.05),
                            ('blocked_min_rl_v', 0.05)]:
            self.declare_parameter(name, value)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(Path, self.get_parameter('path_topic').value, qos)
        self.status_pub = self.create_publisher(String, '/planning/status', 10)
        self.client = ActionClient(self, ComputePathToPose, self.get_parameter('planner_action').value)
        self.create_subscription(PoseStamped, self.get_parameter('goal_topic').value, self.on_goal, 10)
        self.create_subscription(Empty, '/policy_reset', self.on_reset, 10)
        self.create_subscription(String, '/safety/status', self.on_safety, 10)
        self.create_subscription(Twist, '/cmd_vel_rl', self.on_rl, 10)
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.epoch = GoalEpoch()
        self.pending = self.inflight = self.goal_handle = self.active_goal = None
        self.started = self.last_plan = 0.0
        self.last_sim = None
        self.safety_reason = 'ok'
        self.rl_v = 0.0
        self.blocked_start_pose = None
        self.blocked_since_sim = None
        self.blocked_seconds = 0.0
        self.last_blocked_seconds = 0.0
        self.blocked_replans = 0
        self.empty_retries = 0
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self.tick, clock=self.steady_clock)
        self.clear_path('waiting_for_goal')

    def report(self, reason, **extra):
        payload = {'reason': reason, 'goal_generation': self.epoch.current}
        if self.blocked_replans:
            payload['blocked_replans'] = self.blocked_replans
        if self.last_blocked_seconds > 0:
            payload['last_blocked_seconds'] = round(self.last_blocked_seconds, 3)
        payload.update(extra)
        self.status_pub.publish(String(data=json.dumps(payload)))

    def clear_path(self, reason, **extra):
        message = Path()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(message)
        self.report(reason, **extra)

    def on_safety(self, message):
        try:
            data = json.loads(message.data)
        except (TypeError, ValueError):
            return
        self.safety_reason = str(data.get('reason', 'ok'))

    def on_rl(self, message):
        self.rl_v = float(message.linear.x)

    def _current_pose(self):
        try:
            tf = self.buffer.lookup_transform('map', 'base_footprint', Time(),
                                              timeout=Duration(seconds=0.02))
        except (tf2_ros.TransformException, ValueError):
            return None
        return tf.transform.translation.x, tf.transform.translation.y

    def on_reset(self, _message):
        self.empty_retries = 0
        self.epoch.replace()
        self.pending = self.active_goal = None
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.goal_handle = self.inflight = None
        self.blocked_start_pose = self.blocked_since_sim = None
        self.blocked_seconds = 0.0
        self.clear_path('reset')

    def on_goal(self, message):
        self.empty_retries = 0
        generation = self.epoch.replace()
        self.clear_path('new_goal')
        point = message.pose.position
        if not all(math.isfinite(x) for x in (point.x, point.y, point.z)):
            self.active_goal = self.pending = None
            self.report('invalid_goal')
            return
        self.active_goal = copy.deepcopy(message)
        if not self.active_goal.header.frame_id:
            self.active_goal.header.frame_id = 'map'
        self.pending = (generation, self.active_goal, time.monotonic())
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.try_plan()

    def try_plan(self):
        if self.pending is None or self.inflight is not None:
            return
        generation, message, queued_at = self.pending
        if not self.client.server_is_ready():
            if time.monotonic() - queued_at > self.get_parameter('server_timeout').value:
                self.pending = self.active_goal = None
                self.clear_path('planner_unavailable')
            return
        self.pending = None
        self.inflight, self.started = generation, time.monotonic()
        goal = ComputePathToPose.Goal()
        goal.goal, goal.use_start = message, False
        self.client.send_goal_async(goal).add_done_callback(lambda future: self.on_accepted(future, generation))

    def on_accepted(self, future, generation):
        try:
            handle = future.result()
        except Exception as error:
            self.finish_failure(generation, 'planner_exception: ' + str(error))
            return
        if not self.epoch.accepts(generation):
            if handle.accepted:
                handle.cancel_goal_async()
            if self.inflight == generation:
                self.inflight = None
            self.try_plan()
            return
        if not handle.accepted:
            self.finish_failure(generation, 'planner_rejected')
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda result: self.on_result(result, generation))

    def finish_failure(self, generation, reason):
        if self.inflight == generation:
            self.inflight = self.goal_handle = None
        if self.epoch.accepts(generation):
            if (reason == 'planner_failed_or_empty' and self.active_goal is not None
                    and self.empty_retries < 4):
                self.empty_retries += 1
                self.last_plan = time.monotonic()
                self.clear_path(reason, retry=self.empty_retries)
                self.get_logger().warn(f'Empty plan. Stopped until replan {self.empty_retries}/4')
            else:
                self.active_goal = None
                self.clear_path(reason)
        self.try_plan()

    def on_result(self, future, generation):
        if not self.epoch.accepts(generation):
            if self.inflight == generation:
                self.inflight = self.goal_handle = None
            self.try_plan()
            return
        try:
            wrapped = future.result()
            path = wrapped.result.path
            if wrapped.status != GoalStatus.STATUS_SUCCEEDED or not path.poses:
                self.finish_failure(generation, 'planner_failed_or_empty')
                return
        except Exception as error:
            self.finish_failure(generation, 'planner_exception: ' + str(error))
            return
        self.inflight = self.goal_handle = None
        self.last_plan = time.monotonic()
        path.header.stamp = self.get_clock().now().to_msg()
        if self.empty_retries:
            self.get_logger().info(f'Path recovered after {self.empty_retries} empty plans')
        self.empty_retries = 0
        self.publisher.publish(path)
        self.report('path_ready')
        self.try_plan()

    def _check_blocked(self, now, sim_s):
        timeout = float(self.get_parameter('blocked_timeout').value)
        if timeout <= 0:
            return
        condition = (self.safety_reason in ('footprint_overlap', 'braking_sweep')
                     and self.rl_v > float(self.get_parameter('blocked_min_rl_v').value))
        if not condition:
            self.blocked_start_pose = self.blocked_since_sim = None
            self.blocked_seconds = 0.0
            return
        pose = self._current_pose()
        if pose is None:
            return
        if (self.blocked_start_pose is None
                or math.dist(pose, self.blocked_start_pose) > float(self.get_parameter('blocked_progress').value)):
            self.blocked_start_pose = pose
            self.blocked_since_sim = sim_s
            self.blocked_seconds = 0.0
            return
        self.blocked_seconds = max(0.0, sim_s - self.blocked_since_sim)
        if self.blocked_seconds < timeout:
            return
        duration = self.blocked_seconds
        self.last_blocked_seconds = duration
        self.blocked_replans += 1
        self.get_logger().info(
            f'blocked_replan seconds={duration:.2f} reason={self.safety_reason} rl_v={self.rl_v:.3f}')
        self.blocked_start_pose = self.blocked_since_sim = None
        self.blocked_seconds = 0.0
        self.clear_path('blocked_replan', blocked_seconds=round(duration, 3),
                        safety_reason=self.safety_reason, rl_v=round(self.rl_v, 3))
        if self.active_goal is not None and self.inflight is None:
            self.pending = (self.epoch.current, self.active_goal, now)

    def tick(self):
        now, sim = time.monotonic(), self.get_clock().now().nanoseconds
        if self.last_sim is not None and sim < self.last_sim - 500_000_000:
            self.on_reset(None)
        self.last_sim = sim
        if self.inflight is not None and now - self.started > self.get_parameter('planning_timeout').value:
            self.on_reset(None)
            self.report('planning_timeout')
        if (self.active_goal is not None and self.pending is None and self.inflight is None
                and now - self.last_plan >= self.get_parameter('replan_period').value):
            self.pending = (self.epoch.current, self.active_goal, now)
        self._check_blocked(now, sim / 1e9)
        self.try_plan()


def main(args=None):
    rclpy.init(args=args)
    node = RouteManager()
    try:
        rclpy.spin(node)
    finally:
        node.on_reset(None)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
