#!/usr/bin/env python3
"""Record all navigation topics for one Gazebo episode (diagnostics only).

Mirrors the evaluator's launch/cleanup and success rule, and additionally
records /global_path, /local_goal, /amcl_pose, TF timestamps, publisher counts
and Gazebo ground truth. Run after sourcing ROS 2 and the project workspace.
"""
import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'setup'))
import eval_home_goals as ev  # noqa: E402


class DiagnosticRecorder(Node):
    def __init__(self):
        super().__init__('diagnostic_recorder')
        self.set_parameters([rclpy.parameter.Parameter(
            'use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.odom = None
        self.odom_wall = 0.0
        self.scan_wall = 0.0
        self.min_scan = None
        self.scan_stamp = None
        self.have_map = False
        self.nav = {}
        self.safety = {}
        self.cmd = (0.0, 0.0)
        self.rl = (0.0, 0.0)
        self.local_goal = None
        self.local_goal_stamp = None
        self.amcl = None
        self.path = None
        self.path_stamp = None
        self.path_sim = None
        self.plan = ''
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.last_tf_stamp = None
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(String, '/navigation/status', self.on_nav, 10)
        self.create_subscription(String, '/safety/status', self.on_safety, 10)
        self.create_subscription(String, '/planning/status', self.on_plan, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Twist, '/cmd_vel_rl', self.on_rl, 10)
        self.create_subscription(PoseStamped, '/local_goal', self.on_local_goal, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, 10)
        from nav_msgs.msg import OccupancyGrid
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        path_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(NavPath, '/global_path', self.on_path, path_qos)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.reset_pub = self.create_publisher(Empty, '/policy_reset', 10)

    def on_odom(self, m):
        self.odom = (m.pose.pose.position.x, m.pose.pose.position.y)
        self.odom_wall = time.monotonic()

    def on_scan(self, m):
        valid = [r for r in m.ranges if math.isfinite(r) and r > 0.0]
        self.min_scan = min(valid) if valid else None
        self.scan_stamp = m.header.stamp.sec + m.header.stamp.nanosec / 1e9
        self.scan_wall = time.monotonic()

    def on_nav(self, m):
        self.nav = ev.load_status(m.data)

    def on_safety(self, m):
        self.safety = ev.load_status(m.data)

    def on_plan(self, m):
        self.plan = m.data

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.angular.z)

    def on_rl(self, m):
        self.rl = (m.linear.x, m.angular.z)

    def on_local_goal(self, m):
        self.local_goal = (m.pose.position.x, m.pose.position.y)
        self.local_goal_stamp = m.header.stamp.sec + m.header.stamp.nanosec / 1e9

    def on_amcl(self, m):
        self.amcl = (m.pose.pose.position.x, m.pose.pose.position.y)

    def on_map(self, _m):
        self.have_map = True

    def on_path(self, m):
        self.path = [[p.pose.position.x, p.pose.position.y] for p in m.poses]
        self.path_stamp = m.header.stamp.sec + m.header.stamp.nanosec / 1e9
        self.path_sim = self.get_clock().now().nanoseconds / 1e9

    def fresh(self, timeout=1.5):
        now = time.monotonic()
        return (self.odom is not None and now - self.odom_wall < timeout
                and self.scan_wall and now - self.scan_wall < timeout)

    def map_pose(self):
        try:
            tf = self.buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time(),
                                              timeout=rclpy.duration.Duration(seconds=0.02))
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException,
                tf2_ros.ConnectivityException):
            return None
        self.last_tf_stamp = tf.header.stamp.sec + tf.header.stamp.nanosec / 1e9
        return (tf.transform.translation.x, tf.transform.translation.y)

    def transform(self, parent, child):
        try:
            tf = self.buffer.lookup_transform(parent, child, rclpy.time.Time(),
                                              timeout=rclpy.duration.Duration(seconds=0.02))
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException,
                tf2_ros.ConnectivityException):
            return None
        return (tf.transform.translation.x, tf.transform.translation.y)

    def send_goal(self, x, y):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.orientation.w = 1.0
        msg.header.stamp = self.get_clock().now().to_msg()
        self.goal_pub.publish(msg)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)


def publisher_counts(node, topics):
    result = {}
    for topic in topics:
        endpoints = node.get_publishers_info_by_topic(topic)
        result[topic] = {
            'count': len(endpoints),
            'nodes': sorted(f'{e.node_namespace}/{e.node_name}' for e in endpoints),
        }
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--stack', choices=['ppo', 'nav2'], default='ppo')
    parser.add_argument('--model-id', default='ppo_v2_recommended')
    parser.add_argument('--lookahead', default='1.2')
    parser.add_argument('--start', default='2.4,-2.9,0.0')
    parser.add_argument('--goal', default='-3.5,-2.0')
    parser.add_argument('--sim-timeout', type=float, default=140.0)
    parser.add_argument('--wall-timeout', type=float, default=280.0)
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    start = tuple(float(v) for v in args.start.split(','))
    goal = tuple(float(v) for v in args.goal.split(','))
    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=False)
    log_path = out / 'launch.log'
    env = dict(os.environ)
    env.pop('DISPLAY', None)
    if args.stack == 'ppo':
        env['NAV_LOOKAHEAD_M'] = args.lookahead
    ev.reap_stacks('before diagnostic')
    time.sleep(1.0)
    rclpy.init()
    node = DiagnosticRecorder()
    log = open(log_path, 'w', encoding='utf-8')
    command = ['bash', str(ROOT / 'setup' / ('run_ppo_home.sh' if args.stack == 'ppo' else 'run_nav2_home.sh')),
               'rviz:=false', 'gui:=false',
               f'pose_x:={start[0]}', f'pose_y:={start[1]}', f'pose_yaw:={start[2]}',
               f'initial_x:={start[0]}', f'initial_y:={start[1]}', f'initial_yaw:={start[2]}']
    if args.stack == 'ppo':
        command.append(f'model_id:={args.model_id}')
    proc = subprocess.Popen(command, cwd=str(ROOT), stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True, env=env)
    columns = ['wall', 'sim', 'x_odom', 'y_odom', 'x_map', 'y_map', 'x_world', 'y_world',
               'x_amcl', 'y_amcl', 'map_odom_dx', 'map_odom_dy', 'map_vs_world_m',
               'local_goal_x', 'local_goal_y', 'local_goal_stamp', 'path_stamp', 'path_poses',
               'path_len_m', 'path_min_clear_m', 'dist_goal', 'min_scan', 'scan_stamp',
               'tf_stamp', 'tf_age', 'cmd_v', 'cmd_w', 'rl_v', 'rl_w',
               'safety_reason', 'safety_v', 'safety_w', 'safety_interventions',
               'nav_reason', 'nav_ready', 'nav_reached', 'plan_reason']
    rows = []
    paths = []
    publishers = {}
    result = {'start': start, 'goal': goal, 'stack': args.stack, 'model_id': args.model_id,
              'lookahead': args.lookahead if args.stack == 'ppo' else None}
    try:
        ready_deadline = time.monotonic() + ev.READY_SECONDS[args.stack]
        while time.monotonic() < ready_deadline:
            node.spin(0.2)
            if node.fresh() and node.have_map and node.map_pose():
                break
            if proc.poll() is not None:
                result['reason'] = 'stack_exited'
                return
        else:
            result['reason'] = 'stack_not_ready'
            return
        node.spin(4.0)
        node.reset_pub.publish(Empty())
        node.spin(1.0)
        for _ in range(10):
            if node.fresh():
                break
            node.spin(0.5)
        spawn_world, spawn_map, offset = ev.spawn_state(node, start)
        result.update(spawn_world_offset_m=spawn_world, spawn_map_offset_m=spawn_map,
                      world_to_map_offset_m=None if offset is None else round(math.hypot(*offset), 3))
        topics = ['/scan', '/odom', '/tf', '/global_path', '/local_goal', '/cmd_vel_rl',
                  '/cmd_vel', '/safety/status', '/amcl_pose', '/goal_pose',
                  '/policy_observation', '/navigation/status', '/planning/status']
        publishers['ready'] = publisher_counts(node, topics)
        start_wall = time.monotonic()
        start_sim = node.get_clock().now().nanoseconds / 1e9
        last_path_stamp = None
        node.send_goal(*goal)
        hold_since = None
        last_sim = start_sim
        while True:
            node.spin(0.1)
            elapsed_wall = time.monotonic() - start_wall
            now_ns = node.get_clock().now().nanoseconds
            elapsed_sim = now_ns / 1e9 - start_sim
            if elapsed_wall > args.wall_timeout or elapsed_sim > args.sim_timeout:
                result['reason'] = 'timeout'
                break
            map_pose = node.map_pose()
            tf_stamp = node.last_tf_stamp if map_pose else None
            odom_pose = node.transform('odom', 'base_footprint')
            world = ev.gz_world_pose()
            amcl = node.amcl
            if map_pose and node.path_stamp != last_path_stamp:
                last_path_stamp = node.path_stamp
                paths.append({'sim': round(elapsed_sim, 3), 'stamp': node.path_stamp,
                              'poses': node.path})
            path_len = None
            path_clear = None
            if node.path:
                pts = np.asarray(node.path)
                path_len = float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1))) if len(pts) > 1 else 0.0
            dist_goal = math.dist(map_pose, goal) if map_pose else None
            map_odom = None
            if map_pose and odom_pose:
                map_odom = (map_pose[0] - odom_pose[0], map_pose[1] - odom_pose[1])
            map_world_err = math.dist(map_pose, world) if map_pose and world else None
            local_goal = node.local_goal
            if map_pose and local_goal:
                # Distance of local goal from the global path polyline.
                pass
            safety = node.safety
            nav = node.nav
            if dist_goal is not None and dist_goal <= 0.3:
                if hold_since is None:
                    hold_since = elapsed_sim
                if elapsed_sim - hold_since >= 1.0:
                    result['reason'] = 'goal_reached'
                    break
            else:
                hold_since = None
            rows.append([
                round(elapsed_wall, 3), round(elapsed_sim, 3),
                '' if not odom_pose else round(odom_pose[0], 4),
                '' if not odom_pose else round(odom_pose[1], 4),
                '' if map_pose is None else round(map_pose[0], 4),
                '' if map_pose is None else round(map_pose[1], 4),
                '' if world is None else round(world[0], 4),
                '' if world is None else round(world[1], 4),
                '' if amcl is None else round(amcl[0], 4),
                '' if amcl is None else round(amcl[1], 4),
                '' if map_odom is None else round(map_odom[0], 4),
                '' if map_odom is None else round(map_odom[1], 4),
                '' if map_world_err is None else round(map_world_err, 4),
                '' if local_goal is None else round(local_goal[0], 4),
                '' if local_goal is None else round(local_goal[1], 4),
                '' if node.local_goal_stamp is None else round(node.local_goal_stamp, 3),
                '' if node.path_stamp is None else round(node.path_stamp, 3),
                len(node.path) if node.path else 0,
                '' if path_len is None else round(path_len, 3),
                '' if path_clear is None else round(path_clear, 3),
                '' if dist_goal is None else round(dist_goal, 4),
                '' if node.min_scan is None else round(node.min_scan, 4),
                '' if node.scan_stamp is None else round(node.scan_stamp, 3),
                '' if tf_stamp is None else round(tf_stamp, 3),
                '' if tf_stamp is None else round(elapsed_sim + start_sim - tf_stamp, 4),
                round(node.cmd[0], 4), round(node.cmd[1], 4),
                round(node.rl[0], 4), round(node.rl[1], 4),
                safety.get('reason', ''), safety.get('v_exec', ''),
                safety.get('w_exec', ''), safety.get('interventions', ''),
                nav.get('reason', ''), str(nav.get('ready', '')).lower(),
                str(nav.get('reached', '')).lower(), node.plan,
            ])
            last_sim = elapsed_sim
        publishers['after'] = publisher_counts(node, topics)
        final_map = node.map_pose()
        final_world = ev.gz_world_pose()
        result.update(sim_seconds=round(last_sim, 3),
                      final_map=final_map,
                      final_world=final_world,
                      final_distance_map=round(math.dist(final_map, goal), 3)
                      if final_map else None,
                      final_distance_world=round(math.dist(final_world, goal), 3)
                      if final_world else None,
                      safety_interventions=node.safety.get('interventions', 0))
    finally:
        with open(out / 'diagnostic.csv', 'w', newline='', encoding='utf-8') as handle:
            writer = csv.writer(handle)
            writer.writerow(columns)
            writer.writerows(rows)
        (out / 'paths.json').write_text(json.dumps(paths, indent=1), encoding='utf-8')
        (out / 'publishers.json').write_text(json.dumps(publishers, indent=2), encoding='utf-8')
        (out / 'summary.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
        ev.stop_stack(proc, None)
        node.destroy_node()
        rclpy.shutdown()
        log.close()
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
