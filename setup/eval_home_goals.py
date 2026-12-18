#!/usr/bin/env python3
"""Run fresh home-map episodes for the PPO stack and the Nav2 baseline.

Every episode gets its own Gazebo launch so the run starts from the requested
spawn pose. Both stacks are judged by the same geometric rule — the TF
`map -> base_footprint` distance to the goal stays within `--goal-radius` for
`--hold-seconds` — so the success rate is comparable across methods. The
stack's own "reached" signal is recorded next to it for cross-checking.

Usage:
  python3 setup/eval_home_goals.py --stack ppo --model-id ppo_v2_recommended
  python3 setup/eval_home_goals.py --stack nav2
  python3 setup/eval_home_goals.py --stack ppo --obstacle-route '-3.0,2.0;-3.0,-2.0'
"""
import argparse
import csv
import json
import math
import os
import signal
import subprocess
import time
from datetime import datetime, timezone

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
COLUMNS = ['wall', 'sim', 'x', 'y', 'nav_ready', 'nav_reached', 'nav_reason',
           'nav_distance', 'nav_generation', 'safety_estop', 'safety_reason',
           'cmd_v', 'cmd_w', 'rl_v', 'rl_w', 'plan_reason',
           'map_x', 'map_y', 'dist_goal', 'min_scan', 'obs_x', 'obs_y', 'dist_obs']
STACK_SCRIPT = {'ppo': 'run_ppo_home.sh', 'nav2': 'run_nav2_home.sh',
                'fair_ppo': 'run_fair_ppo.sh', 'fair_nav2': 'run_fair_nav2.sh'}
READY_SECONDS = {'ppo': 120.0, 'nav2': 150.0, 'fair_ppo': 120.0, 'fair_nav2': 150.0}
FAIR_NAV2_NODES = ('planner_server', 'controller_server', 'velocity_smoother')
# Neither outcome is evidence about the policy: one means the stack never came up,
# the other means it came up somewhere else.
RETRY_REASONS = frozenset(('stack_not_ready', 'stack_exited', 'spawn_offset'))
ROBOT_MODEL = 'wpb_home'
NAV2_LIFECYCLE_NODES = ('controller_server', 'smoother_server', 'planner_server',
                        'behavior_server', 'bt_navigator', 'waypoint_follower',
                        'velocity_smoother')
LIFECYCLE_ACTIVE = 3


def gz_world_pose():
    """The robot pose according to Gazebo itself, with no AMCL in the loop.

    `map -> base_footprint` was measured lagging this by up to 0.6 m while the
    robot moves, which is enough to fake a goal hit, so every episode gets
    re-judged against the simulator's own transform.
    """
    try:
        out = subprocess.run(['gz', 'model', '-m', ROBOT_MODEL, '-p'],
                             capture_output=True, text=True, timeout=15).stdout.split()
        return (float(out[0]), float(out[1]))
    except (ValueError, IndexError, OSError, subprocess.SubprocessError):
        return None


def median_point(points):
    if not points:
        return None
    return (sorted(p[0] for p in points)[len(points) // 2],
            sorted(p[1] for p in points)[len(points) // 2])


def spawn_state(node, start, samples=3):
    """Where the robot actually is at spawn: world gap, map gap, map-world shift.

    Gazebo truth and the AMCL estimate are measured from the same quiet moment, so
    a stack that came up on another world, or on an initial pose nobody asked for,
    is caught before any number is recorded for the trial.
    """
    worlds, maps, shifts = [], [], []
    for _ in range(samples):
        world = gz_world_pose()
        pose = node.map_pose()
        if world:
            worlds.append(world)
        if pose:
            maps.append(pose)
        if world and pose:
            shifts.append((pose[0] - world[0], pose[1] - world[1]))
        node.spin(0.6)

    def gap(points):
        mid = median_point(points)
        return None if mid is None else round(math.dist(mid, start[:2]), 3)

    return gap(worlds), gap(maps), median_point(shifts)


def load_status(text):
    try:
        return json.loads(text)
    except (TypeError, ValueError):
        return {}


def parse_points(text, with_yaw):
    points = []
    for item in text.split(';'):
        if not item.strip():
            continue
        values = [float(part) for part in item.split(',')]
        if with_yaw:
            points.append((values[0], values[1], values[2] if len(values) > 2 else 0.0))
        else:
            points.append((values[0], values[1]))
    return points


class Recorder(Node):
    def __init__(self, nav2_check=False, lifecycle_nodes=None):
        super().__init__('eval_recorder', parameter_overrides=[])
        self.set_parameters([rclpy.parameter.Parameter(
            'use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.odom = None
        self.odom_wall = 0.0
        self.scan_wall = 0.0
        self.min_scan = None
        self.have_map = False
        self.nav = {}
        self.safety = {}
        self.cmd = (0.0, 0.0)
        self.rl = (0.0, 0.0)
        self.plan = ''
        self.obstacle = None
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(String, '/navigation/status', self.on_nav, 10)
        self.create_subscription(String, '/safety/status', self.on_safety, 10)
        self.create_subscription(String, '/planning/status', self.on_plan, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Twist, '/cmd_vel_rl', self.on_rl, 10)
        self.create_subscription(PoseStamped, '/obstacle/pose', self.on_obstacle, 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.reset_pub = self.create_publisher(Empty, '/policy_reset', 10)
        self.lifecycle_clients = {}
        if nav2_check:
            nodes = lifecycle_nodes or NAV2_LIFECYCLE_NODES
            self.lifecycle_clients = {
                name: self.create_client(GetState, f'/{name}/get_state')
                for name in nodes}

    def on_odom(self, m):
        self.odom = (m.pose.pose.position.x, m.pose.pose.position.y)
        self.odom_wall = time.monotonic()

    def on_scan(self, m):
        valid = [r for r in m.ranges if math.isfinite(r) and r > 0.0]
        self.min_scan = min(valid) if valid else None
        self.scan_wall = time.monotonic()

    def on_map(self, _m):
        self.have_map = True

    def on_nav(self, m):
        self.nav = load_status(m.data)

    def on_safety(self, m):
        self.safety = load_status(m.data)

    def on_plan(self, m):
        self.plan = m.data

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.angular.z)

    def on_rl(self, m):
        self.rl = (m.linear.x, m.angular.z)

    def on_obstacle(self, m):
        self.obstacle = (m.pose.position.x, m.pose.position.y)

    def fresh(self, timeout=1.5):
        now = time.monotonic()
        return (self.odom is not None and now - self.odom_wall < timeout
                and self.scan_wall and now - self.scan_wall < timeout)

    def map_pose(self):
        """Robot position in the map frame, or None while localisation is down."""
        try:
            tf = self.buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time(),
                                              timeout=rclpy.duration.Duration(seconds=0.02))
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException,
                tf2_ros.ConnectivityException):
            return None
        return tf.transform.translation.x, tf.transform.translation.y

    def nav2_active(self):
        """True only when every Nav2 lifecycle node reports ACTIVE."""
        if not self.lifecycle_clients:
            return True
        for name, client in self.lifecycle_clients.items():
            if not client.service_is_ready():
                return False
            future = client.call_async(GetState.Request())
            deadline = time.monotonic() + 0.5
            while not future.done() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.02)
            if not future.done() or future.result() is None:
                return False
            if future.result().current_state.id != LIFECYCLE_ACTIVE:
                return False
        return True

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


STACK_SCRIPTS = frozenset(('local_goal_node', 'policy_node', 'policy_node.py',
                           'route_manager', 'route_manager.py', 'bev_node', 'safety_node',
                           'moving_obstacle', 'moving_obstacle.py', 'spawn_entity.py',
                           'run_ppo_home.sh', 'run_nav2_home.sh', 'run_rl_nav.sh',
                           'run_obstacle.sh', 'run_fair_ppo.sh', 'run_fair_nav2.sh',
                           'path_follow_bridge', 'path_follow_bridge.py'))


def is_stack_process(argv):
    """Whether a command line belongs to an evaluation stack.

    Only the executable and the script argument are matched, so a shell command
    that merely mentions one of these paths is not mistaken for a live stack.
    """
    if len(argv) < 2:
        return False
    if any(os.path.basename(arg) in STACK_SCRIPTS for arg in argv[:4]):
        return True
    if any(os.path.basename(arg) in ('gzserver', 'gzclient') for arg in argv[:1]):
        return True
    return ('launch' in argv[:3]
            and any(arg.endswith('.launch.py') for arg in argv[:6])) or \
        any('/nav2_' in arg for arg in argv[:1])


def stack_pids():
    """Processes belonging to an evaluation stack, excluding this script's own group."""
    own_group = os.getpgid(0)
    found = {}
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid == os.getpid():
            continue
        try:
            with open(f'/proc/{entry}/cmdline', 'rb') as handle:
                argv = [part.decode('utf-8', 'replace')
                        for part in handle.read().split(b'\0') if part]
            group = os.getpgid(pid)
        except (FileNotFoundError, ProcessLookupError, PermissionError, NotADirectoryError):
            continue
        if group == own_group or not is_stack_process(argv):
            continue
        found[pid] = group
    return found


def reap_stacks(label, owned_groups=()):
    """Limit cleanup to this episode and refuse to disturb pre-existing jobs."""
    groups = set(owned_groups)
    victims = set(stack_pids().values())
    if not groups:
        if victims:
            raise RuntimeError(f'Existing ROS/Gazebo sessions detected: {sorted(victims)}. '
                               'Use an idle VM. No existing processes were stopped.')
        return
    for sig, delay in ((signal.SIGTERM, 3.0), (signal.SIGKILL, 1.0)):
        targets = groups.intersection(stack_pids().values())
        if not targets:
            break
        for group in targets:
            try:
                os.killpg(group, sig)
            except ProcessLookupError:
                pass
        time.sleep(delay)


def stop_process(proc):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
    except ProcessLookupError:
        return
    deadline = time.monotonic() + 15
    while proc.poll() is None and time.monotonic() < deadline:
        time.sleep(0.2)
    if proc.poll() is None:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass


def stop_stack(proc, obstacle_proc):
    stop_process(obstacle_proc)
    stop_process(proc)
    reap_stacks('after episode', [p.pid for p in (proc, obstacle_proc) if p is not None])
    time.sleep(1.0)


def start_obstacle(route, speed, dwell, cycles, yaw, model=''):
    """Launch the obstacle spawner and walker against the running Gazebo."""
    points = parse_points(route, with_yaw=False)
    if not points:
        return None, None
    command = ['bash', os.path.join(ROOT, 'setup', 'run_obstacle.sh'),
               f'x0:={points[0][0]}', f'y0:={points[0][1]}', f'route:={route}',
               f'speed:={speed}', f'dwell:={dwell}', f'cycles:={cycles}', f'yaw0:={yaw}']
    if model:
        command.append(f'model:={model}')
    log = open(os.path.join(ROOT, '.tmp', 'obstacle.log'), 'w', encoding='utf-8')
    return subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True), log


def run_episode(start, goal, log_path, args):
    env = dict(os.environ)
    env.pop('DISPLAY', None)
    # A gzserver left behind by an interrupted run makes the next one exit 255 on
    # the world lock, and every episode after it fails for an unrelated reason.
    reap_stacks('before launch')
    time.sleep(1.0)
    # One recorder per episode. A buffer shared across episodes answers a
    # `Time()` lookup with the previous stack's pose, because that transform is
    # stamped later in the restarted sim clock, and every map-based number then
    # freezes on the old pose until the cache ages out.
    node = Recorder(nav2_check=(args.stack in ('nav2', 'fair_nav2')),
                    lifecycle_nodes=FAIR_NAV2_NODES if args.stack == 'fair_nav2' else None)
    log = open(log_path, 'w', encoding='utf-8')
    command = ['bash', os.path.join(ROOT, 'setup', STACK_SCRIPT[args.stack]),
               'rviz:=false', 'gui:=false',
               f'pose_x:={start[0]}', f'pose_y:={start[1]}', f'pose_yaw:={start[2]}',
               f'initial_x:={start[0]}', f'initial_y:={start[1]}', f'initial_yaw:={start[2]}',
               f'furniture:={args.furniture}']
    if args.world:
        command.append(f'world:={args.world}')
    if args.map_yaml:
        command.append(f'map_yaml:={args.map_yaml}')
    if args.stack in ('ppo', 'fair_ppo', 'fair_nav2') and args.model_id:
        command.append(f'model_id:={args.model_id}')
    proc = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True, env=env)
    obstacle_proc = obstacle_log = None
    rows = []
    distance = None
    result = {'start_map': [start[0], start[1], start[2]], 'goal_map': [goal[0], goal[1]],
              'reached': False, 'reason': 'launch_failed', 'reported_reached': False,
              'sim_seconds': 0.0, 'path_length_m': 0.0, 'path_length_map_m': 0.0,
              'final_distance_m': None, 'safety_interventions': 0,
              'intervention_samples': 0, 'escape_samples': 0, 'goal_hold_samples': 0,
              'tracking_samples': 0, 'stopped_samples': 0, 'goal_republishes': 0,
              'mean_cmd_v': None, 'min_obstacle_distance_m': None, 'contact_samples': 0,
              'straight_line_m': round(math.dist(start[:2], goal), 2),
              'world_to_map_offset_m': None, 'final_distance_world_m': None,
              'spawn_world_offset_m': None, 'spawn_map_offset_m': None,
              'launch_attempts': 1, 'reached_world': False}
    try:
        ready_deadline = time.monotonic() + READY_SECONDS[args.stack]
        while time.monotonic() < ready_deadline:
            node.spin(0.2)
            if node.fresh() and node.have_map and node.map_pose():
                break
            if proc.poll() is not None:
                result['reason'] = 'stack_exited'
                return result
        else:
            result['reason'] = 'stack_not_ready'
            return result
        node.spin(4.0)
        node.reset_pub.publish(Empty())
        node.spin(1.0)
        for _ in range(10):
            if node.fresh():
                break
            node.spin(0.5)
        if node.map_pose() is None:
            result['reason'] = 'map_tf_missing'
            return result
        spawn_world, spawn_map, offset = spawn_state(node, start)
        result['spawn_world_offset_m'] = spawn_world
        result['spawn_map_offset_m'] = spawn_map
        result['world_to_map_offset_m'] = (
            None if offset is None else round(math.hypot(*offset), 3))
        if (spawn_world is not None and spawn_world > args.spawn_tolerance) or \
           (spawn_map is not None and spawn_map > args.spawn_tolerance):
            # The robot is not where this trial claims it started, so the route is a
            # different route and the goal is a different goal.
            result['reason'] = 'spawn_offset'
            return result
        if args.stack in ('nav2', 'fair_nav2'):
            # A goal sent while bt_navigator is still configuring is dropped, and
            # lifecycle_manager can abort bringup on a transient get_state timeout.
            nav_deadline = time.monotonic() + 30.0
            while time.monotonic() < nav_deadline:
                if proc.poll() is not None:
                    result['reason'] = 'stack_exited'
                    return result
                if node.nav2_active():
                    break
                node.spin(0.5)
            else:
                result['reason'] = 'stack_not_ready'
                return result
        if args.obstacle_route:
            obstacle_proc, obstacle_log = start_obstacle(
                args.obstacle_route, args.obstacle_speed, args.obstacle_dwell,
                args.obstacle_cycles, start[2], args.obstacle_model)
        dt = 0.1
        start_wall = time.monotonic()
        start_sim = node.get_clock().now().nanoseconds / 1e9
        origin = node.map_pose() or (start[0], start[1])
        last = node.odom
        last_map = origin
        path = 0.0
        path_map = 0.0
        hold_since = None
        previous_sim = intervention_s = stale_s = 0.0
        previous_reason = ''
        next_retry = args.retry_after
        node.send_goal(*goal)
        first_status = True
        speed_sum = 0.0
        speed_samples = 0
        while True:
            node.spin(dt)
            elapsed_wall = time.monotonic() - start_wall
            elapsed_sim = node.get_clock().now().nanoseconds / 1e9 - start_sim
            delta = elapsed_sim - previous_sim
            if delta < 0:
                result['reason'] = 'clock_reset'
                return result
            if previous_reason in ('braking_sweep', 'braking', 'footprint_overlap', 'clearance',
                                   'no_valid_scan', 'sensor_timeout') or previous_reason.startswith('scan_unknown_'):
                intervention_s += delta
            if previous_reason == 'command_stale':
                stale_s += delta
            previous_reason = node.safety.get('reason') or ''
            previous_sim = elapsed_sim
            if node.odom and last:
                path += math.dist(node.odom, last)
            last = node.odom
            pose = node.map_pose()
            distance = None
            obstacle_distance = None
            if pose:
                path_map += math.dist(pose, last_map)
                last_map = pose
                distance = math.dist(pose, goal)
                if node.obstacle:
                    obstacle_distance = math.dist(pose, node.obstacle)
            nav = node.nav
            status = nav.get('reason', '')
            if status:
                first_status = False
            if status == 'tracking_escape':
                result['escape_samples'] += 1
            elif status == 'goal_hold':
                result['goal_hold_samples'] += 1
            elif status == 'tracking':
                result['tracking_samples'] += 1
            if node.safety.get('reason', 'ok') != 'ok':
                result['intervention_samples'] += 1
            if node.cmd[0] < 0.02:
                result['stopped_samples'] += 1
            speed_sum += node.cmd[0]
            speed_samples += 1
            if obstacle_distance is not None:
                result['min_obstacle_distance_m'] = (
                    obstacle_distance if result['min_obstacle_distance_m'] is None
                    else min(result['min_obstacle_distance_m'], obstacle_distance))
                if obstacle_distance < args.robot_radius + args.obstacle_radius:
                    result['contact_samples'] += 1
            rows.append([
                f'{elapsed_wall:.3f}', f'{elapsed_sim:.3f}',
                '' if not node.odom else f'{node.odom[0]:.3f}',
                '' if not node.odom else f'{node.odom[1]:.3f}',
                str(nav.get('ready', '')).lower(),
                str(nav.get('reached', '')).lower(),
                status,
                '' if nav.get('final_distance') is None else f"{nav['final_distance']:.3f}",
                nav.get('goal_generation', ''),
                str(node.safety.get('estop', '')).lower(),
                node.safety.get('reason', ''),
                f'{node.cmd[0]:.3f}', f'{node.cmd[1]:.3f}',
                f'{node.rl[0]:.3f}', f'{node.rl[1]:.3f}',
                node.plan,
                '' if not pose else f'{pose[0]:.3f}',
                '' if not pose else f'{pose[1]:.3f}',
                '' if distance is None else f'{distance:.3f}',
                '' if node.min_scan is None else f'{node.min_scan:.3f}',
                '' if not node.obstacle else f'{node.obstacle[0]:.3f}',
                '' if not node.obstacle else f'{node.obstacle[1]:.3f}',
                '' if obstacle_distance is None else f'{obstacle_distance:.3f}'])
            if nav.get('reached'):
                result['reported_reached'] = True
            if distance is not None and distance <= args.goal_radius:
                if hold_since is None:
                    hold_since = elapsed_sim
                if elapsed_sim - hold_since >= args.hold_seconds - 1e-8:
                    result.update(reached=True, reason='goal_reached')
                    break
            else:
                hold_since = None
            # Nav2 drops a goal published before bt_navigator is configured, so
            # republish while the robot is still where it started.
            moved = math.dist(pose, origin) if pose else 0.0
            if (elapsed_sim >= next_retry and moved < 0.1 and path < 0.1
                    and result['goal_republishes'] < args.goal_retries):
                next_retry = elapsed_sim + args.retry_after
                result['goal_republishes'] += 1
                node.send_goal(*goal)
            if elapsed_sim > args.sim_timeout or elapsed_wall > args.wall_timeout:
                result['reason'] = 'timeout' if args.stack in ('nav2', 'fair_nav2') or not first_status \
                    else 'no_navigation_status'
                break
            if proc.poll() is not None:
                result['reason'] = 'stack_exited'
                break
        result['safety_sim_s_est'] = round(intervention_s, 3)
        result['stale_sim_s_est'] = round(stale_s, 3)
        result['sim_seconds'] = round(elapsed_sim, 2)
        result['path_length_m'] = round(path, 2)
        result['path_length_map_m'] = round(path_map, 2)
        result['final_distance_m'] = None if distance is None else round(distance, 3)
        result['mean_cmd_v'] = round(speed_sum / speed_samples, 3) if speed_samples else None
        world = []
        for _ in range(3):
            pose = gz_world_pose()
            if pose and offset:
                world.append(math.dist((pose[0] + offset[0], pose[1] + offset[1]), goal))
            node.spin(0.8)
        if world:
            result['final_distance_world_m'] = round(sorted(world)[len(world) // 2], 3)
            result['reached_world'] = sorted(world)[len(world) // 2] <= args.goal_radius
        if result['min_obstacle_distance_m'] is not None:
            result['min_obstacle_distance_m'] = round(result['min_obstacle_distance_m'], 3)
        result['safety_interventions'] = int(node.safety.get('interventions', 0) or 0)
        return result
    finally:
        with open(log_path.replace('.log', '.csv'), 'w', newline='', encoding='utf-8') as handle:
            writer = csv.writer(handle)
            writer.writerow(COLUMNS)
            writer.writerows(rows)
        stop_stack(proc, obstacle_proc)
        node.destroy_node()
        log.close()
        if obstacle_log:
            obstacle_log.close()


def aggregate(results):
    reached = [r for r in results if r['reached']]
    both = [r for r in reached if r['reached_world']]
    offsets = [r['world_to_map_offset_m'] for r in results
               if r['world_to_map_offset_m'] is not None]
    spawn_world = [r['spawn_world_offset_m'] for r in results
                   if r['spawn_world_offset_m'] is not None]
    spawn_map = [r['spawn_map_offset_m'] for r in results
                 if r['spawn_map_offset_m'] is not None]

    def spread(values):
        return (round(sum(values) / len(values), 3), round(max(values), 3)) if values \
            else (None, None)

    mean_spawn_world, max_spawn_world = spread(spawn_world)
    mean_spawn_map, max_spawn_map = spread(spawn_map)
    return {
        'episodes': len(results),
        'reached': len(reached),
        'success_rate': round(len(reached) / len(results), 4) if results else 0.0,
        # The map TF alone can be fooled while AMCL is still converging, so the
        # headline number is the one Gazebo's own pose agrees with.
        'reached_confirmed_in_gazebo': len(both),
        'success_rate_confirmed': round(len(both) / len(results), 4) if results else 0.0,
        'map_only_successes': [r['id'] for r in reached if not r['reached_world']],
        'mean_sim_seconds_confirmed': round(
            sum(r['sim_seconds'] for r in both) / len(both), 3) if both else None,
        'mean_path_odom_m_confirmed': round(
            sum(r['path_length_m'] for r in both) / len(both), 3) if both else None,
        'mean_sim_seconds_reached': round(
            sum(r['sim_seconds'] for r in reached) / len(reached), 2) if reached else None,
        'mean_sim_seconds_all': round(
            sum(r['sim_seconds'] for r in results) / len(results), 2) if results else None,
        'mean_path_length_map_m': round(
            sum(r['path_length_map_m'] for r in reached) / len(reached), 2) if reached else None,
        'mean_path_length_odom_m': round(
            sum(r['path_length_m'] for r in reached) / len(reached), 2) if reached else None,
        'mean_path_efficiency': round(
            sum(r['straight_line_m'] / r['path_length_m'] for r in reached
                if r['path_length_m'] > 0.5) / len(reached), 3) if reached else None,
        'mean_world_to_map_offset_m': round(sum(offsets) / len(offsets), 3) if offsets else None,
        'max_world_to_map_offset_m': round(max(offsets), 3) if offsets else None,
        'mean_spawn_world_offset_m': mean_spawn_world,
        'max_spawn_world_offset_m': max_spawn_world,
        'mean_spawn_map_offset_m': mean_spawn_map,
        'max_spawn_map_offset_m': max_spawn_map,
        # Trials the harness could not place, so they say nothing about the policy.
        'failed_launch': sum(1 for r in results
                             if r['reason'] in RETRY_REASONS
                             or r['reason'] in ('launch_failed', 'map_tf_missing')),
        'retried_episodes': sum(1 for r in results if r.get('launch_attempts', 1) > 1),
        'mean_final_distance_m': round(
            sum(r['final_distance_m'] or 0.0 for r in results) / len(results), 3)
        if results else None,
        'mean_final_distance_world_m': round(
            sum(r['final_distance_world_m'] or 0.0 for r in results) / len(results), 3)
        if results else None,
        'episodes_with_obstacle_data': sum(r['min_obstacle_distance_m'] is not None for r in results),
        'episodes_with_contact': (sum(1 for r in results if r['contact_samples'])
                                  if results and all(r['min_obstacle_distance_m'] is not None
                                                     for r in results) else None),
        'episodes_with_safety_intervention': sum(1 for r in results if r['safety_interventions']),
        'total_safety_interventions': sum(r['safety_interventions'] for r in results),
        'reasons': {reason: sum(1 for r in results if r['reason'] == reason)
                    for reason in sorted({r['reason'] for r in results})},
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--goals', default='0,0;2,3;4.5,-2;-2,2;0,-2.5;-3.5,-2;3.5,3;2.5,-3')
    parser.add_argument('--starts', default='-5.9,-0.5,0.0',
                        help='semicolon separated x,y[,yaw] spawn poses')
    parser.add_argument('--pair', choices=['start_goal', 'zip'], default='start_goal',
                        help='start_goal runs every start against every goal, zip pairs 1:1')
    parser.add_argument('--stack', choices=sorted(STACK_SCRIPT), default='ppo')
    parser.add_argument('--out', default='experiments/ppo_v2/linux_home/goal_sweep')
    parser.add_argument('--sim-timeout', type=float, default=150.0)
    parser.add_argument('--wall-timeout', type=float, default=300.0)
    parser.add_argument('--goal-radius', type=float, default=0.3)
    parser.add_argument('--hold-seconds', type=float, default=1.0)
    parser.add_argument('--retry-after', type=float, default=20.0)
    parser.add_argument('--goal-retries', type=int, default=3)
    parser.add_argument('--launch-retries', type=int, default=1,
                        help='clean restarts allowed when a stack fails to come up')
    parser.add_argument('--spawn-tolerance', type=float, default=0.5,
                        help='reject an episode whose robot is further than this from the asked pose')
    parser.add_argument('--robot-radius', type=float, default=0.226)
    parser.add_argument('--min-distance', type=float, default=0.0,
                        help='drop start/goal pairs closer than this; a 0.5 m hop is not a trial')
    parser.add_argument('--tag', default='develop')
    parser.add_argument('--model-id', default=None)
    parser.add_argument('--world', default='',
                        help='Gazebo world file; empty uses the course robocup_home.world')
    parser.add_argument('--map-yaml', default='',
                        help='Occupancy map yaml; empty uses the course home map')
    parser.add_argument('--furniture', default='true',
                        help='Spawn course furniture (true for home world, false for custom worlds)')
    parser.add_argument('--obstacle-model', default='',
                        help='SDF model file for the moving obstacle; empty uses moving_obstacle')
    parser.add_argument('--obstacle-route', default='',
                        help='semicolon x,y list; the first point is the obstacle spawn pose')
    parser.add_argument('--obstacle-radius', type=float, default=0.18)
    parser.add_argument('--obstacle-speed', type=float, default=0.25)
    parser.add_argument('--obstacle-dwell', type=float, default=2.0)
    parser.add_argument('--obstacle-cycles', type=int, default=2)
    args = parser.parse_args()
    goals = parse_points(args.goals, with_yaw=False)
    starts = parse_points(args.starts, with_yaw=True)
    cases = list(zip(starts, goals)) if args.pair == 'zip' else \
        [(start, goal) for start in starts for goal in goals
         if math.dist(start[:2], goal) >= args.min_distance]
    out = os.path.join(ROOT, args.out)
    os.makedirs(out, exist_ok=True)
    os.makedirs(os.path.join(ROOT, '.tmp'), exist_ok=True)
    rclpy.init()
    results = []
    try:
        for index, (start, goal) in enumerate(cases):
            stem = os.path.join(out, f'ep_{index:02d}_s{start[0]:+.1f}_{start[1]:+.1f}'
                                     f'_g{goal[0]:+.1f}_{goal[1]:+.1f}')
            print(f'[{index + 1}/{len(cases)}] start ({start[0]}, {start[1]}, {start[2]}) '
                  f'-> goal ({goal[0]}, {goal[1]})', flush=True)
            result = run_episode(start, goal, stem + '.log', args)
            while result['reason'] in RETRY_REASONS and \
                    result['launch_attempts'] <= args.launch_retries:
                print(f"   -> restart after {result['reason']} "
                      f"(attempt {result['launch_attempts'] + 1})", flush=True)
                retry = run_episode(start, goal, stem + '.log', args)
                retry['launch_attempts'] = result['launch_attempts'] + 1
                result = retry
            result['id'] = os.path.basename(stem)
            result['csv'] = os.path.relpath(stem + '.csv', ROOT)
            results.append(result)
            print('   ->', json.dumps({key: result[key] for key in
                                       ('reached', 'reached_world', 'reason', 'sim_seconds',
                                        'path_length_map_m', 'path_length_m',
                                        'final_distance_m', 'final_distance_world_m',
                                        'spawn_world_offset_m', 'spawn_map_offset_m',
                                        'world_to_map_offset_m', 'launch_attempts',
                                        'safety_interventions',
                                        'intervention_samples', 'contact_samples',
                                        'goal_republishes')}), flush=True)
            with open(os.path.join(out, 'results.json'), 'w', encoding='utf-8') as handle:
                json.dump({'tag': args.tag, 'stack': args.stack, 'episodes': results},
                          handle, indent=2)
    finally:
        rclpy.shutdown()
    summary = {
        'tag': args.tag,
        'protocol': 'first_goal_sim_hold_v1',
        'lookahead_override_m': os.environ.get('NAV_LOOKAHEAD_M') if args.stack in ('ppo', 'fair_ppo') else None,
        'lookahead_mode': os.environ.get('NAV_LOOKAHEAD_MODE') if args.stack in ('ppo', 'fair_ppo') else None,
        'stack': args.stack,
        'model_id': args.model_id,
        'date': datetime.now(timezone.utc).isoformat(timespec='seconds'),
        'git_commit': subprocess.run(['git', '-C', ROOT, 'rev-parse', '--short', 'HEAD'],
                                     capture_output=True, text=True).stdout.strip() or 'unknown',
        'criteria': {'goal_radius_m': args.goal_radius, 'hold_seconds': args.hold_seconds,
                     'spawn_tolerance_m': args.spawn_tolerance,
                     'launch_retries': args.launch_retries,
                     'source': 'TF map->base_footprint, identical rule for both stacks, '
                               'then re-measured against `gz model -m wpb_home -p`'},
        'obstacle_route': args.obstacle_route or None,
        'obstacle_model': args.obstacle_model or None,
        'world': args.world or None,
        'map_yaml': args.map_yaml or None,
        'furniture': args.furniture,
        'aggregate': aggregate(results),
        'results': results,
    }
    with open(os.path.join(out, 'summary.json'), 'w', encoding='utf-8') as handle:
        json.dump(summary, handle, indent=2)
    print(json.dumps(summary['aggregate'], indent=2))


if __name__ == '__main__':
    main()
