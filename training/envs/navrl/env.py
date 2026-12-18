"""Gymnasium task with geometric collision, A* route and moving local goal."""
import copy
from collections import deque
from pathlib import Path
import json
import math
import numpy as np
import gymnasium as gym
from gymnasium import spaces
from .geometry import raycast, clearance_at, plan_path, integrate
from .observation import make_observation
from .control import scale_action, limit_rate, filter_velocity
from .guidance import choose_local_goal


class IndoorNavEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, cfg, stage=None, safety=None):
        super().__init__()
        self.cfg = copy.deepcopy(cfg)
        if stage:
            self.cfg['environment']['stage'] = stage
        if safety is not None:
            self.cfg['safety']['enabled'] = safety
        n = self.cfg['observation']['size']
        low = np.concatenate([np.zeros(2 * n * n), np.array([-1, -1, 0, -1, 0, -1, 0, -1])]).astype(np.float32)
        high = np.ones_like(low)
        self.observation_space = spaces.Box(low, high, dtype=np.float32)
        self.action_space = spaces.Box(-1, 1, (2,), dtype=np.float32)
        self.layouts, self.layout_names = self._load_layouts()
        self.fixed_rectangles = self.layouts[0] if len(self.layouts) == 1 else None
        self.layout_name = self.layout_names[0] if len(self.layouts) == 1 else None
        self.excluded_endpoints = self._load_excluded_endpoints()
        perturbation = self.cfg['environment'].get('perturbations') or {}
        self.pert_scan_noise = float(perturbation.get('scan_noise_std', 0.0))
        self.pert_scan_delay = int(perturbation.get('scan_delay_steps', 0))
        self.pert_control_delay = int(perturbation.get('control_delay_steps', 0))
        self.pert_loc_std = float(perturbation.get('localization_offset_std', 0.0))
        self.pert_local_delay = int(perturbation.get('local_goal_delay_steps', 0))
        self.pert_initial_yaw_std = float(perturbation.get('initial_yaw_noise_std', 0.0))
        self.estimate_offset = np.zeros(2, dtype=float)

    @staticmethod
    def _resolve_path(path):
        path = Path(path)
        if path.is_absolute() or path.exists():
            return path
        root = Path(__file__).resolve().parents[3]
        return root / path

    def _read_layout(self, path):
        with open(path, encoding='utf-8') as handle:
            data = json.load(handle)
        rows = []
        for item in data['rectangles']:
            x_min, y_min, x_max, y_max = (float(value) for value in item[:4])
            if x_max > x_min and y_max > y_min:
                rows.append([x_min, y_min, x_max, y_max])
        if not rows:
            raise ValueError(f'{path} contains no usable rectangles')
        return np.asarray(rows, dtype=float)

    def _load_layouts(self):
        """Read fixed rectangle layout files, or an empty list for procedural stages.

        Accepts `export_home_layout.py` / `make_custom_maps.py` output:
        `rectangles` rows are [x_min, y_min, x_max, y_max] in the map frame.
        """
        environment = self.cfg['environment']
        paths = []
        if environment.get('layout_files'):
            for item in environment['layout_files']:
                paths.append(item['path'] if isinstance(item, dict) else item)
        elif environment.get('layout_file'):
            paths.append(environment['layout_file'])
        layouts, names = [], []
        for item in paths:
            path = self._resolve_path(item)
            layouts.append(self._read_layout(path))
            names.append(path.stem)
        return layouts, names

    def _load_excluded_endpoints(self):
        path = self.cfg['environment'].get('excluded_endpoints_file')
        if not path:
            return None
        path = self._resolve_path(path)
        data = json.loads(path.read_text(encoding='utf-8'))
        points = data.get('endpoints', data) if isinstance(data, dict) else data
        array = np.asarray(points, dtype=float)
        if array.ndim != 2 or array.shape[1] < 2:
            raise ValueError(f'{path} contains no valid endpoint list')
        return array[:, :2]

    def _task_area(self):
        """Sample start/goal inside the layout instead of the procedural room."""
        if self.fixed_rectangles is None:
            half = self.cfg['environment']['room_half_size'] - self.cfg['robot']['radius'] - 0.3
            return (-half, half, -half, half)
        margin = self.cfg['robot']['radius'] + 0.2
        low = self.fixed_rectangles.min(axis=0)
        high = self.fixed_rectangles.max(axis=0)
        return (float(low[0]) + margin, float(high[0]) - margin,
                float(low[1]) + margin, float(high[1]) - margin)

    def _select_layout(self):
        environment = self.cfg['environment']
        if not self.layouts:
            return None, None, environment['stage']
        fraction = float(environment.get('procedural_fraction', 0.0))
        if fraction > 0.0 and self.np_random.random() < fraction:
            return None, 'doors', 'doors'
        weights = environment.get('layout_weights')
        if weights:
            probabilities = np.asarray(weights, dtype=float)
            probabilities = probabilities / probabilities.sum()
            index = int(self.np_random.choice(len(self.layouts), p=probabilities))
        else:
            index = int(self.np_random.integers(len(self.layouts)))
        return self.layouts[index], self.layout_names[index], self.layout_names[index]

    def _make_layout(self, stage):
        if self.fixed_rectangles is not None:
            self.actual_stage = str(self.layout_name or 'layout')
            return self.fixed_rectangles.copy()
        half = self.cfg['environment']['room_half_size']
        rectangles = [
            [-half - 0.2, -half - 0.2, -half, half + 0.2],
            [half, -half - 0.2, half + 0.2, half + 0.2],
            [-half, -half - 0.2, half, -half],
            [-half, half, half, half + 0.2],
        ]
        if stage == 'mixed':
            choices = ['empty', 'single', 'turn', 'clutter']
            if self.cfg['environment'].get('include_doors_in_mixed', False):
                choices.append('doors')
            stage = self.np_random.choice(choices)
        if stage == 'turn':
            rectangles.append([-0.2, -1.8, 0.2, 0.7])
        elif stage == 'doors':
            environment = self.cfg['environment']
            door_low, door_high = environment.get('door_width_range', [0.75, 1.2])
            corridor_low, corridor_high = environment.get('corridor_width_range', [0.9, 1.5])
            corridor = float(self.np_random.uniform(corridor_low, corridor_high))
            door_one = float(self.np_random.uniform(door_low, door_high))
            door_two = float(self.np_random.uniform(door_low, door_high))
            y_one = float(self.np_random.uniform(-0.6 * half, 0.6 * half))
            y_two = float(self.np_random.uniform(-0.6 * half, 0.6 * half))
            thickness = 0.06
            for wall_x, door_y, door_w in (
                    (-corridor / 2.0, y_one, door_one),
                    (corridor / 2.0, y_two, door_two)):
                rectangles.append([wall_x - thickness, -half, wall_x + thickness, door_y - door_w / 2.0])
                rectangles.append([wall_x - thickness, door_y + door_w / 2.0, wall_x + thickness, half])
        else:
            count = {'empty': 0, 'single': 1, 'clutter': 5}[stage]
            for _ in range(count):
                center = self.np_random.uniform(-1.8, 1.8, 2)
                width = self.np_random.uniform(0.25, 0.65, 2)
                rectangles.append([*(center - width / 2), *(center + width / 2)])
        self.actual_stage = str(stage)
        return np.asarray(rectangles, dtype=float)

    def _excluded(self, point):
        if self.excluded_endpoints is None or len(self.excluded_endpoints) == 0:
            return False
        radius = float(self.cfg['environment'].get('excluded_endpoint_radius', 0.5))
        return bool(np.min(np.linalg.norm(self.excluded_endpoints - np.asarray(point[:2]), axis=1)) < radius)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        environment = self.cfg['environment']
        robot = self.cfg['robot']
        attempts = 400 if self.layouts else 120
        for _ in range(attempts):
            layout, layout_name, stage = self._select_layout()
            self.fixed_rectangles = layout
            self.layout_name = layout_name
            self.actual_stage = str(layout_name or stage)
            self.rectangles = self._make_layout(stage)
            x_lo, x_hi, y_lo, y_hi = self._task_area()
            start = self.np_random.uniform((x_lo, y_lo), (x_hi, y_hi))
            angle = self.np_random.uniform(-np.pi, np.pi)
            distance = self.np_random.uniform(environment['min_goal_distance'],
                                               environment['max_goal_distance'])
            goal = start + distance * np.array([np.cos(angle), np.sin(angle)])
            if not (x_lo <= goal[0] <= x_hi and y_lo <= goal[1] <= y_hi):
                continue
            if self._excluded(start) or self._excluded(goal):
                continue
            if min(clearance_at(start, self.rectangles, robot['radius']),
                   clearance_at(goal, self.rectangles, robot['radius'])) < environment['planner_margin'] + 0.05:
                continue
            path = plan_path(start, goal, self.rectangles, self.cfg)
            if path is not None:
                break
        else:
            raise RuntimeError('Could not generate reachable task; inspect task distances/layout bounds')
        self.goal = goal
        self.path = path
        self.arc = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])
        self.reference_length = float(self.arc[-1])
        yaw = self.np_random.uniform(-math.pi, math.pi)
        if self.pert_initial_yaw_std > 0:
            yaw = (yaw + self.np_random.normal(0.0, self.pert_initial_yaw_std) + math.pi) % (2 * math.pi) - math.pi
        self.pose = np.array([*start, yaw])
        self.velocity = np.zeros(2)
        self.previous_executed = np.zeros(2)
        self.steps = 0
        self.progress = 0.0
        self.path_index = 0
        self.hold = 0.0
        self.trajectory = [self.pose.copy()]
        self.path_length = 0.0
        self.interventions = 0
        self.intervention_steps = 0
        self.intervention_counts = {}
        self.was_intervening = False
        self.requested_distance = 0.0
        self.executed_distance = 0.0
        self.reward_sums = {}
        self.no_progress_time = 0.0
        self.turn_grace_used = 0.0
        self.min_clearance = clearance_at(self.pose, self.rectangles, robot['radius'])
        self.max_steps = max(environment['max_steps'], int(math.ceil(
            (environment['timeout_factor'] * self.reference_length / robot['v_max'] + 15) / robot['dt'])))
        self.estimate_offset = (self.np_random.normal(0.0, self.pert_loc_std, 2)
                                if self.pert_loc_std > 0 else np.zeros(2, dtype=float))
        self.control_queue = deque()
        self.ranges = self._scan()
        self.scan_history = deque([self.ranges.copy() for _ in range(self.pert_scan_delay + 1)],
                                  maxlen=self.pert_scan_delay + 1)
        self.observed_ranges = self.scan_history[0].copy()
        self.local_goal, self.local_goal_index = choose_local_goal(
            self._estimated_pose(), self.path, self.arc, self.path_index, self.rectangles, self.cfg)
        self.local_goal_history = deque([self.local_goal.copy() for _ in range(self.pert_local_delay + 1)],
                                        maxlen=self.pert_local_delay + 1)
        self.observed_local_goal = self.local_goal_history[0].copy()
        self.previous_heading_error = self._heading_error()
        return self._observation(), {'stage': self.actual_stage, 'reference_length': self.reference_length}

    def _scan(self):
        sensor = self.cfg['sensor']
        ranges = raycast(self.pose, self.rectangles, sensor['beams'], sensor['range_min'],
                         sensor['range_max'], sensor['x'], sensor['y'], sensor['yaw'])
        if sensor['noise_std'] or self.pert_scan_noise:
            valid = np.isfinite(ranges)
            if sensor['noise_std']:
                ranges[valid] += self.np_random.normal(0, sensor['noise_std'], np.count_nonzero(valid)).astype(np.float32)
            if self.pert_scan_noise:
                ranges[valid] += self.np_random.normal(0, self.pert_scan_noise, np.count_nonzero(valid)).astype(np.float32)
            ranges[valid] = np.clip(ranges[valid], sensor['range_min'], sensor['range_max'])
        return ranges

    def _estimated_pose(self):
        return np.array([self.pose[0] + self.estimate_offset[0],
                         self.pose[1] + self.estimate_offset[1], self.pose[2]])

    def _heading_error(self):
        estimated = self._estimated_pose()
        delta = self.observed_local_goal - estimated[:2]
        cosine, sine = math.cos(estimated[2]), math.sin(estimated[2])
        local_x = cosine * delta[0] + sine * delta[1]
        local_y = -sine * delta[0] + cosine * delta[1]
        return math.atan2(local_y, local_x)

    def _update_route(self):
        """Bounded nearest-point search prevents jumps at crossing/folded routes."""
        estimated = self._estimated_pose()[:2]
        low = max(0, self.path_index - 4)
        high = min(len(self.path), self.path_index + 35)
        self.path_index = low + int(np.argmin(np.linalg.norm(self.path[low:high] - estimated, axis=1)))
        self.progress = float(self.arc[self.path_index])
        self.local_goal, self.local_goal_index = choose_local_goal(
            self._estimated_pose(), self.path, self.arc, self.path_index, self.rectangles, self.cfg)
        if self.pert_local_delay > 0:
            self.local_goal_history.append(self.local_goal.copy())
            self.observed_local_goal = self.local_goal_history[0].copy()
        else:
            self.observed_local_goal = self.local_goal.copy()

    def _observation(self):
        estimated = self._estimated_pose()
        delta = self.observed_local_goal - estimated[:2]
        cosine, sine = math.cos(estimated[2]), math.sin(estimated[2])
        local = np.array([cosine * delta[0] + sine * delta[1], -sine * delta[0] + cosine * delta[1]])
        return make_observation(self.observed_ranges, local, self.velocity, self.previous_executed, self.cfg)

    def _path_deviation(self):
        if self.path is None or len(self.path) == 0:
            return 0.0
        low = max(0, self.path_index - 5)
        high = min(len(self.path), self.path_index + 60)
        window = self.path[low:high]
        if len(window) == 0:
            return 0.0
        return float(np.min(np.linalg.norm(window - self.pose[:2], axis=1)))

    def _compute_reward(self, delta_progress, clearance, success, collision, old_velocity, intervening):
        """Primary tuning point: every component is exposed in episode summaries."""
        reward = self.cfg['reward']
        terms = {
            'progress': reward['progress'] * delta_progress,
            'time': reward['time'],
            'clearance': reward['clearance'] * max(
                0, (reward['clearance_threshold'] - clearance) / reward['clearance_threshold']),
            'smoothness': reward['smoothness'] * abs(self.velocity[1] - old_velocity[1]),
            'linear_smoothness': reward.get('linear_smoothness', 0.0) * abs(self.velocity[0] - old_velocity[0]),
            'path_deviation': reward.get('path_deviation', 0.0) * self._path_deviation(),
            'intervention': reward.get('intervention', 0.0) * (1.0 if intervening else 0.0),
            'success': reward['success'] if success else 0.0,
            'collision': reward['collision'] if collision else 0.0,
        }
        for key, value in terms.items():
            self.reward_sums[key] = self.reward_sums.get(key, 0.0) + float(value)
        return float(sum(terms.values())), terms

    def step(self, action):
        robot = self.cfg['robot']
        environment = self.cfg['environment']
        policy_action = np.asarray(action, dtype=np.float32).copy()
        raw_action = policy_action.copy()
        if self.pert_control_delay > 0:
            self.control_queue.append(raw_action)
            if len(self.control_queue) > self.pert_control_delay:
                raw_action = self.control_queue.popleft()
            else:
                raw_action = np.array([-1.0, 0.0], dtype=np.float32)
        old_pose = self.pose.copy()
        old_progress = self.progress
        old_velocity = self.velocity.copy()
        target = scale_action(raw_action, self.cfg)
        rate_limited = limit_rate(target, self.velocity, self.cfg)
        self.velocity, intervening, intervention_reason = filter_velocity(
            rate_limited, self.ranges, self.cfg)
        self.interventions += int(intervening and not self.was_intervening)
        self.intervention_steps += int(intervening)
        if intervening:
            self.intervention_counts[intervention_reason] = self.intervention_counts.get(intervention_reason, 0) + 1
        self.was_intervening = intervening
        # Linear speed only: mixing omega into a "distance" made the reported
        # mean speed exceed v_max, which is not a physical forward speed.
        self.requested_distance += abs(rate_limited[0]) * robot['dt']
        self.executed_distance += abs(self.velocity[0]) * robot['dt']
        collision = False
        for _ in range(4):
            self.pose = integrate(self.pose, *self.velocity, robot['dt'] / 4)
            clearance = clearance_at(self.pose, self.rectangles, robot['radius'])
            self.min_clearance = min(self.min_clearance, clearance)
            if clearance <= 0:
                collision = True
                break
        self.previous_executed = self.velocity.copy()
        self.steps += 1
        self.path_length += float(np.linalg.norm(self.pose[:2] - old_pose[:2]))
        self.trajectory.append(self.pose.copy())
        if self.pert_loc_std > 0:
            self.estimate_offset = self.estimate_offset + self.np_random.normal(0.0, self.pert_loc_std * 0.05, 2)
            norm = float(np.linalg.norm(self.estimate_offset))
            limit = 3.0 * self.pert_loc_std
            if norm > limit:
                self.estimate_offset *= limit / norm
        self._update_route()
        delta_progress = self.progress - old_progress
        within = np.linalg.norm(self.goal - self.pose[:2]) <= environment['goal_radius']
        self.hold = self.hold + robot['dt'] if within else 0.0
        success = self.hold >= environment['goal_hold_seconds'] - 1e-8 and not collision

        if delta_progress < environment['progress_epsilon']:
            self.no_progress_time += robot['dt']
        else:
            self.no_progress_time = 0.0
            self.turn_grace_used = 0.0
        heading_error = self._heading_error()
        turning_toward_goal = (
            abs(self.velocity[1]) >= environment['turn_rate_threshold']
            and abs(heading_error) < abs(self.previous_heading_error) - 1e-3
        )
        if self.no_progress_time > 0 and turning_toward_goal:
            self.turn_grace_used = min(
                environment['turn_grace_seconds'], self.turn_grace_used + robot['dt'])
        self.previous_heading_error = heading_error
        stuck = self.no_progress_time >= environment['stuck_seconds'] + self.turn_grace_used
        terminated = bool(collision or success or stuck)
        truncated = bool(self.steps >= self.max_steps and not terminated)
        if collision:
            reason = 'collision'
        elif success:
            reason = 'success'
        elif stuck:
            reason = 'stuck'
        elif truncated:
            reason = 'timeout'
        else:
            reason = ''
        reward, terms = self._compute_reward(
            delta_progress, clearance, success, collision, old_velocity, intervening)
        self.ranges = self._scan()
        if self.pert_scan_delay > 0:
            self.scan_history.append(self.ranges.copy())
            self.observed_ranges = self.scan_history[0].copy()
        else:
            self.observed_ranges = self.ranges.copy()
        info = {
            'reward_terms': terms,
            'success': bool(success),
            'collision': bool(collision),
            'reason': reason,
            'intervening': bool(intervening),
            'intervention_reason': intervention_reason,
            'raw_action': policy_action.tolist(),
            'requested_velocity': rate_limited.tolist(),
            'executed_velocity': self.velocity.tolist(),
        }
        if terminated or truncated:
            duration = self.steps * robot['dt']
            info['summary'] = {
                'success': bool(success),
                'collision': bool(collision),
                'reason': reason,
                'stage': self.actual_stage,
                'steps': self.steps,
                'sim_time': duration,
                'path_length': self.path_length,
                'reference_length': self.reference_length,
                'min_clearance': self.min_clearance,
                'interventions': self.interventions,
                'intervention_duration': self.intervention_steps * robot['dt'],
                'intervention_reasons': dict(self.intervention_counts),
                'mean_requested_speed': self.requested_distance / max(duration, 1e-9),
                'mean_executed_speed': self.executed_distance / max(duration, 1e-9),
                'no_progress_time': self.no_progress_time,
                'turn_grace_used': self.turn_grace_used,
                'scan_delay_steps': self.pert_scan_delay,
                'control_delay_steps': self.pert_control_delay,
                'local_goal_delay_steps': self.pert_local_delay,
                'localization_offset_m': float(np.linalg.norm(self.estimate_offset)),
                **{'reward_' + key: value for key, value in self.reward_sums.items()},
            }
        return self._observation(), reward, terminated, truncated, info
