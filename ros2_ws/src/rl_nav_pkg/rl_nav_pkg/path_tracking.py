"""ROS-independent path validity, visible carrots, and final-goal settling."""
import math
import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates as sample_distance_field


def map_coordinates(points, origin, yaw):
    points = np.asarray(points) - origin
    c, s = math.cos(yaw), math.sin(yaw)
    return c * points[..., 0] + s * points[..., 1], -s * points[..., 0] + c * points[..., 1]


def cell_indices(x, y, resolution, shape):
    # Rotating a point back into its map must not move an exact cell boundary
    # to the preceding cell through floating-point roundoff. Callers validate
    # physical map bounds before this final roundoff/clipping step.
    cols = np.clip(np.floor(x / resolution + 1e-9).astype(int), 0, shape[1] - 1)
    rows = np.clip(np.floor(y / resolution + 1e-9).astype(int), 0, shape[0] - 1)
    return cols, rows


def chord_is_free(start, end, field, origin, resolution, radius, yaw=0.0):
    count = max(2, int(math.ceil(np.linalg.norm(np.asarray(end) - start) / (resolution / 2))) + 1)
    x, y = map_coordinates(np.linspace(start, end, count), origin, yaw)
    guard = radius + resolution * (math.sqrt(2) / 2 + 0.25)
    boundary = np.minimum.reduce([x, y, field.shape[1] * resolution - x,
                                  field.shape[0] * resolution - y])
    # The supplied home world spawns on the map edge. Permit an inward escape
    # only when overlap never grows and the selected endpoint is fully inside.
    # Occupancy/unknown clearance below is never relaxed.
    required = min(guard, float(boundary[0]))
    if (required <= 0 or np.any(boundary < required - 1e-8)
            or boundary[-1] < guard):
        return False
    cols, rows = cell_indices(x, y, resolution, field.shape)
    return bool(np.all(field[rows, cols] * resolution > guard))


class PathTracker:
    def __init__(self, lookahead=1.2, radius=0.226, margin=0.04, mode='fixed',
                 goal_radius=0.3, hold_seconds=1.0, path_timeout=5.0, lookahead_mode='fixed'):
        if (mode not in ('fixed', 'visible')
                or lookahead_mode not in ('fixed', 'curvature', 'clearance', 'doorway')
                or min(lookahead, radius, goal_radius, hold_seconds, path_timeout) <= 0):
            raise ValueError('Invalid path tracking configuration')
        self.lookahead, self.radius, self.margin = lookahead, radius, margin
        self.mode, self.goal_radius = mode, goal_radius
        self.lookahead_mode = lookahead_mode
        self.hold_seconds, self.path_timeout = hold_seconds, path_timeout
        self.generation, self.index = 0, 0
        self.path = self.received = self.within_since = self.last_sim = None
        self.field = self.origin = self.resolution = None
        self.origin_yaw = 0.0
        self.fresh_path = False

    def clear(self):
        self.generation += 1
        self.path = self.received = self.within_since = None
        self.index = 0

    def set_map(self, grid, origin, resolution, origin_yaw=0.0):
        if resolution <= 0 or not math.isfinite(resolution):
            raise ValueError('Invalid map resolution')
        blocked = (np.asarray(grid) < 0) | (np.asarray(grid) >= 50)
        self.field = distance_transform_edt(~blocked) if np.any(blocked) else np.full(blocked.shape, np.inf)
        self.origin = np.asarray(origin, dtype=float)
        self.resolution, self.origin_yaw = resolution, origin_yaw

    def set_path(self, points, now_steady):
        points = np.asarray(points, dtype=float)
        if points.ndim != 2 or points.shape[1:] != (2,) or len(points) == 0 or not np.all(np.isfinite(points)):
            self.clear()
            return False
        same_goal = self.path is not None and np.linalg.norm(self.path[-1] - points[-1]) <= 0.02
        if not same_goal:
            self.generation += 1
            self.within_since = None
        self.path = points.copy()
        self.arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
        self.index, self.received, self.fresh_path = 0, now_steady, True
        return True

    def invalid_status(self, reason):
        return {'ready': False, 'reached': False, 'reason': reason,
                'goal_generation': self.generation, 'final_distance': None}

    def escape_goal(self, position):
        """A bounded carrot that never moves the mapped footprint closer in.

        Only an existing mapped footprint overlap may use this fallback. The
        robot centre cannot cross occupied/unknown cells or the map boundary.
        Live LaserScan protection remains authoritative in safety_node.
        """
        x0, y0 = map_coordinates(position, self.origin, self.origin_yaw)
        if not (0 < x0 < self.field.shape[1] * self.resolution
                and 0 < y0 < self.field.shape[0] * self.resolution):
            return None
        column, row = cell_indices(x0, y0, self.resolution, self.field.shape)
        guard = self.radius + self.resolution * (math.sqrt(2) / 2 + 0.25)
        # Use the same conservative cell test as ordinary visibility to decide
        # whether recovery is needed; use interpolation only to compare motion.
        if not 0 < self.field[row, column] * self.resolution <= guard:
            return None
        def distances(x, y):
            return sample_distance_field(self.field, [np.atleast_1d(y / self.resolution - 0.5),
                                                      np.atleast_1d(x / self.resolution - 0.5)],
                                         order=1, mode='nearest', prefilter=False) * self.resolution
        clearance = float(distances(x0, y0)[0])
        # Interpolate on the polyline rather than rounding up to the next
        # waypoint: a sparse Nav2 path must not turn 0.4 m into several metres.
        remaining, previous, goal = 0.4, position, None
        for point in self.path[self.index:]:
            length = float(np.linalg.norm(point - previous))
            if length > remaining:
                goal = previous + (point - previous) * (remaining / length)
                break
            remaining -= length
            previous = point
            goal = point
        if goal is None or np.linalg.norm(goal - position) < 1e-6:
            return None
        count = max(2, int(math.ceil(np.linalg.norm(goal - position) / (self.resolution / 2))) + 1)
        x, y = map_coordinates(np.linspace(position, goal, count), self.origin, self.origin_yaw)
        boundary = np.minimum.reduce([x, y, self.field.shape[1] * self.resolution - x,
                                      self.field.shape[0] * self.resolution - y])
        if boundary[0] <= 0 or np.any(boundary < min(guard, boundary[0]) - 1e-8):
            return None
        cols, rows = cell_indices(x, y, self.resolution, self.field.shape)
        if np.any(self.field[rows, cols] <= 0) or np.any(distances(x, y) < clearance - 1e-8):
            return None
        return goal.copy()

    def _map_clearance(self, point):
        if self.field is None:
            return None
        x, y = map_coordinates(np.asarray(point, dtype=float), self.origin, self.origin_yaw)
        if not (0 < x < self.field.shape[1] * self.resolution
                and 0 < y < self.field.shape[0] * self.resolution):
            return 0.0
        value = sample_distance_field(
            self.field,
            [np.atleast_1d(y / self.resolution - 0.5), np.atleast_1d(x / self.resolution - 0.5)],
            order=1, mode='nearest', prefilter=False)
        return float(value[0] * self.resolution)

    def _far_for(self, index, lookahead):
        target = min(float(self.arc[-1]), float(self.arc[index]) + lookahead)
        far = min(len(self.path) - 1, int(np.searchsorted(self.arc, target)))
        return max(far, min(index + 1, len(self.path) - 1))

    def _effective_lookahead(self, index, far):
        base = float(self.lookahead)
        if self.lookahead_mode == 'fixed':
            return base, far
        effective = base
        if self.lookahead_mode == 'curvature':
            if far > index + 1:
                p0 = self.path[index]
                p1 = self.path[min(index + 2, len(self.path) - 1)]
                p2 = self.path[far]
                p_prev = self.path[max(index, far - 2)]
                tangent0 = p1 - p0
                tangent1 = p2 - p_prev
                if np.linalg.norm(tangent0) > 1e-6 and np.linalg.norm(tangent1) > 1e-6:
                    angle = abs((math.atan2(tangent1[1], tangent1[0])
                                 - math.atan2(tangent0[1], tangent0[0]) + math.pi) % (2 * math.pi) - math.pi)
                    span = max(float(self.arc[far] - self.arc[index]), 1e-3)
                    kappa = angle / span
                    effective = min(base, max(0.6, base / (1.0 + 1.5 * kappa)))
        elif self.lookahead_mode in ('clearance', 'doorway'):
            if self.field is not None and far > index:
                step = max(1, (far - index) // 10)
                samples = [self._map_clearance(self.path[j])
                           for j in range(index, far + 1, step)]
                samples = [value for value in samples if value is not None]
                if samples:
                    min_clear = min(samples)
                    effective = 0.6 if min_clear < 0.40 else (0.8 if min_clear < 0.55 else base)
                    effective = min(base, max(0.6, effective))
        effective = max(0.6, min(base, effective))
        return effective, self._far_for(index, effective)

    def _doorway_center(self, position, goal, guard):
        if self.field is None or self.lookahead_mode != 'doorway':
            return goal
        base_clear = self._map_clearance(goal)
        if base_clear is None or base_clear >= 0.55:
            return goal
        i0 = max(0, self.index - 1)
        i1 = min(len(self.path) - 1, self.index + 2)
        tangent = self.path[i1] - self.path[i0]
        length = float(np.linalg.norm(tangent))
        if length < 1e-6:
            return goal
        perpendicular = np.array([-tangent[1], tangent[0]]) / length
        best, best_clear = goal, base_clear
        for offset in (0.05, -0.05, 0.10, -0.10, 0.15, -0.15):
            candidate = goal + perpendicular * offset
            clearance = self._map_clearance(candidate)
            if clearance is None or clearance <= best_clear + 1e-4:
                continue
            if chord_is_free(position, candidate, self.field, self.origin, self.resolution,
                             guard, self.origin_yaw):
                best, best_clear = candidate, clearance
        return best

    def update(self, position, now_sim, now_steady):
        if self.last_sim is not None and now_sim < self.last_sim - 0.5:
            self.clear()
            self.last_sim = now_sim
            return None, self.invalid_status('clock_reset')
        self.last_sim = now_sim
        if self.path is None:
            return None, self.invalid_status('no_path')
        if self.received is None or now_steady - self.received > self.path_timeout:
            self.within_since = None
            return None, self.invalid_status('path_stale')
        position = np.asarray(position, dtype=float)
        if position.shape != (2,) or not np.all(np.isfinite(position)):
            return None, self.invalid_status('invalid_pose')
        distance = float(np.linalg.norm(self.path[-1] - position))
        status = {'ready': True, 'reached': False, 'reason': 'tracking',
                  'goal_generation': self.generation, 'final_distance': distance}
        if distance <= self.goal_radius:
            if self.within_since is None:
                self.within_since = now_sim
            reached = now_sim - self.within_since >= self.hold_seconds - 1e-8
            status.update(ready=False, reached=reached, reason='goal_reached' if reached else 'goal_hold',
                          within_for=max(0.0, now_sim - self.within_since))
            return self.path[-1].copy(), status
        self.within_since = None
        lo = 0 if self.fresh_path else max(0, self.index - 4)
        hi = len(self.path) if self.fresh_path else min(len(self.path), self.index + 50)
        self.index = lo + int(np.argmin(np.linalg.norm(self.path[lo:hi] - position, axis=1)))
        self.fresh_path = False
        target = min(float(self.arc[-1]), float(self.arc[self.index]) + self.lookahead)
        far = min(len(self.path) - 1, int(np.searchsorted(self.arc, target)))
        effective, far = self._effective_lookahead(self.index, far)
        status['lookahead'] = round(float(effective), 3)
        status['lookahead_mode'] = self.lookahead_mode
        if self.mode == 'fixed':
            goal = self.path[far].copy()
            if self.lookahead_mode == 'doorway':
                goal = self._doorway_center(position, goal, self.radius + self.margin)
            return goal, status
        if self.field is None:
            return None, self.invalid_status('no_map')
        # A stop can leave the footprint inside the visibility margin; retry
        # with the bare radius so the robot can leave such a pose without
        # relaxing the obstacle clearance of the selected path point.
        for guard in (self.radius + self.margin, self.radius):
            for j in range(far, self.index, -2):
                if chord_is_free(position, self.path[j], self.field, self.origin, self.resolution,
                                 guard, self.origin_yaw):
                    goal = self.path[j].copy()
                    if self.lookahead_mode == 'doorway':
                        goal = self._doorway_center(position, goal, guard)
                    return goal, status
            j = min(self.index + 1, len(self.path) - 1)
            if chord_is_free(position, self.path[j], self.field, self.origin, self.resolution,
                             guard, self.origin_yaw):
                goal = self.path[j].copy()
                if self.lookahead_mode == 'doorway':
                    goal = self._doorway_center(position, goal, guard)
                return goal, status
        # AMCL drift can leave the mapped footprint touching an obstacle, so
        # every chord fails at the start cell. Escape along the planner's path
        # with a short carrot; full visibility returns once a chord is clear.
        # A clear pose that merely has no visible chord stays stopped.
        goal = self.escape_goal(position)
        if goal is not None:
            return goal, dict(status, reason='tracking_escape')
        return None, self.invalid_status('no_visible_carrot')


class GoalEpoch:
    def __init__(self):
        self.current = 0

    def replace(self):
        self.current += 1
        return self.current

    def accepts(self, epoch):
        return epoch == self.current
