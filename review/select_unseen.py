#!/usr/bin/env python3
"""Freeze the unseen Gazebo start/goal list after map+footprint connectivity checks.

Run from the repository root. The selected pairs are disjoint from the original
32 review pairs and are checked with a 0.30 m clearance grid (robot radius 0.226
plus margin). The manifest is written before any Gazebo episode is launched.
"""
import argparse
import collections
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt

ROOT = Path(__file__).resolve().parents[1]
MAPS = {
    'home': ('/home/qiqi/ros2/install/wpr_simulation2/share/wpr_simulation2/maps/map.yaml',
             'experiments/ppo_v2/linux_home/multi_4x6_ppo/summary.json'),
    'rooms_narrow': ('maps/custom/rooms_narrow.yaml',
                     'experiments/multi_map/rooms_narrow_5x_ppo/summary.json'),
    'clutter_open': ('maps/custom/clutter_open.yaml',
                     'experiments/multi_map/clutter_open_5x_ppo/summary.json'),
}
PAIRS = {
    'home': [
        ((-4.30, -1.38, 0.0), (0.50, -0.90)),
        ((-0.23, 2.94, 0.0), (-3.83, 1.02)),
        ((-0.95, -1.38, 0.0), (-4.30, 1.98)),
        ((0.50, 3.42, 0.0), (-4.30, -1.86)),
    ],
    'rooms_narrow': [
        ((-4.28, 0.83, 0.0), (1.96, -1.81)),
        ((-2.59, -1.33, 0.0), (1.38, 1.23)),
        ((-3.31, -0.38, 0.0), (1.72, 2.26)),
        ((0.76, 1.79, 0.0), (4.68, 0.78)),
    ],
    'clutter_open': [
        ((4.43, 1.23, 0.0), (2.03, -1.77)),
        ((-3.77, 3.46, 0.0), (-1.61, -1.81)),
        ((-2.92, -2.52, 0.0), (-2.81, 3.46)),
        ((-1.38, -0.13, 0.0), (4.43, -2.07)),
    ],
}
CLEARANCE_M = 0.30


def home_furniture_rectangles():
    """Collision footprints of all furniture spawned by spawn_objects.launch.py.

    map.pgm marks some home furniture as free, so the unseen pre-check must
    include the actual Gazebo furniture rectangles. The layout file supplies
    walls, bed, sofa, bookshelf and tea-table legs; the table/chair/cupboard
    boxes below come from their collision boxes and spawn poses.
    """
    layout = json.loads((ROOT / 'experiments/home_layout/home_layout.json').read_text(encoding='utf-8'))
    rects = [list(r) for r in layout['rectangles']]
    def box(cx, cy, hx, hy):
        return [cx - hx, cy - hy, cx + hx, cy + hy]
    # table.model: collision box 0.50 x 1.20, spawned with yaw 1.57.
    for cx, cy in [(-3.5, 3.7), (1.5, 1.5), (1.5, 2.0), (2.7, 1.5), (2.7, 2.0)]:
        rects.append(box(cx, cy, 0.60, 0.25))
    # chair.model: collision box 0.48 x 0.45, spawned with yaw +/-1.57.
    for cx, cy in [(1.5, 1.2), (1.5, 2.3), (2.7, 1.2), (2.7, 2.3)]:
        rects.append(box(cx, cy, 0.25, 0.25))
    # cupboard.model: collision box 0.35 x 0.50, spawned with yaw +/-1.57.
    for cx, cy in [(-2.0, 0.7), (-1.3, 3.7)]:
        rects.append(box(cx, cy, 0.25, 0.18))
    # tea_table.model top is 0.70 x 1.40 at spawn (-2.1, -2.2), yaw 1.57.
    rects.append(box(-2.1, -2.2, 0.70, 0.35))
    return rects


def load_map(yaml_path, extra_rects=()):
    yaml_path = Path(yaml_path)
    meta = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
    image = np.asarray(Image.open(yaml_path.parent / meta['image']))
    # PGM row 0 is the top of the map (maximum y); ROS map origin is lower-left.
    image = np.flipud(image)
    free = image >= 250
    resolution = float(meta['resolution'])
    origin = [float(v) for v in meta['origin'][:2]]
    clearance = distance_transform_edt(free) * resolution
    if extra_rects:
        xs = origin[0] + (np.arange(image.shape[1]) + 0.5) * resolution
        ys = origin[1] + (np.arange(image.shape[0]) + 0.5) * resolution
        xgrid, ygrid = np.meshgrid(xs, ys)
        rect_distance = np.full(image.shape, 1e9)
        for x0, y0, x1, y1 in extra_rects:
            dx = np.maximum(np.maximum(x0 - xgrid, 0.0), xgrid - x1)
            dy = np.maximum(np.maximum(y0 - ygrid, 0.0), ygrid - y1)
            rect_distance = np.minimum(rect_distance, np.hypot(dx, dy))
        clearance = np.minimum(clearance, rect_distance)
    return free, clearance, resolution, origin


def cell(x, y, resolution, origin, shape):
    c = int(math.floor((x - origin[0]) / resolution))
    r = int(math.floor((y - origin[1]) / resolution))
    if not (0 <= r < shape[0] and 0 <= c < shape[1]):
        return None
    return r, c


def point_clearance(point, free, clearance, resolution, origin):
    rc = cell(point[0], point[1], resolution, origin, free.shape)
    if rc is None or not free[rc]:
        return 0.0
    return float(clearance[rc])


def shortest_path(start, goal, free, clearance, resolution, origin, minimum):
    sr = cell(start[0], start[1], resolution, origin, free.shape)
    gr = cell(goal[0], goal[1], resolution, origin, free.shape)
    if sr is None or gr is None:
        return None
    if clearance[sr] < minimum or clearance[gr] < minimum:
        return None
    queue = collections.deque([(sr, 0.0)])
    seen = {sr}
    height, width = free.shape
    while queue:
        (r, c), distance = queue.popleft()
        if (r, c) == gr:
            return distance
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nr, nc = r + dr, c + dc
            if (0 <= nr < height and 0 <= nc < width and (nr, nc) not in seen
                    and free[nr, nc] and clearance[nr, nc] >= minimum):
                seen.add((nr, nc))
                queue.append(((nr, nc), distance + resolution))
    return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', default='review/unseen_pairs.json')
    args = parser.parse_args()
    manifest = {'schema': 'unseen_gazebo_pairs_v1', 'clearance_m': CLEARANCE_M,
                'maps': {}}
    total = 0
    for name, pairs in PAIRS.items():
        yaml_path, reference = MAPS[name]
        extra = home_furniture_rectangles() if name == 'home' else ()
        free, clearance, resolution, origin = load_map(yaml_path, extra)
        existing = json.loads((ROOT / reference).read_text(encoding='utf-8'))['results']
        existing_points = [(r['start_map'][0], r['start_map'][1]) for r in existing]
        existing_points += [(r['goal_map'][0], r['goal_map'][1]) for r in existing]
        entries = []
        for index, (start, goal) in enumerate(pairs):
            sc = point_clearance(start, free, clearance, resolution, origin)
            gc = point_clearance(goal, free, clearance, resolution, origin)
            path = shortest_path(start, goal, free, clearance, resolution, origin, CLEARANCE_M)
            if sc < CLEARANCE_M or gc < CLEARANCE_M or path is None:
                raise SystemExit(f'Pair failed connectivity: {name} {index} '
                                 f'start_clr={sc:.3f} goal_clr={gc:.3f} path={path}')
            if min(math.dist(start[:2], p) for p in existing_points) < 0.65 or \
               min(math.dist(goal, p) for p in existing_points) < 0.65:
                raise SystemExit(f'Pair overlaps an existing endpoint: {name} {index}')
            entries.append({
                'id': f'{name}_{index:02d}',
                'map': name,
                'start_map': list(start),
                'goal_map': list(goal),
                'straight_line_m': round(math.dist(start[:2], goal), 3),
                'path_grid_m': round(path, 3),
                'start_clearance_m': round(sc, 3),
                'goal_clearance_m': round(gc, 3),
            })
            total += 1
        manifest['maps'][name] = {
            'map_yaml': str((ROOT / yaml_path).resolve()) if not Path(yaml_path).is_absolute() else yaml_path,
            'pairs': entries,
        }
    manifest['total_pairs'] = total
    payload = json.dumps(manifest, indent=2, ensure_ascii=False).encode('utf-8')
    manifest['sha256'] = hashlib.sha256(payload).hexdigest()
    out = ROOT / args.out
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
    print(f'wrote {out} ({total} pairs, sha256={manifest["sha256"]})')
    for name, data in manifest['maps'].items():
        for e in data['pairs']:
            print(f"  {e['id']}: {e['start_map'][:2]} -> {e['goal_map']} "
                  f"straight={e['straight_line_m']} path={e['path_grid_m']} "
                  f"clr={e['start_clearance_m']}/{e['goal_clearance_m']}")


if __name__ == '__main__':
    main()
