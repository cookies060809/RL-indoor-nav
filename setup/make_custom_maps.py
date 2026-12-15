#!/usr/bin/env python3
"""Generate custom Gazebo worlds and matching occupancy maps for multi-map tests.

The map frame equals the Gazebo world frame for every generated map, so the
evaluator's spawn check can verify the robot is exactly where the map says.
Each map is defined by axis-aligned rectangles: outer walls plus internal walls
and furniture. The same rectangles are written into:

  * ros2_ws/src/project_bringup/worlds/<name>.world  (static box collisions)
  * maps/custom/<name>.pgm + <name>.yaml             (0.03 m trinary map)
  * maps/custom/<name>_layout.json                   (rectangle list for 2D tools)
"""
import argparse
import json
import math
import os
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
RES = 0.03
MARGIN = 0.35
WALL_T = 0.12
WALL_H = 1.0
FURNITURE_H = 0.8

MAPS = {
    'rooms_narrow': {
        'bounds': (-5.5, -4.0, 5.5, 4.0),
        'walls': [
            (-5.5 - WALL_T, -4.0 - WALL_T, -5.5, 4.0 + WALL_T),   # outer left
            (5.5, -4.0 - WALL_T, 5.5 + WALL_T, 4.0 + WALL_T),     # outer right
            (-5.5 - WALL_T, -4.0 - WALL_T, 5.5 + WALL_T, -4.0),   # outer bottom
            (-5.5 - WALL_T, 4.0, 5.5 + WALL_T, 4.0 + WALL_T),     # outer top
            # Vertical wall x=-1 with 1.20 m door at y 0.55..1.75
            (-1.06, -4.0, -0.94, 0.55),
            (-1.06, 1.75, -0.94, 4.0),
            # Horizontal wall y=0 with 1.20 m door at x 1.20..2.40
            (-0.94, -0.06, 1.20, 0.06),
            (2.40, -0.06, 5.50, 0.06),
            # Vertical wall x=2.5 (top) with 1.20 m door y 1.60..2.80
            (2.44, 0.06, 2.56, 1.60),
            (2.44, 2.80, 2.56, 4.00),
            # Vertical wall x=2.5 (bottom) with 1.20 m door y -3.00..-1.80
            (2.44, -4.00, 2.56, -3.00),
            (2.44, -1.80, 2.56, -0.06),
        ],
        'furniture': [
            (-4.80, 1.60, -3.40, 2.30),   # sofa, left room
            (-4.60, -2.60, -3.80, -1.80), # table, left room
            (-2.20, 2.80, -1.40, 3.50),   # cabinet, left room
            (-0.40, -3.40, 0.40, -2.60),  # box, bottom-middle room
            (0.20, 2.60, 1.20, 3.40),     # table, top-middle room
            (0.00, 0.80, 0.80, 1.40),     # box, top-middle room
            (3.20, 0.60, 4.20, 1.20),     # box, top-right room
            (4.20, 2.80, 5.30, 3.80),     # bed, top-right room
            (3.60, -3.40, 5.00, -2.40),   # bed, bottom-right room
            (4.60, -1.50, 5.30, -0.80),   # box, bottom-right room
        ],
        'pairs': [
            ((-4.5, -0.5, 0.0), (4.0, 2.0)),
            ((-3.0, -3.4, 0.0), (1.5, -3.0)),
            ((0.0, 2.0, 0.0), (4.5, 1.8)),
            ((-2.0, 1.15, 0.0), (4.0, -1.5)),
            ((1.5, -1.0, 0.0), (-4.5, -0.5)),
        ],
    },
    'clutter_open': {
        'bounds': (-5.0, -4.0, 5.0, 4.0),
        'walls': [
            (-5.0 - WALL_T, -4.0 - WALL_T, -5.0, 4.0 + WALL_T),
            (5.0, -4.0 - WALL_T, 5.0 + WALL_T, 4.0 + WALL_T),
            (-5.0 - WALL_T, -4.0 - WALL_T, 5.0 + WALL_T, -4.0),
            (-5.0 - WALL_T, 4.0, 5.0 + WALL_T, 4.0 + WALL_T),
        ],
        'furniture': [
            (-4.20, -2.70, -3.40, -1.90),
            (-2.40, -3.10, -1.60, -2.30),
            (-4.30, 0.20, -3.50, 1.00),
            (-2.70, -0.80, -1.90, 0.00),
            (-0.70, -2.90, 0.10, -2.10),
            (-1.30, 0.80, -0.50, 1.60),
            (0.30, -1.40, 1.10, -0.60),
            (0.50, 1.80, 1.30, 2.60),
            (1.70, -3.10, 2.50, -2.30),
            (1.70, -0.10, 2.50, 0.70),
            (2.80, -1.60, 3.60, -0.80),
            (3.20, 1.50, 4.00, 2.30),
            (3.90, -3.40, 4.70, -2.60),
            (4.30, 3.10, 4.90, 3.80),
        ],
        'pairs': [
            ((-4.4, -0.5, 0.0), (4.4, -1.0)),
            ((-4.4, 2.8, 0.0), (3.2, -3.4)),
            ((-3.5, -3.55, 0.0), (3.5, 3.4)),
            ((-4.4, -3.55, 0.0), (2.9, 3.4)),
            ((4.2, 0.4, 0.0), (-4.2, -1.2)),
        ],
    }
}

def clearance(x, y, rects):
    best = 1e9
    for x0, y0, x1, y1 in rects:
        dx = max(x0 - x, 0.0, x - x1)
        dy = max(y0 - y, 0.0, y - y1)
        best = min(best, math.hypot(dx, dy))
    return best


def box_pose(rect, height):
    x0, y0, x1, y1 = rect
    return ((x0 + x1) / 2, (y0 + y1) / 2, height / 2, x1 - x0, y1 - y0)


def write_world(path, rects, heights):
    lines = [
        "<?xml version='1.0'?>",
        "<sdf version='1.6'>",
        "  <world name='default'>",
        "    <light name='sun' type='directional'>",
        "      <cast_shadows>1</cast_shadows>",
        "      <pose frame=''>0 0 10 0 0 0</pose>",
        "      <diffuse>0.8 0.8 0.8 1</diffuse>",
        "      <specular>0.1 0.1 0.1 1</specular>",
        "      <direction>-0.5 0.5 -1</direction>",
        "    </light>",
        "    <model name='ground_plane'>",
        "      <static>1</static>",
        "      <link name='link'>",
        "        <collision name='collision'>",
        "          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>",
        "        </collision>",
        "        <visual name='visual'>",
        "          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>",
        "          <material><script><uri>file://media/materials/scripts/gazebo.material</uri>"
        "<name>Gazebo/Grey</name></script></material>",
        "        </visual>",
        "      </link>",
        "    </model>",
        "    <model name='layout'>",
        "      <static>true</static>",
    ]
    for index, (rect, height) in enumerate(zip(rects, heights)):
        cx, cy, cz, sx, sy = box_pose(rect, height)
        color = "0.75 0.75 0.72 1" if height >= WALL_H else "0.55 0.40 0.25 1"
        lines.extend([
            f"      <link name='box_{index}'>",
            f"        <pose frame=''>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>",
            "        <collision name='collision'>",
            f"          <geometry><box><size>{sx:.4f} {sy:.4f} {height:.4f}</size></box></geometry>",
            "        </collision>",
            "        <visual name='visual'>",
            f"          <geometry><box><size>{sx:.4f} {sy:.4f} {height:.4f}</size></box></geometry>",
            f"          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>",
            "        </visual>",
            "      </link>",
        ])
    lines.extend([
        "    </model>",
        "    <physics name='default_physics' default='0' type='ode'>",
        "      <max_step_size>0.001</max_step_size>",
        "      <real_time_factor>1</real_time_factor>",
        "      <real_time_update_rate>1000</real_time_update_rate>",
        "    </physics>",
        "  </world>",
        "</sdf>",
        "",
    ])
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text("\n".join(lines), encoding='utf-8')


def write_map(name, bounds, rects, out_dir):
    xmin, ymin, xmax, ymax = bounds
    x0, y0 = xmin - WALL_T - MARGIN, ymin - WALL_T - MARGIN
    x1, y1 = xmax + WALL_T + MARGIN, ymax + WALL_T + MARGIN
    width = int(math.ceil((x1 - x0) / RES))
    height = int(math.ceil((y1 - y0) / RES))
    image = np.full((height, width), 205, dtype=np.uint8)
    xs = x0 + (np.arange(width) + 0.5) * RES
    ys = y1 - (np.arange(height) + 0.5) * RES
    X, Y = np.meshgrid(xs, ys)
    inside = (X >= xmin) & (X <= xmax) & (Y >= ymin) & (Y <= ymax)
    image[inside] = 254
    for rx0, ry0, rx1, ry1 in rects:
        occupied = (X >= rx0) & (X <= rx1) & (Y >= ry0) & (Y <= ry1)
        image[occupied] = 0
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    Image.fromarray(image, mode='L').save(out_dir / f'{name}.pgm')
    yaml_text = "\n".join([
        f'image: {name}.pgm',
        'mode: trinary',
        f'resolution: {RES}',
        f'origin: [{x0:.4f}, {y0:.4f}, 0.0]',
        'negate: 0',
        'occupied_thresh: 0.65',
        'free_thresh: 0.196',
        '',
    ])
    (out_dir / f'{name}.yaml').write_text(yaml_text, encoding='utf-8')


def grid_reachable(bounds, rects, start, goal, radius=0.30, step=0.05):
    xmin, ymin, xmax, ymax = bounds
    nx = int((xmax - xmin) / step) + 1
    ny = int((ymax - ymin) / step) + 1
    free = np.zeros((nx, ny), dtype=bool)
    for i in range(nx):
        for j in range(ny):
            x = xmin + i * step
            y = ymin + j * step
            free[i, j] = clearance(x, y, rects) >= radius
    def cell(p):
        return (int(round((p[0] - xmin) / step)), int(round((p[1] - ymin) / step)))
    s, g = cell(start), cell(goal)
    if not (0 <= s[0] < nx and 0 <= s[1] < ny and 0 <= g[0] < nx and 0 <= g[1] < ny):
        return False, None
    if not free[s] or not free[g]:
        return False, (bool(free[s]), bool(free[g]))
    from collections import deque
    queue = deque([s])
    seen = {s}
    while queue:
        cur = queue.popleft()
        if cur == g:
            return True, None
        for di, dj in ((1,0),(-1,0),(0,1),(0,-1)):
            nxt = (cur[0] + di, cur[1] + dj)
            if 0 <= nxt[0] < nx and 0 <= nxt[1] < ny and free[nxt] and nxt not in seen:
                seen.add(nxt)
                queue.append(nxt)
    return False, 'disconnected'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    world_dir = ROOT / 'ros2_ws' / 'src' / 'project_bringup' / 'worlds'
    map_dir = ROOT / 'maps' / 'custom'
    for name, spec in MAPS.items():
        rects = list(spec['walls']) + list(spec['furniture'])
        heights = [WALL_H] * len(spec['walls']) + [FURNITURE_H] * len(spec['furniture'])
        write_world(world_dir / f'{name}.world', rects, heights)
        write_map(name, spec['bounds'], rects, map_dir)
        layout = {
            'frame': 'map',
            'source_world': str((world_dir / f'{name}.world').relative_to(ROOT)),
            'resolution': RES,
            'rectangles': [list(r) for r in rects],
            'wall_rectangles': len(spec['walls']),
            'furniture_rectangles': len(spec['furniture']),
        }
        (map_dir / f'{name}_layout.json').write_text(
            json.dumps(layout, indent=2), encoding='utf-8')
        print(f'== {name}: {len(rects)} rectangles -> {world_dir / (name + ".world")}')
        if args.check:
            for start, goal in spec['pairs']:
                cs = clearance(start[0], start[1], rects) - 0.226
                cg = clearance(goal[0], goal[1], rects) - 0.226
                ok, why = grid_reachable(spec['bounds'], rects, start, goal)
                print(f'  {start[:2]} -> {goal}: start_clear={cs:.2f} goal_clear={cg:.2f} '
                      f'reachable={ok} {why or ""}')


if __name__ == '__main__':
    main()
