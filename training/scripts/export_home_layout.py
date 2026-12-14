#!/usr/bin/env python3
"""Convert the Gazebo home world into an axis-aligned rectangle layout.

The training environment only knows randomly placed rectangles, so any claim
about "the real home layout" needs this bridge. It reads three sources:

  * `robocup_home.world`  — the 12 wall links (inline boxes, no includes)
  * `spawn_objects.launch.py` — where each piece of furniture is placed
  * the furniture `.model` files — the collision box inside each model

Furniture is *not* in the world file, so parsing the world alone gives walls
only. Boxes are kept when their z range crosses the lidar plane (about 0.21 m),
which is what the sensor can actually see; objects sitting on a tabletop are
dropped for the same reason the scanned map does not show them.

The result is checked against the course `map.pgm`: the outline of every
rectangle is sampled in the image and a small world-to-map offset is searched,
so a misalignment shows up as a low score instead of passing unnoticed.

Outputs a JSON layout (for the 2D environment) and a PNG overlay (for the
report). Run it on the machine that has the course package.
"""
import argparse
import json
import math
import os
import re
import sys

import numpy as np
import xml.etree.ElementTree as ET

from PIL import Image

DEFAULT_WORLD = os.path.expanduser('~/ros2/ros2_ws/src/wpr_simulation2/worlds/robocup_home.world')
DEFAULT_SPAWN = os.path.expanduser('~/ros2/ros2_ws/src/wpr_simulation2/launch/spawn_objects.launch.py')
DEFAULT_MAP = os.path.expanduser('~/ros2/ros2_ws/src/wpr_simulation2/maps/map.yaml')
LASER_Z = 0.21


def text(element, name, default=None):
    child = element.find(name)
    if child is None or child.text is None:
        return default
    return child.text.strip()


def parse_pose(value):
    """Return (x, y, z, yaw) from a Gazebo 'x y z roll pitch yaw' string."""
    parts = [float(item) for item in (value or '0 0 0 0 0 0').split()]
    parts += [0.0] * (6 - len(parts))
    return parts[0], parts[1], parts[2], parts[5]


def compose(parent, child):
    """Apply a local pose on top of a parent pose in the plane."""
    px, py, pz, pyaw = parent
    cx, cy, cz, cyaw = child
    cosine, sine = math.cos(pyaw), math.sin(pyaw)
    return (px + cosine * cx - sine * cy,
            py + sine * cx + cosine * cy,
            pz + cz,
            pyaw + cyaw)


def footprint(x, y, yaw, size_x, size_y):
    """Axis-aligned bounds of a rotated box (exact for multiples of 90 deg)."""
    corners = []
    for sx in (-size_x / 2.0, size_x / 2.0):
        for sy in (-size_y / 2.0, size_y / 2.0):
            cosine, sine = math.cos(yaw), math.sin(yaw)
            corners.append((x + cosine * sx - sine * sy, y + sine * sx + cosine * sy))
    xs = [corner[0] for corner in corners]
    ys = [corner[1] for corner in corners]
    return min(xs), min(ys), max(xs), max(ys)


def world_rectangles(path):
    root = ET.parse(path).getroot()
    rectangles = []
    for world in root.iter('world'):
        for model in world.findall('model'):
            if model.get('name') == 'ground_plane':
                continue
            model_pose = parse_pose(text(model, 'pose'))
            for link in model.findall('link'):
                link_pose = parse_pose(text(link, 'pose'))
                for collision in link.findall('collision'):
                    box = collision.find('geometry/box')
                    if box is None:
                        continue
                    size = [float(item) for item in text(box, 'size').split()]
                    pose = compose(compose(model_pose, link_pose),
                                   parse_pose(text(collision, 'pose')))
                    rectangles.append({
                        'source': 'world',
                        'name': f"{model.get('name')}/{link.get('name')}",
                        'x': pose[0], 'y': pose[1], 'yaw': pose[3],
                        'z_min': pose[2] - size[2] / 2.0, 'z_max': pose[2] + size[2] / 2.0,
                        'size_x': size[0], 'size_y': size[1]})
    return rectangles


def spawn_entries(path):
    """Extract entity name, model file and pose from the course spawn launch."""
    source = open(path, encoding='utf-8').read()
    entries = []
    for match in re.finditer(r"'models',\s*(?:'([^']+)',\s*)?'([^']+\.model)'", source):
        window = source[match.start():match.start() + 400]
        entity = re.search(r"'-entity',\s*'([^']+)'", window)
        x = re.search(r"'-x',\s*'([^']+)'", window)
        y = re.search(r"'-y',\s*'([^']+)'", window)
        yaw = re.search(r"'-Y',\s*'([^']+)'", window)
        z = re.search(r"'-z',\s*'([^']+)'", window)
        if not (entity and x and y):
            continue
        relative = os.path.join(match.group(1) or '', match.group(2))
        entries.append({'name': entity.group(1), 'model': relative,
                        'x': float(x.group(1)), 'y': float(y.group(1)),
                        'z': float(z.group(1)) if z else 0.0,
                        'yaw': float(yaw.group(1)) if yaw else 0.0})
    return entries


def model_collisions(path):
    """Collision shapes of a course `.model` file, in the model frame."""
    root = ET.parse(path).getroot()
    links = {link.get('name'): link for link in root.findall('link')}
    # A spawned model's root link is the placement frame; child links hang off
    # fixed joints whose origin must be added.
    offsets = {root.find('link').get('name'): (0.0, 0.0, 0.0, 0.0)}
    for joint in root.findall('joint'):
        parent = joint.find('parent')
        child = joint.find('child')
        if parent is None or child is None:
            continue
        origin = joint.find('origin')
        xyz = [float(item) for item in (origin.get('xyz', '0 0 0') if origin is not None
                                        else '0 0 0').split()]
        rpy = [float(item) for item in (origin.get('rpy', '0 0 0') if origin is not None
                                        else '0 0 0').split()]
        base = offsets.get(parent.get('link'), (0.0, 0.0, 0.0, 0.0))
        offsets[child.get('link')] = compose(base, (xyz[0], xyz[1], xyz[2], rpy[2]))
    collisions = []
    for name, link in links.items():
        pose = offsets.get(name, (0.0, 0.0, 0.0, 0.0))
        for collision in link.findall('collision'):
            origin = collision.find('origin')
            xyz = [float(item) for item in (origin.get('xyz', '0 0 0') if origin is not None
                                           else '0 0 0').split()]
            rpy = [float(item) for item in (origin.get('rpy', '0 0 0') if origin is not None
                                           else '0 0 0').split()]
            local = compose(pose, (xyz[0], xyz[1], xyz[2], rpy[2]))
            box = collision.find('geometry/box')
            if box is not None:
                size = [float(item) for item in box.get('size').split()]
                size_x, size_y, height = size[0], size[1], size[2]
            else:
                cylinder = collision.find('geometry/cylinder')
                sphere = collision.find('geometry/sphere')
                if cylinder is not None:
                    radius = float(cylinder.get('radius'))
                    height = float(cylinder.get('length'))
                    size_x = size_y = 2.0 * radius
                elif sphere is not None:
                    radius = float(sphere.get('radius'))
                    size_x = size_y = height = 2.0 * radius
                else:
                    continue
            collisions.append({'x': local[0], 'y': local[1], 'yaw': local[3],
                               'z_centre': local[2], 'height': height,
                               'size_x': size_x, 'size_y': size_y})
    return collisions


def furniture_rectangles(spawn_path, models_dir):
    rectangles = []
    for entry in spawn_entries(spawn_path):
        model_path = os.path.join(models_dir, entry['model'])
        if not os.path.isfile(model_path):
            print(f'warning: no collision file for {entry["name"]} at {model_path}',
                  file=sys.stderr)
            continue
        placement = (entry['x'], entry['y'], 0.0, entry['yaw'])
        for collision in model_collisions(model_path):
            pose = compose(placement, (collision['x'], collision['y'], entry['z'],
                                        collision['yaw']))
            rectangles.append({
                'source': 'furniture',
                'name': f"{entry['name']}/{collision['name'] if 'name' in collision else 'geom'}",
                'x': pose[0], 'y': pose[1], 'yaw': pose[3],
                'z_min': pose[2] + collision['z_centre'] - collision['height'] / 2.0,
                'z_max': pose[2] + collision['z_centre'] + collision['height'] / 2.0,
                'size_x': collision['size_x'], 'size_y': collision['size_y']})
    return rectangles


def read_map(yaml_path):
    values = {}
    for line in open(yaml_path, encoding='utf-8'):
        if ':' in line:
            key, _, value = line.partition(':')
            values[key.strip()] = value.strip()
    image = Image.open(os.path.join(os.path.dirname(yaml_path), values['image']))
    origin = [float(item) for item in re.findall(r'-?\d+(?:\.\d+)?', values['origin'])]
    return image.convert('L'), float(values['resolution']), \
        origin, float(values.get('free_thresh', 0.25)), \
        float(values.get('occupied_thresh', 0.65))


def outline_samples(rectangle, step=0.05):
    x_min, y_min, x_max, y_max = rectangle['bounds']
    points = []
    for x in [x_min, x_max]:
        y = y_min
        while y <= y_max:
            points.append((x, y))
            y += step
    for y in [y_min, y_max]:
        x = x_min
        while x <= x_max:
            points.append((x, y))
            x += step
    return points


def occupied_grid(image, occupied_thresh):
    """Boolean wall grid, with trinary maps storing occupied as near-black."""
    array = np.asarray(image, dtype=np.float32) / 255.0
    return array <= (1.0 - occupied_thresh) + 0.15


def dilate(grid, cells):
    padded = np.pad(grid, cells)
    out = np.zeros_like(padded)
    for dx in range(-cells, cells + 1):
        for dy in range(-cells, cells + 1):
            if dx * dx + dy * dy > cells * cells:
                continue
            out |= np.roll(np.roll(padded, dy, axis=0), dx, axis=1)
    return out[cells:-cells, cells:-cells]


def score_against_map(rectangles, grid, resolution, origin, tolerance=0):
    height, width = grid.shape
    hits = total = 0
    for rectangle in rectangles:
        for x, y in outline_samples(rectangle):
            column = int(round((x - origin[0]) / resolution))
            row = height - 1 - int(round((y - origin[1]) / resolution))
            if not (0 <= column < width and 0 <= row < height):
                continue
            hits += int(grid[row, column])
            total += 1
    return round(hits / total, 4) if total else 0.0


def search_offset(rectangles, image, resolution, origin, occupied_thresh, reach=1.5):
    """Find the world-to-map shift that best aligns outlines with dark cells.

    Two passes: coarse 0.10 m over +-`reach`, then 0.02 m around the winner. The
    strict score drives the search; the reported agreement is measured against a
    dilated wall band because the map walls are a few centimetres thicker than
    the collision boxes, which an exact-cell test would punish for no reason.
    """
    grid = occupied_grid(image, occupied_thresh)
    best = None
    for radius in (reach, 0.14):
        step = 0.10 if radius == reach else 0.02
        centre = (best[1], best[2]) if best else (0.0, 0.0)
        offsets = np.arange(-radius, radius + step / 2, step)
        candidates = []
        for dx in offsets:
            for dy in offsets:
                x, y = centre[0] + dx, centre[1] + dy
                shifted = [{**item, 'bounds': (item['bounds'][0] + x, item['bounds'][1] + y,
                                               item['bounds'][2] + x, item['bounds'][3] + y)}
                           for item in rectangles]
                score = score_against_map(shifted, grid, resolution, origin)
                candidates.append((score, x, y))
        candidates.sort(reverse=True)
        if not candidates or (best and candidates[0][0] <= best[2]):
            continue
        best = candidates[0]
    if best is None:
        best = (0.0, 0.0, 0.0)
    score, dx, dy = best
    shifted = [{**item, 'bounds': (item['bounds'][0] + dx, item['bounds'][1] + dy,
                                   item['bounds'][2] + dx, item['bounds'][3] + dy)}
               for item in rectangles]
    tolerant = score_against_map(shifted, dilate(grid, 3), resolution, origin)
    return dx, dy, score, tolerant


def draw_overlay(rectangles, image, path, offset):
    from PIL import ImageDraw
    canvas = image.convert('RGB')
    draw = ImageDraw.Draw(canvas)
    width, height = canvas.size
    scale = 4
    canvas = canvas.resize((width * scale, height * scale))
    draw = ImageDraw.Draw(canvas)
    resolution = 0.03
    for rectangle in rectangles:
        x_min, y_min, x_max, y_max = rectangle['bounds']
        left = (x_min - offset[0] + 6.0) / resolution * scale
        right = (x_max - offset[0] + 6.0) / resolution * scale
        top = (height - (y_max - offset[1] + 4.03) / resolution) * scale
        bottom = (height - (y_min - offset[1] + 4.03) / resolution) * scale
        colour = (255, 40, 40) if rectangle['source'] == 'world' else (40, 120, 255)
        draw.rectangle([left, top, right, bottom], outline=colour, width=2)
    canvas.save(path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--world', default=DEFAULT_WORLD)
    parser.add_argument('--spawn-launch', default=DEFAULT_SPAWN)
    parser.add_argument('--models-dir',
                        default=os.path.join(os.path.dirname(os.path.dirname(DEFAULT_SPAWN)), 'models'))
    parser.add_argument('--map-yaml', default=DEFAULT_MAP)
    parser.add_argument('--out', default='experiments/home_layout/home_layout.json')
    parser.add_argument('--png', default='experiments/home_layout/home_layout_overlay.png')
    parser.add_argument('--laser-z', type=float, default=LASER_Z)
    parser.add_argument('--laser-band', type=float, default=0.10,
                        help='keep boxes whose z range reaches within this band of the scan plane')
    parser.add_argument('--min-size', type=float, default=0.05)
    args = parser.parse_args()

    items = world_rectangles(args.world) + furniture_rectangles(args.spawn_launch, args.models_dir)
    visible = []
    for item in items:
        if not (item['z_min'] - args.laser_band <= args.laser_z <= item['z_max'] + args.laser_band):
            continue
        bounds = footprint(item['x'], item['y'], item['yaw'], item['size_x'], item['size_y'])
        if bounds[2] - bounds[0] < args.min_size or bounds[3] - bounds[1] < args.min_size:
            continue
        visible.append({**item, 'bounds': bounds})

    image, resolution, origin, _free, occupied = read_map(args.map_yaml)
    offset, dy, score, tolerant_score = search_offset(visible, image, resolution, origin, occupied)
    # The search reports the shift that aligns the world geometry with the
    # scanned map, so bake it in: the exported rectangles are map-frame, which is
    # what the 2D environment and the overlay both consume.
    for item in visible:
        x_min, y_min, x_max, y_max = item['bounds']
        item['bounds'] = (round(x_min + offset, 3), round(y_min + dy, 3),
                          round(x_max + offset, 3), round(y_max + dy, 3))
    layout = {
        'frame': 'map',
        'source_world': os.path.abspath(args.world),
        'source_spawn_launch': os.path.abspath(args.spawn_launch),
        'laser_plane_z': args.laser_z,
        'wall_rectangles': sum(1 for item in visible if item['source'] == 'world'),
        'furniture_rectangles': sum(1 for item in visible if item['source'] == 'furniture'),
        'dropped_out_of_laser_band': len(items) - len(visible),
        'world_to_map_offset': {'x': round(offset, 3), 'y': round(dy, 3)},
        'offset_search_reach_m': 1.5,
        'outline_overlap_with_map_pgm': score,
        'outline_within_9cm_of_map_wall': tolerant_score,
        'rectangles': [[item['bounds'][0], item['bounds'][1], item['bounds'][2], item['bounds'][3]]
                       for item in visible],
        'details': [{k: (round(v, 3) if isinstance(v, float) else v)
                     for k, v in item.items() if k != 'bounds'}
                    | {'bounds': item['bounds']} for item in visible],
        'note': ('Derived from the Gazebo collision geometry, not from a scanned map. '
                 'Rectangles are the lidar-visible footprint of walls plus furniture.'),
    }
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    with open(args.out, 'w', encoding='utf-8') as handle:
        json.dump(layout, handle, indent=2)
    draw_overlay(visible, image, args.png, (0.0, 0.0))
    print(json.dumps({key: layout[key] for key in
                      ('wall_rectangles', 'furniture_rectangles', 'dropped_out_of_laser_band',
                       'world_to_map_offset', 'outline_overlap_with_map_pgm',
                       'outline_within_9cm_of_map_wall')}, indent=2))
    print(f'layout -> {args.out}\noverlay -> {args.png}')


if __name__ == '__main__':
    main()
