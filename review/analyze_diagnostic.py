#!/usr/bin/env python3
"""Summarise one review/diagnose_episode.py output directory."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MAP = '/home/qiqi/ros2/install/wpr_simulation2/share/wpr_simulation2/maps/map.yaml'


def load_clearance(yaml_path):
    yaml_path = Path(yaml_path)
    meta = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
    image = np.asarray(Image.open(yaml_path.parent / meta['image']))
    # PGM row 0 is the top of the map (maximum y); origin is lower-left.
    image = np.flipud(image)
    free = image >= 250
    clearance = distance_transform_edt(free) * float(meta['resolution'])
    return clearance, float(meta['resolution']), [float(v) for v in meta['origin'][:2]]


def clearance_at(point, clearance, resolution, origin):
    c = int(math.floor((point[0] - origin[0]) / resolution))
    r = int(math.floor((point[1] - origin[1]) / resolution))
    if not (0 <= r < clearance.shape[0] and 0 <= c < clearance.shape[1]):
        return 0.0
    return float(clearance[r, c])


def fnum(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory')
    parser.add_argument('--map-yaml', default=DEFAULT_MAP)
    args = parser.parse_args()
    directory = Path(args.directory)
    summary = json.loads((directory / 'summary.json').read_text(encoding='utf-8'))
    publishers = json.loads((directory / 'publishers.json').read_text(encoding='utf-8'))
    paths = json.loads((directory / 'paths.json').read_text(encoding='utf-8'))
    rows = list(csv.DictReader((directory / 'diagnostic.csv').open(encoding='utf-8')))
    clearance, resolution, origin = load_clearance(args.map_yaml)
    # Basic timing / localisation statistics
    map_world = [fnum(r['map_vs_world_m']) for r in rows if fnum(r['map_vs_world_m']) is not None]
    tf_ages = [fnum(r['tf_age']) for r in rows if fnum(r['tf_age']) is not None]
    map_odom = [(fnum(r['map_odom_dx']), fnum(r['map_odom_dy'])) for r in rows
                if fnum(r['map_odom_dx']) is not None]
    local_clear = [(fnum(r['sim']), fnum(r['local_goal_x']), fnum(r['local_goal_y']),
                    clearance_at((fnum(r['local_goal_x']), fnum(r['local_goal_y'])),
                                 clearance, resolution, origin))
                   for r in rows if fnum(r['local_goal_x']) is not None]
    path_summaries = []
    for snapshot in paths:
        poses = snapshot['poses']
        if not poses:
            continue
        clears = [clearance_at(p, clearance, resolution, origin) for p in poses]
        idx = int(np.argmin(clears))
        path_summaries.append({
            'sim': snapshot['sim'],
            'stamp': snapshot['stamp'],
            'poses': len(poses),
            'min_clearance_m': round(clears[idx], 3),
            'min_clearance_pose': poses[idx],
        })
    interventions = [i for i, r in enumerate(rows)
                     if r['safety_reason'] not in ('', 'none', 'ok', 'idle', 'command_stale')]
    windows = []
    if interventions:
        first = interventions[0]
        lo = max(0, first - 30)
        hi = min(len(rows), first + 31)
        windows = rows[lo:hi]
    report = {
        'directory': str(directory),
        'summary': summary,
        'publishers': publishers,
        'map_vs_world_m': {
            'max': max(map_world) if map_world else None,
            'mean': round(float(np.mean(map_world)), 4) if map_world else None,
        },
        'tf_age_s': {'min': min(tf_ages) if tf_ages else None,
                     'max': max(tf_ages) if tf_ages else None},
        'map_odom_offset_m': {
            'x_range': [round(min(x for x, _ in map_odom), 3), round(max(x for x, _ in map_odom), 3)]
            if map_odom else None,
            'y_range': [round(min(y for _, y in map_odom), 3), round(max(y for _, y in map_odom), 3)]
            if map_odom else None,
        },
        'local_goal_clearance_m': {
            'min': round(min(c[3] for c in local_clear), 3) if local_clear else None,
            'samples_below_footprint': sum(c[3] < 0.266 for c in local_clear),
            'samples': len(local_clear),
        },
        'global_path_min_clearance_m': round(min(p['min_clearance_m'] for p in path_summaries), 3)
        if path_summaries else None,
        'path_snapshots_below_footprint': sum(p['min_clearance_m'] < 0.266 for p in path_summaries),
        'path_summaries': path_summaries,
        'first_intervention_window': windows,
        'first_intervention_index': interventions[0] if interventions else None,
        'intervention_reasons': sorted({r['safety_reason'] for i, r in enumerate(rows)
                                        if i in interventions}),
    }
    print(json.dumps({k: v for k, v in report.items()
                      if k not in ('first_intervention_window', 'path_summaries', 'summary', 'publishers')},
                     indent=2, ensure_ascii=False))
    print('publisher counts:')
    for phase, topics in publishers.items():
        for topic, data in topics.items():
            if data['count'] != 1 and topic in ('/cmd_vel', '/cmd_vel_rl', '/local_goal', '/global_path',
                                                '/scan', '/odom', '/tf', '/safety/status'):
                print(' ', phase, topic, data['count'], data['nodes'])
    (directory / 'analysis.json').write_text(json.dumps(report, indent=2, ensure_ascii=False),
                                             encoding='utf-8')


if __name__ == '__main__':
    main()
