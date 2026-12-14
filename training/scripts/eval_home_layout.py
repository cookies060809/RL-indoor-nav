#!/usr/bin/env python3
"""Run a released policy on the exported Gazebo home layout in the 2D simulator.

The training layouts are random rectangles inside a 3 m half-size room, so the
published success rates say nothing about the map the robot is driven on in
Gazebo. This script swaps in `experiments/home_layout/home_layout.json`
(`export_home_layout.py`) as the obstacle set and keeps every other setting of
the model's own config, which makes the result a sim-to-sim gap measurement
rather than a new training distribution.

2D simulator only: not a Gazebo and not a real-robot number.
"""
import argparse
import copy
import json
import os
import sys
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'training' / 'envs'))
os.environ.setdefault('MPLCONFIGDIR', str(ROOT / '.cache' / 'matplotlib'))

import numpy as np


def layout_bounds(path):
    with Path(path).open(encoding='utf-8') as handle:
        data = json.load(handle)
    rows = np.asarray(data['rectangles'], dtype=float)
    return data, rows


def build_config(model_dir, layout, min_goal_distance, max_goal_distance):
    from navrl.config import load_config, validate_config

    cfg = load_config(Path(model_dir) / 'config.yaml')
    data, rows = layout_bounds(layout)
    cfg['environment'] = dict(cfg['environment'])
    cfg['environment']['layout_file'] = str(Path(layout).resolve())
    # room_half_size only feeds config validation once a layout is fixed; match
    # it to the exported extent so the goal-distance check stays meaningful.
    cfg['environment']['room_half_size'] = float(np.abs(rows).max())
    if min_goal_distance:
        cfg['environment']['min_goal_distance'] = float(min_goal_distance)
    if max_goal_distance:
        cfg['environment']['max_goal_distance'] = float(max_goal_distance)
    cfg['environment']['max_goal_distance'] = min(
        cfg['environment']['max_goal_distance'],
        2 * cfg['environment']['room_half_size'] * float(np.sqrt(2)))
    validate_config(cfg)
    return cfg, data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', default=str(ROOT / 'models/ppo_v2_recommended/policy.zip'))
    parser.add_argument('--layout', default=str(ROOT / 'experiments/home_layout/home_layout.json'))
    parser.add_argument('--episodes', type=int, default=48)
    parser.add_argument('--split', choices=['validation', 'test', 'diagnostic'], default='test')
    parser.add_argument('--min-goal-distance', type=float)
    parser.add_argument('--max-goal-distance', type=float)
    parser.add_argument('--no-safety', action='store_true')
    parser.add_argument('--output')
    args = parser.parse_args()

    model_path = Path(args.model).resolve()
    if not model_path.is_file():
        raise SystemExit(f'Model not found: {model_path}')
    if not Path(args.layout).is_file():
        raise SystemExit(f'Layout not found: run training/scripts/export_home_layout.py first '
                         f'(looked for {args.layout})')

    from stable_baselines3 import PPO
    from navrl.evaluation import evaluate

    cfg, data = build_config(model_path.parent, args.layout,
                             args.min_goal_distance, args.max_goal_distance)
    output = Path(args.output) if args.output else \
        ROOT / 'experiments/home_layout/eval' / f'{model_path.parent.name}_{args.split}'
    metadata = {
        'created_utc': datetime.now(timezone.utc).isoformat(),
        'command': ' '.join(sys.argv),
        'model': str(model_path),
        'layout': str(Path(args.layout).resolve()),
        'layout_source_world': data.get('source_world'),
        'layout_rectangles': len(data['rectangles']),
        'layout_wall_rectangles': data.get('wall_rectangles'),
        'layout_furniture_rectangles': data.get('furniture_rectangles'),
        'layout_map_agreement': {
            'outline_overlap_with_map_pgm': data.get('outline_overlap_with_map_pgm'),
            'outline_within_9cm_of_map_wall': data.get('outline_within_9cm_of_map_wall')},
        'episodes': args.episodes,
        'split': args.split,
        'environment': copy.deepcopy(cfg['environment']),
        'robot': copy.deepcopy(cfg['robot']),
        'note': ('2D simulator on the Gazebo home collision layout. Measures how the '
                 'random-rectangle training distribution transfers to the real map; it is '
                 'not a Gazebo or real-robot success rate.'),
    }
    model = PPO.load(model_path, device='cpu')
    summary, rows, _ = evaluate(model, cfg, episodes=args.episodes, split=args.split,
                                output=output, safety=not args.no_safety,
                                metadata=metadata)
    lengths = [row['reference_length'] for row in rows if row.get('reference_length')]
    summary['reference_length_m'] = {'mean': float(np.mean(lengths)) if lengths else None,
                                     'min': float(np.min(lengths)) if lengths else None,
                                     'max': float(np.max(lengths)) if lengths else None}
    (output / 'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False),
                                         encoding='utf-8')
    print(json.dumps({key: summary[key] for key in
                      ('episodes', 'successes', 'success_rate', 'collision_rate',
                       'mean_success_time', 'mean_intervention_duration',
                       'mean_executed_speed', 'failure_reasons', 'reference_length_m')},
                     indent=2, ensure_ascii=False))
    print(f'output -> {output}')


if __name__ == '__main__':
    main()
