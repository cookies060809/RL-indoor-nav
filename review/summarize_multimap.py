#!/usr/bin/env python3
"""Summarize Gazebo evaluation directories produced by multimap_eval.py."""
import argparse
import json
import statistics
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def summarize(summary_path):
    data = json.loads(summary_path.read_text(encoding='utf-8'))
    rows = data['results']
    confirmed = [r for r in rows if r['reached'] and r['reached_world']]
    tf_only = [r for r in rows if r['reached'] and not r['reached_world']]
    timeout = [r for r in rows if r['reason'] == 'timeout']
    infra = [r for r in rows if r['reason'] in
             ('stack_not_ready', 'stack_exited', 'spawn_offset', 'launch_failed',
              'map_tf_missing') or
             (r['reason'] == 'timeout' and r['sim_seconds'] <= 0.0)]
    interventions = [r for r in rows if r['safety_interventions'] > 0]
    durations = [r.get('safety_sim_s_est') for r in rows
                 if r.get('safety_sim_s_est') is not None]
    paths = [r['path_length_m'] for r in confirmed if r['path_length_m'] is not None]
    times = [r['sim_seconds'] for r in confirmed]
    effs = []
    for r in confirmed:
        if r.get('straight_line_m') and r.get('path_length_m'):
            effs.append(r['straight_line_m'] / r['path_length_m'])
    return {
        'episodes': len(rows),
        'confirmed': len(confirmed),
        'tf_only': len(tf_only),
        'timeout': len(timeout),
        'infra': len(infra),
        'mean_time_confirmed_s': round(statistics.mean(times), 3) if times else None,
        'mean_path_odom_confirmed_m': round(statistics.mean(paths), 3) if paths else None,
        'mean_path_efficiency': round(statistics.mean(effs), 3) if effs else None,
        'episodes_with_intervention': len(interventions),
        'total_interventions': sum(r['safety_interventions'] for r in rows),
        'safety_duration_s': round(sum(durations), 3) if durations else 0.0,
        'reasons': {k: sum(1 for r in rows if r['reason'] == k)
                    for k in sorted({r['reason'] for r in rows})},
        'failed_ids': [r['id'] for r in rows if not (r['reached'] and r['reached_world'])],
        'tf_only_ids': [r['id'] for r in tf_only],
        'infra_ids': [r['id'] for r in infra],
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('root')
    parser.add_argument('--out', default='')
    args = parser.parse_args()
    root = (ROOT / args.root).resolve()
    result = {}
    for path in sorted(root.glob('*/*/summary.json')):
        label = path.parent.parent.name + '/' + path.parent.name
        result[label] = summarize(path)
    text = json.dumps(result, indent=2, ensure_ascii=False)
    if args.out:
        (root / args.out).write_text(text + '\n', encoding='utf-8')
    print(text)


if __name__ == '__main__':
    main()
