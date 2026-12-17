#!/usr/bin/env python3
"""Aggregate a review/ or unseen results directory into report tables.

Run from repository root: python3 review/summarize_review.py <dir>
Reads paired.csv (or paired_unseen.csv) and the per-run summary.json files.
"""
import argparse
import csv
import itertools
import json
import statistics
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def load_rows(directory):
    for name in ('paired.csv', 'paired_unseen.csv'):
        path = directory / name
        if path.exists():
            with path.open(encoding='utf-8-sig') as handle:
                return list(csv.DictReader(handle)), path
    raise SystemExit(f'No paired csv under {directory}')


def raw_results(directory, rows):
    """Map (run, map, source filename) -> raw result dict from each run summary.json."""
    index = {}
    for summary_path in sorted(directory.glob('*/summary.json')):
        folder = summary_path.parent.name
        if folder.startswith('unseen_'):
            parts = folder[len('unseen_'):].rsplit('_', 1)
        else:
            parts = folder.rsplit('_', 2)
        if len(parts) < 2:
            continue
        map_name, run = parts[0], parts[1]
        if run not in {r['run'] for r in rows}:
            continue
        data = json.loads(summary_path.read_text(encoding='utf-8'))
        for result in data['results']:
            index[(run, map_name, Path(result['csv']).name)] = (data, result)
    return index


def pair_key(row):
    if 'pair_id' in row and row['pair_id']:
        return row['pair_id']
    return f"{row['map']}:{row['episode']}"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory')
    parser.add_argument('--json', default='')
    args = parser.parse_args()
    directory = (ROOT / args.directory).resolve()
    rows, paired_path = load_rows(directory)
    runs = sorted({r['run'] for r in rows})
    raw = raw_results(directory, rows)
    report = {'directory': str(directory), 'paired_csv': str(paired_path), 'runs': {}}
    for run in runs:
        subset = [r for r in rows if r['run'] == run]
        total = len(subset)
        confirmed = sum(r['confirmed'] == 'True' for r in subset)
        tf_only = []
        reasons = {}
        for r in subset:
            reasons[r['reason']] = reasons.get(r['reason'], 0) + 1
        details = []
        for r in subset:
            key = (run, r['map'], Path(r['source']).name)
            if key in raw:
                data, result = raw[key]
                details.append(result)
                if result['reached'] and not result['reached_world']:
                    tf_only.append(pair_key(r))
        confirmed_details = [d for d in details if d['reached'] and d['reached_world']]
        def mean(field, items):
            values = [d[field] for d in items if d.get(field) is not None]
            return round(statistics.mean(values), 3) if values else None
        report['runs'][run] = {
            'episodes': total,
            'confirmed': confirmed,
            'success_rate_confirmed': round(confirmed / total, 4) if total else None,
            'tf_reached': sum(bool(d['reached']) for d in details),
            'world_reached': sum(bool(d['reached_world']) for d in details),
            'tf_only_successes': tf_only,
            'reasons': reasons,
            'timeout_rate': round(reasons.get('timeout', 0) / total, 4) if total else None,
            'launch_failures': sum(d['reason'] in ('stack_not_ready', 'stack_exited', 'spawn_offset',
                                                   'launch_failed', 'map_tf_missing') for d in details),
            'retried_episodes': sum(d.get('launch_attempts', 1) > 1 for d in details),
            'mean_time_confirmed_s': mean('sim_seconds', confirmed_details),
            'mean_path_confirmed_m': mean('path_length_m', confirmed_details),
            'mean_path_efficiency_confirmed': round(
                statistics.mean(d['straight_line_m'] / d['path_length_m'] for d in confirmed_details
                                if d['path_length_m'] > 0.5), 3) if confirmed_details else None,
            'mean_final_distance_world_m': mean('final_distance_world_m', details),
            'spawn_world_offset_max_m': max((d['spawn_world_offset_m'] or 0 for d in details), default=None),
            'spawn_map_offset_max_m': max((d['spawn_map_offset_m'] or 0 for d in details), default=None),
            'episodes_with_safety_intervention': sum(bool(d['safety_interventions']) for d in details),
            'total_safety_interventions': sum(d['safety_interventions'] for d in details),
            'intervention_samples': sum(d['intervention_samples'] for d in details),
            'intervention_duration_s': round(sum(d.get('safety_sim_s_est') or 0.0 for d in details), 3),
            'episodes_with_contact': sum(bool(d['contact_samples']) for d in details),
            'contact_samples': sum(d['contact_samples'] for d in details),
            'contact_measured': all(d['min_obstacle_distance_m'] is not None for d in details),
            'episodes_stopped_gt_1s': sum(d['stopped_samples'] * 0.1 > 1.0 for d in details),
        }
    # Pairwise comparisons
    by_key = {}
    for r in rows:
        by_key.setdefault(pair_key(r), {})[r['run']] = r
    report['pairwise'] = {}
    for a, b in itertools.combinations(runs, 2):
        common = sorted(k for k, v in by_key.items()
                        if a in v and b in v and v[a]['confirmed'] == 'True' and v[b]['confirmed'] == 'True')
        only_a = sorted(k for k, v in by_key.items()
                        if a in v and b in v and v[a]['confirmed'] == 'True' and v[b]['confirmed'] != 'True')
        only_b = sorted(k for k, v in by_key.items()
                        if a in v and b in v and v[b]['confirmed'] == 'True' and v[a]['confirmed'] != 'True')
        def avg(run, keys, field):
            vals = [float(by_key[k][run][field]) for k in keys]
            return round(statistics.mean(vals), 3) if vals else None
        report['pairwise'][f'{a}_vs_{b}'] = {
            'common_confirmed': len(common),
            'common_keys': common,
            'only_first': only_a,
            'only_second': only_b,
            'first_means': {'time_s': avg(a, common, 'time_s'), 'odom_m': avg(a, common, 'odom_m')},
            'second_means': {'time_s': avg(b, common, 'time_s'), 'odom_m': avg(b, common, 'odom_m')},
        }
    print(json.dumps(report, indent=2, ensure_ascii=False))
    if args.json:
        Path(args.json).write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding='utf-8')


if __name__ == '__main__':
    main()
