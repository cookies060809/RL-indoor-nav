#!/usr/bin/env python3
"""Run the frozen unseen pair manifest on original PPO, candidate PPO and Nav2.

All three stacks use the same start/goal pairs and the same evaluator options
as review/recheck.py. Output goes under the supplied new directory.
"""
import argparse
import csv
import itertools
import json
import os
import re
import statistics
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--manifest', default='review/unseen_pairs.json')
    parser.add_argument('--out', required=True)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--runs', default='base,candidate,nav2')
    args = parser.parse_args()
    manifest = json.loads((ROOT / args.manifest).read_text(encoding='utf-8'))
    out = (ROOT / args.out).resolve()
    runs = [r.strip() for r in args.runs.split(',') if r.strip()]
    if args.execute:
        out.mkdir(parents=True, exist_ok=False)
        print('Saving unseen results under', out, flush=True)
    records = []
    for name, data in manifest['maps'].items():
        pairs = data['pairs']
        starts = ';'.join(','.join(str(v) for v in e['start_map']) for e in pairs)
        goals = ';'.join(','.join(str(v) for v in e['goal_map']) for e in pairs)
        for run in runs:
            stack = 'nav2' if run == 'nav2' else 'ppo'
            dest = out / f'unseen_{name}_{run}'
            cmd = ['bash', 'setup/run_eval_home.sh', '--stack', stack, '--pair', 'zip',
                   '--starts=' + starts, '--goals=' + goals,
                   '--sim-timeout=140', '--wall-timeout=280',
                   '--out', str(dest), '--tag', dest.name]
            if name != 'home':
                cmd.extend(['--world', str(ROOT / 'ros2_ws/src/project_bringup/worlds' / f'{name}.world'),
                            '--map-yaml', str(ROOT / 'maps/custom' / f'{name}.yaml'),
                            '--furniture=false'])
            dist = '0.8' if run == 'candidate' else '1.2'
            model = 'ppo_s103_500k' if run == 'candidate' else 'ppo_v2_recommended'
            if stack == 'ppo':
                cmd.extend(['--model-id', model])
            print(name, run, model if stack == 'ppo' else 'nav2', dist if stack == 'ppo' else '', flush=True)
            if not args.execute:
                continue
            subprocess.run(cmd, check=True, env=dict(os.environ, NAV_LOOKAHEAD_M=dist))
            summary = json.loads((dest / 'summary.json').read_text(encoding='utf-8'))
            if summary.get('protocol') != 'first_goal_sim_hold_v1' or \
               (stack == 'ppo' and summary.get('model_id') != model):
                raise RuntimeError('Unverified protocol or model')
            if stack == 'ppo':
                for result in summary['results']:
                    log = Path(result['csv']).with_suffix('.log').read_text(errors='replace')
                    if f'[review] model={model} lookahead={dist} m' not in log:
                        raise RuntimeError('Launch log model/lookahead marker missing')
            if len(summary['results']) != len(pairs):
                raise RuntimeError('Episode count mismatch')
            for pair, result in zip(pairs, summary['results']):
                log_text = Path(result['csv']).with_suffix('.log').read_text(errors='replace')
                infra = (any(code != '-2' for code in re.findall(
                             r'\[ERROR\] \[gzserver-1\]: process has died \[pid \d+, exit code (-?\d+)',
                             log_text)) or
                         (result['reason'] == 'timeout' and result['sim_seconds'] <= 0.0) or
                         result['reason'] in ('stack_not_ready', 'stack_exited', 'spawn_offset',
                                              'launch_failed', 'map_tf_missing'))
                if infra:
                    print(f'   INFRA WARNING: {pair["id"]} {run} reason={result["reason"]} '
                          f'sim={result["sim_seconds"]}', flush=True)
                records.append({
                    'map': name,
                    'pair_id': pair['id'],
                    'run': run,
                    'infra_failure': infra,
                    'start_map': pair['start_map'],
                    'goal_map': pair['goal_map'],
                    'confirmed': bool(result['reached'] and result['reached_world']),
                    'tf_reached': bool(result['reached']),
                    'world_reached': bool(result['reached_world']),
                    'reason': result['reason'],
                    'time_s': result['sim_seconds'],
                    'odom_m': result['path_length_m'],
                    'final_distance_world_m': result['final_distance_world_m'],
                    'spawn_world_offset_m': result['spawn_world_offset_m'],
                    'spawn_map_offset_m': result['spawn_map_offset_m'],
                    'safety_interventions': result['safety_interventions'],
                    'intervention_samples': result['intervention_samples'],
                    'contact_samples': result['contact_samples'],
                    'source': result['csv'],
                })
    if not args.execute:
        print('Dry run only')
        return
    with (out / 'paired_unseen.csv').open('x', newline='', encoding='utf-8-sig') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    for run in runs:
        subset = [r for r in records if r['run'] == run]
        print(run, 'confirmed', sum(r['confirmed'] for r in subset), '/', len(subset),
              'timeout', sum(r['reason'] == 'timeout' for r in subset),
              'interventions', sum(r['safety_interventions'] for r in subset),
              'intervention_s', round(sum(r['intervention_samples'] for r in subset) * 0.1, 2))
    for a, b in itertools.combinations(runs, 2):
        left = {r['pair_id']: r for r in records if r['run'] == a and r['confirmed']}
        right = {r['pair_id']: r for r in records if r['run'] == b and r['confirmed']}
        common = sorted(set(left) & set(right))
        if common:
            print(a, b, 'common', len(common), 'means(s,m)',
                  [[round(statistics.mean(left[k][m] for k in common), 3) for m in ('time_s', 'odom_m')],
                   [round(statistics.mean(right[k][m] for k in common), 3) for m in ('time_s', 'odom_m')]])


if __name__ == '__main__':
    main()
