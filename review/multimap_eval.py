#!/usr/bin/env python3
"""Evaluate one configuration on a frozen start/goal manifest in Gazebo.

Each map runs through setup/run_eval_home.sh with the same evaluator options
used by review/recheck.py. Results stay in a fresh output directory.
"""
import argparse
import csv
import hashlib
import json
import os
import re
import subprocess
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--manifest', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--stack', choices=['ppo', 'nav2', 'fair_ppo', 'fair_nav2'], required=True)
    parser.add_argument('--model-id', default='')
    parser.add_argument('--lookahead', default='')
    parser.add_argument('--lookahead-mode', default='fixed')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--tag-prefix', default='')
    args = parser.parse_args()

    manifest_path = (ROOT / args.manifest).resolve()
    manifest_bytes = manifest_path.read_bytes()
    manifest_sha = hashlib.sha256(manifest_bytes).hexdigest()
    manifest = json.loads(manifest_bytes)
    out = (ROOT / args.out).resolve()
    if args.execute:
        out.mkdir(parents=True, exist_ok=False)
        print('Saving multimap results under', out, flush=True)
    records = []
    for name, data in manifest['maps'].items():
        pairs = data['pairs']
        starts = ';'.join(','.join(str(v) for v in e['start_map']) for e in pairs)
        goals = ';'.join(','.join(str(v) for v in e['goal_map']) for e in pairs)
        dest = out / f'{name}_{args.stack}'
        cmd = ['bash', 'setup/run_eval_home.sh', '--stack', args.stack, '--pair', 'zip',
               '--starts=' + starts, '--goals=' + goals,
               '--sim-timeout=140', '--wall-timeout=280',
               '--out', str(dest), '--tag', args.tag_prefix + dest.name]
        if name != 'home':
            cmd.extend(['--world', str(ROOT / 'ros2_ws/src/project_bringup/worlds' / f'{name}.world'),
                        '--map-yaml', str(ROOT / 'maps/custom' / f'{name}.yaml'),
                        '--furniture=false'])
        if args.stack in ('ppo', 'fair_ppo'):
            if not args.model_id or not args.lookahead:
                parser.error('--model-id and --lookahead are required for ppo stacks')
            cmd.extend(['--model-id', args.model_id])
        print(name, args.stack, args.model_id or 'nav2', args.lookahead,
              args.lookahead_mode, flush=True)
        if not args.execute:
            continue
        env = dict(os.environ)
        if args.stack in ('ppo', 'fair_ppo'):
            env['NAV_LOOKAHEAD_M'] = args.lookahead
            env['NAV_LOOKAHEAD_MODE'] = args.lookahead_mode
        subprocess.run(cmd, check=True, env=env)
        summary = json.loads((dest / 'summary.json').read_text(encoding='utf-8'))
        if summary.get('protocol') != 'first_goal_sim_hold_v1':
            raise RuntimeError('Unverified protocol')
        if args.stack in ('ppo', 'fair_ppo') and summary.get('model_id') != args.model_id:
            raise RuntimeError('Model id mismatch')
        if args.stack in ('ppo', 'fair_ppo'):
            marker = (f'[review] model={args.model_id} lookahead={args.lookahead} m '
                      f'mode={args.lookahead_mode}')
            for result in summary['results']:
                log = Path(result['csv']).with_suffix('.log').read_text(errors='replace')
                if marker not in log:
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
                print(f'   INFRA WARNING: {pair["id"]} reason={result["reason"]} '
                      f'sim={result["sim_seconds"]}', flush=True)
            records.append({
                'map': name, 'pair_id': pair['id'], 'stack': args.stack,
                'model_id': args.model_id if args.stack in ('ppo', 'fair_ppo') else 'nav2',
                'lookahead': args.lookahead if args.stack in ('ppo', 'fair_ppo') else '',
                'lookahead_mode': args.lookahead_mode if args.stack in ('ppo', 'fair_ppo') else '',
                'infra_failure': infra,
                'start_map': pair['start_map'], 'goal_map': pair['goal_map'],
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
                'safety_sim_s_est': result.get('safety_sim_s_est'),
                'contact_samples': result['contact_samples'],
                'source': result['csv'],
            })
    if not args.execute:
        print('Dry run only')
        return
    meta = {
        'manifest': str(manifest_path),
        'manifest_sha256': manifest_sha,
        'stack': args.stack,
        'model_id': args.model_id,
        'lookahead': args.lookahead,
        'lookahead_mode': args.lookahead_mode,
        'git_commit': subprocess.run(['git', 'rev-parse', 'HEAD'], cwd=ROOT,
                                     capture_output=True, text=True, check=True).stdout.strip(),
        'command': ' '.join([os.path.basename(__file__)] + os.sys.argv[1:]),
        'date': datetime.now().isoformat(timespec='seconds'),
    }
    (out / 'config.json').write_text(json.dumps(meta, indent=2) + '\n', encoding='utf-8')
    with (out / 'results.csv').open('x', newline='', encoding='utf-8-sig') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    confirmed = sum(r['confirmed'] for r in records)
    print(args.stack, 'confirmed', confirmed, '/', len(records),
          'timeout', sum(r['reason'] == 'timeout' for r in records),
          'infra', sum(r['infra_failure'] for r in records),
          'interventions', sum(r['safety_interventions'] for r in records))


if __name__ == '__main__':
    main()
