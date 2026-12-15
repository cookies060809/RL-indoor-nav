#!/usr/bin/env python3
"""Plot per-pair trajectories of the custom-map PPO vs Nav2 runs."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]


def load_map(map_name):
    yaml_path = ROOT / 'maps' / 'custom' / f'{map_name}.yaml'
    info = {}
    for line in yaml_path.read_text().splitlines():
        if ':' in line:
            key, value = line.split(':', 1)
            info[key.strip()] = value.strip()
    res = float(info['resolution'])
    origin = [float(v) for v in info['origin'].strip('[]').split(',')]
    img = np.array(Image.open(yaml_path.parent / info['image']))
    x0, y0 = origin[0], origin[1]
    x1 = x0 + img.shape[1] * res
    y1 = y0 + img.shape[0] * res
    return img, (x0, x1, y0, y1)


def load_traj(csv_path):
    xs, ys = [], []
    with open(csv_path, newline='') as fh:
        for row in csv.DictReader(fh):
            try:
                xs.append(float(row['x']))
                ys.append(float(row['y']))
            except (KeyError, ValueError):
                pass
    return xs, ys


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--map', required=True)
    parser.add_argument('--ppo', required=True)
    parser.add_argument('--nav2', required=True)
    parser.add_argument('--out', required=True)
    args = parser.parse_args()

    img, extent = load_map(args.map)
    ppo_dir = ROOT / args.ppo
    nav2_dir = ROOT / args.nav2
    ppo = json.loads((ppo_dir / 'summary.json').read_text())
    nav2 = json.loads((nav2_dir / 'summary.json').read_text())
    n = len(ppo['results'])
    fig, axes = plt.subplots(1, n, figsize=(4.0 * n, 4.3), squeeze=False)
    axes = axes[0]
    for i in range(n):
        ax = axes[i]
        ax.imshow(img, cmap='gray', vmin=0, vmax=255, origin='upper', extent=extent)
        p_res = ppo['results'][i]
        n_res = nav2['results'][i]
        for res, folder, color, ls, label in (
            (p_res, ppo_dir, 'tab:blue', '-', 'PPO'),
            (n_res, nav2_dir, 'tab:orange', '--', 'Nav2'),
        ):
            matches = sorted(folder.glob(f'ep_{i:02d}_*.csv'))
            if matches:
                xs, ys = load_traj(matches[0])
                ok = res.get('reached_world')
                ax.plot(xs, ys, color=color, linestyle=ls, linewidth=1.8,
                        label=f'{label} {res["sim_seconds"]:.1f}s' + ('' if ok else ' (fail)'))
        sx, sy = p_res['start_map'][0], p_res['start_map'][1]
        gx, gy = p_res['goal_map'][0], p_res['goal_map'][1]
        ax.plot(sx, sy, 'o', color='limegreen', markersize=8, markeredgecolor='black')
        ax.plot(gx, gy, '*', color='red', markersize=12, markeredgecolor='black')
        ax.set_title(f'pair {i}: ({sx:.1f},{sy:.1f}) -> ({gx:.1f},{gy:.1f})')
        ax.set_xlim(extent[0], extent[1])
        ax.set_ylim(extent[2], extent[3])
        ax.set_aspect('equal')
        ax.legend(fontsize=7, loc='lower right')
        ax.tick_params(labelsize=7)
    fig.suptitle(
        f'{args.map}: PPO {ppo["aggregate"]["reached_confirmed_in_gazebo"]}/{n} '
        f'(mean {ppo["aggregate"]["mean_sim_seconds_reached"]:.1f}s), '
        f'Nav2 {nav2["aggregate"]["reached_confirmed_in_gazebo"]}/{n} '
        f'(mean {nav2["aggregate"]["mean_sim_seconds_reached"]:.1f}s)',
        fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    out = ROOT / args.out
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150)
    print('wrote', out)


if __name__ == '__main__':
    main()
