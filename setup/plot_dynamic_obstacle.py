#!/usr/bin/env python3
"""Plot robot and moving-obstacle trajectories for the dynamic crossing runs."""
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
DEFAULT_MAP = Path('/home/qiqi/ros2/install/wpr_simulation2/share/wpr_simulation2/maps/map.yaml')


def load_yaml(path):
    info = {}
    for line in Path(path).read_text().splitlines():
        if ':' in line:
            k, v = line.split(':', 1)
            info[k.strip()] = v.strip()
    res = float(info['resolution'])
    origin = [float(v) for v in info['origin'].strip('[]').split(',')]
    img = np.array(Image.open(Path(path).parent / info['image']))
    x0, y0 = origin[0], origin[1]
    return img, (x0, x0 + img.shape[1] * res, y0, y0 + img.shape[0] * res)


def read_rows(folder):
    files = sorted(Path(folder).glob('ep_*.csv'))
    if not files:
        raise SystemExit(f'no csv in {folder}')
    with open(files[0], newline='') as fh:
        return list(csv.DictReader(fh))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', default='experiments/figures/dynamic_obstacle_cross.png')
    parser.add_argument('--map-yaml', default=str(DEFAULT_MAP))
    args = parser.parse_args()

    img, extent = load_yaml(args.map_yaml)
    scenarios = [
        ('pet_dog', 'experiments/multi_map/dog_cross_ppo',
         'experiments/multi_map/dog_cross_nav2', 0.376),
        ('robot_vacuum', 'experiments/multi_map/vacuum_cross_ppo',
         'experiments/multi_map/vacuum_cross_nav2', 0.396),
    ]
    fig, axes = plt.subplots(2, 2, figsize=(12, 9.2))
    for row, (name, ppo_dir, nav2_dir, contact_r) in enumerate(scenarios):
        ax_map, ax_dist = axes[row]
        ax_map.imshow(img, cmap='gray', vmin=0, vmax=255, origin='upper', extent=extent)
        ax_map.set_xlim(extent[0], extent[1])
        ax_map.set_ylim(extent[2], extent[3])
        ax_map.set_aspect('equal')
        ax_map.set_title(f'{name}: robot and obstacle paths')
        for folder, color, label in ((ppo_dir, 'tab:blue', 'PPO'),
                                     (nav2_dir, 'tab:orange', 'Nav2')):
            rows = read_rows(ROOT / folder)
            xs = [float(r['x']) for r in rows]
            ys = [float(r['y']) for r in rows]
            ax_map.plot(xs, ys, color=color, linewidth=2.0, label=f'{label} robot')
            ox = [float(r['obs_x']) for r in rows if r.get('obs_x')]
            oy = [float(r['obs_y']) for r in rows if r.get('obs_y')]
            if ox:
                ax_map.plot(ox, oy, color=color, linestyle='--', linewidth=1.4,
                            label=f'{label} obstacle')
            ts = [float(r['sim']) for r in rows if r.get('dist_obs')]
            ds = [float(r['dist_obs']) for r in rows if r.get('dist_obs')]
            ax_dist.plot(ts, ds, color=color, linewidth=1.8, label=label)
            if rows:
                ax_map.plot(float(rows[0]['x']), float(rows[0]['y']), 'o',
                            color='limegreen', markersize=7, markeredgecolor='black')
        ax_map.plot(4.5, 2.0, '*', color='red', markersize=12, markeredgecolor='black')
        ax_map.legend(fontsize=7, loc='lower left')
        ax_map.tick_params(labelsize=7)
        ax_dist.axhline(contact_r, color='red', linestyle=':', linewidth=1.2,
                        label=f'contact radius {contact_r:.3f} m')
        ax_dist.set_xlabel('sim time (s)')
        ax_dist.set_ylabel('robot-obstacle center distance (m)')
        ax_dist.set_title(f'{name}: center distance (map-frame estimate)')
        ax_dist.grid(alpha=0.3)
        ax_dist.legend(fontsize=8)
    fig.tight_layout()
    out = ROOT / args.out
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150)
    print('wrote', out)


if __name__ == '__main__':
    main()
