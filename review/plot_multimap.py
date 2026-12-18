#!/usr/bin/env python3
"""Plot per-episode trajectories for a multimap_eval output directory."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
MAP_YAML = {
    'home': '/home/qiqi/ros2/install/wpr_simulation2/share/wpr_simulation2/maps/map.yaml',
    'rooms_narrow': str(ROOT / 'maps/custom/rooms_narrow.yaml'),
    'clutter_open': str(ROOT / 'maps/custom/clutter_open.yaml'),
}


def load_map(name):
    yaml_path = Path(MAP_YAML[name])
    meta = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
    img = np.asarray(Image.open(yaml_path.parent / meta['image']))
    res = float(meta['resolution'])
    origin = [float(v) for v in meta['origin'][:2]]
    extent = (origin[0], origin[0] + img.shape[1] * res,
              origin[1], origin[1] + img.shape[0] * res)
    return img, extent


def load_traj(path):
    xs, ys = [], []
    with Path(path).open(newline='', encoding='utf-8') as handle:
        for row in csv.DictReader(handle):
            try:
                xs.append(float(row['map_x']))
                ys.append(float(row['map_y']))
            except (KeyError, ValueError):
                pass
    return xs, ys


def plot_run(run_dir):
    summary = json.loads((run_dir / 'summary.json').read_text(encoding='utf-8'))
    rows = summary['results']
    map_name = next((n for n in MAP_YAML if n in run_dir.name), 'home')
    img, extent = load_map(map_name)
    cols = 4 if len(rows) <= 4 else 6
    grid_rows = int(np.ceil(len(rows) / cols))
    fig, axes = plt.subplots(grid_rows, cols, figsize=(4.2 * cols, 3.8 * grid_rows),
                             squeeze=False)
    fig.suptitle(f'{run_dir.parent.name}/{run_dir.name}', fontsize=12)
    outdir = run_dir / 'figures'
    outdir.mkdir(exist_ok=True)
    for i in range(grid_rows * cols):
        ax = axes[i // cols][i % cols]
        if i >= len(rows):
            ax.axis('off')
            continue
        r = rows[i]
        ax.imshow(img, cmap='gray', vmin=0, vmax=255, origin='upper', extent=extent)
        csv_path = ROOT / r['csv'] if not Path(r['csv']).is_absolute() else Path(r['csv'])
        xs, ys = load_traj(csv_path) if csv_path.exists() else ([], [])
        confirmed = r['reached'] and r['reached_world']
        color = 'tab:green' if confirmed else ('tab:orange' if r['reached'] else 'tab:red')
        if xs:
            ax.plot(xs, ys, color=color, lw=1.6)
            ax.plot(xs[0], ys[0], 'o', color='tab:blue', ms=4)
        ax.plot(r['goal_map'][0], r['goal_map'][1], '*', color='tab:purple', ms=9)
        ax.set_title(f"{r.get('id', i)} {r['reason']} {r['sim_seconds']:.1f}s "
                     f"int={r['safety_interventions']}", fontsize=7)
        ax.set_xlim(extent[0], extent[1])
        ax.set_ylim(extent[2], extent[3])
        ax.tick_params(labelsize=6)
        # individual episode figure
        single, single_ax = plt.subplots(figsize=(4.8, 4.4))
        single_ax.imshow(img, cmap='gray', vmin=0, vmax=255, origin='upper', extent=extent)
        if xs:
            single_ax.plot(xs, ys, color=color, lw=1.8)
            single_ax.plot(xs[0], ys[0], 'o', color='tab:blue', ms=5, label='start')
        single_ax.plot(r['goal_map'][0], r['goal_map'][1], '*', color='tab:purple', ms=12, label='goal')
        single_ax.set_title(f"{r.get('id', i)} {'CONFIRMED' if confirmed else r['reason']} "
                            f"t={r['sim_seconds']:.1f}s path={r['path_length_m']:.2f}m "
                            f"int={r['safety_interventions']}")
        single_ax.legend(fontsize=7)
        single.tight_layout()
        single.savefig(outdir / f"{r.get('id', f'ep_{i:02d}')}.png", dpi=110)
        plt.close(single)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(outdir / f'{map_name}_grid.png', dpi=110)
    plt.close(fig)
    print('plotted', outdir)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory')
    args = parser.parse_args()
    directory = (ROOT / args.directory).resolve()
    for path in sorted(directory.glob('*/summary.json')):
        plot_run(path.parent)


if __name__ == '__main__':
    main()
