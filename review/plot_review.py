#!/usr/bin/env python3
"""Plot trajectory comparisons for a review full or unseen results directory."""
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
STYLES = {
    'base': ('tab:blue', '-', 'PPO base 1.2'),
    'candidate': ('tab:green', '-.', 'PPO s103 0.8'),
    'nav2': ('tab:orange', '--', 'Nav2'),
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
                x = row.get('map_x') or row['x']
                y = row.get('map_y') or row['y']
                xs.append(float(x))
                ys.append(float(y))
            except (KeyError, ValueError):
                pass
    return xs, ys


def load_run(directory, map_name, run):
    for folder in (f'{map_name}_{run}', f'{map_name}_{run}_1', f'unseen_{map_name}_{run}'):
        summary_path = directory / folder / 'summary.json'
        if summary_path.exists():
            return json.loads(summary_path.read_text(encoding='utf-8'))
    return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory')
    parser.add_argument('--out', default='')
    parser.add_argument('--prefix', default='')
    args = parser.parse_args()
    directory = (ROOT / args.directory).resolve()
    maps = sorted({p.parent.name.split('_')[0] if not p.parent.name.startswith('unseen_')
                   else p.parent.name[len('unseen_'):].rsplit('_', 1)[0]
                   for p in directory.glob('*/summary.json')})
    # Recover map names robustly from known names.
    maps = [name for name in MAP_YAML if any(
        any((directory / folder / 'summary.json').exists()
            for folder in (f'{name}_{run}', f'{name}_{run}_1', f'unseen_{name}_{run}'))
        for run in ('base', 'candidate', 'nav2'))]
    outdir = (ROOT / args.out).resolve() if args.out else directory / 'figures'
    outdir.mkdir(parents=True, exist_ok=True)
    for map_name in maps:
        runs = {run: load_run(directory, map_name, run) for run in STYLES}
        runs = {run: data for run, data in runs.items() if data}
        if not runs:
            continue
        img, extent = load_map(map_name)
        reference = next(iter(runs.values()))
        n = len(reference['results'])
        cols = 6 if n > 10 else 4
        rows = int(np.ceil(n / cols))
        fig, axes = plt.subplots(rows, cols, figsize=(4.0 * cols, 3.8 * rows), squeeze=False)
        for i in range(rows * cols):
            ax = axes[i // cols][i % cols]
            if i >= n:
                ax.axis('off')
                continue
            ax.imshow(img, cmap='gray', vmin=0, vmax=255, origin='upper', extent=extent)
            first = reference['results'][i]
            sx, sy = first['start_map'][0], first['start_map'][1]
            gx, gy = first['goal_map'][0], first['goal_map'][1]
            for run, data in runs.items():
                result = data['results'][i]
                color, ls, label = STYLES[run]
                csv_path = ROOT / result['csv']
                if csv_path.exists():
                    xs, ys = load_traj(csv_path)
                    ok = result['reached'] and result['reached_world']
                    ax.plot(xs, ys, color=color, linestyle=ls, linewidth=1.4,
                            label=f'{label} {result["sim_seconds"]:.1f}s' + ('' if ok else ' (fail)'))
            ax.plot(sx, sy, 'o', color='limegreen', markersize=7, markeredgecolor='black')
            ax.plot(gx, gy, '*', color='red', markersize=11, markeredgecolor='black')
            ax.set_title(f'{i}: ({sx:.1f},{sy:.1f}) -> ({gx:.1f},{gy:.1f})', fontsize=8)
            ax.set_xlim(extent[0], extent[1])
            ax.set_ylim(extent[2], extent[3])
            ax.set_aspect('equal')
            ax.legend(fontsize=6, loc='lower right')
            ax.tick_params(labelsize=6)
        title = []
        for run, data in runs.items():
            agg = data['aggregate']
            title.append(f'{STYLES[run][2]}: {agg["reached_confirmed_in_gazebo"]}/{agg["episodes"]} '
                         f'mean {agg.get("mean_sim_seconds_confirmed") or 0:.1f}s')
        fig.suptitle(f'{map_name} — ' + '; '.join(title), fontsize=11)
        fig.tight_layout(rect=(0, 0, 1, 0.95))
        out = outdir / f'{args.prefix}{map_name}.png'
        fig.savefig(out, dpi=130)
        plt.close(fig)
        print('wrote', out)


if __name__ == '__main__':
    main()
