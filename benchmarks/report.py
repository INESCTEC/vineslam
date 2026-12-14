#!/usr/bin/env python3
"""Table (markdown) of the evaluated runs of a dataset.

Usage:
  benchmarks/report.py <dataset> [--name label] [--all]

One row per sequence with its latest evaluated run (whose name is --name, if given), or every
run with --all. Reads $VINESLAM_BENCH_DATA/<dataset>/runs/<sequence>/<run>/eval/summary.json.
"""

import argparse
import glob
import json
import os

import yaml

from download import data_root, load_dataset


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dataset')
    ap.add_argument('--name', help='only runs with this label')
    ap.add_argument('--all', action='store_true', help='every run, not only the latest per sequence')
    args = ap.parse_args()

    ds = load_dataset(args.dataset)
    rows = []
    for seq in ds['sequences']:
        runs = sorted(glob.glob(os.path.join(data_root(), ds['name'], 'runs', seq, '*', 'eval', 'summary.json')))
        if args.name:
            runs = [r for r in runs if os.path.basename(os.path.dirname(os.path.dirname(r))).endswith('_' + args.name)]
        for path in (runs if args.all else runs[-1:]):
            run_dir = os.path.dirname(os.path.dirname(path))
            with open(path) as f:
                s = json.load(f)
            with open(os.path.join(run_dir, 'run.yaml')) as f:
                r = yaml.safe_load(f)
            d10, d50 = s['drift'].get('10m'), s['drift'].get('50m')
            p = s['processing_time_ms']
            rows.append([
                seq, s['run'], r['git_describe'], f'{s["ground_truth_path_m"]:.0f}',
                f'{s["ate_3d_m"]["rmse"]:.3f}', f'{s["ate_horizontal_m"]["rmse"]:.3f}', f'{s["ate_vertical_m"]["rmse"]:.3f}',
                f'{d10["percent_mean"]:.2f}' if d10 else '-', f'{d50["percent_mean"]:.2f}' if d50 else '-',
                f'{p["mean"]:.0f}' if p else '-',
            ])
    head = ['sequence', 'run', 'version', 'path [m]', 'ATE 3D [m]', 'ATE xy [m]', 'ATE z [m]', 'drift 10 m [%]', 'drift 50 m [%]', 'time [ms]']
    print('| ' + ' | '.join(head) + ' |')
    print('|' + '|'.join('---' for _ in head) + '|')
    for row in rows:
        print('| ' + ' | '.join(row) + ' |')
    if not rows:
        print(f'(no evaluated runs in {os.path.join(data_root(), ds["name"], "runs")})')


if __name__ == '__main__':
    main()
