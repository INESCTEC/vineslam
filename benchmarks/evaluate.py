#!/usr/bin/env python3
"""Evaluate a VineSLAM run against the ground truth of a public dataset.

Usage:
  benchmarks/evaluate.py <run_dir> [--align 4dof|se3]

<run_dir> is a folder written by run.py: it has run.yaml (dataset, sequence, ...) and the recorded
bag (record/). The estimate is vineslam/localization/pose; the ground truth comes from the dataset
(e.g. CitrusFarm gt.csv: post-processed RTK positions of the GNSS antenna, no orientation).

Method (position only, since the ground truth has no orientation):
  1. The estimated base_link pose is moved to the ground-truth point of the robot
     (`ground_truth.antenna_in_base_link` in dataset.yaml): p_antenna = p + R * lever.
  2. The estimate is interpolated at the ground-truth stamps (only inside the estimate's time span).
  3. The estimate is aligned to the ground truth with one rigid transform, without scale:
     4dof (default): yaw + translation (the map and the ground truth both have z up);
     se3: full rotation + translation (Umeyama).
  4. ATE: error of every aligned position (3D, horizontal and vertical): RMSE, mean, median, max.
  5. Drift: for every pair of ground-truth positions DIST metres apart along the path, the error of
     the estimated displacement, |(e_j - e_i) - (g_j - g_i)|, as a percentage of DIST
     (DIST = 10 and 50 m by default). This is the position-only form of the RPE.
  6. Runtime: last_processing_time_ms of vineslam/localization/stats.

Writes <run_dir>/eval/summary.json, estimate.tum, ground_truth.tum (aligned, antenna point) and report.png.
"""

import argparse
import json
import os
import sys

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from download import data_root, load_dataset

POSE_TOPIC = '/vineslam/localization/pose'
STATS_TOPIC = '/vineslam/localization/stats'


def read_run_bag(path):
    """Estimated poses (t, xyz, quat xyzw) and processing times from the recorded bag."""
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    from pathlib import Path

    t, p, q, proc = [], [], [], []
    with AnyReader([Path(path)], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
        conns = [c for c in reader.connections if c.topic in (POSE_TOPIC, STATS_TOPIC)]
        for conn, _, raw in reader.messages(connections=conns):
            msg = reader.deserialize(raw, conn.msgtype)
            if conn.topic == POSE_TOPIC:
                s = msg.header.stamp
                pose = msg.pose.pose
                t.append(s.sec + s.nanosec * 1e-9)
                p.append([pose.position.x, pose.position.y, pose.position.z])
                q.append([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])
            else:
                try:
                    proc.append(float(json.loads(msg.data)['last_processing_time_ms']))
                except (ValueError, KeyError):
                    pass
    if not t:
        sys.exit(f'No {POSE_TOPIC} in {path}')
    order = np.argsort(t)
    return np.array(t)[order], np.array(p)[order], np.array(q)[order], np.array(proc)


def read_ground_truth(ds, sequence):
    gt = ds['ground_truth']
    path = os.path.join(data_root(), ds['name'], ds['download']['ground_truth'].format(sequence=sequence))
    if gt['format'] != 'csv_position':
        sys.exit(f'Unknown ground-truth format {gt["format"]}')
    data = np.loadtxt(path, delimiter=',', comments='#')
    return data[:, 0], data[:, 1:4]


def interpolate(t_src, x_src, t_dst):
    return np.stack([np.interp(t_dst, t_src, x_src[:, k]) for k in range(x_src.shape[1])], axis=1)


def align(est, gt, mode):
    """Rigid transform (R, t) minimising |R est + t - gt|."""
    me, mg = est.mean(0), gt.mean(0)
    e, g = est - me, gt - mg
    if mode == '4dof':
        # yaw only: closed form in the horizontal plane
        num = np.sum(e[:, 0] * g[:, 1] - e[:, 1] * g[:, 0])
        den = np.sum(e[:, 0] * g[:, 0] + e[:, 1] * g[:, 1])
        yaw = np.arctan2(num, den)
        R = Rotation.from_euler('z', yaw).as_matrix()
    else:
        U, _, Vt = np.linalg.svd(g.T @ e)
        D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
        R = U @ D @ Vt
    return R, mg - R @ me


def stats(x):
    return {'rmse': float(np.sqrt(np.mean(x ** 2))), 'mean': float(np.mean(x)), 'median': float(np.median(x)), 'max': float(np.max(x))}


def drift(est, gt, dist):
    """Displacement error over DIST metres of ground-truth path, in % of DIST."""
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(gt, axis=0), axis=1))])
    j = np.searchsorted(s, s + dist)
    ok = j < len(s)
    i, j = np.nonzero(ok)[0], j[ok]
    if len(i) == 0:
        return None
    err = np.linalg.norm((est[j] - est[i]) - (gt[j] - gt[i]), axis=1)
    return {'percent_mean': float(100 * np.mean(err) / dist), 'percent_rmse': float(100 * np.sqrt(np.mean(err ** 2)) / dist), 'segments': int(len(i))}


def write_tum(path, t, p):
    with open(path, 'w') as f:
        for ti, pi in zip(t, p):
            f.write(f'{ti:.6f} {pi[0]:.4f} {pi[1]:.4f} {pi[2]:.4f} 0 0 0 1\n')


def plot(path, t, est, gt, err, title):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(1, 2, figsize=(13, 5.5))
    ax[0].plot(gt[:, 0], gt[:, 1], 'k-', lw=1.5, label='ground truth (RTK)')
    ax[0].plot(est[:, 0], est[:, 1], 'r-', lw=1, label='VineSLAM (aligned)')
    ax[0].set_aspect('equal')
    ax[0].set_xlabel('x [m]')
    ax[0].set_ylabel('y [m]')
    ax[0].legend()
    ax[0].grid(alpha=0.3)
    ax[1].plot(t - t[0], np.linalg.norm(err[:, :2], axis=1), label='horizontal')
    ax[1].plot(t - t[0], np.abs(err[:, 2]), label='vertical')
    ax[1].set_xlabel('time [s]')
    ax[1].set_ylabel('position error [m]')
    ax[1].legend()
    ax[1].grid(alpha=0.3)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=110)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir')
    ap.add_argument('--align', choices=['4dof', 'se3'], default='4dof')
    ap.add_argument('--drift', type=float, nargs='+', default=[10.0, 50.0], help='drift distances [m]')
    args = ap.parse_args()

    with open(os.path.join(args.run_dir, 'run.yaml')) as f:
        run = yaml.safe_load(f)
    ds = load_dataset(run['dataset'])
    t_est, p_est, q_est, proc = read_run_bag(os.path.join(args.run_dir, 'record'))
    t_gt, p_gt = read_ground_truth(ds, run['sequence'])

    lever = np.array(ds['ground_truth']['antenna_in_base_link'])
    p_ant = p_est + Rotation.from_quat(q_est).apply(lever)

    inside = (t_gt >= t_est[0]) & (t_gt <= t_est[-1])
    if inside.sum() < 10:
        sys.exit(f'Only {inside.sum()} ground-truth stamps inside the estimate ({t_est[0]:.1f}-{t_est[-1]:.1f} s); '
                 f'ground truth {t_gt[0]:.1f}-{t_gt[-1]:.1f} s')
    t, gt = t_gt[inside], p_gt[inside]
    est = interpolate(t_est, p_ant, t)
    R, tr = align(est, gt, args.align)
    est = est @ R.T + tr
    err = est - gt

    path_len = float(np.sum(np.linalg.norm(np.diff(gt, axis=0), axis=1)))
    summary = {
        'dataset': run['dataset'],
        'sequence': run['sequence'],
        'run': os.path.basename(os.path.normpath(args.run_dir)),
        'alignment': args.align,
        'ground_truth_path_m': path_len,
        'evaluated_duration_s': float(t[-1] - t[0]),
        'ground_truth_coverage': float(inside.mean()),
        'ate_3d_m': stats(np.linalg.norm(err, axis=1)),
        'ate_horizontal_m': stats(np.linalg.norm(err[:, :2], axis=1)),
        'ate_vertical_m': stats(np.abs(err[:, 2])),
        'drift': {f'{d:g}m': drift(est, gt, d) for d in args.drift},
        'processing_time_ms': stats(proc) if len(proc) else None,
    }
    out = os.path.join(args.run_dir, 'eval')
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=2)
    write_tum(os.path.join(out, 'estimate.tum'), t, est)
    write_tum(os.path.join(out, 'ground_truth.tum'), t, gt)
    a = summary['ate_3d_m']
    plot(os.path.join(out, 'report.png'), t, est, gt, err,
         f'{run["dataset"]} {run["sequence"]}: ATE {a["rmse"]:.3f} m RMSE over {path_len:.0f} m')

    print(f'{run["sequence"]}: path {path_len:.1f} m, coverage {100 * inside.mean():.0f} %')
    print(f'  ATE 3D   rmse {a["rmse"]:.3f} m  median {a["median"]:.3f}  max {a["max"]:.3f}')
    print(f'  ATE xy   rmse {summary["ate_horizontal_m"]["rmse"]:.3f} m   z rmse {summary["ate_vertical_m"]["rmse"]:.3f} m')
    for k, v in summary['drift'].items():
        print(f'  drift {k}: ' + (f'{v["percent_mean"]:.2f} % mean ({v["segments"]} segments)' if v else 'path too short'))
    if summary['processing_time_ms']:
        print(f'  processing {summary["processing_time_ms"]["mean"]:.1f} ms mean, {summary["processing_time_ms"]["max"]:.1f} max')
    print(f'  -> {out}')


if __name__ == '__main__':
    main()
