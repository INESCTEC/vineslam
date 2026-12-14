#!/usr/bin/env python3
"""Draw the map of a run, for the README or a report.

Usage:
  benchmarks/figures.py <run_dir> [--out <folder>] [--prefix name]

Reads the map VineSLAM saved in <run_dir>/map (output_map/map_keyframes.ply: keyframe point cloud
at the final poses; keyframes.txt: the final keyframe poses) and writes, to <run_dir>/eval by default:
  <prefix>map_top.png      top view, points coloured by height, with the keyframe trajectory
  <prefix>map_3d.png       oblique 3D view of the same map
The trajectory against the ground truth is in report.png (evaluate.py).
"""

import argparse
import os

import numpy as np


def read_ply_xyz(path):
    """Points of an ASCII or binary little-endian PLY with float x y z as its first properties."""
    with open(path, 'rb') as f:
        header = []
        while True:
            line = f.readline().decode('ascii').strip()
            header.append(line)
            if line == 'end_header':
                break
        n = next(int(l.split()[2]) for l in header if l.startswith('element vertex'))
        props = [l.split()[2] for l in header if l.startswith('property')]
        if 'format ascii' in ' '.join(header):
            data = np.loadtxt(f, max_rows=n, usecols=(0, 1, 2), dtype=np.float32)
        else:
            data = np.fromfile(f, dtype='<f4', count=n * len(props)).reshape(n, len(props))[:, :3]
    return data


def read_keyframes(path):
    rows = [l.split() for l in open(path) if l.strip() and not l.startswith('#')]
    return np.array([[float(r[2]), float(r[3]), float(r[4])] for r in rows])


def height_colours(z):
    lo, hi = np.percentile(z, [2, 98])
    return np.clip((z - lo) / max(hi - lo, 1e-6), 0, 1)


def oblique(p, azim_deg, elev_deg):
    """Orthographic view from azimuth azim_deg (about z) and elevation elev_deg above the ground:
    returns screen u, v and the depth (larger = farther from the viewer)."""
    a, e = np.radians(azim_deg), np.radians(elev_deg)
    x = p[:, 0] * np.cos(a) - p[:, 1] * np.sin(a)
    y = p[:, 0] * np.sin(a) + p[:, 1] * np.cos(a)
    return x, y * np.sin(e) + p[:, 2] * np.cos(e), y * np.cos(e) - p[:, 2] * np.sin(e)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir')
    ap.add_argument('--out', help='output folder (default <run_dir>/eval)')
    ap.add_argument('--prefix', default='', help='prefix of the file names')
    ap.add_argument('--max-points', type=int, default=400000, help='subsample the cloud above this')
    ap.add_argument('--crop', type=float, default=25.0, help='keep points this close to the trajectory [m] (0 = all)')
    ap.add_argument('--azim', type=float, default=30.0, help='oblique view: azimuth [deg]')
    ap.add_argument('--elev', type=float, default=35.0, help='oblique view: elevation [deg]')
    args = ap.parse_args()

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    out = args.out or os.path.join(args.run_dir, 'eval')
    os.makedirs(out, exist_ok=True)
    pts = read_ply_xyz(os.path.join(args.run_dir, 'map', 'output_map', 'map_keyframes.ply'))
    traj = read_keyframes(os.path.join(args.run_dir, 'map', 'keyframes.txt'))
    if args.crop > 0:
        from scipy.spatial import cKDTree
        near, _ = cKDTree(traj[:, :2]).query(pts[:, :2], distance_upper_bound=args.crop)
        pts = pts[np.isfinite(near)]
    if len(pts) > args.max_points:
        pts = pts[np.random.default_rng(0).choice(len(pts), args.max_points, replace=False)]
    # draw low points first so the canopy stays on top in the top view
    pts = pts[np.argsort(pts[:, 2])]
    c = height_colours(pts[:, 2])

    fig, ax = plt.subplots(figsize=(8, 8))
    ax.scatter(pts[:, 0], pts[:, 1], c=c, cmap='viridis', s=0.15, linewidths=0, rasterized=True)
    ax.plot(traj[:, 0], traj[:, 1], color='#d62728', lw=1.6, label='VineSLAM trajectory')
    ax.set_aspect('equal')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.legend(loc='best')
    ax.grid(alpha=0.2)
    fig.tight_layout()
    top = os.path.join(out, f'{args.prefix}map_top.png')
    fig.savefig(top, dpi=150)
    plt.close(fig)

    # oblique view: own orthographic projection (no mplot3d), far points drawn first
    u_p, v_p, d_p = oblique(pts, args.azim, args.elev)
    u_t, v_t, _ = oblique(traj, args.azim, args.elev)
    order = np.argsort(-d_p)
    fig, ax = plt.subplots(figsize=(10, 6))
    ax.scatter(u_p[order], v_p[order], c=c[order], cmap='viridis', s=0.12, linewidths=0, rasterized=True)
    ax.plot(u_t, v_t + 0.05, color='#d62728', lw=1.4)
    ax.set_aspect('equal')
    ax.set_axis_off()
    fig.tight_layout()
    view = os.path.join(out, f'{args.prefix}map_3d.png')
    fig.savefig(view, dpi=150, bbox_inches='tight')
    plt.close(fig)
    print(top)
    print(view)


if __name__ == '__main__':
    main()
