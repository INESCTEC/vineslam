#!/usr/bin/env python3
"""Convert the downloaded ROS 1 bags of a sequence into one ROS 2 bag (MCAP) with only the topics VineSLAM uses.

Usage:
  benchmarks/convert.py <dataset> <sequence> [<sequence> ...] [--delete-raw]
  benchmarks/convert.py citrusfarm 06_14B_Jackal

Reads $VINESLAM_BENCH_DATA/<dataset>/raw/<sequence>/*.bag (from download.py) and writes
$VINESLAM_BENCH_DATA/<dataset>/ros2/<sequence>/ (one MCAP bag): the topics listed under `topics`
in benchmarks/datasets/<dataset>/dataset.yaml plus /tf and /tf_static if the bags have them.
The ROS 1 messages are converted to their ROS 2 Humble definitions (rosbags-convert).
With --delete-raw the ROS 1 bags are deleted after a successful conversion (saves disk).
"""

import argparse
import glob
import os
import shutil
import subprocess
import sys

import yaml

from download import data_root, load_dataset

HUMBLE_METADATA_VERSION = 5


def humble_metadata(bag):
    """Rewrite metadata.yaml in the version ROS 2 Humble reads (rosbags-convert writes a newer one:
    `ros2 bag info/play` on Humble fail with "yaml-cpp: bad conversion")."""
    path = os.path.join(bag, 'metadata.yaml')
    with open(path) as f:
        meta = yaml.safe_load(f)
    info = meta['rosbag2_bagfile_information']
    if info['version'] <= HUMBLE_METADATA_VERSION:
        return False
    info['version'] = HUMBLE_METADATA_VERSION
    for key in ('custom_data', 'ros_distro'):
        info.pop(key, None)
    for t in info['topics_with_message_count']:
        tm = t['topic_metadata']
        tm.pop('type_description_hash', None)
        if not isinstance(tm.get('offered_qos_profiles'), str):
            tm['offered_qos_profiles'] = ''
    with open(path, 'w') as f:
        yaml.safe_dump(meta, f, sort_keys=False)
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dataset')
    ap.add_argument('sequences', nargs='+')
    ap.add_argument('--delete-raw', action='store_true', help='delete the ROS 1 bags after converting')
    args = ap.parse_args()

    if not shutil.which('rosbags-convert'):
        sys.exit('rosbags-convert not found: pip install rosbags')
    ds = load_dataset(args.dataset)
    root = os.path.join(data_root(), ds['name'])
    topics = sorted(set(ds['topics'].values()) | {'/tf', '/tf_static'})

    for seq in args.sequences:
        dst = os.path.join(root, 'ros2', seq)
        if os.path.exists(dst):
            fixed = humble_metadata(dst)
            print(f'{seq}: {dst} exists, skipped (delete it to convert again)' + ('; metadata.yaml rewritten for Humble' if fixed else ''))
            continue
        src = sorted(glob.glob(os.path.join(root, 'raw', seq, '*.bag')))
        if not src:
            sys.exit(f'{seq}: no bags in {os.path.join(root, "raw", seq)}; run download.py first')
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        cmd = ['rosbags-convert', '--src', *src, '--dst', dst, '--dst-storage', 'mcap',
               '--dst-typestore', 'ros2_humble', '--include-topic', *topics]
        print(f'{seq}: ' + ' '.join(cmd))
        if subprocess.run(cmd).returncode != 0:
            shutil.rmtree(dst, ignore_errors=True)
            sys.exit(f'{seq}: conversion failed')
        humble_metadata(dst)
        if args.delete_raw:
            for f in src:
                os.remove(f)
        print(f'{seq}: done ({dst})')


if __name__ == '__main__':
    main()
