#!/usr/bin/env python3
"""Download the bags of a public dataset that VineSLAM needs, and its ground truth.

Usage:
  benchmarks/download.py <dataset> <sequence> [<sequence> ...]
  benchmarks/download.py citrusfarm 06_14B_Jackal

Reads benchmarks/datasets/<dataset>/dataset.yaml. Files go to
$VINESLAM_BENCH_DATA/<dataset>/raw/<sequence>/ (default VINESLAM_BENCH_DATA=~/datasets).
Downloads resume where they stopped; every bag is checked against the md5 published by the
dataset authors, and a file already downloaded with the right md5 is not downloaded again.
"""

import argparse
import hashlib
import os
import sys
import urllib.request

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CHUNK = 8 * 1024 * 1024


def data_root():
    return os.path.expanduser(os.environ.get('VINESLAM_BENCH_DATA', '~/datasets'))


def load_dataset(name):
    path = os.path.join(HERE, 'datasets', name, 'dataset.yaml')
    if not os.path.exists(path):
        sys.exit(f'Unknown dataset {name}: {path} not found')
    with open(path) as f:
        return yaml.safe_load(f)


def md5sum(path):
    h = hashlib.md5()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(CHUNK), b''):
            h.update(block)
    return h.hexdigest()


def fetch(url, dest):
    """Download url to dest, resuming a partial dest.part."""
    part = dest + '.part'
    done = os.path.getsize(part) if os.path.exists(part) else 0
    req = urllib.request.Request(url, headers={'Range': f'bytes={done}-'} if done else {})
    with urllib.request.urlopen(req, timeout=60) as r:
        if done and r.status != 206:
            done = 0  # server ignored the range: start again
        total = done + int(r.headers.get('Content-Length', 0))
        with open(part, 'ab' if done else 'wb') as f:
            while True:
                block = r.read(CHUNK)
                if not block:
                    break
                f.write(block)
                done += len(block)
                if total:
                    print(f'\r  {os.path.basename(dest)}: {done / 1e9:.2f} / {total / 1e9:.2f} GB', end='', flush=True)
    print()
    os.replace(part, dest)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dataset')
    ap.add_argument('sequences', nargs='+')
    args = ap.parse_args()

    ds = load_dataset(args.dataset)
    dl = ds['download']
    root = os.path.join(data_root(), ds['name'])
    os.makedirs(root, exist_ok=True)

    list_path = os.path.join(root, 'dataset_file_list.yaml')
    if not os.path.exists(list_path):
        fetch(dl['file_list'], list_path)
    with open(list_path) as f:
        file_list = next(iter(yaml.safe_load(f).values()))

    for seq in args.sequences:
        if seq not in ds['sequences']:
            sys.exit(f'Unknown sequence {seq}; {args.dataset} has {", ".join(ds["sequences"])}')
        out = os.path.join(root, 'raw', seq)
        os.makedirs(out, exist_ok=True)
        bags = {n: v['md5'] for n, v in file_list[seq].items() if n.startswith(tuple(dl['bag_prefixes']))}
        print(f'{seq}: {len(bags)} bags')
        for name, md5 in sorted(bags.items()):
            dest = os.path.join(out, name)
            if os.path.exists(dest) and md5sum(dest) == md5:
                print(f'  {name}: already downloaded')
                continue
            fetch(f'{dl["base_url"]}/{seq}/{name}', dest)
            got = md5sum(dest)
            if got != md5:
                os.remove(dest)
                sys.exit(f'  {name}: md5 {got} != {md5}; removed, run again')
        gt = dl['ground_truth'].format(sequence=seq)
        dest = os.path.join(root, gt)
        os.makedirs(os.path.dirname(dest), exist_ok=True)
        if not os.path.exists(dest):
            fetch(f'{dl["base_url"]}/{gt}', dest)
        print(f'{seq}: done ({out})')


if __name__ == '__main__':
    main()
