#!/usr/bin/env python3
"""Reads the files of vineslam_monitor_node (one .jsonl.gz per window) and prints, per window, the summary
(status time, CPU / RAM, rates, processing times, IMU tilt) and the events.

    monitor_report.py [folder_or_files ...] [--since 2026-11-11T14:00] [--until ...] [--events-only] [--all-logs]

Default folder: ~/.ros/vineslam_monitor (the node's default output_dir). Files cut by a crash are read up to
their last flush. Times are UTC, as the file names.
"""
import argparse
import datetime as dt
import gzip
import json
import os
import sys
import zlib


def utc(t):
    return dt.datetime.fromtimestamp(t, dt.timezone.utc).strftime('%Y-%m-%d %H:%M:%S')


def read_lines(path):
    """JSON lines of a gzip file, tolerating a truncated end (crash before the file was closed)."""
    lines = []
    try:
        with gzip.open(path, 'rt') as f:
            for line in f:
                lines.append(line)
    except (EOFError, OSError, zlib.error):
        pass  # truncated: keep what was flushed
    out = []
    for line in lines:
        try:
            out.append(json.loads(line))
        except json.JSONDecodeError:
            pass  # last line cut in the middle
    return out


def files_of(paths):
    found = []
    for p in paths:
        p = os.path.expanduser(p)
        if os.path.isdir(p):
            for root, _, names in os.walk(p):
                found += [os.path.join(root, n) for n in names if n.endswith('.jsonl.gz')]
        elif p.endswith('.jsonl.gz'):
            found.append(p)
    # <day>/<HHMMSS>Z[.n].jsonl.gz: path order is chronological
    return sorted(found)


def fmt(v, unit='', digits=1):
    if v is None:
        return '-'
    return f'{v:.{digits}f}{unit}'


def describe_event(e):
    k = e.get('kind')
    if k == 'status':
        before = ''
        if e.get('previous_s') is not None:
            reasons = ', '.join(f"{r['reason']} {fmt(r['s'], ' s', 0)}" for r in (e.get('previous_reasons') or [])[:3] if r['reason'] != 'OK')
            before = f"  [after {fmt(e['previous_s'], ' s', 0)} of {e['from']}" + (f": {reasons}" if reasons else '') + ']'
        return f"status {e['from']} -> {e['to']}: {e.get('message', '')}{before}"
    if k == 'state':
        return f"state {e['from'] or '-'} -> {e['to']}"
    if k == 'log':
        return f"{e['level']} [{e['name']}] {e['msg']}"
    if k in ('process_started', 'process_stopped', 'process_restarted'):
        return f"{k} {e['name']} (pid {e['old_pid']} -> {e['pid']})"
    if k in ('sensor_stopped', 'sensor_resumed'):
        return f"{k} {e['topic']}"
    if k in ('imu_tilt_bias', 'imu_tilt_bias_cleared'):
        return f"{k}: median correction roll {fmt(e.get('median_roll_deg'), ' deg')} pitch {fmt(e.get('median_pitch_deg'), ' deg')} ({e.get('corrections')} corrections)"
    if k == 'pose_jump':
        return f"pose jump {fmt(e.get('distance'), ' m', 2)}"
    return json.dumps({x: y for x, y in e.items() if x not in ('type', 't', 'ros_t')})


def window_from_samples(samples):
    """Summary of a window without a summary line (monitor killed): status time from the samples."""
    status = {}
    for s in samples:
        level = s.get('loc', {}).get('level', 'NONE')
        status[level] = status.get(level, 0.0) + (s.get('dt') or 0.0)
    return {'status_s': status, 'samples': len(samples)}


def report(path, args):
    lines = read_lines(path)
    if not lines:
        print(f'{path}: empty or unreadable')
        return
    header = next((l for l in lines if l['type'] == 'header'), {})
    samples = [l for l in lines if l['type'] == 'sample']
    events = [l for l in lines if l['type'] == 'event']
    summary = next((l for l in lines if l['type'] == 'summary'), None)
    t0 = header.get('t') or lines[0].get('t')
    if args.since and t0 < args.since or args.until and t0 > args.until:
        return
    if args.events_only and not events:
        return

    print(f"\n=== {utc(t0)} UTC  {os.path.relpath(path, os.path.dirname(os.path.dirname(path)))}  host {header.get('host', '?')}" + ('' if summary else '  (no summary: monitor stopped abruptly)'))
    if not args.events_only:
        s = summary or window_from_samples(samples)
        total = sum(v for v in s.get('status_s', {}).values() if v) or 1.0
        status = '  '.join(f"{k} {v:.0f} s ({100 * v / total:.0f} %)" for k, v in sorted(s.get('status_s', {}).items()) if v)
        print(f"  status      {status or '-'}")
        for r in (summary or {}).get('status_reasons', [])[:5]:
            if r['reason'] != 'OK' and r['s'] and r['s'] >= 1:
                print(f"    {r['s']:>5.0f} s  {r.get('level', ''):<5} {r['reason']}")
        if summary:
            sy = summary['sys']
            print(f"  machine     CPU {fmt(sy.get('cpu_mean'), ' %')} mean / {fmt(sy.get('cpu_max'), ' %')} max, load {fmt(sy.get('load1_max'))} max, "
                  f"RAM {fmt(sy.get('mem_used_max_mb'), ' MB', 0)} max, {fmt(sy.get('temp_max_c'), ' C')} max" + (f", THROTTLED 0x{sy['throttled']:x}" if sy.get('throttled') else ''))
            for name, p in summary['proc'].items():
                print(f"  {name:<34} CPU {fmt(p.get('cpu_mean'), ' %')} mean / {fmt(p.get('cpu_max'), ' %')} max, RSS {fmt(p.get('rss_max_mb'), ' MB')} max")
            for topic, r in summary['rates'].items():
                print(f"  {topic:<34} {fmt(r.get('hz_mean'), ' Hz')} mean, {fmt(r.get('hz_min'), ' Hz')} min, {r.get('messages')} messages")
            li = summary.get('lidar')
            if li:
                lost = f", {li['skipped']:.0f} skipped / {li['incomplete']:.0f} incomplete (not processed)" if li.get('skipped') or li.get('incomplete') else ''
                print(f"  {'LiDAR (scans processed)':<34} {fmt(li.get('hz_mean'), ' Hz')} mean, {fmt(li.get('hz_min'), ' Hz')} min, {li.get('scans')} scans{lost}")
            loc = summary['loc']
            pm, sm, pa = loc.get('proc_ms') or {}, loc.get('scan_to_map_ms') or {}, loc.get('pose_age_ms') or {}
            print(f"  localization {loc.get('updates')} updates, {fmt(loc.get('distance_m'), ' m')}; processing p50 {fmt(pm.get('p50'), ' ms')} p95 {fmt(pm.get('p95'), ' ms')} max {fmt(pm.get('max'), ' ms')}; "
                  f"scan-to-map p95 {fmt(sm.get('p95'), ' ms')}; pose age p95 {fmt(pa.get('p95'), ' ms', 0)}")
            counts = {k.split('/')[-1]: v for k, v in (loc.get('counts') or {}).items() if k.startswith('scan_to_map/') and v}
            if counts:
                print('  scan-to-map ' + ', '.join(f'{v:.0f} {k}' for k, v in counts.items()))
            tilt = loc.get('tilt') or {}
            if tilt:
                print(f"  IMU tilt    median correction roll {fmt(tilt.get('droll_deg_median'), ' deg', 2)} pitch {fmt(tilt.get('dpitch_deg_median'), ' deg', 2)}" + ('  BIASED' if tilt.get('biased') else ''))
            if summary.get('events_dropped'):
                print(f"  ({summary['events_dropped']} events dropped: max_events_per_window)")
            repeated = [l for l in summary.get('logs', []) if l['count'] > 1 or args.all_logs]
            for l in sorted(repeated, key=lambda x: -x['count']):
                print(f"  log x{l['count']:<4} {l['level']} [{l['name']}] {l['msg']}")
    for e in events:
        print(f"  {utc(e['t'])[11:]}  {describe_event(e)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('paths', nargs='*', default=['~/.ros/vineslam_monitor'])
    parser.add_argument('--since', help='UTC, e.g. 2026-11-11T14:00')
    parser.add_argument('--until', help='UTC')
    parser.add_argument('--events-only', action='store_true', help='only the windows with events, only the events')
    parser.add_argument('--all-logs', action='store_true', help='also the WARN / ERROR seen once (they are in the events anyway)')
    args = parser.parse_args()
    for name in ('since', 'until'):
        v = getattr(args, name)
        if v:
            setattr(args, name, dt.datetime.fromisoformat(v).replace(tzinfo=dt.timezone.utc).timestamp())
    files = files_of(args.paths)
    if not files:
        sys.exit(f'No monitor files in {args.paths}')
    for f in files:
        report(f, args)


if __name__ == '__main__':
    main()
