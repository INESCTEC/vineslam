#!/usr/bin/env python3
"""Run VineSLAM (SLAM mode) on a converted public-dataset sequence and evaluate it.

Usage:
  benchmarks/run.py <dataset> <sequence> [--name label] [--experiment a.yaml ...] [--rate 1.0]
                    [--duration s] [--no-eval] [--rviz]
  benchmarks/run.py citrusfarm 06_14B_Jackal --name baseline

Every run gets its own folder, $VINESLAM_BENCH_DATA/<dataset>/runs/<sequence>/<date>_<name>/, with:
  run.yaml   what was run: dataset, sequence, git commit of this repository (and whether it had
             uncommitted changes), the workspace, experiments, rate, duration
  params/    copies of every parameter file the nodes loaded
  record/    bag with vineslam/localization/pose, vineslam/localization/stats and vineslam/features/stats
  map/       the map VineSLAM wrote at the end
  logs/      vineslam.log, record.log, play.log
  eval/      evaluate.py output (summary.json, report.png, aligned trajectories)

The nodes come from the colcon workspace this repository is in (<ws>/src/vineslam ->
<ws>/install), or from $VINESLAM_WS. Runs use their own ROS domain (ROS_DOMAIN_ID, default 77) on
localhost only, without the machine's DDS configuration file, so they neither see nor disturb other
ROS nodes and do not depend on the machine's network set-up (see bench_env()).
"""

import argparse
import datetime
import os
import shutil
import signal
import subprocess
import sys
import time

import yaml

from download import data_root, load_dataset

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
RECORD_TOPICS = ['/vineslam/localization/pose', '/vineslam/localization/stats', '/vineslam/features/stats']
READY_LINE = 'Topological map is ready'


def git(*args):
    return subprocess.run(['git', '-C', REPO, *args], capture_output=True, text=True).stdout.strip()


def ros_shell(ws):
    setup = os.path.join(ws, 'install', 'setup.bash')
    if not os.path.exists(setup):
        sys.exit(f'{setup} not found: build the workspace (colcon build) or set VINESLAM_WS')
    return f'source /opt/ros/humble/setup.bash && source {setup} && '


def bench_env():
    """ROS environment of the runs: own domain (VINESLAM_BENCH_DOMAIN, default 77), localhost only.

    CYCLONEDDS_URI / FASTRTPS_DEFAULT_PROFILES_FILE are removed: a DDS configuration made for a robot
    network (e.g. one that requires an interface that is down) would stop the nodes from starting,
    and localhost-only with an explicit interface list fails in CycloneDDS."""
    env = dict(os.environ, ROS_DOMAIN_ID=os.environ.get('VINESLAM_BENCH_DOMAIN', '77'), ROS_LOCALHOST_ONLY='1')
    for key in ('CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE'):
        env.pop(key, None)
    return env


def start(cmd, log, env):
    """Start a shell command in its own process group (stopped like Ctrl-C in a terminal)."""
    return subprocess.Popen(['bash', '-c', cmd], stdout=open(log, 'w'), stderr=subprocess.STDOUT, env=env, start_new_session=True)


def stop(proc, timeout):
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dataset')
    ap.add_argument('sequence')
    ap.add_argument('--name', default='run', help='label appended to the run folder')
    ap.add_argument('--experiment', nargs='*', default=[], help='parameter files applied after the dataset one')
    ap.add_argument('--rate', type=float, default=1.0, help='bag play rate')
    ap.add_argument('--duration', type=float, default=0, help='play only the first N seconds (0 = all)')
    ap.add_argument('--no-eval', action='store_true')
    ap.add_argument('--rviz', action='store_true', help='open RViz on the run (left open at the end)')
    args = ap.parse_args()

    ds = load_dataset(args.dataset)
    if args.sequence not in ds['sequences']:
        sys.exit(f'Unknown sequence {args.sequence}')
    bag = os.path.join(data_root(), ds['name'], 'ros2', args.sequence)
    if not os.path.exists(bag):
        sys.exit(f'{bag} not found: run download.py and convert.py first')
    experiments = [os.path.abspath(e) for e in args.experiment]
    ws = os.path.abspath(os.environ.get('VINESLAM_WS', os.path.join(REPO, '..', '..')))
    shell = ros_shell(ws)

    stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    run_dir = os.path.join(data_root(), ds['name'], 'runs', args.sequence, f'{stamp}_{args.name}')
    for sub in ('params', 'logs', 'map'):
        os.makedirs(os.path.join(run_dir, sub))
    for f in [os.path.join(HERE, 'datasets', args.dataset, 'vineslam.yaml')] + experiments:
        shutil.copy(f, os.path.join(run_dir, 'params', os.path.basename(f)))
    run = {
        'dataset': args.dataset,
        'sequence': args.sequence,
        'name': args.name,
        'started': stamp,
        'git_commit': git('rev-parse', 'HEAD'),
        'git_describe': git('describe', '--tags', '--always', '--dirty'),
        'git_uncommitted_changes': bool(git('status', '--porcelain', '--untracked-files=no')),
        'workspace': ws,
        'bag': bag,
        'experiments': experiments,
        'rate': args.rate,
        'duration': args.duration,
    }
    with open(os.path.join(run_dir, 'run.yaml'), 'w') as f:
        yaml.safe_dump(run, f, sort_keys=False)
    shutil.copy(subprocess.run(['bash', '-c', shell + 'ros2 pkg prefix vineslam_ros'], capture_output=True, text=True).stdout.strip()
                + '/share/vineslam_ros/config/slam.yaml', os.path.join(run_dir, 'params', 'slam.yaml'))
    print(f'Run folder: {run_dir}  ({run["git_describe"]})')

    env = bench_env()
    logs = os.path.join(run_dir, 'logs')
    launch_cmd = f'ros2 launch {HERE}/vineslam_bench.launch.py dataset:={args.dataset} map_folder:={run_dir}/map/'
    if experiments:
        launch_cmd += ' experiment:=' + ','.join(experiments)
    launch = start(shell + launch_cmd, os.path.join(logs, 'vineslam.log'), env)
    if args.rviz:
        start(shell + 'rviz2 -d $(ros2 pkg prefix vineslam_ros)/share/vineslam_ros/config/vineslam.rviz '
              '--ros-args -p use_sim_time:=true', os.path.join(logs, 'rviz.log'), env)
    record = play = None
    try:
        # The localization node builds its map look-up table before processing: wait for it
        t0 = time.time()
        while READY_LINE not in open(os.path.join(logs, 'vineslam.log')).read():
            if launch.poll() is not None:
                sys.exit(f'VineSLAM stopped during start-up, see {logs}/vineslam.log')
            if time.time() - t0 > 600:
                sys.exit('VineSLAM not ready after 600 s')
            time.sleep(2)
        print(f'VineSLAM ready ({time.time() - t0:.0f} s); recording and playing the bag')
        record = start(shell + f'ros2 bag record -s mcap -o {run_dir}/record ' + ' '.join(RECORD_TOPICS), os.path.join(logs, 'record.log'), env)
        time.sleep(3)
        play_cmd = f'ros2 bag play {bag} --clock --rate {args.rate}'
        if args.duration > 0:
            play_cmd = f'timeout -s INT {args.duration / args.rate:.0f} ' + play_cmd
        play = start(shell + play_cmd, os.path.join(logs, 'play.log'), env)
        play.wait()
        time.sleep(5)  # last scans
    except KeyboardInterrupt:
        print('Interrupted: stopping')
    finally:
        for p, timeout in ((play, 10), (record, 30), (launch, 150)):
            if p:
                stop(p, timeout)
    print('VineSLAM stopped')

    if not args.no_eval:
        subprocess.run([sys.executable, os.path.join(HERE, 'evaluate.py'), run_dir])


if __name__ == '__main__':
    main()
