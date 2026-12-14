#!/usr/bin/env python3
"""VineSLAM on a public-dataset sequence: one launch file for every dataset in benchmarks/datasets/.

Started by run.py; by hand:
    ros2 launch benchmarks/vineslam_bench.launch.py dataset:=citrusfarm map_folder:=/tmp/map/ [experiment:=a.yaml,b.yaml]
and play the converted bag with `ros2 bag play <bag> --clock` in another terminal.

Parameters, in order (later ones win):
    config/slam.yaml of the installed vineslam_ros   (the release defaults)
    benchmarks/datasets/<dataset>/vineslam.yaml      (what this robot / dataset needs)
    experiment files                                  (what a run changes)
Topic remappings (`topics`) and the static transforms the bags lack (`static_tfs`) come from
benchmarks/datasets/<dataset>/dataset.yaml.
"""
import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

HERE = os.path.dirname(os.path.abspath(__file__))


def setup(context):
    name = LaunchConfiguration('dataset').perform(context)
    folder = os.path.join(HERE, 'datasets', name)
    with open(os.path.join(folder, 'dataset.yaml')) as f:
        ds = yaml.safe_load(f)
    map_folder = os.path.join(os.path.expanduser(LaunchConfiguration('map_folder').perform(context)), '')
    os.makedirs(map_folder, exist_ok=True)
    experiments = [os.path.abspath(e) for e in LaunchConfiguration('experiment').perform(context).split(',') if e]
    for e in experiments:
        if not os.path.exists(e):
            raise RuntimeError(f'Experiment file {e} not found')

    share = FindPackageShare('vineslam_ros').find('vineslam_ros')
    params = [os.path.join(share, 'config', 'slam.yaml'), os.path.join(folder, 'vineslam.yaml')] + experiments
    sim = {'use_sim_time': True}
    remappings = list(ds['topics'].items())

    actions = [
        Node(package='tf2_ros', executable='static_transform_publisher', name=f'static_tf_{k}',
             arguments=[str(v) for v in tf], parameters=[sim])
        for k, tf in enumerate(ds.get('static_tfs', []))
    ]
    actions.append(
        Node(package='vineslam_ros', executable='vineslam_feature_extractor_node', name='vineslam_feature_extractor',
             output='screen', parameters=params + [sim], remappings=remappings))
    actions.append(
        Node(package='vineslam_ros', executable='vineslam_localization_node', name='vineslam_localization',
             output='screen', parameters=params + [sim, {'topological_map.folder': map_folder}], remappings=remappings,
             # writing the map at shutdown takes longer than the default 5 s
             sigterm_timeout='120', sigkill_timeout='120'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dataset', description='folder in benchmarks/datasets/'),
        DeclareLaunchArgument('map_folder', description='output map folder'),
        DeclareLaunchArgument('experiment', default_value='', description='comma-separated parameter files applied last'),
        OpaqueFunction(function=setup),
    ])
