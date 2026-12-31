"""Start the dual driver with separate raw outputs and online calibration."""

import json
from pathlib import Path
import tempfile

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, Shutdown)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


HERE = Path(__file__).resolve().parent
CONFIG = HERE.parent / 'config'


def calibration_directory():
    # Locate a checkout when launched from there or from its local install/.
    # A system package can be read-only, so keep results out of share/.
    for start in (Path.cwd(), HERE):
        for root in (start, *start.parents):
            if (root / 'package_ROS2.xml').is_file() and (root / 'config/dual_calibration.json').is_file():
                return root / 'config'
    return None


def start(context):
    source = Path(LaunchConfiguration('user_config_path').perform(context)).expanduser().resolve()
    actions = []
    if IfCondition(LaunchConfiguration('start_driver')).evaluate(context):
        config = json.loads(source.read_text(encoding='utf-8'))
        if config['lidar_summary_info'].get('explicit_ip_only') is not True:
            raise ValueError('Calibration requires explicit_ip_only=true')
        raw = source
        if config['pointcloud_merge']['enabled']:
            # Also support the normal merged driver JSON as an explicit override.
            config['pointcloud_merge']['enabled'] = False
            directory = tempfile.TemporaryDirectory(prefix='livox-calibration-')
            raw = Path(directory.name) / 'raw.json'
            raw.write_text(json.dumps(config), encoding='utf-8')
            actions.append(RegisterEventHandler(
                OnShutdown(on_shutdown=lambda event, ctx: directory.cleanup())))
        driver = HERE / 'msg_MID360_MID360l_VIR_launch.py'
        actions.append(GroupAction(actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(driver)),
            launch_arguments={'user_config_path': str(raw)}.items())]))

    actions += [
        Node(package='livox_ros_driver2', executable='livox_dual_calibration', output='screen',
             additional_env={'OPENBLAS_NUM_THREADS': '1', 'PYTHONNOUSERSITE': '1'},
             on_exit=Shutdown(reason='Calibration exited'),
             parameters=[{'user_config_path': str(source),
                          'output_path': LaunchConfiguration('output_path'),
                          'min_range_m': float(LaunchConfiguration('min_range_m').perform(context)),
                          'max_range_m': float(LaunchConfiguration('max_range_m').perform(context))}]),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', str(CONFIG / 'dual_calibration.rviz')],
             remappings=[('/tf', '/livox_calibration/tf')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]
    return actions


def generate_launch_description():
    checkout = calibration_directory()
    source = (checkout or CONFIG) / 'dual_calibration.json'
    output = (checkout or Path.cwd() / 'config') / 'livox_dual_calibrated.json'
    return LaunchDescription([
        DeclareLaunchArgument('user_config_path', default_value=str(source)),
        DeclareLaunchArgument('output_path', default_value=str(output)),
        DeclareLaunchArgument('start_driver', default_value='true',
                              description='Set false to subscribe to existing per-IP clouds'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('min_range_m', default_value='1.0'),
        DeclareLaunchArgument('max_range_m', default_value='15.0'),
        OpaqueFunction(function=start),
    ])
