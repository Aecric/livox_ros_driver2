import json
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

################### user configure parameters for ros2 start ###################
xfer_format   = 1    # 0-Pointcloud2(PointXYZRTL), 1-customized pointcloud format + PointCloud2
multi_topic   = 1    # Per-IP point clouds when pointcloud_merge is disabled
data_src      = 0    # 0-lidar, others-Invalid data src
publish_freq  = 10.0 # frequency of publish, 5.0, 10.0, 20.0, 50.0, etc.
output_type   = 0
frame_id      = 'livox_frame'
lvx_file_path = '/home/livox/livox_test.lvx'
cmdline_bd_code = 'livox0000000001'
qos_lidar      = 'reliable'    # QoS for /livox/lidar*      : 'reliable' or 'best_effort'
qos_pointcloud = 'best_effort' # QoS for /livox/pointcloud* : 'reliable' or 'best_effort'
qos_imu        = 'reliable'    # QoS for /livox/imu*        : 'reliable' or 'best_effort'
rt_scheduling  = True  # promote packet-processing/poll threads to SCHED_FIFO
rt_priority    = 60    # SCHED_FIFO priority when rt_scheduling is enabled
max_queue_age_ms = 200 # drop oldest raw packets once queue lags this far behind

cur_path = os.path.split(os.path.realpath(__file__))[0] + '/'
cur_config_path = os.path.join(cur_path, '../config')
dual_config_path = os.path.join(cur_config_path, 'mixed_MID360_MID360l_VIR_config.json')
################### user configure parameters for ros2 end #####################


def _make_driver_params(config_path):
    return [
        {"xfer_format": xfer_format},
        {"multi_topic": multi_topic},
        {"data_src": data_src},
        {"publish_freq": publish_freq},
        {"output_data_type": output_type},
        {"frame_id": frame_id},
        {"lvx_file_path": lvx_file_path},
        {"user_config_path": config_path},
        {"cmdline_input_bd_code": cmdline_bd_code},
        {"qos_lidar": qos_lidar},
        {"qos_pointcloud": qos_pointcloud},
        {"qos_imu": qos_imu},
        {"rt_scheduling": rt_scheduling},
        {"rt_priority": rt_priority},
        {"max_queue_age_ms": max_queue_age_ms},
    ]


def _launch_driver(context):
    config_path = os.path.abspath(LaunchConfiguration('user_config_path').perform(context))
    with open(config_path, encoding='utf-8') as config_file:
        config = json.load(config_file)
    # Merged mode routes the primary IMU in the driver. Preserve the same
    # downstream topic when running with independent point clouds.
    remappings = []
    if not config.get('pointcloud_merge', {}).get('enabled', False):
        primary_ip = config['MID360']['host_net_info'][0]['lidar_ip'][0]
        remappings.append(('livox/imu_' + primary_ip.replace('.', '_'), 'livox/imu'))

    dual_driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_dual_publisher',
        output='screen',
        parameters=_make_driver_params(config_path),
        remappings=remappings,
    )
    return [dual_driver]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('user_config_path', default_value=dual_config_path),
        OpaqueFunction(function=_launch_driver),
    ])
