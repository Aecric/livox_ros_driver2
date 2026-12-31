# Livox ROS Driver 2

Livox ROS Driver 2 is the 2nd-generation driver package used to connect LiDAR products produced by Livox, applicable for ROS (noetic recommended) and ROS2 (foxy or humble recommended).

  **Note :**

  As a debugging tool, Livox ROS Driver is not recommended for mass production but limited to test scenarios. You should optimize the code based on the original source to meet your various needs.

## 1. Preparation

### 1.1 OS requirements

  * Ubuntu 18.04 for ROS Melodic;
  * Ubuntu 20.04 for ROS Noetic and ROS2 Foxy;
  * Ubuntu 22.04 for ROS2 Humble;
  * Ubuntu 24.04 for ROS 2 Jazzy;

  **Tips:**

  Colcon is a build tool used in ROS2.

  How to install colcon: [Colcon installation instructions](https://docs.ros.org/en/foxy/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html)

### 1.2 Install ROS & ROS2

For ROS Melodic installation, please refer to:
[ROS Melodic installation instructions](https://wiki.ros.org/melodic/Installation)

For ROS Noetic installation, please refer to:
[ROS Noetic installation instructions](https://wiki.ros.org/noetic/Installation)

For ROS2 Foxy installation, please refer to:
[ROS Foxy installation instructions](https://docs.ros.org/en/foxy/Installation/Ubuntu-Install-Debians.html)

For ROS2 Humble installation, please refer to:
[ROS Humble installation instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html)

For ROS2 Jazzy installation, please refer to:
[ROS Jazzy installation instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debians.html)


Desktop-Full installation is recommend.

## 2. Build & Run Livox ROS Driver 2

### 2.1 Clone Livox ROS Driver 2 source code:

```shell
git clone https://github.com/Livox-SDK/livox_ros_driver2.git ws_livox/src/livox_ros_driver2
```

  **Note :**

  Be sure to clone the source code in a '[work_space]/src/' folder (as shown above), otherwise compilation errors will occur due to the compilation tool restriction.

### 2.2 Build & install the Livox-SDK2

  **Note :**

  Please follow the guidance of installation in the [Livox-SDK2/README.md](https://github.com/Livox-SDK/Livox-SDK2/blob/master/README.md)

#### ROS 2 with MID360 and Mid360L on separate network interfaces

For fixed IPs, place the official SDK source next to this package before building.
The ROS 2 build applies the fixed-IP patch to a private copy in the build directory.
It leaves the SDK checkout and system libraries unchanged.

```sh
git clone https://github.com/Livox-SDK/Livox-SDK2.git ../Livox-SDK2
git -C ../Livox-SDK2 checkout c0796f04c143143899c87a773d9f6b7136453c0b
```

You can also pass `-DLIVOX_SDK2_SOURCE_DIR=/path/to/Livox-SDK2` to CMake.
The Docker package build applies the same patch. A stock SDK alone supports the
original launch files, but the driver rejects fixed-IP mode with that SDK.

After building and sourcing the workspace, run

```sh
ros2 launch livox_ros_driver2 msg_MID360_MID360l_VIR_launch.py
```

This file starts one driver. The default configuration is
[`mixed_MID360_MID360l_VIR_config.json`](config/mixed_MID360_MID360l_VIR_config.json).
Configure both local interface addresses before starting. Each `host_net_info`
entry pairs a local `host_ip` with a list of `lidar_ip` addresses. These must
match `lidar_configs[].ip` exactly. With `lidar_summary_info.explicit_ip_only`
enabled, the driver configures each device by unicast, retries unacknowledged
network settings once per second, and skips UDP discovery on port 56000.

#### In-driver point cloud merging

The ROS 2 dual-lidar configuration enables `pointcloud_merge.enabled`. Omit
the section or set `enabled` to `false` for independent per-IP point clouds
with this launch file. To load an edited JSON file at startup without rebuilding,
run the following from the package directory.

```sh
ros2 launch livox_ros_driver2 msg_MID360_MID360l_VIR_launch.py \
  user_config_path:="$PWD/config/mixed_MID360_MID360l_VIR_config.json"
```

- Set `primary_ip` and `secondary_ip` to the two fixed lidar IPs. The primary
  lidar defines the output frame. Device list order does not affect the transform.
- Set `secondary_to_primary` to the secondary pose in the primary frame.
  Translation fields `x_m`, `y_m`, `z_m` use metres. Rotation fields
  `roll_deg`, `pitch_deg`, `yaw_deg` use degrees. The driver computes
  `p_primary = Rz(yaw) Ry(pitch) Rx(roll) p_secondary + translation` while
  decoding. Leave both device `extrinsic_parameter` entries at zero.
- `max_sync_diff_ms` limits the difference between scan start times (default 80 ms).
  An unmatched older scan is discarded. If a device stops sending scans for
  `fallback_timeout_ms` (default 500 ms), the remaining device continues in
  primary coordinates. Set the timeout to 0 to require pairs.
- The driver merges by absolute point time before queuing a single frame.
  `/livox/lidar` (CustomMsg) and `/livox/pointcloud` (PointCloud2) share its
  time base. The primary IMU publishes on `/livox/imu` and the secondary IMU
  keeps its per-IP topic. Restart the driver after editing the JSON.

#### Online dual-lidar calibration (ROS 2)

This tool estimates the secondary pose in the primary frame from live data.
It refines the mounting estimate in `pointcloud_merge.secondary_to_primary`.
Start with measured offsets and approximate angles. Keep both device extrinsics
at zero. The tool rejects corrections over 0.5 m or 10 degrees. Smaller initial
errors can also lead to a wrong local minimum in repetitive scenes.

1. Park the rig where **both** sensors see several surfaces, such as two
   non-parallel walls and a floor or ceiling. Keep the rig stationary throughout
   the measurement. Avoid moving traffic and large reflective surfaces.
2. Stop the normal driver before starting calibration. For a source build,
   install the runtime dependencies including `python3-numpy`, `python3-scipy`
   and `ros-$ROS_DISTRO-std-srvs`, then source the workspace in each terminal.
   RViz is optional. Run the following command from the repository root.

```sh
ros2 launch livox_ros_driver2 calibrate_dual_lidar.launch.py rviz:=true
```

The default input [`config/dual_calibration.json`](config/dual_calibration.json)
contains the fixed IPs and initial pose with merging disabled. Edit this file
to match your installation. The launch looks for the checkout above the working
directory or the launch file, then falls back to the packaged config. An explicit
`user_config_path` with merging enabled is used through a temporary raw copy.
Use `start_driver:=false` if both
raw `/livox/pointcloud_<ip_with_underscores>` topics are already available.
Omit `rviz:=true` on a headless host. The defaults `min_range_m:=1.0` and
`max_range_m:=15.0` exclude nearby hardware and distant returns.

3. Check the terminal or `ros2 topic echo /livox_calibration/status`. In RViz,
   green is primary, red is transformed secondary. Toggle **Initial pose** for
   the original secondary estimate in yellow. Check alignment at both near and
   distant edges. The preview axes use `/livox_calibration/tf` only.

| State | Meaning |
| --- | --- |
| `WAITING` | Check both per-IP topics and `max_sync_diff_ms` in the JSON. |
| `COLLECTING` | Collecting independent estimates. Keep still. |
| `REJECTED` | See the reason in the status message. Check initial pose, overlap and scene geometry. |
| `READY` | Three consecutive estimates agree within 2 cm and 0.2 degrees. Verify the overlay before saving. |

Each window contains ten scan pairs. The solver fits a robust two-scale
point-to-plane ICP transform using six pairs and tests it on the remaining
four. The status reports the latest window's fraction of secondary returns
matched within 12 cm (`overlap`) and point-to-plane error in millimetres
(`plane_rmse_mm`) alongside the initial values. These measure local fit.
Check repeatability in another scene to assess the physical calibration.

4. While the scans are live and the status is `READY`, save the mean pose
   from a second terminal. The default output is `config/livox_dual_calibrated.json`
   in the checkout, or under the working directory for a standalone package.
   Pass `output_path:=/path/to/new.json` to choose a different file.
   Saving creates a complete JSON with merging enabled and never overwrites a
   file. A rejected window or a two-second data timeout invalidates the result.

```sh
ros2 service call /livox_calibration/save std_srvs/srv/Trigger '{}'
```

To discard the current estimates and start again, call
`ros2 service call /livox_calibration/reset std_srvs/srv/Trigger '{}'`.
After a successful save, stop calibration with Ctrl+C and start normal operation.

```sh
ros2 launch livox_ros_driver2 msg_MID360_MID360l_VIR_launch.py \
  user_config_path:="$PWD/config/livox_dual_calibrated.json"
```

### 2.3 Build the Livox ROS Driver 2:

#### For ROS (take Noetic as an example):
```shell
source /opt/ros/noetic/setup.sh
./build.sh ROS1
```

#### For ROS2 Foxy:
```shell
source /opt/ros/foxy/setup.sh
./build.sh ROS2
```

#### For ROS2 Humble:
```shell
source /opt/ros/humble/setup.sh
./build.sh humble
```

#### For ROS2 Jazzy:

```shell
source /opt/ros/jazzy/setup.sh
./build.sh jazzy
```

### 2.4 Run Livox ROS Driver 2:

#### For ROS:

```shell
source ../../devel/setup.sh
roslaunch livox_ros_driver2 [launch file]
```

in which,  

* **livox_ros_driver2** : is the ROS package name of Livox ROS Driver 2;
* **[launch file]** : is the ROS launch file you want to use; the 'launch_ROS1' folder contains several launch samples for your reference;  

An rviz launch example for HAP LiDAR would be:

```shell
roslaunch livox_ros_driver2 rviz_HAP.launch
```

#### For ROS2:
```shell
source ../../install/setup.sh
ros2 launch livox_ros_driver2 [launch file]
```

in which,  

* **[launch file]** : is the ROS2 launch file you want to use; the 'launch_ROS2' folder contains several launch samples for your reference.

A rviz launch example for HAP LiDAR would be:

```shell
ros2 launch livox_ros_driver2 rviz_HAP_launch.py
```

## 3. Launch file and livox_ros_driver2 internal parameter configuration instructions

### 3.1 Launch file configuration instructions

Launch files of ROS are in the "ws_livox/src/livox_ros_driver2/launch_ROS1" directory and launch files of ROS2 are in the "ws_livox/src/livox_ros_driver2/launch_ROS2" directory. Different launch files have different configuration parameter values and are used in different scenarios:

| launch file name          | Description                                                  |
| ------------------------- | ------------------------------------------------------------ |
| rviz_HAP.launch   | Connect to HAP LiDAR device<br>Publish pointcloud2 format  data<br>Autoload rviz |
| msg_HAP.launch     | Connect to HAP LiDAR device<br>Publish livox customized pointcloud data|
| rviz_MID360.launch        | Connect to MID360 LiDAR device<br>Publish pointcloud2 format data <br>Autoload rviz|
| msg_MID360.launch          | Connect to MID360 LiDAR device<br>Publish livox customized pointcloud data |
| rviz_MID360s.launch        | Connect to MID360s LiDAR device<br>Publish pointcloud2 format data <br>Autoload rviz|
| msg_MID360s.launch          | Connect to MID360s LiDAR device<br>Publish livox customized pointcloud data |
| rviz_AVIA2.launch        | Connect to Avia2 LiDAR device<br>Publish pointcloud2 format data <br>Autoload rviz|
| msg_AVIA2.launch          | Connect to Avia2 LiDAR device<br>Publish livox customized pointcloud data |
| rviz_MID360l.launch        | Connect to MID360l LiDAR device<br>Publish pointcloud2 format data <br>Autoload rviz|
| msg_MID360l.launch          | Connect to MID360l LiDAR device<br>Publish livox customized pointcloud data |
| rviz_mixed.launch    | Connect to HAP and MID360 LiDAR device<br>Publish pointcloud2 format data <br>Autoload rviz|
| msg_mixed.launch      | Connect to HAP and MID360 LiDAR device<br>Publish livox customized pointcloud data |

### 3.2 Livox ros driver 2 internal main parameter configuration instructions

All internal parameters of Livox_ros_driver2 are in the launch file. Below are detailed descriptions of the three commonly used parameters :

| Parameter    | Detailed description                                         | Default |
| ------------ | ------------------------------------------------------------ | ------- |
| publish_freq | Set the frequency of point cloud publish <br>Floating-point data type, recommended values 5.0, 10.0, 20.0, 50.0, etc. The maximum publish frequency is 100.0 Hz.| 10.0    |
| multi_topic  | If the LiDAR device has an independent topic to publish pointcloud data<br>0 -- All LiDAR devices use the same topic to publish pointcloud data<br>1 -- Each LiDAR device has its own topic to publish point cloud data | 0       |
| xfer_format  | Set pointcloud format<br>0 -- Livox pointcloud2(PointXYZRTLT) pointcloud format<br>1 -- Livox customized pointcloud format<br>2 -- Standard pointcloud2 (pcl :: PointXYZI) pointcloud format in the PCL library (just for ROS) | 0       |
| rt_scheduling | Promote the packet-processing thread and the point cloud/IMU poll threads to `SCHED_FIFO`. Protects publish latency when the driver shares CPUs with another real-time process (e.g. a downstream SLAM/localization stack) that would otherwise starve this driver's plain CFS threads. Requires `CAP_SYS_NICE` or a raised `rtprio` ulimit; if the permission is missing the driver logs one warning per affected thread and falls back to the default scheduler instead of failing to start. | true |
| rt_priority | `SCHED_FIFO` priority applied to the threads above when `rt_scheduling` is enabled. Keep this below the priority of any more latency-critical consumer sharing the same CPUs. | 60 |
| max_queue_age_ms | Upper bound, in milliseconds, on how far the raw packet queue may lag behind the newest received packet before the oldest packets are dropped. Bounds publish latency under sustained CPU contention instead of letting it grow unbounded; a drop triggers a rate-limited warning log with the cumulative drop count. | 200 |

  **Note :**

Other parameters not mentioned in this table are not suggested to be changed unless fully understood.

**Running alongside another real-time process on the same host:** if a downstream consumer (e.g. a SLAM/localization stack) pins itself to a set of "reserved" CPUs and explicitly excludes this driver's process from eviction (a `protect_processes`-style allow-list), that consumer's `SCHED_FIFO` threads can still starve this driver's threads on the shared cores even though the driver itself is left alone. In that setup, keep `rt_scheduling` enabled here and set `rt_priority` below the consumer's lowest-priority real-time tier so this driver preempts plain `SCHED_OTHER` work but yields to the consumer's own real-time threads -- this is what prevents the point cloud queue from silently falling behind under contention.

&ensp;&ensp;&ensp;&ensp;***Livox_ros_driver2 pointcloud data detailed description :***

1. Livox pointcloud2 (PointXYZRTLT) point cloud format, as follows :

```c
float32 x               # X axis, unit:m
float32 y               # Y axis, unit:m
float32 z               # Z axis, unit:m
float32 intensity       # the value is reflectivity, 0.0~255.0
uint8   tag             # livox tag
uint8   line            # laser number in lidar
float64 timestamp       # Timestamp of point
```
  **Note :**

  The number of points in the frame may be different, but each point provides a timestamp.

2. Livox customized data package format, as follows :

```c
std_msgs/Header header     # ROS standard message header
uint64          timebase   # The time of first point
uint32          point_num  # Total number of pointclouds
uint8           lidar_id   # Lidar device id number
uint8[3]        rsvd       # Reserved use
CustomPoint[]   points     # Pointcloud data
```

&ensp;&ensp;&ensp;&ensp;Customized Point Cloud (CustomPoint) format in the above customized data package :

```c
uint32  offset_time     # offset time relative to the base time
float32 x               # X axis, unit:m
float32 y               # Y axis, unit:m
float32 z               # Z axis, unit:m
uint8   reflectivity    # reflectivity, 0~255
uint8   tag             # livox tag
uint8   line            # laser number in lidar
```

3. The standard pointcloud2 (pcl :: PointXYZI) format in the PCL library (only ROS can publish):

&ensp;&ensp;&ensp;&ensp;Please refer to the pcl :: PointXYZI data structure in the point_types.hpp file of the PCL library.

## 4. LiDAR config

LiDAR Configurations (such as ip, port, data type... etc.) can be set via a json-style config file. Config files for single HAP, Mid360, Mid360s, Avia2 and mixed-LiDARs are in the "config" folder. The parameter naming *'user_config_path'* in launch files indicates such json file path.

1. Follow is a configuration example for HAP LiDAR (located in config/HAP_config.json):

```json
{
  "lidar_summary_info" : {
    "lidar_type": 8  # protocol type index, please don't revise this value
  },
  "HAP": {
    "device_type" : "HAP",
    "lidar_ipaddr": "",
    "lidar_net_info" : {
      "cmd_data_port": 56000,  # command port
      "push_msg_port": 0,
      "point_data_port": 57000,
      "imu_data_port": 58000,
      "log_data_port": 59000
    },
    "host_net_info" : {
      "cmd_data_ip" : "192.168.1.5",  # host ip (it can be revised)
      "cmd_data_port": 56000,
      "push_msg_ip": "",
      "push_msg_port": 0,
      "point_data_ip": "192.168.1.5",  # host ip
      "point_data_port": 57000,
      "imu_data_ip" : "192.168.1.5",  # host ip
      "imu_data_port": 58000,
      "log_data_ip" : "",
      "log_data_port": 59000
    }
  },
  "lidar_configs" : [
    {
      "ip" : "192.168.1.100",  # ip of the LiDAR you want to config
      "pcl_data_type" : 1,
      "pattern_mode" : 0,
      "blind_spot_set" : 50,
      "extrinsic_parameter" : {
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": 0.0,
        "x": 0,
        "y": 0,
        "z": 0
      }
    }
  ]
}
```

The parameter attributes in the above json file are described in the following table :

**LiDAR configuration parameter**
| Parameter                  | Type    | Description                                                  | Default         |
| :------------------------- | ------- | ------------------------------------------------------------ | --------------- |
| ip             | String  | Ip of the LiDAR you want to config | 192.168.1.100 |
| pcl_data_type             | Int | Choose the resolution of the point cloud data to send<br>1 -- Cartesian coordinate data (32 bits)<br>2 -- Cartesian coordinate data (16 bits) <br>3 --Spherical coordinate data| 1           |
| pattern_mode                | Int     | Space scan pattern<br>0 -- non-repeating scanning pattern mode<br>1 -- repeating scanning pattern mode <br>2 -- repeating scanning pattern mode (low scanning rate) | 0               |
| blind_spot_set (Only for HAP LiDAR)                 | Int     | Set blind spot<br>Range from 50 cm to 200 cm               | 50               |
| extrinsic_parameter |      | Set extrinsic parameter<br> The data types of "roll" "picth" "yaw" are float <br>  The data types of "x" "y" "z" are int<br>               |

For more infomation about the HAP config, please refer to:
[HAP Config File Description](https://github.com/Livox-SDK/Livox-SDK2/wiki/hap-config-file-description)

2. Follow is a configuration example for Avia2 LiDAR (located in config/AVIA2_config.json). The Mid360 and Mid360s LiDARs use the same port numbers and config structure, only with a different device key ("MID360" / "Mid360s", see config/MID360_config.json and config/MID360s_config.json):

```json
{
  "lidar_summary_info" : {
    "lidar_type": 8
  },
  "Avia2": {
    "lidar_net_info" : {
      "cmd_data_port"  : 56100,
      "push_msg_port"  : 56200,
      "point_data_port": 56300,
      "imu_data_port"  : 56400,
      "log_data_port"  : 56500
    },
    "host_net_info" : [
      {
        "host_ip"        : "192.168.1.5",
        "cmd_data_port"  : 56101,
        "push_msg_port"  : 56201,
        "point_data_port": 56301,
        "imu_data_port"  : 56401,
        "log_data_port"  : 56501
      }
    ]
  },
  "lidar_configs" : [
    {
      "ip" : "192.168.1.12",
      "pcl_data_type" : 1,
      "extrinsic_parameter" : {
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": 0.0,
        "x": 0,
        "y": 0,
        "z": 0
      }
    }
  ]
}
```

3. When connecting multiple LiDARs, add objects corresponding to different LiDARs to the "lidar_configs" array. Examples of mixed-LiDARs config file contents are as follows :

```json
{
  "lidar_summary_info" : {
    "lidar_type": 8  # protocol type index, please don't revise this value
  },
  "HAP": {
    "lidar_net_info" : {  # HAP ports, please don't revise these values
      "cmd_data_port": 56000,  # HAP command port
      "push_msg_port": 0,
      "point_data_port": 57000,
      "imu_data_port": 58000,
      "log_data_port": 59000
    },
    "host_net_info" : {
      "cmd_data_ip" : "192.168.1.5",  # host ip
      "cmd_data_port": 56000,
      "push_msg_ip": "",
      "push_msg_port": 0,
      "point_data_ip": "192.168.1.5",  # host ip
      "point_data_port": 57000,
      "imu_data_ip" : "192.168.1.5",  # host ip
      "imu_data_port": 58000,
      "log_data_ip" : "",
      "log_data_port": 59000
    }
  },
  "MID360": {
    "lidar_net_info" : {  # Mid360 ports, please don't revise these values
      "cmd_data_port": 56100,  # Mid360 command port
      "push_msg_port": 56200,
      "point_data_port": 56300,
      "imu_data_port": 56400,
      "log_data_port": 56500
    },
    "host_net_info" : {
      "cmd_data_ip" : "192.168.1.5",  # host ip
      "cmd_data_port": 56101,
      "push_msg_ip": "192.168.1.5",  # host ip
      "push_msg_port": 56201,
      "point_data_ip": "192.168.1.5",  # host ip
      "point_data_port": 56301,
      "imu_data_ip" : "192.168.1.5",  # host ip
      "imu_data_port": 56401,
      "log_data_ip" : "",
      "log_data_port": 56501
    }
  },
  "lidar_configs" : [
    {
      "ip" : "192.168.1.100",  # ip of the HAP you want to config
      "pcl_data_type" : 1,
      "pattern_mode" : 0,
      "blind_spot_set" : 50,
      "extrinsic_parameter" : {
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": 0.0,
        "x": 0,
        "y": 0,
        "z": 0
      }
    },
    {
      "ip" : "192.168.1.12",  # ip of the Mid360 you want to config
      "pcl_data_type" : 1,
      "pattern_mode" : 0,
      "extrinsic_parameter" : {
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": 0.0,
        "x": 0,
        "y": 0,
        "z": 0
      }
    }
  ]
}
```
4. when multiple nics on the host connect to multiple LiDARs, you need to add objects corresponding to different LiDARs to the lidar_configs array. Run different luanch files separately, and the following is an example of mixing lidar configuration file contents:

**MID360_config1:**
```json
{
  "lidar_summary_info" : {
    "lidar_type": 8  # protocol type index，please don't revise this value
  },
    "MID360": {
        "lidar_net_info": {
            "cmd_data_port": 56100, # command port
            "push_msg_port": 56200, 
            "point_data_port": 56300,
            "imu_data_port": 56400,
            "log_data_port": 56500
        },
        "host_net_info": [
            {
                "lidar_ip": ["192.168.1.100"], # Lidar ip
                "host_ip": "192.168.1.5", # host ip
                "cmd_data_port": 56101,
                "push_msg_port": 56201,
                "point_data_port": 56301,
                "imu_data_port": 56401,
                "log_data_port": 56501
            }
        ]
    },
    "lidar_configs": [
        {
            "ip": "192.168.1.100", # ip of the LiDAR you want to config
            "pcl_data_type": 1,
            "pattern_mode": 0,
            "extrinsic_parameter": {
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0,
                "x": 0,
                "y": 0,
                "z": 0
            }
        }
    ]
}
```
**MID360_config2:**
```json
{
  "lidar_summary_info" : {
    "lidar_type": 8  # protocol type index，please don't revise this value
  },
    "MID360": {
        "lidar_net_info": {
            "cmd_data_port": 56100, # command port
            "push_msg_port": 56200, 
            "point_data_port": 56300,
            "imu_data_port": 56400,
            "log_data_port": 56500
        },
        "host_net_info": [
            {
                "lidar_ip": ["192.168.2.100"], # Lidar ip
                "host_ip": "192.168.2.5", # host ip
                "cmd_data_port": 56101,
                "push_msg_port": 56201,
                "point_data_port": 56301,
                "imu_data_port": 56401,
                "log_data_port": 56501
            }
        ]
    },
    "lidar_configs": [
        {
            "ip": "192.168.2.100", # ip of the LiDAR you want to config
            "pcl_data_type": 1,
            "pattern_mode": 0,
            "extrinsic_parameter": {
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0,
                "x": 0,
                "y": 0,
                "z": 0
            }
        }
    ]
}
```
**Launch1:**
```
<launch>
    <!--user configure parameters for ros start-->
    <arg name="lvx_file_path" default="livox_test.lvx"/>
    <arg name="bd_list" default="100000000000000"/>
    <arg name="xfer_format" default="0"/>
    <arg name="multi_topic" default="1"/>
    <arg name="data_src" default="0"/>
    <arg name="publish_freq" default="10.0"/>
    <arg name="output_type" default="0"/>
    <arg name="rviz_enable" default="true"/>
    <arg name="rosbag_enable" default="false"/>
    <arg name="cmdline_arg" default="$(arg bd_list)"/>
    <arg name="msg_frame_id" default="livox_frame"/>
    <arg name="lidar_bag" default="true"/>
    <arg name="imu_bag" default="true"/>
    <!--user configure parameters for ros end--> 

    <param name="xfer_format" value="$(arg xfer_format)"/>
    <param name="multi_topic" value="$(arg multi_topic)"/>
    <param name="data_src" value="$(arg data_src)"/>
    <param name="publish_freq" type="double" value="$(arg publish_freq)"/>
    <param name="output_data_type" value="$(arg output_type)"/>
    <param name="cmdline_str" type="string" value="$(arg bd_list)"/>
    <param name="cmdline_file_path" type="string" value="$(arg lvx_file_path)"/>
    <param name="user_config_path" type="string" value="$(find livox_ros_driver2)/config/MID360_config1.json"/> # Mid360 MID360_config1 name
    <param name="frame_id" type="string" value="$(arg msg_frame_id)"/>
    <param name="enable_lidar_bag" type="bool" value="$(arg lidar_bag)"/>
    <param name="enable_imu_bag" type="bool" value="$(arg imu_bag)"/>

    <node name="livox_lidar_publisher1" pkg="livox_ros_driver2"
          type="livox_ros_driver2_node" required="true"
          output="screen" args="$(arg cmdline_arg)"/>

    <group if="$(arg rviz_enable)">
        <node name="livox_rviz" pkg="rviz" type="rviz" respawn="true"
                args="-d $(find livox_ros_driver2)/config/display_point_cloud_ROS1.rviz"/>
    </group>

    <group if="$(arg rosbag_enable)">
        <node pkg="rosbag" type="record" name="record" output="screen"
                args="-a"/>
    </group>

</launch>
```
**Launch2:**
```
<launch>
    <!--user configure parameters for ros start-->
    <arg name="lvx_file_path" default="livox_test.lvx"/>
    <arg name="bd_list" default="100000000000000"/>
    <arg name="xfer_format" default="0"/>
    <arg name="multi_topic" default="1"/>
    <arg name="data_src" default="0"/>
    <arg name="publish_freq" default="10.0"/>
    <arg name="output_type" default="0"/>
    <arg name="rviz_enable" default="true"/>
    <arg name="rosbag_enable" default="false"/>
    <arg name="cmdline_arg" default="$(arg bd_list)"/>
    <arg name="msg_frame_id" default="livox_frame"/>
    <arg name="lidar_bag" default="true"/>
    <arg name="imu_bag" default="true"/>
    <!--user configure parameters for ros end--> 

    <param name="xfer_format" value="$(arg xfer_format)"/>
    <param name="multi_topic" value="$(arg multi_topic)"/>
    <param name="data_src" value="$(arg data_src)"/>
    <param name="publish_freq" type="double" value="$(arg publish_freq)"/>
    <param name="output_data_type" value="$(arg output_type)"/>
    <param name="cmdline_str" type="string" value="$(arg bd_list)"/>
    <param name="cmdline_file_path" type="string" value="$(arg lvx_file_path)"/>
    <param name="user_config_path" type="string" value="$(find livox_ros_driver2)/config/MID360_config2.json"/> # Mid360 MID360_config2 name
    <param name="frame_id" type="string" value="$(arg msg_frame_id)"/>
    <param name="enable_lidar_bag" type="bool" value="$(arg lidar_bag)"/>
    <param name="enable_imu_bag" type="bool" value="$(arg imu_bag)"/>

    <node name="livox_lidar_publisher2" pkg="livox_ros_driver2"
          type="livox_ros_driver2_node" required="true"
          output="screen" args="$(arg cmdline_arg)"/>

    <group if="$(arg rviz_enable)">
        <node name="livox_rviz" pkg="rviz" type="rviz" respawn="true"
                args="-d $(find livox_ros_driver2)/config/display_point_cloud_ROS1.rviz"/>
    </group>

    <group if="$(arg rosbag_enable)">
        <node pkg="rosbag" type="record" name="record" output="screen"
                args="-a"/>
    </group>

</launch>

```

## 5. Supported LiDAR list

* HAP
* Mid360
* Mid360s
* Avia2
* Mid360L
* (more types are comming soon...)

## 6. FAQ

### 6.1 launch with "livox_lidar_rviz_HAP.launch" but no point cloud display on the grid?

Please check the "Global Options - Fixed Frame" field in the RViz "Display" pannel. Set the field value to "livox_frame" and check the "PointCloud2" option in the pannel.

### 6.2 launch with command "ros2 launch livox_lidar_rviz_HAP_launch.py" but cannot open shared object file "liblivox_sdk_shared.so" ?

Please add '/usr/local/lib' to the env LD_LIBRARY_PATH.

* If you want to add to current terminal:

  ```shell
  export LD_LIBRARY_PATH=${LD_LIBRARY_PATH}:/usr/local/lib
  ```

* If you want to add to current user:

  ```shell
  vim ~/.bashrc
  export LD_LIBRARY_PATH=${LD_LIBRARY_PATH}:/usr/local/lib
  source ~/.bashrc
  ```
