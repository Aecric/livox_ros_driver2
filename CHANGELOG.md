# Changelog

All notable changes to this project will be documented in this file.
## [1.2.8]
### Added
- Support Mid-360L Lidar.

## [1.2.7]
### Added
- Support Avia2 Lidar.
### Fixed
- Fix the issue that no point cloud is published when all config items are omitted.

## [1.2.6-rc4]
### Added
- ROS 2 VIR preset for MID360s with lidar IP `192.168.2.100` and host IP `192.168.2.10`.
- `LivoxTiming` diagnostics for reception, framing, queueing, conversion, publication, and drops.

### Changed
- Publish PointCloud2 and CustomMsg on separate ROS 2 threads in CustomMsg mode. Retain one pending PointCloud2 frame per lidar.
- Build and verify release packages before publishing. Use Debian's `~rc` version suffix for release candidates.

## [1.2.6.3]
### Added
- `rt_scheduling` / `rt_priority` parameters: promote the packet-processing and point cloud/IMU poll threads to `SCHED_FIFO`, so a CPU-contended host (e.g. sharing cores with another real-time process) cannot starve the driver indefinitely. Best-effort: falls back to the default scheduler with a warning if the required privilege is missing. Default: enabled, priority 60.
- `max_queue_age_ms` parameter: bounds how far the raw packet queue may lag behind the newest packet before the oldest packets are dropped, turning unbounded publish-latency growth under CPU contention into a bounded, logged latency clamp. Default: 200ms.

## [1.2.6]
### Added
- Support Ubuntu 24.04 and ROS2 Jazzy.

## [1.2.5]
### Added
- Support Mid-360s Lidar.

## [1.2.4]
### Fixed
- Optimize framing performance

## [1.2.3]
### Fixed
- Optimize framing logic and reduce CPU usage
- Fixed some known issues

## [1.2.1]
### Fixed
- Fix offset time error regarding CustomMsg format message publishment.

## [1.2.0]
### Added
- Revise the frame segmentation logic.
- (Notice!!!) Add Timestamp to each point in Livox pointcloud2 (PointXYZRTLT) format. The PointXYZRTL format has been updated to PointXYZRTLT format. Compatibility needs to be considered.
### Fixed
- Improve support for gPTP and GPS synchronizations.

--- 
## [1.1.3]
### Fixed
- Improve performance when running in ROS2 Humble.

--- 
## [1.1.2]
### Changed
- Change publish frequency range to [0.5Hz, 10 Hz].
### Fixed
- Fix a high CPU-usage problem.

--- 
## [1.1.1]
### Added
- Offer valid line-number info in the point cloud data of MID-360 Lidar.
- Enable IMU by default.
### Changed
- Update the README slightly.

--- 
## [1.0.0]
### Added
- Support Mid-360 Lidar.
- Support for Ubuntu 22.04 ROS2 humble.
- Support multi-topic fuction, the suffix of the topic name corresponds to the ip address of each Lidar. 
### Changed
- Remove the embedded SDK.
- Constraint: Livox ROS Driver 2 for ROS2 does not support message passing with PCL native data types.
### Fixed
- Fix IMU packet loss.
- Fix some conflicts with livox ros driver.
- Fixed HAP Lidar publishing PointCloud2 and CustomMsg format point clouds with no line number.
