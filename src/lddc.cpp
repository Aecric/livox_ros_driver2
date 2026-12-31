//
// The MIT License (MIT)
//
// Copyright (c) 2022 Livox. All rights reserved.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//

#include "lddc.h"
#include "comm/ldq.h"
#include "comm/comm.h"

#include <inttypes.h>
#include <iostream>
#include <iomanip>
#include <math.h>
#include <stdint.h>

#include "include/ros_headers.h"

#include "driver_node.h"
#include "lds_lidar.h"

namespace livox_ros {

/** Lidar Data Distribute Control--------------------------------------------*/
#ifdef BUILDING_ROS1
Lddc::Lddc(int format, int multi_topic, int data_src, int output_type,
    double frq, std::string &frame_id, bool lidar_bag, bool imu_bag)
    : transfer_format_(format),
      use_multi_topic_(multi_topic),
      data_src_(data_src),
      output_type_(output_type),
      publish_frq_(frq),
      frame_id_(frame_id),
      enable_lidar_bag_(lidar_bag),
      enable_imu_bag_(imu_bag) {
  publish_period_ns_ = kNsPerSecond / publish_frq_;
  lds_ = nullptr;
  memset(private_pub_, 0, sizeof(private_pub_));
  memset(pc2_private_pub_, 0, sizeof(pc2_private_pub_));
  memset(private_imu_pub_, 0, sizeof(private_imu_pub_));
  global_pub_ = nullptr;
  pc2_global_pub_ = nullptr;
  global_imu_pub_ = nullptr;
  cur_node_ = nullptr;
  bag_ = nullptr;
}
#elif defined BUILDING_ROS2
Lddc::Lddc(int format, int multi_topic, int data_src, int output_type,
           double frq, std::string &frame_id)
    : transfer_format_(format),
      use_multi_topic_(multi_topic),
      data_src_(data_src),
      output_type_(output_type),
      publish_frq_(frq),
      frame_id_(frame_id) {
  publish_period_ns_ = kNsPerSecond / publish_frq_;
  lds_ = nullptr;
#if 0
  bag_ = nullptr;
#endif
}
#endif

Lddc::~Lddc() {
#ifdef BUILDING_ROS1
  if (global_pub_) {
    delete global_pub_;
  }

  if (global_imu_pub_) {
    delete global_imu_pub_;
  }
#endif

  PrepareExit();

#ifdef BUILDING_ROS1
  for (uint32_t i = 0; i < kMaxSourceLidar; i++) {
    if (private_pub_[i]) {
      delete private_pub_[i];
    }
  }

  for (uint32_t i = 0; i < kMaxSourceLidar; i++) {
    if (private_imu_pub_[i]) {
      delete private_imu_pub_[i];
    }
  }
#endif
  std::cout << "lddc destory!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!" << std::endl;
}

int Lddc::RegisterLds(Lds *lds) {
  if (lds_ == nullptr) {
    lds_ = lds;
    return 0;
  } else {
    return -1;
  }
}

void Lddc::DistributePointCloudData(void) {
  if (!lds_) {
    std::cout << "lds is not registered" << std::endl;
    return;
  }
  if (lds_->IsRequestExit()) {
    std::cout << "DistributePointCloudData is RequestExit" << std::endl;
    return;
  }
  
  lds_->pcd_semaphore_.Wait();
  for (uint32_t i = 0; i < lds_->lidar_count_; i++) {
    uint32_t lidar_id = i;
    LidarDevice *lidar = &lds_->lidars_[lidar_id];
    LidarDataQueue *p_queue = &lidar->data;
    if ((kConnectStateSampling != lidar->connect_state) || (p_queue == nullptr)) {
      continue;
    }
    PollingLidarPointCloudData(lidar_id, lidar);    
  }
}

void Lddc::DistributeImuData(void) {
  if (!lds_) {
    std::cout << "lds is not registered" << std::endl;
    return;
  }
  if (lds_->IsRequestExit()) {
    std::cout << "DistributeImuData is RequestExit" << std::endl;
    return;
  }
  
  lds_->imu_semaphore_.Wait();
  for (uint32_t i = 0; i < lds_->lidar_count_; i++) {
    uint32_t lidar_id = i;
    LidarDevice *lidar = &lds_->lidars_[lidar_id];
    LidarImuDataQueue *p_queue = &lidar->imu_data;
    if ((kConnectStateSampling != lidar->connect_state) || (p_queue == nullptr)) {
      continue;
    }
    PollingLidarImuData(lidar_id, lidar);
  }
}

void Lddc::PollingLidarPointCloudData(uint8_t index, LidarDevice *lidar) {
  LidarDataQueue *p_queue = &lidar->data;
  if (p_queue == nullptr || p_queue->storage_packet == nullptr) {
    return;
  }

  while (!lds_->IsRequestExit() && !QueueIsEmpty(p_queue)) {
    // Pop once, publish to all active formats from the same packet
    StoragePacket pkg;
    const auto dequeue_start = DriverSteadyNs();
    if (!QueuePop(p_queue, &pkg)) break;
    pkg.timing.dequeued_ns = dequeue_start;
    pkg.timing.frame_queue_depth = QueueUsedSize(p_queue);
    if (pkg.points_num == 0 || pkg.points.empty()) {
      continue;
    }

#ifdef BUILDING_ROS2
    if (kOutputToRos == output_type_ && kLivoxCustomMsg == transfer_format_) {
      if (!pointcloud_worker_) {
        pointcloud_worker_ = std::make_unique<PointcloudPublishWorker<StoragePacket>>(
            [this](uint8_t device, const StoragePacket& frame) {
              try {
                PublishPointcloudFrame(device, frame);
              } catch (const std::exception& error) {
                if (rclcpp::ok()) {
                  DRIVER_ERROR(*cur_node_, "PointCloud2 publish failed: %s", error.what());
                }
              }
            });
      }
      // Both paths read the same immutable frame; no second point buffer copy.
      const auto frame = std::make_shared<const StoragePacket>(std::move(pkg));
      if (pointcloud_worker_->Submit(index, frame)) ++replaced_pointcloud_frames_[index];
      PublishCustomFrame(index, *frame);
      continue;
    }
#endif

    PublishPointcloudFrame(index, pkg);

    // ── Also publish the format-specific message ──
    if (kLivoxCustomMsg == transfer_format_) {
      PublishCustomFrame(index, pkg);
    } else if (kPclPxyziMsg == transfer_format_) {
#ifdef BUILDING_ROS1
      PointCloud cloud;
      uint64_t timestamp = 0;
      InitPclMsg(pkg, cloud, timestamp);
      FillPointsToPclMsg(pkg, cloud);
      PublishPclData(index, timestamp, cloud);
#endif
    }
    // kPointCloud2Msg: already published above, no duplicate needed
  }
}

void Lddc::PublishCustomFrame(uint8_t index, const StoragePacket& pkg) {
  const auto convert_start = DriverSteadyNs();
  CustomMsg msg;
  InitCustomMsg(msg, pkg, index);
  FillPointsToCustomMsg(msg, pkg);
  const auto publish_wall = DriverWallNs();
  const auto publish_start = DriverSteadyNs();
  PublishCustomPointData(msg, index);
  ReportPointcloudTiming("lidar", index, pkg, convert_start, publish_start,
                         DriverSteadyNs(), publish_wall, last_lidar_log_ns_);
}

void Lddc::PublishPointcloudFrame(uint8_t index, const StoragePacket& pkg) {
  const auto convert_start = DriverSteadyNs();
  PointCloud2 cloud;
  uint64_t timestamp = 0;
  InitPointcloud2Msg(pkg, cloud, timestamp);
  if (!cloud.data.empty()) {
    const auto publish_wall = DriverWallNs();
    const auto publish_start = DriverSteadyNs();
    PublishPointcloud2Data(index, timestamp, cloud);
    ReportPointcloudTiming("pointcloud", index, pkg, convert_start, publish_start,
                           DriverSteadyNs(), publish_wall, last_pointcloud_log_ns_);
  }
}

void Lddc::ReportPointcloudTiming(const char* topic, uint8_t index, const StoragePacket& pkg,
                                int64_t convert_start, int64_t publish_start, int64_t publish_end,
                                int64_t publish_wall, int64_t& last_log_ns) {
  const auto& t = pkg.timing;
  if (output_type_ != kOutputToRos || t.last_rx_steady_ns == 0) return;
  const auto raw_to_frame = t.assembled_ns - t.last_rx_steady_ns;
  const auto frame_queue = t.dequeued_ns - t.enqueued_ns;
  const auto publish = publish_end - publish_start;
  const auto last_point_to_rx = t.last_rx_wall_ns - static_cast<int64_t>(t.last_point_ns);
  const auto last_point_to_publish = publish_wall - static_cast<int64_t>(t.last_point_ns);
  constexpr int64_t kDelayThresholdNs = 40 * 1000000LL;
  constexpr int64_t kSlowLogIntervalNs = 250 * 1000000LL;
  constexpr int64_t kNormalLogIntervalNs = 10 * 1000000000LL;
  const auto interval_ns = last_point_to_publish > kDelayThresholdNs
                               ? kSlowLogIntervalNs : kNormalLogIntervalNs;
  if (publish_end - last_log_ns < interval_ns) return;
  last_log_ns = publish_end;

  int64_t replaced = -1;
#ifdef BUILDING_ROS2
  // Only the lidar publisher owns the replacement counter.
  if (&last_log_ns == &last_lidar_log_ns_) replaced = replaced_pointcloud_frames_[index];
#endif
  DRIVER_INFO(*cur_node_,
      "[LivoxTiming] topic=%s device=%u base_ns=%" PRIu64 " last_point_ns=%" PRIu64
      " stamp_type=%u last_rx_wall_ns=%" PRId64 " publish_start_wall_ns=%" PRId64
      " last_point_to_rx_ms=%.1f last_point_to_publish_ms=%.1f raw_wait_max_ms=%.1f"
      " raw_depth_max=%u rx_to_assembled_ms=%.1f"
      " assemble_to_enqueue_ms=%.1f frame_queue_ms=%.1f queued_after_pop=%u"
      " dispatch_wait_ms=%.1f convert_ms=%.1f publish_ms=%.1f"
      " raw_drops_total=%" PRIu64 " frame_drops_total=%" PRIu64 " pointcloud_replaced_total=%" PRId64,
      topic, static_cast<unsigned>(index), pkg.base_time, t.last_point_ns,
      static_cast<unsigned>(t.timestamp_type), t.last_rx_wall_ns, publish_wall,
      last_point_to_rx / 1e6, last_point_to_publish / 1e6, t.max_raw_wait_ns / 1e6,
      t.max_raw_depth, raw_to_frame / 1e6,
      (t.enqueued_ns - t.assembled_ns) / 1e6, frame_queue / 1e6, t.frame_queue_depth,
      (convert_start - t.dequeued_ns) / 1e6, (publish_start - convert_start) / 1e6, publish / 1e6,
      t.dropped_raw_packets, t.dropped_frames, replaced);
}

void Lddc::PollingLidarImuData(uint8_t index, LidarDevice *lidar) {
  LidarImuDataQueue& p_queue = lidar->imu_data;
  while (!lds_->IsRequestExit() && !p_queue.Empty()) {
    PublishImuData(p_queue, index);
  }
}

void Lddc::PrepareExit(void) {
#ifdef BUILDING_ROS2
  // The driver has joined the producer before the Lddc destructor gets here.
  pointcloud_worker_.reset();
#endif
#ifdef BUILDING_ROS1
  if (bag_) {
    DRIVER_INFO(*cur_node_, "Waiting to save the bag file!");
    bag_->close();
    DRIVER_INFO(*cur_node_, "Save the bag file successfully!");
    bag_ = nullptr;
  }
#endif
  if (lds_) {
    lds_->PrepareExit();
    lds_ = nullptr;
  }
}

void Lddc::PublishPointcloud2(LidarDataQueue *queue, uint8_t index) {
  // NOTE: This method is kept for backward compatibility but is no longer
  // the primary call path. PollingLidarPointCloudData now handles unified dispatch.
  while(!QueueIsEmpty(queue)) {
    StoragePacket pkg;
    QueuePop(queue, &pkg);
    if (pkg.points_num == 0 || pkg.points.empty()) {
      continue;
    }

    PointCloud2 cloud;
    uint64_t timestamp = 0;
    InitPointcloud2Msg(pkg, cloud, timestamp);
    if (cloud.data.empty()) {
      continue;
    }
    PublishPointcloud2Data(index, timestamp, cloud);
  }
}

void Lddc::PublishCustomPointcloud(LidarDataQueue *queue, uint8_t index) {
  while(!QueueIsEmpty(queue)) {
    StoragePacket pkg;
    QueuePop(queue, &pkg);
    if (pkg.points.empty()) {
      printf("Publish custom point cloud failed, the pkg points is empty.\n");
      continue;
    }

    CustomMsg livox_msg;
    InitCustomMsg(livox_msg, pkg, index);
    FillPointsToCustomMsg(livox_msg, pkg);
    PublishCustomPointData(livox_msg, index);
  }
}

/* for pcl::pxyzi */
void Lddc::PublishPclMsg(LidarDataQueue *queue, uint8_t index) {
#ifdef BUILDING_ROS2
  static bool first_log = true;
  if (first_log) {
    std::cout << "error: message type 'pcl::PointCloud' is NOT supported in ROS2, "
              << "please modify the 'xfer_format' field in the launch file"
              << std::endl;
  }
  first_log = false;
  return;
#endif
  while(!QueueIsEmpty(queue)) {
    StoragePacket pkg;
    QueuePop(queue, &pkg);
    if (pkg.points.empty()) {
      printf("Publish point cloud failed, the pkg points is empty.\n");
      continue;
    }

    PointCloud cloud;
    uint64_t timestamp = 0;
    InitPclMsg(pkg, cloud, timestamp);
    FillPointsToPclMsg(pkg, cloud);
    PublishPclData(index, timestamp, cloud);
  }
  return;
}

void Lddc::InitPointcloud2MsgHeader(PointCloud2& cloud) {
  // Frame ID: base frame_id_ is always set here.
  // For multi-LiDAR setups, the caller can append a per-sensor suffix
  // (e.g. serial number or index) after this call if use_multi_topic_ is enabled.
  cloud.header.frame_id.assign(frame_id_);
  cloud.height = 1;
  cloud.width = 0;

  // SLAM-ready field layout: [x, y, z, intensity, tag, line, timestamp]
  // Offsets are tightly matched to the LivoxPointXyzrtlt packed struct.
  cloud.fields.resize(7);

  cloud.fields[0].offset = 0;
  cloud.fields[0].name   = "x";
  cloud.fields[0].count  = 1;
  cloud.fields[0].datatype = PointField::FLOAT32;

  cloud.fields[1].offset = 4;
  cloud.fields[1].name   = "y";
  cloud.fields[1].count  = 1;
  cloud.fields[1].datatype = PointField::FLOAT32;

  cloud.fields[2].offset = 8;
  cloud.fields[2].name   = "z";
  cloud.fields[2].count  = 1;
  cloud.fields[2].datatype = PointField::FLOAT32;

  cloud.fields[3].offset = 12;
  cloud.fields[3].name   = "intensity";
  cloud.fields[3].count  = 1;
  cloud.fields[3].datatype = PointField::FLOAT32;

  cloud.fields[4].offset = 16;
  cloud.fields[4].name   = "tag";
  cloud.fields[4].count  = 1;
  cloud.fields[4].datatype = PointField::UINT8;

  cloud.fields[5].offset = 17;
  cloud.fields[5].name   = "line";
  cloud.fields[5].count  = 1;
  cloud.fields[5].datatype = PointField::UINT8;

  cloud.fields[6].offset = 18;
  cloud.fields[6].name   = "timestamp";
  cloud.fields[6].count  = 1;
  cloud.fields[6].datatype = PointField::FLOAT64;

  // point_step must match the packed struct size for correct memory alignment
  cloud.point_step = static_cast<uint32_t>(sizeof(LivoxPointXyzrtlt));
}

void Lddc::InitPointcloud2Msg(const StoragePacket& pkg, PointCloud2& cloud, uint64_t& timestamp) {
  // Guard: skip processing if no points available
  if (pkg.points_num == 0 || pkg.points.empty()) {
    return;
  }

  InitPointcloud2MsgHeader(cloud);

  cloud.width       = pkg.points_num;
  cloud.row_step    = cloud.width * cloud.point_step;
  cloud.is_bigendian = false;
  cloud.is_dense     = true;

  // Extract base timestamp (nanoseconds) for the header and for per-point offset calculation
  timestamp = pkg.base_time;

#ifdef BUILDING_ROS1
  cloud.header.stamp = ros::Time(static_cast<double>(timestamp) / 1e9);
#elif defined BUILDING_ROS2
  cloud.header.stamp = rclcpp::Time(timestamp);
#endif

  // ── Zero-Copy Direct Memory Write ──
  // Allocate cloud.data exactly once; no intermediate std::vector<LivoxPointXyzrtlt>.
  const size_t data_size = static_cast<size_t>(pkg.points_num) * sizeof(LivoxPointXyzrtlt);
  cloud.data.resize(data_size);

  // Obtain a raw pointer into cloud.data and fill each point in-place
  LivoxPointXyzrtlt* dst = reinterpret_cast<LivoxPointXyzrtlt*>(cloud.data.data());

  for (uint32_t i = 0; i < pkg.points_num; ++i) {
    const PointXyzlt& src = pkg.points[i];

    dst[i].x            = src.x;
    dst[i].y            = src.y;
    dst[i].z            = src.z;
    dst[i].reflectivity = src.intensity;
    dst[i].tag          = src.tag;
    dst[i].line         = src.line;

    // Convert per-point absolute timestamp (nanoseconds, uint64_t) to
    // offset in seconds (double) relative to cloud.header.stamp.
    // This is the SLAM-standard representation for per-point de-skewing.
    dst[i].timestamp = static_cast<double>(src.offset_time - timestamp) / 1e9;
  }
}

void Lddc::PublishPointcloud2Data(const uint8_t index, const uint64_t timestamp, const PointCloud2& cloud) {
  // Use the dedicated PointCloud2 publisher (livox/pointcloud topic)
#ifdef BUILDING_ROS1
  PublisherPtr publisher_ptr = Lddc::GetCurrentPc2Publisher(index);
#elif defined BUILDING_ROS2
  Publisher<PointCloud2>::SharedPtr publisher_ptr =
    std::dynamic_pointer_cast<Publisher<PointCloud2>>(GetCurrentPc2Publisher(index));
#endif

  if (publisher_ptr && kOutputToRos == output_type_) {
    publisher_ptr->publish(cloud);
  } else {
#ifdef BUILDING_ROS1
    if (bag_ && enable_lidar_bag_ && publisher_ptr) {
      bag_->write(publisher_ptr->getTopic(), ros::Time(timestamp / 1000000000.0), cloud);
    }
#endif
  }
}

void Lddc::InitCustomMsg(CustomMsg& livox_msg, const StoragePacket& pkg, uint8_t index) {
  livox_msg.header.frame_id.assign(frame_id_);

#ifdef BUILDING_ROS1
  static uint32_t msg_seq = 0;
  livox_msg.header.seq = msg_seq;
  ++msg_seq;
#endif

  uint64_t timestamp = 0;
  if (!pkg.points.empty()) {
    timestamp = pkg.base_time;
  }
  livox_msg.timebase = timestamp;

#ifdef BUILDING_ROS1
  livox_msg.header.stamp = ros::Time(timestamp / 1000000000.0);
#elif defined BUILDING_ROS2
  livox_msg.header.stamp = rclcpp::Time(timestamp);
#endif

  livox_msg.point_num = pkg.points_num;
  if (lds_->lidars_[index].lidar_type == kLivoxLidarType) {
    livox_msg.lidar_id = lds_->lidars_[index].handle;
  } else {
    printf("Init custom msg lidar id failed, the index:%u.\n", index);
    livox_msg.lidar_id = 0;
  }
}

void Lddc::FillPointsToCustomMsg(CustomMsg& livox_msg, const StoragePacket& pkg) {
  uint32_t points_num = pkg.points_num;
  const std::vector<PointXyzlt>& points = pkg.points;
  livox_msg.points.reserve(points_num);
  for (uint32_t i = 0; i < points_num; ++i) {
    CustomPoint point;
    point.x = points[i].x;
    point.y = points[i].y;
    point.z = points[i].z;
    point.reflectivity = points[i].intensity;
    point.tag = points[i].tag;
    point.line = points[i].line;
    point.offset_time = static_cast<uint32_t>(points[i].offset_time - pkg.base_time);

    livox_msg.points.push_back(std::move(point));
  }
}

void Lddc::PublishCustomPointData(const CustomMsg& livox_msg, const uint8_t index) {
#ifdef BUILDING_ROS1
  PublisherPtr publisher_ptr = Lddc::GetCurrentPublisher(index);
#elif defined BUILDING_ROS2
  Publisher<CustomMsg>::SharedPtr publisher_ptr = std::dynamic_pointer_cast<Publisher<CustomMsg>>(GetCurrentPublisher(index));
#endif

  if (kOutputToRos == output_type_) {
    publisher_ptr->publish(livox_msg);
  } else {
#ifdef BUILDING_ROS1
    if (bag_ && enable_lidar_bag_) {
      bag_->write(publisher_ptr->getTopic(), ros::Time(livox_msg.timebase / 1000000000.0), livox_msg);
    }
#endif
  }
}

void Lddc::InitPclMsg(const StoragePacket& pkg, PointCloud& cloud, uint64_t& timestamp) {
#ifdef BUILDING_ROS1
  cloud.header.frame_id.assign(frame_id_);
  cloud.height = 1;
  cloud.width = pkg.points_num;

  if (!pkg.points.empty()) {
    timestamp = pkg.base_time;
  }
  cloud.header.stamp = timestamp / 1000.0;  // to pcl ros time stamp
#elif defined BUILDING_ROS2
  std::cout << "warning: pcl::PointCloud is not supported in ROS2, "
            << "please check code logic" 
            << std::endl;
#endif
  return;
}

void Lddc::FillPointsToPclMsg(const StoragePacket& pkg, PointCloud& pcl_msg) {
#ifdef BUILDING_ROS1
  if (pkg.points.empty()) {
    return;
  }

  uint32_t points_num = pkg.points_num;
  const std::vector<PointXyzlt>& points = pkg.points;
  for (uint32_t i = 0; i < points_num; ++i) {
    pcl::PointXYZI point;
    point.x = points[i].x;
    point.y = points[i].y;
    point.z = points[i].z;
    point.intensity = points[i].intensity;

    pcl_msg.points.push_back(std::move(point));
  }
#elif defined BUILDING_ROS2
  std::cout << "warning: pcl::PointCloud is not supported in ROS2, "
            << "please check code logic" 
            << std::endl;
#endif
  return;
}

void Lddc::PublishPclData(const uint8_t index, const uint64_t timestamp, const PointCloud& cloud) {
#ifdef BUILDING_ROS1
  PublisherPtr publisher_ptr = Lddc::GetCurrentPublisher(index);
  if (kOutputToRos == output_type_) {
    publisher_ptr->publish(cloud);
  } else {
    if (bag_ && enable_lidar_bag_) {
      bag_->write(publisher_ptr->getTopic(), ros::Time(timestamp / 1000000000.0), cloud);
    }
  }
#elif defined BUILDING_ROS2
  std::cout << "warning: pcl::PointCloud is not supported in ROS2, "
            << "please check code logic" 
            << std::endl;
#endif
  return;
}

void Lddc::InitImuMsg(const ImuData& imu_data, ImuMsg& imu_msg, uint64_t& timestamp) {
  imu_msg.header.frame_id = "livox_frame";

  timestamp = imu_data.time_stamp;
#ifdef BUILDING_ROS1
  imu_msg.header.stamp = ros::Time(timestamp / 1000000000.0);  // to ros time stamp
#elif defined BUILDING_ROS2
  imu_msg.header.stamp = rclcpp::Time(timestamp);  // to ros time stamp
#endif

  imu_msg.angular_velocity.x = imu_data.gyro_x;
  imu_msg.angular_velocity.y = imu_data.gyro_y;
  imu_msg.angular_velocity.z = imu_data.gyro_z;
  imu_msg.linear_acceleration.x = imu_data.acc_x;
  imu_msg.linear_acceleration.y = imu_data.acc_y;
  imu_msg.linear_acceleration.z = imu_data.acc_z;
}

void Lddc::PublishImuData(LidarImuDataQueue& imu_data_queue, const uint8_t index) {
  ImuData imu_data;
  if (!imu_data_queue.Pop(imu_data)) {
    //printf("Publish imu data failed, imu data queue pop failed.\n");
    return;
  }

  ImuMsg imu_msg;
  uint64_t timestamp;
  InitImuMsg(imu_data, imu_msg, timestamp);

#ifdef BUILDING_ROS1
  PublisherPtr publisher_ptr = GetCurrentImuPublisher(index);
#elif defined BUILDING_ROS2
  Publisher<ImuMsg>::SharedPtr publisher_ptr = std::dynamic_pointer_cast<Publisher<ImuMsg>>(GetCurrentImuPublisher(index));
#endif

  if (kOutputToRos == output_type_) {
    publisher_ptr->publish(imu_msg);
  } else {
#ifdef BUILDING_ROS1
    if (bag_ && enable_imu_bag_) {
      bag_->write(publisher_ptr->getTopic(), ros::Time(timestamp / 1000000000.0), imu_msg);
    }
#endif
  }
}

#ifdef BUILDING_ROS2
std::shared_ptr<rclcpp::PublisherBase> Lddc::CreatePublisher(uint8_t msg_type,
    std::string &topic_name, uint32_t queue_size, bool best_effort) {
    // Reliability QoS is selected per topic by the caller (best_effort drops
    // packets instead of retransmitting, the usual choice for sensor streams).
    const char *qos_str = best_effort ? "best_effort" : "reliable";
    auto qos = rclcpp::QoS(rclcpp::KeepLast(queue_size));
    if (best_effort) {
      qos.best_effort();
    } else {
      qos.reliable();
    }

    if (kPointCloud2Msg == msg_type) {
      DRIVER_INFO(*cur_node_,
          "%s publish use PointCloud2 format, qos: %s", topic_name.c_str(), qos_str);
      return cur_node_->create_publisher<PointCloud2>(topic_name, qos);
    } else if (kLivoxCustomMsg == msg_type) {
      DRIVER_INFO(*cur_node_,
          "%s publish use livox custom format, qos: %s", topic_name.c_str(), qos_str);
      return cur_node_->create_publisher<CustomMsg>(topic_name, qos);
    }
#if 0
    else if (kPclPxyziMsg == msg_type)  {
      DRIVER_INFO(*cur_node_,
          "%s publish use pcl PointXYZI format", topic_name.c_str());
      return cur_node_->create_publisher<PointCloud>(topic_name, queue_size);
    }
#endif
    else if (kLivoxImuMsg == msg_type)  {
      DRIVER_INFO(*cur_node_,
          "%s publish use imu format, qos: %s", topic_name.c_str(), qos_str);
      return cur_node_->create_publisher<ImuMsg>(topic_name, qos);
    } else {
      PublisherPtr null_publisher(nullptr);
      return null_publisher;
    }
}
#endif

#ifdef BUILDING_ROS1
PublisherPtr Lddc::GetCurrentPublisher(uint8_t index) {
  ros::Publisher **pub = nullptr;
  uint32_t queue_size = kMinEthPacketQueueSize;

  if (use_multi_topic_) {
    pub = &private_pub_[index];
    queue_size = queue_size / 8; // queue size is 4 for only one lidar
  } else {
    pub = &global_pub_;
    queue_size = queue_size * 8; // shared queue size is 256, for all lidars
  }

  if (*pub == nullptr) {
    char name_str[48];
    memset(name_str, 0, sizeof(name_str));
    if (use_multi_topic_) {
      std::string ip_string = IpNumToString(lds_->lidars_[index].handle);
      snprintf(name_str, sizeof(name_str), "livox/lidar_%s",
               ReplacePeriodByUnderline(ip_string).c_str());
      DRIVER_INFO(*cur_node_, "Support multi topics.");
    } else {
      DRIVER_INFO(*cur_node_, "Support only one topic.");
      snprintf(name_str, sizeof(name_str), "livox/lidar");
    }

    *pub = new ros::Publisher;
    if (kPointCloud2Msg == transfer_format_) {
      **pub =
          cur_node_->GetNode().advertise<sensor_msgs::PointCloud2>(name_str, queue_size);
      DRIVER_INFO(*cur_node_,
          "%s publish use PointCloud2 format, set ROS publisher queue size %d",
          name_str, queue_size);
    } else if (kLivoxCustomMsg == transfer_format_) {
      **pub = cur_node_->GetNode().advertise<livox_ros_driver2::CustomMsg>(name_str,
                                                                queue_size);
      DRIVER_INFO(*cur_node_,
          "%s publish use livox custom format, set ROS publisher queue size %d",
          name_str, queue_size);
    } else if (kPclPxyziMsg == transfer_format_) {
      **pub = cur_node_->GetNode().advertise<PointCloud>(name_str, queue_size);
      DRIVER_INFO(*cur_node_,
          "%s publish use pcl PointXYZI format, set ROS publisher queue "
          "size %d",
          name_str, queue_size);
    }
  }

  return *pub;
}

PublisherPtr Lddc::GetCurrentPc2Publisher(uint8_t index) {
  ros::Publisher **pub = nullptr;
  uint32_t queue_size = kMinEthPacketQueueSize;

  if (use_multi_topic_) {
    pub = &pc2_private_pub_[index];
    queue_size = queue_size / 8;
  } else {
    pub = &pc2_global_pub_;
    queue_size = queue_size * 8;
  }

  if (*pub == nullptr) {
    char name_str[48];
    memset(name_str, 0, sizeof(name_str));
    if (use_multi_topic_) {
      std::string ip_string = IpNumToString(lds_->lidars_[index].handle);
      snprintf(name_str, sizeof(name_str), "livox/pointcloud_%s",
               ReplacePeriodByUnderline(ip_string).c_str());
    } else {
      snprintf(name_str, sizeof(name_str), "livox/pointcloud");
    }

    *pub = new ros::Publisher;
    **pub = cur_node_->GetNode().advertise<sensor_msgs::PointCloud2>(name_str, queue_size);
    DRIVER_INFO(*cur_node_,
        "%s publish PointCloud2 (dedicated), set ROS publisher queue size %d",
        name_str, queue_size);
  }

  return *pub;
}

PublisherPtr Lddc::GetCurrentImuPublisher(uint8_t handle) {
  ros::Publisher **pub = nullptr;
  uint32_t queue_size = kMinEthPacketQueueSize;

  if (use_multi_topic_) {
    pub = &private_imu_pub_[handle];
    queue_size = queue_size * 2; // queue size is 64 for only one lidar
  } else {
    pub = &global_imu_pub_;
    queue_size = queue_size * 8; // shared queue size is 256, for all lidars
  }

  if (*pub == nullptr) {
    char name_str[48];
    memset(name_str, 0, sizeof(name_str));
    if (use_multi_topic_) {
      DRIVER_INFO(*cur_node_, "Support multi topics.");
      std::string ip_string = IpNumToString(lds_->lidars_[handle].handle);
      snprintf(name_str, sizeof(name_str), "livox/imu_%s",
               ReplacePeriodByUnderline(ip_string).c_str());
    } else {
      DRIVER_INFO(*cur_node_, "Support only one topic.");
      snprintf(name_str, sizeof(name_str), "livox/imu");
    }

    *pub = new ros::Publisher;
    **pub = cur_node_->GetNode().advertise<sensor_msgs::Imu>(name_str, queue_size);
    DRIVER_INFO(*cur_node_, "%s publish imu data, set ROS publisher queue size %d", name_str,
             queue_size);
  }

  return *pub;
}
#elif defined BUILDING_ROS2
std::shared_ptr<rclcpp::PublisherBase> Lddc::GetCurrentPublisher(uint8_t handle) {
  uint32_t queue_size = kMinEthPacketQueueSize;
  if (use_multi_topic_ && !merged_primary_) {
    if (!private_pub_[handle]) {
      char name_str[48];
      memset(name_str, 0, sizeof(name_str));

      std::string ip_string = IpNumToString(lds_->lidars_[handle].handle);
      snprintf(name_str, sizeof(name_str), "livox/lidar_%s",
          ReplacePeriodByUnderline(ip_string).c_str());
      std::string topic_name(name_str);
      queue_size = queue_size * 2; // queue size is 64 for only one lidar
      private_pub_[handle] = CreatePublisher(transfer_format_, topic_name, queue_size, qos_lidar_best_effort_);
    }
    return private_pub_[handle];
  } else {
    if (!global_pub_) {
      std::string topic_name("livox/lidar");
      queue_size = merged_primary_ ? 10 : queue_size * 8;
      global_pub_ = CreatePublisher(transfer_format_, topic_name, queue_size, qos_lidar_best_effort_);
    }
    return global_pub_;
  }
}

std::shared_ptr<rclcpp::PublisherBase> Lddc::GetCurrentPc2Publisher(uint8_t handle) {
  uint32_t queue_size = kMinEthPacketQueueSize;
  if (use_multi_topic_ && !merged_primary_) {
    if (!pc2_private_pub_[handle]) {
      char name_str[48];
      memset(name_str, 0, sizeof(name_str));

      std::string ip_string = IpNumToString(lds_->lidars_[handle].handle);
      snprintf(name_str, sizeof(name_str), "livox/pointcloud_%s",
          ReplacePeriodByUnderline(ip_string).c_str());
      std::string topic_name(name_str);
      queue_size = queue_size * 2;
      pc2_private_pub_[handle] = CreatePublisher(kPointCloud2Msg, topic_name, queue_size, qos_pointcloud_best_effort_);
    }
    return pc2_private_pub_[handle];
  } else {
    if (!pc2_global_pub_) {
      std::string topic_name("livox/pointcloud");
      queue_size = merged_primary_ ? 5 : queue_size * 8;
      pc2_global_pub_ = CreatePublisher(kPointCloud2Msg, topic_name, queue_size, qos_pointcloud_best_effort_);
    }
    return pc2_global_pub_;
  }
}

std::shared_ptr<rclcpp::PublisherBase> Lddc::GetCurrentImuPublisher(uint8_t handle) {
  uint32_t queue_size = kMinEthPacketQueueSize;
  // Never interleave two independent IMUs on the primary SLAM topic.
  if (merged_primary_ ? lds_->lidars_[handle].handle != merged_primary_ : use_multi_topic_) {
    if (!private_imu_pub_[handle]) {
      char name_str[48];
      memset(name_str, 0, sizeof(name_str));
      std::string ip_string = IpNumToString(lds_->lidars_[handle].handle);
      snprintf(name_str, sizeof(name_str), "livox/imu_%s",
          ReplacePeriodByUnderline(ip_string).c_str());
      std::string topic_name(name_str);
      queue_size = queue_size * 2; // queue size is 64 for only one lidar
      private_imu_pub_[handle] = CreatePublisher(kLivoxImuMsg, topic_name,
          queue_size, qos_imu_best_effort_);
    }
    return private_imu_pub_[handle];
  } else {
    if (!global_imu_pub_) {
      std::string topic_name("livox/imu");
      queue_size = merged_primary_ ? queue_size * 2 : queue_size * 8;
      global_imu_pub_ = CreatePublisher(kLivoxImuMsg, topic_name, queue_size, qos_imu_best_effort_);
    }
    return global_imu_pub_;
  }
}
#endif

void Lddc::CreateBagFile(const std::string &file_name) {
#ifdef BUILDING_ROS1
  if (!bag_) {
    bag_ = new rosbag::Bag;
    bag_->open(file_name, rosbag::bagmode::Write);
    DRIVER_INFO(*cur_node_, "Create bag file :%s!", file_name.c_str());
  }
#endif
}

}  // namespace livox_ros
