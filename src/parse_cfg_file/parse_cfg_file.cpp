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

#include "parse_cfg_file.h"

#include <iostream>
#include <cstdio>
#include <set>
#include <cmath>
#include <limits>
#include <arpa/inet.h>

namespace livox_ros {

// Both SDK endpoints and driver settings must refer to exactly the same devices.
static bool ValidateFixedIps(const rapidjson::Document& doc) {
  std::set<std::string> ips;
  for (const char* model : {"MID360", "Mid360l"}) {
    if (!doc.HasMember(model)) continue;
    const auto& lidar = doc[model];
    if (!lidar.IsObject() || !lidar.HasMember("host_net_info") ||
        !lidar["host_net_info"].IsArray()) return false;
    for (const auto& host : lidar["host_net_info"].GetArray()) {
      if (!host.IsObject() || !host.HasMember("lidar_ip") ||
          !host["lidar_ip"].IsArray() || host["lidar_ip"].Empty()) return false;
      for (const auto& ip : host["lidar_ip"].GetArray()) {
        if (!ip.IsString() || !ips.insert(ip.GetString()).second) return false;
      }
    }
  }
  if (ips.empty() || ips.size() > kMaxSourceLidar || !doc.HasMember("lidar_configs") ||
      !doc["lidar_configs"].IsArray()) return false;
  for (const auto& config : doc["lidar_configs"].GetArray()) {
    if (!config.IsObject() || !config.HasMember("ip") || !config["ip"].IsString() ||
        !ips.erase(config["ip"].GetString())) return false;
  }
  return ips.empty();
}

static bool ParseMergeConfig(const rapidjson::Document& doc, LidarSummaryInfo& info) {
  if (!doc.HasMember("pointcloud_merge")) return true;
  const auto& value = doc["pointcloud_merge"];
  if (!value.IsObject() || !value.HasMember("enabled") || !value["enabled"].IsBool()) return false;
  if (!value["enabled"].GetBool()) return true;
#ifdef BUILDING_ROS2
  if (!info.explicit_ip_only || doc["lidar_configs"].Size() != 2 ||
      !value.HasMember("primary_ip") || !value["primary_ip"].IsString() ||
      !value.HasMember("secondary_ip") || !value["secondary_ip"].IsString()) return false;

  PointcloudMergeConfig merge;
  if (inet_pton(AF_INET, value["primary_ip"].GetString(), &merge.primary) != 1 ||
      inet_pton(AF_INET, value["secondary_ip"].GetString(), &merge.secondary) != 1 ||
      merge.primary == merge.secondary) return false;
  for (const auto& lidar : doc["lidar_configs"].GetArray()) {
    const auto ip = IpStringToNum(lidar["ip"].GetString());
    if (ip != merge.primary && ip != merge.secondary) return false;
    // Using a device pose as well as the merge pose would transform points twice.
    if (lidar.HasMember("extrinsic_parameter")) {
      const auto& pose = lidar["extrinsic_parameter"];
      if (!pose.IsObject()) return false;
      for (const auto* key : {"x", "y", "z", "roll", "pitch", "yaw"}) {
        if (pose.HasMember(key) && (!pose[key].IsNumber() || pose[key].GetDouble() != 0)) {
          std::cerr << "Use secondary_to_primary only. Set device extrinsic_parameter to zero." << std::endl;
          return false;
        }
      }
    }
  }

  if (value.HasMember("max_sync_diff_ms")) {
    if (!value["max_sync_diff_ms"].IsUint()) return false;
    merge.max_sync_diff_ns = value["max_sync_diff_ms"].GetUint() * 1000000ULL;
    if (merge.max_sync_diff_ns > std::numeric_limits<uint32_t>::max()) return false;
  }
  if (value.HasMember("fallback_timeout_ms")) {
    if (!value["fallback_timeout_ms"].IsUint()) return false;
    merge.fallback_timeout_ns = value["fallback_timeout_ms"].GetUint() * 1000000LL;
  }

  if (!value.HasMember("secondary_to_primary") || !value["secondary_to_primary"].IsObject()) return false;
  const auto& pose = value["secondary_to_primary"];
  auto read = [&pose](const char* key, float& field, double scale) {
    if (!pose.HasMember(key) || !pose[key].IsNumber()) return false;
    const double number = pose[key].GetDouble() * scale;
    if (!std::isfinite(number) || std::abs(number) > std::numeric_limits<float>::max()) return false;
    field = static_cast<float>(number);
    return true;
  };
  auto& transform = merge.secondary_to_primary;
  if (!read("x_m", transform.x, 1000) || !read("y_m", transform.y, 1000) ||
      !read("z_m", transform.z, 1000) || !read("roll_deg", transform.roll, 1) ||
      !read("pitch_deg", transform.pitch, 1) || !read("yaw_deg", transform.yaw, 1)) return false;

  merge.enabled = true;
  info.merge = merge;
  return true;
#else
  return false;
#endif
}

ParseCfgFile::ParseCfgFile(const std::string& path) : path_(path) {}

bool ParseCfgFile::ParseSummaryInfo(LidarSummaryInfo& lidar_summary_info) {
  FILE* raw_file = std::fopen(path_.c_str(), "rb");
  if (!raw_file) {
    std::cout << "parse summary info failed, can not open file: " << path_ << std::endl;
    return false;
  }

  char read_buffer[kMaxBufferSize];
  rapidjson::FileReadStream config_file(raw_file, read_buffer, sizeof(read_buffer));
  rapidjson::Document doc;
  do {
    if (doc.ParseStream(config_file).HasParseError()) {
      break;
    }
    if (!doc.IsObject() || !doc.HasMember("lidar_summary_info") || !doc["lidar_summary_info"].IsObject()) {
      break;
    }
    const rapidjson::Value &object = doc["lidar_summary_info"];
    if (!object.HasMember("lidar_type") || !object["lidar_type"].IsUint()) {
      break;
    }
    if (object.HasMember("explicit_ip_only")) {
      if (!object["explicit_ip_only"].IsBool()) break;
      lidar_summary_info.explicit_ip_only = object["explicit_ip_only"].GetBool();
      if (lidar_summary_info.explicit_ip_only && !ValidateFixedIps(doc)) {
        std::cerr << "Fixed-IP mode requires matching unique host_net_info[].lidar_ip "
                     "and lidar_configs[].ip entries." << std::endl;
        break;
      }
    }
    if (!ParseMergeConfig(doc, lidar_summary_info)) {
      std::cerr << "Invalid pointcloud_merge. Use two distinct configured IPs in ROS 2 "
                   "fixed-IP mode, six numeric pose fields and nonnegative integer milliseconds." << std::endl;
      break;
    }
    lidar_summary_info.lidar_type = static_cast<uint8_t>(object["lidar_type"].GetUint());
    std::fclose(raw_file);
    return true;
  } while (false);

  std::cout << "parse lidar type failed." << std::endl;
  std::fclose(raw_file);
  return false;
}

} // namespace livox_ros

