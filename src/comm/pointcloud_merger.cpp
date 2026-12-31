#include "pointcloud_merger.h"

#include <algorithm>
#include <iterator>
#include <limits>

namespace livox_ros {
namespace {
bool Earlier(const PointXyzlt& a, const PointXyzlt& b) {
  return a.offset_time < b.offset_time;
}
}  // namespace

void PointcloudMerger::Add(uint32_t handle, std::vector<PointXyzlt>& points,
                           const PointFrameTiming& timing, int64_t now_ns) {
  if (points.empty() || (handle != config_.primary && handle != config_.secondary)) return;
  Scan& scan = handle == config_.primary ? primary_ : secondary_;
  scan.points.swap(points);
  scan.timing = timing;
  scan.last_seen_ns = now_ns;
  scan.pending = true;
  // Start the missing-device grace period with the first scan, not system boot.
  if (!primary_.last_seen_ns) primary_.last_seen_ns = now_ns;
  if (!secondary_.last_seen_ns) secondary_.last_seen_ns = now_ns;

  // UDP packets can arrive out of order. Only sort a scan if necessary.
  if (!std::is_sorted(scan.points.begin(), scan.points.end(), Earlier)) {
    std::stable_sort(scan.points.begin(), scan.points.end(), Earlier);
  }
}

bool PointcloudMerger::Take(int64_t now_ns, PointFrame& out) {
  if (!primary_.pending && !secondary_.pending) return false;
  std::vector<PointXyzlt>* points;
  PointFrameTiming timing;
  if (primary_.pending && secondary_.pending) {
    const auto& a = primary_.points;
    const auto& b = secondary_.points;
    const uint64_t ta = a.front().offset_time;
    const uint64_t tb = b.front().offset_time;
    if (std::max(ta, tb) - std::min(ta, tb) > config_.max_sync_diff_ns) {
      // Keep the newer scan available for the next match.
      (ta < tb ? primary_ : secondary_).pending = false;
      return false;
    }
    merged_.clear();
    merged_.reserve(a.size() + b.size());
    std::merge(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(merged_), Earlier);
    points = &merged_;
    primary_.pending = secondary_.pending = false;
    timing = a.back().offset_time >= b.back().offset_time ? primary_.timing : secondary_.timing;
    timing.max_raw_wait_ns = std::max(primary_.timing.max_raw_wait_ns, secondary_.timing.max_raw_wait_ns);
    timing.max_raw_depth = std::max(primary_.timing.max_raw_depth, secondary_.timing.max_raw_depth);
    timing.dropped_raw_packets = std::max(primary_.timing.dropped_raw_packets,
                                           secondary_.timing.dropped_raw_packets);
  } else {
    Scan& active = primary_.pending ? primary_ : secondary_;
    const Scan& missing = primary_.pending ? secondary_ : primary_;
    if (!config_.fallback_timeout_ns ||
        now_ns - missing.last_seen_ns < config_.fallback_timeout_ns) return false;
    active.pending = false;
    points = &active.points;
    timing = active.timing;
  }

  const uint64_t base = points->front().offset_time;
  timing.last_point_ns = points->back().offset_time;
  // CustomMsg expresses offsets in uint32 nanoseconds. Never publish wrapped times.
  if (timing.last_point_ns - base > std::numeric_limits<uint32_t>::max()) return false;
  timing.assembled_ns = DriverSteadyNs();
  out.lidar_num = 1;
  out.base_time[0] = base;
  out.timing[0] = timing;
  out.lidar_point[0] = {config_.primary, kLivoxLidarType,
                        static_cast<uint32_t>(points->size()), points->data()};
  return true;
}

}  // namespace livox_ros
