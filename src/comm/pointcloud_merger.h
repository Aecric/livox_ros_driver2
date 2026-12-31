#pragma once

#include "comm.h"

namespace livox_ros {

// Owned by the packet-processing thread. Points have already been decoded into
// the primary frame. Their offset_time fields are still absolute nanoseconds.
class PointcloudMerger {
 public:
  explicit PointcloudMerger(const PointcloudMergeConfig& config) : config_(config) {}

  // Swap in the newest scan from a sensor, recycling its previous buffer.
  void Add(uint32_t handle, std::vector<PointXyzlt>& points, const PointFrameTiming& timing,
           int64_t now_ns);

  // The output view is valid until the next Add or Take on this thread.
  bool Take(int64_t now_ns, PointFrame& out);

 private:
  struct Scan {
    std::vector<PointXyzlt> points;
    PointFrameTiming timing;
    int64_t last_seen_ns = 0;
    bool pending = false;
  };

  PointcloudMergeConfig config_;
  Scan primary_, secondary_;
  std::vector<PointXyzlt> merged_;
};

}  // namespace livox_ros
