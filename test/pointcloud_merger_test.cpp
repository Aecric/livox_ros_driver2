// g++ -std=c++14 -Isrc test/pointcloud_merger_test.cpp src/comm/pointcloud_merger.cpp -o /tmp/merge_test
#include "comm/pointcloud_merger.h"

#include <cassert>
#include <initializer_list>

using namespace livox_ros;

static void Add(PointcloudMerger& merger, uint32_t handle, int64_t now,
                std::initializer_list<uint64_t> stamps) {
  std::vector<PointXyzlt> points;
  for (const auto stamp : stamps) {
    points.push_back({1, 2, 3, static_cast<float>(handle), 4, 5, stamp});
  }
  merger.Add(handle, points, {}, now);
}

int main() {
  PointcloudMergeConfig cfg;
  cfg.primary = 1;
  cfg.secondary = 2;
  cfg.enabled = true;
  cfg.max_sync_diff_ns = 80;
  cfg.fallback_timeout_ns = 500;
  PointcloudMerger merger(cfg);
  PointFrame out{};

  // Drop one over-tolerance scan, then pair at the inclusive boundary.
  Add(merger, 1, 100, {100, 190});
  Add(merger, 2, 101, {300, 181, 290});
  assert(!merger.Take(101, out));
  Add(merger, 1, 102, {261, 290});
  assert(merger.Take(102, out));
  assert(out.lidar_num == 1 && out.base_time[0] == 181 && out.timing[0].last_point_ns == 300);
  auto& cloud = out.lidar_point[0];
  assert(cloud.handle == 1 && cloud.points_num == 5);
  const uint64_t expected[] = {181, 261, 290, 290, 300};
  for (size_t i = 0; i < 5; ++i) {
    assert(cloud.points[i].offset_time == expected[i]);
    assert(cloud.points[i].tag == 4 && cloud.points[i].line == 5);
  }
  assert(cloud.points[2].intensity == 1 && cloud.points[3].intensity == 2);
  assert(!merger.Take(103, out));

  Add(merger, 2, 601, {500});
  assert(!merger.Take(601, out));
  Add(merger, 2, 602, {600});
  assert(merger.Take(602, out) && out.base_time[0] == 600 && cloud.handle == 1);
  Add(merger, 1, 603, {700});
  Add(merger, 2, 603, {702});
  assert(merger.Take(603, out) && cloud.points_num == 2);

  cfg.fallback_timeout_ns = 0;
  PointcloudMerger strict(cfg);
  Add(strict, 1, 100, {100});
  assert(!strict.Take(100000, out));
  Add(strict, 2, 100000, {100, 5000000000ULL});
  assert(!strict.Take(100000, out));  // CustomMsg offset would wrap.
}
