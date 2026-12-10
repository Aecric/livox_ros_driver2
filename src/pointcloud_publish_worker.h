// Copyright (c) Livox Technology Company Limited. All rights reserved.
#ifndef LIVOX_ROS_DRIVER2_POINTCLOUD_PUBLISH_WORKER_H_
#define LIVOX_ROS_DRIVER2_POINTCLOUD_PUBLISH_WORKER_H_

#include <algorithm>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>

namespace livox_ros {

// One pending frame per device. Replacing it in place preserves fairness
// between devices when a publisher takes longer than one scan period.
template <typename Frame>
class PointcloudPublishWorker {
 public:
  using FramePtr = std::shared_ptr<const Frame>;
  using Publish = std::function<void(uint8_t, const Frame&)>;

  explicit PointcloudPublishWorker(Publish publish)
      : publish_(std::move(publish)), thread_([this] { Run(); }) {}

  ~PointcloudPublishWorker() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    ready_.notify_one();
    thread_.join();
  }

  bool Submit(uint8_t device, FramePtr frame) {
    FramePtr replaced;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto pending = std::find_if(queue_.begin(), queue_.end(),
          [device](const Job& job) { return job.device == device; });
      if (pending == queue_.end()) {
        queue_.push_back({device, std::move(frame)});
      } else {
        replaced = std::exchange(pending->frame, std::move(frame));
      }
    }
    ready_.notify_one();
    return static_cast<bool>(replaced);
  }

 private:
  struct Job {
    uint8_t device;
    FramePtr frame;
  };

  void Run() {
    for (;;) {
      Job job;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
        if (stopping_) return;
        job = std::move(queue_.front());
        queue_.pop_front();
      }
      publish_(job.device, *job.frame);
    }
  }

  Publish publish_;
  std::mutex mutex_;
  std::condition_variable ready_;
  std::deque<Job> queue_;
  bool stopping_ = false;
  std::thread thread_;
};

}  // namespace livox_ros

#endif  // LIVOX_ROS_DRIVER2_POINTCLOUD_PUBLISH_WORKER_H_
