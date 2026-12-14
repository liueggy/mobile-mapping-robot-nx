// SPDX-License-Identifier: MIT
#ifndef LIVOX_ROS_DRIVER2_PUBLISHER_DEMAND_H_
#define LIVOX_ROS_DRIVER2_PUBLISHER_DEMAND_H_

#include <chrono>
#include <exception>

namespace livox_ros {

// Owned by a single polling thread, one instance per volatile ROS 2 publisher.
// Sample every packet so the first packet after discovery is never throttled.
class PublisherDemand {
 public:
  using Clock = std::chrono::steady_clock;

  template <typename PublisherT>
  bool Idle(const PublisherT &publisher, Clock::time_point now = Clock::now()) {
    try {
      if (publisher.get_subscription_count() == 0 &&
          publisher.get_intra_process_subscription_count() == 0) {
        if (!waiting_) {
          waiting_ = true;
          empty_since_ = now;
        }
        return now - empty_since_ >= std::chrono::seconds(3);
      }
    } catch (const std::exception &) {
      // If the middleware cannot count subscribers, preserve normal delivery.
    }
    waiting_ = false;
    return false;
  }

 private:
  bool waiting_ = false;
  Clock::time_point empty_since_{};
};

}  // namespace livox_ros

#endif  // LIVOX_ROS_DRIVER2_PUBLISHER_DEMAND_H_
