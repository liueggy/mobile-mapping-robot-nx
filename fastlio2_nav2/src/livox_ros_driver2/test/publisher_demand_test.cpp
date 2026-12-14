// SPDX-License-Identifier: MIT
// From the package root, no ROS environment or hardware is needed.
// g++ -std=c++14 -Isrc test/publisher_demand_test.cpp -o /tmp/livox_demand_test && /tmp/livox_demand_test
#include "publisher_demand.h"

#include <iostream>
#include <stdexcept>

struct MockPublisher {
  int subscribers = 0;
  int local = 0;
  int get_subscription_count() const {
    if (subscribers < 0) {
      throw std::runtime_error("count unavailable");
    }
    return subscribers;
  }
  int get_intra_process_subscription_count() const { return local; }
};

int main() {
  using namespace std::chrono;
  using livox_ros::PublisherDemand;
  const auto t = PublisherDemand::Clock::time_point{};
  MockPublisher cloud, imu;
  PublisherDemand a, b;
  if (a.Idle(cloud, t) || a.Idle(cloud, t + milliseconds(2999)) ||
      !a.Idle(cloud, t + seconds(3))) {
    std::cerr << "Grace period or threshold failed\n";
    return 1;
  }
  imu.subscribers = 2;
  if (b.Idle(imu, t + seconds(4)) || !a.Idle(cloud, t + seconds(4))) {
    std::cerr << "Demand must be independent for each publisher\n";
    return 1;
  }
  cloud.local = 1;
  if (a.Idle(cloud, t + seconds(5))) {
    std::cerr << "Intra-process subscription did not wake publisher\n";
    return 1;
  }
  cloud.local = 0;
  if (a.Idle(cloud, t + seconds(6)) || !a.Idle(cloud, t + seconds(9))) {
    std::cerr << "Grace period did not restart on disconnect\n";
    return 1;
  }
  cloud.subscribers = 1;
  if (a.Idle(cloud, t + seconds(10))) {
    std::cerr << "First remote subscriber did not wake publisher\n";
    return 1;
  }
  cloud.subscribers = 0;
  if (a.Idle(cloud, t + seconds(11)) || !a.Idle(cloud, t + seconds(14))) {
    return 1;
  }
  cloud.subscribers = -1;
  if (a.Idle(cloud, t + seconds(15))) {
    std::cerr << "Failed subscriber count should preserve delivery\n";
    return 1;
  }
  return 0;
}
