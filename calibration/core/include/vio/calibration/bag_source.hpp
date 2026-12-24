// Copyright (c) 2026 hybrid_vio
#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>

#include "vio/common/types.hpp"

namespace vio::calib {

// Unverified DMA can only initiate fresh stereo or per-window IMU validation.
// Its "/stereo-only" marker is never accepted as an IMU detection clock.
std::string CaptureClock(const std::string& path, bool allow_unverified_dma = false);

struct ImuMeasurement {
  Timestamp stamp{0};
  Eigen::Vector3d gyro{Eigen::Vector3d::Zero()};
  Eigen::Vector3d accel{Eigen::Vector3d::Zero()};
};

/// All IMU samples of a hybrid_vio/VioImu or sensor_msgs/Imu topic of a ROS 2 bag
/// (sqlite3 or mcap), in time order.  Throws if the bag or topic is missing.
std::vector<ImuMeasurement> ReadImu(const std::string& bag, const std::string& topic);

}  // namespace vio::calib
