// Copyright (c) 2026 hybrid_vio
#include "vio/calibration/aprilgrid.hpp"

#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace vio::calib {

AprilGrid::AprilGrid(int tag_rows, int tag_cols, double tag_size, double tag_spacing)
    : tag_rows_(tag_rows), tag_cols_(tag_cols), tag_size_(tag_size), tag_spacing_(tag_spacing) {
  if (tag_rows < 1 || tag_cols < 1 || tag_size <= 0 || tag_spacing < 0) {
    throw std::invalid_argument("AprilGrid: invalid target dimensions");
  }
  const double pitch = (1.0 + tag_spacing) * tag_size;
  points_.reserve(static_cast<std::size_t>(Rows()) * Cols());
  for (int r = 0; r < Rows(); ++r) {
    for (int c = 0; c < Cols(); ++c) {
      points_.emplace_back((c / 2) * pitch + (c % 2) * tag_size,
                           (r / 2) * pitch + (r % 2) * tag_size, 0.0);
    }
  }
}

AprilGrid AprilGrid::FromYaml(const std::string& path) {
  const YAML::Node node = YAML::LoadFile(path);
  const std::string type = node["target_type"] ? node["target_type"].as<std::string>() : "";
  if (type != "aprilgrid") {
    throw std::runtime_error(path + ": target_type must be 'aprilgrid', got '" + type + "'");
  }
  return AprilGrid(node["tagRows"].as<int>(), node["tagCols"].as<int>(),
                   node["tagSize"].as<double>(), node["tagSpacing"].as<double>());
}

}  // namespace vio::calib
