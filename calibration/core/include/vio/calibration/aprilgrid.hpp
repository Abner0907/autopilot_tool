// Copyright (c) 2026 hybrid_vio
#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>

#include "vio/common/types.hpp"

namespace vio::calib {

/// Corners of one image that matched the target.
struct GridObservation {
  std::vector<int> ids;                  // index into AprilGrid::Points()
  std::vector<Eigen::Vector2d> pixels;   // subpixel corner locations
  /// This camera's capture time, before any configured time_offset; 0 when the detections
  /// predate it, in which case the frame's common stamp stands in.
  Timestamp capture{0};
  bool empty() const { return ids.empty(); }
};

/// The geometry of a Kalibr-style AprilGrid: tagRows x tagCols tags spaced
/// tagSpacing * tagSize apart.  Detection is python/calibration/detect_aprilgrid.py, which
/// numbers corners the same way.
///
/// Points follow Kalibr's layout, so a target YAML written for Kalibr works unchanged:
/// a (2 tagRows) x (2 tagCols) grid in the z = 0 plane, origin at the bottom-left corner of
/// tag 0, x to the right, y up, point index row * (2 tagCols) + column.  Tag ids run
/// row-major from the bottom-left, and each tag contributes its bottom-left, bottom-right,
/// top-right and top-left corners.
class AprilGrid {
 public:
  AprilGrid(int tag_rows, int tag_cols, double tag_size, double tag_spacing);

  /// Reads Kalibr's target YAML (`target_type: aprilgrid`, tagRows, tagCols, tagSize,
  /// tagSpacing).
  static AprilGrid FromYaml(const std::string& path);

  const std::vector<Eigen::Vector3d>& Points() const { return points_; }
  int Rows() const { return 2 * tag_rows_; }
  int Cols() const { return 2 * tag_cols_; }
  int NumTags() const { return tag_rows_ * tag_cols_; }
  double tag_size() const { return tag_size_; }
  double tag_spacing() const { return tag_spacing_; }

 private:
  int tag_rows_;
  int tag_cols_;
  double tag_size_;
  double tag_spacing_;
  std::vector<Eigen::Vector3d> points_;
};

}  // namespace vio::calib
