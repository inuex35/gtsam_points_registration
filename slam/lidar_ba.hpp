// SPDX-License-Identifier: MIT
#pragma once
#include <gtsam/geometry/Pose3.h>
#include <iosfwd>
#include <vector>

struct BAConfig {
  size_t window = 0;
  double cell = 0;
  double sigma = 0;
};

// Local frame numbers are relative to the fixed first scan of this window.
void adjustGeometry(
  const BAConfig& config,
  size_t first,
  const std::vector<const std::vector<gtsam::Point3>*>& scans,
  std::vector<gtsam::Pose3>& poses,
  std::ostream& log);
