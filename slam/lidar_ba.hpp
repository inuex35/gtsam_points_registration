// SPDX-License-Identifier: MIT
#pragma once
#include <gtsam/geometry/Pose3.h>
#include <iosfwd>
#include <memory>
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#include <vector>

struct BAConfig {
  size_t window = 0;
  double cell = 0;
  double sigma = 0;
};

// One persistent smoother per trajectory. Frame IDs double as timestamps.
class GeometrySmoother {
  std::unique_ptr<gtsam::IncrementalFixedLagSmoother> smoother;

public:
  void update(
    const BAConfig& config,
    size_t first,
    const std::vector<const std::vector<gtsam::Point3>*>& scans,
    std::vector<gtsam::Pose3>& poses,
    std::ostream& log);
};
