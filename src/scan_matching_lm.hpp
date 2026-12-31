// SPDX-License-Identifier: MIT
#pragma once

#include <gtsam_points/optimizers/registration_optimizer.hpp>

namespace gtsam_points::demo {

inline gtsam::Values optimize_scan_matching(
  const gtsam::NonlinearFactorGraph& graph,
  const gtsam::Values& values,
  const gtsam::LevenbergMarquardtParams& params = {},
  const RegistrationOptimizer::Callback& on_step = {}) {
  return RegistrationOptimizer(graph, values, params).optimize(on_step);
}
}  // namespace gtsam_points::demo
