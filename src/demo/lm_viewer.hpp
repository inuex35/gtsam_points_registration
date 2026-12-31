// SPDX-License-Identifier: MIT
#pragma once

#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <optional>

namespace gtsam_points::demo {
// The GTSAM iteration hook reports costs. Read the current poses from the
// optimizer so the viewer can render each step of the same solve.
template <typename Callback>
gtsam::Values optimize_with_viewer(
  const gtsam::NonlinearFactorGraph& graph,
  const gtsam::Values& initial,
  gtsam::LevenbergMarquardtParams params,
  const Callback& on_step) {
  std::optional<gtsam::LevenbergMarquardtOptimizer> optimizer;
  params.iterationHook = [&](size_t iteration, double, double) { on_step(iteration, optimizer->values()); };
  optimizer.emplace(graph, initial, params);
  return optimizer->optimize();
}
}  // namespace gtsam_points::demo
