// SPDX-License-Identifier: MIT
// Copyright (c) 2026 inuex35
#pragma once

#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <functional>

namespace gtsam_points {

/// Batch registration with a fixed set of correspondences per LM step.
/// The graph can include priors and other constraints. Input clouds and
/// search structures must stay valid and unchanged during optimization.
class RegistrationOptimizer {
public:
  using Callback = std::function<void(size_t, const gtsam::Values&)>;

  RegistrationOptimizer(
    const gtsam::NonlinearFactorGraph& graph,
    const gtsam::Values& initial,
    const gtsam::LevenbergMarquardtParams& params = {});

  /// When RegistrationFactor is available, replace CPU PointCloud ICP and
  /// GICP factors with fixed measurements. Other factors are shared.
  gtsam::NonlinearFactorGraph freeze(const gtsam::Values& values) const;

  /// Reassociate before each iteration and carry lambda across LM instances.
  gtsam::Values optimize(const Callback& on_step = {}) const;

private:
  gtsam::NonlinearFactorGraph graph_;
  gtsam::Values initial_;
  gtsam::LevenbergMarquardtParams params_;
};

}  // namespace gtsam_points
