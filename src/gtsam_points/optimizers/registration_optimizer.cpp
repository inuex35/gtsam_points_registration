// SPDX-License-Identifier: MIT
// Copyright (c) 2026 inuex35

#include <gtsam_points/config.hpp>
#include <gtsam_points/optimizers/registration_optimizer.hpp>
#ifdef GTSAM_POINTS_USE_REGISTRATION_FACTOR
#include <gtsam/slam/RegistrationFactor.h>
#include <gtsam_points/factors/integrated_gicp_factor.hpp>
#include <gtsam_points/factors/integrated_icp_factor.hpp>
#include <gtsam_points/util/compact.hpp>
#include <type_traits>
#endif

namespace gtsam_points {

RegistrationOptimizer::RegistrationOptimizer(
  const gtsam::NonlinearFactorGraph& graph,
  const gtsam::Values& initial,
  const gtsam::LevenbergMarquardtParams& params)
: graph_(graph), initial_(initial), params_(params) {
#ifdef GTSAM_POINTS_USE_REGISTRATION_FACTOR
  // Keep correspondence caches private. Copies share the clouds and KD-trees.
  for (auto& f : graph_) {
    if (!f) continue;
    if (typeid(*f) == typeid(IntegratedICPFactor) || typeid(*f) == typeid(IntegratedPointToPlaneICPFactor))
      f = std::make_shared<IntegratedICPFactor>(static_cast<const IntegratedICPFactor&>(*f));
    else if (typeid(*f) == typeid(IntegratedGICPFactor))
      f = std::make_shared<IntegratedGICPFactor>(static_cast<const IntegratedGICPFactor&>(*f));
  }
#endif
}

gtsam::NonlinearFactorGraph RegistrationOptimizer::freeze(const gtsam::Values& values) const {
  auto graph = graph_;
#ifdef GTSAM_POINTS_USE_REGISTRATION_FACTOR
  using Fixed = gtsam::RegistrationFactor;
  const auto snapshot = [&](const auto& match) -> gtsam::NonlinearFactor::shared_ptr {
    const auto delta = match.calc_delta(values);
    match.update_correspondences(delta);
    Fixed::Correspondences pairs;
    pairs.reserve(match.correspondences.size());
    for (size_t i = 0; i < match.correspondences.size(); ++i) {
      const long j = match.correspondences[i];
      if (j < 0) continue;
      gtsam::Matrix3 W = gtsam::Matrix3::Identity();
      if constexpr (std::is_same_v<std::decay_t<decltype(match)>, IntegratedICPFactor>) {
        if (match.use_point_to_plane) {
          // Preserve IntegratedICPFactor's component-wise normal weighting.
          W = match.target->normals[j].head(3).cwiseAbs2().asDiagonal();
        }
      } else {
        switch (match.mahalanobis_cache_mode) {
          case FusedCovCacheMode::FULL:
            W = match.mahalanobis_full[i].topLeftCorner(3, 3);
            break;
          case FusedCovCacheMode::COMPACT:
            W = uncompact_cov(match.mahalanobis_compact[i]).topLeftCorner(3, 3);
            break;
          case FusedCovCacheMode::NONE: {
            const gtsam::Matrix4 cov = match.target->covs[j] + delta.matrix() * match.source->covs[i] * delta.matrix().transpose();
            W = cov.topLeftCorner<3, 3>().inverse();
            break;
          }
        }
      }
      pairs.push_back({match.target->points[j].head(3), match.source->points[i].head(3), W});
    }
    // Preserve the pose keys and the zero cost of an all-outlier factor.
    if (pairs.empty()) pairs.push_back({gtsam::Point3::Zero(), gtsam::Point3::Zero(), gtsam::Matrix3::Zero()});
    if (match.size() == 1)
      return std::make_shared<Fixed>(gtsam::Pose3(match.get_fixed_target_pose().matrix()), match.keys()[0], std::move(pairs));
    return std::make_shared<Fixed>(match.keys()[0], match.keys()[1], std::move(pairs));
  };
  for (auto& f : graph) {
    if (!f) continue;
    if (typeid(*f) == typeid(IntegratedICPFactor)) f = snapshot(static_cast<const IntegratedICPFactor&>(*f));
    else if (typeid(*f) == typeid(IntegratedGICPFactor)) f = snapshot(static_cast<const IntegratedGICPFactor&>(*f));
  }
#endif
  return graph;
}

gtsam::Values RegistrationOptimizer::optimize(const Callback& on_step) const {
  // Legacy factors in a mixed graph may still refresh matches in linearize().
  // Initialize LM's reference error afterwards and reuse that linearization.
  struct Step final : gtsam::LevenbergMarquardtOptimizer {
    using LevenbergMarquardtOptimizer::LevenbergMarquardtOptimizer;
    gtsam::GaussianFactorGraph::shared_ptr linear;
    gtsam::GaussianFactorGraph::shared_ptr linearize() const override { return linear; }
  };

  auto values = initial_;
  auto params = params_;
  for (size_t i = 0; i < params.maxIterations; ++i) {
    const auto graph = freeze(values);
    auto linear = graph.linearize(values);
    Step step(graph, values, params);
    step.linear = std::move(linear);
    const double before = step.error();
    if (before <= params.errorTol) break;
    step.iterate();
    values = step.values();
    params.lambdaInitial = step.lambda();
    if (on_step) on_step(i + 1, values);
    if (gtsam::checkConvergence(params, before, step.error())) break;
  }
  return values;
}
}  // namespace gtsam_points
