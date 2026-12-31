// SPDX-License-Identifier: MIT
// Copyright (c) 2026 inuex35

#include <gtest/gtest.h>
#include <gtsam_points/config.hpp>
#include <gtsam_points/factors/integrated_gicp_factor.hpp>
#include <gtsam_points/factors/integrated_icp_factor.hpp>
#include <gtsam_points/optimizers/registration_optimizer.hpp>
#include <gtsam_points/types/point_cloud_cpu.hpp>

namespace {
using namespace gtsam;
using namespace gtsam_points;

Pose3 pose(double x) { return Pose3(Rot3(), Point3(x, 0, 0)); }

struct RegistrationTest : testing::Test {
  PointCloudCPU::Ptr target, source;
  Values initial;

  void SetUp() override {
    std::vector<Vector4> a, b;
    for (double y : {-1., 1.}) {
      for (double z : {-1., 1.}) {
        a.emplace_back(0, y, z, 1);
        a.emplace_back(1, y, z, 1);
        b.emplace_back(0, y, z, 1);
      }
    }
    target = std::make_shared<PointCloudCPU>(a);
    source = std::make_shared<PointCloudCPU>(b);
    Matrix4 cov = Matrix4::Zero();
    cov.diagonal() << .5, .25, .1, 0;
    target->add_covs(std::vector<Matrix4>(a.size(), cov));
    source->add_covs(std::vector<Matrix4>(b.size(), cov));
    initial.insert(1, pose(.2));
  }
};

TEST_F(RegistrationTest, ReassociateAcrossSteps) {
  NonlinearFactorGraph graph;
  graph.emplace_shared<IntegratedICPFactor>(Pose3(), 1, target, source);
  graph.addPrior<Pose3>(1, pose(.8), noiseModel::Isotropic::Sigma(6, .2));
  size_t count = 0;
  const auto result = RegistrationOptimizer(graph, initial).optimize([&](size_t i, const Values& x) {
    ++count;
    if (i == 1) EXPECT_NEAR(20.0 / 29, x.at<Pose3>(1).x(), 1e-5);
  });
  EXPECT_GE(count, 2u);
  EXPECT_NEAR(24.0 / 29, result.at<Pose3>(1).x(), 1e-5);
}

TEST_F(RegistrationTest, BinaryGICPWithPrior) {
  initial.insert(0, pose(0));
  NonlinearFactorGraph graph;
  graph.addPrior<Pose3>(0, pose(0), noiseModel::Isotropic::Sigma(6, .1));
  graph.emplace_shared<IntegratedGICPFactor>(0, 1, target, source);
  const auto result = RegistrationOptimizer(graph, initial).optimize();
  EXPECT_TRUE(result.at<Pose3>(0).equals(Pose3(), 1e-6));
  EXPECT_TRUE(result.at<Pose3>(1).equals(Pose3(), 1e-6));
}

#ifdef GTSAM_POINTS_USE_REGISTRATION_FACTOR
TEST_F(RegistrationTest, IndependentSnapshots) {
  NonlinearFactorGraph graph;
  graph.emplace_shared<IntegratedICPFactor>(Pose3(), 1, target, source);
  RegistrationOptimizer optimizer(graph, initial);
  auto first = optimizer.freeze(initial);
  Values moved;
  moved.insert(1, pose(1));
  const auto next = optimizer.freeze(moved);
  EXPECT_EQ(nullptr, dynamic_cast<const IntegratedMatchingCostFactor*>(first.at(0).get()));
  EXPECT_DOUBLE_EQ(2, first.error(moved));
  EXPECT_DOUBLE_EQ(0, next.error(moved));
  moved.update(1, pose(10));
  const auto empty = optimizer.freeze(moved);
  EXPECT_DOUBLE_EQ(0, empty.error(moved));
  EXPECT_TRUE(empty.at(0)->linearize(moved)->augmentedInformation().isZero());
}

TEST_F(RegistrationTest, FrozenGICPMatchesLegacySystem) {
  initial.update(1, Pose3(Rot3::Rz(.08), Point3(.2, .1, 0)));
  for (auto mode : {FusedCovCacheMode::FULL, FusedCovCacheMode::COMPACT, FusedCovCacheMode::NONE}) {
    NonlinearFactorGraph graph;
    auto match = make_shared_ptr<IntegratedGICPFactor>(Pose3(), 1, target, source);
    match->set_fused_cov_cache_mode(mode);
    graph.add(match);
    const auto before = match->linearize(initial)->augmentedInformation();
    const auto frozen = RegistrationOptimizer(graph, initial).freeze(initial);
    EXPECT_TRUE(before.isApprox(frozen.at(0)->linearize(initial)->augmentedInformation(), 1e-9));
    EXPECT_NEAR(graph.error(initial), frozen.error(initial), 1e-9);
  }
}
#endif
}  // namespace
