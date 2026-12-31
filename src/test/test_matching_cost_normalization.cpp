// SPDX-License-Identifier: MIT
// Test the normalization shared by CPU matching factors.

#include <gtest/gtest.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam_points/factors/integrated_icp_factor.hpp>
#include <gtsam_points/types/point_cloud_cpu.hpp>

TEST(MatchingCostNormalization, PointToPointErrorMatchesLinearization) {
  const std::vector<Eigen::Vector4d> points = {{0, 0, 0, 1}, {1, 0, 0, 1}, {0, 1, 0, 1}, {0, 0, 1, 1}};
  const auto cloud = std::make_shared<gtsam_points::PointCloudCPU>(points);
  gtsam_points::IntegratedICPFactor factor(gtsam::Pose3::Identity(), 0, cloud, cloud);
  gtsam::Values values;
  values.insert(0, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.1, 0, 0)));
  gtsam::VectorValues zero;
  zero.insert(0, gtsam::Vector6::Zero());

  // Linearization establishes the correspondences used by error().
  const auto linear = factor.linearize(values);
  EXPECT_NEAR(0.5 * points.size() * 0.1 * 0.1, linear->error(zero), 1e-12);
  EXPECT_NEAR(linear->error(zero), factor.error(values), 1e-12);
}
