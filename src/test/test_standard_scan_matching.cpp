// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam_points/factors/integrated_icp_factor.hpp>
#include <gtsam_points/factors/integrated_gicp_factor.hpp>
#include "../scan_matching_lm.hpp"
#include <gtsam_points/types/point_cloud_cpu.hpp>

namespace {
template <typename Factor>
void check_matching() {
  using namespace gtsam_points;
  std::vector<Eigen::Vector4d> src, dst;
  for (int y : {-1, 1}) {
    for (int z : {-1, 1}) {
      src.emplace_back(0, y, z, 1);
      src.emplace_back(-2, y, z, 1);
      for (double x : {0.0, 1.0, -0.35}) dst.emplace_back(x, y, z, 1);
    }
  }
  auto source = std::make_shared<PointCloudCPU>(src);
  auto target = std::make_shared<PointCloudCPU>(dst);
  Eigen::Matrix4d cov = Eigen::Matrix4d::Zero();
  cov.diagonal() << 0.5, 0.5, 0.5, 0;
  source->add_covs(std::vector<Eigen::Matrix4d>(src.size(), cov));
  target->add_covs(std::vector<Eigen::Matrix4d>(dst.size(), cov));
  auto graph = [&] {
    gtsam::NonlinearFactorGraph factors;
    factors.add(make_shared_ptr<Factor>(gtsam::Pose3::Identity(), 0, target, source));
    factors.add(
      gtsam::PriorFactor<gtsam::Pose3>(0, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.8, 0, 0)), gtsam::noiseModel::Isotropic::Sigma(6, 0.2)));
    return factors;
  };
  gtsam::Values initial;
  initial.insert(0, gtsam::Pose3::Identity());
  double first_x = 0.0;
  const gtsam::Values result = demo::optimize_scan_matching(graph(), initial, {}, [&](size_t iteration, const gtsam::Values& values) {
    if (iteration == 1) first_x = values.at<gtsam::Pose3>(0).x();
  });
  EXPECT_NEAR(20.0 / 29, first_x, 1e-6);
  // Four correspondences switch to x=1. Four more enter the one-meter gate.
  const double expected = (25 * 0.8 + 4 * 1.0 + 4 * 1.65) / 33;
  EXPECT_NEAR(expected, result.at<gtsam::Pose3>(0).x(), 1e-6);

  gtsam::ISAM2Params incremental;
  incremental.relinearizeSkip = 1;
  incremental.relinearizeThreshold = 1e-6;
  gtsam::ISAM2 isam(incremental);
  isam.update(graph(), initial);
  for (int i = 0; i < 4; ++i) isam.update();
  EXPECT_NEAR(expected, isam.calculateEstimate<gtsam::Pose3>(0).x(), 1e-6);
}
}  // namespace

TEST(StandardScanMatching, ICP) {
  check_matching<gtsam_points::IntegratedICPFactor>();
}
TEST(StandardScanMatching, GICP) {
  check_matching<gtsam_points::IntegratedGICPFactor>();
}
