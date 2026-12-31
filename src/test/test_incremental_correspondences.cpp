// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>
#include <gtsam/slam/BetweenFactor.h>
#if __has_include(<gtsam/nonlinear/IncrementalFixedLagSmoother.h>)
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#endif
#include <gtsam_points/factors/integrated_gicp_factor.hpp>
#include <gtsam_points/factors/integrated_icp_factor.hpp>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam_points/types/point_cloud_cpu.hpp>

namespace {
using namespace gtsam;
using namespace gtsam_points;

Pose3 pose(double x) {
  return Pose3(Rot3(), Point3(x, 0, 0));
}

struct Clouds {
  std::shared_ptr<PointCloudCPU> target, source;
  Clouds() {
    std::vector<Vector4> src, dst;
    for (int y : {-1, 1})
      for (int z : {-1, 1}) {
        src.emplace_back(0, y, z, 1);
        src.emplace_back(-2, y, z, 1);
        for (double x : {0., 1., -0.35}) dst.emplace_back(x, y, z, 1);
      }
    target = std::make_shared<PointCloudCPU>(dst);
    source = std::make_shared<PointCloudCPU>(src);
    Matrix4 cov = Matrix4::Zero();
    cov.diagonal() << .5, .5, .5, 0;
    target->add_covs(std::vector<Matrix4>(dst.size(), cov));
    source->add_covs(std::vector<Matrix4>(src.size(), cov));
  }
};

template <typename Factor>
void check_relinearization() {
  Clouds c;
  ISAM2Params params;
  params.relinearizeSkip = 1;
  params.setRelinearizeThreshold(1e-6);
  ISAM2 isam(params);
  Values v;
  v.insert(0, pose(0));
  NonlinearFactorGraph graph;
  graph.addPrior<Pose3>(0, pose(.8), noiseModel::Isotropic::Sigma(6, .2));
  graph.emplace_shared<Factor>(pose(0), 0, c.target, c.source);
  isam.update(graph, v);
  // Four points initially match x=0. After the first step they match x=1
  // and four additional points enter the one-meter correspondence gate.
  EXPECT_NEAR(isam.calculateEstimate<Pose3>(0).x(), 20.0 / 29, 1e-8);
  isam.update();
  EXPECT_NEAR(isam.calculateEstimate<Pose3>(0).x(), 30.6 / 33, 1e-8);
}

TEST(Correspondences, ISAM2ICP) {
  check_relinearization<IntegratedICPFactor>();
}
TEST(Correspondences, ISAM2GICP) {
  check_relinearization<IntegratedGICPFactor>();
}

#if __has_include(<gtsam/nonlinear/IncrementalFixedLagSmoother.h>)
TEST(Correspondences, FixedLagICP) {
  Clouds c;
  ISAM2Params params;
  params.relinearizeSkip = 1;
  params.setRelinearizeThreshold(1e-6);
  params.findUnusedFactorSlots = true;
  IncrementalFixedLagSmoother smoother(2., params);
  Values root;
  root.insert(0, pose(0));
  NonlinearFactorGraph prior;
  prior.addPrior<Pose3>(0, pose(0), noiseModel::Isotropic::Sigma(6, .01));
  smoother.update(prior, root, {{0, 0.}});
  for (Key k = 1; k <= 7; ++k) {
    auto v = smoother.calculateEstimate();
    Values init;
    init.insert(k, v.at<Pose3>(k - 1));
    NonlinearFactorGraph graph;
    graph.emplace_shared<BetweenFactor<Pose3>>(k - 1, k, pose(.8), noiseModel::Isotropic::Sigma(6, .2));
    graph.emplace_shared<IntegratedICPFactor>(k - 1, k, c.target, c.source);
    smoother.update(graph, init, {{k, double(k)}});
    smoother.update();
    auto now = smoother.calculateEstimate();
    if (k >= 3) EXPECT_FALSE(now.exists(k - 3));
    EXPECT_NEAR(now.at<Pose3>(k).x() - now.at<Pose3>(k - 1).x(), .92727272727, 1e-8);
  }
}
#endif
}  // namespace
