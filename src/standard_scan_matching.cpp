// SPDX-License-Identifier: MIT
#include <iostream>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam_points/factors/integrated_icp_factor.hpp>
#include <gtsam_points/optimizers/registration_optimizer.hpp>
#include <gtsam_points/config.hpp>
#include <gtsam_points/types/point_cloud_cpu.hpp>
#include <gtsam_points/util/read_points.hpp>

int main() {
  using namespace gtsam_points;
  const auto target = std::make_shared<PointCloudCPU>(read_points("data/kitti_00/000000.bin"));
  const auto source = std::make_shared<PointCloudCPU>(read_points("data/kitti_00/000001.bin"));
  if (!target->size() || !source->size()) {
    std::cerr << "Run from the repository root with data/kitti_00 available.\n";
    return 1;
  }

  auto graph = [&] {
    gtsam::NonlinearFactorGraph factors;
    auto match = make_shared_ptr<IntegratedICPFactor>(gtsam::Pose3::Identity(), 0, target, source);
    match->set_max_correspondence_distance(5.0);
    factors.add(match);
    return factors;
  };
  gtsam::Values initial;
  initial.insert(0, gtsam::Pose3::Identity());
#ifdef GTSAM_POINTS_USE_REGISTRATION_FACTOR
  std::cout << "Batch ICP using gtsam::RegistrationFactor\n";
#else
  std::cout << "Batch ICP using IntegratedICPFactor\n";
#endif
  const auto batch = RegistrationOptimizer(graph(), initial).optimize();
  std::cout << "LM target_T_source\n" << batch.at<gtsam::Pose3>(0).matrix() << std::endl;

  gtsam::ISAM2Params params;
  params.relinearizeSkip = 1;
  params.relinearizeThreshold = 1e-5;
  gtsam::ISAM2 isam(params);
  isam.update(graph(), initial);
  for (int i = 0; i < 50; ++i) {
    if (!isam.update().variablesRelinearized) break;
  }
  std::cout << "iSAM2 target_T_source\n" << isam.calculateEstimate<gtsam::Pose3>(0).matrix() << std::endl;
}
