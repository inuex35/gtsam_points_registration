#include <iostream>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/nonlinear/LinearContainerFactor.h>

#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam_points/factors/loose_prior_factor.hpp>
#include "../../demo/lm_viewer.hpp"
#include <gtsam/slam/PriorFactor.h>

#include <gtsam_points/factors/linear_damping_factor.hpp>

int main(int argc, char** argv) {
  gtsam::Values values;
  values.insert(0, gtsam::Pose3(gtsam::Rot3::identity(), gtsam::Vector3(100.0, 0.0, 0.0)));

  gtsam::NonlinearFactorGraph graph;
  graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(0, gtsam::Pose3(), gtsam::noiseModel::Isotropic::Precision(6, 10.0));
  graph.emplace_shared<gtsam_points::LoosePriorFactor<gtsam::Pose3>>(0, gtsam::Pose3(), gtsam::noiseModel::Isotropic::Precision(6, 10.0));

  gtsam::LevenbergMarquardtParams lm_params;
  auto on_step = [](size_t iteration, const gtsam::Values& values) {
    std::cout << iteration << ":" << values.at<gtsam::Pose3>(0).translation().transpose() << std::endl;
  };
  gtsam_points::demo::optimize_with_viewer(graph, values, lm_params, on_step);


  gtsam::Matrix6 G = 10.0 * gtsam::Matrix6::Identity();
  gtsam::Vector6 g = gtsam::Vector6::Zero();
  // graph.at(1) = gtsam_points::make_shared_ptr<gtsam::LinearContainerFactor>(gtsam::HessianFactor(0, G, g, 0.0));

  graph.at(1) = gtsam_points::make_shared_ptr<gtsam_points::LinearDampingFactor>(0, 6, 10.0);

  gtsam_points::demo::optimize_with_viewer(graph, values, lm_params, on_step);
  


  return 0;
}