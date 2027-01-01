#pragma once
#include <gtsam_points/features/covariance_estimation.hpp>
#include <cmath>
#include <stdexcept>
#include <string>

inline gtsam_points::CovarianceEstimationParams covarianceModel(const char* neighbors, const char* ratio) {
  gtsam_points::CovarianceEstimationParams model;
  model.k_neighbors = std::stoi(neighbors);
  const double variance = std::stod(ratio);
  if (model.k_neighbors < 3 || !(variance > 0 && variance <= 1))
    throw std::invalid_argument("expected K >= 3 and normal/tangential variance ratio in (0,1]");
  model.eigen_values = Eigen::Vector3d(variance, 1, 1);
  return model;
}
