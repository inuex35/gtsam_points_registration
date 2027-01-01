// SPDX-License-Identifier: MIT
// Estimate poses from a shared plane, line or point without a separate geometry variable.
//
// Minimizes a weighted sum of covariance eigenvalues of points observed across
// multiple Pose3 or Pose2 frames:
//   E(X_1, ..., X_K) = 0.5 * scale * sum_m w_m * lambda_m(Sigma)
//
// Unifies:
//   - 3D Plane BA         (Pose3, w = [1, 0, 0])
//   - 3D Edge BA          (Pose3, w = [1, 1, 0], singularity-free when lam_0 == lam_1)
//   - 3D Point Cluster BA (Pose3, w = [1, 1, 1])
//   - 2D Line BA          (Pose2, w = [1, 0])
//
// Construction accumulates per-pose moments. Error evaluation is O(K)
// and Hessian assembly is O(K^2) for K poses. Optional PSD projection
// adds a dense O(K^3) eigendecomposition. Finish adding points before use.

#pragma once

#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/Values.h>

#include <gtsam_points/util/gtsam_migration.hpp>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include <array>
#include <cmath>
#include <iostream>
#include <type_traits>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace gtsam_points {

template <class POSE>
class SmartGeometryFactor : public gtsam::NonlinearFactor {
public:
  using Base = gtsam::NonlinearFactor;
  using This = SmartGeometryFactor<POSE>;
  using shared_ptr = gtsam_points::shared_ptr<This>;

  static_assert(std::is_same_v<POSE, gtsam::Pose2> || std::is_same_v<POSE, gtsam::Pose3>);
  static constexpr int Dim = std::is_same_v<POSE, gtsam::Pose3> ? 3 : 2;
  static constexpr int DoF = gtsam::traits<POSE>::dimension;
  using Point = std::conditional_t<Dim == 3, gtsam::Point3, gtsam::Point2>;
  using VectorD = Eigen::Matrix<double, Dim, 1>;
  using MatrixD = Eigen::Matrix<double, Dim, Dim>;
  using MatrixH = Eigen::Matrix<double, Dim + 1, Dim + 1>;

  struct PointCluster {
    int count = 0;
    MatrixH P = MatrixH::Zero();  // sum of [p; 1] * [p; 1]^T

    void add(const VectorD& p) {
      Eigen::Matrix<double, Dim + 1, 1> ph;
      ph.template head<Dim>() = p;
      ph[Dim] = 1.0;
      P.noalias() += ph * ph.transpose();
      ++count;
    }
  };

  struct Distribution {
    int total_points = 0;
    VectorD mean = VectorD::Zero();
    MatrixD covariance = MatrixD::Zero();
    VectorD eigenvalues = VectorD::Zero();  // ascending
    MatrixD eigenvectors = MatrixD::Identity();
  };

  struct Params {
    double scale = 1.0;
    bool project_psd = true;
    double psd_min_eig = 0.0;
    double eig_eps = 1e-9;
  };

  SmartGeometryFactor() : weights_(VectorD::Zero()), params_() {}

  explicit SmartGeometryFactor(const VectorD& weights, const Params& params = Params()) : weights_(weights), params_(params) {}

  static shared_ptr Plane(double scale = 1.0, bool project_psd = true) {
    static_assert(Dim == 3, "Plane requires Pose3");
    return makeGeometry(1, scale, project_psd);
  }

  static shared_ptr Edge(double scale = 1.0, bool project_psd = true) {
    static_assert(Dim == 3, "Edge requires Pose3");
    return makeGeometry(2, scale, project_psd);
  }

  static shared_ptr PointClusterFactor(double scale = 1.0, bool project_psd = true) {
    static_assert(Dim == 3, "PointClusterFactor requires Pose3");
    return makeGeometry(3, scale, project_psd);
  }

  static shared_ptr Line2D(double scale = 1.0, bool project_psd = true) {
    static_assert(Dim == 2, "Line2D requires Pose2");
    return makeGeometry(1, scale, project_psd);
  }

  void add(const Point& pt_local, gtsam::Key pose_key) {
    auto it = key_to_index_.find(pose_key);
    size_t idx = 0;
    if (it == key_to_index_.end()) {
      idx = keys_.size();
      key_to_index_.emplace(pose_key, idx);
      keys_.push_back(pose_key);
      clusters_.emplace_back();
    } else {
      idx = it->second;
    }
    clusters_[idx].add(pt_local);
    ++total_points_;
  }

  int numPoints() const { return total_points_; }
  size_t numPoses() const { return keys_.size(); }
  const VectorD& weights() const { return weights_; }
  const Params& params() const { return params_; }

  gtsam::NonlinearFactor::shared_ptr clone() const override { return gtsam_points::make_shared_ptr<This>(*this); }

  size_t dim() const override { return keys_.size() * DoF; }

  void print(const std::string& s = "", const gtsam::KeyFormatter& keyFormatter = gtsam::DefaultKeyFormatter) const override {
    std::cout << s << "SmartGeometryFactor<" << Dim << "D>(";
    for (size_t i = 0; i < keys_.size(); ++i) {
      if (i > 0) std::cout << ", ";
      std::cout << keyFormatter(keys_[i]);
    }
    std::cout << ") |points|=" << total_points_ << " weights=[" << weights_.transpose() << "] scale=" << params_.scale << std::endl;
  }

  bool equals(const gtsam::NonlinearFactor& expected, double tol = 1e-9) const override {
    const auto* e = dynamic_cast<const This*>(&expected);
    if (!e || !Base::equals(expected, tol)) return false;
    if (total_points_ != e->total_points_ || clusters_.size() != e->clusters_.size()) return false;
    if (!weights_.isApprox(e->weights_, tol)) return false;
    if (
      params_.project_psd != e->params_.project_psd || std::abs(params_.scale - e->params_.scale) > tol ||
      std::abs(params_.psd_min_eig - e->params_.psd_min_eig) > tol || std::abs(params_.eig_eps - e->params_.eig_eps) > tol)
      return false;
    for (size_t i = 0; i < clusters_.size(); ++i) {
      if (clusters_[i].count != e->clusters_[i].count || !clusters_[i].P.isApprox(e->clusters_[i].P, tol)) {
        return false;
      }
    }
    return true;
  }

  Distribution computeDistribution(const gtsam::Values& values) const { return distribution(poseMatrices(values)); }

  double error(const gtsam::Values& values) const override { return cost(computeDistribution(values)); }

  gtsam::GaussianFactor::shared_ptr linearize(const gtsam::Values& values) const override {
    const auto poses = poseMatrices(values);
    const auto dist = distribution(poses);
    const size_t K = poses.size();
    gtsam::Vector gradient = gtsam::Vector::Zero(dim());
    gtsam::Matrix hessian = gtsam::Matrix::Zero(dim(), dim());
    if (dist.total_points > 0) {
      derivatives(poses, dist, gradient, hessian);
      if (params_.project_psd) projectPSD(hessian);
    }
    std::vector<gtsam::Matrix> Gs;
    std::vector<gtsam::Vector> gs;
    Gs.reserve(K * (K + 1) / 2);
    gs.reserve(K);
    for (size_t i = 0; i < K; ++i) {
      for (size_t j = i; j < K; ++j) {
        Gs.emplace_back(hessian.block(i * DoF, j * DoF, DoF, DoF));
      }
    }
    for (size_t i = 0; i < K; ++i) {
      gs.emplace_back(-gradient.segment(i * DoF, DoF));
    }

    return gtsam_points::make_shared_ptr<gtsam::HessianFactor>(keys_, Gs, gs, 2.0 * cost(dist));
  }

private:
  // The squared distance to a fitted subspace is the sum of the smallest
  // eigenvalues, one for each dimension normal to that subspace.
  static shared_ptr makeGeometry(int codimension, double scale, bool project_psd) {
    VectorD weights = VectorD::Zero();
    weights.head(codimension).setOnes();
    return gtsam_points::make_shared_ptr<This>(weights, Params{scale, project_psd});
  }

  static const std::array<MatrixH, DoF>& generators() {
    static const auto basis = [] {
      std::array<MatrixH, DoF> result;
      using Tangent = typename POSE::TangentVector;
      for (int a = 0; a < DoF; ++a) result[a] = POSE::Hat(Tangent::Unit(a));
      return result;
    }();
    return basis;
  }

  std::vector<MatrixH> poseMatrices(const gtsam::Values& values) const {
    std::vector<MatrixH> poses;
    poses.reserve(keys_.size());
    for (auto key : keys_) poses.push_back(values.at<POSE>(key).matrix());
    return poses;
  }

  Distribution distribution(const std::vector<MatrixH>& poses) const {
    Distribution dist;
    dist.total_points = total_points_;
    if (!total_points_) return dist;
    MatrixH moment = MatrixH::Zero();
    for (size_t k = 0; k < poses.size(); ++k) moment.noalias() += poses[k] * clusters_[k].P * poses[k].transpose();
    moment /= total_points_;
    dist.mean = moment.template topRightCorner<Dim, 1>();
    const MatrixD covariance = moment.template topLeftCorner<Dim, Dim>() - dist.mean * dist.mean.transpose();
    dist.covariance = 0.5 * (covariance + covariance.transpose());
    Eigen::SelfAdjointEigenSolver<MatrixD> eig(dist.covariance);
    if (eig.info() != Eigen::Success) throw std::runtime_error("SmartGeometryFactor covariance decomposition failed");
    dist.eigenvalues = eig.eigenvalues();
    dist.eigenvectors = eig.eigenvectors();
    return dist;
  }

  double cost(const Distribution& dist) const { return 0.5 * params_.scale * weights_.dot(dist.eigenvalues); }

  void projectPSD(gtsam::Matrix& hessian) const {
    Eigen::SelfAdjointEigenSolver<gtsam::Matrix> eig(hessian);
    if (eig.info() != Eigen::Success) throw std::runtime_error("SmartGeometryFactor Hessian decomposition failed");
    const auto clamped = eig.eigenvalues().cwiseMax(params_.psd_min_eig);
    hessian.noalias() = eig.eigenvectors() * clamped.asDiagonal() * eig.eigenvectors().transpose();
  }

  // Differentiate E[xx'] - mean * mean' for a homogeneous moment variation.
  MatrixD centered(const MatrixH& moment, const VectorD& mean) const {
    const VectorD first = moment.template topRightCorner<Dim, 1>();
    return (moment.template topLeftCorner<Dim, Dim>() - first * mean.transpose() - mean * first.transpose()) / total_points_;
  }

  void derivatives(const std::vector<MatrixH>& poses, const Distribution& dist, gtsam::Vector& gradient, gtsam::Matrix& hessian) const {
    const auto& basis = generators();
    const auto& U = dist.eigenvectors;
    const MatrixD projector = U * weights_.asDiagonal() * U.transpose();
    MatrixD curvature = MatrixD::Zero();
    for (int m = 0; m < Dim; ++m) {
      for (int r = m + 1; r < Dim; ++r) {
        // Equal weights cancel the singular term even for repeated eigenvalues.
        const double gap = dist.eigenvalues[m] - dist.eigenvalues[r];
        if (std::abs(gap) > params_.eig_eps) curvature(m, r) = (weights_[m] - weights_[r]) / gap;
      }
    }

    struct Variation {
      VectorD mean;
      MatrixD spectral;
    };
    std::vector<Variation> changes(dim());
    for (size_t i = 0; i < changes.size(); ++i) {
      const auto& T = poses[i / DoF];
      const auto& P = clusters_[i / DoF].P;
      const auto& A = basis[i % DoF];
      const MatrixH d = T * (A * P + P * A.transpose()) * T.transpose();
      changes[i].mean = d.template topRightCorner<Dim, 1>() / total_points_;
      changes[i].spectral = U.transpose() * centered(d, dist.mean) * U;
      gradient[i] = 0.5 * params_.scale * weights_.dot(changes[i].spectral.diagonal());
    }

    for (size_t i = 0; i < changes.size(); ++i) {
      const auto& x = changes[i];
      for (size_t j = i; j < changes.size(); ++j) {
        const auto& y = changes[j];
        // Different poses interact through the mean and the eigenvectors.
        double h = -x.mean.dot(projector * y.mean);
        for (int m = 0; m < Dim; ++m)
          for (int r = m + 1; r < Dim; ++r) h += curvature(m, r) * x.spectral(r, m) * y.spectral(r, m);
        // Only a diagonal pose block has a second moment derivative.
        if (i / DoF == j / DoF) {
          const auto& T = poses[i / DoF];
          const auto& P = clusters_[i / DoF].P;
          const auto& A = basis[i % DoF];
          const auto& B = basis[j % DoF];
          const MatrixH AB = 0.5 * (A * B + B * A);
          const MatrixH d2 = T * (AB * P + A * P * B.transpose() + B * P * A.transpose() + P * AB.transpose()) * T.transpose();
          h += 0.5 * projector.cwiseProduct(centered(d2, dist.mean)).sum();
        }
        hessian(i, j) = hessian(j, i) = params_.scale * h;
      }
    }
  }

  VectorD weights_;
  Params params_;
  int total_points_ = 0;
  std::unordered_map<gtsam::Key, size_t> key_to_index_;
  std::vector<PointCluster> clusters_;
};

using SmartGeometryFactor3D = SmartGeometryFactor<gtsam::Pose3>;
using SmartGeometryFactor2D = SmartGeometryFactor<gtsam::Pose2>;

}  // namespace gtsam_points
