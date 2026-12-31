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
// Complexity is O(K^2) independent of the number of points N via per-pose
// homogeneous moment aggregation. Fully const and thread-safe.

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
#include <unordered_map>
#include <vector>

namespace gtsam_points {

namespace detail {

template <class POSE>
struct EigenvaluePoseTraits;

template <>
struct EigenvaluePoseTraits<gtsam::Pose3> {
  static constexpr int Dim = 3;
  static constexpr int DoF = 6;
  using Point = gtsam::Point3;
  using VectorD = Eigen::Matrix<double, 3, 1>;
  using MatrixD = Eigen::Matrix<double, 3, 3>;
  using MatrixH = Eigen::Matrix<double, 4, 4>;
  using Tangent = Eigen::Matrix<double, 6, 1>;

  static MatrixH toMatrix(const gtsam::Pose3& p) { return p.matrix(); }

  static MatrixD hat3(const VectorD& w) {
    MatrixD W;
    W << 0.0, -w.z(), w.y(),
         w.z(), 0.0, -w.x(),
        -w.y(), w.x(), 0.0;
    return W;
  }

  static MatrixH hat(const Tangent& xi) {
    // GTSAM Pose3::Expmap order: [wx, wy, wz, vx, vy, vz]
    MatrixH X = MatrixH::Zero();
    X.block<3, 3>(0, 0) = hat3(xi.head<3>());
    X.block<3, 1>(0, 3) = xi.tail<3>();
    return X;
  }

  static std::array<MatrixH, DoF> generators() {
    std::array<MatrixH, DoF> E;
    for (int a = 0; a < DoF; ++a) {
      Tangent e = Tangent::Zero();
      e[a] = 1.0;
      E[a] = hat(e);
    }
    return E;
  }
};

template <>
struct EigenvaluePoseTraits<gtsam::Pose2> {
  static constexpr int Dim = 2;
  static constexpr int DoF = 3;
  using Point = gtsam::Point2;
  using VectorD = Eigen::Matrix<double, 2, 1>;
  using MatrixD = Eigen::Matrix<double, 2, 2>;
  using MatrixH = Eigen::Matrix<double, 3, 3>;
  using Tangent = Eigen::Matrix<double, 3, 1>;

  static MatrixH toMatrix(const gtsam::Pose2& p) { return p.matrix(); }

  static MatrixH hat(const Tangent& xi) {
    // GTSAM Pose2::Expmap order: [vx, vy, theta]
    MatrixH X = MatrixH::Zero();
    X(0, 1) = -xi[2];
    X(1, 0) = xi[2];
    X.block<2, 1>(0, 2) = xi.head<2>();
    return X;
  }

  static std::array<MatrixH, DoF> generators() {
    std::array<MatrixH, DoF> E;
    for (int a = 0; a < DoF; ++a) {
      Tangent e = Tangent::Zero();
      e[a] = 1.0;
      E[a] = hat(e);
    }
    return E;
  }
};

}  // namespace detail

template <class POSE>
class SmartGeometryFactor : public gtsam::NonlinearFactor {
public:
  using Base = gtsam::NonlinearFactor;
  using This = SmartGeometryFactor<POSE>;
  using shared_ptr = gtsam_points::shared_ptr<This>;

  using Traits = detail::EigenvaluePoseTraits<POSE>;
  static constexpr int Dim = Traits::Dim;
  static constexpr int DoF = Traits::DoF;
  using Point = typename Traits::Point;
  using VectorD = typename Traits::VectorD;
  using MatrixD = typename Traits::MatrixD;
  using MatrixH = typename Traits::MatrixH;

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

  explicit SmartGeometryFactor(const VectorD& weights, const Params& params = Params())
      : weights_(weights), params_(params) {}

  template <class P = POSE, std::enable_if_t<std::is_same_v<P, gtsam::Pose3>, int> = 0>
  static shared_ptr Plane(double scale = 1.0, bool project_psd = true) {
    Params p;
    p.scale = scale;
    p.project_psd = project_psd;
    return gtsam_points::make_shared_ptr<This>(Eigen::Vector3d(1.0, 0.0, 0.0), p);
  }

  template <class P = POSE, std::enable_if_t<std::is_same_v<P, gtsam::Pose3>, int> = 0>
  static shared_ptr Edge(double scale = 1.0, bool project_psd = true) {
    Params p;
    p.scale = scale;
    p.project_psd = project_psd;
    return gtsam_points::make_shared_ptr<This>(Eigen::Vector3d(1.0, 1.0, 0.0), p);
  }

  template <class P = POSE, std::enable_if_t<std::is_same_v<P, gtsam::Pose3>, int> = 0>
  static shared_ptr PointClusterFactor(double scale = 1.0, bool project_psd = true) {
    Params p;
    p.scale = scale;
    p.project_psd = project_psd;
    return gtsam_points::make_shared_ptr<This>(Eigen::Vector3d(1.0, 1.0, 1.0), p);
  }

  template <class P = POSE, std::enable_if_t<std::is_same_v<P, gtsam::Pose2>, int> = 0>
  static shared_ptr Line2D(double scale = 1.0, bool project_psd = true) {
    Params p;
    p.scale = scale;
    p.project_psd = project_psd;
    return gtsam_points::make_shared_ptr<This>(Eigen::Vector2d(1.0, 0.0), p);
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

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return gtsam_points::make_shared_ptr<This>(*this);
  }

  size_t dim() const override {
    return keys_.size() * DoF;
  }

  void print(const std::string& s = "", const gtsam::KeyFormatter& keyFormatter = gtsam::DefaultKeyFormatter) const override {
    std::cout << s << "SmartGeometryFactor<" << Dim << "D>(";
    for (size_t i = 0; i < keys_.size(); ++i) {
      if (i > 0) std::cout << ", ";
      std::cout << keyFormatter(keys_[i]);
    }
    std::cout << ") |points|=" << total_points_ << " weights=[" << weights_.transpose()
              << "] scale=" << params_.scale << std::endl;
  }

  bool equals(const gtsam::NonlinearFactor& expected, double tol = 1e-9) const override {
    const auto* e = dynamic_cast<const This*>(&expected);
    if (!e || !Base::equals(expected, tol)) return false;
    if (total_points_ != e->total_points_ || clusters_.size() != e->clusters_.size()) return false;
    if (!weights_.isApprox(e->weights_, tol)) return false;
    if (std::abs(params_.scale - e->params_.scale) > tol) return false;
    for (size_t i = 0; i < clusters_.size(); ++i) {
      if (clusters_[i].count != e->clusters_[i].count || !clusters_[i].P.isApprox(e->clusters_[i].P, tol)) {
        return false;
      }
    }
    return true;
  }

  Distribution computeDistribution(const gtsam::Values& values) const {
    Distribution dist;
    MatrixH A_total = MatrixH::Zero();
    for (size_t k = 0; k < keys_.size(); ++k) {
      const MatrixH T = Traits::toMatrix(values.at<POSE>(keys_[k]));
      A_total.noalias() += T * clusters_[k].P * T.transpose();
      dist.total_points += clusters_[k].count;
    }
    if (dist.total_points == 0) {
      return dist;
    }
    const double invN = 1.0 / static_cast<double>(dist.total_points);
    dist.mean = invN * A_total.template block<Dim, 1>(0, Dim);
    dist.covariance = invN * A_total.template block<Dim, Dim>(0, 0) - dist.mean * dist.mean.transpose();
    dist.covariance = 0.5 * (dist.covariance + dist.covariance.transpose());

    Eigen::SelfAdjointEigenSolver<MatrixD> eig(dist.covariance);
    dist.eigenvalues = eig.eigenvalues();
    dist.eigenvectors = eig.eigenvectors();
    return dist;
  }

  double error(const gtsam::Values& values) const override {
    const Distribution dist = computeDistribution(values);
    if (dist.total_points == 0) {
      return 0.0;
    }
    return 0.5 * params_.scale * weights_.dot(dist.eigenvalues);
  }

  gtsam::GaussianFactor::shared_ptr linearize(const gtsam::Values& values) const override {
    const size_t K = keys_.size();
    const int total_dof = static_cast<int>(K) * DoF;

    std::vector<MatrixH> poses(K);
    for (size_t k = 0; k < K; ++k) {
      poses[k] = Traits::toMatrix(values.at<POSE>(keys_[k]));
    }

    const Distribution dist = computeDistribution(values);
    Eigen::VectorXd gradient = Eigen::VectorXd::Zero(total_dof);
    Eigen::MatrixXd hessian = Eigen::MatrixXd::Zero(total_dof, total_dof);
    double err = 0.0;

    if (dist.total_points > 0) {
      err = 0.5 * params_.scale * weights_.dot(dist.eigenvalues);

      const double invN = 1.0 / static_cast<double>(dist.total_points);
      const double invN2 = invN * invN;
      const VectorD& mu = dist.mean;
      const VectorD& lam = dist.eigenvalues;
      const MatrixD& U = dist.eigenvectors;
      const auto E = Traits::generators();

      std::vector<std::array<MatrixD, DoF>> dSigma(K);
      std::vector<std::array<VectorD, DoF>> da(K);
      std::vector<std::array<MatrixD, DoF>> M(K);

      for (size_t k = 0; k < K; ++k) {
        const MatrixH& T = poses[k];
        const MatrixH& P = clusters_[k].P;
        for (int a = 0; a < DoF; ++a) {
          const MatrixH dA = T * (E[a] * P + P * E[a].transpose()) * T.transpose();
          const MatrixD dA_xx = dA.template block<Dim, Dim>(0, 0);
          const VectorD da_x = dA.template block<Dim, 1>(0, Dim);
          da[k][a] = da_x;
          dSigma[k][a] = invN * (dA_xx - da_x * mu.transpose() - mu * da_x.transpose());
          M[k][a] = U.transpose() * dSigma[k][a] * U;

          double g_ka = 0.0;
          for (int m = 0; m < Dim; ++m) {
            g_ka += weights_[m] * M[k][a](m, m);
          }
          gradient[static_cast<int>(k) * DoF + a] = 0.5 * params_.scale * g_ka;
        }
      }

      MatrixD W_U = MatrixD::Zero();
      for (int m = 0; m < Dim; ++m) {
        if (weights_[m] != 0.0) {
          W_U.noalias() += weights_[m] * (U.col(m) * U.col(m).transpose());
        }
      }

      // When w_m == w_r (e.g. 3D Edge BA), eig_coeff(m, r) == 0 identically,
      // eliminating the degenerate-eigenvalue singularity when lam_m == lam_r.
      MatrixD eig_coeff = MatrixD::Zero();
      for (int m = 0; m < Dim; ++m) {
        for (int r = m + 1; r < Dim; ++r) {
          const double dw = weights_[m] - weights_[r];
          if (std::abs(dw) > 0.0) {
            const double dlam = lam[m] - lam[r];
            if (std::abs(dlam) > params_.eig_eps) {
              eig_coeff(m, r) = dw / dlam;
            }
          }
        }
      }

      for (size_t k = 0; k < K; ++k) {
        const MatrixH& T = poses[k];
        const MatrixH& P = clusters_[k].P;

        for (int a = 0; a < DoF; ++a) {
          for (int b = a; b < DoF; ++b) {
            const MatrixH Eab_sym = 0.5 * (E[a] * E[b] + E[b] * E[a]);
            const MatrixH d2A = T * (Eab_sym * P + E[a] * P * E[b].transpose() +
                                     E[b] * P * E[a].transpose() + P * Eab_sym.transpose()) * T.transpose();
            const MatrixD d2A_xx = d2A.template block<Dim, Dim>(0, 0);
            const VectorD d2a_x = d2A.template block<Dim, 1>(0, Dim);

            const MatrixD d2Sigma =
                invN * (d2A_xx - d2a_x * mu.transpose() - mu * d2a_x.transpose()) -
                invN2 * (da[k][a] * da[k][b].transpose() + da[k][b] * da[k][a].transpose());

            double h = 0.5 * (W_U.cwiseProduct(d2Sigma)).sum();
            for (int m = 0; m < Dim; ++m) {
              for (int r = m + 1; r < Dim; ++r) {
                if (eig_coeff(m, r) != 0.0) {
                  h += eig_coeff(m, r) * M[k][a](r, m) * M[k][b](r, m);
                }
              }
            }
            h *= params_.scale;
            const int row = static_cast<int>(k) * DoF + a;
            const int col = static_cast<int>(k) * DoF + b;
            hessian(row, col) = h;
            hessian(col, row) = h;
          }
        }

        for (size_t l = k + 1; l < K; ++l) {
          for (int a = 0; a < DoF; ++a) {
            for (int b = 0; b < DoF; ++b) {
              const MatrixD d2Sigma =
                  -invN2 * (da[k][a] * da[l][b].transpose() + da[l][b] * da[k][a].transpose());

              double h = 0.5 * (W_U.cwiseProduct(d2Sigma)).sum();
              for (int m = 0; m < Dim; ++m) {
                for (int r = m + 1; r < Dim; ++r) {
                  if (eig_coeff(m, r) != 0.0) {
                    h += eig_coeff(m, r) * M[k][a](r, m) * M[l][b](r, m);
                  }
                }
              }
              h *= params_.scale;
              const int row = static_cast<int>(k) * DoF + a;
              const int col = static_cast<int>(l) * DoF + b;
              hessian(row, col) = h;
              hessian(col, row) = h;
            }
          }
        }
      }

      if (params_.project_psd) {
        Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> heig(hessian);
        Eigen::VectorXd clamped = heig.eigenvalues().cwiseMax(params_.psd_min_eig);
        hessian = heig.eigenvectors() * clamped.asDiagonal() * heig.eigenvectors().transpose();
      }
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

    return gtsam_points::make_shared_ptr<gtsam::HessianFactor>(keys_, Gs, gs, 2.0 * err);
  }

private:
  VectorD weights_;
  Params params_;
  int total_points_ = 0;
  std::unordered_map<gtsam::Key, size_t> key_to_index_;
  std::vector<PointCluster> clusters_;
};

using SmartGeometryFactor3D = SmartGeometryFactor<gtsam::Pose3>;
using SmartGeometryFactor2D = SmartGeometryFactor<gtsam::Pose2>;

}  // namespace gtsam_points
