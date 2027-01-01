// SPDX-License-Identifier: MIT
#include "lidar_ba.hpp"
#include "vendor/smart_geometry_factor.hpp"
#include <gtsam/nonlinear/PriorFactor.h>
#include <Eigen/QR>
#include <array>
#include <map>
#include <iomanip>

namespace {
using namespace gtsam;
using Smart = gtsam_points::SmartGeometryFactor3D;

struct Observation {
  Key key;
  const Point3* local;
  Point3 position;
};

// Gaussian affine subspaces with known isotropic noise. Fit d signal
// variances along the largest eigenvectors. The mean has three parameters
// in all four models and cancels in comparisons.
int dimension(const Vector3& eigenvalues, double n, double variance) {
  double best = std::numeric_limits<double>::infinity();
  int rank = 0;
  for (int d = 0; d <= 3; ++d) {
    double bic = (3 * d - d * (d - 1) / 2) * std::log(n);
    for (int i = 0; i < 3; ++i) {
      const double v = i < 3 - d ? variance : std::max(variance, eigenvalues[i]);
      bic += n * (std::log(v) + eigenvalues[i] / v);
    }
    if (bic < best) {
      best = bic;
      rank = d;
    }
  }
  return rank;
}

// Test observability before Hessian projection can hide a
// nullspace. Eliminate translation and tilt of each fitted feature from the
// point-to-feature Jacobian. Pose zero defines the coordinate system.
void addInformation(
  const std::vector<Observation>& group,
  const Vector3& mean,
  const Matrix3& axes,
  int d,
  const std::vector<Pose3>& poses,
  Matrix& information) {
  Matrix feature(group.size(), d + 1);
  for (size_t i = 0; i < group.size(); ++i) {
    feature(i, 0) = 1;
    feature.row(i).tail(d) = (group[i].position - mean).transpose() * axes.rightCols(d);
  }
  const auto qr = feature.colPivHouseholderQr();
  if (qr.rank() != d + 1) return;
  for (int axis = 0; axis < 3 - d; ++axis) {
    Matrix J = Matrix::Zero(group.size(), information.cols());
    for (size_t i = 0; i < group.size(); ++i) {
      const auto& obs = group[i];
      if (!obs.key) continue;
      const Vector3 normal = poses[obs.key].rotation().unrotate(axes.col(axis));
      J.block<1, 6>(i, 6 * (obs.key - 1)) << obs.local->cross(normal).transpose(), normal.transpose();
    }
    const Matrix reduced = J - feature * qr.solve(J);
    information.noalias() += reduced.transpose() * reduced;
  }
}
}  // namespace

void GeometrySmoother::update(
  const BAConfig& config,
  size_t first,
  const std::vector<const std::vector<Point3>*>& scans,
  std::vector<Pose3>& poses,
  std::ostream& log) {
  const size_t count = scans.size();
  const Pose3 anchor = poses.front();
  // Map coordinates stay fixed at the shared scan. Express new poses in
  // the smoother's coordinate system, including its current anchor estimate.
  const Pose3 origin = smoother ? smoother->calculateEstimate<Pose3>(first) : Pose3();
  Values initial;
  std::vector<Pose3> relative;
  std::map<std::array<int64_t, 3>, std::vector<Observation>> cells;
  for (Key k = 0; k < count; ++k) {
    const Pose3 rel = k ? anchor.between(poses[k]) : Pose3();
    relative.push_back(rel);
    initial.insert(first + k, origin.compose(rel));
    for (const auto& p : *scans[k]) {
      const Point3 x = rel.transformFrom(p);
      const auto cell = (x.array() / config.cell).floor().cast<int64_t>().eval();
      cells[{cell[0], cell[1], cell[2]}].push_back({k, &p, x});
    }
  }
  const double variance = config.sigma * config.sigma;
  NonlinearFactorGraph graph;
  Matrix info = Matrix::Zero(6 * (count - 1), 6 * (count - 1));
  size_t lines = 0, planes = 0, used = 0;
  for (const auto& item : cells) {
    const auto& group = item.second;
    if (group.front().key == group.back().key || group.size() < 3) continue;
    Vector3 mean = Vector3::Zero();
    for (const auto& obs : group) mean += obs.position;
    mean /= group.size();
    Matrix3 scatter = Matrix3::Zero();
    for (const auto& obs : group) {
      const Vector3 x = obs.position - mean;
      scatter.noalias() += x * x.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Matrix3> eig(scatter / group.size());
    if (eig.info() != Eigen::Success) throw std::runtime_error("geometry decomposition failed");
    const int d = dimension(eig.eigenvalues(), group.size(), variance);
    if ((d != 1 && d != 2) || group.size() <= size_t(d + 1)) continue;
    const double scale = group.size() / variance;
    auto factor = d == 1 ? Smart::Edge(scale) : Smart::Plane(scale);
    for (const auto& obs : group) factor->add(*obs.local, first + obs.key);
    graph.add(factor);
    addInformation(group, mean, eig.eigenvectors(), d, relative, info);
    if (d == 1)
      ++lines;
    else
      ++planes;
    used += group.size();
  }
  const auto rank = info.colPivHouseholderQr().rank();
  const double before = graph.error(initial);
  double after = before;
  const bool observable = rank == info.cols();
  if (observable) {
    Values added;
    FixedLagSmoother::KeyTimestampMap times;
    const bool start = !smoother;
    for (Key k = start ? 0 : 1; k < count; ++k) {
      added.insert(first + k, initial.at<Pose3>(first + k));
      times.emplace(first + k, double(first + k));
    }
    NonlinearFactorGraph factors = graph;
    if (start) {
      // Relative geometry has a six-dimensional gauge. Only the first
      // pose of a connected segment needs a prior to define coordinates.
      smoother = std::make_unique<IncrementalFixedLagSmoother>(config.window - 1);
      factors.addPrior(first, origin, noiseModel::Unit::Create(6));
    }
    smoother->update(factors, added, times);
    const Values result = smoother->calculateEstimate();
    after = graph.error(result);
    if (!std::isfinite(after) || after > before) throw std::runtime_error("invalid geometry optimization");
    const Pose3 revised = result.at<Pose3>(first);
    for (Key k = 1; k < count; ++k) poses[k] = anchor.compose(revised.between(result.at<Pose3>(first + k)));
  } else {
    // No full-rank link to the next anchor. Keep the frontend poses and
    // start a new connected segment at the next observable window.
    smoother.reset();
  }
  log << first << ',' << first + count - 1 << ',' << lines << ',' << planes << ',' << used << ',' << rank << ',' << info.cols() << ',' << observable
      << ',' << observable << ',' << std::setprecision(16) << before << ',' << after << ',' << (smoother ? smoother->timestamps().size() : 0) << '\n';
}
