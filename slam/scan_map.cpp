// SPDX-License-Identifier: MIT
// Scan-to-map odometry. Exact nearest-neighbor ICP and GICP.
#include <algorithm>
#include <map>
#include <limits>
#include <array>
#include <cmath>
#include <cstdint>
#include <gtsam/slam/RegistrationFactor.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam_points/features/covariance_estimation.hpp>
#include <nanoflann.hpp>
#include "covariance.hpp"
#include <Eigen/Cholesky>
#include <chrono>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <vector>

using namespace gtsam;
using Clock = std::chrono::steady_clock;
using Points = std::vector<Point3>;
using Covs = std::vector<Matrix3>;

struct Map {
  Points points;
  Covs covs;
  size_t kdtree_get_point_count() const { return points.size(); }
  double kdtree_get_pt(size_t i, size_t d) const { return points[i][d]; }
  template <class Box>
  bool kdtree_get_bbox(Box&) const {
    return false;
  }
  using Index = nanoflann::KDTreeSingleIndexDynamicAdaptor<nanoflann::L2_Simple_Adaptor<double, Map>, Map, 3>;
  Index index{3, *this};
  void insert(const Points& scan, const Covs& covariance, const Pose3& pose) {
    size_t first = points.size();
    const Matrix3 R = pose.rotation().matrix();
    for (const auto& p : scan) points.push_back(pose.transformFrom(p));
    for (const auto& C : covariance) covs.emplace_back(R * C * R.transpose());
    index.addPoints(first, points.size() - 1);
  }
  struct Neighbor {
    Point3 center;
    double second = 0;
    size_t id = std::numeric_limits<size_t>::max();
  };

  // The map is fixed within a single scan. By the triangle inequality
  // every competitor is at least second - ||p - center|| from p.
  size_t nearest(const Point3& p, Neighbor& cache) const {
    if (cache.id < points.size() && (p - points[cache.id]).norm() + (p - cache.center).norm() < cache.second) return cache.id;
    size_t ids[2];
    double d2[2];
    nanoflann::KNNResultSet<double> result(std::min<size_t>(2, points.size()));
    result.init(ids, d2);
    if (!index.findNeighbors(result, p.data(), nanoflann::SearchParams())) return points.size();
    cache.center = p;
    cache.second = points.size() > 1 ? std::sqrt(d2[1]) : std::numeric_limits<double>::infinity();
    cache.id = ids[0];
    return cache.id;
  }
};

struct Scan {
  Points dense, source;
  Covs denseCov, sourceCov;
  Scan(const std::string& dir, int frame, const gtsam_points::CovarianceEstimationParams* model) {
    std::ostringstream name;
    name << dir << "/" << std::setw(6) << std::setfill('0') << frame << ".bin";
    std::ifstream f(name.str(), std::ios::binary | std::ios::ate);
    if (!f) throw std::runtime_error(name.str());
    const auto size = f.tellg();
    f.seekg(0);
    uint32_t n, m;
    if (
      !f.read(reinterpret_cast<char*>(&n), 4) || !f.read(reinterpret_cast<char*>(&m), 4) || !m || n < m ||
      size != std::streamoff(8 + 24 * (uint64_t(n) + m)))
      throw std::runtime_error("invalid scan " + name.str());
    static_assert(sizeof(Point3) == 24);
    dense.resize(n);
    source.resize(m);
    if (!f.read(reinterpret_cast<char*>(dense.data()), 24ull * n) || !f.read(reinterpret_cast<char*>(source.data()), 24ull * m))
      throw std::runtime_error(name.str());
    for (const auto* cloud : {&dense, &source})
      for (const auto& p : *cloud)
        if (!p.allFinite()) throw std::runtime_error("invalid point in " + name.str());
    if (!model) return;
    if (n < static_cast<unsigned>(model->k_neighbors)) throw std::runtime_error("insufficient covariance samples");
    // Estimate once on the denser cloud. Sparse samples are a subset of it.
    std::vector<Vector4> pts;
    for (const auto& p : dense) pts.push_back(p.homogeneous());
    auto covs = gtsam_points::estimate_covariances(pts.data(), pts.size(), *model);
    std::map<std::array<double, 3>, size_t> indices;
    for (size_t i = 0; i < n; i++) {
      const auto& p = dense[i];
      indices[{p.x(), p.y(), p.z()}] = i;
      denseCov.emplace_back(covs[i].topLeftCorner<3, 3>());
    }
    for (const auto& p : source) sourceCov.push_back(denseCov.at(indices.at({p.x(), p.y(), p.z()})));
  }
};

Pose3 normalized(const Pose3& t) {
  const Eigen::Quaterniond q(t.rotation().matrix());
  return Pose3(Rot3(q.normalized().toRotationMatrix()), t.translation());
}

struct Diagnostics {
  int steps = 0;
  size_t hits = 0;
  bool converged = false;
  double step = 0;
};

// For a 3-D standard Cauchy, the radial CDF is
// 2/pi * (atan(r) - r/(1+r*r)). Its squared median radius fixes the
// conversion from a sample median to the squared scale parameter.
void cauchyWeights(RegistrationFactor::Correspondences& matches, const std::vector<double>& distances) {
  constexpr double medianRadiusSquared = 5.127676810499494;
  auto sorted = distances;
  auto mid = sorted.begin() + sorted.size() / 2;
  std::nth_element(sorted.begin(), mid, sorted.end());
  const double median = sorted.size() % 2 ? *mid : 0.5 * *mid + 0.5 * *std::max_element(sorted.begin(), mid);
  // Limit the scale at floating-point resolution for coincident scans.
  constexpr double eps = std::numeric_limits<double>::epsilon();
  const double scale2 =
    std::max({median / medianRadiusSquared, eps * eps * *std::max_element(mid, sorted.end()), std::numeric_limits<double>::min()});
  // IRLS for log(1 + d^2 / scale^2), up to a common positive multiplier.
  for (size_t i = 0; i < matches.size(); ++i) matches[i].information *= scale2 / (scale2 + distances[i]);
}

Pose3 alignScan(const Scan& scan, const Map& map, Pose3 pose, Diagnostics& stats, bool cauchy) {
  std::vector<Map::Neighbor> neighbors(scan.source.size());
  std::vector<double> distances;
  if (cauchy) distances.resize(scan.source.size());
  constexpr double tolerance = 1e-4;
  for (int iteration = 0; iteration < 100; iteration++) {
    const Matrix3 R = pose.rotation().matrix();
    // Parallel searches only read the map. Keep input order for the serial
    // scale estimate and normal equations, independent of thread count.
    RegistrationFactor::Correspondences matches(scan.source.size());
    bool failed = false;
#pragma omp parallel for schedule(static) reduction(|| : failed)
    for (size_t i = 0; i < scan.source.size(); i++) {
      const Point3& p = scan.source[i];
      const Point3 world = pose.transformFrom(p);
      const size_t j = map.nearest(world, neighbors[i]);
      if (j == map.points.size()) {
        failed = true;
        continue;
      }
      Matrix3 W = Matrix3::Identity();
      if (!scan.sourceCov.empty()) {
        Matrix3 cov = map.covs[j] + R * scan.sourceCov[i] * R.transpose();
        W = cov.inverse();
        W = ((W + W.transpose()) * 0.5).eval();
      }
      if (cauchy) {
        const Vector3 residual = world - map.points[j];
        const double d2 = residual.dot(W * residual);
        if (!(d2 >= 0) || !std::isfinite(d2)) failed = true;
        distances[i] = d2;
      }
      matches[i] = {map.points[j], p, W};
    }
    if (failed) throw std::runtime_error("no finite match");
    if (cauchy) cauchyWeights(matches, distances);
    stats.hits = matches.size();
    RegistrationFactor factor(Pose3(), 0, std::move(matches));
    Values state;
    state.insert(0, pose);
    const auto h = factor.linearize(state)->augmentedInformation();
    Eigen::LDLT<Matrix6> solver(h.topLeftCorner<6, 6>());
    if (solver.info() != Eigen::Success || !solver.isPositive() || solver.rcond() <= std::numeric_limits<double>::epsilon())
      throw std::runtime_error("degenerate registration");
    const Vector6 dx = solver.solve(h.topRightCorner<6, 1>());
    if (!dx.allFinite()) throw std::runtime_error("invalid step");
    stats.step = dx.norm();
    pose = pose.compose(Pose3::Expmap(dx));
    ++stats.steps;
    if (stats.step < tolerance) {
      stats.converged = true;
      break;
    }
  }
  return pose;
}

int main(int argc, char** argv) try {
  const bool gicp = argc > 3 && std::string(argv[3]) == "gicp";
  const int required = gicp ? 7 : 5;
  const bool cauchy = argc == required + 1 && std::string(argv[required]) == "--cauchy";
  if ((argc != required && !cauchy) || (!gicp && std::string(argv[3]) != "icp"))
    throw std::runtime_error("usage: scan_map CACHE COUNT {icp OUTPUT | gicp OUTPUT K VARIANCE_RATIO} [--cauchy]");
  gtsam_points::CovarianceEstimationParams model;
  if (gicp) model = covarianceModel(argv[5], argv[6]);
  const int n = std::stoi(argv[2]);
  Map map;
  if (n < 2) throw std::runtime_error("invalid count");
  std::ofstream out(std::string(argv[4]) + ".txt"), log(std::string(argv[4]) + ".csv");
  out.exceptions(std::ios::failbit | std::ios::badbit);
  log.exceptions(std::ios::failbit | std::ios::badbit);
  log << "frame,steps,hits,source,map_points,ms,converged,final_step\n";
  Pose3 pose;
  for (int i = 0; i < n; i++) {
    auto start = Clock::now();
    Scan scan(argv[1], i, gicp ? &model : nullptr);
    Diagnostics stats;
    if (i) pose = normalized(alignScan(scan, map, pose, stats, cauchy));
    map.insert(scan.dense, scan.denseCov, pose);
    const double ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    log << i << ',' << stats.steps << ',' << stats.hits << ',' << scan.source.size() << ',' << map.points.size() << ',' << ms << ','
        << (i == 0 || stats.converged) << ',' << stats.step << '\n';
    auto T = pose.matrix();
    for (int j = 0; j < 12; j++) out << std::setprecision(16) << T(j / 4, j % 4) << (j == 11 ? '\n' : ' ');
    if (i % 100 == 0) std::cerr << i << " steps=" << stats.steps << " hits=" << stats.hits << " ms=" << ms << '\n';
  }
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
