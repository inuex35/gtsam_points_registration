// SPDX-License-Identifier: MIT
// Scan-to-map odometry. Exact nearest-neighbor GICP.
#include <algorithm>
#include <map>
#include <limits>
#include <array>
#include <cmath>
#include <cstdint>
#include <gtsam/slam/RegistrationFactor.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/linear/LossFunctions.h>
#include <gtsam/nonlinear/Values.h>
#include <memory>
#include <gtsam_points/features/covariance_estimation.hpp>
#include <nanoflann.hpp>
#include <omp.h>
#include "covariance.hpp"
#include "lidar_ba.hpp"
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
  // Each tree covers a disjoint contiguous range of world points. Keep
  // references to the vector itself so appending can reallocate its storage.
  struct Block {
    const Points& points;
    const size_t begin, count;
    using Tree = nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<double, Block>, Block, 3>;
    Tree tree;
    Block(const Points& points, size_t begin) : points(points), begin(begin), count(points.size() - begin), tree(3, *this) {
      tree.buildIndex();
    }
    size_t kdtree_get_point_count() const { return count; }
    double kdtree_get_pt(size_t i, size_t d) const { return points[begin + i][d]; }
    template <class Box>
    bool kdtree_get_bbox(Box&) const { return false; }
  };
  struct Result : nanoflann::KNNResultSet<double> {
    using KNNResultSet::KNNResultSet;
    size_t offset = 0;
    bool addPoint(double d, size_t i) { return KNNResultSet::addPoint(d, offset + i); }
  };
  std::vector<std::unique_ptr<Block>> blocks;
  std::unique_ptr<Block> active;

  void append(const Points& scan, const Covs& covariance, const Pose3& pose) {
    const Matrix3 R = pose.rotation().matrix();
    for (const auto& p : scan) points.push_back(pose.transformFrom(p));
    for (const auto& C : covariance) covs.emplace_back(R * C * R.transpose());
  }

  // Binary counter: each set bit represents one tree covering 2^k
  // sealed batches. Merge the trailing ones when adding the next batch.
  size_t batches = 0;
  void indexSuffix(size_t begin, bool seal) {
    active.reset();
    if (!seal) {
      active = std::make_unique<Block>(points, begin);
      return;
    }
    for (size_t bits = batches++; bits & 1; bits >>= 1) {
      begin = blocks.back()->begin;
      blocks.pop_back();
    }
    blocks.push_back(std::make_unique<Block>(points, begin));
  }
  void insert(const Points& scan, const Covs& covariance, const Pose3& pose) {
    const size_t first = points.size();
    append(scan, covariance, pose);
    indexSuffix(first, true);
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
    Result result(std::min<size_t>(2, points.size()));
    result.init(ids, d2);
    const nanoflann::SearchParams params;
    // Share the two best distances across trees for exact global pruning.
    auto search = [&](const Block& block) {
      result.offset = block.begin;
      block.tree.findNeighbors(result, p.data(), params);
    };
    if (active) search(*active);
    for (auto it = blocks.rbegin(); it != blocks.rend(); ++it) search(**it);
    if (!result.full()) return points.size();
    cache.center = p;
    cache.second = points.size() > 1 ? std::sqrt(d2[1]) : std::numeric_limits<double>::infinity();
    cache.id = ids[0];
    return cache.id;
  }
};

struct Scan {
  Points dense, source;
  Covs denseCov, sourceCov;
  Scan(const std::string& dir, int frame, const gtsam_points::CovarianceEstimationParams& model) {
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
    if (n < static_cast<unsigned>(model.k_neighbors)) throw std::runtime_error("insufficient covariance samples");
    // Estimate once on the denser cloud. Sparse samples are a subset of it.
    std::vector<Vector4> pts;
    for (const auto& p : dense) pts.push_back(p.homogeneous());
    auto covs = gtsam_points::estimate_covariances(pts.data(), pts.size(), model);
    denseCov.reserve(n);
    for (const auto& cov : covs) denseCov.emplace_back(cov.topLeftCorner<3, 3>());
    // Current caches store the same samples twice. Only older caches
    // need a coordinate lookup for the sparse subset.
    if (dense == source) {
      sourceCov = denseCov;
      return;
    }
    std::map<std::array<double, 3>, size_t> indices;
    for (size_t i = 0; i < n; i++) {
      const auto& p = dense[i];
      indices[{p.x(), p.y(), p.z()}] = i;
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
double cauchyScale(std::vector<double>& squaredDistances) {
  constexpr double medianRadiusSquared = 5.127676810499494;
  auto mid = squaredDistances.begin() + squaredDistances.size() / 2;
  std::nth_element(squaredDistances.begin(), mid, squaredDistances.end());
  const double median = squaredDistances.size() % 2 ? *mid : 0.5 * *mid + 0.5 * *std::max_element(squaredDistances.begin(), mid);
  // Limit the scale at floating-point resolution for coincident scans.
  constexpr double eps = std::numeric_limits<double>::epsilon();
  const double scale2 =
    std::max({median / medianRadiusSquared, eps * eps * *std::max_element(mid, squaredDistances.end()), std::numeric_limits<double>::min()});
  return std::sqrt(scale2);
}

RegistrationFactor::Correspondences matchScan(
  const Scan& scan, const Map& map, const Pose3& pose, std::vector<Map::Neighbor>& neighbors, std::vector<double>* squaredDistances) {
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
    const Matrix3 cov = map.covs[j] + R * scan.sourceCov[i] * R.transpose();
    const Matrix3 inverse = cov.inverse();
    const Matrix3 W = (inverse + inverse.transpose()) * 0.5;
    if (squaredDistances) {
      const Vector3 residual = world - map.points[j];
      const double d2 = residual.dot(W * residual);
      if (!(d2 >= 0) || !std::isfinite(d2)) failed = true;
      (*squaredDistances)[i] = d2;
    }
    matches[i] = {map.points[j], p, W};
  }
  if (failed) throw std::runtime_error("no finite match");
  return matches;
}

Pose3 alignScan(const Scan& scan, const Map& map, Pose3 pose, Diagnostics& stats, bool cauchy) {
  std::vector<Map::Neighbor> neighbors(scan.source.size());
  std::vector<double> squaredDistances(cauchy ? scan.source.size() : 0);
  constexpr double tolerance = 1e-4;
  for (int iteration = 0; iteration < 100; iteration++) {
    auto matches = matchScan(scan, map, pose, neighbors, cauchy ? &squaredDistances : nullptr);
    stats.hits = matches.size();
    const auto kernel = cauchy ? noiseModel::mEstimator::Cauchy::Create(cauchyScale(squaredDistances)) : nullptr;
    RegistrationFactor factor(Pose3(), 0, std::move(matches), kernel);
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

struct Cloud {
  Points points;
  Covs covs;
};

class GeometrySLAM {
  std::vector<Pose3> trajectory;
  std::vector<Cloud> window;
  size_t fixedPoints = 0;
  GeometrySmoother smoother;

public:
  const Pose3& pose(Key key) const { return trajectory.at(key); }

  void update(Scan& scan, Map& map, const Pose3& initial, const BAConfig& config, bool last, std::ostream& log) {
    trajectory.push_back(initial);
    window.push_back({std::move(scan.dense), std::move(scan.denseCov)});
    const size_t first = trajectory.size() - window.size();
    const bool close = window.size() == config.window || last;
    if (close) {
      std::vector<const Points*> scans;
      for (const auto& cloud : window) scans.push_back(&cloud.points);
      std::vector<Pose3> poses(trajectory.begin() + first, trajectory.end());
      smoother.update(config, first, scans, poses, log);
      std::copy(poses.begin(), poses.end(), trajectory.begin() + first);
      // The previous window already indexed the shared, fixed anchor.
      map.points.resize(fixedPoints);
      map.covs.resize(fixedPoints);
      for (size_t i = first ? 1 : 0; i < window.size(); ++i)
        map.append(window[i].points, window[i].covs, poses[i]);
      window.erase(window.begin(), window.end() - 1);
    } else {
      map.append(window.back().points, window.back().covs, initial);
    }
    if (!last) map.indexSuffix(fixedPoints, close);
    if (close) fixedPoints = map.points.size();
  }
};

void savePose(std::ostream& out, const Pose3& pose) {
  const auto T = pose.matrix();
  for (int j = 0; j < 12; j++) out << std::setprecision(16) << T(j / 4, j % 4) << (j == 11 ? '\n' : ' ');
}

int main(int argc, char** argv) try {
  if (argc < 6)
    throw std::runtime_error("usage: scan_map CACHE COUNT OUTPUT K VARIANCE_RATIO [--cauchy] [--ba WINDOW CELL_M SIGMA_M]");
  const std::string output = argv[3];
  auto model = covarianceModel(argv[4], argv[5]);
  model.num_threads = omp_get_max_threads();
  bool cauchy = false;
  BAConfig ba;
  for (int i = 6; i < argc; ++i) {
    const std::string option(argv[i]);
    if (option == "--cauchy")
      cauchy = true;
    else if (option == "--ba" && i + 3 < argc) {
      const int window = std::stoi(argv[++i]);
      ba.cell = std::stod(argv[++i]);
      ba.sigma = std::stod(argv[++i]);
      if (window < 2 || !std::isfinite(ba.cell) || ba.cell <= 0 || !std::isfinite(ba.sigma * ba.sigma) || ba.sigma <= 0 || ba.sigma * ba.sigma == 0)
        throw std::invalid_argument("expected window >= 2 and positive cell and sigma");
      ba.window = window;
    } else
      throw std::invalid_argument("unknown or incomplete option: " + option);
  }
  const int n = std::stoi(argv[2]);
  Map map;
  if (n < 2) throw std::runtime_error("invalid count");
  std::ofstream out(output + ".txt"), log(output + ".csv");
  out.exceptions(std::ios::failbit | std::ios::badbit);
  log.exceptions(std::ios::failbit | std::ios::badbit);
  log << "frame,steps,hits,source,map_points,ms,converged,final_step\n";
  Pose3 pose;
  GeometrySLAM geometry;
  std::ofstream windows, online;
  if (ba.window) {
    windows.exceptions(std::ios::failbit | std::ios::badbit);
    online.exceptions(std::ios::failbit | std::ios::badbit);
    windows.open(output + "_windows.csv");
    online.open(output + "_online.txt");
    windows << "first,last,lines,planes,points,rank,dof,optimized,updates,cost_before,cost_after,active_poses\n";
  }
  for (int i = 0; i < n; i++) {
    auto start = Clock::now();
    Scan scan(argv[1], i, model);
    Diagnostics stats;
    if (i) pose = normalized(alignScan(scan, map, pose, stats, cauchy));
    if (ba.window) {
      geometry.update(scan, map, pose, ba, i == n - 1, windows);
      pose = geometry.pose(i);
    } else
      map.insert(scan.dense, scan.denseCov, pose);
    const double ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    log << i << ',' << stats.steps << ',' << stats.hits << ',' << scan.source.size() << ',' << map.points.size() << ',' << ms << ','
        << (i == 0 || stats.converged) << ',' << stats.step << '\n';
    savePose(ba.window ? online : out, pose);
    if (i % 100 == 0) std::cerr << i << " steps=" << stats.steps << " hits=" << stats.hits << " ms=" << ms << '\n';
  }
  if (ba.window)
    for (int i = 0; i < n; ++i) savePose(out, geometry.pose(i));
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
