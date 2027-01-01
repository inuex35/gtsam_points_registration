#include <gtsam_points/config.hpp>
#ifndef GTSAM_POINTS_USE_REGISTRATION_FACTOR
#error Build gtsam_points_registration with RegistrationFactor enabled
#endif
#include <gtsam_points/ann/kdtree2.hpp>
#include <gtsam_points/factors/integrated_gicp_factor.hpp>
#include <gtsam_points/optimizers/registration_optimizer.hpp>
#include <gtsam_points/types/point_cloud_cpu.hpp>
#include <gtsam/constrained/NonlinearEquality.h>
#include <set>
#include <gtsam/slam/RegistrationFactor.h>
#include "planes.hpp"
#include <chrono>
#include <tbb/global_control.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <vector>

using namespace gtsam;
using namespace gtsam_points;
using Cloud = PointCloudCPU::Ptr;

Cloud load(const std::string& root, int i) {
  std::ostringstream path;
  path << root << "/" << std::setfill('0') << std::setw(6) << i;
  auto c = PointCloudCPU::load(path.str());
  if (!c || !c->covs || !c->size()) throw std::runtime_error(path.str());
  return c;
}

void save(std::ostream& out, const Pose3& p) {
  auto T = p.matrix();
  for (int i = 0; i < 12; ++i) out << std::setprecision(16) << T(i / 4, i % 4) << (i == 11 ? '\n' : ' ');
}

template <class Target>
auto edge(Target a, Key b, const Cloud& target, const Cloud& source) {
  auto factor = std::make_shared<IntegratedGICPFactor>(a, b, target, source);
  factor->set_max_correspondence_distance(std::numeric_limits<double>::infinity());
  return factor;
}

int main(int argc, char** argv) try {
  if (argc < 3 || argc > 5 || std::stoi(argv[2]) < 2) throw std::runtime_error("usage: slam CACHE FRAME_COUNT [LOOP_PAIRS|-] [PLANE_OBSERVATIONS]");
  tbb::global_control limit(tbb::global_control::max_allowed_parallelism, 1);
  const int n = std::stoi(argv[2]);
  std::set<std::pair<int, int>> loops;
  if (argc >= 4 && std::string(argv[3]) != "-") {
    std::ifstream input(argv[3]);
    if (!input) throw std::runtime_error("cannot open loop pairs");
    std::string line;
    while (std::getline(input, line)) {
      std::istringstream row(line);
      int a, b;
      std::string extra;
      if (!(row >> a >> b) || row >> extra || a < 0 || b >= n || b <= a || b - a == 1 || !loops.emplace(a, b).second)
        throw std::runtime_error("invalid or duplicate loop pair");
    }
    if (input.bad()) throw std::runtime_error("cannot read loop pairs");
  }
  NonlinearFactorGraph planes;
  std::ostringstream planeLog;
  if (argc == 5) {
    std::ifstream input(argv[4]);
    if (!input) throw std::runtime_error("cannot open planes");
    addPlanes(planes, n, input, planeLog);
  }
  NonlinearFactorGraph graph;
  graph.emplace_shared<NonlinearEquality<Pose3>>(0, Pose3());
  Values init;
  init.insert(0, Pose3());
  std::vector<Cloud> clouds{load(argv[1], 0)};
  for (int i = 1; i < n; ++i) {
    const auto prev = clouds.back();
    auto cur = load(argv[1], i);
    clouds.push_back(cur);
    NonlinearFactorGraph pair;
    pair.add(edge(Pose3(), 1, prev, cur));
    Values seed;
    seed.insert(1, Pose3());
    auto motion = RegistrationOptimizer(pair, seed).optimize().at<Pose3>(1);
    if (!motion.matrix().allFinite()) throw std::runtime_error("invalid transform");
    init.insert(i, init.at<Pose3>(i - 1).compose(motion));
    graph.add(edge(Key(i - 1), i, prev, cur));
  }
  for (const auto& [a, b] : loops) graph.add(edge(Key(a), b, clouds[a], clouds[b]));
  auto registration = RegistrationOptimizer(graph, init).optimize();
  for (const auto& factor : planes) graph.add(factor);
  auto result = planes.empty() ? registration : RegistrationOptimizer(graph, registration).optimize();
  auto write = [&](const char* name, const Values& poses) {
    std::ofstream out(name);
    out.exceptions(std::ios::failbit | std::ios::badbit);
    for (int i = 0; i < n; i++) save(out, poses.at<Pose3>(i));
  };
  write("odom.txt", init);
  write("registration.txt", registration);
  write("slam.txt", result);
  std::ofstream log("loops.csv"), observations("planes.txt");
  log.exceptions(std::ios::failbit | std::ios::badbit);
  observations.exceptions(std::ios::failbit | std::ios::badbit);
  log << "target,source\n";
  for (const auto& [a, b] : loops) log << a << ',' << b << '\n';
  observations << planeLog.str();
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
