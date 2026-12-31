#include <gtsam_points/config.hpp>
#ifndef GTSAM_POINTS_USE_REGISTRATION_FACTOR
#error Build gtsam_points_registration with RegistrationFactor enabled
#endif
#include <gtsam_points/ann/kdtree2.hpp>
#include <gtsam_points/factors/integrated_gicp_factor.hpp>
#include <gtsam_points/optimizers/registration_optimizer.hpp>
#include <gtsam_points/types/point_cloud_cpu.hpp>
#include <gtsam/slam/BetweenFactor.h>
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
  if (!c || !c->covs || c->size() < 30) throw std::runtime_error(path.str());
  return c;
}

struct Match {
  Pose3 pose;
  double overlap;
};

Match alignClouds(Cloud a, Cloud b, const Pose3& guess, double gate) {
  auto tree = std::make_shared<KdTree2<PointCloud>>(a);
  auto factor = std::make_shared<IntegratedGICPFactor>(Pose3(), 1, a, b, tree);
  factor->set_max_correspondence_distance(gate);
  NonlinearFactorGraph graph;
  graph.add(factor);
  Values init;
  init.insert(1, guess);
  LevenbergMarquardtParams params;
  params.maxIterations = 20;
  params.relativeErrorTol = 1e-6;
  auto x = RegistrationOptimizer(graph, init, params).optimize().at<Pose3>(1);
  Matrix4 T = x.matrix();
  if (!T.allFinite()) throw std::runtime_error("invalid transform");
  size_t hits = 0;
  for (size_t i = 0; i < b->size(); i++) {
    Vector4 p = T * b->points[i];
    size_t idx;
    double d2;
    if (tree->knn_search(p.data(), 1, &idx, &d2) && d2 < 0.75*0.75) ++hits;
  }
  return {x, double(hits)/b->size()};
}

void save(std::ostream& out, const Pose3& p) {
  auto T = p.matrix();
  for (int i = 0; i < 12; ++i)
    out << std::setprecision(16) << T(i/4,i%4) << (i==11 ? '\n' : ' ');
}

// Freeze GICP matches at the pairwise solution, including for revisits
// where raw odometry can be too far away to initialize matching.
void addRegistration(NonlinearFactorGraph& graph, Key a, Key b,
                     const Cloud& target, const Cloud& source, const Pose3& rel) {
  Values pair;
  pair.insert(a,Pose3());
  pair.insert(b,rel);
  NonlinearFactorGraph matches;
  auto m = std::make_shared<IntegratedGICPFactor>(a,b,target,source);
  m->set_max_correspondence_distance(2.0);
  matches.add(m);
  auto frozen = RegistrationOptimizer(matches,pair).freeze(pair);
  auto factor = std::dynamic_pointer_cast<RegistrationFactor>(frozen.at(0));
  if (!factor) throw std::runtime_error("RegistrationFactor unavailable");
  graph.add(factor);
}

void solve(const char* name, const NonlinearFactorGraph& graph, const Values& init) {
  const auto start = std::chrono::steady_clock::now();
  LevenbergMarquardtOptimizer lm(graph,init);
  auto result = lm.optimize();
  double secs = std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
  std::cerr << name << " factors " << graph.size() << " iterations " << lm.iterations()
            << " seconds " << secs << " cost " << graph.error(init) << " -> " << graph.error(result) << '\n';
  std::ofstream out(name);
  out.exceptions(std::ios::failbit | std::ios::badbit);
  for (size_t i=0;i<init.size();i++) save(out,result.at<Pose3>(i));
}

int main(int argc, char** argv) try {
  if (argc != 3 || std::stoi(argv[2]) < 2)
    throw std::runtime_error("usage: slam CACHE FRAME_COUNT");
  tbb::global_control limit(tbb::global_control::max_allowed_parallelism, 1);
  const int n = std::stoi(argv[2]);
  std::ofstream raw("odom.txt"), log("loops.csv");
  if (!raw || !log) throw std::runtime_error("cannot write results");
  log << "target,source,overlap,reverse_overlap,cycle_m,cycle_rad,accepted\n";
  NonlinearFactorGraph graph;
  Values init;
  const auto noise = [](double r, double t) {
    return noiseModel::Diagonal::Sigmas((Vector6() << r,r,r,t,t,t).finished());
  };
  graph.addPrior(0, Pose3(), noise(1e-5,1e-5));
  auto odomNoise = noise(0.002,0.025);
  auto loopNoise = noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(2.5),noise(0.015,0.15));
  std::vector<Pose3> poses(n);
  std::vector<double> path(n);
  init.insert(0, poses[0]);
  save(raw, poses[0]);
  auto prev = load(argv[1],0);
  NonlinearFactorGraph direct, planes;
  direct.addPrior(0,Pose3(),noise(1e-5,1e-5));
  std::ofstream planeLog("planes.txt");
  planeLog.exceptions(std::ios::failbit | std::ios::badbit);
  std::deque<Scan> window{{0,prev}};
  Pose3 motion;
  int loops = 0, last = 0;
  for (int i = 1; i < n; ++i) {
    auto cur = load(argv[1],i);
    auto m = alignClouds(prev, cur, motion, 2.0);
    if (m.overlap < 0.25) throw std::runtime_error("tracking lost at "+std::to_string(i));
    motion = m.pose;
    poses[i] = poses[i-1].compose(motion);
    path[i] = path[i-1]+motion.translation().norm();
    init.insert(i,poses[i]);
    graph.emplace_shared<BetweenFactor<Pose3>>(i-1,i,motion,odomNoise);
    save(raw,poses[i]);
    addRegistration(direct,i-1,i,prev,cur,motion);
    if (i%2 == 0) {
      window.push_back({Key(i),cur});
      if (window.size()==5) {
        addPlanes(planes,init,window,planeLog);
        window.erase(window.begin(),window.end()-1);
      }
    }
    prev = cur;
    if (i%100==0) std::cerr << i << " frames, " << path[i] << " m\n";
    if (i%5 || path[i]-path[last] < 10) continue;
    int best = -1;
    double radius = 10;
    for (int j=0; j<i && path[i]-path[j]>80; ++j) {
      double d = (poses[i].translation()-poses[j].translation()).norm();
      if (d<radius) { best=j; radius=d; }
    }
    if (best<0) continue;
    auto old = load(argv[1],best);
    auto guess = poses[best].between(poses[i]);
    auto f = alignClouds(old,cur,guess,4);
    auto b = alignClouds(cur,old,guess.inverse(),4);
    auto cycle = f.pose.compose(b.pose);
    double dist = cycle.translation().norm(), angle = Rot3::Logmap(cycle.rotation()).norm();
    bool accept = std::min(f.overlap,b.overlap)>0.45 && dist<0.25 && angle<0.03;
    log << best << ',' << i << ',' << f.overlap << ',' << b.overlap << ',' << dist << ',' << angle << ',' << accept << '\n';
    if (accept) {
      graph.emplace_shared<BetweenFactor<Pose3>>(best,i,f.pose,loopNoise);
      addRegistration(direct,best,i,old,cur,f.pose);
      last=i;
      ++loops;
    }
  }
  solve("between.txt",graph,init);
  solve("registration.txt",direct,init);
  std::cerr << "SmartGeometryFactor planes " << planes.size() << '\n';
  for (const auto& f : planes) direct.add(f);
  solve("slam.txt",direct,init);
  std::cerr << "accepted loops: " << loops << '\n';
} catch(const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
