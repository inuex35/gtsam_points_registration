#include "planes.hpp"
#include "vendor/smart_geometry_factor.hpp"
#include <map>
#include <array>
#include <algorithm>

using namespace gtsam;
using Smart = gtsam_points::SmartGeometryFactor<Pose3>;

void addPlanes(NonlinearFactorGraph& graph, const Values& poses,
               const std::deque<Scan>& scans, std::ostream& log) {
  struct Cell {
    std::vector<std::pair<Key,Point3>> points;
    Vector3 sum = Vector3::Zero();
    Matrix3 second = Matrix3::Zero();
    int views = 0;
  };
  std::map<std::array<int,3>,Cell> cells;
  const Pose3 anchor = poses.at<Pose3>(scans.front().key);
  for (const auto& scan : scans) {
    const Pose3 rel = anchor.between(poses.at<Pose3>(scan.key));
    for (size_t i=0; i<scan.cloud->size(); ++i) {
      Point3 local = scan.cloud->points[i].head<3>();
      if (local.squaredNorm()>30*30) continue;
      Point3 p = rel.transformFrom(local);
      auto bin = (p.array()/3.0).floor().cast<int>().eval();
      auto& c = cells[{bin.x(),bin.y(),bin.z()}];
      if (c.points.empty() || c.points.back().first != scan.key) ++c.views;
      c.points.emplace_back(scan.key,local);
      c.sum += p;
      c.second.noalias() += p*p.transpose();
    }
  }
  std::vector<Cell*> planes;
  for (auto& entry : cells) {
    Cell& c = entry.second;
    if (c.views<3 || c.points.size()<15) continue;
    const double n = c.points.size();
    Matrix3 cov = c.second/n - (c.sum*c.sum.transpose())/(n*n);
    Eigen::SelfAdjointEigenSolver<Matrix3> eig(cov,Eigen::EigenvaluesOnly);
    if (eig.info()==Eigen::Success && eig.eigenvalues()[0]<0.0025 &&
        eig.eigenvalues()[1]>0.15) planes.push_back(&c);
  }
  // Limit dense multiview Hessians per window. Sample across space.
  size_t count = std::min<size_t>(16,planes.size());
  for (size_t i=0;i<count;++i) {
    const auto& pts = planes[i*planes.size()/count]->points;
    auto f = Smart::Plane(500.0*pts.size());
    for (const auto& [key,p] : pts) f->add(p,key);
    for (const auto& [key,p] : pts)
      log << scans.back().key << " " << i << " " << key << " " << p.transpose() << "\n";
    graph.add(f);
  }
}
