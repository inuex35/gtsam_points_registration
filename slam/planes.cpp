#include "planes.hpp"
#include "vendor/smart_geometry_factor.hpp"
#include <map>
#include <sstream>
#include <set>
using namespace gtsam;

void addPlanes(NonlinearFactorGraph& graph, size_t frames, std::istream& input, std::ostream& log) {
  using Smart = gtsam_points::SmartGeometryFactor<Pose3>;
  struct Plane {
    double information;
    std::vector<std::pair<Key, Point3>> points;
    std::set<Key> views;
  };
  std::map<int, Plane> planes;
  std::string line;
  while (std::getline(input, line)) {
    std::istringstream row(line);
    int id;
    Key key;
    Point3 p;
    double information;
    std::string extra;
    if (
      !(row >> id >> key >> p.x() >> p.y() >> p.z() >> information) || row >> extra || id < 0 || key >= frames || !p.allFinite() ||
      !std::isfinite(information) || information <= 0)
      throw std::runtime_error("invalid plane observation");
    auto& plane = planes[id];
    if (!plane.points.empty() && plane.information != information) throw std::runtime_error("inconsistent plane information");
    plane.information = information;
    plane.points.emplace_back(key, p);
    plane.views.insert(key);
  }
  if (input.bad()) throw std::runtime_error("cannot read planes");
  for (const auto& [id, plane] : planes) {
    if (plane.views.size() < 2 || plane.points.size() < 4) throw std::runtime_error("plane cannot constrain relative poses");
    auto factor = Smart::Plane(plane.information * plane.points.size());
    for (const auto& [key, p] : plane.points) {
      factor->add(p, key);
      log << *plane.views.rbegin() << " " << id << " " << key << " " << p.transpose() << "\n";
    }
    graph.add(factor);
  }
}
