#pragma once
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam_points/types/point_cloud_cpu.hpp>
#include <deque>

struct Scan {
  gtsam::Key key;
  gtsam_points::PointCloudCPU::Ptr cloud;
};
void addPlanes(gtsam::NonlinearFactorGraph& graph, const gtsam::Values& poses,
               const std::deque<Scan>& scans, std::ostream& log);
