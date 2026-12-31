// SPDX-License-Identifier: MIT
#include <gtsam_points/features/covariance_estimation.hpp>
#include <gtsam_points/types/point_cloud_cpu.hpp>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <vector>

namespace fs = std::filesystem;
using namespace gtsam_points;

int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "Usage: prepare VELODYNE_DIR CACHE_DIR\n";
    return 1;
  }
  size_t count = 0;
  for (const auto& entry : fs::directory_iterator(argv[1])) {
    const auto& path = entry.path();
    if (path.extension() != ".bin") continue;
    const auto bytes = entry.file_size();
    if (!bytes || bytes % 16) throw std::runtime_error("Invalid scan " + path.string());
    std::vector<Eigen::Vector4f> points(bytes / 16);
    std::ifstream file(path, std::ios::binary);
    if (!file.read(reinterpret_cast<char*>(points.data()), bytes)) throw std::runtime_error("Scan read failed");
    for (auto& p : points) p.w() = 1.0f;  // KITTI stores reflectance here.
    auto cloud = voxelgrid_sampling(std::make_shared<PointCloudCPU>(points), 0.75, 1);
    cloud->add_covs(estimate_covariances(*cloud, 20, 1));
    cloud->save((fs::path(argv[2]) / path.stem()).string());
    count++;
  }
  std::cout << "Prepared " << count << " scans\n";
  return count ? 0 : 1;
}
