# gtsam_points_registration

CPU point cloud registration and LiDAR SLAM with GTSAM. Track a moving sensor
with scan-to-map GICP, then refine several poses together using the planes
and lines they observe.

![A LiDAR scan turns a corner on KITTI 07. The local map grows and the bars track pose revisions after each bundle adjustment.](slam/docs/kitti07.gif)

*KITTI odometry 07, frames 0–99. Yellow marks the current scan, blue and green
show the accumulated map, and coral traces the sensor path. Each bar shows
the largest change in a previously reported position within one window, in
millimetres. Ground truth is used only for scoring.*

[Run the five-scan example](slam/README.md#quick-start) ·
[Compare the three estimators](slam/README.md#short-sequence-results) ·
[Use the C++ registration API](#batch-registration)

## How the two factors work together

| Stage | Factor | What gets optimized |
| --- | --- | --- |
| Scan-to-map tracking | [RegistrationFactor](slam/scan_map.cpp) | The current pose, using point pairs from the scan and map |
| Local bundle adjustment | [SmartGeometryFactor](slam/vendor/smart_geometry_factor.hpp) | A window of poses, using shared lines and planes without landmark variables |

The frontend supplies initial poses. The backend fits geometry directly to
the scans, then rebuilds the map with the revised poses for the next scan.
The local BA graph contains only geometry factors. This prototype keeps
all map points and does not perform global loop closure.

The [SLAM guide](slam/README.md) also covers a registration-only graph,
batch optimization with external observations, and Iridescence replay.

This independent repository is based on
[koide3/gtsam_points](https://github.com/koide3/gtsam_points) and the
[standard optimizer changes](https://github.com/inuex35/gtsam_points/tree/e32e31a99abc1a341f72d7336bfc5587d4cd364b).

## Build with RegistrationFactor

Use a C++17 compiler, CMake 3.22+, Boost, Eigen and GTSAM. The example was
tested with prebuilt GTSAM 4.3.0. If the installed GTSAM lacks
`gtsam/slam/RegistrationFactor.h`, point CMake at the source tree below.
Only the proposed factor is compiled against the installed GTSAM.

```bash
git clone --branch feature/lidar-slam https://github.com/inuex35/gtsam_points_registration.git
cd gtsam_points_registration
git clone --single-branch --branch feature/registration-factor \
  https://github.com/inuex35/gtsam.git build/registration-source
git -C build/registration-source checkout f83ee28ecfa326cd4af85a4bb34fa4febd7c797f
cmake -S . -B build/cpu -DCMAKE_BUILD_TYPE=Release \
  -DGTSAM_POINTS_REGISTRATION_SOURCE="$PWD/build/registration-source" \
  -DBUILD_TESTS=ON
cmake --build build/cpu --parallel 4 --target standard_scan_matching test_registration_optimizer
./build/cpu/test_registration_optimizer
./build/cpu/standard_scan_matching
```

The headless example uses the bundled KITTI scans and prints the selected
batch backend and the estimated relative poses. Run it from the repository
root. If CMake cannot find GTSAM, set `GTSAM_DIR` to the directory containing
`GTSAMConfig.cmake`.

If GTSAM already provides the factor, omit the second clone, checkout and
`GTSAM_POINTS_REGISTRATION_SOURCE`. Without either source of the factor, the
same API uses the existing integrated factors and standard LM. The package
and CMake target retain the name `gtsam_points`.

## Batch registration

`RegistrationOptimizer` updates point matches before each Levenberg–Marquardt
iteration. With the proposed `gtsam::RegistrationFactor`, each iteration uses
a new factor with fixed point pairs and information matrices. Every damping
trial in that iteration sees the same measurements. The next iteration carries
over the damping parameter and can change the matches.

```cpp
#include <gtsam_points/factors/integrated_gicp_factor.hpp>
#include <gtsam_points/optimizers/registration_optimizer.hpp>

// target and source are PointCloud::ConstPtr with per-point covariances.
gtsam::NonlinearFactorGraph graph;
auto match = gtsam_points::make_shared_ptr<gtsam_points::IntegratedGICPFactor>(
    gtsam::Pose3::Identity(), 1, target, source);
match->set_max_correspondence_distance(2.0);
graph.add(match);

gtsam::Values initial;
initial.insert(1, gtsam::Pose3::Identity());
gtsam_points::RegistrationOptimizer optimizer(graph, initial);
const auto result = optimizer.optimize();
const auto target_T_source = result.at<gtsam::Pose3>(1);
```

Use `IntegratedICPFactor` for point-to-point ICP. For two variable poses,
replace the fixed target pose with a target key, initialize both keys and
anchor the graph. Keys and correspondence pairs use target-first order.
The optimizer keeps priors and other constraints in each iteration.

With RegistrationFactor enabled, `optimizer.freeze(values)` returns a graph
with the standard CPU PointCloud ICP/GICP measurements fixed at those poses.
Other factors remain shared. The legacy point-to-plane mode retains its
component-wise normal weighting. If no points match, the scan contributes
zero information and cannot determine the pose by itself.

The incremental iSAM2 and fixed-lag paths keep their existing correspondence
updates during relinearization. Voxel, GPU and custom frame factors retain
their existing implementations. See [incremental examples](src/test/test_incremental_correspondences.cpp)
and the [upstream documentation and citation](https://github.com/koide3/gtsam_points#readme).

## License and data

The animation uses [KITTI odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php)
sequence 07 by Andreas Geiger, Philip Lenz and Raquel Urtasun. The point
cloud rendering, trajectory and update chart are derived from these scans.
The animation is shared under [CC BY-NC-SA 3.0](https://creativecommons.org/licenses/by-nc-sa/3.0/).

See the original [MIT license](LICENSE) and the [test data notice](data/IMPORTANT_NOTES).
The bundled KITTI and Newer College data are for noncommercial use only
(CC BY-NC-SA 3.0 and 4.0 respectively).
