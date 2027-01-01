# Registration and build options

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

The SLAM examples need the factor enabled. Run the SLAM quick start from
the repository root in a Python environment. The build script expects a C++17
compiler with OpenMP, Eigen, Boost, TBB and GTSAM. Set `P` to the dependency
prefix if it differs from `.pixi/envs/default`. Set `B` to the absolute path
of the CMake build directory if it differs from `build/cpu` or `build/gp-registration`.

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
their existing implementations. See [incremental examples](../src/test/test_incremental_correspondences.cpp)
and the [upstream documentation and citation](https://github.com/koide3/gtsam_points#readme).

## Offline batch experiment

Each consecutive frame pair is registered with GICP from identity. RegistrationOptimizer rebuilds RegistrationFactor correspondences before each LM step, both for pairwise odometry and for the joint solve. Frame zero is fixed with NonlinearEquality. There is no distance gate, overlap filter, automatic loop proposal, fitted plane selection, BetweenFactor baseline or hand-tuned robust loss. With no extra observations the graph is a chain. It cannot independently correct accumulated drift.

Run `slam CACHE FRAME_COUNT [LOOP_PAIRS|-] [PLANE_OBSERVATIONS]`. Both optional files use whitespace-separated rows. Give inputs distinct names from the outputs.

- Loop pairs contain `target source` with zero-based nonadjacent frame IDs in increasing order. Each row adds a GICP edge initialized from odometry. Use `-` to omit loops when supplying planes. The caller is responsible for valid associations and sufficient initial overlap.
- Plane rows contain `plane_id frame x y z information`. Coordinates are in the local scan frame. Supply one positive inverse variance per plane, repeated across its observations. SmartGeometryFactor uses mean squared thickness, so the scale is point count times information. Each group needs at least two views and four points to constrain a pose. The local implementation is adapted from gtsam_points d5a114008.
- `odom.txt` contains composed pairwise poses. `registration.txt` contains the joint registration result. `slam.txt` includes any supplied planes and equals registration when none are supplied.

Run from the `slam/` folder in the original workspace. Set P to the Pixi prefix, D to the gtsam_points_registration source and B to its matching RegistrationFactor-enabled build if relocated. The tested build uses GTSAM RegistrationFactor 56a04e01f. The final preparation arguments are input voxel width (0 keeps all points), covariance neighborhood size and normal/tangential variance ratio. Values below are example model settings.

```sh
export ROOT=$(cd .. && pwd)
bash build.sh
python test_batch.py
# Skip preparation if the sequence is already cached.
mkdir -p "$ROOT/build/kitti/cache"
build/prepare_kitti "$ROOT/build/datasets/kitti-odometry/dataset/sequences/07/velodyne" "$ROOT/build/kitti/cache" 0.75 20 0.001
mkdir -p build/plain/replay
(cd build/plain/replay
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 ../../slam "$ROOT/build/kitti/cache" 1101
python ../../../evaluate.py "$ROOT/build/kitti/cache" "$ROOT/build/datasets/kitti-odometry/dataset"
python ../../../plot.py)
```

Each run replaces outputs in the current directory. Poses are row-major 3x4 transforms from scan to initial LiDAR frame. Evaluation converts KITTI camera poses to LiDAR and fits a rigid transform without scaling for ATE. Ground truth is used only after tracking. The PLY keeps one point per 0.35 m voxel after a 40 m range cut. Top view places positive x right and positive y up.
